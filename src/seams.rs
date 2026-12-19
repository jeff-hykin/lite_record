//! Joining an estimate split at its lidar/IMU gaps (`odometry::estimate` with
//! `split_at_gaps`): each gap-free stretch has its own odom frame, and each is
//! moved onto the end of the one before by ICP of their clouds where they meet.
//! This is the method sim2 used by hand on the dimpi5 block walk
//! (dimos `packages/sim2/utils/stitch_segments.py`), with its settings: the 20 s
//! of clouds either side of the seam, a 0.3 m voxel, normals from 3 voxels
//! around, point-to-plane ICP at 15, 5 and 2 voxels' reach (60 iterations
//! each), from a first guess that the stretch starts where the last one ended,
//! carried on at its last velocity through the gap (constant velocity), heading
//! the same way (yaw only: both frames are gravity-aligned).
//!
//! The ICP is the Map Editor's (icp_stitch's Open3D-semantics point-to-plane, `mapping::stitch`).

use anyhow::Result;
use mapping::stitch::{icp_point_to_plane, o3d_voxel_downsample, Submap};
use mapping::tf::Iso;
use nalgebra::{UnitQuaternion, Vector3};

use crate::deskew::Spool;
use crate::loop_closure::iso_of;
use crate::odometry::{pose_of, Estimate};

/// The clouds either side of a seam that register it (s).
pub const SEAM_SECONDS: f64 = 20.0;
/// The seam ICP's voxel (m).
pub const SEAM_VOXEL_M: f64 = 0.3;
/// Its reach, coarse to fine, in voxels: a 0.8 s gap at walking pace leaves the stretches up to a few metres apart.
pub const SEAM_REACH_VOXELS: [f64; 3] = [15.0, 5.0, 2.0];
/// Normals from this many voxels around, up to 30 neighbours.
pub const SEAM_NORMAL_RADIUS_VOXELS: f64 = 3.0;
pub const SEAM_NORMAL_MAX_NN: usize = 30;
pub const SEAM_ICP_ITERATIONS: usize = 60;

/// How one seam was joined.
#[derive(Debug, Clone)]
pub struct Seam {
    pub gap_seconds: f64,
    pub fitness: f64,
    pub rmse_m: f64,
    /// How far ICP moved the stretch from the first guess (m).
    pub shift_from_guess_m: f64,
}

/// A rotation reduced to its yaw (about world z).
pub fn yaw_only(pose: &Iso) -> Iso {
    let (_, _, yaw) = pose.rotation.euler_angles();
    Iso::from_parts(pose.translation, UnitQuaternion::from_euler_angles(0.0, 0.0, yaw))
}

/// The moves that put each stretch onto the one before (stretch 0 stays), from
/// each stretch's clouds in its own frame: `clouds[k]` = (start window, end
/// window) points, `ends[k]` = (first pose, last pose), `velocities[k]` = the
/// stretch's world velocity at its last pose (m/s, its own frame).
pub fn seam_moves(windows: &[(Vec<[f64; 3]>, Vec<[f64; 3]>)], ends: &[(Iso, Iso)], velocities: &[Vector3<f64>], gaps: &[f64]) -> (Vec<Iso>, Vec<Seam>) {
    let mut moves = vec![Iso::identity()];
    let mut seams = Vec::new();
    for k in 1..windows.len() {
        let previous = moves[k - 1];
        // where the last stretch would have been when this one began, had it carried on at its last velocity
        let gap = gaps.get(k - 1).copied().filter(|g| g.is_finite()).unwrap_or(0.0);
        let carried = Iso::from_parts(nalgebra::Translation3::from(velocities[k - 1] * gap), UnitQuaternion::identity()) * ends[k - 1].1;
        let guess = yaw_only(&(previous * carried * ends[k].0.inverse()));
        let target_points: Vec<[f64; 3]> = windows[k - 1]
            .1
            .iter()
            .map(|p| {
                let q = previous * nalgebra::Point3::new(p[0], p[1], p[2]);
                [q.x, q.y, q.z]
            })
            .collect();
        let target = o3d_voxel_downsample(&target_points, SEAM_VOXEL_M);
        let source = o3d_voxel_downsample(&windows[k].0, SEAM_VOXEL_M);
        if target.len() < 10 || source.len() < 10 {
            seams.push(Seam { gap_seconds: gaps.get(k - 1).copied().unwrap_or(f64::NAN), fitness: 0.0, rmse_m: f64::NAN, shift_from_guess_m: 0.0 });
            moves.push(guess);
            continue;
        }
        let target = Submap::new(target, SEAM_VOXEL_M * SEAM_NORMAL_RADIUS_VOXELS, SEAM_NORMAL_MAX_NN);
        let mut found = guess;
        let mut last = None;
        for reach in SEAM_REACH_VOXELS {
            let result = icp_point_to_plane(&source, &target, &found, SEAM_VOXEL_M * reach, SEAM_ICP_ITERATIONS);
            found = result.transform;
            last = Some(result);
        }
        let result = last.unwrap();
        seams.push(Seam {
            gap_seconds: gaps.get(k - 1).copied().unwrap_or(f64::NAN),
            fitness: result.fitness,
            rmse_m: result.inlier_rmse,
            shift_from_guess_m: (found.translation.vector - guess.translation.vector).norm(),
        });
        moves.push(found);
    }
    (moves, seams)
}

/// Moves every stretch of `estimate` onto the first one's frame; nothing to do
/// for a single stretch. Reads the spool's clouds around each seam.
pub fn join(estimate: &mut Estimate, spool: &mut Spool) -> Result<Vec<Seam>> {
    if estimate.stretches.len() < 2 {
        return Ok(Vec::new());
    }
    let stretches = estimate.stretches.clone();
    let lidar_in_imu = iso_of(&estimate.lidar_in_imu);
    let imu: Vec<(f64, Iso)> = estimate.poses.iter().map(|sample| (sample.time, iso_of(&pose_of(sample)))).collect();
    let spans: Vec<(f64, f64)> = stretches.iter().map(|range| (imu[range.start].0, imu[range.end - 1].0)).collect();
    let mut windows: Vec<(Vec<[f64; 3]>, Vec<[f64; 3]>)> = vec![(Vec::new(), Vec::new()); stretches.len()];
    spool.for_each(|log_time, data| {
        let cloud = crate::cdr::decode_point_cloud2(data)?;
        let stamp = cloud.header.stamp_nanos();
        let ts = if stamp == 0 { log_time } else { stamp } as f64 * 1e-9;
        let Some(k) = spans.iter().position(|(start, end)| ts >= *start && ts <= *end) else {
            return Ok(());
        };
        let (start, end) = spans[k];
        let (at_start, at_end) = (ts <= start + SEAM_SECONDS, ts >= end - SEAM_SECONDS);
        if !at_start && !at_end {
            return Ok(());
        }
        let Some(pose) = mapping::correct::pose_at(&imu[stretches[k].clone()], ts) else {
            return Ok(());
        };
        let lidar = pose * lidar_in_imu;
        let points: Vec<[f64; 3]> = crate::heatmap::cloud_points(&cloud)?
            .iter()
            .map(|p| {
                let q = lidar * nalgebra::Point3::new(p[0] as f64, p[1] as f64, p[2] as f64);
                [q.x, q.y, q.z]
            })
            .collect();
        if at_start {
            windows[k].0.extend_from_slice(&points);
        }
        if at_end {
            windows[k].1.extend(points);
        }
        Ok(())
    })?;
    let ends: Vec<(Iso, Iso)> = stretches.iter().map(|range| (imu[range.start].1, imu[range.end - 1].1)).collect();
    let velocities: Vec<Vector3<f64>> = stretches.iter().map(|range| {
        let v = estimate.poses[range.end - 1].vel;
        Vector3::new(v[0], v[1], v[2])
    }).collect();
    let gaps: Vec<f64> = (1..spans.len()).map(|k| spans[k].0 - spans[k - 1].1).collect();
    let (moves, seams) = seam_moves(&windows, &ends, &velocities, &gaps);
    for (range, moved) in stretches.iter().zip(&moves) {
        for sample in &mut estimate.poses[range.clone()] {
            let pose = moved * iso_of(&pose_of(sample));
            let rotation = pose.rotation.to_rotation_matrix();
            let velocity = moved.rotation * Vector3::new(sample.vel[0], sample.vel[1], sample.vel[2]);
            for axis in 0..3 {
                sample.pos[axis] = pose.translation.vector[axis];
                sample.vel[axis] = velocity[axis];
                for col in 0..3 {
                    sample.rot[(axis, col)] = rotation[(axis, col)];
                }
            }
        }
    }
    Ok(seams)
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Translation3;

    /// A corridor with a side wall every few metres, so the seam ICP is constrained along it.
    fn corridor() -> Vec<[f64; 3]> {
        let mut points = Vec::new();
        for i in 0..400 {
            let x = i as f64 * 0.05;
            for j in 0..20 {
                let z = j as f64 * 0.1;
                points.push([x, -1.5, z]);
                points.push([x, 1.5, z]);
            }
            for j in 0..30 {
                points.push([x, -1.5 + j as f64 * 0.1, 0.0]);
            }
        }
        for k in 0..5 {
            for j in 0..10 {
                for z in 0..20 {
                    points.push([2.0 + k as f64 * 4.0, -1.5 + j as f64 * 0.05, z as f64 * 0.1]);
                }
            }
        }
        points
    }

    /// The second stretch's frame is the first's turned 30 degrees and shifted 3 m; the seam puts it back.
    #[test]
    fn a_stretch_is_moved_onto_the_one_before() {
        let truth = Iso::from_parts(Translation3::new(3.0, -1.0, 0.0), UnitQuaternion::from_euler_angles(0.0, 0.0, 0.5));
        let world = corridor();
        let local: Vec<[f64; 3]> = world
            .iter()
            .map(|p| {
                let q = truth.inverse() * nalgebra::Point3::new(p[0], p[1], p[2]);
                [q.x, q.y, q.z]
            })
            .collect();
        // the first stretch ends at x = 10 facing +x; the second starts there in its own frame, ~0.4 m on (the gap)
        let end_first = Iso::translation(10.0, 0.0, 1.0);
        let start_second = truth.inverse() * Iso::translation(10.4, 0.1, 1.0);
        let windows = vec![(Vec::new(), world.clone()), (local, Vec::new())];
        let (moves, seams) = seam_moves(&windows, &[(Iso::identity(), end_first), (start_second, start_second)], &[Vector3::new(0.5, 0.0, 0.0), Vector3::zeros()], &[0.8]);
        assert_eq!(seams.len(), 1);
        assert!(seams[0].fitness > 0.9, "{seams:?}");
        assert!((moves[1].translation.vector - truth.translation.vector).norm() < 0.05, "{:?} vs {:?}", moves[1], truth);
        assert!(moves[1].rotation.angle_to(&truth.rotation) < 0.01);
    }

    #[test]
    fn one_stretch_needs_no_seam() {
        let (moves, seams) = seam_moves(&[(Vec::new(), Vec::new())], &[(Iso::identity(), Iso::identity())], &[Vector3::zeros()], &[]);
        assert_eq!(moves.len(), 1);
        assert!(seams.is_empty());
    }
}
