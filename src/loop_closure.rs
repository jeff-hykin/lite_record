//! Loop closure for `post_process`: the estimator's trajectory drifts, a
//! little per metre, and a walk that comes back to where it started ends with
//! the same wall twice. This stage corrects the trajectory before anything is
//! appended, so the odometry, the tf edge and the map the recording ends up
//! carrying are the corrected ones -- there is no `_corrected` copy of anything.
//!
//! The solve is the Map Editor's loop-closure pipeline (its `mapping` crate,
//! `mapping::loop_closure`), called as a library: AprilTag PGO when a tag is
//! revisited, otherwise GSC, then icp_stitch's ICP refinement from that start.
//! This file only hands it the trajectory, the motion-compensated scans and
//! the tag glimpses, and applies the per-keyframe correction it returns to
//! every pose.
//!
//! Only the trajectory changes. The motion-compensated clouds are in the
//! lidar's own frame and are placed through tf, so they need no rewriting.

use std::collections::BTreeMap;
use std::sync::atomic::AtomicBool;

use anyhow::{bail, Result};
use mapping::apriltag::{CameraModel, DistortionModel, TagDetector};
use mapping::correct::{correction_at, CorrectOptions};
use mapping::loop_closure::{ScanSource, StartChoice, TagGlimpse};
use mapping::tf::Iso;

use crate::deskew::Spool;
use crate::odometry::{pose_of, Estimate};
use crate::progress::Gauge;
use crate::tf::{Pose, StaticTree};
use crate::topics::Recording;

/// What the stage is asked to do.
pub struct Options {
    /// Side length of the AprilTags in the recording, in metres.
    pub tag_size_m: f64,
    /// Whether to look for tags at all; needs a colour camera with intrinsics.
    pub tags: bool,
    /// Whether to add ICP closures between revisited keyframes.
    pub icp: bool,
    /// Metres of path each ICP candidate pair claims (icp_stitch's default is 2).
    pub closure_spacing_m: f64,
    /// Loops placed by hand (TEMP): the Map Editor's `ManualEdge` list, from `--manual-edges <file.json>`.
    pub manual_edges: Vec<mapping::loop_closure::ManualEdge>,
}

/// The tag dictionary the rigs carry.
const TAG_DICTIONARY: &str = "DICT_APRILTAG_36h11";

/// What the stage did, for the display.
#[derive(Debug, Default)]
pub struct Report {
    pub keyframes: usize,
    pub camera: Option<String>,
    pub images: usize,
    pub detections: usize,
    pub tag_factors: usize,
    pub tags_seen: usize,
    pub start: StartChoice,
    pub closures_accepted: usize,
    pub icp_pairs: usize,
    /// The largest translation any keyframe moved by, in metres.
    pub max_shift_m: f64,
    pub notes: Vec<String>,
    pub closures: Vec<mapping::loop_closure::ClosureRecord>,
    pub tried: Vec<mapping::loop_closure::ClosureRecord>,
}

/// A colour camera the tags can be seen with: its frames and its intrinsics.
struct Camera {
    image_topic: String,
    model: CameraModel,
    optical_frame: String,
}

pub fn iso_of(pose: &Pose) -> Iso {
    mapping::tf::iso(pose.translation, pose.rotation)
}

pub fn pose_of_iso(iso: &Iso) -> Pose {
    let (translation, rotation) = mapping::tf::parts(iso);
    Pose { translation, rotation }
}

/// The lidar's trajectory in odom, one sample per estimator pose.
pub fn lidar_trajectory(estimate: &Estimate) -> Vec<(f64, Iso)> {
    estimate.poses.iter().map(|sample| (sample.time, iso_of(&estimate.lidar_pose(sample)))).collect()
}

/// The first colour CompressedImage channel with a CameraInfo beside it.
fn find_camera(recording: &Recording) -> Result<Option<Camera>> {
    let channels = recording.channels()?;
    let is = |channel: &mcap::Channel, schema: &str| channel.schema.as_ref().is_some_and(|s| s.name == schema);
    let mut infos: BTreeMap<String, u16> = BTreeMap::new();
    for channel in &channels {
        if is(channel, crate::msgs::CAMERA_INFO_TYPE) {
            infos.insert(channel.topic.clone(), channel.id);
        }
    }
    let mut images: Vec<&mcap::Channel> = channels
        .iter()
        .map(|channel| channel.as_ref())
        .filter(|channel| is(channel, crate::msgs::COMPRESSED_IMAGE_TYPE) && channel.topic.contains("color"))
        .collect();
    images.sort_by(|a, b| a.topic.cmp(&b.topic));
    for channel in images {
        // /x/color/image_raw/compressed sits beside /x/color/camera_info, and
        // the recorder also writes the sibling name /x/color/image_raw/camera_info.
        let stem = channel.topic.trim_end_matches("/compressed");
        let candidates = [
            format!("{stem}/camera_info"),
            format!("{}/camera_info", stem.rsplit_once('/').map_or(stem, |(head, _)| head)),
        ];
        let Some(info_id) = candidates.iter().find_map(|name| infos.get(name)).copied() else {
            continue;
        };
        let Some(first) = recording.messages(info_id, None)?.next() else {
            continue;
        };
        let info = crate::distortion::parse_camera_info(&first?.data);
        if info.intrinsics[0] <= 0.0 {
            continue;
        }
        let mut dist = [0.0; 8];
        for (slot, value) in dist.iter_mut().zip(&info.distortion) {
            *slot = *value;
        }
        let name = info.distortion_model.to_lowercase();
        let k = info.intrinsics;
        return Ok(Some(Camera {
            image_topic: channel.topic.clone(),
            model: CameraModel {
                fx: k[0],
                skew: k[1],
                cx: k[2],
                fy: k[4],
                cy: k[5],
                dist,
                model: if name == "equidistant" || name == "fisheye" { DistortionModel::Equidistant } else { DistortionModel::Radtan },
            },
            optical_frame: info.header.frame_id,
        }));
    }
    Ok(None)
}

/// An image message with its log time in front (8 bytes, little-endian), for
/// frames whose header carries no stamp.
fn stamped_payload(payload: &[u8], log_time: u64) -> Vec<u8> {
    let mut out = Vec::with_capacity(payload.len() + 8);
    out.extend_from_slice(&log_time.to_le_bytes());
    out.extend_from_slice(payload);
    out
}

/// A CompressedImage's pixels as 8-bit grey, whatever codec it came in, and
/// its stamp in ns (the header's, else the log time `stamped_payload` put in front).
fn decode_grey(stamped: &[u8]) -> Option<(Vec<u8>, usize, usize, u64)> {
    let log_time = u64::from_le_bytes(stamped.get(..8)?.try_into().ok()?);
    let payload = &stamped[8..];
    let mut reader = crate::cdr::CdrReader::new(payload);
    let header = reader.header();
    let format = reader.string().to_ascii_lowercase();
    let bytes = reader.bytes();
    let image = match format.as_str() {
        "jpeg" | "jpg" => crate::image::decode_jpeg(&bytes),
        "jxl" | "jpegxl" => crate::image::decode_jpegxl(&bytes),
        "png" => crate::image::decode_png(&bytes),
        "webp" => crate::image::decode_webp(&bytes),
        _ => return None,
    }
    .ok()?;
    let (width, height) = (image.width, image.height);
    // Rec. 601 luma, the same weights either way round (b and r swap, g stays).
    let luma = |p: &[u8]| ((p[0] as u32 * 77 + p[1] as u32 * 150 + p[2] as u32 * 29) >> 8) as u8;
    let stamp = match header.stamp_nanos() {
        0 => log_time,
        stamp => stamp,
    };
    let channels = match image.encoding.as_str() {
        "mono8" => return Some((image.data, width, height, stamp)),
        "rgb8" | "bgr8" => 3,
        "rgba8" | "bgra8" => 4,
        _ => return None,
    };
    let grey: Vec<u8> = image.data.chunks_exact(channels).map(luma).collect();
    Some((grey, width, height, stamp))
}

/// Where the camera's optical frame sits on the lidar: camera-in-lidar from the static tree.
fn optical_in_lidar(tree: &StaticTree, lidar_frame: &str, optical_frame: &str) -> Option<Pose> {
    let root = tree.root_of(lidar_frame)?;
    let lidar_in_root = tree.pose_in(&root, lidar_frame)?;
    let optical_in_root = tree.pose_in(&root, optical_frame)?;
    Some(lidar_in_root.inverse().then(&optical_in_root))
}

/// Every colour frame through the Map Editor's tag detector, each glimpse with
/// the rig's speed from the trajectory (the motion gate) and the camera's mount
/// on the lidar. Empty without a colour camera with intrinsics.
pub fn find_tags(recording: &Recording, estimate: &Estimate, tree: &StaticTree, options: &Options, report: &mut Report, gauge: &Gauge) -> Result<Vec<TagGlimpse>> {
    let Some(camera) = find_camera(recording)? else {
        return Ok(Vec::new());
    };
    let Some(mount) = optical_in_lidar(tree, &estimate.lidar_frame, &camera.optical_frame) else {
        bail!(
            "tf does not place the camera frame {} against the lidar {}, so tags cannot be used; pass --no-tags",
            camera.optical_frame,
            estimate.lidar_frame
        );
    };
    let sensor_camera = iso_of(&mount);
    let trajectory = lidar_trajectory(estimate);
    report.camera = Some(camera.image_topic.clone());
    // decoded and searched 64 frames at a time on every core, a detector per thread
    let detect_batch = |batch: &mut Vec<Vec<u8>>, glimpses: &mut Vec<TagGlimpse>| -> Result<()> {
        use rayon::prelude::*;
        let found: Vec<Result<Vec<mapping::apriltag::Detection>>> = batch
            .par_iter()
            .map_init(
                || TagDetector::new(TAG_DICTIONARY),
                |detector, data| {
                    let detector = detector.as_mut().map_err(|error| anyhow::anyhow!("{error}"))?;
                    let Some((grey, width, height, ts)) = decode_grey(data) else {
                        return Ok(Vec::new());
                    };
                    let ts = ts as f64 * 1e-9;
                    let speed = mapping::loop_closure::speed_at(&trajectory, ts);
                    detector.detect(ts, &grey, width, height, &camera.model, options.tag_size_m, speed)
                },
            )
            .collect();
        for detections in found {
            glimpses.extend(detections?.into_iter().map(|detection| TagGlimpse { detection, sensor_camera }));
        }
        batch.clear();
        Ok(())
    };
    let mut glimpses = Vec::new();
    let mut batch = Vec::new();
    let channel = recording.channel(&camera.image_topic)?;
    for message in recording.messages(channel.id, None)? {
        let message = message?;
        report.images += 1;
        gauge.at(message.log_time);
        batch.push(stamped_payload(&message.data, message.log_time));
        if batch.len() >= 64 {
            detect_batch(&mut batch, &mut glimpses)?;
            gauge.detail(format!("{} frames, {} tag sightings", report.images, glimpses.len()));
        }
    }
    detect_batch(&mut batch, &mut glimpses)?;
    report.detections = glimpses.len();
    Ok(glimpses)
}

/// The spooled motion-compensated scans, each placed by the trajectory at its stamp.
pub struct SpoolScans<'a> {
    pub spool: &'a mut Spool,
    pub trajectory: &'a [(f64, Iso)],
}

impl ScanSource for SpoolScans<'_> {
    fn for_each_scan(&mut self, each: &mut dyn FnMut(f64, &Iso, &[[f32; 3]]) -> Result<()>) -> Result<()> {
        let trajectory = self.trajectory;
        self.spool.for_each(|log_time, data| {
            let cloud = crate::cdr::decode_point_cloud2(data)?;
            let stamp = cloud.header.stamp_nanos();
            let ts = if stamp == 0 { log_time } else { stamp } as f64 * 1e-9;
            let Some(pose) = mapping::correct::pose_at(trajectory, ts) else {
                return Ok(());
            };
            let points = crate::heatmap::cloud_points(&cloud)?;
            each(ts, &pose, &points)
        })?;
        Ok(())
    }
}

/// The pipeline's settings for post_process: the Map Editor's defaults, with
/// the command line's switches.
pub fn pipeline_options(options: &Options) -> CorrectOptions {
    let mut correct = CorrectOptions::default();
    correct.use_tags = options.tags;
    correct.stitch.closure_spacing = options.closure_spacing_m;
    correct.manual_edges = options.manual_edges.clone();
    if !options.icp {
        // no revisit is ever within reach: the start stands
        correct.stitch.icp_radius_m = 0.0;
    }
    correct
}

/// Runs the Map Editor's pipeline over the trajectory and scans and corrects
/// `estimate`'s poses in place.
pub fn solve(estimate: &mut Estimate, spool: &mut Spool, glimpses: &[TagGlimpse], options: &Options, report: &mut Report, gauge: &Gauge) -> Result<()> {
    solve_with(estimate, spool, glimpses, options, pipeline_options(options), report, gauge)
}

/// `solve` with the pipeline's settings given.
pub fn solve_with(estimate: &mut Estimate, spool: &mut Spool, glimpses: &[TagGlimpse], options: &Options, correct: CorrectOptions, report: &mut Report, gauge: &Gauge) -> Result<()> {
    let trajectory = lidar_trajectory(estimate);
    let glimpses: &[TagGlimpse] = if options.tags { glimpses } else { &[] };
    let mut scans = SpoolScans { spool, trajectory: &trajectory };
    let cancel = AtomicBool::new(false);
    // where a stretch estimated after a gap begins: joined by the seam ICP, not by odometry
    let seams: Vec<f64> = estimate.stretches.iter().skip(1).map(|range| estimate.poses[range.start].time).collect();
    let outcome = mapping::loop_closure::close_loops(
        &mut scans,
        glimpses,
        &seams,
        &correct,
        &mut |progress| gauge.detail(format!("{}: {}", progress.stage, progress.note)),
        &cancel,
    )?;
    report.keyframes = outcome.keyframes.len();
    report.tag_factors = outcome.report.tag_factors;
    report.tags_seen = outcome.report.markers.len();
    report.start = outcome.start.clone();
    report.closures_accepted = outcome.report.loops;
    report.icp_pairs = outcome.report.icp_pairs;
    report.max_shift_m = outcome.report.max_shift_m;
    report.notes = outcome.report.notes.clone();
    report.closures = outcome.closures.clone();
    report.tried = outcome.tried.clone();
    // the correction is on the world side, so it moves the IMU poses the same way it moved the lidar's
    for sample in &mut estimate.poses {
        let correction = correction_at(&outcome.keyframes, sample.time);
        let corrected = correction * iso_of(&pose_of(sample));
        let rotation = corrected.rotation.to_rotation_matrix();
        for axis in 0..3 {
            sample.pos[axis] = corrected.translation.vector[axis];
        }
        let velocity = correction.rotation * nalgebra::Vector3::new(sample.vel[0], sample.vel[1], sample.vel[2]);
        for axis in 0..3 {
            sample.vel[axis] = velocity[axis];
        }
        for row in 0..3 {
            for col in 0..3 {
                sample.rot[(row, col)] = rotation[(row, col)];
            }
        }
    }
    Ok(())
}

/// Corrects `estimate`'s poses in place: tags from the recording's colour
/// camera, scans from `spool`.
pub fn close_loops(recording: &Recording, estimate: &mut Estimate, spool: Option<&mut Spool>, tree: &StaticTree, options: &Options, gauge: &Gauge) -> Result<Report> {
    if estimate.poses.len() < 2 {
        bail!("loop closure needs a trajectory, and the estimate has {} pose(s)", estimate.poses.len());
    }
    let Some(spool) = spool else {
        bail!("loop closure reads the motion-compensated scans, and --no-deskew leaves none");
    };
    let mut report = Report::default();
    let glimpses = if options.tags { find_tags(recording, estimate, tree, options, &mut report, gauge)? } else { Vec::new() };
    solve(estimate, spool, &glimpses, options, &mut report, gauge)?;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn poses_round_trip_through_the_map_editor() {
        let pose = Pose { translation: [1.0, -2.0, 0.5], rotation: [0.0, 0.0, 0.7071068, 0.7071068] };
        let back = pose_of_iso(&iso_of(&pose));
        for i in 0..3 {
            assert!((back.translation[i] - pose.translation[i]).abs() < 1e-9);
        }
        for i in 0..4 {
            assert!((back.rotation[i] - pose.rotation[i]).abs() < 1e-6, "{back:?}");
        }
    }
}
