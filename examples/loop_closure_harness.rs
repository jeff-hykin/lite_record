//! Re-runs post_process's loop closure offline, from a cache, so the solve can
//! be iterated on in minutes rather than a full post_process per try.
//!
//!   build <recording.mcap> <cache dir>   Point-LIO per gap-free stretch, the seams joined,
//!                                        the corrected scans spooled, the tags found (read-only
//!                                        on the recording)
//!   solve <cache dir> <out dir>          the Map Editor pipeline on the cache, as post_process
//!                                        calls it; writes before/after top-down PNGs, the
//!                                        corrected trajectory and the path's closest return
//!                                        to its start
//!
//!   cargo run --release --features loop-closure --example loop_closure_harness -- build ...

use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicU64;
use std::sync::Arc;

use anyhow::{bail, Context, Result};
use lite_record::deskew::Spool;
use lite_record::loop_closure::{self, Options};
use lite_record::odometry::{self, Estimate};
use lite_record::progress::Gauge;
use mapping::loop_closure::TagGlimpse;
use mapping::tf::Iso;
use pointlio_rs::types::{M3D, V3D};
use pointlio_rs::PoseSample;

fn options() -> Options {
    // LC_MANUAL=<manual_edges.json>: post_process's --manual-edges
    let manual_edges = std::env::var("LC_MANUAL").ok().map(|path| serde_json::from_slice(&std::fs::read(path).expect("LC_MANUAL")).expect("manual edges json")).unwrap_or_default();
    Options { tag_size_m: 0.1, tags: true, icp: true, closure_spacing_m: 2.0, manual_edges }
}

#[derive(serde::Serialize, serde::Deserialize)]
struct Cache {
    lidar_frame: String,
    lidar_in_imu: [f64; 7],
    /// time, x y z, row-major rotation, velocity
    poses: Vec<(f64, [f64; 3], [f64; 9], [f64; 3])>,
    stretches: Vec<(usize, usize)>,
    gaps: Vec<(f64, f64)>,
    glimpses: Vec<(mapping::apriltag::Detection, [f64; 7])>,
}

fn seven(pose: &Iso) -> [f64; 7] {
    let (t, q) = mapping::tf::parts(pose);
    [t[0], t[1], t[2], q[0], q[1], q[2], q[3]]
}

fn from_seven(v: &[f64; 7]) -> Iso {
    mapping::tf::iso([v[0], v[1], v[2]], [v[3], v[4], v[5], v[6]])
}

fn build(recording: &Path, cache: &Path) -> Result<()> {
    std::fs::create_dir_all(cache)?;
    let file = std::fs::File::open(recording)?;
    let mapped = unsafe { memmap2::Mmap::map(&file)? };
    let summary = mcap::Summary::read(&mapped)?.context("no summary")?;
    let (lidar, imu) = odometry::find_lidar_and_imu(&summary).context("no lidar + imu")?;
    let mut spool = Spool::at(&cache.join("spool.bin"))?;
    let scans = Arc::new(AtomicU64::new(0));
    let started = std::time::Instant::now();
    let mut estimate = odometry::estimate(&mapped, &lidar, &imu, &scans, odometry::HANDHELD_MAX_VELOCITY, Some(&mut spool), None, true)?;
    eprintln!("estimate: {} poses, {} stretches, gaps {:?}, {:.0}s", estimate.poses.len(), estimate.stretches.len(), estimate.gaps, started.elapsed().as_secs_f64());
    // cached unjoined (each stretch in its own frame): solve joins them, so the seam stage is iterated on too
    let mut joined = Estimate { poses: estimate.poses.clone(), gaps: estimate.gaps.clone(), stretches: estimate.stretches.clone(), lidar_frame: estimate.lidar_frame.clone(), ..estimate_shell(&estimate) };
    lite_record::seams::join(&mut joined, &mut spool)?;
    let inspected = lite_record::fixup::inspect(&mapped)?;
    let tree = lite_record::fixup::plan(&inspected, None).tree;
    drop(mapped);
    let opened = lite_record::topics::Recording::open(recording)?;
    let mut report = loop_closure::Report::default();
    let glimpses = loop_closure::find_tags(&opened, &joined, &tree, &options(), &mut report, &Gauge::new())?;
    eprintln!("tags: {} glimpses in {} frames of {:?}", glimpses.len(), report.images, report.camera);
    let cache_data = Cache {
        lidar_frame: estimate.lidar_frame.clone(),
        lidar_in_imu: seven(&loop_closure::iso_of(&estimate.lidar_in_imu)),
        poses: estimate
            .poses
            .iter()
            .map(|s| (s.time, [s.pos[0], s.pos[1], s.pos[2]], std::array::from_fn(|i| s.rot[(i / 3, i % 3)]), [s.vel[0], s.vel[1], s.vel[2]]))
            .collect(),
        stretches: estimate.stretches.iter().map(|r| (r.start, r.end)).collect(),
        gaps: estimate.gaps.iter().map(|g| (g.at, g.seconds)).collect(),
        glimpses: glimpses.iter().map(|g| (g.detection.clone(), seven(&g.sensor_camera))).collect(),
    };
    std::fs::write(cache.join("cache.json"), serde_json::to_vec(&cache_data)?)?;
    eprintln!("cached in {:.0}s", started.elapsed().as_secs_f64());
    Ok(())
}

fn estimate_shell(estimate: &Estimate) -> Estimate {
    Estimate { poses: Vec::new(), delivery_latency_seconds: 0.0, lidar_frame: estimate.lidar_frame.clone(), path_length_metres: 0.0, rejected_scans: 0, lidar_in_imu: estimate.lidar_in_imu, gaps: Vec::new(), stretches: Vec::new() }
}

/// The cached estimate with its stretches joined at their seams (as post_process does before the loop closure).
fn load_joined(cache: &Path) -> Result<(Estimate, Vec<TagGlimpse>)> {
    let (mut estimate, glimpses) = load(cache)?;
    let mut spool = Spool::reopen(&cache.join("spool.bin"))?;
    for (index, seam) in lite_record::seams::join(&mut estimate, &mut spool)?.iter().enumerate() {
        eprintln!("seam {}: gap {:.2} s, fitness {:.2}, rmse {:.3} m, {:.2} m from the guess", index + 1, seam.gap_seconds, seam.fitness, seam.rmse_m, seam.shift_from_guess_m);
    }
    Ok((estimate, glimpses))
}

fn load(cache: &Path) -> Result<(Estimate, Vec<TagGlimpse>)> {
    let data: Cache = serde_json::from_slice(&std::fs::read(cache.join("cache.json"))?)?;
    let poses = data
        .poses
        .iter()
        .map(|(time, pos, rot, vel)| PoseSample { time: *time, pos: V3D::new(pos[0], pos[1], pos[2]), rot: M3D::from_row_slice(rot), vel: V3D::new(vel[0], vel[1], vel[2]) })
        .collect();
    let estimate = Estimate {
        poses,
        delivery_latency_seconds: 0.0,
        lidar_frame: data.lidar_frame,
        path_length_metres: 0.0,
        rejected_scans: 0,
        lidar_in_imu: loop_closure::pose_of_iso(&from_seven(&data.lidar_in_imu)),
        gaps: data.gaps.iter().map(|(at, seconds)| odometry::Gap { at: *at, seconds: *seconds }).collect(),
        stretches: data.stretches.iter().map(|(a, b)| *a..*b).collect(),
    };
    let glimpses = data.glimpses.into_iter().map(|(detection, mount)| TagGlimpse { detection, sensor_camera: from_seven(&mount) }).collect();
    Ok((estimate, glimpses))
}

/// A top-down density render of the scans placed by `trajectory` (lidar poses), 0.15 m cells, the path over it.
fn render(spool: &mut Spool, trajectory: &[(f64, Iso)], path: &Path) -> Result<()> {
    render_coloured(spool, trajectory, path, None)
}

/// `passes`: colour by two time windows (s from the start) instead of thirds: red the first, green the second, others left out.
fn render_coloured(spool: &mut Spool, trajectory: &[(f64, Iso)], path: &Path, passes: Option<[(f64, f64); 2]>) -> Result<()> {
    const CELL: f64 = 0.15;
    // density per cell in three colours by when the scan was taken: red the first third of the walk, green the
    // middle, blue the last; a wall seen on two passes and placed alike is one line of mixed colour, doubled it splits
    let (first, last) = (trajectory.first().map_or(0.0, |p| p.0), trajectory.last().map_or(1.0, |p| p.0));
    let mut counts: std::collections::HashMap<(i64, i64), [u32; 3]> = std::collections::HashMap::new();
    spool.for_each(|log_time, data| {
        let cloud = lite_record::cdr::decode_point_cloud2(data)?;
        let stamp = cloud.header.stamp_nanos();
        let ts = if stamp == 0 { log_time } else { stamp } as f64 * 1e-9;
        let Some(pose) = mapping::correct::pose_at(trajectory, ts) else { return Ok(()) };
        for p in lite_record::heatmap::cloud_points(&cloud)? {
            let q = pose * nalgebra::Point3::new(p[0] as f64, p[1] as f64, p[2] as f64);
            // above the walker's feet and below the eaves: walls, not ground or sky
            let height = q.z - pose.translation.z;
            if !(-0.8..=2.5).contains(&height) {
                continue;
            }
            let third = match passes {
                None => (((ts - first) / (last - first) * 3.0) as usize).min(2),
                Some(windows) => match windows.iter().position(|(a, b)| ts - first >= *a && ts - first <= *b) {
                    Some(index) => index,
                    None => continue,
                },
            };
            counts.entry(((q.x / CELL).floor() as i64, (q.y / CELL).floor() as i64)).or_default()[third] += 1;
        }
        Ok(())
    })?;
    let (min_x, max_x) = counts.keys().fold((i64::MAX, i64::MIN), |(a, b), k| (a.min(k.0), b.max(k.0)));
    let (min_y, max_y) = counts.keys().fold((i64::MAX, i64::MIN), |(a, b), k| (a.min(k.1), b.max(k.1)));
    let (width, height) = ((max_x - min_x + 1) as usize, (max_y - min_y + 1) as usize);
    // log density, saturating at a tenth of the busiest cell so walls stand out
    let peak = (counts.values().flat_map(|c| c.iter()).copied().max().unwrap_or(1) as f64 / 10.0).max(2.0).ln_1p();
    let mut pixels = vec![0u8; width * height * 3];
    for ((x, y), count) in &counts {
        let (px, py) = ((x - min_x) as usize, (max_y - y) as usize);
        let i = (py * width + px) * 3;
        for channel in 0..3 {
            pixels[i + channel] = ((count[channel] as f64).ln_1p() / peak * 255.0).min(255.0) as u8;
        }
    }
    for (index, (_, pose)) in trajectory.iter().enumerate() {
        let (x, y) = ((pose.translation.x / CELL).floor() as i64, (pose.translation.y / CELL).floor() as i64);
        if x < min_x || x > max_x || y < min_y || y > max_y {
            continue;
        }
        let _ = index;
        let i = (((max_y - y) as usize) * width + (x - min_x) as usize) * 3;
        pixels[i..i + 3].copy_from_slice(&[255, 0, 255]);
    }
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(std::fs::File::create(path)?), width as u32, height as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.write_header()?.write_image_data(&pixels)?;
    eprintln!("{}: {width}x{height} px, x {:.1}..{:.1} m, y {:.1}..{:.1} m", path.display(), min_x as f64 * CELL, max_x as f64 * CELL, min_y as f64 * CELL, max_y as f64 * CELL);
    Ok(())
}

/// The path's closest return to where it started, once it has been at least `away_m` from there.
fn closest_return(trajectory: &[(f64, Iso)], away_m: f64) -> Option<(f64, f64)> {
    let start = trajectory.first()?.1.translation.vector;
    let left = trajectory.iter().position(|(_, p)| (p.translation.vector - start).norm() > away_m)?;
    trajectory[left..].iter().map(|(t, p)| ((p.translation.vector - start).norm(), *t - trajectory[0].0)).min_by(|a, b| a.0.total_cmp(&b.0))
}

fn solve(cache: &Path, out: &Path) -> Result<()> {
    std::fs::create_dir_all(out)?;
    let (mut estimate, glimpses) = load_joined(cache)?;
    let mut spool = Spool::reopen(&cache.join("spool.bin"))?;
    let raw = loop_closure::lidar_trajectory(&estimate);
    if !out.join("before.png").exists() {
        render(&mut spool, &raw, &out.join("before.png"))?;
    }
    let started = std::time::Instant::now();
    let mut report = loop_closure::Report::default();
    let mut correct = loop_closure::pipeline_options(&options());
    if let Ok(patch) = std::env::var("LC_STITCH") {
        let mut value = serde_json::to_value(&correct.stitch)?;
        for (key, v) in serde_json::from_str::<serde_json::Map<String, serde_json::Value>>(&patch)? {
            value[key] = v;
        }
        correct.stitch = serde_json::from_value(value)?;
        eprintln!("experiment: stitch options {patch}");
    }
    loop_closure::solve_with(&mut estimate, &mut spool, &glimpses, &options(), correct, &mut report, &Gauge::new())?;
    eprintln!("solve: {:.0}s", started.elapsed().as_secs_f64());
    eprintln!("start: {} ({})", report.start.kind, report.start.reason);
    for note in &report.notes {
        eprintln!("  {note}");
    }
    eprintln!("{} keyframes, {} tag factors, {} closures, largest correction {:.2} m", report.keyframes, report.tag_factors, report.closures_accepted, report.max_shift_m);
    let t0 = estimate.poses[0].time;
    let mut lines = String::new();
    for c in &report.closures {
        lines += &format!("{} {:.1} {:.1} {:.3} {:.3}\n", c.from, c.first_ts - t0, c.second_ts - t0, c.fitness, c.rmse_m);
    }
    std::fs::write(out.join("closures.txt"), lines)?;
    let mut lines = String::new();
    for c in &report.tried {
        lines += &format!("{:.1} {:.1} {:.3} {:.3} {:.2}\n", c.first_ts - t0, c.second_ts - t0, c.fitness, c.rmse_m, c.yank_m);
    }
    std::fs::write(out.join("pairs.txt"), lines)?;
    let corrected = loop_closure::lidar_trajectory(&estimate);
    for (name, trajectory) in [("before", &raw), ("after", &corrected)] {
        if let Some((distance, at)) = closest_return(trajectory, 20.0) {
            eprintln!("{name}: closest return to the start {distance:.2} m (at {at:.0} s)");
        }
    }
    odometry::write_tum(&estimate, &out.join("corrected.tum"))?;
    render(&mut spool, &corrected, &out.join("after.png"))?;
    Ok(())
}

/// Re-renders a solve's corrected trajectory (its TUM, IMU poses) without solving again.
fn rerender(cache: &Path, tum: &Path, out: &Path) -> Result<()> {
    let (mut estimate, _) = load(cache)?;
    let text = std::fs::read_to_string(tum)?;
    for (sample, line) in estimate.poses.iter_mut().zip(text.lines()) {
        let v: Vec<f64> = line.split_whitespace().filter_map(|x| x.parse().ok()).collect();
        let pose = mapping::tf::iso([v[1], v[2], v[3]], [v[4], v[5], v[6], v[7]]);
        let rotation = pose.rotation.to_rotation_matrix();
        for axis in 0..3 {
            sample.pos[axis] = v[1 + axis];
            for col in 0..3 {
                sample.rot[(axis, col)] = rotation[(axis, col)];
            }
        }
    }
    let mut spool = Spool::reopen(&cache.join("spool.bin"))?;
    render(&mut spool, &loop_closure::lidar_trajectory(&estimate), out)
}

/// Two keyframes' submaps (±`half` s of scans each, in their own body frames through the raw odometry), registered
/// coarse to fine from the relative pose `tum` gives them; prints the result and writes a top-down overlay
/// (target white, source red before, green after).
fn pair(cache: &Path, tum: &Path, t1: f64, t2: f64, half: f64, out: &Path) -> Result<()> {
    let (estimate, _) = load_joined(cache)?;
    let raw = loop_closure::lidar_trajectory(&estimate);
    let t0 = raw[0].0;
    let text = std::fs::read_to_string(tum)?;
    let lidar_in_imu = loop_closure::iso_of(&estimate.lidar_in_imu);
    let corrected: Vec<(f64, Iso)> = text
        .lines()
        .map(|line| {
            let v: Vec<f64> = line.split_whitespace().filter_map(|x| x.parse().ok()).collect();
            (v[0], mapping::tf::iso([v[1], v[2], v[3]], [v[4], v[5], v[6], v[7]]) * lidar_in_imu)
        })
        .collect();
    let (a, b) = (t0 + t1, t0 + t2);
    let raw_a = mapping::correct::pose_at(&raw, a).context("t1 outside")?;
    let raw_b = mapping::correct::pose_at(&raw, b).context("t2 outside")?;
    let (mut pa, mut pb) = (Vec::new(), Vec::new());
    let mut spool = Spool::reopen(&cache.join("spool.bin"))?;
    spool.for_each(|log_time, data| {
        let cloud = lite_record::cdr::decode_point_cloud2(data)?;
        let stamp = cloud.header.stamp_nanos();
        let ts = if stamp == 0 { log_time } else { stamp } as f64 * 1e-9;
        for (center, base, sink) in [(a, raw_a, &mut pa), (b, raw_b, &mut pb)] {
            if (ts - center).abs() > half {
                continue;
            }
            let Some(pose) = mapping::correct::pose_at(&raw, ts) else { continue };
            let into = base.inverse() * pose;
            for p in lite_record::heatmap::cloud_points(&cloud)? {
                let q = into * nalgebra::Point3::new(p[0] as f64, p[1] as f64, p[2] as f64);
                sink.push([q.x, q.y, q.z]);
            }
        }
        Ok(())
    })?;
    let options = mapping::correct::StitchOptions::default();
    let target = mapping::stitch::Submap::new(mapping::stitch::o3d_voxel_downsample(&pa, options.icp_voxel_m), 0.5, 30);
    let source = mapping::stitch::o3d_voxel_downsample(&pb, options.icp_voxel_m);
    let ca = mapping::correct::pose_at(&corrected, a).context("a")?;
    let cb = mapping::correct::pose_at(&corrected, b).context("b")?;
    let guess = ca.inverse() * cb;
    let single = mapping::stitch::icp_point_to_plane(&source, &target, &guess, options.icp_max_corr_m, 30);
    let coarse = single;
    for (name, r) in [("single", single)] {
        let d = guess.inverse() * r.transform;
        eprintln!("{name}: fitness {:.3} rmse {:.3} correction t [{:.2} {:.2} {:.2}] yaw {:.2} deg", r.fitness, r.inlier_rmse, d.translation.x, d.translation.y, d.translation.z, d.rotation.euler_angles().2.to_degrees());
    }
    let (_, _, heading) = ca.rotation.euler_angles();
    eprintln!("target heading in world {:.0} deg; target {} pts, source {} pts", heading.to_degrees(), target.len(), source.len());
    // top-down overlay in the target frame, 5 cm cells, 40 m square
    let (size, cell) = (800usize, 0.05);
    let mut pixels = vec![0u8; size * size * 3];
    let plot = |p: &[f64; 3], colour: [u8; 3], pixels: &mut Vec<u8>| {
        let (x, y) = ((p[0] / cell) as i64 + size as i64 / 2, size as i64 / 2 - (p[1] / cell) as i64);
        if x >= 0 && y >= 0 && (x as usize) < size && (y as usize) < size && p[2] > -1.0 && p[2] < 2.5 {
            let i = (y as usize * size + x as usize) * 3;
            for c in 0..3 {
                pixels[i + c] = pixels[i + c].max(colour[c]);
            }
        }
    };
    for p in &target.points {
        plot(p, [200, 200, 200], &mut pixels);
    }
    for (transform, colour) in [(guess, [255u8, 0, 0]), (coarse.transform, [0, 255, 0])] {
        for p in &source {
            let q = transform * nalgebra::Point3::new(p[0], p[1], p[2]);
            plot(&[q.x, q.y, q.z], colour, &mut pixels);
        }
    }
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(std::fs::File::create(out)?), size as u32, size as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.write_header()?.write_image_data(&pixels)?;
    Ok(())
}

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.iter().map(String::as_str).collect::<Vec<_>>().as_slice() {
        ["build", recording, cache] => build(&PathBuf::from(recording), &PathBuf::from(cache)),
        ["solve", cache, out] => solve(&PathBuf::from(cache), &PathBuf::from(out)),
        ["render", cache, tum, out] => rerender(&PathBuf::from(cache), &PathBuf::from(tum), &PathBuf::from(out)),
        ["render-passes", cache, tum, out, a0, a1, b0, b1] => {
            let f = |x: &str| x.parse::<f64>().unwrap();
            let (mut estimate, _) = load_joined(&PathBuf::from(cache))?;
            if *tum != "raw" {
                let text = std::fs::read_to_string(tum)?;
                for (sample, line) in estimate.poses.iter_mut().zip(text.lines()) {
                    let v: Vec<f64> = line.split_whitespace().filter_map(|x| x.parse().ok()).collect();
                    let rotation = mapping::tf::iso([v[1], v[2], v[3]], [v[4], v[5], v[6], v[7]]).rotation.to_rotation_matrix();
                    for axis in 0..3 {
                        sample.pos[axis] = v[1 + axis];
                        for col in 0..3 {
                            sample.rot[(axis, col)] = rotation[(axis, col)];
                        }
                    }
                }
            }
            let mut spool = Spool::reopen(&PathBuf::from(cache).join("spool.bin"))?;
            render_coloured(&mut spool, &loop_closure::lidar_trajectory(&estimate), &PathBuf::from(out), Some([(f(a0), f(a1)), (f(b0), f(b1))]))
        }
        ["pair", cache, tum, t1, t2, half, out] => pair(&PathBuf::from(cache), &PathBuf::from(tum), t1.parse()?, t2.parse()?, half.parse()?, &PathBuf::from(out)),
        ["render-raw", cache, out] => {
            let (estimate, _) = load_joined(&PathBuf::from(cache))?;
            let mut spool = Spool::reopen(&PathBuf::from(cache).join("spool.bin"))?;
            render(&mut spool, &loop_closure::lidar_trajectory(&estimate), &PathBuf::from(out))
        }
        _ => bail!("usage: loop_closure_harness build <recording.mcap> <cache dir> | solve <cache dir> <out dir>"),
    }
}
