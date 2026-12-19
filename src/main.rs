use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
use lite_record::hub::{Hub, Settings};
use lite_record::sensors::SensorKind;
use lite_record::button::{self, Led};
use lite_record::{convert, heatmap, network, service, video, web};
use std::collections::BTreeMap;
use std::net::{IpAddr, SocketAddr, UdpSocket};
use std::path::{Path, PathBuf};
use std::sync::Arc;

#[derive(Parser)]
#[command(
    name = "lite_record",
    about = "Sensor recorder for handheld rigs",
    version = concat!(env!("CARGO_PKG_VERSION"), " ", env!("LR_BUILD_ID"))
)]
struct Args {
    #[arg(long, global = true, default_value_t = 8099)]
    port: u16,

    /// Defaults to every interface so a phone on the same wifi can reach it.
    #[arg(long, global = true, default_value = "0.0.0.0")]
    bind: IpAddr,

    /// Where mcap recordings are written and listed from. Without it, the saved
    /// settings say (`recordings`, beside the settings file, on a fresh install).
    #[arg(long, global = true)]
    record_dir: Option<PathBuf>,

    /// Where settings are persisted, so a reboot keeps the rig's naming,
    /// URDF and per-sensor configuration.
    #[arg(long, global = true)]
    settings_file: Option<PathBuf>,

    /// Open these sensors at startup instead of waiting for a button press.
    #[arg(long, global = true, value_delimiter = ',')]
    engage: Vec<String>,

    /// A push button between this GPIO (BCM number: 17 is header pin 11) and
    /// ground: one press starts a recording, the next stops it. Linux only.
    #[arg(long, global = true)]
    button: Option<u32>,

    /// A light that is on while recording: a kernel LED name such as ACT (the
    /// Pi's green one) or gpio:<pin> for an LED wired to a header pin.
    #[arg(long, global = true, requires = "button")]
    led: Option<Led>,

    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Subcommand)]
enum Command {
    /// Install lite_record as a boot service (systemd or launchd) with these
    /// same options, and start it now. Asks for sudo.
    #[command(name = "survive_reboot", alias = "survive-reboot")]
    SurviveReboot,

    /// Rewrite a recording in place, moving every image stream into a format
    /// Foxglove and rerun can both decode. The same work the UI's Post process
    /// button does, for a rig with no browser pointed at it.
    #[command(name = "post_process", alias = "post-process")]
    PostProcess(PostProcessArgs),

    /// Complete a recording's frame tree: correct the camera extrinsics an
    /// older recorder wrote backwards, add the URDF's joints, and append the
    /// result to /tf at 5 Hz. Prints the tree and exits non-zero if it is
    /// still disconnected.
    #[command(name = "tf_fixup", alias = "tf-fixup")]
    TfFixup {
        recording: PathBuf,

        #[arg(long)]
        urdf: Option<PathBuf>,
    },

    /// Top-down density render of a point cloud topic with the odometry path
    /// drawn over it, blue at the start and red at the end.
    Heatmap(heatmap::Options),

    /// Encode an image topic as an mp4 by piping its frames through ffmpeg.
    #[command(name = "to_video", alias = "to-video")]
    ToVideo(video::Options),

    /// Print a recording's system log (the recorder's own health, one JSON
    /// line per message), to explain gaps and drops after the fact.
    #[command(name = "system_log", alias = "system-log")]
    SystemLog {
        recording: PathBuf,

        /// Only the events (gaps, drops, clock steps, throttling, sensor
        /// errors), not the once-a-second status lines.
        #[arg(long)]
        events: bool,
    },

    /// Set up the wifi and ethernet a headless rig needs to come back on its
    /// own, and report what is wrong with what it has. Interactive with no
    /// argument. Needs root, because it writes NetworkManager's profiles. On
    /// macOS, with no argument, it sets up the lidar's ethernet address.
    Network {
        #[command(subcommand)]
        what: Option<NetworkCommand>,
    },
}

#[derive(Subcommand)]
enum NetworkCommand {
    /// Print the interfaces, the free space, and every problem found, then
    /// exit non-zero if anything is broken. Safe to run as a health check.
    Status,

    /// Save one wifi network without a menu, for setting up a fleet.
    ///
    /// The password is read from stdin, never taken as a flag: an argument
    /// would put it in argv, which any local user can read out of /proc, and
    /// in the shell history of whoever ran it.
    #[command(name = "wifi_add", alias = "wifi-add")]
    WifiAdd {
        #[arg(long)]
        ssid: String,

        /// Higher wins where more than one saved network is in range.
        /// Defaults to just above the highest already saved.
        #[arg(long)]
        priority: Option<i32>,
    },

    /// Add the ethernet profile that tries DHCP first and falls back to the
    /// lidar's static address when no DHCP server answers. On macOS, add the
    /// lidar's address as a second service on the adapter instead.
    Ethernet {
        /// Defaults to eth0 on Linux, and on macOS to the one wired adapter with a link.
        #[arg(long)]
        interface: Option<String>,
    },
}

#[derive(clap::Args)]
struct PostProcessArgs {
    recording: PathBuf,

    /// Punch each source chunk out once its replacement has been verified,
    /// so the card only has to hold the output rather than both files. This
    /// destroys the original as it goes: an interrupted run leaves the
    /// messages split across two files, and putting them back is manual.
    #[arg(long)]
    reclaim: bool,

    /// Skip the Point-LIO pass that appends /pointlio_odometry and the
    /// odom -> rig edges on /tf.
    #[arg(long)]
    no_odom: bool,

    /// A URDF whose joints join the sensors' own frame trees into one, the
    /// same as running tf_fixup first.
    #[arg(long)]
    urdf: Option<PathBuf>,

    /// The PointCloud2 topic to estimate odometry from. Found automatically
    /// when there is only one lidar.
    #[arg(long)]
    lidar_topic: Option<String>,

    /// The Imu topic that goes with --lidar-topic.
    #[arg(long)]
    imu_topic: Option<String>,

    /// Do everything except write: convert nothing, append nothing, but
    /// print the tree, its problems, and the odometry the file would get.
    #[arg(long)]
    dry_run: bool,

    /// Also write the estimated trajectory here in TUM format
    /// (`time x y z qx qy qz qw`, sensor clock), for comparing runs.
    #[arg(long)]
    trajectory: Option<PathBuf>,

    /// Shift any stream whose header stamps sit on a different clock from the
    /// rest of the file onto the file's clock, keeping the device's own
    /// spacing. A split clock is reported either way; this repairs it.
    #[arg(long)]
    fix_clocks: bool,

    /// Metres per second above which the odometry rolls a scan back as a
    /// mismatch. The default suits a rig somebody carries; a bike needs more.
    #[arg(long, default_value_t = lite_record::odometry::HANDHELD_MAX_VELOCITY)]
    max_speed: f64,

    /// Rewrite a `/tf_static` an older recorder wrote in the SDK's direction.
    /// The appended `/tf` already supersedes it for anything that keeps a
    /// history per frame, so this is only worth the rewrite for a consumer
    /// that reads `/tf_static` on its own.
    #[arg(long)]
    fix_static_tf: bool,

    /// Skip the motion-compensated copy of the lidar the odometry pass
    /// otherwise appends as /pointlio_lidar. It is roughly the size of the
    /// lidar stream again.
    #[arg(long)]
    no_deskew: bool,

    /// Run the estimator over a recording that already has odometry, and append
    /// only the corrected /pointlio_lidar clouds from it.
    ///
    /// This exists because a recording post-processed before /pointlio_lidar
    /// was a thing has no way to gain one: the corrected clouds need the states
    /// the estimator holds inside each scan, and the estimator is skipped once
    /// /pointlio_odometry is there. It appends *only* the clouds, because
    /// appending cannot remove anything — a second odometry pass would leave
    /// two full sets on the topic rather than replacing the first. The run is
    /// deterministic given the same input and --max-speed, so the clouds agree
    /// with the odometry already in the file.
    #[arg(long)]
    deskew_only: bool,

    /// Skip the raycast voxel map that otherwise appends /global_map and writes
    /// a .pc2.lcm beside the recording.
    #[arg(long)]
    no_raytrace: bool,

    /// Close loops before anything is appended: AprilTag landmarks (when the
    /// recording has a colour camera with intrinsics) and point-to-plane ICP
    /// between revisited places pull the drifting trajectory into shape, and
    /// the odometry, the tf edge and the map are written from the corrected
    /// one. Nothing gets a `_corrected` copy. Needs a fresh estimate: strip
    /// old odometry first. Desktop builds only (the solver is GTSAM).
    #[arg(long)]
    loop_closure: bool,

    /// Side length of the AprilTags in the recording, in metres.
    #[arg(long, default_value_t = 0.1)]
    tag_size: f64,

    /// With --loop-closure: skip the AprilTag stage.
    #[arg(long)]
    no_tags: bool,

    /// With --loop-closure: skip the ICP closures.
    #[arg(long)]
    no_icp: bool,

    /// With --loop-closure: metres of path each ICP candidate pair claims;
    /// smaller tries more pairs. 0 tries every pair in reach.
    #[arg(long, default_value_t = 2.0)]
    closure_spacing: f64,

    /// Append a transform even when the recording already places that frame.
    ///
    /// Off by default, because appending cannot remove: writing a second value
    /// for an edge the file already publishes leaves it with two answers and
    /// nothing saying which is meant. A consumer then has to guess, and a tf
    /// tree that interpolates slerps between them — which is what happened to
    /// `sensor_mount_link -> livox_link` in the grocery recording. Cut the old
    /// value out first instead, then run this.
    #[arg(long)]
    allow_tf_conflict: bool,
}

impl Args {
    /// The flags the installed service should be launched with. Every path is
    /// made absolute, since a service does not inherit this shell's directory.
    fn service_arguments(&self, record_dir: &Path, settings_file: &Path) -> Vec<String> {
        let mut arguments = vec![
            "--port".into(),
            self.port.to_string(),
            "--bind".into(),
            self.bind.to_string(),
            "--record-dir".into(),
            record_dir.to_string_lossy().into_owned(),
            "--settings-file".into(),
            settings_file.to_string_lossy().into_owned(),
        ];
        if !self.engage.is_empty() {
            arguments.push("--engage".into());
            arguments.push(self.engage.join(","));
        }
        if let Some(pin) = self.button {
            arguments.push("--button".into());
            arguments.push(pin.to_string());
        }
        if let Some(led) = &self.led {
            arguments.push("--led".into());
            arguments.push(led.to_string());
        }
        arguments
    }
}

fn default_settings_file() -> PathBuf {
    match std::env::var_os("HOME") {
        Some(home) => PathBuf::from(home).join(".dimos/lite_record.json"),
        None => PathBuf::from("lite_record.json"),
    }
}

/// `canonicalize` only works on paths that already exist, and the recordings
/// directory is created lazily, so fall back to joining the current directory.
fn absolute(path: &Path) -> PathBuf {
    std::fs::canonicalize(path).unwrap_or_else(|_| match std::env::current_dir() {
        Ok(directory) => directory.join(path),
        Err(_) => path.to_path_buf(),
    })
}

fn load_urdf(path: Option<&Path>) -> Result<Option<lite_record::urdf::Urdf>> {
    let Some(path) = path else {
        return Ok(None);
    };
    let xml = std::fs::read_to_string(path).with_context(|| format!("could not read {}", path.display()))?;
    Ok(Some(lite_record::urdf::parse(&xml).with_context(|| format!("{} is not a urdf", path.display()))?))
}

/// The steps that turn a fresh recording into one that is viewable, placed
/// and localised: survey it, recode the images (a rewrite, skipped when there
/// is nothing to recode), estimate odometry, append what that produced, and
/// build the map. Every step is announced with its number out of the total,
/// which is settled up front from cheap looks at the file's summary, so the
/// display never has to revise it.
fn post_process(args: &PostProcessArgs) -> Result<()> {
    use lite_record::progress::{Display, Gauge};

    let PostProcessArgs {
        recording, reclaim, no_odom, urdf, lidar_topic, imu_topic, dry_run, trajectory, fix_clocks,
        no_raytrace,
        loop_closure,
        tag_size,
        no_tags,
        no_icp,
        closure_spacing,
        fix_static_tf, max_speed, no_deskew, deskew_only, allow_tf_conflict,
    } = args;
    let (recording, reclaim, no_odom, dry_run) = (recording.as_path(), *reclaim, *no_odom, *dry_run);
    let (lidar_topic, imu_topic) = (lidar_topic.as_deref(), imu_topic.as_deref());
    let deskew_only = *deskew_only;
    // Only read by the loop-closure stage, which a build without GTSAM lacks.
    #[cfg(not(feature = "loop-closure"))]
    let _ = (tag_size, no_tags, no_icp, closure_spacing);
    let urdf = load_urdf(urdf.as_deref())?;

    // Summary-only looks, so the step count is known before anything starts.
    // Already there is a reason to skip, not to duplicate: appending cannot
    // remove the first set.
    let span = recording_span(recording)?;
    let already_deskewed = lite_record::deskew::already_present(recording)?;
    let wants_deskew = !*no_deskew && !dry_run && already_deskewed == 0;
    if deskew_only && !wants_deskew {
        anyhow::bail!(
            "--deskew-only has nothing to do: {}",
            match (*no_deskew, dry_run, already_deskewed) {
                (true, _, _) => "--no-deskew was also given".to_string(),
                (_, true, _) => "--dry-run writes nothing".to_string(),
                (_, _, count) => format!("the recording already has {count} corrected clouds"),
            }
        );
    }
    let existing_odometry = match no_odom {
        true => None,
        false => lite_record::odometry::already_present(recording)?,
    };
    let recode_needed = convert::needs_conversion(recording)? || *fix_static_tf;
    let will_recode = !dry_run && (recode_needed || *fix_clocks);
    let will_estimate = !no_odom && (existing_odometry.is_none() || deskew_only);
    let will_loop_close = *loop_closure && !dry_run;
    if will_loop_close && (!will_estimate || deskew_only) {
        anyhow::bail!(
            "--loop-closure corrects the trajectory before it is written, so it needs a fresh estimate. \
             Strip the old one first: `dtk data topic delete <file> /pointlio_odometry /pointlio_lidar /global_map --force` \
             and `mcap_edit --drop-tf-edge odom:<body>`, then run this again."
        );
    }
    #[cfg(not(feature = "loop-closure"))]
    if will_loop_close {
        anyhow::bail!(
            "this build has no loop closure: it needs GTSAM, which only builds natively. \
             Build with `cargo build --features loop-closure` inside `nix develop .#loop-closure`, \
             or run `nix run github:jeff-hykin/lite_record#loop-closure -- post_process --loop-closure ...`."
        );
    }
    let will_append = !dry_run;
    let will_map = !dry_run && !*no_raytrace && lite_record::raytrace::already_present(recording)? == 0;
    let steps = 1 + [will_recode, will_estimate, will_loop_close, will_append, will_map].iter().filter(|step| **step).count();
    let mut display = Display::new(steps);

    let gauge = Gauge::new();
    let clocks = display.step("reading the recording", span, &gauge, || {
        let size = std::fs::metadata(recording).map(|meta| meta.len()).unwrap_or(0);
        gauge.detail(format!("{:.2} GB", size as f64 / 1e9));
        lite_record::restamp::survey_path(recording, Some(&gauge))
    })?;
    display.note(format!(
        "{:.2} GB, {} streams",
        std::fs::metadata(recording).map(|meta| meta.len()).unwrap_or(0) as f64 / 1e9,
        clocks.len()
    ));
    print!("{}", lite_record::restamp::describe(&clocks));
    if already_deskewed > 0 && !*no_deskew {
        display.note(format!(
            "already carries {already_deskewed} messages on {}; not correcting again",
            lite_record::deskew::DESKEWED_TOPIC
        ));
    }
    let shifts: BTreeMap<u16, i64> = match fix_clocks {
        true => clocks
            .iter()
            .filter(|(_, clock)| clock.needs_shift())
            .map(|(id, clock)| (*id, -clock.offset_nanos))
            .collect(),
        false => BTreeMap::new(),
    };

    let reclaim = match reclaim {
        true => convert::Reclaim::AsItGoes,
        false => convert::Reclaim::No,
    };
    if will_recode {
        let progress = Arc::new(convert::Progress::default());
        let converted = display.step("recoding images and refitting camera infos", span, &progress.gauge, || {
            if !recode_needed && shifts.is_empty() {
                return Err(convert::NothingToConvert.into());
            }
            convert::in_place(recording, &progress, reclaim, &shifts)
        });
        match converted {
            Ok(report) => display.note(format!(
                "{} decoded, {} refitted, {} restamped, {} transforms inverted, {} copied, {} failed, {:.2} GB, {:.2} GB reclaimed",
                report.decoded,
                report.refitted,
                report.restamped,
                report.inverted_transforms,
                report.copied,
                report.failed,
                report.bytes as f64 / 1e9,
                report.reclaimed as f64 / 1e9,
            )),
            Err(error) if error.downcast_ref::<convert::NothingToConvert>().is_some() => {
                display.note("already viewable, nothing to convert");
            }
            Err(error) => return Err(error),
        }
    } else if dry_run && recode_needed {
        display.note("would recode images / refit camera infos (dry run)");
    }

    // The frame tree first, since the odometry describes its root.
    let file = std::fs::File::open(recording)?;
    let mapped = unsafe { memmap2::Mmap::map(&file)? };
    let inspected = lite_record::fixup::inspect(&mapped)?;
    let plan = lite_record::fixup::plan(&inspected, urdf.as_ref());
    if !no_odom && urdf.is_none() && plan.tree.roots().len() > 1 {
        display.note(format!(
            "note: the frame tree has {} roots and no --urdf was given, so the odometry will describe \
             the lidar's own link; pass --urdf now if the rig has one, since odometry cannot be re-rooted later",
            plan.tree.roots().len()
        ));
    }

    // Filled by the estimator's walk when a corrected lidar was asked for, and
    // emptied into the file after the appender is open.
    let mut spool = None;
    // the lidar topic the corrected clouds come from, named in their channel's metadata
    let mut lidar_source = String::new();
    let estimate = if !will_estimate {
        if let Some(existing) = existing_odometry.as_ref() {
            display.note(format!(
                "already carries {} messages on {}; not estimating again",
                existing.messages,
                lite_record::odometry::ODOMETRY_TOPIC
            ));
            // Odometry describes the tree's root, computed with the lidar-to-root
            // transform of the day it was written. A urdf that has since moved the
            // lidar makes those poses describe a rig that does not exist, and
            // nothing about the file looks wrong.
            if let Some((metres, radians)) = existing.geometry.as_deref().and_then(|marker| {
                let lidar = inspected
                    .frame_of_topic
                    .values()
                    .find(|frame| plan.tree.contains(frame) && frame.contains("livox"))
                    .or_else(|| inspected.frame_of_topic.values().next())?;
                lite_record::odometry::geometry_drift(marker, &plan.tree, lidar)
            }) {
                if metres > 1e-3 || radians > 1e-3 {
                    display.warn(format!(
                        "that odometry was estimated with the lidar {metres:.3} m and {:.2} deg \
                         from where this urdf puts it, so it describes a different rig — re-estimate on \
                         a copy that has no odometry yet",
                        radians.to_degrees()
                    ));
                }
            }
        }
        None
    } else {
        let summary = mcap::Summary::read(&mapped)?.context("no summary")?;
        let found = lite_record::odometry::find_lidar_and_imu(&summary);
        // Either topic given on the command line replaces the found one.
        let topics = found
            .map(|(lidar, imu)| {
                (
                    lidar_topic.map_or(lidar, str::to_string),
                    imu_topic.map_or(imu, str::to_string),
                )
            })
            .or_else(|| Some((lidar_topic?.to_string(), imu_topic?.to_string())));
        match topics {
            None => {
                let gauge = Gauge::new();
                display.step("estimating odometry", None, &gauge, || {});
                display.note("no lidar + imu pair in the recording, so no odometry to estimate");
                None
            }
            Some((lidar, imu)) => {
                lidar_source = lidar.clone();
                if wants_deskew {
                    spool = Some(lite_record::deskew::Spool::beside(recording)?);
                }
                let scans = Arc::new(std::sync::atomic::AtomicU64::new(0));
                let gauge = Gauge::new();
                let estimate = display.step(&format!("estimating odometry from {lidar} + {imu}"), span, &gauge, || {
                    lite_record::odometry::estimate(&mapped, &lidar, &imu, &scans, *max_speed, spool.as_mut(), Some(&gauge))
                })?;
                display.note(format!(
                    "{} poses, {:.1} m of path, {} scans rejected by the {} m/s cap, first scan reached the recorder {:.3} s after it began",
                    estimate.poses.len(),
                    estimate.path_length_metres,
                    estimate.rejected_scans,
                    max_speed,
                    estimate.delivery_latency_seconds
                ));
                if let Some(spool) = spool.as_ref() {
                    display.note(format!(
                        "{} motion-compensated scans -> {} ({:.2} GB){}",
                        spool.clouds(),
                        lite_record::deskew::DESKEWED_TOPIC,
                        spool.bytes() as f64 / 1e9,
                        match spool.passed_through() {
                            0 => String::new(),
                            skipped => format!(", {skipped} scan(s) the estimator could not place left out"),
                        }
                    ));
                }
                #[cfg(feature = "loop-closure")]
                let estimate = if will_loop_close {
                    let mut estimate = estimate;
                    let gauge = Gauge::new();
                    let opened = lite_record::topics::Recording::open(recording)?;
                    let options = lite_record::loop_closure::Options { tag_size_m: *tag_size, tags: !*no_tags, icp: !*no_icp, closure_spacing_m: *closure_spacing };
                    let report = display.step("closing loops", span, &gauge, || {
                        lite_record::loop_closure::close_loops(&opened, &mut estimate, spool.as_mut(), &plan.tree, &options, &gauge)
                    })?;
                    let tags = match &report.camera {
                        Some(camera) => format!(
                            "{} tag factors from {} sightings of {} tag(s) in {} frames of {camera}",
                            report.tag_factors, report.detections, report.tags_seen, report.images
                        ),
                        None if options.tags => "no colour camera with intrinsics, so no tags".to_string(),
                        None => "tags off".to_string(),
                    };
                    display.note(format!(
                        "{} keyframes; {tags}; {} ICP closures; largest correction {:.2} m",
                        report.keyframes, report.closures_accepted, report.max_shift_m
                    ));
                    estimate
                } else {
                    estimate
                };
                if let Some(path) = trajectory {
                    lite_record::odometry::write_tum(&estimate, path)?;
                    display.note(format!("trajectory -> {}", path.display()));
                }
                Some(estimate)
            }
        }
    };
    drop(mapped);

    if dry_run || (plan.new_edges.is_empty() && estimate.is_none()) {
        if let Some(spool) = spool.take() {
            spool.discard();
        }
        print!("{}", lite_record::fixup::describe(&plan, 0));
        if dry_run {
            display.note(format!(
                "dry run: would append {} static edge(s) and {} odometry poses",
                plan.new_edges.len(),
                estimate.as_ref().map_or(0, |estimate| estimate.poses.len()),
            ));
        } else if will_append {
            let gauge = Gauge::new();
            display.step("appending transforms, odometry and corrected clouds", None, &gauge, || {});
            display.note("nothing to append");
        }
        // Having nothing to append says nothing about the map: a recording that
        // already carries its odometry and clouds reaches here every time, and
        // it is exactly the one a second run is meant to add a map to.
        if will_map {
            raytrace_stage(recording, &mut display, span)?;
        }
        return Ok(());
    }
    if !plan.conflicting.is_empty() && !*allow_tf_conflict {
        print!("{}", lite_record::fixup::describe(&plan, 0));
        anyhow::bail!(
            "refusing to write {} conflicting transform(s).\nCut the old value out first (`mcap_edit --drop-tf-edge <parent>:<child>`), then run this\nagain — or pass --allow-tf-conflict to write it anyway and leave the file ambiguous.",
            plan.conflicting.len()
        );
    }
    let gauge = Gauge::new();
    let (static_messages, appended, deskewed, total) =
        display.step("appending transforms, odometry and corrected clouds", span, &gauge, || -> Result<_> {
            let mut appender = lite_record::mcap_append::Appender::open(recording)?;
            let static_messages = lite_record::fixup::append_static_transforms(
                &mut appender,
                &plan.new_edges,
                inspected.start_nanos,
                inspected.end_nanos,
            )?;
            let appended = match (&estimate, deskew_only) {
                (Some(estimate), false) => {
                    Some(lite_record::odometry::append(&mut appender, estimate, &plan.tree)?)
                }
                _ => None,
            };
            let deskewed = match (spool, &estimate) {
                (Some(spool), Some(estimate)) => {
                    gauge.detail(format!("{} corrected clouds", spool.clouds()));
                    spool.drain_into(&mut appender, &estimate.lidar_frame, &lidar_source, Some(&gauge))?
                }
                (Some(spool), None) => {
                    spool.discard();
                    0
                }
                (None, _) => 0,
            };
            gauge.detail("writing the index");
            let total = appender.finish()?;
            Ok((static_messages, appended, deskewed, total))
        })?;
    print!("{}", lite_record::fixup::describe(&plan, static_messages));
    if let Some(appended) = appended {
        display.note(format!(
            "appended {} {} messages (odom -> {}) and as many /tf edges",
            appended.odometry_messages,
            lite_record::odometry::ODOMETRY_TOPIC,
            appended.child_frame
        ));
    }
    if deskewed > 0 {
        display.note(format!("appended {deskewed} {} clouds", lite_record::deskew::DESKEWED_TOPIC));
    }
    display.note(format!("{total} messages appended to {}", recording.display()));
    if will_map {
        raytrace_stage(recording, &mut display, span)?;
    }
    Ok(())
}

/// The recording's log-time span from its statistics record, which is what
/// every step measures its progress against. None for a file without one.
fn recording_span(recording: &Path) -> Result<Option<lite_record::progress::Span>> {
    let file = std::fs::File::open(recording).with_context(|| format!("could not open {}", recording.display()))?;
    let mapped = unsafe { memmap2::Mmap::map(&file)? };
    let Some(summary) = mcap::Summary::read(&mapped)? else {
        return Ok(None);
    };
    Ok(summary.stats.as_ref().map(|stats| lite_record::progress::Span {
        start_nanos: stats.message_start_time,
        end_nanos: stats.message_end_time,
    }))
}

/// Builds the raycast voxel map and writes it back, once the clouds and poses
/// it reads are actually in the file.
///
/// This runs as its own pass rather than riding along with the estimator,
/// because it reads the motion-compensated clouds the estimator only finishes
/// writing at the append above.
fn raytrace_stage(
    recording: &Path,
    display: &mut lite_record::progress::Display,
    span: Option<lite_record::progress::Span>,
) -> Result<()> {
    use lite_record::progress::Gauge;

    let gauge = Gauge::new();
    let opened = lite_record::topics::Recording::open(recording)?;
    // A recording with no odometry has nothing to place scans by. That is a
    // reason to say so and move on, not to fail a run whose other stages worked.
    if opened.channel(lite_record::odometry::ODOMETRY_TOPIC).is_err() {
        display.step("building the voxel map", None, &gauge, || {});
        display.note(format!(
            "no {} in the recording, so there is nothing to build a map from",
            lite_record::odometry::ODOMETRY_TOPIC,
        ));
        return Ok(());
    }
    let scans = Arc::new(std::sync::atomic::AtomicU64::new(0));
    let (points, voxel_size, scans_used, unplaced, beside) =
        display.step("building the voxel map", span, &gauge, || -> Result<_> {
            let map = lite_record::raytrace::build(
                &opened,
                lite_record::deskew::DESKEWED_TOPIC,
                lite_record::record::TF_TOPIC,
                lite_record::odometry::ODOM_FRAME,
                &scans,
                Some(&gauge),
            )?;
            let (points, voxel_size, scans_used, unplaced) = (map.points(), map.voxel_size, map.scans, map.unplaced);
            gauge.detail(format!("writing {} snapshots", map.snapshot_count()));
            // The file beside the recording is written inside `write`, after
            // the last snapshot is in and the index is rebuilt: a .pc2.lcm on
            // disk always means the whole map went in.
            let beside = lite_record::raytrace::write(recording, map, None)?;
            Ok((points, voxel_size, scans_used, unplaced, beside))
        })?;
    display.note(format!(
        "{} voxels at {} m from {} scans{} -> {} and {}",
        points,
        voxel_size,
        scans_used,
        match unplaced {
            0 => String::new(),
            n => format!(", {n} scan(s) with no pose left out"),
        },
        lite_record::raytrace::GLOBAL_MAP_TOPIC,
        beside.display(),
    ));
    Ok(())
}


fn tf_fixup(recording: &Path, urdf: Option<&Path>) -> Result<()> {
    let urdf = load_urdf(urdf)?;
    let (plan, appended) = lite_record::fixup::fix(recording, urdf.as_ref())?;
    print!("{}", lite_record::fixup::describe(&plan, appended));
    if !plan.problems.is_empty() {
        std::process::exit(1);
    }
    Ok(())
}

fn sensor_named(name: &str) -> Result<SensorKind> {
    match name.trim().to_ascii_lowercase().as_str() {
        "realsense" => Ok(SensorKind::Realsense),
        "orbbec" => Ok(SensorKind::Orbbec),
        "oakd" | "oak-d" | "oak" => Ok(SensorKind::OakD),
        "livox" | "mid360" => Ok(SensorKind::Livox),
        "gps" | "bu353" | "bu-353" => Ok(SensorKind::Gps),
        other => anyhow::bail!(
            "{other:?} is not a sensor; expected realsense, orbbec, oakd, livox or gps"
        ),
    }
}

/// What DimOS Desktop hands an app's server: one JSON env var (its docs/apps.md, "dimos-app-server").
/// Unknown fields are ignored, and `secrets` is never read here.
#[derive(serde::Deserialize, Default)]
#[serde(rename_all = "camelCase")]
struct DesktopApp {
    /// The unix socket to serve HTTP on, in place of --port.
    socket: Option<PathBuf>,
    /// The app's own folder, which an update doesn't replace: the settings live here.
    data_dir: Option<PathBuf>,
}

fn desktop_app() -> Option<DesktopApp> {
    let text = std::env::var("DIMOS_APP").ok()?;
    match serde_json::from_str(&text) {
        Ok(app) => Some(app),
        Err(error) => {
            eprintln!("ignoring DIMOS_APP: {error}");
            None
        }
    }
}

/// The priority the old systemd unit gave the recorder (Nice=-10), so a capture thread isn't starved while the
/// Pi is busy. Lowering nice needs CAP_SYS_NICE or a RLIMIT_NICE that allows it (`LimitNICE=` on the service
/// manager); without either the recorder runs at normal priority and says so.
const RECORDER_NICE: libc::c_int = -10;
/// What the old system unit's OOMScoreAdjust was: the kernel kills other processes first when memory runs out.
#[cfg(target_os = "linux")]
const RECORDER_OOM_SCORE_ADJ: i32 = -500;

/// Runs before any thread starts: on Linux both priorities are per thread, and new threads inherit them.
#[cfg(unix)]
fn raise_priority() {
    // SAFETY: plain syscalls on this process, with no pointers.
    unsafe {
        if libc::setpriority(libc::PRIO_PROCESS, 0, RECORDER_NICE) != 0 {
            eprintln!(
                "warning: normal CPU priority (nice {RECORDER_NICE} refused: {})",
                std::io::Error::last_os_error()
            );
        }
        // best-effort I/O at its highest level, as the unit's IOSchedulingPriority=0 did (no privilege needed)
        #[cfg(target_os = "linux")]
        {
            const IOPRIO_WHO_PROCESS: libc::c_long = 1;
            const IOPRIO_CLASS_BEST_EFFORT: libc::c_long = 2;
            const IOPRIO_CLASS_SHIFT: libc::c_long = 13;
            let best_effort_highest = IOPRIO_CLASS_BEST_EFFORT << IOPRIO_CLASS_SHIFT;
            if libc::syscall(libc::SYS_ioprio_set, IOPRIO_WHO_PROCESS, 0, best_effort_highest) != 0 {
                eprintln!("warning: normal I/O priority ({})", std::io::Error::last_os_error());
            }
        }
    }
    // Lowering needs CAP_SYS_RESOURCE, or a privileged ancestor that set the floor (the user@ unit's OOMScoreAdjust).
    #[cfg(target_os = "linux")]
    if let Err(error) = std::fs::write("/proc/self/oom_score_adj", RECORDER_OOM_SCORE_ADJ.to_string()) {
        eprintln!("warning: normal OOM score (oom_score_adj {RECORDER_OOM_SCORE_ADJ} refused: {error})");
    }
}

fn main() -> Result<()> {
    let args = Args::parse();
    #[cfg(unix)]
    if args.command.is_none() {
        raise_priority();
    }
    tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .context("starting the async runtime")?
        .block_on(run(args))
}

async fn run(args: Args) -> Result<()> {
    let desktop = desktop_app();
    let data_dir = desktop.as_ref().and_then(|app| app.data_dir.clone());
    let settings_file = absolute(&args.settings_file.clone().unwrap_or_else(|| match &data_dir {
        Some(dir) => dir.join("settings.json"),
        None => default_settings_file(),
    }));
    // The flag wins over the saved directory; a relative saved one (a fresh install's `recordings`) sits beside
    // the settings file.
    let saved = Hub::load_settings(&settings_file);
    let record_dir = match &args.record_dir {
        Some(dir) => absolute(dir),
        None if saved.record_dir.is_relative() => {
            settings_file.parent().unwrap_or(Path::new("/")).join(&saved.record_dir)
        }
        None => saved.record_dir.clone(),
    };

    match args.command {
        Some(Command::SurviveReboot) => {
            let arguments = args.service_arguments(&record_dir, &settings_file);
            let working_directory = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("/"));
            return service::install(&arguments, &working_directory);
        }
        Some(Command::PostProcess(args)) => {
            return post_process(&args);
        }
        Some(Command::TfFixup { recording, urdf }) => {
            return tf_fixup(&recording, urdf.as_deref());
        }
        Some(Command::Heatmap(options)) => return heatmap::run(&options),
        Some(Command::ToVideo(options)) => return video::run(&options),
        Some(Command::SystemLog { recording, events }) => {
            return lite_record::system_log::print(&recording, events);
        }
        Some(Command::Network { what }) => {
            return match what {
                None => network::interactive(),
                Some(NetworkCommand::Status) => network::status(),
                Some(NetworkCommand::WifiAdd { ssid, priority }) => {
                    network::wifi_add(&ssid, priority)
                }
                Some(NetworkCommand::Ethernet { interface }) => network::ethernet(interface.as_deref()),
            };
        }
        None => {}
    }

    // Flags win over the saved settings; Desktop starts the server with none.
    let engage = if args.engage.is_empty() { saved.engage.clone() } else { args.engage.clone() };
    let button_pin = args.button.or(saved.button);
    let led = match &args.led {
        Some(led) => Some(led.clone()),
        None => saved.led.as_deref().map(str::parse::<Led>).transpose().map_err(anyhow::Error::msg)?,
    };
    let settings = Settings { record_dir, ..saved };
    let hub = Hub::new(settings, settings_file);

    for name in &engage {
        let kind = sensor_named(name)?;
        if let Err(error) = hub.engage(kind) {
            eprintln!("could not engage {}: {error:#}", kind.as_str());
        }
    }

    // Not fatal: a wrong pin or a missing permission would otherwise make
    // the service crash-loop and take the recorder down with it.
    if let Some(pin) = button_pin {
        let config = button::ButtonConfig { pin, led };
        match button::spawn(Arc::clone(&hub), &config) {
            Ok(()) => println!(
                "  record button on GPIO{pin}{}",
                config.led.as_ref().map(|led| format!(", light on {led}")).unwrap_or_default()
            ),
            Err(error) => eprintln!("warning: no record button: {error:#}"),
        }
    }

    let state = web::AppState::new(Arc::clone(&hub));
    // An mcap left unfinalised has no index and no summary, so every reader
    // rejects it. Closing the recorder on the way out is what makes ctrl-c,
    // and a service manager's SIGTERM, safe for a recording in progress.
    // The recorder is closed before the server winds down rather than after:
    // a phone left on the page holds a websocket open, and a graceful server
    // shutdown waits on that until the service manager loses patience and kills us.
    let shutdown = {
        let hub = Arc::clone(&hub);
        async move {
            termination().await;
            hub.shutdown();
        }
    };
    let serving = match desktop.and_then(|app| app.socket) {
        #[cfg(unix)]
        Some(socket) => {
            let _ = std::fs::remove_file(&socket);
            let listener = tokio::net::UnixListener::bind(&socket)
                .with_context(|| format!("binding {}", socket.display()))?;
            println!("lite_record on {} (DimOS Desktop)", socket.display());
            println!("  recordings -> {}", hub.settings().record_dir.display());
            axum::serve(listener, web::router(state)).with_graceful_shutdown(shutdown).await
        }
        #[cfg(not(unix))]
        Some(_) => anyhow::bail!("DIMOS_APP's socket needs a unix system"),
        None => {
            let address = SocketAddr::new(args.bind, args.port);
            let listener = tokio::net::TcpListener::bind(address)
                .await
                .with_context(|| format!("binding {address}"))?;
            println!("lite_record on http://{}:{}", local_address(), args.port);
            println!("  recordings -> {}", hub.settings().record_dir.display());
            axum::serve(listener, web::router(state)).with_graceful_shutdown(shutdown).await
        }
    };
    hub.shutdown();
    serving?;
    Ok(())
}

/// Ctrl-C at a terminal, or the SIGTERM a service manager sends.
async fn termination() {
    #[cfg(unix)]
    {
        let mut terminate = match tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate()) {
            Ok(signal) => signal,
            Err(_) => {
                let _ = tokio::signal::ctrl_c().await;
                return;
            }
        };
        tokio::select! {
            _ = tokio::signal::ctrl_c() => {}
            _ = terminate.recv() => {}
        }
    }
    #[cfg(not(unix))]
    {
        let _ = tokio::signal::ctrl_c().await;
    }
}

fn local_address() -> IpAddr {
    let probe = UdpSocket::bind("0.0.0.0:0")
        .and_then(|socket| {
            socket.connect("8.8.8.8:80")?;
            socket.local_addr()
        })
        .map(|address| address.ip());
    probe.unwrap_or(IpAddr::from([127, 0, 0, 1]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sensor_names_are_accepted_the_way_an_operator_would_type_them() {
        assert_eq!(sensor_named("realsense").unwrap(), SensorKind::Realsense);
        assert_eq!(sensor_named(" Livox ").unwrap(), SensorKind::Livox);
        assert_eq!(sensor_named("mid360").unwrap(), SensorKind::Livox);
        assert_eq!(sensor_named("GPS").unwrap(), SensorKind::Gps);
        assert_eq!(sensor_named("OAK-D").unwrap(), SensorKind::OakD);
        assert!(sensor_named("velodyne").is_err());
    }

    #[test]
    fn the_installed_service_gets_absolute_paths_for_every_file_it_touches() {
        let args = Args::parse_from(["lite_record"]);
        let arguments = args.service_arguments(
            Path::new("/data/recordings"),
            Path::new("/home/pi/.dimos/lite_record.json"),
        );
        assert!(arguments.contains(&"/data/recordings".to_string()));
        assert!(arguments.contains(&"/home/pi/.dimos/lite_record.json".to_string()));
        for argument in &arguments {
            if argument.starts_with('/') {
                assert!(Path::new(argument).is_absolute());
            }
        }
    }
}
