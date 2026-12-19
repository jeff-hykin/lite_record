//! The recorder's own health, written into each recording as JSON lines.
//!
//! A gap in a recording is only explainable afterwards if what the machine was
//! doing at that moment was written down too: which streams arrived, what the
//! writer shed, how far behind the disk was, CPU, temperature, throttling, and
//! whether the wall clock stepped. Everything here is read from what the hub
//! and the host monitor already count; this module only turns differences
//! between two readings into lines.
//!
//! Two kinds of line go to [`TOPIC`] as `std_msgs/String`: a `status` line once
//! a second, and an `event` line on the monitor tick after something notable
//! (a stream gap, a shed frame, a clock step, a throttle change, a sensor
//! error, or a note a sensor backend posted).

use std::collections::{BTreeMap, VecDeque};
use std::sync::Mutex;
use std::time::Duration;

use serde_json::{json, Map, Value};

use crate::record::WriterHealth;
use crate::sysmon::{Health, NetworkCounters};

pub const TOPIC: &str = "/lite_record/system_log";

/// One status line a second: fine enough to line up with a sub-second gap,
/// coarse enough that an hour of recording adds a few megabytes at most.
pub const STATUS_INTERVAL: Duration = Duration::from_secs(1);

/// The shortest silence reported as a gap. Below this, a 10 Hz lidar or a
/// 15 fps camera missing one beat is scheduling jitter, not an outage.
const MIN_GAP: Duration = Duration::from_millis(300);

/// A silence must also span this many of the stream's own periods, so a 1 Hz
/// GPS is not reported every time one fix arrives a little late.
const GAP_PERIODS: f64 = 3.0;

/// The silence that counts as a gap for a stream measured at `hz`. `None`
/// before a rate is known: a latched topic like camera_info never earns one.
pub fn gap_threshold(hz: f64) -> Option<Duration> {
    if hz <= 0.0 {
        return None;
    }
    Some(MIN_GAP.max(Duration::from_secs_f64(GAP_PERIODS / hz)))
}

/// Gaps a stream holds for the log before the oldest are forgotten. They pile
/// up only while nothing records, and none of those are wanted.
pub const MAX_PENDING_GAPS: usize = 64;

/// NTP slews a clock by at most 500 ppm, a quarter of a millisecond per
/// monitor tick, so a jump in the wall-minus-stamp offset this large is a step.
const CLOCK_STEP_THRESHOLD_NANOS: i128 = 10_000_000;

/// A burst of notes beyond this (a lidar spewing malformed packets, say)
/// keeps the newest and counts what it threw away.
const MAX_PENDING_NOTES: usize = 256;

#[derive(Debug, Clone, PartialEq)]
pub struct Note {
    pub stamp: u64,
    pub event: String,
    pub detail: String,
}

/// Notes waiting for the next monitor tick, and how many overflowed.
struct NoteQueue {
    pending: VecDeque<Note>,
    lost: u64,
}

impl NoteQueue {
    const fn new() -> Self {
        NoteQueue { pending: VecDeque::new(), lost: 0 }
    }

    fn push(&mut self, note: Note) {
        if self.pending.len() == MAX_PENDING_NOTES {
            self.pending.pop_front();
            self.lost += 1;
        }
        self.pending.push_back(note);
    }

    fn take(&mut self) -> (Vec<Note>, u64) {
        (self.pending.drain(..).collect(), std::mem::take(&mut self.lost))
    }
}

static PENDING_NOTES: Mutex<NoteQueue> = Mutex::new(NoteQueue::new());

/// Posts an event to the next system log tick. Cheap and never blocks for
/// long, so a sensor thread can call it.
pub fn note(event: &str, detail: impl Into<String>) {
    let note = Note { stamp: crate::record::now_nanos(), event: event.to_string(), detail: detail.into() };
    PENDING_NOTES.lock().unwrap().push(note);
}

/// Everything noted since the last call, plus how many were thrown away.
pub fn take_notes() -> (Vec<Note>, u64) {
    PENDING_NOTES.lock().unwrap().take()
}

/// Cumulative per-stream counts as the hub holds them.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StreamCounts {
    /// Messages the sensor delivered, recorded or not.
    pub received: u64,
    pub written: u64,
    /// Shed by the encode queue or the write queue.
    pub dropped: u64,
    pub hz: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Gap {
    pub topic: String,
    pub start: u64,
    pub end: u64,
}

/// One reading of everything the log reports, taken on a monitor tick.
#[derive(Debug, Clone, Default)]
pub struct Snapshot {
    /// The recording's own clock, see `record::now_nanos`.
    pub stamp: u64,
    pub wall: u64,
    pub health: Health,
    pub network: NetworkCounters,
    pub streams: BTreeMap<String, StreamCounts>,
    pub bytes_written: u64,
    pub writer: WriterHealth,
    pub encode_queues: Vec<usize>,
    /// Engaged sensors and the error each reports, if any.
    pub sensor_errors: BTreeMap<String, Option<String>>,
    pub gaps: Vec<Gap>,
    pub notes: Vec<Note>,
    pub notes_lost: u64,
}

impl Snapshot {
    fn clock_offset_nanos(&self) -> i128 {
        self.wall as i128 - self.stamp as i128
    }
}

/// Turns successive snapshots into log lines. One per recording.
#[derive(Default)]
pub struct SystemLog {
    previous: Option<Snapshot>,
    /// The snapshot the next status line's differences are taken from.
    status_baseline: Option<Snapshot>,
    since_status: Duration,
    slowest_batch: Duration,
    slowest_flush: Duration,
}

fn millis(duration: Duration) -> f64 {
    crate::sysmon::rounded(duration.as_secs_f64() * 1000.0, 1)
}

/// One event line; `fields` (an object) are merged in beside kind, t and event.
pub fn event_line(stamp: u64, event: &str, fields: Value) -> String {
    let mut line = Map::new();
    line.insert("kind".into(), json!("event"));
    line.insert("t".into(), json!(stamp));
    line.insert("event".into(), json!(event));
    if let Value::Object(fields) = fields {
        line.extend(fields);
    }
    Value::Object(line).to_string()
}

impl SystemLog {
    /// Folds in one tick's snapshot and returns the lines to write, events first.
    pub fn observe(&mut self, snapshot: Snapshot, elapsed: Duration) -> Vec<String> {
        let mut lines = Vec::new();
        self.slowest_batch = self.slowest_batch.max(snapshot.writer.slowest_batch);
        self.slowest_flush = self.slowest_flush.max(snapshot.writer.slowest_flush);

        for gap in &snapshot.gaps {
            lines.push(event_line(snapshot.stamp, "stream_gap", json!({
                "topic": gap.topic,
                "start": gap.start,
                "end": gap.end,
                "seconds": crate::sysmon::rounded(gap.end.saturating_sub(gap.start) as f64 / 1e9, 3),
            })));
        }
        for note in &snapshot.notes {
            lines.push(event_line(note.stamp, &note.event, json!({ "detail": note.detail })));
        }
        if snapshot.notes_lost > 0 {
            lines.push(event_line(snapshot.stamp, "notes_lost", json!({ "count": snapshot.notes_lost })));
        }
        if let Some(previous) = &self.previous {
            lines.extend(self.events_since(previous, &snapshot));
        }

        self.since_status += elapsed;
        match &self.status_baseline {
            None => {
                self.status_baseline = Some(snapshot.clone());
                self.since_status = Duration::ZERO;
            }
            Some(baseline) if self.since_status >= STATUS_INTERVAL => {
                lines.push(self.status_line(baseline, &snapshot));
                self.status_baseline = Some(snapshot.clone());
                self.since_status = Duration::ZERO;
                self.slowest_batch = Duration::ZERO;
                self.slowest_flush = Duration::ZERO;
            }
            Some(_) => {}
        }
        self.previous = Some(snapshot);
        lines
    }

    fn events_since(&self, previous: &Snapshot, current: &Snapshot) -> Vec<String> {
        let mut lines = Vec::new();
        let stamp = current.stamp;

        let mut dropped = Map::new();
        for (topic, counts) in &current.streams {
            let before = previous.streams.get(topic).map(|counts| counts.dropped).unwrap_or(0);
            if counts.dropped > before {
                dropped.insert(topic.clone(), json!(counts.dropped - before));
            }
        }
        if !dropped.is_empty() {
            lines.push(event_line(stamp, "frames_dropped", json!({ "topics": dropped })));
        }

        let step = current.clock_offset_nanos() - previous.clock_offset_nanos();
        if step.abs() > CLOCK_STEP_THRESHOLD_NANOS {
            lines.push(event_line(stamp, "wall_clock_step", json!({
                "step_ms": crate::sysmon::rounded(step as f64 / 1e6, 1),
                "wall": current.wall,
            })));
        }

        let throttle_word = |snapshot: &Snapshot| snapshot.health.throttle.map(|throttle| throttle.raw);
        if throttle_word(current) != throttle_word(previous) {
            if let Some(throttle) = current.health.throttle {
                lines.push(event_line(stamp, "throttle_changed", json!({
                    "throttle": format!("{:#x}", throttle.raw),
                    "warning": throttle.warning(),
                })));
            }
        }

        for (sensor, error) in &current.sensor_errors {
            if previous.sensor_errors.get(sensor) != Some(error) {
                lines.push(event_line(stamp, "sensor_status", json!({ "sensor": sensor, "error": error })));
            }
        }
        for sensor in previous.sensor_errors.keys() {
            if !current.sensor_errors.contains_key(sensor) {
                lines.push(event_line(stamp, "sensor_disengaged", json!({ "sensor": sensor })));
            }
        }
        lines
    }

    fn status_line(&self, baseline: &Snapshot, current: &Snapshot) -> String {
        let interval = current.stamp.saturating_sub(baseline.stamp) as f64 / 1e9;
        let mut streams = Map::new();
        for (topic, counts) in &current.streams {
            let before = baseline.streams.get(topic).copied().unwrap_or_default();
            streams.insert(topic.clone(), json!({
                "received": counts.received.saturating_sub(before.received),
                "written": counts.written.saturating_sub(before.written),
                "dropped": counts.dropped.saturating_sub(before.dropped),
                "hz": crate::sysmon::rounded(counts.hz, 1),
            }));
        }
        let mut interfaces = Map::new();
        for (name, counters) in &current.network.interfaces {
            let before = baseline.network.interfaces.get(name).copied().unwrap_or_default();
            interfaces.insert(name.clone(), json!({
                "rx_packets": counters.rx_packets.saturating_sub(before.rx_packets),
                "rx_errors": counters.rx_errors.saturating_sub(before.rx_errors),
                "rx_dropped": counters.rx_dropped.saturating_sub(before.rx_dropped),
            }));
        }
        let health = &current.health;
        let bytes = current.bytes_written.saturating_sub(baseline.bytes_written);
        json!({
            "kind": "status",
            "t": current.stamp,
            "interval_s": crate::sysmon::rounded(interval, 3),
            "streams": streams,
            "write_bytes_per_s": if interval > 0.0 { (bytes as f64 / interval).round() } else { 0.0 },
            "write_queue": current.writer.queued,
            "write_queue_bytes": current.writer.queued_bytes,
            "slowest_batch_ms": millis(self.slowest_batch),
            "slowest_flush_ms": millis(self.slowest_flush),
            "encode_queues": current.encode_queues,
            "disk_free_bytes": health.disk_free_bytes,
            "cpu_percent": crate::sysmon::rounded(health.cpu_busy * 100.0, 1),
            "cores_percent": health.cpu_cores.iter().map(|busy| crate::sysmon::rounded(busy * 100.0, 1)).collect::<Vec<_>>(),
            "load_one_minute": health.load_one_minute,
            "memory_used_bytes": health.memory_used_bytes,
            "memory_total_bytes": health.memory_total_bytes,
            "temperature_c": health.temperature_celsius.map(|celsius| crate::sysmon::rounded(celsius, 1)),
            "throttle": health.throttle.map(|throttle| format!("{:#x}", throttle.raw)),
            "clock_offset_ms": crate::sysmon::rounded(current.clock_offset_nanos() as f64 / 1e6, 1),
            "udp_in_errors": current.network.udp_in_errors.saturating_sub(baseline.network.udp_in_errors),
            "udp_receive_buffer_errors": current.network.udp_receive_buffer_errors
                .saturating_sub(baseline.network.udp_receive_buffer_errors),
            "interfaces": interfaces,
        })
        .to_string()
    }
}

/// Prints a recording's system log, one JSON line per message. With
/// `events_only`, status lines are left out.
pub fn print(recording: &std::path::Path, events_only: bool) -> anyhow::Result<()> {
    use anyhow::Context;
    let file = std::fs::File::open(recording).with_context(|| format!("opening {}", recording.display()))?;
    // SAFETY: the file is only read, and a recording being written is appended
    // to, never truncated, so the mapped bytes stay valid.
    let bytes = unsafe { memmap2::Mmap::map(&file) }?;
    let mut found = false;
    for message in mcap::MessageStream::new(&bytes)? {
        let message = message?;
        if message.channel.topic != TOPIC {
            continue;
        }
        found = true;
        let line = crate::cdr::CdrReader::new(&message.data).string();
        if events_only && line.contains("\"kind\":\"status\"") {
            continue;
        }
        println!("{line}");
    }
    if !found {
        anyhow::bail!("{} has no {TOPIC} topic (recorded before the system log existed?)", recording.display());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sysmon::{InterfaceCounters, Throttle};

    const SECOND: u64 = 1_000_000_000;
    const TICK: Duration = Duration::from_millis(500);

    fn parsed(line: &str) -> Value {
        serde_json::from_str(line).unwrap()
    }

    fn snapshot_at(stamp: u64) -> Snapshot {
        Snapshot { stamp, wall: stamp, ..Snapshot::default() }
    }

    fn with_stream(mut snapshot: Snapshot, topic: &str, received: u64, written: u64, dropped: u64) -> Snapshot {
        snapshot.streams.insert(topic.into(), StreamCounts { received, written, dropped, hz: 10.0 });
        snapshot
    }

    #[test]
    fn a_gap_needs_both_the_floor_and_three_periods() {
        assert_eq!(gap_threshold(0.0), None);
        assert_eq!(gap_threshold(200.0), Some(MIN_GAP));
        assert_eq!(gap_threshold(10.0), Some(MIN_GAP));
        assert_eq!(gap_threshold(1.0), Some(Duration::from_secs(3)));
    }

    #[test]
    fn a_status_line_holds_the_differences_over_one_interval() {
        let mut log = SystemLog::default();
        let mut first = with_stream(snapshot_at(10 * SECOND), "/livox/points", 100, 90, 1);
        first.bytes_written = 1_000;
        first.network.udp_receive_buffer_errors = 5;
        first.network.interfaces.insert("eth0".into(), InterfaceCounters { rx_packets: 10, rx_errors: 0, rx_dropped: 2 });
        assert!(log.observe(first, TICK).is_empty(), "the first tick only sets the baseline");

        let mut half = with_stream(snapshot_at(10 * SECOND + SECOND / 2), "/livox/points", 105, 95, 1);
        half.bytes_written = 1_500;
        half.writer.slowest_flush = Duration::from_millis(40);
        assert!(log.observe(half, TICK).is_empty(), "no status line before an interval has passed");

        let mut second = with_stream(snapshot_at(11 * SECOND), "/livox/points", 110, 100, 1);
        second.bytes_written = 3_000;
        second.writer.queued = 7;
        second.writer.slowest_flush = Duration::from_millis(15);
        second.network.udp_receive_buffer_errors = 8;
        second.network.interfaces.insert("eth0".into(), InterfaceCounters { rx_packets: 30, rx_errors: 0, rx_dropped: 4 });
        let lines = log.observe(second, TICK);
        assert_eq!(lines.len(), 1);
        let status = parsed(&lines[0]);
        assert_eq!(status["kind"], "status");
        assert_eq!(status["interval_s"], 1.0);
        assert_eq!(status["streams"]["/livox/points"]["received"], 10);
        assert_eq!(status["streams"]["/livox/points"]["written"], 10);
        assert_eq!(status["streams"]["/livox/points"]["dropped"], 0);
        assert_eq!(status["write_bytes_per_s"], 2_000.0);
        assert_eq!(status["write_queue"], 7);
        // The slowest flush of the whole interval, not just of the last tick.
        assert_eq!(status["slowest_flush_ms"], 40.0);
        assert_eq!(status["udp_receive_buffer_errors"], 3);
        assert_eq!(status["interfaces"]["eth0"]["rx_packets"], 20);
        assert_eq!(status["interfaces"]["eth0"]["rx_dropped"], 2);
    }

    #[test]
    fn gaps_and_drops_become_events() {
        let mut log = SystemLog::default();
        log.observe(with_stream(snapshot_at(SECOND), "/livox/imu", 0, 0, 0), TICK);
        let mut next = with_stream(snapshot_at(SECOND + SECOND / 2), "/livox/imu", 100, 97, 3);
        next.gaps.push(Gap { topic: "/livox/imu".into(), start: SECOND, end: SECOND + 800_000_000 });
        let events: Vec<Value> = log.observe(next, TICK).iter().map(|line| parsed(line)).collect();
        let gap = events.iter().find(|line| line["event"] == "stream_gap").unwrap();
        assert_eq!(gap["topic"], "/livox/imu");
        assert_eq!(gap["seconds"], 0.8);
        let dropped = events.iter().find(|line| line["event"] == "frames_dropped").unwrap();
        assert_eq!(dropped["topics"]["/livox/imu"], 3);
    }

    #[test]
    fn a_wall_clock_step_is_an_event_and_a_steady_offset_is_not() {
        let mut log = SystemLog::default();
        let mut start = snapshot_at(SECOND);
        start.wall = SECOND + 5;
        log.observe(start, TICK);
        let mut steady = snapshot_at(2 * SECOND);
        steady.wall = 2 * SECOND + 5;
        let lines = log.observe(steady, TICK);
        assert!(lines.iter().all(|line| !line.contains("wall_clock_step")), "{lines:?}");

        let mut stepped = snapshot_at(3 * SECOND);
        stepped.wall = 3 * SECOND + 5 + 1_260 * SECOND;
        let lines = log.observe(stepped, TICK);
        let step = lines.iter().map(|line| parsed(line)).find(|line| line["event"] == "wall_clock_step").unwrap();
        assert_eq!(step["step_ms"], 1_260_000.0);
    }

    #[test]
    fn throttle_and_sensor_changes_are_events_once() {
        let mut log = SystemLog::default();
        let mut start = snapshot_at(SECOND);
        start.health.throttle = Some(Throttle::from_word(0));
        start.sensor_errors.insert("livox".into(), None);
        start.sensor_errors.insert("orbbec".into(), None);
        log.observe(start.clone(), TICK);

        let mut changed = start.clone();
        changed.stamp = 2 * SECOND;
        changed.wall = 2 * SECOND;
        changed.health.throttle = Some(Throttle::from_word(0x50005));
        changed.sensor_errors.insert("livox".into(), Some("stopped producing: /livox/points".into()));
        changed.sensor_errors.remove("orbbec");
        let events: Vec<Value> = log.observe(changed.clone(), TICK).iter().map(|line| parsed(line)).collect();
        let throttle = events.iter().find(|line| line["event"] == "throttle_changed").unwrap();
        assert_eq!(throttle["throttle"], "0x50005");
        let sensor = events.iter().find(|line| line["event"] == "sensor_status").unwrap();
        assert_eq!(sensor["sensor"], "livox");
        assert!(events.iter().any(|line| line["event"] == "sensor_disengaged" && line["sensor"] == "orbbec"));

        changed.stamp = 3 * SECOND;
        changed.wall = 3 * SECOND;
        let again = log.observe(changed, TICK);
        assert!(again.iter().all(|line| !line.contains("\"event\"")), "{again:?}");
    }

    #[test]
    fn notes_are_written_with_their_own_stamp() {
        let mut log = SystemLog::default();
        let mut snapshot = snapshot_at(5 * SECOND);
        snapshot.notes.push(Note { stamp: 4 * SECOND, event: "livox".into(), detail: "lidar configured".into() });
        snapshot.notes_lost = 2;
        let lines: Vec<Value> = log.observe(snapshot, TICK).iter().map(|line| parsed(line)).collect();
        assert_eq!(lines[0]["event"], "livox");
        assert_eq!(lines[0]["t"], 4 * SECOND);
        assert_eq!(lines[0]["detail"], "lidar configured");
        assert_eq!(lines[1]["event"], "notes_lost");
        assert_eq!(lines[1]["count"], 2);
    }

    #[test]
    fn a_full_note_queue_keeps_the_newest_and_counts_the_rest() {
        let mut queue = NoteQueue::new();
        for index in 0..MAX_PENDING_NOTES + 3 {
            queue.push(Note { stamp: index as u64, event: "packet".into(), detail: String::new() });
        }
        let (notes, lost) = queue.take();
        assert_eq!(notes.len(), MAX_PENDING_NOTES);
        assert_eq!(notes[0].stamp, 3);
        assert_eq!(lost, 3);
        assert_eq!(queue.take(), (Vec::new(), 0));
    }
}
