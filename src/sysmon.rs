//! Cheap host health sampling for the web monitor.
//!
//! Everything here reads sysfs or /proc rather than shelling out, because the
//! monitor ticks at 5 Hz and forking `vcgencmd` twenty times a second would
//! itself be a measurable share of a Pi's CPU. The one exception is the
//! throttle word, which has no sysfs equivalent on older firmware.

use std::collections::VecDeque;
use std::path::Path;
use std::time::{Duration, Instant};

use serde::Serialize;

/// How often the host is read. A busy fraction measured over a shorter window
/// than this is mostly scheduler noise, which is what made the core bars flick
/// between empty and full several times a second.
pub const SAMPLE_INTERVAL: Duration = Duration::from_millis(500);

/// One charted point per second, kept for four minutes. The whole series is
/// resent on the second it changes, so it has to stay small.
pub const HISTORY_INTERVAL: Duration = Duration::from_secs(1);
pub const HISTORY_POINTS: usize = 240;

/// Raspberry Pi firmware throttle bits, as reported by `vcgencmd get_throttled`
/// and by the mailbox sysfs node. The low half is "now", the high half is
/// "since boot".
const UNDERVOLTAGE_NOW: u32 = 1 << 0;
const FREQ_CAPPED_NOW: u32 = 1 << 1;
const THROTTLED_NOW: u32 = 1 << 2;
const SOFT_TEMP_LIMIT_NOW: u32 = 1 << 3;
const UNDERVOLTAGE_EVER: u32 = 1 << 16;
const THROTTLED_EVER: u32 = 1 << 18;

#[derive(Debug, Clone, Serialize, Default)]
pub struct Health {
    /// Whole-machine busy fraction over the last sample interval, 0..1.
    pub cpu_busy: f64,
    /// Per-core busy fractions, so a pinned capture thread is visible even when
    /// the average looks idle.
    pub cpu_cores: Vec<f64>,
    pub load_one_minute: f64,
    pub memory_used_bytes: u64,
    pub memory_total_bytes: u64,
    pub temperature_celsius: Option<f64>,
    pub throttle: Option<Throttle>,
    /// Free space where recordings are being written.
    pub disk_free_bytes: Option<u64>,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq, Default)]
pub struct Throttle {
    pub raw: u32,
    pub undervoltage_now: bool,
    pub undervoltage_ever: bool,
    pub frequency_capped: bool,
    pub throttled_now: bool,
    pub throttled_ever: bool,
    pub soft_temperature_limit: bool,
}

impl Throttle {
    pub fn from_word(raw: u32) -> Self {
        Throttle {
            raw,
            undervoltage_now: raw & UNDERVOLTAGE_NOW != 0,
            undervoltage_ever: raw & UNDERVOLTAGE_EVER != 0,
            frequency_capped: raw & FREQ_CAPPED_NOW != 0,
            throttled_now: raw & THROTTLED_NOW != 0,
            throttled_ever: raw & THROTTLED_EVER != 0,
            soft_temperature_limit: raw & SOFT_TEMP_LIMIT_NOW != 0,
        }
    }

    /// The one line the UI shows. `None` means nothing is wrong.
    pub fn warning(&self) -> Option<String> {
        if self.undervoltage_now {
            return Some(
                "undervoltage right now: the power supply cannot hold 5V, frames will be dropped"
                    .into(),
            );
        }
        if self.throttled_now {
            return Some("cpu is being throttled right now".into());
        }
        if self.soft_temperature_limit {
            return Some("cpu is at its soft temperature limit".into());
        }
        if self.undervoltage_ever {
            return Some("undervoltage happened earlier in this boot".into());
        }
        if self.throttled_ever {
            return Some("cpu was throttled earlier in this boot".into());
        }
        None
    }
}

/// `vcgencmd get_throttled` prints exactly `throttled=0x50005`.
pub fn parse_throttled_output(text: &str) -> Option<u32> {
    let value = text.trim().strip_prefix("throttled=")?;
    let digits = value.strip_prefix("0x").unwrap_or(value);
    u32::from_str_radix(digits, 16).ok()
}

/// Sums the jiffy columns of a /proc/stat line into (busy, total).
fn parse_stat_line(line: &str) -> Option<(u64, u64)> {
    let mut fields = line.split_whitespace();
    let label = fields.next()?;
    if !label.starts_with("cpu") {
        return None;
    }
    let jiffies: Vec<u64> = fields.filter_map(|field| field.parse().ok()).collect();
    if jiffies.len() < 4 {
        return None;
    }
    let total: u64 = jiffies.iter().sum();
    // Column 3 is idle and column 4 is iowait; iowait still means the core is
    // available, so it does not count as busy.
    let idle = jiffies[3] + jiffies.get(4).copied().unwrap_or(0);
    Some((total.saturating_sub(idle), total))
}

/// Busy and total jiffies from one reading of one cpu line. A percentage is
/// the difference between two of these, never one on its own.
pub type CpuJiffies = (u64, u64);

/// Parses the whole of /proc/stat into the aggregate line plus one entry per
/// core, in core order.
pub fn parse_proc_stat(text: &str) -> (Option<CpuJiffies>, Vec<CpuJiffies>) {
    let mut total = None;
    let mut cores = Vec::new();
    for line in text.lines() {
        let Some(sample) = parse_stat_line(line) else {
            continue;
        };
        if line.starts_with("cpu ") {
            total = Some(sample);
        } else {
            cores.push(sample);
        }
    }
    (total, cores)
}

pub fn parse_meminfo(text: &str) -> (u64, u64) {
    let mut total_kb = 0u64;
    let mut available_kb = 0u64;
    for line in text.lines() {
        let Some((key, rest)) = line.split_once(':') else {
            continue;
        };
        let Some(value) = rest.split_whitespace().next().and_then(|v| v.parse().ok()) else {
            continue;
        };
        match key {
            "MemTotal" => total_kb = value,
            "MemAvailable" => available_kb = value,
            _ => {}
        }
    }
    let total = total_kb * 1024;
    (total.saturating_sub(available_kb * 1024), total)
}

/// CPU percentages are a difference between two readings, so the sampler holds
/// the previous one.
#[derive(Default)]
pub struct Sampler {
    previous_total: Option<CpuJiffies>,
    previous_cores: Vec<CpuJiffies>,
    /// Reading the throttle word costs a fork, so it is refreshed far more
    /// slowly than the 5 Hz the rest of the monitor runs at.
    last_throttle_check: Option<Instant>,
    cached_throttle: Option<Throttle>,
}

fn busy_fraction(previous: (u64, u64), current: (u64, u64)) -> f64 {
    let busy = current.0.saturating_sub(previous.0) as f64;
    let total = current.1.saturating_sub(previous.1) as f64;
    if total <= 0.0 {
        return 0.0;
    }
    (busy / total).clamp(0.0, 1.0)
}

impl Sampler {
    pub fn sample(&mut self, record_dir: &Path) -> Health {
        let mut health = Health::default();

        if let Ok(text) = std::fs::read_to_string("/proc/stat") {
            let (total, cores) = parse_proc_stat(&text);
            if let (Some(previous), Some(current)) = (self.previous_total, total) {
                health.cpu_busy = busy_fraction(previous, current);
            }
            if self.previous_cores.len() == cores.len() {
                health.cpu_cores = self
                    .previous_cores
                    .iter()
                    .zip(&cores)
                    .map(|(previous, current)| busy_fraction(*previous, *current))
                    .collect();
            }
            self.previous_total = total;
            self.previous_cores = cores;
        }

        if let Ok(text) = std::fs::read_to_string("/proc/loadavg") {
            health.load_one_minute = text
                .split_whitespace()
                .next()
                .and_then(|field| field.parse().ok())
                .unwrap_or(0.0);
        }

        if let Ok(text) = std::fs::read_to_string("/proc/meminfo") {
            let (used, total) = parse_meminfo(&text);
            health.memory_used_bytes = used;
            health.memory_total_bytes = total;
        }

        health.temperature_celsius = read_temperature();
        health.throttle = self.throttle();
        health.disk_free_bytes = free_bytes(record_dir);
        health
    }

    fn throttle(&mut self) -> Option<Throttle> {
        let stale = self
            .last_throttle_check
            .is_none_or(|when| when.elapsed().as_secs() >= 2);
        if stale {
            self.last_throttle_check = Some(Instant::now());
            self.cached_throttle = read_throttle();
        }
        self.cached_throttle
    }
}

/// An exponential moving average. `weight` is the share of each new reading
/// that is taken; the rest is carried over from what came before.
#[derive(Debug, Clone)]
pub struct Ema {
    weight: f64,
    value: Option<f64>,
}

impl Ema {
    pub fn new(weight: f64) -> Self {
        Ema { weight, value: None }
    }

    pub fn push(&mut self, sample: f64) -> f64 {
        let next = match self.value {
            // The first reading is taken whole, so a fresh process shows the
            // truth immediately rather than climbing out of zero.
            None => sample,
            Some(previous) => previous + (sample - previous) * self.weight,
        };
        self.value = Some(next);
        next
    }

    pub fn value(&self) -> Option<f64> {
        self.value
    }
}

/// Reports the median of the last few readings. A thermal zone produces the
/// occasional single-sample spike, and a median drops it outright where an
/// average would smear it across the next several seconds.
#[derive(Debug, Clone)]
pub struct Median {
    window: VecDeque<f64>,
    capacity: usize,
}

impl Median {
    pub fn new(capacity: usize) -> Self {
        Median { window: VecDeque::new(), capacity: capacity.max(1) }
    }

    pub fn push(&mut self, sample: f64) -> f64 {
        if self.window.len() == self.capacity {
            self.window.pop_front();
        }
        self.window.push_back(sample);
        let mut sorted: Vec<f64> = self.window.iter().copied().collect();
        sorted.sort_by(|left, right| left.partial_cmp(right).unwrap());
        sorted[sorted.len() / 2]
    }
}

pub fn rounded(value: f64, places: u32) -> f64 {
    let scale = 10f64.powi(places as i32);
    (value * scale).round() / scale
}

/// The charted series, oldest point first. Held on the server rather than
/// accumulated in the browser so a page opened just now still draws the last
/// four minutes instead of an empty box.
#[derive(Debug, Clone, Serialize, Default)]
pub struct History {
    /// Bumped once per appended point, so a socket can skip resending a series
    /// that has not moved.
    pub revision: u64,
    pub interval_seconds: f64,
    pub cpu_percent: Vec<f64>,
    /// Empty when the machine exposes no thermal zone at all.
    pub temperature_celsius: Vec<f64>,
    pub memory_percent: Vec<f64>,
    pub cores_percent: Vec<Vec<f64>>,
}

impl History {
    fn push_capped(series: &mut Vec<f64>, value: f64) {
        if series.len() == HISTORY_POINTS {
            series.remove(0);
        }
        series.push(value);
    }

    fn append(&mut self, health: &Health) {
        self.revision += 1;
        self.interval_seconds = HISTORY_INTERVAL.as_secs_f64();
        Self::push_capped(&mut self.cpu_percent, rounded(health.cpu_busy * 100.0, 1));
        let memory = if health.memory_total_bytes > 0 {
            health.memory_used_bytes as f64 / health.memory_total_bytes as f64 * 100.0
        } else {
            0.0
        };
        Self::push_capped(&mut self.memory_percent, rounded(memory, 1));
        if let Some(celsius) = health.temperature_celsius {
            Self::push_capped(&mut self.temperature_celsius, rounded(celsius, 1));
        }
        self.cores_percent.resize(health.cpu_cores.len(), Vec::new());
        for (series, busy) in self.cores_percent.iter_mut().zip(&health.cpu_cores) {
            Self::push_capped(series, rounded(busy * 100.0, 1));
        }
    }
}

/// Samples the host on a fixed cadence, smooths what it reads, and keeps the
/// recent past for the charts.
///
/// This exists because the raw numbers are unreadable: a 200 ms busy fraction
/// swings the full range several times a second, and a thermal zone jitters by
/// a degree or two between consecutive reads. It also fixes a real bug — the
/// sampler holds the previous /proc/stat reading, so two browsers each asking
/// for health on their own tick used to halve each other's measurement window.
pub struct Monitor {
    sampler: Sampler,
    cpu: Ema,
    cores: Vec<Ema>,
    temperature_spikes: Median,
    temperature: Ema,
    history: History,
    since_history: Duration,
    latest: Health,
    /// The same reading before smoothing, for the system log: a half-second
    /// spike is what explains a dropped frame, and smoothing hides it.
    latest_raw: Health,
}

impl Default for Monitor {
    fn default() -> Self {
        Monitor {
            sampler: Sampler::default(),
            // Roughly a two-second time constant at the sampling cadence:
            // slow enough to read, fast enough that engaging a camera shows up
            // before the operator wonders whether the click landed.
            cpu: Ema::new(0.25),
            cores: Vec::new(),
            temperature_spikes: Median::new(5),
            temperature: Ema::new(0.15),
            history: History::default(),
            since_history: Duration::ZERO,
            latest: Health::default(),
            latest_raw: Health::default(),
        }
    }
}

impl Monitor {
    /// Reads the host once and folds the reading into the smoothed values.
    /// `elapsed` is the time since the previous tick, which is what decides
    /// when a history point is due.
    pub fn tick(&mut self, record_dir: &Path, elapsed: Duration) {
        let mut health = self.sampler.sample(record_dir);
        self.latest_raw = health.clone();

        health.cpu_busy = self.cpu.push(health.cpu_busy);
        self.cores.resize_with(health.cpu_cores.len(), || Ema::new(0.25));
        for (average, busy) in self.cores.iter_mut().zip(health.cpu_cores.iter_mut()) {
            *busy = average.push(*busy);
        }
        if let Some(celsius) = health.temperature_celsius {
            let despiked = self.temperature_spikes.push(celsius);
            health.temperature_celsius = Some(self.temperature.push(despiked));
        }

        self.latest = health;
        self.since_history += elapsed;
        if self.since_history >= HISTORY_INTERVAL {
            self.since_history = Duration::ZERO;
            self.history.append(&self.latest);
        }
    }

    pub fn health(&self) -> Health {
        self.latest.clone()
    }

    pub fn history(&self) -> History {
        self.history.clone()
    }

    pub fn raw_health(&self) -> Health {
        self.latest_raw.clone()
    }
}

/// Cumulative kernel network counters. A Mid-360 streams over UDP, so a
/// socket buffer overflowing or an interface dropping packets is the first
/// thing to rule out when its stream goes missing.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct NetworkCounters {
    pub udp_in_errors: u64,
    pub udp_receive_buffer_errors: u64,
    pub interfaces: std::collections::BTreeMap<String, InterfaceCounters>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct InterfaceCounters {
    pub rx_packets: u64,
    pub rx_errors: u64,
    pub rx_dropped: u64,
}

/// /proc/net/snmp holds a header line and a value line per protocol; this
/// pulls InErrors and RcvbufErrors out of the Udp pair.
pub fn parse_snmp_udp(text: &str) -> Option<(u64, u64)> {
    let mut udp_lines = text.lines().filter(|line| line.starts_with("Udp:"));
    let names: Vec<&str> = udp_lines.next()?.split_whitespace().collect();
    let values: Vec<&str> = udp_lines.next()?.split_whitespace().collect();
    let field = |wanted: &str| {
        let index = names.iter().position(|name| *name == wanted)?;
        values.get(index)?.parse().ok()
    };
    Some((field("InErrors")?, field("RcvbufErrors")?))
}

/// /proc/net/dev: two header lines, then `iface: rx_bytes rx_packets rx_errs rx_drop ...`.
/// Loopback is left out, nothing recorded travels over it.
pub fn parse_net_dev(text: &str) -> std::collections::BTreeMap<String, InterfaceCounters> {
    let mut interfaces = std::collections::BTreeMap::new();
    for line in text.lines() {
        let Some((name, rest)) = line.split_once(':') else {
            continue;
        };
        let name = name.trim();
        if name == "lo" || name.contains('|') {
            continue;
        }
        let fields: Vec<u64> = rest.split_whitespace().filter_map(|field| field.parse().ok()).collect();
        if fields.len() < 4 {
            continue;
        }
        interfaces.insert(
            name.to_string(),
            InterfaceCounters { rx_packets: fields[1], rx_errors: fields[2], rx_dropped: fields[3] },
        );
    }
    interfaces
}

/// Empty everywhere but Linux.
pub fn read_network() -> NetworkCounters {
    let (udp_in_errors, udp_receive_buffer_errors) = std::fs::read_to_string("/proc/net/snmp")
        .ok()
        .and_then(|text| parse_snmp_udp(&text))
        .unwrap_or_default();
    let interfaces = std::fs::read_to_string("/proc/net/dev")
        .map(|text| parse_net_dev(&text))
        .unwrap_or_default();
    NetworkCounters { udp_in_errors, udp_receive_buffer_errors, interfaces }
}

/// Newer Pi kernels expose the word without a fork; fall back to `vcgencmd`
/// only when they do not.
fn read_throttle() -> Option<Throttle> {
    const SYSFS: &str = "/sys/devices/platform/soc/soc:firmware/get_throttled";
    if let Ok(text) = std::fs::read_to_string(SYSFS) {
        let digits = text.trim().trim_start_matches("0x");
        if let Ok(raw) = u32::from_str_radix(digits, 16) {
            return Some(Throttle::from_word(raw));
        }
    }
    let output = std::process::Command::new("vcgencmd")
        .arg("get_throttled")
        .output()
        .ok()?;
    let text = String::from_utf8_lossy(&output.stdout);
    parse_throttled_output(&text).map(Throttle::from_word)
}

fn read_temperature() -> Option<f64> {
    for zone in 0..8 {
        let path = format!("/sys/class/thermal/thermal_zone{zone}/temp");
        if let Ok(text) = std::fs::read_to_string(&path) {
            if let Ok(millidegrees) = text.trim().parse::<f64>() {
                return Some(millidegrees / 1000.0);
            }
        }
    }
    None
}

pub fn free_bytes(directory: &Path) -> Option<u64> {
    // The recording directory is only made by the first recording, and until
    // then its free space is the free space of the folder it will be made in.
    let directory = directory.ancestors().find(|ancestor| ancestor.exists())?;
    let path = std::ffi::CString::new(directory.as_os_str().as_encoded_bytes()).ok()?;
    let mut stats: libc::statvfs = unsafe { std::mem::zeroed() };
    // SAFETY: `path` is a valid NUL-terminated string and `stats` is a
    // correctly sized, writable statvfs.
    if unsafe { libc::statvfs(path.as_ptr(), &mut stats) } != 0 {
        return None;
    }
    Some(stats.f_bavail as u64 * stats.f_frsize as u64)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_throttle_word_splits_into_now_and_ever() {
        let throttle = Throttle::from_word(0x50005);
        assert!(throttle.undervoltage_now);
        assert!(throttle.undervoltage_ever);
        assert!(throttle.throttled_now);
        assert!(throttle.throttled_ever);
        assert!(!throttle.frequency_capped);
        assert!(throttle
            .warning()
            .unwrap()
            .contains("undervoltage right now"));
    }

    #[test]
    fn a_past_undervoltage_warns_differently_from_a_present_one() {
        let past = Throttle::from_word(0x10000);
        assert!(!past.undervoltage_now);
        assert!(past.undervoltage_ever);
        assert!(past.warning().unwrap().contains("earlier in this boot"));
        assert_eq!(Throttle::from_word(0).warning(), None);
    }

    #[test]
    fn vcgencmd_output_parses_and_junk_does_not() {
        assert_eq!(parse_throttled_output("throttled=0x50005\n"), Some(0x50005));
        assert_eq!(parse_throttled_output("throttled=0\n"), Some(0));
        assert_eq!(parse_throttled_output("command not found"), None);
        assert_eq!(parse_throttled_output(""), None);
    }

    #[test]
    fn proc_stat_yields_an_aggregate_and_one_entry_per_core() {
        let text = "cpu  100 0 100 800 0 0 0 0 0 0\n\
                    cpu0 50 0 50 400 0 0 0 0 0 0\n\
                    cpu1 50 0 50 400 0 0 0 0 0 0\n\
                    intr 1 2 3\n";
        let (total, cores) = parse_proc_stat(text);
        assert_eq!(total, Some((200, 1000)));
        assert_eq!(cores, vec![(100, 500), (100, 500)]);
    }

    #[test]
    fn busy_fraction_is_the_difference_between_two_readings() {
        // 200 more busy jiffies out of 1000 more total is 20%.
        assert!((busy_fraction((200, 1000), (400, 2000)) - 0.2).abs() < 1e-12);
        // A repeated reading has no elapsed time and must not divide by zero.
        assert_eq!(busy_fraction((200, 1000), (200, 1000)), 0.0);
        // A counter reset must clamp rather than produce a negative percentage.
        assert_eq!(busy_fraction((999, 9999), (1, 10)), 0.0);
    }

    #[test]
    fn iowait_is_not_counted_as_busy() {
        // user=100 nice=0 system=0 idle=0 iowait=900: the core spent its whole
        // interval waiting on the disk, which is not cpu load.
        let (total, _) = parse_proc_stat("cpu  100 0 0 0 900 0 0\n");
        assert_eq!(total, Some((100, 1000)));
    }

    #[test]
    fn meminfo_reports_used_as_total_minus_available() {
        let text = "MemTotal:       8000000 kB\n\
                    MemFree:         100000 kB\n\
                    MemAvailable:   6000000 kB\n";
        let (used, total) = parse_meminfo(text);
        assert_eq!(total, 8_000_000 * 1024);
        assert_eq!(used, 2_000_000 * 1024);
    }

    #[test]
    fn an_average_takes_its_first_reading_whole_then_lags() {
        let mut average = Ema::new(0.25);
        // Starting from zero would make a fresh process report an idle machine
        // for several seconds regardless of what it is actually doing.
        assert_eq!(average.push(80.0), 80.0);
        assert_eq!(average.push(0.0), 60.0);
        assert_eq!(average.push(0.0), 45.0);
        assert_eq!(average.value(), Some(45.0));
    }

    #[test]
    fn a_median_drops_a_single_sample_spike_entirely() {
        let mut window = Median::new(5);
        for reading in [70.0, 70.0, 71.0, 70.0] {
            window.push(reading);
        }
        // One 95 degree outlier among four steady readings must not move the
        // reported temperature at all.
        assert_eq!(window.push(95.0), 70.0);
        // A sustained rise does move it, otherwise the filter would hide a
        // genuinely overheating Pi.
        for reading in [95.0, 95.0, 95.0] {
            window.push(reading);
        }
        assert_eq!(window.push(95.0), 95.0);
    }

    #[test]
    fn history_keeps_percentages_and_forgets_the_oldest_point() {
        let mut history = History::default();
        let health = |busy: f64| Health {
            cpu_busy: busy,
            cpu_cores: vec![busy, 0.0],
            memory_used_bytes: 512,
            memory_total_bytes: 1024,
            temperature_celsius: Some(61.25),
            ..Health::default()
        };
        for step in 0..HISTORY_POINTS + 10 {
            history.append(&health(step as f64 / 1000.0));
        }
        assert_eq!(history.revision, HISTORY_POINTS as u64 + 10);
        assert_eq!(history.cpu_percent.len(), HISTORY_POINTS);
        assert_eq!(history.cores_percent.len(), 2);
        assert_eq!(history.cores_percent[0].len(), HISTORY_POINTS);
        // Oldest first, so the newest reading is the last element.
        assert_eq!(*history.cpu_percent.last().unwrap(), 24.9);
        assert_eq!(*history.memory_percent.last().unwrap(), 50.0);
        // Rounded on the way in, because the whole series is resent every
        // second and full f64 precision would triple the payload.
        assert_eq!(*history.temperature_celsius.last().unwrap(), 61.3);
    }

    #[test]
    fn a_machine_with_no_thermal_zone_charts_no_temperature() {
        let mut history = History::default();
        history.append(&Health { temperature_celsius: None, ..Health::default() });
        assert!(history.temperature_celsius.is_empty());
        assert_eq!(history.cpu_percent.len(), 1);
    }

    #[test]
    fn the_monitor_appends_a_point_only_once_an_interval_has_passed() {
        let mut monitor = Monitor::default();
        let directory = std::env::temp_dir();
        monitor.tick(&directory, Duration::ZERO);
        assert_eq!(monitor.history().revision, 0);
        monitor.tick(&directory, HISTORY_INTERVAL / 2);
        assert_eq!(monitor.history().revision, 0);
        monitor.tick(&directory, HISTORY_INTERVAL / 2);
        assert_eq!(monitor.history().revision, 1);
        assert_eq!(monitor.history().interval_seconds, 1.0);
    }

    #[test]
    fn the_monitor_keeps_the_unsmoothed_reading_beside_the_smoothed_one() {
        let mut monitor = Monitor::default();
        monitor.tick(&std::env::temp_dir(), Duration::ZERO);
        assert_eq!(monitor.raw_health().memory_total_bytes, monitor.health().memory_total_bytes);
    }

    #[test]
    fn udp_errors_come_from_the_udp_value_line() {
        let text = "Ip: Forwarding DefaultTTL\n\
                    Ip: 1 64\n\
                    Udp: InDatagrams NoPorts InErrors OutDatagrams RcvbufErrors SndbufErrors\n\
                    Udp: 1000 2 37 50 31 0\n\
                    UdpLite: InDatagrams NoPorts InErrors OutDatagrams RcvbufErrors SndbufErrors\n\
                    UdpLite: 0 0 0 0 0 0\n";
        assert_eq!(parse_snmp_udp(text), Some((37, 31)));
        assert_eq!(parse_snmp_udp("nothing here"), None);
    }

    #[test]
    fn interface_counters_skip_loopback_and_the_headers() {
        let text = "Inter-|   Receive                            |  Transmit\n\
                     face |bytes    packets errs drop fifo frame compressed multicast|bytes\n\
                        lo: 500 5 0 0 0 0 0 0 500 5 0 0 0 0 0 0\n\
                      eth0: 9000 120 3 7 0 0 0 0 100 1 0 0 0 0 0 0\n";
        let interfaces = parse_net_dev(text);
        assert_eq!(interfaces.len(), 1);
        assert_eq!(interfaces["eth0"], InterfaceCounters { rx_packets: 120, rx_errors: 3, rx_dropped: 7 });
    }

    #[test]
    fn free_space_is_reported_for_a_directory_or_where_it_will_be_made() {
        let free = free_bytes(&std::env::temp_dir());
        assert!(free.is_some_and(|bytes| bytes > 0));
        let missing = std::env::temp_dir().join("no/such/place/at/all");
        assert!(free_bytes(&missing).is_some_and(|bytes| bytes > 0));
    }
}
