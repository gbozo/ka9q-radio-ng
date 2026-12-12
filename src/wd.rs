//! WSPRDaemon recording support shared by the `wd-record` tool.
//!
//! The C `wd-record.c` adds a minute-aligned recording state machine, a PPS
//! (BPSK sync-channel) edge detector, a 500 Hz notch and a shared-memory
//! diagnostic block on top of `pcmrecord`.  The pure pieces live here so they
//! can be tested without a network or audio hardware; `src/bin/wd_record.rs`
//! supplies the sockets and WAV files.
//!
//! The state names and transitions are taken directly from the C
//! `enum sync_state_t`/`wd_state_machine()`:
//!
//! ```text
//! startup -> armed (:length-1) -> active -> done -> active ...
//!                    ^              |         |
//!                    +-- resync <---+---------+ (first sample off by -Y)
//! ```

use std::f64::consts::PI;
use std::net::SocketAddr;

/// Default WSPRDaemon recording interval (`-W` implies 60 s).
pub const DEFAULT_FILE_LENGTH: f64 = 60.0;
/// C `wd_tolerance_seconds`: first-sample misalignment that forces a resync.
pub const DEFAULT_TOLERANCE_SECONDS: f64 = 2.0;
/// C `SubstantialFileTime`: shorter files may be deleted on close.
pub const DEFAULT_SUBSTANTIAL_SECONDS: f64 = 0.2;
/// C's `sync_diag_t.magic`.
pub const SYNC_DIAG_MAGIC: u32 = 0xefbe_000a;
/// C's `sync_diag_t.version`.
pub const SYNC_DIAG_VERSION: u32 = 1;

/// Queue depths and drop counter from Linux `/proc/net/udp`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct UdpQueueStats {
    pub tx_queue: u32,
    pub rx_queue: u32,
    pub drops: u32,
}

/// Parse `/proc/net/udp` and find the socket bound to `dest` (or to the
/// wildcard address on the same port).  C's `grab_queue_stats()` does the same
/// for the IPv4 multicast group.
pub fn parse_udp_queue_stats(table: &str, dest: SocketAddr) -> Option<UdpQueueStats> {
    let SocketAddr::V4(dest) = dest else {
        return None;
    };
    let mut octets = dest.ip().octets();
    octets.reverse();
    let group = format!(
        "{:02X}{:02X}{:02X}{:02X}:{:04X}",
        octets[0],
        octets[1],
        octets[2],
        octets[3],
        dest.port()
    );
    let wildcard = format!("00000000:{:04X}", dest.port());
    for line in table.lines().skip(1) {
        let fields: Vec<&str> = line.split_whitespace().collect();
        if fields.len() < 13 {
            continue;
        }
        if fields[1] != group && fields[1] != wildcard {
            continue;
        }
        let (tx, rx) = fields[4].split_once(':')?;
        return Some(UdpQueueStats {
            tx_queue: u32::from_str_radix(tx, 16).ok()?,
            rx_queue: u32::from_str_radix(rx, 16).ok()?,
            drops: fields[12].parse().ok()?,
        });
    }
    None
}

/// Read the live queue counters for `dest`; a missing `/proc` is non-fatal.
pub fn read_udp_queue_stats(dest: SocketAddr) -> Option<UdpQueueStats> {
    let table = std::fs::read_to_string("/proc/net/udp").ok()?;
    parse_udp_queue_stats(&table, dest)
}

// ---------------------------------------------------------------------------
// RTP arrival-order diagnostics
// ---------------------------------------------------------------------------

/// A signed RTP sequence-number jump, as logged by C's `wd_check()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SeqAnomaly {
    pub expected: u16,
    pub received: u16,
    /// `received - expected` interpreted as `int16_t`, as C prints it.
    pub delta: i16,
}

/// An RTP timestamp jump, as logged by C's `wd_check()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TsAnomaly {
    pub expected: u32,
    pub received: u32,
    pub delta: u32,
}

/// Per-SSRC expected sequence/timestamp state for `wd_check()`.
///
/// The first datagram initializes the state without reporting an error, just
/// like C's `session_errors_init` guard.  Callers feed packets in *raw arrival
/// order* so a reordered but ultimately recoverable stream still reports the
/// modems' view of the network.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RtpChecker {
    next_seq: Option<u16>,
    next_ts: Option<u32>,
    initialized: bool,
}

impl RtpChecker {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    pub fn next_seq(&self) -> Option<u16> {
        self.next_seq
    }

    pub fn next_ts(&self) -> Option<u32> {
        self.next_ts
    }

    /// Observe one datagram and return any sequence/timestamp anomalies.
    /// `frames` is the number of sample frames in the payload, which advances
    /// the expected timestamp exactly as C's `wd_check()` does.
    pub fn observe(&mut self, sequence: u16, timestamp: u32, frames: u32) -> RtpAnomalies {
        let mut out = RtpAnomalies::default();
        if self.initialized {
            if let Some(expected) = self.next_seq {
                if sequence != expected {
                    out.sequence = Some(SeqAnomaly {
                        expected,
                        received: sequence,
                        delta: sequence.wrapping_sub(expected) as i16,
                    });
                }
            }
            if let Some(expected) = self.next_ts {
                if timestamp != expected {
                    out.timestamp = Some(TsAnomaly {
                        expected,
                        received: timestamp,
                        delta: timestamp.wrapping_sub(expected),
                    });
                }
            }
        }
        self.next_seq = Some(sequence.wrapping_add(1));
        self.next_ts = Some(timestamp.wrapping_add(frames));
        self.initialized = true;
        out
    }
}

/// Anomalies reported for one datagram.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RtpAnomalies {
    pub sequence: Option<SeqAnomaly>,
    pub timestamp: Option<TsAnomaly>,
}

// ---------------------------------------------------------------------------
// Stream skew (C `check_stream_skew()`)
// ---------------------------------------------------------------------------

/// C `check_stream_skew()`'s active-stream window: one billion ns.
pub const STREAM_SKEW_ACTIVE_NS: i64 = 1_000_000_000;

/// C `check_stream_skew()`'s `static int64_t last_skew_ns` gate.
///
/// The gate is advanced by the latest status beacon clocktime, so skew checks
/// continue at ~1 Hz during periods when status beacons arrive but no data
/// packets do.  Keeping it separate from the socket loop makes the timing
/// rules testable.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StreamSkewGate {
    last_clock_ns: i64,
}

impl StreamSkewGate {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn last_clock_ns(&self) -> i64 {
        self.last_clock_ns
    }

    /// Return `true` when `clocktime_ns` is at least one status second after
    /// the last check, then remember it.  This is C's
    /// `(clocktime_ns - last_skew_ns) >= BILLION` test with a zero sentinel.
    pub fn due(&mut self, clocktime_ns: i64) -> bool {
        if clocktime_ns.saturating_sub(self.last_clock_ns) < STREAM_SKEW_ACTIVE_NS {
            return false;
        }
        self.last_clock_ns = clocktime_ns;
        true
    }
}

/// One session's status snapshot for the once-per-second stream-skew log.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamSkewSample {
    pub ssrc: u32,
    pub sample_rate: u32,
    /// Status `clocktime` in nanoseconds since the GPS epoch.
    pub clocktime_ns: i64,
    /// Status `time_snap` RTP timestamp.
    pub time_snap: u32,
    /// Time since the session last received data, in nanoseconds.
    pub idle_ns: i64,
}

/// One active stream's skew, as C logs it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamSkew {
    pub ssrc: u32,
    pub time_snap: u32,
    pub stream_start_ns: i64,
    pub skew_ms: i64,
}

/// Absolute time of RTP timestamp zero implied by a status beacon:
/// `clocktime - time_snap * 1e9 / samprate`, with C's integer division.
pub fn stream_start_ns(clocktime_ns: i64, time_snap: u32, sample_rate: u32) -> Option<i64> {
    if sample_rate == 0 {
        return None;
    }
    Some(clocktime_ns - (time_snap as i64 * 1_000_000_000 / sample_rate as i64))
}

/// C's `check_stream_skew()` per-second calculation.
///
/// Only streams that have a sample rate and were active within one second are
/// considered; the earliest stream start becomes the reference and every
/// returned `skew_ms` is non-negative.  The caller decides how to log the
/// `>= 20 ms` warning cases.
pub fn compute_stream_skews(samples: &[StreamSkewSample]) -> Vec<StreamSkew> {
    let min_start = samples
        .iter()
        .filter(|s| s.sample_rate > 0 && s.idle_ns < STREAM_SKEW_ACTIVE_NS)
        .filter_map(|s| stream_start_ns(s.clocktime_ns, s.time_snap, s.sample_rate))
        .min();
    let Some(min_start) = min_start else {
        return Vec::new();
    };
    samples
        .iter()
        .filter(|s| s.sample_rate > 0 && s.idle_ns < STREAM_SKEW_ACTIVE_NS)
        .filter_map(|s| {
            let start = stream_start_ns(s.clocktime_ns, s.time_snap, s.sample_rate)?;
            Some(StreamSkew {
                ssrc: s.ssrc,
                time_snap: s.time_snap,
                stream_start_ns: start,
                skew_ms: (start - min_start) / 1_000_000,
            })
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Extended-attribute formatting (C `wd-record.c`)
// ---------------------------------------------------------------------------

/// C `calculated_starting_timesnap()`: the first sample's absolute time in
/// nanoseconds since the Unix epoch.
///
/// Note that C adds `UNIX_EPOCH` but not `GPS_UTC_OFFSET` here; this value is
/// written directly by the `Start timesnap` xattr.
pub fn calculated_starting_timesnap(
    clocktime_ns: i64,
    time_snap: u32,
    sample_rate: u32,
    rtp_timestamp: u32,
) -> Option<i64> {
    if sample_rate == 0 {
        return None;
    }
    let delta = rtp_timestamp.wrapping_sub(time_snap) as i32 as i64;
    Some(
        clocktime_ns
            + crate::GPS_EPOCH_UNIX * 1_000_000_000
            + 1_000_000_000 * delta / sample_rate as i64,
    )
}

/// Format the C `Start timesnap` xattr value (`"%.6f s"`).
pub fn start_timesnap_xattr(ns: i64) -> String {
    format!("{:.6} s", ns as f64 / 1.0e9)
}

/// Format the C linear non-AGC `gain` xattr (`voltage2dB`, `"%.3f"`).
pub fn gain_xattr(gain_ratio: f32) -> String {
    format!("{:.3}", crate::util::voltage2dB(gain_ratio))
}

// ---------------------------------------------------------------------------
// Command line
// ---------------------------------------------------------------------------

/// Parsed `wd-record` command line.
///
/// The field names follow the C globals so the mapping is easy to audit.
#[derive(Debug, Clone)]
pub struct WdArgs {
    pub data: Option<String>,
    pub catmode: bool,
    pub command: Option<String>,
    pub flush: bool,
    pub jt: bool,
    pub directory: String,
    pub locale: Option<String>,
    pub substantial_file_time: f64,
    pub source: Option<String>,
    pub raw: bool,
    pub ssrc: u32,
    pub subdirs: bool,
    pub timeout: i64,
    pub verbose: u8,
    /// `FileLengthLimit`: `--lengthlimit|-L`; `-W` defaults it to 60 s.
    pub length_limit: f64,
    pub max_length: f64,
    pub wd_mode: bool,
    pub force_sample_rate_error: i32,
    pub wd_error_log: Option<String>,
    pub wd_tolerance_seconds: f64,
    pub sync_ssrc: u32,
    pub sync_frequency: f64,
    pub sync_record: bool,
    pub sync_pretrigger: i32,
    pub no_output: bool,
    pub filter_500: bool,
    pub leaky_folding: bool,
    pub leaky_folding_filter: f64,
    pub help: bool,
    pub version: bool,
}

impl Default for WdArgs {
    fn default() -> Self {
        Self {
            data: None,
            catmode: false,
            command: None,
            flush: false,
            jt: false,
            directory: ".".into(),
            locale: None,
            substantial_file_time: DEFAULT_SUBSTANTIAL_SECONDS,
            source: None,
            raw: false,
            ssrc: 0,
            subdirs: false,
            timeout: 20,
            verbose: 0,
            length_limit: 0.0,
            max_length: 0.0,
            wd_mode: false,
            force_sample_rate_error: 0,
            wd_error_log: None,
            wd_tolerance_seconds: DEFAULT_TOLERANCE_SECONDS,
            sync_ssrc: 0,
            sync_frequency: 0.0,
            sync_record: false,
            sync_pretrigger: 0,
            no_output: false,
            filter_500: false,
            leaky_folding: false,
            leaky_folding_filter: 0.99,
            help: false,
            version: false,
        }
    }
}

fn parse_ssrc_c(text: &str) -> Option<u32> {
    let t = text.trim();
    if t.is_empty() {
        return None;
    }
    let (radix, digits) = if let Some(rest) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X"))
    {
        (16, rest)
    } else if t.len() > 1 && t.starts_with('0') {
        (8, &t[1..])
    } else {
        (10, t)
    };
    u32::from_str_radix(digits, radix).ok()
}

fn parse_i32_c(text: &str) -> Option<i32> {
    let t = text.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        i64::from_str_radix(hex, 16).ok().map(|v| v as i32)
    } else if t.len() > 1 && t.starts_with('0') && !t.starts_with("0.0") {
        i64::from_str_radix(&t[1..], 8).ok().map(|v| v as i32)
    } else {
        t.parse::<i32>().ok()
    }
}

fn parse_i64_c(text: &str) -> Option<i64> {
    let t = text.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        i64::from_str_radix(hex, 16).ok()
    } else if t.len() > 1 && t.starts_with('0') {
        i64::from_str_radix(&t[1..], 8).ok()
    } else {
        t.parse::<i64>().ok()
    }
}

fn parse_f64(text: &str) -> Option<f64> {
    text.trim().parse::<f64>().ok()
}

/// Parse the C `wd-record` option set.  Long options accept the usual
/// `--name=value` form as well as a separate argument.  Unrecognised options
/// are an error (the caller prints usage), matching `getopt_long`.
pub fn parse_wd_args<I>(args: I) -> Result<WdArgs, String>
where
    I: IntoIterator<Item = String>,
{
    // Split `--name=value` before parsing; getopt_long accepts both forms.
    let mut expanded = Vec::new();
    for arg in args {
        if arg.starts_with("--") {
            if let Some((name, value)) = arg.split_once('=') {
                expanded.push(name.to_string());
                expanded.push(value.to_string());
            } else {
                expanded.push(arg);
            }
        } else {
            expanded.push(arg);
        }
    }

    let mut out = WdArgs::default();
    let mut it = expanded.into_iter();
    while let Some(a) = it.next() {
        let mut take = |label: &str| {
            it.next()
                .ok_or_else(|| format!("{label}: missing argument"))
        };
        match a.as_str() {
            "-h" | "--help" => out.help = true,
            "-V" | "--version" => out.version = true,
            "-c" | "--catmode" | "--stdout" => out.catmode = true,
            "-d" | "--directory" => out.directory = take(&a)?,
            "-e" | "--exec" => out.command = Some(take(&a)?),
            "-f" | "--flush" => out.flush = true,
            "-j" | "--jt" => out.jt = true,
            "-l" | "--locale" => out.locale = Some(take(&a)?),
            "-m" | "--minfiletime" | "--mintime" => {
                out.substantial_file_time = parse_f64(&take(&a)?).unwrap_or(0.0).abs()
            }
            "-o" | "--source" => out.source = Some(take(&a)?),
            "-r" | "--raw" => out.raw = true,
            "-s" | "--subdirectories" | "--subdirs" => out.subdirs = true,
            "-t" | "--timeout" => out.timeout = parse_i64_c(&take(&a)?).unwrap_or(20),
            "-v" | "--verbose" => out.verbose += 1,
            "-L" | "--lengthlimit" | "--limit" => {
                out.length_limit = parse_f64(&take(&a)?).unwrap_or(0.0).abs()
            }
            "-S" | "--ssrc" => out.ssrc = parse_ssrc_c(&take(&a)?).unwrap_or(0),
            "-x" | "--max_length" | "--max-length" => {
                out.max_length = parse_f64(&take(&a)?).unwrap_or(0.0).abs()
            }
            "-W" | "--wd_mode" | "--wd-mode" => out.wd_mode = true,
            "-E" | "--error" => out.force_sample_rate_error = parse_i32_c(&take(&a)?).unwrap_or(0),
            "-q" | "--wd_errors" | "--wd-errors" => out.wd_error_log = Some(take(&a)?),
            "-Y" | "--wd_tolerance" | "--wd-tolerance" => {
                out.wd_tolerance_seconds = parse_f64(&take(&a)?).unwrap_or(0.0).abs()
            }
            "--sync-ssrc" => out.sync_ssrc = parse_i32_c(&take(&a)?).unwrap_or(0) as u32,
            "--sync-frequency" => out.sync_frequency = parse_f64(&take(&a)?).unwrap_or(0.0),
            "--sync-record" => out.sync_record = true,
            "--sync-pretrigger" => out.sync_pretrigger = parse_i32_c(&take(&a)?).unwrap_or(0),
            "--no-output" => out.no_output = true,
            "--filter-500" => out.filter_500 = true,
            "--leaky-folding" => out.leaky_folding = true,
            "--leaky-folding-filter" => {
                let mut v = parse_f64(&take(&a)?).unwrap_or(0.99);
                if !(v > 0.0 && v < 1.0) {
                    v = 0.99;
                }
                out.leaky_folding_filter = v;
            }
            other if other.starts_with('-') => {
                return Err(format!("unknown option {other}"));
            }
            other => {
                if out.data.is_none() {
                    out.data = Some(other.to_string());
                }
            }
        }
    }

    if out.wd_mode {
        out.jt = true;
        if out.length_limit == 0.0 {
            out.length_limit = DEFAULT_FILE_LENGTH;
        }
    }
    // C's preflight rules.
    if out.catmode && out.command.is_some() {
        out.catmode = false;
    }
    if out.subdirs && out.jt {
        out.subdirs = false;
    }
    Ok(out)
}

// ---------------------------------------------------------------------------
// Period/time helpers
// ---------------------------------------------------------------------------

/// C casts `FileLengthLimit` to `time_t` when doing the modulo/division
/// arithmetic in the state machine.
pub fn period_secs(length_secs: f64) -> i64 {
    if length_secs <= 0.0 {
        0
    } else {
        length_secs.trunc() as i64
    }
}

/// `now.tv_sec % FileLengthLimit` with C's non-negative remainder.
pub fn seconds_in_period(now_ns: i64, length_secs: f64) -> i64 {
    let period = period_secs(length_secs);
    if period <= 0 {
        return 0;
    }
    now_ns.div_euclid(1_000_000_000).rem_euclid(period)
}

/// The nearest period boundary, as used by `wd_write()` for its first-sample
/// tolerance check (`expected.tv_sec = (now.tv_sec + L/2) / L * L`).
pub fn expected_start_ns(now_ns: i64, length_secs: f64) -> i64 {
    let period = period_secs(length_secs);
    if period <= 0 {
        return now_ns;
    }
    let now_secs = now_ns.div_euclid(1_000_000_000);
    let half = (length_secs / 2.0).trunc() as i64;
    let expected = (now_secs + half).div_euclid(period) * period;
    expected.saturating_mul(1_000_000_000)
}

/// C's next-file-name time: the first file uses the current time; later files
/// advance by `FileLengthLimit` seconds, preserving the first file's
/// sub-second part.
pub fn next_wd_file_time(previous_ns: i64, now_ns: i64, length_secs: f64) -> i64 {
    if previous_ns == 0 {
        now_ns
    } else {
        previous_ns.saturating_add(period_secs(length_secs).saturating_mul(1_000_000_000))
    }
}

/// Compute the PPS-derived start RTP timestamp exactly as
/// `bpsk_state_machine()` does.
///
/// `now_ns` is the receiver's wall-clock time when the packet containing the
/// edge was processed.  The target is the *next* multiple of the recording
/// period.  C deliberately skips the update when the target is a whole
/// number of minutes away (the anti-race rule).
pub fn pps_start_timestamp(
    edge_ts: u32,
    now_ns: i64,
    length_secs: f64,
    sample_rate: u32,
    pretrigger: i32,
) -> Option<u32> {
    let period = period_secs(length_secs);
    if period <= 0 || sample_rate == 0 {
        return None;
    }
    let now_secs = now_ns.div_euclid(1_000_000_000);
    // expected = ((now.tv_sec + L) / L) * L
    let expected = (now_secs + period).div_euclid(period) * period;
    let delta = expected - now_secs;
    if delta.rem_euclid(period) == 0 {
        return None;
    }
    let advance = (delta as i128) * (sample_rate as i128) + pretrigger as i128;
    Some(edge_ts.wrapping_add(advance as u32))
}

/// Broken-down UTC fields used by the C file naming code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UtcParts {
    pub year: i32,
    pub mon: u32,
    pub day: u32,
    pub hour: u32,
    pub min: u32,
    pub sec: u32,
    /// Milliseconds within the second.
    pub millis: u32,
    /// Tenths of a second within the second.
    pub tenths: u32,
}

pub fn utc_parts(unix_ns: i64) -> Option<UtcParts> {
    let secs = unix_ns.div_euclid(1_000_000_000);
    let nsec = unix_ns.rem_euclid(1_000_000_000);
    let t = secs as libc::time_t;
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    if unsafe { libc::gmtime_r(&t as *const libc::time_t, &mut tm) }.is_null() {
        return None;
    }
    Some(UtcParts {
        year: tm.tm_year + 1900,
        mon: (tm.tm_mon + 1).max(1) as u32,
        day: tm.tm_mday.max(1) as u32,
        hour: tm.tm_hour.max(0) as u32,
        min: tm.tm_min.max(0) as u32,
        sec: tm.tm_sec.max(0) as u32,
        millis: (nsec / 1_000_000) as u32,
        tenths: ((nsec / 100_000_000) % 10) as u32,
    })
}

/// K1JT/WSPRDaemon file name (without directory or suffix), as produced by
/// `session_file_init()` with `Jtmode`.  C rounds times later than .5 s up to
/// the next whole second.
pub fn jt_name(file_time_ns: i64, freq_hz: f64, demod: &str) -> String {
    let mut secs = file_time_ns.div_euclid(1_000_000_000);
    if file_time_ns.rem_euclid(1_000_000_000) > 500_000_000 {
        secs += 1;
    }
    let t = match utc_parts(secs.saturating_mul(1_000_000_000)) {
        Some(t) => t,
        None => return format!("19700101T000000Z_{freq_hz:.0}_{demod}"),
    };
    format!(
        "{:04}{:02}{:02}T{:02}{:02}{:02}Z_{:.0}_{}",
        t.year, t.mon, t.day, t.hour, t.min, t.sec, freq_hz, demod
    )
}

/// C `pcmrecord`/`wd-record` non-JT name (SSRC, UTC, tenths) without directory
/// or suffix.  The time is rounded to the nearest tenth of a second.
pub fn standard_name(ssrc: u32, file_time_ns: i64) -> String {
    let rounded = file_time_ns.div_euclid(100_000_000) * 100_000_000;
    let t = utc_parts(rounded).unwrap_or(UtcParts {
        year: 1970,
        mon: 1,
        day: 1,
        hour: 0,
        min: 0,
        sec: 0,
        millis: 0,
        tenths: 0,
    });
    format!(
        "{}k{:04}-{:02}-{:02}T{:02}:{:02}:{:02}.{}Z",
        ssrc, t.year, t.mon, t.day, t.hour, t.min, t.sec, t.tenths
    )
}

// ---------------------------------------------------------------------------
// 500 Hz notch
// ---------------------------------------------------------------------------

/// Direct-form-I biquad state, one per I/Q component.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BiquadState {
    pub x1: f64,
    pub x2: f64,
    pub y1: f64,
    pub y2: f64,
}

impl BiquadState {
    #[inline]
    pub fn process(&mut self, x: f64, b0: f64, b1: f64, b2: f64, a1: f64, a2: f64) -> f64 {
        let y = b0 * x + b1 * self.x1 + b2 * self.x2 - a1 * self.y1 - a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

/// C's `notch500_init()`/`notch500_process()` pair, with independent state
/// for the two components of a complex sample.
#[derive(Debug, Clone, Copy)]
pub struct Notch500 {
    pub b0: f64,
    pub b1: f64,
    pub b2: f64,
    pub a1: f64,
    pub a2: f64,
    pub i: BiquadState,
    pub q: BiquadState,
}

impl Notch500 {
    /// Initialize at 500 Hz for `sample_rate`, with pole radius 0.99 as in C.
    pub fn new(sample_rate: f64) -> Self {
        Self::with_radius(sample_rate, 0.99)
    }

    pub fn with_radius(sample_rate: f64, r: f64) -> Self {
        let fs = if sample_rate > 0.0 {
            sample_rate
        } else {
            16_000.0
        };
        let w0 = 2.0 * PI * 500.0 / fs;
        let c = w0.cos();
        Self {
            b0: 1.0,
            b1: -2.0 * c,
            b2: 1.0,
            a1: -2.0 * r * c,
            a2: r * r,
            i: BiquadState::default(),
            q: BiquadState::default(),
        }
    }

    #[inline]
    pub fn process(&mut self, i: f64, q: f64) -> (f64, f64) {
        let (b0, b1, b2, a1, a2) = (self.b0, self.b1, self.b2, self.a1, self.a2);
        (
            self.i.process(i, b0, b1, b2, a1, a2),
            self.q.process(q, b0, b1, b2, a1, a2),
        )
    }

    pub fn reset(&mut self) {
        self.i = BiquadState::default();
        self.q = BiquadState::default();
    }
}

// ---------------------------------------------------------------------------
// Leaky folding (optional C `--leaky-folding` path)
// ---------------------------------------------------------------------------

/// C's leaky-folding accumulator uses one bin per two seconds of input.
pub struct LeakyFolder {
    acc: Vec<(f64, f64)>,
    idx: usize,
    filter: f64,
}

impl LeakyFolder {
    pub fn new(sample_rate: u32, filter: f64) -> Self {
        let len = (sample_rate as usize).saturating_mul(2).max(1);
        Self {
            acc: vec![(0.0, 0.0); len],
            idx: 0,
            filter,
        }
    }

    /// Feed one complex sample.  Returns the folded sample and `true` when
    /// the accumulator wraps (where C logs PPS statistics).
    pub fn process(&mut self, i: f64, q: f64) -> ((f64, f64), bool) {
        let (ai, aq) = self.acc[self.idx];
        let ni = ai * self.filter + i;
        let nq = aq * self.filter + q;
        self.acc[self.idx] = (ni, nq);
        let scale = 1.0 - self.filter;
        self.idx = (self.idx + 1) % self.acc.len();
        ((ni * scale, nq * scale), self.idx == 0)
    }
}

// ---------------------------------------------------------------------------
// PPS edge detector
// ---------------------------------------------------------------------------

/// One detected phase discontinuity in the BPSK sync channel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PpsEdge {
    pub timestamp: u32,
    pub noisy: bool,
    pub consecutive: u64,
}

/// BPSK PPS edge detector, matching the per-sample loop in
/// `bpsk_state_machine()`.
pub struct PpsDetector {
    pub notch: Option<Notch500>,
    pub folder: Option<LeakyFolder>,
    pub last_angle: f64,
    /// 64-bit expanded RTP timestamp of the previous edge (C `last_edge`).
    pub last_edge: u64,
    pub pps_ok: u64,
    pub pps_noise: u64,
    pub pps_consecutive: u64,
}

impl PpsDetector {
    pub fn new(filter_500: bool, leaky_folding: bool, leaky_filter: f64, sample_rate: u32) -> Self {
        Self {
            notch: filter_500.then(|| Notch500::new(sample_rate as f64)),
            folder: leaky_folding.then(|| LeakyFolder::new(sample_rate, leaky_filter)),
            last_angle: 0.0,
            last_edge: 0,
            pps_ok: 0,
            pps_noise: 0,
            pps_consecutive: 0,
        }
    }

    /// Process one packet of interleaved I/Q samples.
    pub fn process_packet(
        &mut self,
        timestamp: u32,
        samples: &[f32],
        channels: u8,
        sample_rate: u32,
    ) -> Vec<PpsEdge> {
        let mut edges = Vec::new();
        if sample_rate == 0 {
            return edges;
        }
        let ch = channels.max(1) as usize;
        for (n, frame) in samples.chunks_exact(ch).enumerate() {
            let (mut i, mut q) = if ch >= 2 {
                (frame[0] as f64, frame[1] as f64)
            } else {
                (frame[0] as f64, 0.0)
            };
            if let Some(notch) = &mut self.notch {
                let (ni, nq) = notch.process(i, q);
                i = ni;
                q = nq;
            }
            if let Some(folder) = &mut self.folder {
                let ((fi, fq), _wrapped) = folder.process(i, q);
                i = fi;
                q = fq;
            }
            let ts = timestamp.wrapping_add(n as u32);
            let angle = q.atan2(i) * 180.0 / PI;
            let diff = angle - self.last_angle;
            if diff.abs() > 90.0 && diff.abs() < 270.0 {
                // C compares ts - (uint32_t)last_edge modulo the sample rate.
                let delta = ts.wrapping_sub(self.last_edge as u32);
                let p = delta % sample_rate;
                let sample_error = if p > sample_rate / 2 {
                    sample_rate - p
                } else {
                    p
                };
                let noisy = sample_error > 5 || delta < sample_rate * 99 / 100;
                if noisy {
                    self.pps_noise += 1;
                    self.pps_consecutive = 0;
                } else {
                    self.pps_ok += 1;
                    self.pps_consecutive += 1;
                }
                edges.push(PpsEdge {
                    timestamp: ts,
                    noisy,
                    consecutive: self.pps_consecutive,
                });
                // Expand last_edge to 64 bits so RTP timestamp wrap is safe.
                if ts < self.last_edge as u32 {
                    self.last_edge = self.last_edge.wrapping_add(1u64 << 32);
                }
                self.last_edge = (self.last_edge & !(u32::MAX as u64)) | ts as u64;
            }
            self.last_angle = angle;
        }
        edges
    }
}

// ---------------------------------------------------------------------------
// Recording state machine
// ---------------------------------------------------------------------------

/// C `enum sync_state_t`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SyncState {
    /// Any second; waiting for a packet in second `:length-1`.
    Startup,
    /// Saw a packet in `:length-1`; waiting for `:00` (or the PPS edge).
    Armed,
    /// Recording into a file.
    Active,
    /// A first sample was off by `-Y`; record a short file and resync.
    Resync,
    /// Hit the sample budget; the next packet starts a fresh file.
    Done,
}

/// I/O actions emitted by [`WdSyncMachine`].
#[derive(Debug, Clone, PartialEq)]
pub enum WdEvent {
    /// Open (or reopen) the recording file.
    Open { start_ts: u32, file_time_ns: i64 },
    /// Write `frames` frames starting at `offset` in the current packet.
    Write { offset: u32, frames: u32 },
    /// Finalize and close the current file.
    Close,
    /// The first sample of a file was misaligned; a resync was scheduled.
    Resync { delta_secs: f64 },
}

/// The pure part of C's `wd_state_machine()`/`wd_write()`.
///
/// The binary owns the file descriptor, WAV writer and RTP bookkeeping; this
/// machine decides when files open/close and how many frames of each packet
/// belong to each file.  All time arithmetic is integer nanoseconds so the
/// tests are deterministic.
#[derive(Debug, Clone)]
pub struct WdSyncMachine {
    pub state: SyncState,
    pub length_secs: f64,
    pub sample_rate: u32,
    pub force_sample_rate_error: i32,
    pub tolerance_secs: f64,
    /// C `SubstantialFileTime`; files shorter than this may be deleted.
    pub substantial_secs: f64,
    pub samples_remaining: i64,
    pub total_file_samples: i64,
    pub current_segment_samples: i64,
    pub samples_written: i64,
    pub substantial_file: bool,
    pub file_open: bool,
    pub complete: bool,
    pub wd_file_time_ns: i64,
    pub file_time_ns: i64,
    pub start_ts: u32,
    /// C `starting_offset`: samples of zero padding before the first real
    /// sample (non-WD `-L` recording).  Always zero in WSPRDaemon mode, but
    /// kept so the xattr rules match C exactly.
    pub starting_offset: i64,
}

impl WdSyncMachine {
    pub fn new(
        length_secs: f64,
        sample_rate: u32,
        force_sample_rate_error: i32,
        tolerance_secs: f64,
    ) -> Self {
        Self {
            state: SyncState::Startup,
            length_secs,
            sample_rate,
            force_sample_rate_error,
            tolerance_secs,
            substantial_secs: DEFAULT_SUBSTANTIAL_SECONDS,
            samples_remaining: 0,
            total_file_samples: 0,
            current_segment_samples: 0,
            samples_written: 0,
            substantial_file: false,
            file_open: false,
            complete: false,
            wd_file_time_ns: 0,
            file_time_ns: 0,
            start_ts: 0,
            starting_offset: 0,
        }
    }

    fn budget_frames(&self) -> i64 {
        (self.length_secs * self.sample_rate as f64) as i64 + self.force_sample_rate_error as i64
    }

    fn init_file(&mut self, now_ns: i64, reset_wd_time: bool) {
        if reset_wd_time {
            self.wd_file_time_ns = now_ns;
        } else {
            self.wd_file_time_ns =
                next_wd_file_time(self.wd_file_time_ns, now_ns, self.length_secs);
        }
        self.file_time_ns = self.wd_file_time_ns;
        self.samples_remaining = self.budget_frames();
        self.total_file_samples = 0;
        self.current_segment_samples = 0;
        self.samples_written = 0;
        self.state = SyncState::Startup;
    }

    fn note_samples(&mut self, frames: u32) {
        let n = frames as i64;
        self.total_file_samples += n;
        self.samples_written += n;
        self.current_segment_samples += n;
        if (self.current_segment_samples as f64) >= self.substantial_secs * self.sample_rate as f64
        {
            self.substantial_file = true;
        }
        self.samples_remaining -= n;
    }

    /// Feed one received packet.
    ///
    /// `pps_start_ts` is `Some(sync_start_ts)` when a `--sync-ssrc` channel is
    /// in use and the armed state must wait for that sample offset in the
    /// packet; `None` selects the plain WSPRDaemon minute boundary.
    pub fn on_packet(
        &mut self,
        now_ns: i64,
        packet_start_ts: u32,
        packet_frames: u32,
        pps_start_ts: Option<u32>,
    ) -> Vec<WdEvent> {
        let mut events = Vec::new();
        match self.state {
            SyncState::Startup => {
                let period = period_secs(self.length_secs);
                if period > 0 && seconds_in_period(now_ns, self.length_secs) == period - 1 {
                    self.state = SyncState::Armed;
                }
            }
            SyncState::Armed => {
                let start = match pps_start_ts {
                    Some(pps) => {
                        pps >= packet_start_ts && pps < packet_start_ts.wrapping_add(packet_frames)
                    }
                    None => seconds_in_period(now_ns, self.length_secs) == 0,
                };
                if start {
                    self.state = SyncState::Active;
                    if !self.file_open && !self.complete {
                        let start_ts = pps_start_ts.unwrap_or(packet_start_ts);
                        self.init_file(now_ns, true);
                        self.state = SyncState::Active;
                        self.start_ts = start_ts;
                        events.push(WdEvent::Open {
                            start_ts,
                            file_time_ns: self.file_time_ns,
                        });
                        self.file_open = true;
                        let offset = start_ts.wrapping_sub(packet_start_ts);
                        let offset = offset.min(packet_frames);
                        self.write_frames(
                            &mut events,
                            now_ns,
                            packet_start_ts,
                            offset,
                            packet_frames - offset,
                        );
                    }
                }
            }
            SyncState::Active => {
                if !self.file_open {
                    self.state = SyncState::Startup;
                    return events;
                }
                self.write_frames(&mut events, now_ns, packet_start_ts, 0, packet_frames);
            }
            SyncState::Done => {
                self.init_file(now_ns, false);
                self.state = SyncState::Active;
                self.start_ts = packet_start_ts;
                events.push(WdEvent::Open {
                    start_ts: packet_start_ts,
                    file_time_ns: self.file_time_ns,
                });
                self.file_open = true;
                self.write_frames(&mut events, now_ns, packet_start_ts, 0, packet_frames);
            }
            SyncState::Resync => {
                if !self.file_open {
                    self.state = SyncState::Startup;
                    return events;
                }
                // Once in `:00` and at least half of the short file is
                // written, close it and start a clean period.
                if seconds_in_period(now_ns, self.length_secs) == 0
                    && self.total_file_samples > self.samples_remaining
                {
                    events.push(WdEvent::Close);
                    self.file_open = false;
                    self.init_file(now_ns, true);
                    self.state = SyncState::Active;
                    self.start_ts = packet_start_ts;
                    events.push(WdEvent::Open {
                        start_ts: packet_start_ts,
                        file_time_ns: self.file_time_ns,
                    });
                    self.file_open = true;
                }
                self.write_frames(&mut events, now_ns, packet_start_ts, 0, packet_frames);
            }
        }
        events
    }

    fn write_frames(
        &mut self,
        events: &mut Vec<WdEvent>,
        now_ns: i64,
        packet_start_ts: u32,
        offset: u32,
        frames: u32,
    ) {
        if self.total_file_samples == 0 {
            let expected = expected_start_ns(now_ns, self.length_secs);
            let delta = (now_ns - expected) as f64 / 1e9;
            if delta.abs() >= self.tolerance_secs {
                self.state = SyncState::Resync;
                events.push(WdEvent::Resync { delta_secs: delta });
            }
        }
        let mut left = frames;
        let mut off = offset;
        let partial = if (frames as i64) > self.samples_remaining {
            self.samples_remaining.max(0) as u32
        } else {
            frames
        };
        events.push(WdEvent::Write {
            offset: off,
            frames: partial,
        });
        self.note_samples(partial);
        left -= partial;
        off += partial;

        if partial < frames {
            // C closes the full file and continues this packet in the next
            // one, keeping the RTP timestamp exactly continuous.
            events.push(WdEvent::Close);
            self.file_open = false;
            self.start_ts = packet_start_ts.wrapping_add(partial);
            self.init_file(now_ns, false);
            self.state = SyncState::Active;
            events.push(WdEvent::Open {
                start_ts: self.start_ts,
                file_time_ns: self.file_time_ns,
            });
            self.file_open = true;
            events.push(WdEvent::Write {
                offset: off,
                frames: left,
            });
            self.note_samples(left);
        }

        if self.samples_remaining <= 0 {
            events.push(WdEvent::Close);
            self.file_open = false;
            self.state = SyncState::Done;
        }
    }
}

// ---------------------------------------------------------------------------
// Diagnostics block
// ---------------------------------------------------------------------------

/// C `struct sync_diag_t`, published as `/pcmrecord.bpsk-<pid>`.
///
/// Keep the layout byte-compatible: WSPRDaemon maps the same shared-memory
/// object and reads these fields directly.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct SyncDiag {
    pub multicast: [u8; 32],
    pub magic: u32,
    pub version: u32,
    pub pid: u32,
    pub reserved: u32,
    pub start_ns: u64,
    pub updated_ns: u64,
    pub datagrams: u64,
    pub dropped_blocks: u64,
    pub seq_errors: u64,
    pub ts_errors: u64,
    pub pps_ok: u64,
    pub pps_noise: u64,
    pub pps_consecutive: u64,
    pub sync_frequency: f64,
    pub sync_snr: f32,
}

impl Default for SyncDiag {
    fn default() -> Self {
        // SAFETY: SyncDiag is plain-old-data.
        unsafe { std::mem::zeroed() }
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn args(items: &[&str]) -> Result<WdArgs, String> {
        parse_wd_args(items.iter().map(|s| s.to_string()))
    }

    #[test]
    fn wd_mode_defaults_to_one_minute_and_jt() {
        let a = args(&["-W"]).unwrap();
        assert!(a.wd_mode);
        assert!(a.jt);
        assert_eq!(a.length_limit, 60.0);
        // -W alone does not imply pcmrecord's pad/reset options; the sync
        // state machine aligns files itself.
        assert!(!a.help);
    }

    #[test]
    fn explicit_length_and_sync_options_parse() {
        let a = args(&[
            "-W",
            "-L",
            "30",
            "--sync-ssrc",
            "0x1234",
            "--sync-frequency",
            "14074000",
            "--sync-record",
            "--sync-pretrigger",
            "-120",
            "-E",
            "+7",
            "-q",
            "/tmp/wd.log",
            "-Y",
            "1.5",
            "--filter-500",
            "--no-output",
            "--leaky-folding",
            "--leaky-folding-filter",
            "0.95",
            "239.1.2.3:5004",
        ])
        .unwrap();
        assert_eq!(a.length_limit, 30.0);
        assert_eq!(a.sync_ssrc, 0x1234);
        assert_eq!(a.sync_frequency, 14_074_000.0);
        assert!(a.sync_record);
        assert_eq!(a.sync_pretrigger, -120);
        assert_eq!(a.force_sample_rate_error, 7);
        assert_eq!(a.wd_error_log.as_deref(), Some("/tmp/wd.log"));
        assert_eq!(a.wd_tolerance_seconds, 1.5);
        assert!(a.filter_500 && a.no_output && a.leaky_folding);
        assert_eq!(a.leaky_folding_filter, 0.95);
        assert_eq!(a.data.as_deref(), Some("239.1.2.3:5004"));
    }

    #[test]
    fn long_values_and_common_options_parse() {
        let a = args(&[
            "--directory=/tmp/rec",
            "--catmode",
            "--exec",
            "cat > $s.wav",
            "--minfiletime",
            "0.5",
            "--timeout",
            "7",
            "-v",
            "-v",
            "-j",
            "-S",
            "010", // C strtol base 0: leading zero is octal
            "--raw",
            "239.1.1.1",
        ])
        .unwrap();
        assert_eq!(a.directory, "/tmp/rec");
        assert!(!a.catmode, "--exec supersedes --stdout");
        assert_eq!(a.command.as_deref(), Some("cat > $s.wav"));
        assert_eq!(a.substantial_file_time, 0.5);
        assert_eq!(a.timeout, 7);
        assert_eq!(a.verbose, 2);
        assert!(a.jt);
        assert_eq!(a.ssrc, 8);
        assert!(a.raw);
        assert_eq!(a.data.as_deref(), Some("239.1.1.1"));
    }

    #[test]
    fn unknown_option_is_rejected() {
        assert!(args(&["--not-an-option"]).is_err());
    }

    #[test]
    fn period_and_minute_alignment_match_c() {
        // 12:34:56 in a 60-second period -> second 56.
        let ns = 12 * 3600 + 34 * 60 + 56;
        let ns = ns * 1_000_000_000;
        assert_eq!(seconds_in_period(ns, 60.0), 56);
        assert_eq!(seconds_in_period(ns, 15.0), 11);
        // Nearest period for 12:34:56 is 12:35:00 (4 s ahead).
        assert_eq!(
            expected_start_ns(ns, 60.0),
            (12 * 3600 + 35 * 60) * 1_000_000_000
        );
        // 12:34:29 rounds back to 12:34:00.
        let ns = (12 * 3600 + 34 * 60 + 29) * 1_000_000_000;
        assert_eq!(
            expected_start_ns(ns, 60.0),
            (12 * 3600 + 34 * 60) * 1_000_000_000
        );
    }

    #[test]
    fn next_file_time_preserves_initial_subsecond_and_adds_period() {
        let first = 1_000_000_000_123;
        assert_eq!(next_wd_file_time(0, first, 60.0), first);
        assert_eq!(
            next_wd_file_time(first, 2_000_000_000, 60.0),
            first + 60 * 1_000_000_000
        );
    }

    #[test]
    fn pps_start_uses_next_minute_and_pretrigger() {
        // 12:34:56.200, edge at RTP 1_000_000, 16 kHz.
        let now = (12 * 3600 + 34 * 60 + 56) * 1_000_000_000 + 200_000_000;
        let expected = pps_start_timestamp(1_000_000, now, 60.0, 16_000, 0).unwrap();
        // 4 seconds ahead -> 64_000 samples.
        assert_eq!(expected, 1_000_000 + 4 * 16_000);
        let with_pre = pps_start_timestamp(1_000_000, now, 60.0, 16_000, -80).unwrap();
        assert_eq!(with_pre, expected - 80);
    }

    #[test]
    fn pps_start_skips_exact_boundary_race() {
        // now exactly on a minute: C refuses to advance the sync timestamp.
        let now = (12 * 3600 + 35 * 60) * 1_000_000_000;
        assert_eq!(pps_start_timestamp(1_000, now, 60.0, 16_000, 0), None);
    }

    #[test]
    fn state_machine_startup_armed_active_done_cycle() {
        let rate = 10;
        let mut m = WdSyncMachine::new(60.0, rate, 0, 2.0);
        // Second 58: still startup.
        assert!(m.on_packet(58_000_000_000, 0, 10, None).is_empty());
        assert_eq!(m.state, SyncState::Startup);
        // Second 59: armed.
        m.on_packet(59_000_000_000, 10, 10, None);
        assert_eq!(m.state, SyncState::Armed);
        // Second 0: start file, write the whole packet.
        let ev = m.on_packet(60_000_000_000, 20, 10, None);
        assert_eq!(
            ev[0],
            WdEvent::Open {
                start_ts: 20,
                file_time_ns: 60_000_000_000
            }
        );
        assert_eq!(
            ev[1],
            WdEvent::Write {
                offset: 0,
                frames: 10
            }
        );
        assert_eq!(m.state, SyncState::Active);
        assert_eq!(m.samples_remaining, 600 - 10);
        // Complete the file; the close happens exactly at the budget.
        let ev = m.on_packet(61_000_000_000, 30, 590, None);
        assert_eq!(
            ev[0],
            WdEvent::Write {
                offset: 0,
                frames: 590
            }
        );
        assert_eq!(ev[1], WdEvent::Close);
        assert_eq!(m.state, SyncState::Done);
        // Next packet starts a new file, named one period after the first.
        let ev = m.on_packet(61_100_000_000, 620, 10, None);
        assert_eq!(
            ev[0],
            WdEvent::Open {
                start_ts: 620,
                file_time_ns: 120_000_000_000
            }
        );
        assert_eq!(
            ev[1],
            WdEvent::Write {
                offset: 0,
                frames: 10
            }
        );
        assert_eq!(m.state, SyncState::Active);
    }

    #[test]
    fn packet_spanning_file_boundary_splits_and_continues() {
        let rate = 10;
        let mut m = WdSyncMachine::new(60.0, rate, 0, 2.0);
        m.state = SyncState::Armed;
        // Start at :00 with a 10-frame packet.
        m.on_packet(60_000_000_000, 0, 10, None);
        assert_eq!(m.samples_remaining, 590);
        // A 600-frame packet cannot fit: 590 frames in the old file, 10 in
        // the new one, with a close/open in between.
        let ev = m.on_packet(61_000_000_000, 10, 600, None);
        assert_eq!(
            ev,
            vec![
                WdEvent::Write {
                    offset: 0,
                    frames: 590
                },
                WdEvent::Close,
                WdEvent::Open {
                    start_ts: 600,
                    file_time_ns: 120_000_000_000
                },
                WdEvent::Write {
                    offset: 590,
                    frames: 10
                },
            ]
        );
        // The new file has its own full budget; only 10 frames were written.
        assert_eq!(m.samples_remaining, 590);
        assert_eq!(m.state, SyncState::Active);
    }

    #[test]
    fn misaligned_first_sample_requests_resync() {
        let rate = 10;
        let mut m = WdSyncMachine::new(60.0, rate, 0, 2.0);
        m.state = SyncState::Armed;
        // Pretend the previous file just completed at :00 and the next packet
        // is 5 s late.  Opening the new file should flag a resync.
        m.state = SyncState::Done;
        let ev = m.on_packet(125_000_000_000, 0, 10, None);
        assert!(ev.contains(&WdEvent::Resync { delta_secs: 5.0 }));
        assert_eq!(m.state, SyncState::Resync);
    }

    #[test]
    fn resync_rotates_at_next_minute_after_half_file() {
        let rate = 10;
        let mut m = WdSyncMachine::new(60.0, rate, 0, 2.0);
        m.init_file(125_000_000_000, true);
        m.state = SyncState::Resync;
        m.file_open = true;
        // 550 frames of the short file (budget 600).
        m.on_packet(125_000_000_000, 0, 550, None);
        assert_eq!(m.samples_remaining, 50);
        // At :00 the short file is more than half full -> close/reopen.
        let ev = m.on_packet(180_000_000_000, 550, 10, None);
        assert_eq!(ev[0], WdEvent::Close);
        assert_eq!(
            ev[1],
            WdEvent::Open {
                start_ts: 550,
                file_time_ns: 180_000_000_000
            }
        );
        assert_eq!(
            ev[2],
            WdEvent::Write {
                offset: 0,
                frames: 10
            }
        );
        assert_eq!(m.state, SyncState::Active);
    }

    #[test]
    fn pps_mode_starts_at_sample_offset_inside_packet() {
        let rate = 10;
        let mut m = WdSyncMachine::new(60.0, rate, 0, 2.0);
        m.state = SyncState::Armed;
        // PPS start is at sample 5 of this 10-frame packet.
        let ev = m.on_packet(60_000_000_000, 1_000, 10, Some(1_005));
        assert_eq!(
            ev[0],
            WdEvent::Open {
                start_ts: 1_005,
                file_time_ns: 60_000_000_000
            }
        );
        assert_eq!(
            ev[1],
            WdEvent::Write {
                offset: 5,
                frames: 5
            }
        );
        assert_eq!(m.start_ts, 1_005);
    }

    #[test]
    fn jt_and_standard_names_follow_c() {
        // 2024-01-02 03:04:05.6 UTC
        let ns = 1_704_164_645_600_000_000i64;
        assert_eq!(
            jt_name(ns, 14_074_000.0, "usb"),
            "20240102T030406Z_14074000_usb"
        );
        // .4 s does not round up.
        let ns = 1_704_164_645_400_000_000i64;
        assert_eq!(
            jt_name(ns, 14_074_000.0, "usb"),
            "20240102T030405Z_14074000_usb"
        );
        assert_eq!(standard_name(0x1234, ns), "4660k2024-01-02T03:04:05.4Z");
    }

    #[test]
    fn force_sample_rate_error_changes_budget() {
        let m = WdSyncMachine::new(60.0, 10, -7, 2.0);
        assert_eq!(m.budget_frames(), 593);
    }

    #[test]
    fn substantial_file_tracks_first_fraction_of_second() {
        let rate = 1000;
        let mut m = WdSyncMachine::new(60.0, rate, 0, 2.0);
        m.init_file(0, true);
        m.file_open = true;
        m.write_frames(&mut Vec::new(), 0, 0, 0, 199);
        assert!(!m.substantial_file);
        m.write_frames(&mut Vec::new(), 0, 0, 0, 1);
        assert!(m.substantial_file);
    }

    fn tone_rms(rate: f64, hz: f64, notch: bool) -> f64 {
        let mut filt = Notch500::new(rate);
        let n = rate as usize;
        let mut sum = 0.0;
        let mut count = 0;
        for i in 0..n * 2 {
            let x = (2.0 * PI * hz * i as f64 / rate).sin();
            let y = if notch { filt.process(x, 0.0).0 } else { x };
            if i >= n / 2 {
                sum += y * y;
                count += 1;
            }
        }
        (sum / count as f64).sqrt()
    }

    #[test]
    fn notch_rejects_500hz_and_passes_1khz() {
        let at_500 = tone_rms(16_000.0, 500.0, true);
        let at_1000 = tone_rms(16_000.0, 1_000.0, true);
        let reference = tone_rms(16_000.0, 1_000.0, false);
        assert!(
            at_500 < at_1000 * 0.05,
            "500 Hz {at_500} vs 1 kHz {at_1000}"
        );
        // The passband gain is not unity (the numerator is a notch), but it
        // should not be attenuated to nothing.
        assert!(at_1000 > reference * 0.5);
    }

    #[test]
    fn notch_coefficients_match_c_formula() {
        let n = Notch500::new(16_000.0);
        let c = (2.0 * PI * 500.0 / 16_000.0).cos();
        assert!((n.b1 - -2.0 * c).abs() < 1e-12);
        assert!((n.a1 - -1.98 * c).abs() < 1e-12);
        assert!((n.a2 - 0.9801).abs() < 1e-12);
    }

    #[test]
    fn pps_detector_rejects_close_edges_and_counts_good_ones() {
        let rate = 16_000u32;
        let mut d = PpsDetector::new(false, false, 0.99, rate);
        // Construct a quadrature signal whose phase flips by 180 degrees
        // exactly one second into a two-second packet.
        let mut samples = Vec::new();
        for i in 0..(rate as usize) * 2 {
            let phase = if i < rate as usize { 0.0 } else { PI };
            samples.push(phase.cos() as f32);
            samples.push(phase.sin() as f32);
        }
        // First flip is at ts 16000, exactly on a second boundary and a full
        // second after the initial edge state.
        d.last_edge = 0;
        d.last_angle = 0.0;
        let edges = d.process_packet(0, &samples, 2, rate);
        assert!(!edges.is_empty());
        let edge = edges[0];
        assert_eq!(edge.timestamp, 16_000);
        assert!(!edge.noisy, "first edge is on a 1 s boundary");
        assert_eq!(d.pps_ok, 1);
        assert_eq!(d.pps_consecutive, 1);
    }

    #[test]
    fn pps_detector_reaches_the_ten_edge_sync_threshold() {
        let rate = 1000u32;
        let mut d = PpsDetector::new(false, false, 0.99, rate);
        let seconds = 12usize;
        let mut samples = Vec::new();
        for i in 0..seconds * rate as usize {
            // Flip phase every second; the first edge is at t=1 s.
            let phase = if (i / rate as usize) % 2 == 1 {
                PI
            } else {
                0.0
            };
            samples.push(phase.cos() as f32);
            samples.push(phase.sin() as f32);
        }
        let edges = d.process_packet(0, &samples, 2, rate);
        assert_eq!(edges.len(), seconds - 1);
        assert_eq!(d.pps_ok, (seconds - 1) as u64);
        assert_eq!(d.pps_noise, 0);
        assert_eq!(d.pps_consecutive, (seconds - 1) as u64);
        // The tenth consecutive edge is what C needs to move sync_start_ts.
        assert!(edges[9].consecutive >= 10);
    }

    #[test]
    fn rtp_checker_reports_raw_arrival_order_not_delivery_order() {
        let mut checker = RtpChecker::new();
        // First datagram initializes the expected values without an error.
        assert_eq!(checker.observe(0, 0, 240), RtpAnomalies::default());
        // Datagram 2 arrives before 1: both sequence and timestamp jump.
        let a = checker.observe(2, 480, 240);
        let seq = a.sequence.expect("sequence jump");
        assert_eq!((seq.expected, seq.received, seq.delta), (1, 2, 1));
        let ts = a.timestamp.expect("timestamp jump");
        assert_eq!((ts.expected, ts.received, ts.delta), (240, 480, 240));
        // The late datagram 1 is then reported too, which is exactly what C's
        // arrival-order wd_check() sees even though the audio is resequenced.
        let a = checker.observe(1, 240, 240);
        let seq = a.sequence.expect("late sequence");
        assert_eq!((seq.expected, seq.received, seq.delta), (3, 1, -2));
        let ts = a.timestamp.expect("late timestamp");
        // C prints the unsigned wrapping difference: 240 - 720.
        assert_eq!(
            (ts.expected, ts.received, ts.delta),
            (720, 240, 240u32.wrapping_sub(720))
        );

        // In sender/delivery order the same packets are clean.
        let mut ordered = RtpChecker::new();
        for (seq, timestamp) in [(0u16, 0u32), (1, 240), (2, 480)] {
            assert_eq!(
                ordered.observe(seq, timestamp, 240),
                RtpAnomalies::default()
            );
        }
    }

    #[test]
    fn rtp_checker_handles_sequence_and_timestamp_wrap() {
        let mut checker = RtpChecker::new();
        checker.observe(u16::MAX, u32::MAX - 99, 100);
        let a = checker.observe(0, 0, 100);
        assert!(a.sequence.is_none(), "0 follows 65535");
        assert!(a.timestamp.is_none(), "0 follows 2^32-100 + 100");
        let a = checker.observe(5, 200, 100);
        assert_eq!(a.sequence.unwrap().delta, 4);
        assert_eq!(a.timestamp.unwrap().delta, 100);
    }

    #[test]
    fn stream_skew_uses_clocktime_and_timesnap_like_c() {
        // start = clocktime - time_snap * 1e9 / samprate.
        assert_eq!(
            stream_start_ns(1_000_000_000_000, 16_000, 16_000),
            Some(999_000_000_000)
        );
        // C's integer division truncates.
        assert_eq!(stream_start_ns(0, 1, 3), Some(-333_333_333),);
        assert_eq!(stream_start_ns(0, 1, 0), None);

        let samples = [
            // 1 ms ahead of the reference below.
            StreamSkewSample {
                ssrc: 0x11,
                sample_rate: 16_000,
                clocktime_ns: 1_000_000_000_000,
                time_snap: 16_000,
                idle_ns: 0,
            },
            // Earliest stream start: becomes the zero-skew reference.
            StreamSkewSample {
                ssrc: 0x22,
                sample_rate: 16_000,
                clocktime_ns: 1_000_000_000_000,
                time_snap: 32_000,
                idle_ns: 0,
            },
            // Idle streams are not logged, even with an earlier start.
            StreamSkewSample {
                ssrc: 0x33,
                sample_rate: 16_000,
                clocktime_ns: 1_000_000_000_000,
                time_snap: 1_000_000,
                idle_ns: STREAM_SKEW_ACTIVE_NS,
            },
            // A stream without a sample rate is ignored.
            StreamSkewSample {
                ssrc: 0x44,
                sample_rate: 0,
                clocktime_ns: 1,
                time_snap: 1,
                idle_ns: 0,
            },
        ];
        let out = compute_stream_skews(&samples);
        assert_eq!(out.len(), 2);
        assert_eq!(out[0].ssrc, 0x11);
        assert_eq!(out[0].skew_ms, 1_000);
        assert_eq!(out[1].ssrc, 0x22);
        assert_eq!(out[1].skew_ms, 0);
        // C logs >= 20 ms at level 0, everything else at level 1.
        assert!(out[0].skew_ms >= 20);
        assert!(out[1].skew_ms < 20);
    }

    #[test]
    fn stream_skew_with_no_active_streams_is_empty() {
        let samples = [StreamSkewSample {
            ssrc: 1,
            sample_rate: 48_000,
            clocktime_ns: 1,
            time_snap: 1,
            idle_ns: STREAM_SKEW_ACTIVE_NS + 1,
        }];
        assert!(compute_stream_skews(&samples).is_empty());
    }

    #[test]
    fn stream_skew_gate_runs_once_per_status_second() {
        // C's `last_skew_ns` gate is driven by the status clocktime, not by
        // data packets.  Sub-second status beacons must not rerun the check.
        let mut gate = StreamSkewGate::new();
        assert_eq!(gate.last_clock_ns(), 0);
        assert!(gate.due(1_000_000_000));
        assert_eq!(gate.last_clock_ns(), 1_000_000_000);

        assert!(!gate.due(1_250_000_000));
        assert!(!gate.due(1_750_000_000));
        assert_eq!(gate.last_clock_ns(), 1_000_000_000);

        // Exactly one second after the previous check is due, matching C's
        // `>= BILLION` comparison.
        assert!(gate.due(2_000_000_000));
        assert_eq!(gate.last_clock_ns(), 2_000_000_000);
        assert!(!gate.due(2_999_999_999));
        assert!(gate.due(3_000_000_000));
    }

    #[test]
    fn stream_skew_gate_advances_on_status_only_intervals() {
        // No data packets arrive, but status beacons continue at 250 ms.
        // The skew path still gets a fresh status clock and runs at ~1 Hz.
        let mut gate = StreamSkewGate::new();
        let base = 1_700_000_000_000_000_000i64;
        let mut checks = 0;
        let mut sample_clock = 0;
        for step in 0..8 {
            let clock = base + step * 250_000_000;
            if gate.due(clock) {
                checks += 1;
                sample_clock = clock;
            }
        }
        assert_eq!(checks, 2);
        assert_eq!(sample_clock, base + 1_000_000_000);
    }

    #[test]
    fn stream_skew_active_window_filters_idle_and_rate_less_streams() {
        let rate = 48_000;
        let clock = 1_700_000_000_000i64;
        let samples = [
            StreamSkewSample {
                ssrc: 0x10,
                sample_rate: rate,
                clocktime_ns: clock,
                time_snap: 0,
                idle_ns: STREAM_SKEW_ACTIVE_NS - 1,
            },
            StreamSkewSample {
                ssrc: 0x20,
                sample_rate: rate,
                clocktime_ns: clock,
                time_snap: 0,
                // Exactly one second idle: C uses a strict `< BILLION`.
                idle_ns: STREAM_SKEW_ACTIVE_NS,
            },
            StreamSkewSample {
                ssrc: 0x30,
                sample_rate: 0,
                clocktime_ns: clock,
                time_snap: 0,
                idle_ns: 0,
            },
        ];
        let out = compute_stream_skews(&samples);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].ssrc, 0x10);
        assert_eq!(out[0].skew_ms, 0);
    }

    #[test]
    fn starting_timesnap_and_xattr_format_match_c() {
        let clocktime = 1_000_000_000i64;
        let ns = calculated_starting_timesnap(clocktime, 1_000, 1_000, 1_500).unwrap();
        assert_eq!(
            ns,
            clocktime + crate::GPS_EPOCH_UNIX * 1_000_000_000 + 500_000_000
        );
        // A previous RTP timestamp wraps the signed difference: 900 - 1500 is
        // -600 samples, i.e. 600 ms at 1 kHz.
        let earlier = calculated_starting_timesnap(clocktime, 1_000, 1_000, 900).unwrap();
        assert_eq!(earlier, ns - 600_000_000);
        assert_eq!(calculated_starting_timesnap(clocktime, 1_000, 0, 1), None);

        assert_eq!(
            start_timesnap_xattr(crate::GPS_EPOCH_UNIX * 1_000_000_000 + 500_000_000),
            "315964800.500000 s"
        );
        assert_eq!(gain_xattr(1.0), "0.000");
        assert_eq!(gain_xattr(10.0), "20.000");
        assert_eq!(gain_xattr(0.1), "-20.000");
        assert_eq!(gain_xattr(0.0), "-inf");
    }

    #[test]
    fn udp_queue_stats_parser_matches_group_and_wildcard() {
        let table = "\
  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode ref pointer drops
   0: 030201EF:1389 00000000:0000 07 0000000A:00000005 00:00000000 00000000  1000        0 12345 2 ffff 42
   1: 00000000:1388 00000000:0000 07 00000000:00000000 00:00000000 00000000  1000        0 12346 2 ffff 0
";
        let dest: SocketAddr = "239.1.2.3:5001".parse().unwrap();
        let s = parse_udp_queue_stats(table, dest).expect("matching socket");
        assert_eq!(s.tx_queue, 10);
        assert_eq!(s.rx_queue, 5);
        assert_eq!(s.drops, 42);
        let wildcard: SocketAddr = "239.9.9.9:5000".parse().unwrap();
        let w = parse_udp_queue_stats(table, wildcard).expect("wildcard socket");
        assert_eq!(w.drops, 0);
        let missing: SocketAddr = "239.9.9.9:5002".parse().unwrap();
        assert!(parse_udp_queue_stats(table, missing).is_none());
    }

    #[test]
    fn sync_diag_layout_is_c_compatible() {
        assert_eq!(std::mem::size_of::<SyncDiag>(), 136);
        assert_eq!(std::mem::offset_of!(SyncDiag, magic), 32);
        assert_eq!(std::mem::offset_of!(SyncDiag, start_ns), 48);
        assert_eq!(std::mem::offset_of!(SyncDiag, datagrams), 64);
        assert_eq!(std::mem::offset_of!(SyncDiag, sync_frequency), 120);
        assert_eq!(std::mem::offset_of!(SyncDiag, sync_snr), 128);
    }
}
