//! `wd-record` — WSPRDaemon minute-aligned recorder.
//!
//! In WSPRDaemon mode (`-W`) this is a native port of the C `wd-record.c`
//! state machine: files start on the UTC minute, follow the PPS edge of a
//! `--sync-ssrc` BPSK channel when configured, apply the optional 500 Hz
//! notch, resync after a late first sample, and publish the C
//! `/pcmrecord.bpsk-<pid>` diagnostic block.  Ordinary recording modes
//! (without `-W`) continue to use the mature `pcmrecord` implementation;
//! `-x` is forwarded as a one-shot length limit so it exits after one file
//! instead of using pcmrecord's `-L` segmentation.

use std::collections::HashMap;
use std::ffi::CString;
use std::io::{self, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, UdpSocket};
use std::path::{Path, PathBuf};
use std::process::{exit, Child, Command, Stdio};
use std::time::Instant;

use ka9q_radio::audio::{encode_pcm, stream_wav_header, WavSampleFormat, WavWriter};
use ka9q_radio::control::{channel_snr, ControlClient};
use ka9q_radio::netaudio::{AudioPacket, AudioStream, RawRtpPacket};
use ka9q_radio::record::{exec_substitute, payload_frame_bytes, ExecVars};
use ka9q_radio::rtp::Encoding;
use ka9q_radio::status::{ChannelStatus, DemodType, StatusType};
use ka9q_radio::util::{gps_time_ns, install_shutdown_handlers, shutdown_requested, unix_time_ns};
use ka9q_radio::wd::{
    self, parse_wd_args, period_secs, PpsDetector, RtpChecker, SyncDiag, SyncState, WdArgs,
    WdEvent, WdSyncMachine, SYNC_DIAG_MAGIC, SYNC_DIAG_VERSION,
};
use ka9q_radio::{DEFAULT_RTP_PORT, DEFAULT_STAT_PORT};

fn usage() {
    eprintln!(
        "wd-record {} (native WSPRDaemon recorder)\n\
         usage: wd-record [options] PCM_multicast_address\n\
           -c, --stdout/--catmode       stream one SSRC to stdout\n\
           -d, --directory DIR          recording directory (default .)\n\
           -e, --exec CMD               pipe each SSRC to a command\n\
           -f, --flush                  flush after each packet\n\
           -j, --jt                     K1JT file names\n\
           -m, --minfiletime SEC        substantial-file threshold (default 0.2)\n\
           -o, --source ADDR            accept data only from this source\n\
           -r, --raw                    use .raw suffix (WD mode still writes a WAV header)\n\
           -s, --subdirs                SSRC/year/month/day subdirectories\n\
           -t, --timeout SEC            close idle files (default 20)\n\
           -v, --verbose                diagnostics\n\
           -L, --lengthlimit SEC        file length (default 60 with -W)\n\
           -S, --ssrc SSRC              record only this SSRC\n\
           -x, --max_length SEC         one-shot mode (exit after a file)\n\
           -W, --wd_mode                WSPRDaemon minute-aligned mode\n\
           -E, --error N                add N samples to each file budget\n\
           -q, --wd_errors FILE         append wd diagnostics to FILE\n\
           -Y, --wd_tolerance SEC       resync threshold (default 2.0)\n\
               --sync-ssrc SSRC         BPSK PPS sync channel\n\
               --sync-frequency HZ      select the sync SSRC by tuned frequency\n\
               --sync-record            also record the sync channel\n\
               --sync-pretrigger N      shift the PPS start by N samples\n\
               --no-output              diagnostics only; record nothing\n\
               --filter-500             apply the 500 Hz I/Q notch to sync\n\
               --leaky-folding          enable C's leaky-folding sync path\n\
               --leaky-folding-filter F leaky-folding coefficient (default .99)\n",
        ka9q_radio::VERSION
    );
}

fn pcmrecord_command() -> String {
    if let Ok(exe) = std::env::current_exe() {
        let candidate = exe.with_file_name("pcmrecord");
        if candidate.exists() {
            return candidate.to_string_lossy().into_owned();
        }
    }
    "pcmrecord".into()
}

/// Non-WD recording still goes through `pcmrecord`, which implements the full
/// WAV/Ogg/exec option set.  Only options `pcmrecord` understands are passed.
fn pcmrecord_args(a: &WdArgs) -> Vec<String> {
    let mut out = Vec::new();
    if a.catmode {
        out.push("--stdout".into());
    }
    if let Some(command) = &a.command {
        out.push("-e".into());
        out.push(command.clone());
    }
    out.push("-d".into());
    out.push(a.directory.clone());
    if a.flush {
        out.push("--flush".into());
    }
    if a.jt {
        out.push("--jt".into());
    }
    if let Some(locale) = &a.locale {
        out.push("-l".into());
        out.push(locale.clone());
    }
    out.push("-m".into());
    out.push(a.substantial_file_time.to_string());
    if let Some(source) = &a.source {
        out.push("-o".into());
        out.push(source.clone());
    }
    if a.raw {
        out.push("--raw".into());
    }
    if a.subdirs {
        out.push("-s".into());
    }
    out.push("-t".into());
    out.push(a.timeout.to_string());
    for _ in 0..a.verbose {
        out.push("-v".into());
    }
    if a.length_limit > 0.0 && a.max_length <= 0.0 {
        out.push("-L".into());
        out.push(a.length_limit.to_string());
    }
    if a.ssrc != 0 {
        out.push("-S".into());
        out.push(format!("{:#x}", a.ssrc));
    }
    if a.max_length > 0.0 {
        // C wd-record `-x` is a one-shot length limit, not pcmrecord's
        // segmenting `-L`/`-x` synonym.
        out.push("-L".into());
        out.push(a.max_length.to_string());
        out.push("--one-shot".into());
    }
    if let Some(data) = &a.data {
        out.push(data.clone());
    }
    out
}

fn main() {
    let args = match parse_wd_args(std::env::args().skip(1)) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("wd-record: {e}");
            usage();
            exit(2);
        }
    };
    if args.help {
        usage();
        exit(0);
    }
    if args.version {
        println!("wd-record {}", ka9q_radio::VERSION);
        println!("wsprdaemon mode (-W): v0.16");
        exit(0);
    }

    // C prints these while parsing, regardless of mode.
    if args.force_sample_rate_error != 0 {
        eprintln!(
            "Warning: sample count error forced to {:+} samples",
            args.force_sample_rate_error
        );
    }
    if args.sync_ssrc != 0 {
        eprintln!("bpsk sync signal on SSRC {}", args.sync_ssrc);
    }
    if args.sync_frequency != 0.0 {
        eprintln!("bpsk sync signal at {:.0} Hz", args.sync_frequency);
    }
    if args.sync_record {
        eprintln!("recording bpsk sync channel");
    }
    if args.sync_pretrigger != 0 {
        eprintln!("bpsk pretrigger at {} samples", args.sync_pretrigger);
    }
    if args.filter_500 {
        eprintln!("500 Hz notch filter engaged");
    }
    if args.leaky_folding {
        eprintln!("Leaky folding engaged");
    }
    if args.leaky_folding_filter != 0.99 {
        eprintln!(
            "Leaky folding filter set to {:.4}",
            args.leaky_folding_filter
        );
    }

    if args.data.is_none() {
        eprintln!("wd-record: specify PCM multicast address");
        usage();
        exit(2);
    }

    // `--no-output` is a diagnostics-only mode even without `-W`; run the
    // native listener so BPSK/PPS and the shared diagnostic block work.
    if !args.wd_mode && !args.no_output {
        run_pcmrecord(&args);
        return;
    }

    if let Err(e) = run_wd(&args) {
        eprintln!("wd-record: {e}");
        exit(1);
    }
}

fn run_pcmrecord(args: &WdArgs) {
    let program = pcmrecord_command();
    let status = Command::new(&program)
        .args(pcmrecord_args(args))
        .status()
        .unwrap_or_else(|e| {
            eprintln!("wd-record: cannot run {program}: {e}");
            exit(1);
        });
    exit(status.code().unwrap_or(1));
}

// ---------------------------------------------------------------------------
// Logging and diagnostics
// ---------------------------------------------------------------------------

struct Logger {
    verbose: u8,
    error_log: Option<String>,
}

impl Logger {
    fn new(args: &WdArgs) -> Self {
        Self {
            verbose: args.verbose,
            error_log: args.wd_error_log.clone(),
        }
    }

    fn timestamp() -> String {
        let ns = unix_time_ns() as i64;
        let t = wd::utc_parts(ns).unwrap_or(wd::UtcParts {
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
            "{:04}-{:02}-{:02} {:02}:{:02}:{:02}.{:03} UTC: ",
            t.year, t.mon, t.day, t.hour, t.min, t.sec, t.millis
        )
    }

    fn log(&self, level: u8, message: &str) {
        if self.verbose < level {
            return;
        }
        let line = format!("{}{message}", Self::timestamp());
        if let Some(path) = &self.error_log {
            if let Ok(mut f) = std::fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(path)
            {
                let _ = writeln!(f, "{line}");
                return;
            }
        }
        eprintln!("{line}");
    }
}

/// Shared `/pcmrecord.bpsk-<pid>` block used by WSPRDaemon.
struct DiagShm {
    ptr: *mut SyncDiag,
    name: CString,
}

// The recorder is single-threaded; the mmap is only shared with readers.
unsafe impl Send for DiagShm {}

impl DiagShm {
    fn create(multicast: &str) -> io::Result<Self> {
        let name = CString::new(format!("/pcmrecord.bpsk-{}", std::process::id()))
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "bad shm name"))?;
        let fd = unsafe {
            libc::shm_open(
                name.as_ptr(),
                libc::O_RDWR | libc::O_CREAT | libc::O_TRUNC,
                0o600,
            )
        };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        let size = std::mem::size_of::<SyncDiag>();
        if unsafe { libc::ftruncate(fd, size as libc::off_t) } != 0 {
            let e = io::Error::last_os_error();
            unsafe { libc::close(fd) };
            return Err(e);
        }
        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                size,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            )
        };
        unsafe { libc::close(fd) };
        if ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        let ptr = ptr as *mut SyncDiag;
        let mut diag = SyncDiag::default();
        diag.magic = SYNC_DIAG_MAGIC;
        diag.version = SYNC_DIAG_VERSION;
        diag.pid = std::process::id();
        let bytes = multicast.as_bytes();
        let n = bytes.len().min(31);
        diag.multicast[..n].copy_from_slice(&bytes[..n]);
        diag.start_ns = gps_time_ns();
        diag.updated_ns = diag.start_ns;
        unsafe { std::ptr::write(ptr, diag) };
        Ok(Self { ptr, name })
    }

    fn update(&mut self, f: impl FnOnce(&mut SyncDiag)) {
        // SAFETY: the mapping is valid for the life of this object and the
        // recorder is single-threaded.
        unsafe { f(&mut *self.ptr) };
    }

    fn snapshot(&self) -> SyncDiag {
        unsafe { std::ptr::read_volatile(self.ptr) }
    }
}

impl Drop for DiagShm {
    fn drop(&mut self) {
        unsafe {
            libc::munmap(
                self.ptr as *mut libc::c_void,
                std::mem::size_of::<SyncDiag>(),
            );
            libc::shm_unlink(self.name.as_ptr());
        }
    }
}

// ---------------------------------------------------------------------------
// Native WSPRDaemon recorder
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct SessionKey {
    ssrc: u32,
    payload_type: u8,
    source: SocketAddr,
}

struct Session {
    ssrc: u32,
    payload_type: u8,
    rate: u32,
    channels: u8,
    encoding: Encoding,
    freq_hz: f64,
    demod: String,
    description: String,
    source: SocketAddr,
    multicast: SocketAddr,
    center_hz: i64,
    sink: Option<Sink>,
    path: PathBuf,
    machine: WdSyncMachine,
    start_seq: u16,
    last_active: Instant,
    /// C `last_active` as GPS nanoseconds, for `check_stream_skew()` idle.
    last_active_ns: i64,
    // C `wd_check()` bookkeeping.
    rtp_check: RtpChecker,
    last_filter_drops: i32,
    wrong_mode_warned: bool,
    max_tx_queue: u32,
    max_rx_queue: u32,
    max_drops: u32,
    last_queue_check: Instant,
    // Latest status snapshot used by the skew log and xattrs.
    clocktime_ns: i64,
    time_snap: u32,
    gain: f32,
    agc: bool,
    demod_type: DemodType,
    /// C `start_timesnap`, nanoseconds since the Unix epoch.
    start_timesnap: i64,
}

impl Session {
    fn new(pkt: &AudioPacket, status: &ChannelStatus, args: &WdArgs) -> Self {
        let mut session = Self::from_status(
            pkt.ssrc,
            pkt.source,
            pkt.sequence,
            status,
            pkt.rate.max(1),
            pkt.channels.max(1),
            pkt.encoding,
            args,
        );
        session.payload_type = pkt.payload_type;
        session
    }

    #[allow(clippy::too_many_arguments)]
    fn from_status(
        ssrc: u32,
        source: SocketAddr,
        start_seq: u16,
        status: &ChannelStatus,
        fallback_rate: u32,
        fallback_channels: u8,
        fallback_encoding: Encoding,
        args: &WdArgs,
    ) -> Self {
        let rate = if status.output_samprate > 0 {
            status.output_samprate as u32
        } else {
            fallback_rate.max(1)
        };
        let channels = if (1..=2).contains(&status.output_channels) {
            status.output_channels as u8
        } else {
            fallback_channels.max(1)
        };
        let encoding = if status.output_encoding != Encoding::NoEncoding {
            status.output_encoding
        } else {
            fallback_encoding
        };
        let mut machine = WdSyncMachine::new(
            args.length_limit,
            rate,
            args.force_sample_rate_error,
            args.wd_tolerance_seconds,
        );
        machine.substantial_secs = args.substantial_file_time;
        Self {
            ssrc,
            payload_type: 0,
            rate: rate.max(1),
            channels: channels.max(1),
            encoding,
            freq_hz: status.tune_freq,
            demod: status.demod_type.name().to_string(),
            description: String::new(),
            source,
            multicast: SocketAddr::from(([0, 0, 0, 0], 0)),
            center_hz: status.tune_freq.round() as i64,
            sink: None,
            path: PathBuf::new(),
            machine,
            start_seq,
            last_active: Instant::now(),
            last_active_ns: gps_time_ns() as i64,
            rtp_check: RtpChecker::new(),
            last_filter_drops: status.filter_drops,
            wrong_mode_warned: false,
            max_tx_queue: 0,
            max_rx_queue: 0,
            max_drops: 0,
            last_queue_check: Instant::now(),
            clocktime_ns: status.clocktime,
            time_snap: status.rtp_timesnap,
            gain: status.gain,
            agc: status.agc,
            demod_type: status.demod_type,
            start_timesnap: 0,
        }
    }

    fn update_status(&mut self, status: &ChannelStatus) {
        self.freq_hz = status.tune_freq;
        self.demod = status.demod_type.name().to_string();
        self.center_hz = status.tune_freq.round() as i64;
        self.clocktime_ns = status.clocktime;
        self.time_snap = status.rtp_timesnap;
        self.gain = status.gain;
        self.agc = status.agc;
        self.demod_type = status.demod_type;
    }

    fn open_file(
        &mut self,
        args: &WdArgs,
        pkt: &AudioPacket,
        status: Option<&ChannelStatus>,
        now_ns: i64,
        file_time_ns: i64,
        start_ts: u32,
    ) -> io::Result<()> {
        if self.sink.is_some() {
            return Ok(());
        }
        // C clear_queue_counters() when a new file starts.
        self.max_tx_queue = 0;
        self.max_rx_queue = 0;
        self.max_drops = 0;
        self.start_seq = pkt.sequence;
        if let Some(ns) = wd::calculated_starting_timesnap(
            self.clocktime_ns,
            self.time_snap,
            self.rate.max(1),
            start_ts,
        ) {
            self.start_timesnap = ns;
        }
        let ext = if args.raw { "raw" } else { "wav" };
        let stream_mode = args.catmode || args.command.is_some();
        if stream_mode {
            let format =
                WavSampleFormat::for_encoding(self.encoding).unwrap_or(WavSampleFormat::S16);
            let (mut writer, child): (Box<dyn Write>, Option<Child>) =
                if let Some(command) = &args.command {
                    let vars = ExecVars::from_packet(pkt, status, &self.description);
                    let command = exec_substitute(command, &vars);
                    let mut child = Command::new("sh")
                        .arg("-c")
                        .arg(&command)
                        .stdin(Stdio::piped())
                        .spawn()?;
                    let stdin = child.stdin.take().ok_or_else(|| {
                        io::Error::new(io::ErrorKind::BrokenPipe, "exec command has no stdin")
                    })?;
                    (Box::new(stdin), Some(child))
                } else {
                    (Box::new(io::stdout()), None)
                };
            let header = stream_wav_header(
                self.channels as u16,
                self.rate,
                format,
                self.center_hz,
                now_ns,
            );
            writer.write_all(&header)?;
            self.sink = Some(Sink::Stream {
                writer,
                format,
                child,
            });
            self.path = PathBuf::new();
            return Ok(());
        }

        self.path = build_path(
            args,
            self.ssrc,
            file_time_ns,
            self.freq_hz,
            &self.demod,
            ext,
        );
        if let Some(parent) = self.path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)?;
            }
        }
        self.sink = Some({
            let format = WavSampleFormat::for_encoding(self.encoding).ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::Unsupported,
                    format!("WD mode needs a PCM encoding, not {}", self.encoding.name()),
                )
            })?;
            // C's WSPRDaemon path calls start_wav_stream() even with --raw;
            // --raw only changes the suffix (and skips the header in the
            // ordinary, non-WD pcmrecord path).
            Sink::Wav(WavWriter::create_with_auxi_at_format(
                &self.path,
                self.channels as u16,
                self.rate,
                format,
                self.center_hz,
                now_ns,
            )?)
        });
        Ok(())
    }

    fn write_frames(
        &mut self,
        pkt: &AudioPacket,
        offset: u32,
        frames: u32,
        flush: bool,
    ) -> io::Result<()> {
        if frames == 0 {
            return Ok(());
        }
        let channels = self.channels.max(1) as usize;
        let total = pkt.samples.len() / channels;
        let start_frame = (offset as usize).min(total);
        let end_frame = ((offset as usize).saturating_add(frames as usize)).min(total);
        let samples = &pkt.samples[start_frame * channels..end_frame * channels];
        let Some(sink) = &mut self.sink else {
            return Ok(());
        };
        match sink {
            Sink::Wav(writer) => writer.write_f32(samples)?,
            Sink::Stream { writer, format, .. } => {
                let mut bytes = Vec::new();
                encode_pcm(samples, format.encoding(), &mut bytes);
                writer.write_all(&bytes)?;
                if flush {
                    writer.flush()?;
                }
            }
        }
        Ok(())
    }

    fn close_file(&mut self, args: &WdArgs, logger: &Logger) {
        if let Some(sink) = self.sink.take() {
            let path = self.path.clone();
            if let Err(e) = sink.finish() {
                eprintln!("wd-record: closing {}: {e}", path.display());
            }
            if !self.path.as_os_str().is_empty() {
                let substantial = self.machine.substantial_file;
                if !substantial {
                    let _ = std::fs::remove_file(&path);
                    logger.log(
                        1,
                        &format!(
                            "deleting short file {} ({:.3} s)",
                            path.display(),
                            self.machine.samples_written as f64 / self.rate.max(1) as f64
                        ),
                    );
                } else {
                    write_wd_xattrs(&path, self, args);
                    logger.log(
                        1,
                        &format!(
                            "SSRC {} closing '{}' {:.1} sec",
                            self.ssrc,
                            path.display(),
                            self.machine.samples_written as f64 / self.rate.max(1) as f64
                        ),
                    );
                }
            }
        }
        self.path.clear();
    }
}

enum Sink {
    Wav(WavWriter),
    Stream {
        writer: Box<dyn Write>,
        format: WavSampleFormat,
        child: Option<Child>,
    },
}

impl Sink {
    fn finish(self) -> io::Result<()> {
        match self {
            Sink::Wav(writer) => writer.finish(),
            Sink::Stream {
                mut writer,
                mut child,
                ..
            } => {
                writer.flush()?;
                drop(writer);
                if let Some(mut child) = child.take() {
                    let _ = child.wait();
                }
                Ok(())
            }
        }
    }
}

fn build_path(
    args: &WdArgs,
    ssrc: u32,
    file_time_ns: i64,
    freq_hz: f64,
    demod: &str,
    ext: &str,
) -> PathBuf {
    let name = if args.jt {
        wd::jt_name(file_time_ns, freq_hz, demod)
    } else {
        wd::standard_name(ssrc, file_time_ns)
    };
    let mut dir = PathBuf::from(&args.directory);
    if args.subdirs {
        if let Some(t) = wd::utc_parts(file_time_ns) {
            dir = dir
                .join(ssrc.to_string())
                .join(t.year.to_string())
                .join(t.mon.to_string())
                .join(t.day.to_string());
        }
    }
    dir.join(format!("{name}.{ext}"))
}

fn packet_frames(pkt: &AudioPacket) -> u32 {
    if let Some(fb) = payload_frame_bytes(pkt.encoding, pkt.channels.max(1)) {
        if fb > 0 && !pkt.payload.is_empty() {
            return (pkt.payload.len() / fb) as u32;
        }
    }
    (pkt.samples.len() / pkt.channels.max(1) as usize) as u32
}

fn resolve_source(text: &str) -> Option<IpAddr> {
    if let Ok(sa) = ka9q_radio::multicast::parse_dest(text, 0) {
        return Some(sa.ip());
    }
    text.parse().ok()
}

fn run_wd(args: &WdArgs) -> Result<(), String> {
    let spec = args.data.clone().ok_or("no data group")?;
    let dest =
        ka9q_radio::multicast::parse_dest(&spec, DEFAULT_RTP_PORT).map_err(|e| e.to_string())?;
    let source_ip = args.source.as_deref().and_then(resolve_source);
    let mut stream = AudioStream::join_with_status_source(dest, None, source_ip, None, 24_000, 1)
        .map_err(|e| e.to_string())?;
    // PCM is decoded into `samples`; keep the exact payload too for `--raw`.
    stream.set_raw_payload(true);
    stream.set_decode_opus_in_raw(false);
    // Feed `wd_check()` from the true socket arrival order, before
    // AudioStream's resequencing changes what the recorder sees.
    stream.set_raw_observation(true);
    install_shutdown_handlers();

    let logger = Logger::new(args);
    let mut diag = match DiagShm::create(&spec) {
        Ok(d) => Some(d),
        Err(e) => {
            logger.log(0, &format!("shared diagnostic area unavailable: {e}"));
            None
        }
    };
    logger.log(
        1,
        &format!("wd-record {} listening on {spec}", ka9q_radio::VERSION),
    );

    let mut sessions: HashMap<SessionKey, Session> = HashMap::new();
    let mut pps: Option<PpsDetector> = None;
    let mut sync_ssrc = args.sync_ssrc;
    let mut sync_frequency = args.sync_frequency;
    let mut sync_start_ts: u32 = 0;
    let control_group = if dest.ip().is_multicast() {
        Some(SocketAddr::new(dest.ip(), DEFAULT_STAT_PORT))
    } else {
        None
    };
    let mut skew_gate = wd::StreamSkewGate::new();

    loop {
        if shutdown_requested() {
            break;
        }
        let received = stream.recv_with_status(std::time::Duration::from_secs(1));
        // C's input_loop() polls the data and status sockets together; the
        // helper above already drained status beacons, including during
        // status-only intervals.
        refresh_session_status(&mut sessions, &stream.status_channels);

        // C calls wd_check() from input_loop() as each datagram is read from
        // the socket, before its own resequencing queue.  Do the same here.
        let raw_packets = stream.take_raw_packets();
        for raw in &raw_packets {
            if args.ssrc != 0 && raw.ssrc != args.ssrc {
                continue;
            }
            if let Some(ip) = source_ip {
                if raw.source.ip() != ip {
                    continue;
                }
            }
            // C only checks sessions created from status beacons.
            let Some(status) = stream.status_channels.get(&raw.ssrc).cloned() else {
                continue;
            };
            let info = stream.map.get(raw.payload_type);
            let fallback_rate = if info.samprate > 0 {
                info.samprate
            } else {
                stream.rate.max(1)
            };
            let fallback_channels = if info.channels > 0 {
                info.channels
            } else {
                stream.channels.max(1)
            };
            let fallback_encoding = if info.encoding != Encoding::NoEncoding {
                info.encoding
            } else {
                stream.encoding
            };
            let description = stream.frontend.description.clone();
            let session = sessions
                .entry(SessionKey {
                    ssrc: raw.ssrc,
                    payload_type: raw.payload_type,
                    source: raw.source,
                })
                .or_insert_with(|| {
                    let mut s = Session::from_status(
                        raw.ssrc,
                        raw.source,
                        raw.sequence,
                        &status,
                        fallback_rate,
                        fallback_channels,
                        fallback_encoding,
                        args,
                    );
                    s.payload_type = raw.payload_type;
                    s.multicast = dest;
                    s.description = description.clone();
                    s
                });
            session.update_status(&status);
            session.description = description;
            wd_check_raw(session, raw, &status, &mut diag, &logger);
            session.last_active = Instant::now();
            session.last_active_ns = gps_time_ns() as i64;
        }
        if args.wd_mode {
            log_stream_skew(&sessions, &mut skew_gate, &logger);
        }

        match received {
            Ok(Some(pkt)) => {
                if args.ssrc != 0 && pkt.ssrc != args.ssrc {
                    continue;
                }
                if let Some(ip) = source_ip {
                    if pkt.source.ip() != ip {
                        continue;
                    }
                }
                let status = stream.status_channels.get(&pkt.ssrc).cloned();
                if let Some(st) = &status {
                    if sync_frequency != 0.0 && st.tune_freq == sync_frequency {
                        sync_ssrc = pkt.ssrc;
                        sync_frequency = 0.0;
                        // A different BPSK channel has its own phase/edge
                        // history, just as C creates a fresh session for it.
                        pps = None;
                        logger.log(
                            0,
                            &format!(
                                "sync signal selected: SSRC {} at {:.0} Hz",
                                sync_ssrc, st.tune_freq
                            ),
                        );
                    }
                }
                // C creates sessions from status beacons; data that arrives
                // before the first beacon is dropped because the rate and
                // encoding are not yet known.
                let Some(status) = status else {
                    continue;
                };
                // C learns the radiod control/metadata group from the
                // STATUS_DEST_SOCKET TLV; fall back to the data group's
                // standard status port.
                let control_group = stream.frontend.metadata_dest.or(control_group);
                let is_sync = sync_ssrc != 0 && pkt.ssrc == sync_ssrc;
                let session = sessions
                    .entry(SessionKey {
                        ssrc: pkt.ssrc,
                        payload_type: pkt.payload_type,
                        source: pkt.source,
                    })
                    .or_insert_with(|| {
                        let mut s = Session::new(&pkt, &status, args);
                        s.multicast = dest;
                        s.description = stream.frontend.description.clone();
                        s
                    });
                session.update_status(&status);
                session.description = stream.frontend.description.clone();

                if is_sync {
                    bpsk_state_machine(
                        session,
                        &pkt,
                        &status,
                        &mut pps,
                        args,
                        &mut sync_start_ts,
                        &mut diag,
                        &control_group,
                        &logger,
                    );
                    if !args.sync_record {
                        session.last_active = Instant::now();
                        session.last_active_ns = gps_time_ns() as i64;
                        continue;
                    }
                }
                if args.no_output {
                    session.last_active = Instant::now();
                    session.last_active_ns = gps_time_ns() as i64;
                    continue;
                }

                let now_ns = unix_time_ns() as i64;
                let frames = packet_frames(&pkt);
                let pps_start = if sync_ssrc != 0 {
                    Some(sync_start_ts)
                } else {
                    None
                };
                let events = session
                    .machine
                    .on_packet(now_ns, pkt.timestamp, frames, pps_start);
                for event in events {
                    match event {
                        WdEvent::Open {
                            start_ts,
                            file_time_ns,
                        } => {
                            if let Err(e) = session.open_file(
                                args,
                                &pkt,
                                Some(&status),
                                now_ns,
                                file_time_ns,
                                start_ts,
                            ) {
                                logger.log(
                                    0,
                                    &format!("SSRC {} cannot open recording: {e}", pkt.ssrc),
                                );
                                session.machine.state = SyncState::Startup;
                                session.machine.file_open = false;
                            } else {
                                logger.log(
                                    1,
                                    &format!(
                                        "SSRC {} start file at ts {}, name time {}, state {:?}",
                                        pkt.ssrc, start_ts, file_time_ns, session.machine.state
                                    ),
                                );
                            }
                        }
                        WdEvent::Write { offset, frames } => {
                            if session.sink.is_some() {
                                if let Err(e) =
                                    session.write_frames(&pkt, offset, frames, args.flush)
                                {
                                    logger.log(0, &format!("SSRC {} write failed: {e}", pkt.ssrc));
                                    session.close_file(args, &logger);
                                    session.machine.state = SyncState::Startup;
                                    session.machine.file_open = false;
                                }
                            }
                        }
                        WdEvent::Close => {
                            session.close_file(args, &logger);
                            if args.max_length > 0.0 {
                                session.machine.complete = true;
                            }
                        }
                        WdEvent::Resync { delta_secs } => logger.log(
                            0,
                            &format!(
                                "SSRC {} first sample {:.3} s off; resync at next interval",
                                pkt.ssrc, delta_secs
                            ),
                        ),
                    }
                }
                session.last_active = Instant::now();
                session.last_active_ns = gps_time_ns() as i64;
                if args.max_length > 0.0
                    && !sessions.is_empty()
                    && sessions.values().all(|s| s.machine.complete)
                {
                    // C `-x` is a one-shot switch in WD mode: once every
                    // session has closed a file, exit.
                    break;
                }
            }
            Ok(None) => {
                let now = Instant::now();
                let stale: Vec<SessionKey> = sessions
                    .iter()
                    .filter(|(_, s)| {
                        now.duration_since(s.last_active).as_secs_f64()
                            >= args.timeout.max(0) as f64
                    })
                    .map(|(ssrc, _)| *ssrc)
                    .collect();
                for ssrc in stale {
                    if let Some(session) = sessions.get_mut(&ssrc) {
                        session.close_file(args, &logger);
                        session.machine.file_open = false;
                    }
                }
            }
            Err(e) => {
                eprintln!("wd-record: {e}");
                break;
            }
        }
    }

    for (_, mut session) in sessions {
        session.close_file(args, &logger);
    }
    if let Some(d) = &diag {
        let s = d.snapshot();
        logger.log(
            1,
            &format!(
                "datagrams {} seq errors {} ts errors {} drops {} PPS ok {} noise {} consecutive {} sync freq {:.0} SNR {:.1} dB",
                s.datagrams,
                s.seq_errors,
                s.ts_errors,
                s.dropped_blocks,
                s.pps_ok,
                s.pps_noise,
                s.pps_consecutive,
                s.sync_frequency,
                s.sync_snr
            ),
        );
    }
    Ok(())
}

/// Payload frames using the status-derived channel/encoding, matching C's
/// `buffer_size / framesize` in `wd_check()`.
fn raw_packet_frames(session: &Session, raw: &RawRtpPacket) -> u32 {
    if let Some(fb) = payload_frame_bytes(session.encoding, session.channels) {
        if fb > 0 {
            return (raw.payload_len / fb) as u32;
        }
    }
    0
}

/// Apply the latest status beacons to sessions that have already received
/// data.  C updates `sp->chan` from every status packet before calling
/// `check_stream_skew()`, so a status-only period still advances each
/// session's clocktime.  Sessions are not created here: C's status-only
/// sessions have a zero `last_active` and are filtered from the skew log
/// until data arrives anyway.
fn refresh_session_status(
    sessions: &mut HashMap<SessionKey, Session>,
    status_channels: &HashMap<u32, ChannelStatus>,
) {
    for session in sessions.values_mut() {
        if let Some(status) = status_channels.get(&session.ssrc) {
            session.update_status(status);
        }
    }
}

/// C `check_stream_skew()`: about once per status-second, log each active
/// stream's start-time skew.  The gate carries the previous status clocktime
/// so this runs at ~1 Hz, not on every datagram or receive timeout.
fn log_stream_skew(
    sessions: &HashMap<SessionKey, Session>,
    gate: &mut wd::StreamSkewGate,
    logger: &Logger,
) {
    let Some(latest) = sessions
        .values()
        .map(|s| s.clocktime_ns)
        .filter(|&t| t > 0)
        .max()
    else {
        return;
    };
    if !gate.due(latest) {
        return;
    }

    let now_gps = gps_time_ns() as i64;
    let samples: Vec<wd::StreamSkewSample> = sessions
        .values()
        .filter(|s| s.rate > 0 && s.clocktime_ns > 0)
        .map(|s| wd::StreamSkewSample {
            ssrc: s.ssrc,
            sample_rate: s.rate,
            clocktime_ns: s.clocktime_ns,
            time_snap: s.time_snap,
            idle_ns: now_gps.saturating_sub(s.last_active_ns),
        })
        .collect();

    for skew in wd::compute_stream_skews(&samples) {
        // C uses level 0 for >= 20 ms and level 1 otherwise.
        let level = if skew.skew_ms >= 20 { 0 } else { 1 };
        logger.log(
            level,
            &format!(
                "SSRC {:8}: snap: {} skew: {:4} ms stream start: {}",
                skew.ssrc,
                skew.time_snap,
                skew.skew_ms,
                ka9q_radio::dump::format_gps_time(skew.stream_start_ns)
            ),
        );
    }
}

fn wd_check_raw(
    session: &mut Session,
    raw: &RawRtpPacket,
    status: &ChannelStatus,
    diag: &mut Option<DiagShm>,
    logger: &Logger,
) {
    if let Some(d) = diag {
        d.update(|s| s.datagrams += 1);
    }
    if session.last_queue_check.elapsed() >= std::time::Duration::from_secs(1) {
        session.last_queue_check = Instant::now();
        if let Some(q) = ka9q_radio::wd::read_udp_queue_stats(session.multicast) {
            session.max_tx_queue = session.max_tx_queue.max(q.tx_queue);
            session.max_rx_queue = session.max_rx_queue.max(q.rx_queue);
            session.max_drops = session.max_drops.max(q.drops);
        }
    }
    let queue_text = format!(
        " (tx {} rx {} drops {})",
        session.max_tx_queue, session.max_rx_queue, session.max_drops
    );

    let frames = raw_packet_frames(session, raw);
    let first_check = !session.rtp_check.is_initialized();
    let anomalies = session
        .rtp_check
        .observe(raw.sequence, raw.timestamp, frames);
    if let Some(a) = anomalies.sequence {
        if let Some(d) = diag {
            d.update(|s| s.seq_errors += 1);
        }
        logger.log(
            0,
            &format!(
                "Weird rtp.seq: expected {}, received {} (delta {}) on SSRC {}{queue_text}",
                a.expected, a.received, a.delta, raw.ssrc
            ),
        );
    }
    if let Some(a) = anomalies.timestamp {
        if let Some(d) = diag {
            d.update(|s| s.ts_errors += 1);
        }
        logger.log(
            0,
            &format!(
                "Weird rtp.timestamp: expected {}, received {} (delta {}) on SSRC {}{queue_text}",
                a.expected, a.received, a.delta, raw.ssrc
            ),
        );
    }

    if !first_check && session.last_filter_drops != status.filter_drops {
        let delta = (status.filter_drops - session.last_filter_drops).max(0) as u64;
        if let Some(d) = diag {
            d.update(|s| s.dropped_blocks += delta);
        }
        logger.log(
            0,
            &format!(
                "Weird block_drops: expected {}, received {} on SSRC {}{queue_text}",
                session.last_filter_drops, status.filter_drops, raw.ssrc
            ),
        );
    }
    session.last_filter_drops = status.filter_drops;
    if let Some(d) = diag {
        d.update(|s| s.updated_ns = gps_time_ns());
    }
}

#[allow(clippy::too_many_arguments)]
fn bpsk_state_machine(
    session: &mut Session,
    pkt: &AudioPacket,
    status: &ChannelStatus,
    pps: &mut Option<PpsDetector>,
    args: &WdArgs,
    sync_start_ts: &mut u32,
    diag: &mut Option<DiagShm>,
    control_group: &Option<SocketAddr>,
    logger: &Logger,
) {
    if session.encoding != Encoding::F32Le
        || session.channels != 2
        || status.demod_type != DemodType::Linear
    {
        if !session.wrong_mode_warned {
            logger.log(
                0,
                &format!(
                    "SSRC {} demod {} channels {} encoding {} unsupported! Must be 2 channel IQ float",
                    session.ssrc,
                    session.demod,
                    session.channels,
                    session.encoding.name()
                ),
            );
            fix_mode(*control_group, session.ssrc, session.rate, logger);
        }
        session.wrong_mode_warned = true;
        return;
    }
    session.wrong_mode_warned = false;

    if pps.is_none() {
        pps.replace(PpsDetector::new(
            args.filter_500,
            args.leaky_folding,
            args.leaky_folding_filter,
            session.rate,
        ));
    }
    let detector = pps.as_mut().unwrap();
    let now_ns = unix_time_ns() as i64;
    let edges =
        detector.process_packet(pkt.timestamp, &pkt.samples, session.channels, session.rate);
    for edge in &edges {
        if !edge.noisy && edge.consecutive >= 10 {
            if let Some(start) = wd::pps_start_timestamp(
                edge.timestamp,
                now_ns,
                args.length_limit,
                session.rate,
                args.sync_pretrigger,
            ) {
                *sync_start_ts = start;
                logger.log(
                    1,
                    &format!(
                        "SSRC {} PPS edge at ts {}, sync start now {} (consecutive {})",
                        session.ssrc, edge.timestamp, start, edge.consecutive
                    ),
                );
            } else {
                logger.log(
                    1,
                    "skip this starting TS update to avoid a race with the other sessions",
                );
            }
        } else if logger.verbose >= 1 {
            logger.log(
                1,
                &format!(
                    "SSRC {} PPS edge at ts {} ({}) consecutive {}",
                    session.ssrc,
                    edge.timestamp,
                    if edge.noisy { "noise" } else { "ok" },
                    edge.consecutive
                ),
            );
        }
    }
    let snr = channel_snr(status);
    if let Some(d) = diag {
        let ok = detector.pps_ok;
        let noise = detector.pps_noise;
        let consecutive = detector.pps_consecutive;
        let freq = session.freq_hz;
        d.update(|s| {
            s.pps_ok = ok;
            s.pps_noise = noise;
            s.pps_consecutive = consecutive;
            s.datagrams += 1;
            s.sync_frequency = freq;
            s.sync_snr = snr;
            s.updated_ns = gps_time_ns();
        });
    }
    if period_secs(args.length_limit) > 0 && session.last_active.elapsed().as_secs() >= 59 {
        logger.log(
            1,
            &format!(
                "SSRC {} PPS ok {} noise {} consecutive {} sync TS {} last edge {}",
                session.ssrc,
                detector.pps_ok,
                detector.pps_noise,
                detector.pps_consecutive,
                *sync_start_ts,
                detector.last_edge
            ),
        );
    }
}

fn fix_mode(group: Option<SocketAddr>, ssrc: u32, rate: u32, logger: &Logger) {
    let Some(group) = group else {
        return;
    };
    let low = -(rate as f32) / 2.0 + 50.0;
    let high = (rate as f32) / 2.0 - 50.0;
    let tag = gps_time_ns() & 0xffff_ffff;
    let packet = ControlClient::command_packet(ssrc, tag, |e| {
        e.string(StatusType::PRESET, "iq");
        e.int32(StatusType::OUTPUT_ENCODING, Encoding::F32Le as i32 as u32);
        e.float(StatusType::GAIN, 0.0);
        e.boolean(StatusType::AGC_ENABLE, false);
        e.float(StatusType::LOW_EDGE, low);
        e.float(StatusType::HIGH_EDGE, high);
    });
    let bind = if group.is_ipv4() {
        SocketAddr::new(IpAddr::V4(Ipv4Addr::UNSPECIFIED), 0)
    } else {
        "[::]:0".parse().unwrap()
    };
    match UdpSocket::bind(bind).and_then(|s| s.send_to(&packet, group)) {
        Ok(_) => logger.log(
            0,
            &format!(
                "SSRC {ssrc}, samprate {rate}: sent IQ/F32LE mode fix ({low:.0} to {high:.0} Hz)"
            ),
        ),
        Err(e) => logger.log(0, &format!("SSRC {ssrc}: control command send failed: {e}")),
    }
}

// ---------------------------------------------------------------------------
// Extended attributes (best effort, like pcmrecord.c)
// ---------------------------------------------------------------------------

fn write_wd_xattrs(path: &Path, session: &Session, args: &WdArgs) {
    #[cfg(target_os = "linux")]
    {
        use std::os::unix::ffi::OsStrExt;
        let Ok(cpath) = std::ffi::CString::new(path.as_os_str().as_bytes()) else {
            return;
        };
        let set = |key: &str, value: &str| {
            let Ok(name) = std::ffi::CString::new(format!("user.{key}")) else {
                return;
            };
            unsafe {
                libc::setxattr(
                    cpath.as_ptr(),
                    name.as_ptr(),
                    value.as_ptr() as *const libc::c_void,
                    value.len(),
                    0,
                );
            }
        };
        set("encoding", session.encoding.name());
        set("samprate", &session.rate.to_string());
        set("channels", &session.channels.to_string());
        set("ssrc", &session.ssrc.to_string());
        set("frequency", &format!("{:.3}", session.freq_hz));
        set("demod", &session.demod);
        set("source", &session.source.to_string());
        set("multicast", &session.multicast.to_string());
        let ns = session.machine.file_time_ns;
        let sec = ns.div_euclid(1_000_000_000);
        let nsec = ns.rem_euclid(1_000_000_000);
        set("unixstarttime", &format!("{sec}.{nsec:09}"));
        set("Start RTP timestamp", &session.machine.start_ts.to_string());
        set("Start RTP seq", &session.start_seq.to_string());
        set(
            "Start timesnap",
            &wd::start_timesnap_xattr(session.start_timesnap),
        );
        set("Pretrigger", &args.sync_pretrigger.to_string());
        if !session.description.is_empty() {
            set("description", &session.description);
        }
        if session.machine.starting_offset != 0 {
            set(
                "starting offset",
                &session.machine.starting_offset.to_string(),
            );
        }
        if session.demod_type == DemodType::Linear && !session.agc {
            set("gain", &wd::gain_xattr(session.gain));
        }
        set(
            "samples written",
            &session.machine.samples_written.to_string(),
        );
        set(
            "total samples",
            &session.machine.total_file_samples.to_string(),
        );
        let now = unix_time_ns() as i64;
        let end_sec = now.div_euclid(1_000_000_000);
        let end_nsec = now.rem_euclid(1_000_000_000);
        set("end time", &format!("{end_sec}.{end_nsec:09}"));
        if ns != 0 {
            set("elapsed", &format!("{:.6}", (now - ns) as f64 / 1e9));
            set(
                "drift",
                &format!(
                    "{:.6}",
                    (session.machine.file_time_ns - session.machine.wd_file_time_ns) as f64 / 1e9
                ),
            );
        }
        if args.sync_ssrc != 0 {
            set("PPS RTP timestamp", &session.machine.start_ts.to_string());
        }
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (path, session, args);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ka9q_radio::wd::WdArgs;

    #[test]
    fn max_length_is_forwarded_as_one_shot_length() {
        let args = WdArgs {
            directory: "/tmp".into(),
            max_length: 5.0,
            ..WdArgs::default()
        };
        let out = pcmrecord_args(&args);
        assert!(out.windows(2).any(|w| w == ["-L", "5"]), "{out:?}");
        assert!(out.iter().any(|a| a == "--one-shot"), "{out:?}");
        assert!(!out.iter().any(|a| a == "-x"), "{out:?}");
    }

    #[test]
    fn ordinary_length_still_segments() {
        let args = WdArgs {
            directory: "/tmp".into(),
            length_limit: 30.0,
            ..WdArgs::default()
        };
        let out = pcmrecord_args(&args);
        assert!(out.windows(2).any(|w| w == ["-L", "30"]), "{out:?}");
        assert!(!out.iter().any(|a| a == "--one-shot"), "{out:?}");
    }

    #[test]
    fn max_length_wins_over_length_limit() {
        let args = WdArgs {
            directory: "/tmp".into(),
            length_limit: 60.0,
            max_length: 5.0,
            ..WdArgs::default()
        };
        let out = pcmrecord_args(&args);
        assert_eq!(out.iter().filter(|a| *a == "-L").count(), 1, "{out:?}");
        assert!(out.windows(2).any(|w| w == ["-L", "5"]), "{out:?}");
        assert!(out.iter().any(|a| a == "--one-shot"), "{out:?}");
    }
}
