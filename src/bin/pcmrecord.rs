//! `pcmrecord` — record RTP PCM/Opus streams to WAV, raw or Ogg Opus files.
//!
//! Opus streams are muxed losslessly into Ogg Opus by default (as in the C
//! tool) using the exact RTP payloads; RTP timestamp gaps and DTX pauses are
//! filled with the standard Opus silence packets so the granule timeline (and
//! therefore file duration and playback sync) survives packet loss.  `--wav`
//! forces the decoded 16-bit PCM fallback and `--raw` selects headerless
//! output.  PCM streams are written
//! as WAV (16-bit by default; F32/F16 keep their native format), or — with
//! `--raw` — as the exact RTP payload bytes for the advertised encoding
//! (float, mu-law, A-law, S16BE/S16LE, ...).  F32 recordings use the C tool's
//! extended `fmt ` chunk plus a `fact` chunk; F16 follows its
//! `AudioFormat = 0` convention.  Recording
//! files use the C pcmrecord naming convention (SSRC, UTC timestamp, optional
//! K1JT mode, optional `ssrc/year/month/day` subdirectories), support
//! duration/size segmentation, `--pad`/`--reset` period alignment, per-SSRC
//! sessions, idle timeouts and an SDR Console `auxi` chunk carrying the
//! center frequency and start/stop times.

use std::collections::HashMap;
use std::fs::File;
use std::io::{self, Write};
use std::net::{IpAddr, SocketAddr};
use std::path::{Path, PathBuf};
use std::process::{exit, Child, Command, Stdio};
use std::time::Instant;

use ka9q_radio::audio::{encode_pcm, stream_wav_header, WavSampleFormat, WavWriter};
use ka9q_radio::config::Dictionary;
use ka9q_radio::netaudio::{gap_silence, AudioPacket, AudioStream, MAX_GAP_FRAMES};
use ka9q_radio::oggopus::{
    opus_gap_frames, opus_packet_samples, write_opus_silence, OggOpusOptions, OggOpusWriter,
};
use ka9q_radio::record::{
    choose_format, exec_substitute, payload_frame_bytes, payload_frames, segment_plan,
    sender_time_ns, ExecVars, RecordFormat,
};
use ka9q_radio::rtp::Encoding;
use ka9q_radio::util::{
    f32_to_i16_sat, format_socket, install_shutdown_handlers, shutdown_requested,
};

struct Options {
    data: Option<String>,
    section: Option<String>,
    status_group: Option<String>,
    iface: Option<String>,
    rate: u32,
    channels: u8,
    directory: PathBuf,
    output: Option<PathBuf>,
    to_stdout: bool,
    exec: Option<String>,
    duration: Option<f64>,
    max_packets: Option<u64>,
    center_override: Option<i64>,
    ssrc_filter: Option<u32>,
    source_ip: Option<IpAddr>,
    raw: bool,
    ogg: bool,
    wav: bool,
    subdirs: bool,
    jt: bool,
    prefix_source: bool,
    length: Option<f64>,
    /// `--one-shot`: stop after one length-limited file per session.  This is
    /// the C `wd-record -x` behaviour (it is deliberately not the same as
    /// `pcmrecord -x`, which C treats as a `-L` synonym).
    one_shot: bool,
    max_size: Option<u64>,
    min_file_time: f64,
    timeout: f64,
    reacquire: bool,
    pad: bool,
    reset: bool,
    flush: bool,
    verbose: u8,
}

fn usage() {
    eprintln!(
        "pcmrecord {}\n\
         usage: pcmrecord [options] [config.conf]\n\
           --data GROUP          audio multicast group\n\
           --channel NAME        config section providing data=\n\
           --status NAME         status group for channel metadata\n\
           -S, --ssrc SSRC       record only this SSRC (0 = all)\n\
           -o, --source NAME     only accept data from this source\n\
           --iface IFACE         network interface\n\
           --rate HZ             fallback sample rate (default 24000)\n\
           --channels N          fallback channels (default 1)\n\
           --center HZ           override auxi center frequency\n\
           -d, --directory DIR   recordings directory (default .)\n\
           --output FILE         exact output file (single stream)\n\
           -c, --catmode         stream the payload (Ogg for Opus) to stdout\n\
           -e, --exec CMD        pipe the stream to a shell command ($d $h $k\n\
                                 $m $c $r $s $f and $$ are substituted)\n\
           -r, --raw             headerless exact RTP payload instead of WAV\n\
                                 (ignored for Opus unless --wav is given)\n\
           --ogg                 Ogg Opus for Opus streams (default)\n\
           --wav, --no-ogg       force decoded WAV for Opus streams\n\
           -L, --length SEC      segment files by duration (--lengthlimit,\n\
                                 --limit and --max_length are synonyms)\n\
           --one-shot            stop after one length-limited file per stream\n\
                                 (wd-record -x semantics)\n\
           --max-size BYTES      segment files by data size\n\
           -m, --minfiletime SEC delete files shorter than this (default 0.2)\n\
           -t, --timeout SEC     close idle sessions (default 20)\n\
           -j, --jt              K1JT-style file names\n\
           -p, --prefix-source   prefix file names with source ip:port\n\
           -s, --subdirs         use SSRC/year/month/day subdirectories\n\
           -4, --ft4             FT4 preset (--jt + 7.5 s segments + padding)\n\
           -8, --ft8             FT8 preset (--jt + 15 s segments + padding)\n\
           -w, --wspr            WSPR preset (--jt + 120 s segments + padding)\n\
           -P, --pad             align the first file to a length boundary\n\
           -R, --reset           align later files to the length boundary\n\
           -f, --flush           flush output frequently\n\
           --reacquire           accepted for C compatibility\n\
           --duration SEC        stop after SEC\n\
           --count N             stop after N data packets\n\
           -v, --verbose         diagnostics\n",
        ka9q_radio::VERSION
    );
}

fn take_arg(it: &mut std::iter::Skip<std::env::Args>, label: &str) -> String {
    it.next().unwrap_or_else(|| {
        eprintln!("{label}: missing argument");
        exit(2)
    })
}

fn take_number(it: &mut std::iter::Skip<std::env::Args>, label: &str) -> f64 {
    let v = take_arg(it, label);
    ka9q_radio::config::parse_number(&v)
        .or_else(|| v.parse().ok())
        .unwrap_or(0.0)
}

/// UTC fields used for file naming and the auxi chunk.
#[derive(Clone, Copy)]
struct Utc {
    year: i32,
    mon: u32,
    day: u32,
    hour: u32,
    min: u32,
    sec: u32,
    tenths: u32,
}

fn utc_parts(unix_ns: i64, round_seconds: bool) -> Option<Utc> {
    let ns = if round_seconds {
        unix_ns.saturating_add(500_000_000)
    } else {
        unix_ns
    };
    let secs = ns.div_euclid(1_000_000_000);
    let tenths = ((unix_ns.rem_euclid(1_000_000_000) / 100_000_000) % 10) as u32;
    let t = secs as libc::time_t;
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    if unsafe { libc::gmtime_r(&t as *const libc::time_t, &mut tm) }.is_null() {
        return None;
    }
    Some(Utc {
        year: tm.tm_year + 1900,
        mon: (tm.tm_mon + 1).max(1) as u32,
        day: tm.tm_mday.max(1) as u32,
        hour: tm.tm_hour.max(0) as u32,
        min: tm.tm_min.max(0) as u32,
        sec: tm.tm_sec.max(0) as u32,
        tenths,
    })
}

fn parse_ssrc_c(s: &str) -> Option<u32> {
    let t = s.trim();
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

fn main() {
    let mut opts = Options {
        data: None,
        section: None,
        status_group: None,
        iface: None,
        rate: 24_000,
        channels: 1,
        directory: PathBuf::from("."),
        output: None,
        to_stdout: false,
        exec: None,
        duration: None,
        max_packets: None,
        center_override: None,
        ssrc_filter: None,
        source_ip: None,
        raw: false,
        ogg: false,
        wav: false,
        subdirs: false,
        jt: false,
        prefix_source: false,
        length: None,
        one_shot: false,
        max_size: None,
        min_file_time: 0.2,
        timeout: 20.0,
        reacquire: false,
        pad: false,
        reset: false,
        flush: false,
        verbose: 0,
    };
    let mut config = None;
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        match a.as_str() {
            "-h" | "--help" => {
                usage();
                exit(0);
            }
            "-V" | "--version" => {
                println!("pcmrecord {}", ka9q_radio::VERSION);
                exit(0);
            }
            "-d" | "--directory" => opts.directory = PathBuf::from(take_arg(&mut it, &a)),
            "--data" => opts.data = Some(take_arg(&mut it, &a)),
            "--channel" => opts.section = Some(take_arg(&mut it, &a)),
            "--status" => opts.status_group = Some(take_arg(&mut it, &a)),
            "-c" | "--catmode" => opts.to_stdout = true,
            "-s" | "--subdirs" | "--subdirectories" => opts.subdirs = true,
            "-S" | "--ssrc" => {
                let v = take_arg(&mut it, &a);
                // C uses strtol(...,0), so 0x hex, leading-zero octal and
                // invalid values (which become 0 = no filter) are accepted.
                match parse_ssrc_c(&v) {
                    Some(0) | None => opts.ssrc_filter = None,
                    Some(s) => opts.ssrc_filter = Some(s),
                }
            }
            "-o" | "--source" => {
                let v = take_arg(&mut it, &a);
                opts.source_ip = resolve_source(&v);
            }
            "--output" => opts.output = Some(PathBuf::from(take_arg(&mut it, &a))),
            "--iface" => opts.iface = Some(take_arg(&mut it, &a)),
            "--rate" => opts.rate = take_arg(&mut it, &a).parse().unwrap_or(opts.rate),
            "--channels" => opts.channels = take_arg(&mut it, &a).parse().unwrap_or(opts.channels),
            "--center" => opts.center_override = Some(take_number(&mut it, &a).round() as i64),
            "--stdout" => opts.to_stdout = true,
            "-e" | "--exec" => opts.exec = Some(take_arg(&mut it, &a)),
            "-r" | "--raw" => opts.raw = true,
            "--ogg" | "--ogg-opus" => opts.ogg = true,
            "--wav" | "--no-ogg" => opts.wav = true,
            "-L" | "--length" | "--lengthlimit" | "--limit" | "-x" | "--max-length"
            | "--max_length" => {
                let v = take_number(&mut it, &a).abs();
                if v > 0.0 {
                    opts.length = Some(v);
                }
            }
            "--max-size" => {
                opts.max_size = take_arg(&mut it, &a).parse::<u64>().ok().filter(|v| *v > 0);
            }
            "--one-shot" => opts.one_shot = true,
            "-m" | "--minfiletime" | "--mintime" => {
                opts.min_file_time = take_number(&mut it, &a).abs()
            }
            "-t" | "--timeout" => opts.timeout = take_number(&mut it, &a),
            "-j" | "--jt" => opts.jt = true,
            "-p" | "--prefix-source" => opts.prefix_source = true,
            "-4" | "--ft4" => {
                opts.jt = true;
                opts.length = Some(7.5);
                opts.pad = true;
                opts.reset = true;
            }
            "-8" | "--ft8" => {
                opts.jt = true;
                opts.length = Some(15.0);
                opts.pad = true;
                opts.reset = true;
            }
            "-w" | "--wspr" => {
                opts.jt = true;
                opts.length = Some(120.0);
                opts.pad = true;
                opts.reset = true;
            }
            "-P" | "--pad" => opts.pad = true,
            "-R" | "--reset" => opts.reset = true,
            "-f" | "--flush" => opts.flush = true,
            "--reacquire" => opts.reacquire = true,
            "--duration" => opts.duration = Some(take_number(&mut it, &a).abs()),
            "--count" => opts.max_packets = take_arg(&mut it, &a).parse().ok(),
            "-v" | "--verbose" => opts.verbose += 1,
            "-l" | "--locale" => {
                let _ = take_arg(&mut it, &a);
            }
            _ if a.starts_with('-') => {
                eprintln!("unknown option {a}");
                usage();
                exit(2);
            }
            _ => {
                if a.ends_with(".conf") || a.ends_with(".ini") {
                    config = Some(PathBuf::from(a));
                } else {
                    opts.data = Some(a);
                }
            }
        }
    }
    // `--source` was parsed above; no second pass is needed.
    if let Some(path) = &config {
        if let Ok(d) = Dictionary::load(path) {
            if opts.data.is_none() {
                let sec = opts.section.clone().unwrap_or_else(|| "default".into());
                opts.data = d
                    .get(&sec, "data")
                    .map(str::to_string)
                    .or_else(|| d.get("global", "data").map(str::to_string));
            }
            if opts.status_group.is_none() {
                opts.status_group =
                    Some(d.get_string("global", "status", "radiod.local").to_string());
            }
        }
    }
    // C's -j/--jt also enables period padding and reset (pcmrecord.c).
    if opts.jt {
        opts.pad = true;
        opts.reset = true;
    }
    // C's preflight checks.
    if opts.to_stdout && opts.exec.is_some() {
        eprintln!("--exec supersedes --stdout");
        opts.to_stdout = false;
    }
    if opts.reacquire && !opts.to_stdout {
        eprintln!("--reacquire requires --stdout");
        exit(2);
    }
    if (opts.to_stdout || opts.exec.is_some())
        && (opts.subdirs || opts.jt || opts.length.is_some() || opts.pad)
    {
        eprintln!(
            "--stdout and --exec supersede --subdirs, --jtmode, --max-length, --length and --pad"
        );
        opts.subdirs = false;
        opts.jt = false;
        opts.length = None;
        opts.pad = false;
    }
    if opts.subdirs && opts.jt {
        eprintln!("--jtmode supersedes --subdirs");
        opts.subdirs = false;
    }
    if opts.ogg && opts.wav {
        eprintln!("pcmrecord: --ogg and --wav are mutually exclusive");
        exit(2);
    }
    let Some(spec) = opts.data.clone() else {
        eprintln!("pcmrecord: no data group");
        exit(2);
    };
    let dest: SocketAddr =
        match ka9q_radio::multicast::parse_dest(&spec, ka9q_radio::DEFAULT_RTP_PORT) {
            Ok(d) => d,
            Err(e) => {
                eprintln!("pcmrecord: {e}");
                exit(1);
            }
        };
    let status_dest = opts.status_group.as_deref().and_then(|s| {
        match ka9q_radio::multicast::parse_dest(s, ka9q_radio::DEFAULT_STAT_PORT) {
            Ok(d) => Some(d),
            Err(e) => {
                eprintln!("pcmrecord: status group {s}: {e}");
                None
            }
        }
    });
    if let Err(e) = std::fs::create_dir_all(&opts.directory) {
        eprintln!("pcmrecord: {}: {e}", opts.directory.display());
        exit(1);
    }
    let mut stream = match AudioStream::join_with_status_source(
        dest,
        status_dest,
        opts.source_ip,
        opts.iface.as_deref(),
        opts.rate,
        opts.channels,
    ) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("pcmrecord: {e}");
            exit(1);
        }
    };
    install_shutdown_handlers();
    let start = Instant::now();
    let mut packets = 0u64;
    // Exact RTP payloads are needed for Ogg muxing and for `--raw`; PCM
    // streams are still decoded by AudioStream so the WAV fallback is
    // unchanged.  Decode Opus only when a WAV fallback is possible.
    stream.set_raw_payload(true);
    stream.set_decode_opus_in_raw(opts.wav);
    if opts.to_stdout || opts.exec.is_some() {
        run_cat(&mut stream, &opts, start, &mut packets);
    } else {
        run_files(&mut stream, &opts, start, &mut packets);
    }
    eprintln!("pcmrecord: {packets} packets");
}

fn resolve_source(s: &str) -> Option<IpAddr> {
    if let Ok(sa) = ka9q_radio::multicast::parse_dest(s, 0) {
        return Some(sa.ip());
    }
    s.parse().ok()
}

// ---------------------------------------------------------------------------
// File sessions
// ---------------------------------------------------------------------------

/// Write C pcmrecord's `user.*` extended attributes on Linux.  Errors are
/// non-fatal; some filesystems do not support xattrs.
fn write_user_xattrs(path: &std::path::Path, s: &Session) {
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
        // C relabels the byte-swapped S16BE payload as S16LE on disk.
        let encoding = if s.encoding == Encoding::S16Be {
            "s16le"
        } else {
            s.encoding.name()
        };
        set("encoding", encoding);
        set("samprate", &s.rate.to_string());
        set("channels", &s.channels.to_string());
        set(
            "filter",
            &format!("{:+.0},{:+.0}", s.filter_low, s.filter_high),
        );
        set("ssrc", &s.ssrc.to_string());
        set("frequency", &format!("{:.3}", s.freq_hz));
        set("demod", &s.demod);
        set("source", &s.source.to_string());
        let sec = s.start_ns.div_euclid(1_000_000_000);
        let nsec = s.start_ns.rem_euclid(1_000_000_000);
        set("unixstarttime", &format!("{sec}.{nsec:09}"));
        if !s.description.is_empty() {
            set("description", &s.description);
        }
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (path, s);
    }
}

struct Session {
    ssrc: u32,
    rate: u32,
    channels: u8,
    encoding: Encoding,
    format: RecordFormat,
    /// WAV sample format used when `format` is `Wav`.
    wav_format: WavSampleFormat,
    center_hz: i64,
    freq_hz: f64,
    demod: String,
    description: String,
    source: SocketAddr,
    filter_low: f32,
    filter_high: f32,
    sink: Option<FileSink>,
    path: PathBuf,
    /// `<path>.tmp` while writing; renamed on close like pcmrecord.c.
    tmp_path: Option<PathBuf>,
    start_ns: i64,
    segment: u32,
    /// Bitstream serial for the current Ogg logical stream.
    ogg_serial: u32,
    seg_frames: u64,
    /// Sample budget left in this segment for `--pad`/`--reset` alignment.
    remaining_frames: Option<u64>,
    /// The first file is the only one whose start is padded.
    no_offset: bool,
    /// End of the most recently written audio, in Unix nanoseconds.  Used to
    /// align the next segment to a `--length` period.
    last_sender_ns: i64,
    /// End timestamp of the last muxed Opus packet.  Used to reconstruct a
    /// DTX/talkspurt gap that the RTP receiver suppresses at a marker bit.
    rtp_end_timestamp: Option<u32>,
    raw_warned: bool,
    /// Writing to `/dev/null` after a filename/permission failure.
    null: bool,
    /// A `--one-shot` session has written its single file and must not reopen.
    complete: bool,
    last_active: Instant,
}

impl Session {
    fn new(
        pkt: &AudioPacket,
        opts: &Options,
        status: Option<&ka9q_radio::status::ChannelStatus>,
        sender_ns: i64,
    ) -> Self {
        let freq_hz = status.map(|s| s.tune_freq).unwrap_or(0.0);
        let demod = status
            .map(|s| s.demod_type.name().to_string())
            .unwrap_or_else(|| "unknown".into());
        let center_hz = opts
            .center_override
            .unwrap_or_else(|| freq_hz.round() as i64);
        Self {
            ssrc: pkt.ssrc,
            rate: pkt.rate.max(1),
            channels: pkt.channels.max(1),
            encoding: pkt.encoding,
            format: choose_format(pkt.encoding, opts.raw, opts.ogg, opts.wav),
            wav_format: WavSampleFormat::for_encoding(pkt.encoding).unwrap_or(WavSampleFormat::S16),
            center_hz,
            freq_hz,
            demod,
            description: String::new(),
            source: pkt.source,
            filter_low: 0.0,
            filter_high: 0.0,
            sink: None,
            path: PathBuf::new(),
            tmp_path: None,
            start_ns: sender_ns,
            segment: 0,
            ogg_serial: ogg_serial(pkt.ssrc, 0),
            seg_frames: 0,
            remaining_frames: None,
            no_offset: false,
            last_sender_ns: sender_ns,
            rtp_end_timestamp: None,
            raw_warned: false,
            null: false,
            complete: false,
            last_active: Instant::now(),
        }
    }

    fn ogg_options(&self, start_ns: i64) -> OggOpusOptions {
        let mut options = OggOpusOptions::new(self.ogg_serial, self.channels);
        // C pcmrecord always publishes 48 kHz input with 312 samples of
        // encoder pre-skip, regardless of the channel rate.
        options.pre_skip = 312;
        options.input_rate = 48_000;
        options.vendor = "KA9Q-radio".into();
        options.comments.push("ENCODER=KA9Q radiod".to_string());
        // C pcmrecord emits these eight tags, including the redundant
        // DESCRIPTION/SSRC/FREQUENCY/DEMOD fields.
        if let Some(utc) = utc_parts(start_ns, false) {
            let millis = (start_ns.rem_euclid(1_000_000_000) / 1_000_000) as u32;
            let date = format!("{:04}-{:02}-{:02}", utc.year, utc.mon, utc.day);
            let time = format!(
                "{:02}:{:02}:{:02}.{:03} UTC",
                utc.hour, utc.min, utc.sec, millis
            );
            options.comments.push(format!(
                "TITLE={} ssrc {}: {:.3} Hz {}, {} {}",
                self.description, self.ssrc, self.freq_hz, self.demod, date, time
            ));
            options.comments.push(format!("TIME={time}"));
            options.comments.push(format!("DATE={date}"));
            options
                .comments
                .push(format!("DESCRIPTION={}", self.description));
            options.comments.push(format!("SSRC={}", self.ssrc));
            options
                .comments
                .push(format!("FREQUENCY={:.3}", self.freq_hz));
            options.comments.push(format!("DEMOD={}", self.demod));
        }
        options
    }

    /// C ends the current Ogg logical stream and starts a new one with fresh
    /// tags when the channel retunes.
    fn restart_ogg(&mut self) -> io::Result<()> {
        if self.format != RecordFormat::Ogg {
            return Ok(());
        }
        if let Some(FileSink::Ogg { writer }) = self.sink.take() {
            let file = writer.finish()?;
            // A physical Ogg stream must not reuse a logical-bitstream serial
            // when chaining after a retune.
            self.ogg_serial = self.ogg_serial.wrapping_add(0x9e37_79b9).max(1);
            let options = self.ogg_options(ka9q_radio::util::unix_time_ns() as i64);
            self.sink = Some(FileSink::Ogg {
                writer: OggOpusWriter::new(file, options)?,
            });
            self.rtp_end_timestamp = None;
        }
        Ok(())
    }

    fn is_opus(&self) -> bool {
        matches!(self.encoding, Encoding::Opus | Encoding::OpusVoip)
    }

    fn open(&mut self, opts: &Options) -> io::Result<()> {
        // `--pad` back-dates the first file to the start of the current
        // period and writes leading silence; `--reset` sizes later files so
        // their end lands on a period boundary.
        let plan = segment_plan(
            self.last_sender_ns,
            opts.length.unwrap_or(0.0),
            self.rate.max(1),
            opts.pad,
            opts.reset,
            !self.no_offset,
        );
        self.start_ns = plan.file_time_ns;
        self.remaining_frames = plan.limit_frames;
        // C wd-record -x applies its length unconditionally, while pcmrecord
        // -L only computes a budget when --pad/--reset (or -j) is active.
        // --one-shot therefore supplies the budget itself.
        if opts.one_shot && self.remaining_frames.is_none() {
            if let Some(length) = opts.length.filter(|l| *l > 0.0) {
                self.remaining_frames = Some((length * self.rate.max(1) as f64).round() as u64);
            }
        }
        if self.format == RecordFormat::Ogg && opts.raw && !self.raw_warned {
            eprintln!("pcmrecord: --raw ignored on Ogg Opus streams");
            self.raw_warned = true;
        }
        let ext = match self.format {
            RecordFormat::Raw => "raw",
            RecordFormat::Ogg => "opus",
            // C uses ".f16" for its nonstandard binary16 WAV.
            RecordFormat::Wav if self.wav_format == WavSampleFormat::F16 => "f16",
            RecordFormat::Wav => "wav",
        };
        let final_path = build_path(
            opts,
            self.ssrc,
            self.start_ns,
            self.freq_hz,
            &self.demod,
            self.source,
            self.segment,
            ext,
        );
        if let Some(parent) = final_path.parent() {
            if let Err(e) = std::fs::create_dir_all(parent) {
                eprintln!("pcmrecord: {}: {e}", parent.display());
            }
        }
        // pcmrecord.c writes `<name>.tmp` and renames when the file closes, so
        // consumers never see a partially written recording under its final
        // name.  If that path is unusable, retry unique names and finally
        // redirect to /dev/null rather than stopping the SSRC.
        let mut write_path = PathBuf::from(format!("{}.tmp", final_path.display()));
        let _ = std::fs::remove_file(&write_path);
        let mut null = false;
        if File::create(&write_path).is_err() {
            let mut chosen = None;
            for n in 1..10 {
                let candidate = PathBuf::from(format!("{}.tmp{}", final_path.display(), n));
                if File::create(&candidate).is_ok() {
                    chosen = Some(candidate);
                    break;
                }
            }
            match chosen {
                Some(path) => write_path = path,
                None => {
                    eprintln!(
                        "pcmrecord: cannot create {}; writing ssrc {:08x} to /dev/null",
                        final_path.display(),
                        self.ssrc
                    );
                    write_path = PathBuf::from("/dev/null");
                    null = true;
                }
            }
        }
        let sink = match self.format {
            RecordFormat::Raw => FileSink::Raw {
                file: File::create(&write_path)?,
                bytes: 0,
            },
            RecordFormat::Ogg => FileSink::Ogg {
                writer: OggOpusWriter::new(
                    File::create(&write_path)?,
                    self.ogg_options(self.start_ns),
                )?,
            },
            RecordFormat::Wav => FileSink::Wav(WavWriter::create_with_auxi_at_format(
                &write_path,
                self.channels as u16,
                self.rate,
                self.wav_format,
                self.center_hz,
                self.start_ns,
            )?),
        };
        if opts.verbose > 0 {
            let mut extra = String::new();
            if plan.pad_frames > 0 {
                extra = format!(" pad {} frames", plan.pad_frames);
            }
            eprintln!(
                "pcmrecord: writing {} ({} ssrc {:08x} {:.6} MHz {}{})",
                final_path.display(),
                self.description,
                self.ssrc,
                self.freq_hz / 1e6,
                self.demod,
                extra
            );
        } else {
            eprintln!("pcmrecord: writing {}", final_path.display());
        }
        self.path = if null {
            PathBuf::from("/dev/null")
        } else {
            final_path
        };
        self.tmp_path = if null { None } else { Some(write_path) };
        self.null = null;
        self.sink = Some(sink);
        if plan.pad_frames > 0 {
            self.write_leading_silence(plan.pad_frames)?;
        }
        self.no_offset = true;
        Ok(())
    }

    fn write(&mut self, pkt: &AudioPacket, opts: &Options, sender_ns: i64) -> io::Result<()> {
        if self.complete {
            return Ok(());
        }
        let first_packet = self.sink.is_none();
        if first_packet {
            self.last_sender_ns = sender_ns;
            self.open(opts)?;
        }
        let packet_opus = matches!(pkt.encoding, Encoding::Opus | Encoding::OpusVoip);
        if packet_opus != self.is_opus() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "stream encoding changed during recording",
            ));
        }
        // `written` includes gap padding; `advance` excludes it because the
        // packet's RTP timestamp already reflects the skipped samples.
        let pcm_gap = if first_packet {
            0
        } else if pkt.gap_samples > 0 {
            pkt.gap_samples
        } else if pkt.marker {
            // C pcmrecord pads WAV/Raw through a marker/DTX jump as well.
            pkt.marker_gap
        } else {
            0
        };
        let advance = match self.format {
            RecordFormat::Ogg => {
                // RTP timestamp gaps and DTX pauses are padded with the same
                // standard Opus silence packets as C `emit_opus_silence()`, so
                // the Ogg granule timeline (and therefore the file duration
                // and A/V sync) survives packet loss and squelch pauses.
                match opus_packet_samples(&pkt.payload) {
                    Some(spp) => {
                        // The first packet after opening a file starts a new
                        // timeline; C re-initialises RTP state on an idle
                        // timeout, so a long quiet period must not back-fill
                        // the new recording with minutes of silence.
                        let gap = if first_packet { 0 } else { self.opus_gap(pkt) };
                        let mut silence = 0u64;
                        if gap > 0 {
                            if let Some(sink) = &mut self.sink {
                                silence = sink.write_opus_silence(gap)? as u64;
                            }
                        }
                        if let Some(sink) = &mut self.sink {
                            sink.write_opus(&pkt.payload, spp)?;
                            if opts.flush {
                                sink.flush()?;
                            }
                        }
                        self.rtp_end_timestamp = Some(pkt.timestamp.wrapping_add(spp));
                        let written = silence + spp as u64;
                        self.seg_frames += written;
                        self.remaining_frames =
                            self.remaining_frames.map(|r| r.saturating_sub(written));
                        if opts.one_shot && self.remaining_frames == Some(0) {
                            self.finish_one_shot(opts)?;
                        }
                        spp as u64
                    }
                    None => 0,
                }
            }
            RecordFormat::Raw if self.is_opus() => {
                // `--wav --raw` on an Opus stream: headerless decoded S16LE.
                self.write_pcm_budgeted(pkt, pcm_gap, false, opts)?
            }
            RecordFormat::Raw => self.write_pcm_budgeted(pkt, pcm_gap, true, opts)?,
            RecordFormat::Wav => self.write_pcm_budgeted(pkt, pcm_gap, false, opts)?,
        };
        self.last_active = Instant::now();
        if let Some(center) = opts.center_override {
            self.set_center(center);
        }
        self.last_sender_ns = sender_ns
            .saturating_add((advance as i128 * 1_000_000_000 / self.rate.max(1) as i128) as i64);

        let too_big = opts.max_size.map_or(false, |m| {
            self.sink.as_ref().map_or(0, |s| s.data_bytes()) >= m
        });
        if too_big {
            self.rotate(opts)?;
        }
        Ok(())
    }

    /// Silence to insert before an Opus packet, bounded by the current
    /// segment's remaining frame budget.
    fn opus_gap(&self, pkt: &AudioPacket) -> u32 {
        let gap = opus_gap_frames(
            pkt.gap_samples,
            pkt.rate,
            pkt.timestamp,
            self.rtp_end_timestamp,
        );
        match self.remaining_frames {
            Some(remaining) => gap.min(remaining.min(u32::MAX as u64) as u32),
            None => gap,
        }
    }

    /// Write decoded PCM (WAV fallback, or Opus with `--wav --raw`),
    /// including RTP timestamp gap silence.  Returns
    /// `(frames written, timestamp frames)`.
    /// Write PCM/raw payload across segment boundaries, splitting at the
    /// current file's frame budget.  This mirrors C pcmrecord, which writes
    /// only `samples_remaining` and carries the rest into the next file.
    fn write_pcm_budgeted(
        &mut self,
        pkt: &AudioPacket,
        gap: u32,
        exact: bool,
        opts: &Options,
    ) -> io::Result<u64> {
        let channels = self.channels.max(1);
        let frame_bytes = payload_frame_bytes(pkt.encoding, channels);
        if exact && frame_bytes.is_none() {
            // Compressed/non-PCM payload: copy verbatim without frame
            // accounting (there is no way to split it).
            if let Some(sink) = &mut self.sink {
                sink.write_payload(&pkt.payload)?;
            }
            return Ok(payload_frames(pkt.payload.len(), pkt.encoding, channels));
        }
        let total_frames = if exact {
            payload_frames(pkt.payload.len(), pkt.encoding, channels)
        } else {
            (pkt.samples.len() / channels as usize) as u64
        };
        let mut gap_left = (gap.min(MAX_GAP_FRAMES)) as u64;
        let mut frame_off = 0u64;
        let ns_per_frame = 1_000_000_000i128 / self.rate.max(1) as i128;
        while gap_left > 0 || frame_off < total_frames {
            let (budget, limited) = match self.remaining_frames {
                Some(b) => (b, true),
                None => (u64::MAX, false),
            };
            if budget == 0 {
                if opts.one_shot {
                    self.finish_one_shot(opts)?;
                    return Ok(total_frames);
                }
                self.rotate(opts)?;
                continue;
            }
            if gap_left > 0 {
                let n = gap_left.min(budget);
                if let Some(sink) = &mut self.sink {
                    if exact {
                        let fb = frame_bytes.unwrap_or(1);
                        sink.write_zeros(n * fb as u64)?;
                    } else {
                        let zeros = vec![0.0f32; n as usize * channels as usize];
                        sink.write_f32(&zeros)?;
                    }
                }
                gap_left -= n;
                self.seg_frames += n;
                if limited {
                    self.remaining_frames = Some(budget - n);
                }
                self.last_sender_ns = self
                    .last_sender_ns
                    .saturating_add((n as i128 * ns_per_frame) as i64);
                continue;
            }
            let n = (total_frames - frame_off).min(budget);
            if n > 0 {
                if let Some(sink) = &mut self.sink {
                    if exact {
                        let fb = frame_bytes.unwrap_or(1);
                        let start = (frame_off * fb as u64) as usize;
                        let end = start + (n * fb as u64) as usize;
                        let mut bytes = pkt.payload[start..end].to_vec();
                        if pkt.encoding == Encoding::S16Be {
                            // C byteswaps S16BE on receive in every mode.
                            for pair in bytes.chunks_exact_mut(2) {
                                pair.swap(0, 1);
                            }
                        }
                        sink.write_payload(&bytes)?;
                    } else {
                        let start = (frame_off * channels as u64) as usize;
                        let end = start + (n * channels as u64) as usize;
                        sink.write_f32(&pkt.samples[start..end])?;
                    }
                }
                frame_off += n;
                self.seg_frames += n;
                if limited {
                    self.remaining_frames = Some(budget - n);
                }
                self.last_sender_ns = self
                    .last_sender_ns
                    .saturating_add((n as i128 * ns_per_frame) as i64);
            }
            if n == 0 {
                self.rotate(opts)?;
            }
        }
        if opts.one_shot && self.remaining_frames == Some(0) {
            self.finish_one_shot(opts)?;
        }
        Ok(total_frames)
    }

    /// Close the single `--one-shot` file and refuse to reopen it.  This is
    /// the C `wd-record -x` behaviour: unlike `-L`, it never starts a second
    /// segment for the same stream.
    fn finish_one_shot(&mut self, opts: &Options) -> io::Result<()> {
        if !self.complete {
            self.close_segment(false, opts)?;
            self.complete = true;
        }
        Ok(())
    }

    /// Emit zero padding at the start of a `--pad` file.
    fn write_leading_silence(&mut self, frames: u64) -> io::Result<()> {
        if frames == 0 {
            return Ok(());
        }
        match self.format {
            RecordFormat::Ogg => {
                // Ogg Opus has no PCM silence; emit standard silence packets
                // so the file still starts at the period boundary.
                if let Some(sink) = &mut self.sink {
                    sink.write_opus_silence(frames.min(u32::MAX as u64) as u32)?;
                }
            }
            RecordFormat::Wav => {
                // Encode silence in the file's sample format; zero bytes are
                // not silence for mu-law/A-law.
                let zeros = vec![0.0f32; frames as usize * self.channels.max(1) as usize];
                if let Some(sink) = &mut self.sink {
                    sink.write_f32(&zeros)?;
                }
            }
            RecordFormat::Raw => {
                let fb =
                    payload_frame_bytes(self.encoding, self.channels.max(1)).unwrap_or(0) as u64;
                if fb > 0 {
                    if let Some(sink) = &mut self.sink {
                        sink.write_zeros(frames * fb)?;
                    }
                }
            }
        }
        Ok(())
    }

    fn rotate(&mut self, opts: &Options) -> io::Result<()> {
        self.close_segment(false, opts)?;
        self.segment = self.segment.wrapping_add(1);
        self.seg_frames = 0;
        self.remaining_frames = None;
        self.open(opts)
    }

    fn close_segment(&mut self, delete_short: bool, opts: &Options) -> io::Result<()> {
        let Some(sink) = self.sink.take() else {
            return Ok(());
        };
        if self.null {
            sink.finish()?;
            self.seg_frames = 0;
            self.remaining_frames = None;
            return Ok(());
        }
        let path = self.path.clone();
        let tmp = self.tmp_path.take().unwrap_or_else(|| path.clone());
        sink.finish()?;
        let min_frames = (opts.min_file_time.max(0.0) * self.rate as f64).round() as u64;
        if delete_short && min_frames > 0 && self.seg_frames < min_frames {
            let _ = std::fs::remove_file(&tmp);
            if opts.verbose > 0 {
                eprintln!("pcmrecord: deleting short file {}", path.display());
            }
        } else if tmp != path {
            if let Err(e) = std::fs::rename(&tmp, &path) {
                eprintln!(
                    "pcmrecord: rename {} -> {}: {e}",
                    tmp.display(),
                    path.display()
                );
            }
        }
        if path.exists() {
            write_user_xattrs(&path, self);
        }
        self.seg_frames = 0;
        self.remaining_frames = None;
        Ok(())
    }

    fn set_center(&mut self, center: i64) {
        if center != self.center_hz && center > 0 {
            self.center_hz = center;
            if let Some(sink) = &mut self.sink {
                let _ = sink.set_center(center);
            }
        }
    }
}

fn run_files(stream: &mut AudioStream, opts: &Options, start: Instant, packets: &mut u64) {
    let mut sessions: HashMap<u32, Session> = HashMap::new();
    let mut latched: Option<u32> = opts.ssrc_filter;
    loop {
        if shutdown_requested() {
            break;
        }
        if let Some(d) = opts.duration {
            if d > 0.0 && start.elapsed().as_secs_f64() >= d {
                break;
            }
        }
        match stream.recv() {
            Ok(Some(pkt)) => {
                if let Some(want) = opts.ssrc_filter {
                    if pkt.ssrc != want {
                        continue;
                    }
                }
                if let Some(ip) = opts.source_ip {
                    if pkt.source.ip() != ip {
                        continue;
                    }
                }
                if opts.output.is_some() {
                    match latched {
                        Some(want) if want != pkt.ssrc => continue,
                        None => latched = Some(pkt.ssrc),
                        _ => {}
                    }
                }
                // Use the first status beacon for naming/auxi, but do not
                // stall indefinitely if a daemon does not publish status on
                // this group: fall back to the packet/CLI metadata.
                let status = stream.status_channels.get(&pkt.ssrc).cloned();
                // K1JT file names need the frequency and demodulator from a
                // status beacon, as in pcmrecord.c.
                // C pcmrecord cannot process RTP timestamps without a status
                // beacon (it needs the payload map, frame size and rate).
                if status.is_none() {
                    continue;
                }
                let description = stream.frontend.description.clone();
                let sender_ns = sender_time_ns(&pkt, status.as_ref());
                // A payload/source change starts a new file instead of mixing
                // formats inside one WAV/Ogg header.
                if sessions.get(&pkt.ssrc).is_some_and(|s| {
                    s.rate != pkt.rate.max(1)
                        || s.channels != pkt.channels.max(1)
                        || s.encoding != pkt.encoding
                        || s.source != pkt.source
                }) {
                    if let Some(mut old) = sessions.remove(&pkt.ssrc) {
                        let _ = old.close_segment(true, opts);
                    }
                }
                let session = sessions.entry(pkt.ssrc).or_insert_with(|| {
                    let mut s = Session::new(&pkt, opts, status.as_ref(), sender_ns);
                    s.description = description.clone();
                    s
                });
                if let Some(st) = &status {
                    let retuned = st.tune_freq > 0.0
                        && session.freq_hz > 0.0
                        && st.tune_freq != session.freq_hz;
                    session.freq_hz = st.tune_freq;
                    session.demod = st.demod_type.name().to_string();
                    session.description = description;
                    session.filter_low = st.filter_low;
                    session.filter_high = st.filter_high;
                    if retuned {
                        if let Err(e) = session.restart_ogg() {
                            eprintln!("pcmrecord: restarting Ogg stream: {e}");
                        }
                    }
                }
                let center = opts
                    .center_override
                    .or_else(|| status.as_ref().map(|s| s.tune_freq.round() as i64))
                    .unwrap_or(session.center_hz);
                session.set_center(center);
                if let Err(e) = session.write(&pkt, opts, sender_ns) {
                    eprintln!("pcmrecord: ssrc {:08x}: {e}", pkt.ssrc);
                    if let Some(mut s) = sessions.remove(&pkt.ssrc) {
                        let _ = s.close_segment(true, opts);
                    }
                    continue;
                }
                *packets += 1;
                if opts.one_shot && !sessions.is_empty() && sessions.values().all(|s| s.complete) {
                    break;
                }
                if let Some(max) = opts.max_packets {
                    if *packets >= max {
                        break;
                    }
                }
            }
            Ok(None) => {
                let now = Instant::now();
                let stale: Vec<u32> = sessions
                    .iter()
                    .filter(|(_, s)| {
                        now.duration_since(s.last_active).as_secs_f64() >= opts.timeout
                    })
                    .filter(|(_, s)| !s.complete)
                    .map(|(k, _)| *k)
                    .collect();
                for ssrc in stale {
                    if opts.one_shot {
                        // C closes the file on idle timeout and marks the
                        // session complete; it stays in the table.
                        if let Some(s) = sessions.get_mut(&ssrc) {
                            let _ = s.finish_one_shot(opts);
                        }
                    } else if let Some(mut s) = sessions.remove(&ssrc) {
                        let _ = s.close_segment(true, opts);
                    }
                }
                if opts.one_shot && !sessions.is_empty() && sessions.values().all(|s| s.complete) {
                    break;
                }
            }
            Err(e) => {
                eprintln!("pcmrecord: {e}");
                break;
            }
        }
    }
    for (_, mut s) in sessions {
        let _ = s.close_segment(true, opts);
    }
}

fn run_cat(stream: &mut AudioStream, opts: &Options, start: Instant, packets: &mut u64) {
    let mut cat = CatSink::new(opts);
    let mut latched = opts.ssrc_filter;
    let mut last_active = Instant::now();
    loop {
        if shutdown_requested() {
            break;
        }
        if let Some(d) = opts.duration {
            if d > 0.0 && start.elapsed().as_secs_f64() >= d {
                break;
            }
        }
        match stream.recv() {
            Ok(Some(pkt)) => {
                if let Some(want) = opts.ssrc_filter {
                    if pkt.ssrc != want {
                        continue;
                    }
                }
                if let Some(ip) = opts.source_ip {
                    if pkt.source.ip() != ip {
                        continue;
                    }
                }
                match latched {
                    Some(want) if want != pkt.ssrc => continue,
                    None => latched = Some(pkt.ssrc),
                    _ => {}
                }
                let status = stream.status_channels.get(&pkt.ssrc).cloned();
                let vars =
                    ExecVars::from_packet(&pkt, status.as_ref(), &stream.frontend.description);
                if !cat.write_packet(&pkt, opts, &vars) {
                    break;
                }
                last_active = Instant::now();
                *packets += 1;
                if let Some(max) = opts.max_packets {
                    if *packets >= max {
                        break;
                    }
                }
            }
            Ok(None) => {
                if last_active.elapsed().as_secs_f64() >= opts.timeout {
                    // C keeps an --exec command runner alive across quiet
                    // periods and restarts the command on the next packet.
                    // Only --stdout is single-shot.
                    if opts.exec.is_some() {
                        cat.close_stream();
                        last_active = Instant::now();
                    } else {
                        break;
                    }
                }
            }
            Err(e) => {
                eprintln!("pcmrecord: {e}");
                break;
            }
        }
    }
    cat.finish();
}

// ---------------------------------------------------------------------------
// Output sinks
// ---------------------------------------------------------------------------

enum FileSink {
    Wav(WavWriter),
    Raw { file: File, bytes: u64 },
    Ogg { writer: OggOpusWriter<File> },
}

impl FileSink {
    fn write_f32(&mut self, samples: &[f32]) -> io::Result<()> {
        match self {
            FileSink::Wav(w) => return w.write_f32(samples),
            FileSink::Ogg { .. } => {
                return Err(io::Error::new(
                    io::ErrorKind::Unsupported,
                    "Ogg sink accepts Opus packets, not PCM samples",
                ))
            }
            FileSink::Raw { .. } => {}
        }
        let mut tmp = Vec::with_capacity(samples.len() * 2);
        for &s in samples {
            tmp.extend_from_slice(&f32_to_i16_sat(s * 32768.0).to_le_bytes());
        }
        self.write_payload(&tmp)
    }

    /// Write exact RTP payload bytes (used by `--raw`).
    fn write_payload(&mut self, data: &[u8]) -> io::Result<()> {
        match self {
            FileSink::Raw { file, bytes } => {
                file.write_all(data)?;
                *bytes += data.len() as u64;
                Ok(())
            }
            _ => Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "exact payloads require a raw sink",
            )),
        }
    }

    /// Write N zero bytes, for RTP timestamp gaps and `--pad`.
    fn write_zeros(&mut self, bytes: u64) -> io::Result<()> {
        match self {
            FileSink::Raw { file, bytes: count } => {
                const CHUNK: [u8; 4096] = [0u8; 4096];
                let mut left = bytes;
                while left > 0 {
                    let n = left.min(CHUNK.len() as u64) as usize;
                    file.write_all(&CHUNK[..n])?;
                    *count += n as u64;
                    left -= n as u64;
                }
                Ok(())
            }
            FileSink::Wav(w) => w.write_zero_bytes(bytes),
            FileSink::Ogg { .. } => Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "zero padding requires a PCM sink",
            )),
        }
    }

    fn write_opus(&mut self, packet: &[u8], samples: u32) -> io::Result<()> {
        match self {
            FileSink::Ogg { writer } => writer.write_packet(packet, samples),
            _ => Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "Opus packets require an Ogg sink",
            )),
        }
    }

    /// Write standard Opus silence packets for an RTP timestamp gap or DTX
    /// pause.  Returns the number of 48 kHz samples emitted.
    fn write_opus_silence(&mut self, samples: u32) -> io::Result<u32> {
        match self {
            FileSink::Ogg { writer } => write_opus_silence(writer, samples),
            _ => Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "Opus silence requires an Ogg sink",
            )),
        }
    }

    fn data_bytes(&self) -> u64 {
        match self {
            FileSink::Wav(w) => w.data_bytes(),
            FileSink::Raw { bytes, .. } => *bytes,
            FileSink::Ogg { writer } => writer.audio_bytes(),
        }
    }

    fn set_center(&mut self, center: i64) -> io::Result<()> {
        match self {
            FileSink::Wav(w) => w.set_center_frequency(center),
            FileSink::Raw { .. } | FileSink::Ogg { .. } => Ok(()),
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        match self {
            FileSink::Wav(w) => w.flush(),
            FileSink::Raw { file, .. } => file.flush(),
            FileSink::Ogg { writer } => writer.flush(),
        }
    }

    fn finish(self) -> io::Result<()> {
        match self {
            FileSink::Wav(w) => w.finish(),
            FileSink::Raw { mut file, .. } => file.flush(),
            FileSink::Ogg { writer } => {
                writer.finish()?;
                Ok(())
            }
        }
    }
}

/// Output for `--stdout`/`--exec`.  `Raw` is used for PCM (exact payload or
/// decoded S16LE with `--wav`) and `Ogg` for Opus streams.
enum CatOut {
    Raw(Box<dyn Write>),
    Ogg(OggOpusWriter<Box<dyn Write>>),
}

struct CatSink {
    exec: Option<String>,
    child: Option<Child>,
    out: Option<CatOut>,
    format: Option<RecordFormat>,
    /// Sample format for a streamed WAV (`--stdout`/`--exec` without --raw).
    wav_format: Option<WavSampleFormat>,
    started: bool,
    rtp_end_timestamp: Option<u32>,
}

impl CatSink {
    fn new(opts: &Options) -> Self {
        Self {
            exec: opts.exec.clone(),
            child: None,
            out: None,
            format: None,
            wav_format: None,
            started: false,
            rtp_end_timestamp: None,
        }
    }

    /// Spawn the `--exec` command (with C substitutions) or select stdout,
    /// then create the container for the first packet's encoding.
    fn start(&mut self, pkt: &AudioPacket, opts: &Options, vars: &ExecVars) -> bool {
        let format = choose_format(pkt.encoding, opts.raw, opts.ogg, opts.wav);
        if format == RecordFormat::Ogg && opts.raw {
            eprintln!("pcmrecord: --raw ignored on Ogg Opus streams");
        }
        self.format = Some(format);
        let wav_format = if format == RecordFormat::Wav {
            Some(WavSampleFormat::for_encoding(pkt.encoding).unwrap_or(WavSampleFormat::S16))
        } else {
            None
        };
        self.wav_format = wav_format;
        let mut writer: Box<dyn Write> = if let Some(command) = &self.exec {
            let command = exec_substitute(command, vars);
            if opts.verbose > 0 {
                eprintln!("pcmrecord: ssrc {}: executing {command}", pkt.ssrc);
            }
            match Command::new("sh")
                .arg("-c")
                .arg(&command)
                .stdin(Stdio::piped())
                .spawn()
            {
                Ok(mut c) => {
                    let Some(stdin) = c.stdin.take() else {
                        eprintln!("pcmrecord: {command}: no stdin");
                        exit(1);
                    };
                    self.child = Some(c);
                    Box::new(stdin)
                }
                Err(e) => {
                    eprintln!("pcmrecord: {command}: {e}");
                    exit(1);
                }
            }
        } else {
            Box::new(io::stdout())
        };
        // C `start_wav_stream()`: a pipe gets a WAV header with unknown
        // sizes, not headerless samples.  `--raw` still selects
        // `RecordFormat::Raw` and skips this.
        if let Some(fmt) = wav_format {
            let header = stream_wav_header(
                pkt.channels.max(1) as u16,
                vars.rate,
                fmt,
                vars.freq_hz.round() as i64,
                // C's catmode path returns before file_time is set, so the
                // streaming auxi start time is the Unix epoch.
                0,
            );
            if writer.write_all(&header).is_err() {
                return false;
            }
        }
        self.out = Some(match format {
            RecordFormat::Ogg => {
                let mut options = OggOpusOptions::new(ogg_serial(pkt.ssrc, 0), pkt.channels.max(1));
                options.pre_skip = 312;
                options.input_rate = 48_000;
                options.vendor = "KA9Q-radio".into();
                options.input_rate = vars.rate;
                if !vars.description.is_empty() {
                    options
                        .comments
                        .push(format!("KA9Q_DESCRIPTION={}", vars.description));
                }
                match OggOpusWriter::new(writer, options) {
                    Ok(w) => CatOut::Ogg(w),
                    Err(e) => {
                        eprintln!("pcmrecord: Ogg Opus: {e}");
                        return false;
                    }
                }
            }
            _ => CatOut::Raw(writer),
        });
        self.started = true;
        true
    }

    fn write_packet(&mut self, pkt: &AudioPacket, opts: &Options, vars: &ExecVars) -> bool {
        if !self.started && !self.start(pkt, opts, vars) {
            return false;
        }
        let format = self.format.unwrap_or(RecordFormat::Wav);
        let pcm_gap = if pkt.gap_samples > 0 {
            pkt.gap_samples
        } else if pkt.marker {
            pkt.marker_gap
        } else {
            0
        };
        match format {
            RecordFormat::Ogg => {
                let Some(spp) = opus_packet_samples(&pkt.payload) else {
                    return true;
                };
                let Some(CatOut::Ogg(w)) = &mut self.out else {
                    return false;
                };
                let gap = if self.rtp_end_timestamp.is_none() {
                    0
                } else {
                    opus_gap_frames(
                        pkt.gap_samples,
                        pkt.rate,
                        pkt.timestamp,
                        self.rtp_end_timestamp,
                    )
                };
                if gap > 0 && write_opus_silence(w, gap).is_err() {
                    return false;
                }
                if w.write_packet(&pkt.payload, spp).is_err() {
                    return false;
                }
                self.rtp_end_timestamp = Some(pkt.timestamp.wrapping_add(spp));
                if opts.flush && w.flush().is_err() {
                    return false;
                }
                true
            }
            RecordFormat::Raw if matches!(pkt.encoding, Encoding::Opus | Encoding::OpusVoip) => {
                // `--wav --raw`: headerless decoded S16LE.
                let mut samples = Vec::new();
                if pcm_gap > 0 {
                    samples.extend(gap_silence(pcm_gap, pkt.channels, MAX_GAP_FRAMES));
                }
                samples.extend_from_slice(&pkt.samples);
                self.write_s16le(&samples)
            }
            RecordFormat::Raw => {
                let Some(CatOut::Raw(w)) = &mut self.out else {
                    return false;
                };
                let frame_bytes = payload_frame_bytes(pkt.encoding, pkt.channels.max(1));
                if let Some(fb) = frame_bytes {
                    if pcm_gap > 0 {
                        let zeros = vec![0u8; pcm_gap.min(MAX_GAP_FRAMES) as usize * fb];
                        if w.write_all(&zeros).is_err() {
                            return false;
                        }
                    }
                }
                if pkt.encoding == Encoding::S16Be {
                    // C byteswaps S16BE on receive for every output mode,
                    // including --stdout/--exec --raw.
                    let mut le = pkt.payload.clone();
                    for pair in le.chunks_exact_mut(2) {
                        pair.swap(0, 1);
                    }
                    w.write_all(&le).is_ok() && w.flush().is_ok()
                } else {
                    w.write_all(&pkt.payload).is_ok() && w.flush().is_ok()
                }
            }
            RecordFormat::Wav => {
                let mut samples = Vec::new();
                if pcm_gap > 0 {
                    samples.extend(gap_silence(pcm_gap, pkt.channels, MAX_GAP_FRAMES));
                }
                samples.extend_from_slice(&pkt.samples);
                self.write_pcm_native(&samples)
            }
        }
    }

    /// Write samples in the WAV sample format selected at stream start.
    fn write_pcm_native(&mut self, samples: &[f32]) -> bool {
        let encoding = self
            .wav_format
            .map(WavSampleFormat::encoding)
            .unwrap_or(Encoding::S16Le);
        let Some(CatOut::Raw(w)) = &mut self.out else {
            return false;
        };
        let mut bytes = Vec::with_capacity(samples.len() * 4);
        encode_pcm(samples, encoding, &mut bytes);
        if w.write_all(&bytes).is_err() {
            return false;
        }
        // Pipes and stdout are consumed in real time; always flush.
        w.flush().is_ok()
    }

    fn write_s16le(&mut self, samples: &[f32]) -> bool {
        let Some(CatOut::Raw(w)) = &mut self.out else {
            return false;
        };
        let mut bytes = Vec::with_capacity(samples.len() * 2);
        for &s in samples {
            bytes.extend_from_slice(&f32_to_i16_sat(s * 32768.0).to_le_bytes());
        }
        if w.write_all(&bytes).is_err() {
            return false;
        }
        // Pipes and stdout are consumed in real time; always flush.
        w.flush().is_ok()
    }

    fn finish(mut self) {
        self.close_stream();
    }

    /// Close the current container/child but keep the sink usable so the next
    /// packet restarts the command (C `scan_sessions()` behaviour for
    /// `--exec`).
    fn close_stream(&mut self) {
        if let Some(CatOut::Ogg(w)) = self.out.take() {
            let _ = w.finish();
        }
        // Dropping the writer closes the child's stdin before we wait.
        if let Some(mut c) = self.child.take() {
            let _ = c.wait();
        }
        self.started = false;
        self.format = None;
        self.wav_format = None;
        self.rtp_end_timestamp = None;
    }
}

// ---------------------------------------------------------------------------
// Naming
// ---------------------------------------------------------------------------

fn build_path(
    opts: &Options,
    ssrc: u32,
    start_ns: i64,
    freq_hz: f64,
    demod: &str,
    source: SocketAddr,
    segment: u32,
    ext: &str,
) -> PathBuf {
    if let Some(base) = &opts.output {
        let path = if segment == 0 {
            base.clone()
        } else {
            add_suffix(base, &format!("-{segment}"))
        };
        return unique_path(path);
    }
    let utc = utc_parts(start_ns, opts.jt).unwrap_or(Utc {
        year: 1970,
        mon: 1,
        day: 1,
        hour: 0,
        min: 0,
        sec: 0,
        tenths: 0,
    });
    let mut name = if opts.jt {
        format!(
            "{:04}{:02}{:02}T{:02}{:02}{:02}Z_{:.0}_{}",
            utc.year, utc.mon, utc.day, utc.hour, utc.min, utc.sec, freq_hz, demod
        )
    } else {
        format!(
            "{}k{:04}-{:02}-{:02}T{:02}:{:02}:{:02}.{}Z",
            ssrc, utc.year, utc.mon, utc.day, utc.hour, utc.min, utc.sec, utc.tenths
        )
    };
    if opts.prefix_source {
        name = format!("{}_{}", format_socket(&source), name);
    }
    // C relies on the per-segment timestamp in the name; `unique_path`
    // appends a digit only if two segments land in the same tenth-second.
    let mut dir = opts.directory.clone();
    if opts.subdirs {
        dir = dir
            .join(ssrc.to_string())
            .join(utc.year.to_string())
            .join(utc.mon.to_string())
            .join(utc.day.to_string());
    }
    unique_path(dir.join(format!("{name}.{ext}")))
}

/// Deterministic Ogg bitstream serial for a recording segment.  Each file is
/// an independent logical stream, so collisions with other files are
/// harmless, but varying it avoids confusing players that compare serials.
fn ogg_serial(ssrc: u32, segment: u32) -> u32 {
    ssrc ^ segment.wrapping_mul(0x9e37_79b9)
}

fn add_suffix(path: &Path, suffix: &str) -> PathBuf {
    let parent = path.parent().unwrap_or(Path::new("."));
    let stem = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("recording");
    let ext = path.extension().and_then(|s| s.to_str());
    let name = match ext {
        Some(ext) => format!("{stem}{suffix}.{ext}"),
        None => format!("{stem}{suffix}"),
    };
    parent.join(name)
}

fn unique_path(path: PathBuf) -> PathBuf {
    if !path.exists() {
        return path;
    }
    for n in 1..10_000 {
        // C appends the collision digit with no separator (pcmrecord.c).
        let candidate = add_suffix(&path, &n.to_string());
        if !candidate.exists() {
            return candidate;
        }
    }
    path
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU32, Ordering};

    static TEMP_SEQ: AtomicU32 = AtomicU32::new(0);

    fn temp_output(name: &str) -> PathBuf {
        let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let stamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let dir = std::env::temp_dir().join(format!(
            "ka9q-pcmrecord-test-{}-{stamp}-{seq}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        dir.join(name)
    }

    fn options(output: PathBuf) -> Options {
        Options {
            data: None,
            section: None,
            status_group: None,
            iface: None,
            rate: 48_000,
            channels: 1,
            directory: output.parent().unwrap().to_path_buf(),
            output: Some(output),
            to_stdout: false,
            exec: None,
            duration: None,
            max_packets: None,
            center_override: None,
            ssrc_filter: None,
            source_ip: None,
            raw: false,
            ogg: false,
            wav: false,
            subdirs: false,
            jt: false,
            prefix_source: false,
            length: None,
            one_shot: false,
            max_size: None,
            min_file_time: 0.0,
            timeout: 20.0,
            reacquire: false,
            pad: false,
            reset: false,
            flush: false,
            verbose: 0,
        }
    }

    /// A 20 ms mono Opus packet (CELT fullband, single frame).
    fn opus_packet(timestamp: u32, sequence: u16, gap: u32) -> AudioPacket {
        AudioPacket {
            source: "127.0.0.1:5004".parse().unwrap(),
            ssrc: 0x1234_5678,
            payload_type: 111,
            sequence,
            timestamp,
            marker: false,
            rate: 48_000,
            channels: 1,
            encoding: Encoding::Opus,
            samples: Vec::new(),
            payload_len: 3,
            payload: vec![0xf8, 0xff, 0xfe],
            gap_samples: gap,
            marker_gap: 0,
        }
    }

    /// Split an Ogg file into packets and return the last valid granule.
    fn ogg_packets(data: &[u8]) -> (Vec<Vec<u8>>, u64) {
        let mut packets = Vec::new();
        let mut partial = Vec::new();
        let mut last_granule = 0u64;
        let mut pos = 0;
        while pos + 27 <= data.len() {
            assert_eq!(&data[pos..pos + 4], b"OggS");
            let granule = u64::from_le_bytes(data[pos + 6..pos + 14].try_into().unwrap());
            if granule != u64::MAX {
                last_granule = granule;
            }
            let segments = data[pos + 26] as usize;
            let mut payload = pos + 27 + segments;
            for &lace in &data[pos + 27..pos + 27 + segments] {
                let len = lace as usize;
                partial.extend_from_slice(&data[payload..payload + len]);
                payload += len;
                if len < 255 {
                    packets.push(std::mem::take(&mut partial));
                }
            }
            pos = payload;
        }
        assert_eq!(pos, data.len(), "trailing bytes in Ogg file");
        (packets, last_granule)
    }

    fn pcm_packet(timestamp: u32, mark: bool) -> AudioPacket {
        AudioPacket {
            source: "127.0.0.1:5004".parse().unwrap(),
            ssrc: 1,
            payload_type: 116,
            sequence: 1,
            timestamp,
            marker: mark,
            rate: 48_000,
            channels: 1,
            encoding: Encoding::S16Be,
            samples: vec![0.1; 240],
            payload_len: 480,
            payload: vec![0; 480],
            gap_samples: 0,
            marker_gap: if mark { 480 } else { 0 },
        }
    }

    #[test]
    fn pcm_writes_split_at_segment_budget() {
        let path = temp_output("budget.wav");
        let mut opts = options(path.clone());
        opts.length = Some(0.01); // 480 frames at 48 kHz
        opts.pad = true;
        opts.reset = true;
        let mut packet = pcm_packet(0, false);
        packet.samples = vec![0.1; 960];
        packet.payload = vec![0; 1920];
        packet.payload_len = 1920;
        let mut session = Session::new(&packet, &opts, None, 0);
        session.write(&packet, &opts, 0).unwrap();
        // One 960-frame packet becomes 480 frames in each of two files.
        assert_eq!(session.segment, 1);
        assert_eq!(session.seg_frames, 480);
        session.close_segment(false, &opts).unwrap();
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    #[test]
    fn one_shot_stops_after_one_length_limited_file() {
        let path = temp_output("oneshot.wav");
        let mut opts = options(path.clone());
        opts.length = Some(0.01); // 480 frames at 48 kHz
        opts.one_shot = true;
        let mut packet = pcm_packet(0, false);
        packet.samples = vec![0.1; 960];
        packet.payload = vec![0; 1920];
        packet.payload_len = 1920;
        let mut session = Session::new(&packet, &opts, None, 0);
        session.write(&packet, &opts, 0).unwrap();
        // The surplus 480 frames are discarded instead of opening a second
        // file, and a later packet is ignored.
        assert!(session.complete);
        assert_eq!(session.segment, 0);
        assert!(session.sink.is_none());
        session.write(&packet, &opts, 20_000_000).unwrap();
        assert_eq!(session.segment, 0);
        let mut f = File::open(&path).unwrap();
        let info = ka9q_radio::audio::WavInfo::read(&mut f).unwrap();
        let frames = info.data_len / 2;
        assert_eq!(frames, 480);
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    #[test]
    fn wav_pads_a_marker_suppressed_timestamp_gap() {
        let path = temp_output("marker.wav");
        let opts = options(path.clone());
        let first = pcm_packet(0, false);
        let mut session = Session::new(&first, &opts, None, 0);
        session.write(&first, &opts, 0).unwrap();
        let resumed = pcm_packet(960, true);
        session.write(&resumed, &opts, 0).unwrap();
        // 240 samples + 480 missing + 240 samples.
        assert_eq!(session.seg_frames, 960);
        session.close_segment(false, &opts).unwrap();
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    #[test]
    fn ogg_retune_starts_a_new_logical_stream() {
        let path = temp_output("retune.opus");
        let opts = options(path.clone());
        let first = opus_packet(0, 1, 0);
        let mut session = Session::new(&first, &opts, None, 0);
        session.write(&first, &opts, 0).unwrap();
        session.freq_hz = 14_074_000.0;
        session.restart_ogg().unwrap();
        let second = opus_packet(960, 2, 0);
        session.write(&second, &opts, 0).unwrap();
        session.close_segment(false, &opts).unwrap();
        let data = std::fs::read(&path).unwrap();
        let mut serials = Vec::new();
        for i in 0..data.len().saturating_sub(27) {
            if &data[i..i + 4] == b"OggS" && data[i + 5] & 2 != 0 {
                serials.push(u32::from_le_bytes(data[i + 14..i + 18].try_into().unwrap()));
            }
        }
        assert_eq!(serials.len(), 2, "two BOS pages");
        assert_ne!(
            serials[0], serials[1],
            "chained logical streams need distinct serials"
        );
        let (packets, _) = ogg_packets(&data);
        assert_eq!(
            packets
                .iter()
                .filter(|p| p.starts_with(b"OpusHead"))
                .count(),
            2
        );
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    #[test]
    fn ogg_timestamp_gap_is_padded_with_standard_silence() {
        let path = temp_output("gap.opus");
        let opts = options(path.clone());
        let first = opus_packet(0, 1, 0);
        let mut session = Session::new(&first, &opts, None, 0);
        session.description = "test".into();
        session.write(&first, &opts, 0).unwrap();
        // Next packet starts 480 samples later than the first packet ended
        // (960 + 480 = 1440).  The receiver reports the jump in gap_samples.
        let second = opus_packet(1_440, 3, 480);
        session.write(&second, &opts, 0).unwrap();
        let frames = session.seg_frames;
        session.close_segment(false, &opts).unwrap();

        let data = std::fs::read(&path).unwrap();
        let (packets, granule) = ogg_packets(&data);
        assert!(packets[0].starts_with(b"OpusHead"));
        assert!(packets[1].starts_with(b"OpusTags"));
        assert_eq!(packets[2], vec![0xf8, 0xff, 0xfe]);
        // 480 missing samples are one 10 ms silence packet.
        assert_eq!(packets[3], vec![0xf0, 0xff, 0xfe]);
        assert_eq!(packets[4], vec![0xf8, 0xff, 0xfe]);
        assert_eq!(packets[5], vec![0xf8, 0xff, 0xfe]); // EOS silence
        assert_eq!(packets.len(), 6);
        assert_eq!(granule, 960 + 480 + 960);
        assert_eq!(frames, 960 + 480 + 960);
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    /// A marker bit suppresses the receiver's `gap_samples`, but a timestamp
    /// jump (DTX/talkspurt) must still be padded using the expected timestamp.
    #[test]
    fn ogg_marker_suppressed_dtx_gap_is_reconstructed() {
        let path = temp_output("dtx.opus");
        let opts = options(path.clone());
        let first = opus_packet(0, 1, 0);
        let mut session = Session::new(&first, &opts, None, 0);
        session.write(&first, &opts, 0).unwrap();
        // 1.5 s DTX pause: timestamp 72_960, marker set so gap_samples is 0.
        let mut resumed = opus_packet(72_960, 2, 0);
        resumed.marker = true;
        session.write(&resumed, &opts, 0).unwrap();
        session.close_segment(false, &opts).unwrap();

        let data = std::fs::read(&path).unwrap();
        let (_, granule) = ogg_packets(&data);
        assert_eq!(granule, 72_960 + 960);
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    /// Opening a session after a long idle period must not back-fill the new
    /// file with silence for the time the recorder was not running.
    #[test]
    fn ogg_first_packet_does_not_pad_an_old_gap() {
        let path = temp_output("fresh.opus");
        let opts = options(path.clone());
        let first = opus_packet(10_000_000, 1, 48_000);
        let mut session = Session::new(&first, &opts, None, 0);
        session.write(&first, &opts, 0).unwrap();
        session.close_segment(false, &opts).unwrap();

        let data = std::fs::read(&path).unwrap();
        let (packets, granule) = ogg_packets(&data);
        assert_eq!(packets.len(), 4, "one audio packet plus EOS silence");
        assert_eq!(granule, 960);
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }
}
