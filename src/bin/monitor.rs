//! `monitor` — receive and play/record an audio RTP stream.
//!
//! Like the C version, the default output is the local sound card through
//! PortAudio.  PortAudio is loaded at run time with `dlopen`, so the build has
//! no audio-backend dependency: if `libportaudio` or a usable output device is
//! absent, `monitor` reports the error and falls back to `aplay`, then to a
//! WAV file.  `--stdout`, `--exec` and `-P` keep the explicit stream outputs.
//!
//! The PortAudio callback is the output clock.  Every session has its own
//! bounded lock-free output ring, addressed by absolute output-frame position.
//! The callback sums all active sessions at one global read pointer, leaves
//! silence for any shortfall and advances the shared playout clock.  The
//! receive loop resamples each accepted session to the configured output
//! rate/channels and writes it into that SSRC's ring; `-p/--playout` is the
//! per-session cushion used by `reset_playout()`.  A reset therefore abandons
//! only that session's queued frames.
//!
//! `--stdout`, `--exec`, `-P` and the `aplay` fallback emit **decoded 16-bit
//! little-endian PCM** at the configured `--rate`/`--channels` (default
//! 48000 Hz stereo), the same format C `monitor`'s `-P pipe` output uses.
//! An SSRC selected with `--ssrc` alone is mixed.  The WAV path (`-o`) instead
//! records one latched session at its native rate/channel count and starts a
//! new numbered file if the sender restarts with different parameters.

use std::io::{self, Write};
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::process::{exit, Command, Stdio};
use std::time::{Duration, Instant};

use ka9q_radio::audio::WavWriter;
use ka9q_radio::config::Dictionary;
use ka9q_radio::control::parse_ssrc;
use ka9q_radio::mixer::RawMixer;
use ka9q_radio::netaudio::{gap_silence, AudioStream, MAX_GAP_FRAMES};
use ka9q_radio::portaudio::{self, PlaybackStats, PortAudioOutput};
use ka9q_radio::util::{f32_to_i16_sat, install_shutdown_handlers, shutdown_requested};

enum Sink {
    /// A WAV file opened on the first audio packet, once the stream's real
    /// sample rate and channel count are known.  A sender restart with a
    /// different rate/channel count closes the current file and opens a
    /// numbered continuation instead of overwriting the earlier recording.
    Wav {
        base: PathBuf,
        path: PathBuf,
        writer: Option<WavWriter>,
        rate: u32,
        channels: u8,
        index: u32,
    },
    RawStdout {
        softclip: [f32; 2],
    },
    RawFile {
        file: std::fs::File,
        softclip: [f32; 2],
    },
    Pipe {
        child: std::process::Child,
        softclip: [f32; 2],
    },
    /// Local sound card through PortAudio.  The mixer writes each SSRC's own
    /// f32 ring; the callback sums them against the audio clock.
    PortAudio(PortAudioOutput),
}

impl Sink {
    fn write(&mut self, samples: &[f32], rate: u32, channels: u8) -> io::Result<()> {
        match self {
            Sink::Wav {
                base,
                path,
                writer,
                rate: cur_rate,
                channels: cur_channels,
                index,
            } => {
                let rate = rate.max(1);
                let channels = channels.max(1);
                if writer.is_some() && (*cur_rate != rate || *cur_channels != channels) {
                    if let Some(w) = writer.take() {
                        let _ = w.finish();
                    }
                    *index += 1;
                    *path = continuation_path(base, *index);
                    eprintln!(
                        "monitor: stream changed to {} Hz {} ch; recording to {}",
                        rate,
                        channels,
                        path.display()
                    );
                }
                if writer.is_none() {
                    *writer = Some(WavWriter::create(&*path, channels as u16, rate)?);
                    *cur_rate = rate;
                    *cur_channels = channels;
                    eprintln!(
                        "monitor: recording to {} ({} Hz, {} ch)",
                        path.display(),
                        rate,
                        channels
                    );
                }
                writer.as_mut().unwrap().write_f32(samples)
            }
            Sink::RawStdout { softclip } => {
                let pcm = pcm16le(samples, channels as usize, softclip);
                let mut out = io::stdout().lock();
                out.write_all(&pcm)?;
                out.flush()
            }
            Sink::RawFile { file, softclip } => {
                let pcm = pcm16le(samples, channels as usize, softclip);
                file.write_all(&pcm)?;
                file.flush()
            }
            Sink::Pipe { child, softclip } => {
                if let Some(stdin) = &mut child.stdin {
                    let pcm = pcm16le(samples, channels as usize, softclip);
                    stdin.write_all(&pcm)?;
                    stdin.flush()
                } else {
                    Ok(())
                }
            }
            Sink::PortAudio(out) => out
                .push_f32(samples, 1.0)
                .map_err(|e| io::Error::new(io::ErrorKind::Other, e.to_string())),
        }
    }

    /// Service a backend that has its own clock (PortAudio start after
    /// prefill).  A no-op for the pipe/stdout/WAV sinks.
    fn service(&mut self) -> io::Result<()> {
        if let Sink::PortAudio(out) = self {
            out.start_if_ready()
                .map_err(|e| io::Error::new(io::ErrorKind::Other, e.to_string()))?;
        }
        Ok(())
    }

    /// True when this sink consumes the mixed, resampled stream rather than
    /// a single latched session (WAV).
    fn is_mixed(&self) -> bool {
        !matches!(self, Sink::Wav { .. })
    }

    fn audio_stats(&self) -> Option<PlaybackStats> {
        match self {
            Sink::PortAudio(out) => Some(out.stats()),
            _ => None,
        }
    }

    fn finish(self) -> io::Result<()> {
        match self {
            Sink::Wav { writer, .. } => match writer {
                Some(w) => w.finish(),
                None => Ok(()),
            },
            Sink::RawStdout { .. } => io::stdout().flush(),
            Sink::RawFile { mut file, .. } => file.flush(),
            Sink::Pipe { mut child, .. } => {
                drop(child.stdin.take());
                let _ = child.wait();
                Ok(())
            }
            Sink::PortAudio(mut out) => {
                out.stop();
                Ok(())
            }
        }
    }
}

/// Preserve every input group in command-line order while dropping exact
/// duplicates (C would open a separate receive thread per entry, including
/// duplicates).  The current single-stream sink uses the first entry and
/// reports the rest.
fn dedup_groups(groups: Vec<String>) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for group in groups {
        if !out.contains(&group) {
            out.push(group);
        }
    }
    out
}

/// Numbered continuation for a split recording: `monitor-1.wav` becomes
/// `monitor-1-2.wav`, leaving the original file intact.
fn continuation_path(base: &Path, index: u32) -> PathBuf {
    let stem = base
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("monitor");
    match base.extension().and_then(|s| s.to_str()) {
        Some(ext) if !ext.is_empty() => base.with_file_name(format!("{stem}-{index}.{ext}")),
        _ => base.with_file_name(format!("{stem}-{index}")),
    }
}

/// Interleaved little-endian S16 samples, one buffer per RTP packet so a
/// player pipe is written in a single syscall.  C applies the Opus soft
/// limiter before the pipe's final PCM clamp; keep the per-channel nonlinear
/// state across packets.
fn pcm16le(samples: &[f32], channels: usize, softclip: &mut [f32; 2]) -> Vec<u8> {
    let mut clipped = samples.to_vec();
    ka9q_radio::portaudio::soft_clip(&mut clipped, channels.max(1), softclip);
    let mut out = Vec::with_capacity(clipped.len() * 2);
    for s in clipped {
        out.extend_from_slice(&f32_to_i16_sat(s * 32768.0).to_le_bytes());
    }
    out
}

/// Start a shell command with its stdin connected, as C's `--exec` does.
fn spawn_exec(cmd: &str) -> Option<Sink> {
    match Command::new("sh")
        .arg("-c")
        .arg(cmd)
        .stdin(Stdio::piped())
        .spawn()
    {
        Ok(child) => Some(Sink::Pipe {
            child,
            softclip: [0.0; 2],
        }),
        Err(e) => {
            eprintln!("monitor: cannot start {cmd}: {e}");
            None
        }
    }
}

/// The `aplay` fallback used when PortAudio is unavailable.  Spawning
/// directly (rather than through a shell) makes a missing `aplay` an
/// immediate, clear error.
fn spawn_aplay(device: Option<&str>, rate: u32, channels: u8) -> Option<Sink> {
    let mut command = Command::new("aplay");
    command
        .arg("-q")
        .args(["-f", "S16_LE", "-r", &rate.to_string()])
        .args(["-c", &channels.to_string(), "-t", "raw"])
        .stdin(Stdio::piped());
    if let Some(device) = device.filter(|d| !d.is_empty()) {
        command.args(["-D", device]);
    }
    match command.spawn() {
        Ok(child) => Some(Sink::Pipe {
            child,
            softclip: [0.0; 2],
        }),
        Err(e) => {
            eprintln!("monitor: cannot start aplay: {e}");
            None
        }
    }
}

fn usage() {
    eprintln!(
        "monitor {}\n\
         usage: monitor [options] [config.conf] [GROUP ...]\n\
         \n\
           -s, --group NAME       radiod status group\n\
           -d, --data GROUP       audio multicast group (repeatable)\n\
           -I, --input GROUP      C-compatible synonym for -d (repeatable)\n\
           --ssrc HEX             select one stream SSRC (default: latch first)\n\
           -c, --channel NAME     config section to read data= from (numeric\n\
                                  values select 1 or 2 output channels)\n\
           --iface IFACE          network interface\n\
           --rate HZ              output rate (default 48000)\n\
           --channels N           output channels, 1 or 2 (default 2)\n\
           -o, --output FILE      record one session to a WAV file\n\
           --stdout               write decoded S16LE PCM at --rate/--channels\n\
           --exec CMD             pipe decoded S16LE PCM at --rate/--channels\n\
           -P, --pipe FILE        write decoded S16LE PCM to a named pipe\n\
           -R, --device DEVICE    PortAudio output device (index or exact name;\n\
                                  empty/default = system default output)\n\
           -L, --list-audio       list PortAudio output devices and exit\n\
           -p, --playout MS       playout cushion before PortAudio starts (default 100)\n\
           -b, --blocksize N      PortAudio callback frames per buffer (default 960;\n\
                                  0 lets PortAudio choose)\n\
           -g, --gain DB          output gain in dB\n\
           --source ADDR          accept only this source IP\n\
           --duration SEC         stop after this many seconds\n\
           --packets N            stop after N packets\n\
           --show-status          print periodic stream status\n\
         \n\
         With no output option, monitor plays through PortAudio and falls back to\n\
         aplay, then to monitor-PID.wav, if PortAudio is unavailable.\n",
        ka9q_radio::VERSION
    );
}

fn main() {
    let mut status = None;
    let mut groups: Vec<String> = Vec::new();
    let mut section = None;
    let mut iface = None;
    let mut rate = 48_000u32;
    let mut channels = 2u8;
    let mut output: Option<PathBuf> = None;
    let mut stdout = false;
    let mut exec = None;
    let mut duration = None;
    let mut max_packets: Option<u64> = None;
    let mut config: Option<PathBuf> = None;
    let mut show_status = false;
    let mut ssrc_filter: Option<u32> = None;
    let mut gain = 1.0f32;
    let mut playout_ms = 100.0f64;
    let mut playout_set = false;
    let mut blocksize: Option<u32> = None;
    let mut audio_device: Option<String> = None;
    let mut pipe: Option<String> = None;
    let mut source_ip: Option<std::net::IpAddr> = None;
    let mut list_audio = false;
    let mut rate_set = false;
    let mut channels_set = false;
    let mut gain_set = false;

    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let need = |it: &mut std::iter::Skip<std::env::Args>| {
            it.next().unwrap_or_else(|| {
                eprintln!("{a}: missing argument");
                exit(2)
            })
        };
        match a.as_str() {
            "-h" | "--help" => {
                usage();
                exit(0);
            }
            "-V" | "--version" => {
                println!("monitor {}", ka9q_radio::VERSION);
                exit(0);
            }
            "-s" | "--group" | "--status" => status = Some(need(&mut it)),
            "--ssrc" => {
                let v = need(&mut it);
                ssrc_filter = parse_ssrc(&v);
                if ssrc_filter.is_none() {
                    eprintln!("monitor: invalid SSRC {v}");
                    exit(2);
                }
            }
            "-d" | "-I" | "--data" | "--input" => groups.push(need(&mut it)),
            "-c" | "--channel" => {
                let v = need(&mut it);
                // C's -c takes the channel count; keep the port's section
                // spelling for non-numeric values.
                match v.parse::<u8>() {
                    Ok(1) => {
                        channels = 1;
                        channels_set = true;
                    }
                    Ok(_) => {
                        channels = 2;
                        channels_set = true;
                    }
                    Err(_) => section = Some(v),
                }
            }
            "--iface" => iface = Some(need(&mut it)),
            "--rate" => {
                rate = need(&mut it).parse().unwrap_or(rate);
                rate_set = true;
            }
            "--channels" => {
                channels = need(&mut it).parse().unwrap_or(channels);
                channels_set = true;
            }
            "-o" | "--output" => output = Some(PathBuf::from(need(&mut it))),
            "--stdout" => stdout = true,
            "--exec" => exec = Some(need(&mut it)),
            "--duration" => duration = Some(need(&mut it).parse::<f64>().unwrap_or(0.0)),
            "--packets" => max_packets = need(&mut it).parse().ok(),
            "--show-status" => show_status = true,
            "-f" | "--config" => config = Some(PathBuf::from(need(&mut it))),
            "-g" | "--gain" => {
                let db = need(&mut it).parse::<f32>().unwrap_or(0.0);
                gain = 10f32.powf(db / 20.0);
                gain_set = true;
            }
            "-p" | "--playout" => {
                playout_ms = need(&mut it).parse::<f64>().unwrap_or(0.0);
                playout_set = true;
            }
            "-r" | "--samprate" => {
                rate = need(&mut it).parse().unwrap_or(rate);
                rate_set = true;
            }
            "-u" | "--update" => show_status = true,
            "-q" | "--quiet" => show_status = false,
            "-v" | "--verbose" => show_status = true,
            "-R" | "--device" => audio_device = Some(need(&mut it)),
            "-L" | "--list-audio" => list_audio = true,
            // Accepted for C compatibility; there is no interactive display.
            "-S" | "--autosort" | "-n" | "--notch" => {}
            "-b" | "--blocksize" => {
                blocksize = need(&mut it).parse::<u32>().ok();
            }
            "-C" | "--center" => {}
            "-P" | "--pipe" => pipe = Some(need(&mut it)),
            "--source" => {
                let v = need(&mut it);
                source_ip = v.parse().ok().or_else(|| {
                    ka9q_radio::multicast::parse_dest(&v, 0)
                        .ok()
                        .map(|sa| sa.ip())
                });
                if source_ip.is_none() {
                    eprintln!("monitor: invalid source {v}");
                    exit(2);
                }
            }
            _ if a.starts_with('-') => {
                eprintln!("unknown option {a}");
                usage();
                exit(2);
            }
            _ => {
                if a.ends_with(".conf") || std::path::Path::new(&a).exists() {
                    config = Some(PathBuf::from(a));
                } else {
                    groups.push(a);
                }
            }
        }
    }

    if let Some(path) = &config {
        if let Ok(d) = Dictionary::load(path) {
            if status.is_none() {
                status = Some(d.get_string("global", "status", "radiod.local").to_string());
            }
            // C monitor adds the [audio] input group before command-line
            // groups (`Mcast_address_text[Nfds++] = input`).
            if let Some(v) = d.get("audio", "input") {
                groups.insert(0, v.to_string());
            }
            if groups.is_empty() {
                let sec = section.clone().unwrap_or_else(|| "default".into());
                if let Some(v) = d.get(&sec, "data") {
                    groups.push(v.to_string());
                } else if let Some(v) = d.get("global", "data") {
                    groups.push(v.to_string());
                }
            }
            // C monitor reads the [audio] section before command-line
            // overrides.  Only fill values the command line did not set.
            if audio_device.is_none() {
                if let Some(v) = d.get("audio", "device") {
                    audio_device = Some(v.to_string());
                }
            }
            if !rate_set {
                rate = d
                    .get_int("audio", "samprate", rate as i64)
                    .clamp(1, u32::MAX as i64) as u32;
            }
            if !channels_set {
                channels = d
                    .get_int("audio", "channels", channels as i64)
                    .clamp(1, u8::MAX as i64) as u8;
            }
            if !playout_set {
                let v = d.get_float("audio", "playout", 0.0);
                if v > 0.0 {
                    playout_ms = v as f64;
                }
            }
            if blocksize.is_none() {
                let v = d.get_int("audio", "blocksize", 0);
                if v > 0 {
                    blocksize = Some(v as u32);
                }
            }
            if !gain_set {
                if let Some(v) = d.get("audio", "gain") {
                    if let Ok(db) = v.trim().parse::<f32>() {
                        gain = 10f32.powf(db / 20.0);
                    }
                }
            }
        }
    }

    if list_audio {
        match portaudio::list_output_devices() {
            Ok((devices, default)) => {
                println!("Audio devices:");
                for device in devices {
                    let marker = if Some(device.index) == default {
                        " (default)"
                    } else {
                        ""
                    };
                    println!("{}: {}{}", device.index, device.name, marker);
                }
                exit(0);
            }
            Err(e) => {
                eprintln!("monitor: {e}");
                exit(1);
            }
        }
    }

    if channels != 1 && channels != 2 {
        eprintln!("monitor: channels = {channels} invalid; defaulting to 2");
        channels = 2;
    }
    if rate == 0 {
        rate = 48_000;
    }
    let status_dest = status
        .as_deref()
        .and_then(|s| ka9q_radio::multicast::parse_dest(s, ka9q_radio::DEFAULT_STAT_PORT).ok());
    let groups = dedup_groups(groups);
    let Some(data_spec) = groups.first().cloned() else {
        eprintln!("monitor: no data group; use -d GROUP, -I GROUP or a positional group");
        exit(2);
    };
    if groups.len() > 1 {
        eprintln!(
            "monitor: {} input groups requested; this port currently plays only the first ({}).",
            groups.len(),
            data_spec
        );
        for extra in &groups[1..] {
            eprintln!("monitor:   not listened to yet: {extra}");
        }
    }
    let dest: SocketAddr =
        match ka9q_radio::multicast::parse_dest(&data_spec, ka9q_radio::DEFAULT_RTP_PORT) {
            Ok(d) => d,
            Err(e) => {
                eprintln!("monitor: {e}");
                exit(1);
            }
        };
    let mut stream = match if let Some(source) = source_ip {
        AudioStream::join_with_status_source(
            dest,
            status_dest,
            Some(source),
            iface.as_deref(),
            rate,
            channels,
        )
    } else {
        AudioStream::join_with_status(dest, status_dest, iface.as_deref(), rate, channels)
    } {
        Ok(s) => s,
        Err(e) => {
            eprintln!("monitor: {e}");
            exit(1);
        }
    };

    let mut sink = if stdout {
        Sink::RawStdout { softclip: [0.0; 2] }
    } else if let Some(cmd) = &exec {
        spawn_exec(cmd).unwrap_or_else(|| exit(1))
    } else if let Some(path) = &pipe {
        let file = std::fs::OpenOptions::new()
            .write(true)
            .open(path)
            .or_else(|_| std::fs::File::create(path))
            .unwrap_or_else(|e| {
                eprintln!("monitor: cannot open pipe {path}: {e}");
                exit(1);
            });
        Sink::RawFile {
            file,
            softclip: [0.0; 2],
        }
    } else if let Some(path) = &output {
        Sink::Wav {
            base: path.clone(),
            path: path.clone(),
            writer: None,
            rate: 0,
            channels: 0,
            index: 1,
        }
    } else {
        // No explicit output: use the sound card like C monitor, with the
        // existing aplay and WAV paths as fallbacks.
        let device = audio_device.as_deref().unwrap_or("");
        let pa_playout = playout_ms;
        let frames_per_buffer = blocksize.unwrap_or(960);
        // The mixer owns the per-session playout cushion now (C's
        // `reset_playout()` places each session at `Output_time + playout`).
        // Do not also prefill the shared ring, or the two cushions stack.
        match PortAudioOutput::open(device, rate, channels, frames_per_buffer, 0.0, 2.0) {
            Ok(out) => {
                eprintln!(
                    "monitor: playing through PortAudio device {} ({} Hz, {} ch, {} frame blocks, {:.0} ms playout)",
                    out.device(),
                    out.rate(),
                    out.channels(),
                    frames_per_buffer,
                    pa_playout
                );
                Sink::PortAudio(out)
            }
            Err(e) => {
                eprintln!("monitor: PortAudio unavailable: {e}");
                if audio_device.as_deref().is_some_and(|d| !d.is_empty()) {
                    eprintln!("monitor: explicitly requested audio device failed");
                    exit(1);
                }
                if let Some(aplay) = spawn_aplay(audio_device.as_deref(), rate, channels) {
                    eprintln!("monitor: falling back to aplay");
                    aplay
                } else {
                    let path = PathBuf::from(format!("monitor-{}.wav", std::process::id()));
                    eprintln!(
                        "monitor: no audio backend available; recording to {}",
                        path.display()
                    );
                    Sink::Wav {
                        base: path.clone(),
                        path,
                        writer: None,
                        rate: 0,
                        channels: 0,
                        index: 1,
                    }
                }
            }
        }
    };

    install_shutdown_handlers();
    let start = Instant::now();
    let mut packets = 0u64;
    let mut bytes = 0u64;
    let mut latched: Option<u32> = None;
    let mut announced = false;
    let portaudio = matches!(sink, Sink::PortAudio(_));
    let raw_sink = sink.is_mixed();
    let mut mixer = if raw_sink {
        let mut m = RawMixer::new(rate, channels);
        // The same playout value is the mixer's per-session cushion on the
        // PortAudio path and its wall-clock gate for pipes/stdout.  Attach
        // the callback clock and its per-session rings so per-session
        // wptr/qlen corrections land in the sound card's clock domain.
        m.set_playout_ms(playout_ms);
        m.set_gain(gain);
        if let Sink::PortAudio(out) = &sink {
            m.set_playback(out.clock(), out.rings());
        }
        Some(m)
    } else {
        None
    };
    let mut last_report = Instant::now();
    let mut paced_frames = 0u64;
    let paced_start = Instant::now();
    loop {
        if shutdown_requested() {
            break;
        }
        if let Some(d) = duration {
            if d > 0.0 && start.elapsed().as_secs_f64() >= d {
                break;
            }
        }
        match stream.recv() {
            Ok(Some(pkt)) => {
                if let Some(want) = ssrc_filter {
                    if pkt.ssrc != want {
                        continue;
                    }
                }
                if raw_sink {
                    // C monitor's pipe/PortAudio path sums every (unmuted)
                    // session at the configured DAC rate/channels.
                    if !announced {
                        announced = true;
                        let target = if stdout {
                            "stdout"
                        } else if exec.is_some() {
                            "the exec pipe"
                        } else if pipe.is_some() {
                            "the named pipe"
                        } else {
                            "PortAudio"
                        };
                        eprintln!(
                            "monitor: mixing decoded audio ({} Hz, {} ch) into {}",
                            rate, channels, target
                        );
                    }
                    packets += 1;
                    bytes += pkt.payload_len as u64;
                    let mut mixed = mixer.as_mut().unwrap().push(&pkt);
                    if gain != 1.0 {
                        for s in &mut mixed {
                            *s *= gain;
                        }
                    }
                    if !mixed.is_empty() {
                        if !portaudio {
                            // Clock the raw/exec output like C's PortAudio
                            // callback instead of dumping bursts as packets
                            // arrive.  PortAudio has its own callback clock.
                            paced_frames += (mixed.len() / channels.max(1) as usize) as u64;
                            let due = paced_start
                                + Duration::from_nanos(
                                    paced_frames * 1_000_000_000 / rate.max(1) as u64,
                                );
                            if let Some(wait) = due.checked_duration_since(Instant::now()) {
                                std::thread::sleep(wait);
                            }
                        }
                        if sink.write(&mixed, rate, channels).is_err() {
                            break;
                        }
                    }
                } else {
                    // A data group can carry several channels; latch one SSRC
                    // so their audio is never interleaved into one WAV file.
                    if let Some(want) = latched {
                        if pkt.ssrc != want {
                            continue;
                        }
                    } else {
                        latched = Some(pkt.ssrc);
                    }
                    packets += 1;
                    bytes += pkt.payload_len as u64;
                    // Fill network loss / sender discontinuities with silence
                    // so the recorded timeline stays aligned with timestamps.
                    if pkt.gap_samples > 0 {
                        let silence = gap_silence(pkt.gap_samples, pkt.channels, MAX_GAP_FRAMES);
                        if sink.write(&silence, pkt.rate, pkt.channels).is_err() {
                            break;
                        }
                    }
                    if sink.write(&pkt.samples, pkt.rate, pkt.channels).is_err() {
                        break;
                    }
                }
                if show_status && packets % 50 == 0 {
                    eprintln!(
                        "monitor: ssrc {:08x} pt {} {} Hz {} ch {} samples",
                        pkt.ssrc,
                        pkt.payload_type,
                        pkt.rate,
                        pkt.channels,
                        pkt.samples.len()
                    );
                }
                if let Some(max) = max_packets {
                    if packets >= max {
                        break;
                    }
                }
            }
            Ok(None) => {}
            Err(e) => {
                eprintln!("monitor: {e}");
                break;
            }
        }
        // Start PortAudio once enough audio is buffered, even when packets
        // arrive slowly; a no-op for the pipe/stdout/WAV sinks.
        if let Err(e) = sink.service() {
            eprintln!("monitor: {e}");
            break;
        }
        if last_report.elapsed() >= Duration::from_secs(5) {
            last_report = Instant::now();
            if packets > 0 {
                eprintln!(
                    "monitor: {} packets, {} bytes, {:.1} kb/s, ssrc {:08x}",
                    packets,
                    bytes,
                    bytes as f64 * 8.0 / start.elapsed().as_secs_f64().max(0.001) / 1000.0,
                    stream.ssrc
                );
            }
            if let Some(stats) = sink.audio_stats() {
                eprintln!(
                    "monitor: audio {}: {} frames played, {} callbacks, {:.0} ms buffered, {} underruns ({} frames), {} overruns ({} samples dropped)",
                    stats.device,
                    stats.frames_played,
                    stats.callbacks,
                    stats.buffered_frames as f64 * 1000.0 / stats.rate.max(1) as f64,
                    stats.underruns,
                    stats.underflow_frames,
                    stats.overruns,
                    stats.dropped_samples
                );
            }
        }
    }
    let final_stats = sink.audio_stats();
    let _ = sink.finish();
    if let Some(stats) = final_stats {
        eprintln!(
            "monitor: audio {}: {} frames played, {} callbacks, {} underruns, {} overruns",
            stats.device, stats.frames_played, stats.callbacks, stats.underruns, stats.overruns
        );
    }
    eprintln!(
        "monitor: {} packets, {} bytes, {:.1} s",
        packets,
        bytes,
        start.elapsed().as_secs_f64()
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use ka9q_radio::audio::WavInfo;

    #[test]
    fn input_groups_are_retained_in_order_and_deduplicated() {
        let groups = dedup_groups(vec![
            "239.0.0.1:5004".into(),
            "239.0.0.2:5004".into(),
            "239.0.0.1:5004".into(),
        ]);
        assert_eq!(groups, vec!["239.0.0.1:5004", "239.0.0.2:5004"]);
    }

    #[test]
    fn wav_continuation_keeps_the_base_recording() {
        assert_eq!(
            continuation_path(Path::new("monitor-123.wav"), 2),
            PathBuf::from("monitor-123-2.wav")
        );
        assert_eq!(
            continuation_path(Path::new("/tmp/capture.WAV"), 3),
            PathBuf::from("/tmp/capture-3.WAV")
        );
        // No extension: append the counter to the whole name.
        assert_eq!(
            continuation_path(Path::new("capture"), 2),
            PathBuf::from("capture-2")
        );
    }

    #[test]
    fn pcm16le_is_saturated_little_endian() {
        let bytes = pcm16le(&[0.0, 1.0, -1.0, 2.0], 2, &mut [0.0; 2]);
        assert_eq!(bytes.len(), 8);
        let pcm: Vec<i16> = bytes
            .chunks_exact(2)
            .map(|b| i16::from_le_bytes([b[0], b[1]]))
            .collect();
        assert_eq!(pcm[0], 0);
        assert!(pcm[1] > 20_000);
        assert!(pcm[2] < -30_000);
        assert!(pcm[3] > 30_000);
    }

    #[test]
    fn wav_sink_restarts_into_a_numbered_file_on_rate_change() {
        let dir = std::env::temp_dir().join(format!("ka9q-monitor-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let base = dir.join("capture.wav");
        let mut sink = Sink::Wav {
            base: base.clone(),
            path: base.clone(),
            writer: None,
            rate: 0,
            channels: 0,
            index: 1,
        };
        sink.write(&[0.25, -0.25], 48_000, 2).unwrap();
        // A sender restart changes the stream parameters.
        sink.write(&[0.5], 24_000, 1).unwrap();
        sink.finish().unwrap();

        let second = dir.join("capture-2.wav");
        assert!(base.exists(), "first recording missing");
        assert!(second.exists(), "continuation recording missing");

        let mut f = std::fs::File::open(&base).unwrap();
        let first = WavInfo::read(&mut f).unwrap();
        assert_eq!(first.sample_rate, 48_000);
        assert_eq!(first.channels, 2);

        let mut f = std::fs::File::open(&second).unwrap();
        let next = WavInfo::read(&mut f).unwrap();
        assert_eq!(next.sample_rate, 24_000);
        assert_eq!(next.channels, 1);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
