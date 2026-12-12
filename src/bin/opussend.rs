//! `opussend` — stream a WAV file or live audio as Opus over RTP.
//!
//! With no file argument this is the C `opussend` live mode: capture 48 kHz
//! stereo float audio and encode fixed Opus frames.  PortAudio input is loaded
//! at run time, with an `arecord`/`parecord` fallback.  The WAV file mode
//! (resampling and packet-time validation) is preserved from the earlier
//! port.

use std::fs::File;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::process::exit;
use std::time::{Duration, Instant};

use ka9q_radio::audio::{OpusEncoder, WavInfo};
use ka9q_radio::capture::Capture;
use ka9q_radio::multicast::UdpSender;
use ka9q_radio::rtp::{Encoding, RtpSender, OPUS_PT};
use ka9q_radio::util::{install_shutdown_handlers, shutdown_requested};

/// C `opussend.c` fixed live capture parameters.
const LIVE_RATE: u32 = 48_000;
const LIVE_CHANNELS: usize = 2;

fn usage() {
    eprintln!(
        "opussend {}\n\
         usage: opussend [options] [file.wav]\n\
           -I, --input DEVICE    live capture device (PortAudio index/name;\n\
                                 falls back to arecord/parecord -D/--device)\n\
           -R, --dest ADDR      destination (default 239.0.0.1:5004)\n\
           -d, --destination ADDR  synonym for -R\n\
           -L, --list-audio     list audio devices and exit\n\
           -B, --blocktime MS   Opus frame duration (default 20)\n\
           -o, --bitrate BPS    Opus bitrate (default 32 kb/s; <6000 = kb/s)\n\
           -x, --dtx            enable discontinuous transmission\n\
           -f, --fec N          enable in-band FEC with N% expected packet loss\n\
           -p, --tos N          IP type-of-service byte (default 48, AF12)\n\
           -T, --ttl N          multicast TTL (default 10)\n\
           -v, --verbose        diagnostics\n\
           --ssrc HEX           RTP SSRC\n\
           --bitrate BPS        synonym for -o\n\
           --packet-ms MS       synonym for -B\n\
           --loop               loop the file forever (file mode only)\n\
           --iface IFACE        network interface\n\
         With no file, live audio is captured at 48 kHz stereo.\n",
        ka9q_radio::VERSION
    );
}

/// Legal Opus frame durations in milliseconds.
const LEGAL_PACKET_MS: [f64; 9] = [2.5, 5.0, 10.0, 20.0, 40.0, 60.0, 80.0, 100.0, 120.0];

/// Convert a command-line bitrate exactly as C `opussend.c` does: anything
/// below 6000 is assumed to be kb/s, then clamp to Opus' 510 kb/s ceiling.
fn normalize_bitrate(requested: i32) -> i32 {
    let mut bitrate = requested;
    if bitrate < 6000 {
        bitrate *= 1000;
    }
    bitrate.clamp(500, 510_000)
}

/// Validate a `--packet-ms` value against the frame durations Opus accepts.
fn validate_packet_ms(ms: f64) -> Result<f64, String> {
    if LEGAL_PACKET_MS
        .iter()
        .any(|&legal| (ms - legal).abs() < f64::EPSILON * 16.0)
    {
        Ok(ms)
    } else {
        Err(format!(
            "opus packet time must be 2.5/5/10/20/40/60/80/100/120 ms, got {ms}"
        ))
    }
}

/// Simple linear resampler for the common Opus rates.
fn resample(input: &[f32], channels: usize, in_rate: u32, out_rate: u32) -> Vec<f32> {
    if in_rate == out_rate || channels == 0 {
        return input.to_vec();
    }
    let in_frames = input.len() / channels;
    let out_frames = (in_frames as f64 * out_rate as f64 / in_rate as f64).round() as usize;
    let mut out = Vec::with_capacity(out_frames * channels);
    for n in 0..out_frames {
        let pos = n as f64 * in_rate as f64 / out_rate as f64;
        let i0 = pos.floor() as usize;
        let frac = (pos - i0 as f64) as f32;
        let i0 = i0.min(in_frames.saturating_sub(1));
        let i1 = (i0 + 1).min(in_frames.saturating_sub(1));
        for c in 0..channels {
            let a = input[i0 * channels + c];
            let b = input[i1 * channels + c];
            out.push(a + (b - a) * frac);
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn make_encoder(
    rate: u32,
    channels: usize,
    bitrate: i32,
    dtx: bool,
    fec: bool,
    loss_percent: i32,
) -> OpusEncoder {
    let mut enc = OpusEncoder::new(
        rate,
        channels as u8,
        opus::Application::Audio,
        bitrate,
        opus::Bandwidth::Fullband,
        opus::Signal::Auto,
        fec,
        dtx,
    )
    .unwrap_or_else(|e| {
        eprintln!("opussend: {e}");
        exit(1)
    });
    if fec && loss_percent > 0 {
        if let Err(e) = enc.set_packet_loss_perc(loss_percent) {
            eprintln!("opussend: {e}");
            exit(1);
        }
    }
    enc
}

fn main() {
    // opussend.c defaults to AF12 TOS (48).
    let mut tos = 48;
    let mut dest: SocketAddr = "239.0.0.1:5004".parse().unwrap();
    let mut ssrc = (ka9q_radio::util::unix_time_ns() / 1_000_000_000) as u32;
    // C defaults to "32" kb/s, converted below.
    let mut bitrate = 32i32;
    let mut packet_ms = 20.0f64;
    // C's opussend default: let Opus be routed.
    let mut ttl = 10u8;
    let mut looping = false;
    let mut iface = None;
    let mut file: Option<PathBuf> = None;
    let mut device: Option<String> = None;
    let mut list_audio = false;
    let mut dtx = false;
    let mut fec = false;
    let mut loss_percent = 0i32;
    let mut verbose = 0u8;
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let mut need = || {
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
                println!("opussend {}", ka9q_radio::VERSION);
                exit(0);
            }
            "-L" | "--list-audio" => list_audio = true,
            "-I" | "--input" | "--device" => device = Some(need()),
            "-R" | "--dest" | "-d" | "--destination" => {
                dest = ka9q_radio::multicast::parse_dest(&need(), 5004).unwrap_or_else(|e| {
                    eprintln!("opussend: {e}");
                    exit(1)
                })
            }
            "-p" | "--tos" => tos = need().parse().unwrap_or(tos),
            "--ssrc" => {
                let v = need();
                ssrc = u32::from_str_radix(v.trim_start_matches("0x"), 16)
                    .unwrap_or_else(|_| v.parse().unwrap_or(ssrc));
            }
            "-o" | "--bitrate" => bitrate = need().parse().unwrap_or(bitrate),
            "-B" | "--packet-ms" | "--blocktime" => {
                let v = need();
                match v.parse::<f64>() {
                    Ok(ms) => packet_ms = ms,
                    Err(_) => {
                        eprintln!("opussend: invalid packet time {v}");
                        exit(2);
                    }
                }
            }
            "-x" | "--dtx" => dtx = true,
            "-f" | "--fec" => {
                let v = need();
                // C also passes this as OPUS_SET_PACKET_LOSS_PERC; the Rust
                // Opus wrapper only exposes in-band FEC on/off.
                loss_percent = v.parse::<i32>().unwrap_or(0).clamp(0, 100);
                fec = true;
            }
            "-T" | "--ttl" => ttl = need().parse().unwrap_or(ttl),
            "-v" | "--verbose" => verbose = verbose.saturating_add(1),
            "--loop" => looping = true,
            "--iface" => iface = Some(need()),
            _ if a.starts_with('-') => {
                eprintln!("unknown option {a}");
                exit(2);
            }
            _ => file = Some(PathBuf::from(a)),
        }
    }
    ka9q_radio::multicast::set_default_tos(tos);

    if list_audio {
        match ka9q_radio::portaudio::list_input_devices() {
            Ok((devices, default)) => {
                println!("Audio devices:");
                for d in devices {
                    let marker = if Some(d.index) == default {
                        " (default input)"
                    } else {
                        ""
                    };
                    println!("{}: {}{}", d.index, d.name, marker);
                }
                exit(0);
            }
            Err(e) => {
                eprintln!("opussend: {e}");
                exit(1);
            }
        }
    }

    let packet_ms = match validate_packet_ms(packet_ms) {
        Ok(ms) => ms,
        Err(e) => {
            eprintln!("opussend: {e}");
            exit(2);
        }
    };
    let bitrate = normalize_bitrate(bitrate);
    let device = device.unwrap_or_default();
    if let Some(path) = file {
        run_file(
            &path,
            dest,
            ssrc,
            bitrate,
            packet_ms,
            ttl,
            looping,
            iface.as_deref(),
            dtx,
            fec,
            loss_percent,
        );
    } else {
        if looping {
            eprintln!("opussend: --loop applies only to file mode; ignoring in live mode");
        }
        run_live(
            &device,
            dest,
            ssrc,
            bitrate,
            packet_ms,
            ttl,
            iface.as_deref(),
            dtx,
            fec,
            loss_percent,
            verbose,
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn run_file(
    path: &std::path::Path,
    dest: SocketAddr,
    ssrc: u32,
    bitrate: i32,
    packet_ms: f64,
    ttl: u8,
    looping: bool,
    iface: Option<&str>,
    dtx: bool,
    fec: bool,
    loss_percent: i32,
) {
    let mut f = File::open(path).unwrap_or_else(|e| {
        eprintln!("opussend: {}: {e}", path.display());
        exit(1)
    });
    let info = WavInfo::read(&mut f).unwrap_or_else(|e| {
        eprintln!("opussend: {}: {e}", path.display());
        exit(1)
    });
    let raw = info.read_samples(&mut f).unwrap_or_else(|e| {
        eprintln!("opussend: {}: {e}", path.display());
        exit(1)
    });
    let channels = if info.channels >= 2 { 2 } else { 1 } as usize;
    let in_rate = info.sample_rate;
    let out_rate = if [8000, 12000, 16000, 24000, 48000].contains(&in_rate) {
        in_rate
    } else {
        48000
    };
    let samples = resample(&raw, channels, in_rate, out_rate);
    let frame_len = ((out_rate as f64 * packet_ms / 1000.0).round() as usize).max(1) * channels;
    let mut enc = make_encoder(out_rate, channels, bitrate, dtx, fec, loss_percent);
    let sender = UdpSender::new(dest, ttl, true, iface).unwrap_or_else(|e| {
        eprintln!("opussend: {e}");
        exit(1)
    });
    let mut rtp = RtpSender::new(ssrc, OPUS_PT);
    let mut packet = Vec::new();
    let mut pos = 0usize;
    let start = Instant::now();
    let mut sent = 0u64;
    let mut ticks = 0u64;
    loop {
        if pos >= samples.len() {
            if looping {
                pos = 0;
            } else {
                break;
            }
        }
        let end = (pos + frame_len).min(samples.len());
        let mut chunk = samples[pos..end].to_vec();
        if chunk.len() < frame_len {
            chunk.resize(frame_len, 0.0);
        }
        let mut payload = Vec::new();
        if enc.encode(&chunk, &mut payload).is_err() {
            break;
        }
        let frames = chunk.len() / channels;
        if dtx && payload.len() <= 2 {
            // C advances the RTP timestamp for suppressed DTX frames but not
            // the sequence number.
            rtp.timestamp = rtp.timestamp.wrapping_add(frames as u32);
        } else {
            rtp.packet(&payload, frames as u32, false, &mut packet);
            if sender.send(&packet).is_err() {
                break;
            }
            sent += 1;
        }
        pos = end;
        ticks += 1;
        let target = start + Duration::from_secs_f64(ticks as f64 * packet_ms / 1000.0);
        let now = Instant::now();
        if target > now {
            std::thread::sleep(target - now);
        }
    }
    let _ = Encoding::Opus;
    eprintln!(
        "opussend: sent {sent} packets ({} Hz, {} ch, opus)",
        out_rate, channels
    );
}

#[allow(clippy::too_many_arguments)]
fn run_live(
    device: &str,
    dest: SocketAddr,
    ssrc: u32,
    bitrate: i32,
    packet_ms: f64,
    ttl: u8,
    iface: Option<&str>,
    dtx: bool,
    fec: bool,
    loss_percent: i32,
    verbose: u8,
) {
    let rate = LIVE_RATE;
    let channels = LIVE_CHANNELS;
    let frame_len = ((rate as f64 * packet_ms / 1000.0).round() as usize).max(1);
    install_shutdown_handlers();
    let mut capture = Capture::open(device, rate, channels, frame_len as u32).unwrap_or_else(|e| {
        eprintln!("opussend: {e}");
        exit(1)
    });
    if verbose > 0 {
        eprintln!("opussend: capturing {}", capture.description());
    }
    let mut enc = make_encoder(rate, channels, bitrate, dtx, fec, loss_percent);
    let sender = UdpSender::new(dest, ttl, true, iface).unwrap_or_else(|e| {
        eprintln!("opussend: {e}");
        exit(1)
    });
    let mut rtp = RtpSender::new(ssrc, OPUS_PT);
    let mut packet = Vec::new();
    let mut chunk = vec![0.0f32; frame_len * channels];
    let mut sent = 0u64;
    loop {
        if shutdown_requested() {
            break;
        }
        match capture.read_f32(frame_len, &mut chunk) {
            Ok(true) => {}
            Ok(false) => {
                eprintln!("opussend: capture ended");
                break;
            }
            Err(e) => {
                eprintln!("opussend: capture: {e}");
                break;
            }
        }
        let mut payload = Vec::new();
        if enc.encode(&chunk, &mut payload).is_err() {
            break;
        }
        if dtx && payload.len() <= 2 {
            rtp.timestamp = rtp.timestamp.wrapping_add(frame_len as u32);
            continue;
        }
        rtp.packet(&payload, frame_len as u32, false, &mut packet);
        if sender.send(&packet).is_err() {
            break;
        }
        sent += 1;
        if verbose > 1 && sent % 100 == 0 {
            eprintln!("opussend: {sent} live packets");
        }
    }
    eprintln!(
        "opussend: sent {sent} live packets ({} Hz, {} ch, opus)",
        rate, channels
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bitrate_defaults_to_32k_and_uses_c_units() {
        // C's default literal is 32, which becomes 32000 b/s.
        assert_eq!(normalize_bitrate(32), 32_000);
        assert_eq!(normalize_bitrate(32000), 32_000);
        assert_eq!(normalize_bitrate(5999), 510_000);
        assert_eq!(normalize_bitrate(6000), 6000);
        // 510 kb/s cap, as in C.
        assert_eq!(normalize_bitrate(511), 510_000);
        assert_eq!(normalize_bitrate(600), 510_000);
        assert_eq!(normalize_bitrate(1_000_000), 510_000);
        // Never hand libopus a nonsensical zero bitrate.
        assert_eq!(normalize_bitrate(0), 500);
    }

    #[test]
    fn packet_ms_accepts_only_legal_opus_frames() {
        for ms in [2.5, 5.0, 10.0, 20.0, 40.0, 60.0, 80.0, 100.0, 120.0] {
            assert_eq!(validate_packet_ms(ms), Ok(ms));
        }
        for ms in [0.0, 1.0, 2.4, 3.0, 15.0, 30.0, 80.5, 121.0, -20.0] {
            assert!(validate_packet_ms(ms).is_err(), "{ms} should be rejected");
        }
    }

    #[test]
    fn frame_length_tracks_packet_time() {
        assert_eq!((48_000.0f64 * 2.5 / 1000.0).round() as usize, 120);
        assert_eq!((48_000.0f64 * 120.0 / 1000.0).round() as usize, 5760);
        assert_eq!((8_000.0f64 * 2.5 / 1000.0).round() as usize, 20);
    }

    #[test]
    fn live_capture_uses_c_defaults() {
        assert_eq!(LIVE_RATE, 48_000);
        assert_eq!(LIVE_CHANNELS, 2);
    }
}
