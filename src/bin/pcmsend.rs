//! `pcmsend` — stream a WAV file or live audio as PCM over RTP multicast.
//!
//! With no file argument this is the C `pcmsend` live mode: capture 48 kHz
//! stereo float audio and send S16BE RTP packets every 5 ms.  PortAudio input
//! is loaded at run time; if it is unavailable the tool falls back to
//! `arecord`/`parecord` (documented in [`ka9q_radio::capture`]).  The original
//! WAV file path is unchanged and still supports resampling, encoding choice
//! and looping.

use std::fs::File;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::process::exit;
use std::time::{Duration, Instant};

use ka9q_radio::audio::{encode_pcm, LinearResampler, WavInfo};
use ka9q_radio::capture::Capture;
use ka9q_radio::multicast::UdpSender;
use ka9q_radio::rtp::{Encoding, RtpSender};
use ka9q_radio::util::{f32_to_i16_sat, install_shutdown_handlers, shutdown_requested};

/// C `pcmsend.c` default multicast TTL: local subnet only.
const DEFAULT_TTL: u8 = 1;
/// C `pcmsend.c` fixed capture rate and channel count.
const LIVE_RATE: u32 = 48_000;
const LIVE_CHANNELS: usize = 2;

fn usage() {
    eprintln!(
        "pcmsend {}\n\
         usage: pcmsend [options] [file.wav]\n\
           -I, --input DEVICE    live capture device (PortAudio index/name;\n\
                                 falls back to arecord/parecord -D/--device)\n\
           -R, --dest ADDR       destination (default 239.0.0.1:5004)\n\
           -d, --destination ADDR  synonym for -R\n\
           -L, --list-audio      list audio devices and exit\n\
           -p, --tos N           IP type-of-service byte (default 48, AF12)\n\
           -T, --ttl N           multicast TTL (default 1)\n\
           -v, --verbose         diagnostics\n\
           --ssrc HEX            RTP SSRC (default epoch seconds)\n\
           --encoding NAME       s16le, s16be, f32le, f32be, mulaw, alaw\n\
           --pt N                RTP payload type (default 122 for 12k mono)\n\
           --rate HZ             output rate (also live capture output rate)\n\
           --packet-ms MS        packet duration (default 5)\n\
           --loop                loop the file forever (file mode only)\n\
           --iface IFACE         network interface\n\
         With no file, live audio is captured at 48 kHz stereo.\n",
        ka9q_radio::VERSION
    );
}

fn main() {
    // pcmsend.c defaults to AF12 TOS (48).
    let mut tos = 48;
    let mut dest: SocketAddr = "239.0.0.1:5004".parse().unwrap();
    let mut ssrc = (ka9q_radio::util::unix_time_ns() / 1_000_000_000) as u32;
    let mut encoding = Encoding::S16Be;
    let mut pt: Option<u8> = None;
    let mut packet_ms = 5u32;
    let mut looping = false;
    let mut iface = None;
    // C pcmsend defaults to TTL 1 (local subnet only).
    let mut ttl = DEFAULT_TTL;
    let mut out_rate: Option<u32> = None;
    let mut file: Option<PathBuf> = None;
    let mut device: Option<String> = None;
    let mut list_audio = false;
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
                println!("pcmsend {}", ka9q_radio::VERSION);
                exit(0);
            }
            "-L" | "--list-audio" => list_audio = true,
            "-I" | "--input" | "--device" => device = Some(need()),
            "-R" | "--dest" | "-d" | "--destination" => {
                dest = ka9q_radio::multicast::parse_dest(&need(), 5004).unwrap_or_else(|e| {
                    eprintln!("pcmsend: {e}");
                    exit(1)
                })
            }
            "-p" | "--tos" => {
                tos = need().parse().unwrap_or(tos);
            }
            "-T" | "--ttl" => ttl = need().parse().unwrap_or(ttl),
            "-v" | "--verbose" => verbose = verbose.saturating_add(1),
            "--ssrc" => {
                let v = need();
                ssrc = u32::from_str_radix(v.trim_start_matches("0x"), 16)
                    .unwrap_or_else(|_| v.parse().unwrap_or(ssrc));
            }
            "--encoding" => {
                let v = need();
                encoding = Encoding::parse(&v).unwrap_or_else(|| {
                    eprintln!("pcmsend: bad encoding {v}");
                    exit(2)
                })
            }
            "--pt" => pt = need().parse().ok(),
            "--packet-ms" => packet_ms = need().parse().unwrap_or(packet_ms),
            "--loop" => looping = true,
            "--iface" => iface = Some(need()),
            "--rate" => out_rate = need().parse().ok(),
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
                eprintln!("pcmsend: {e}");
                exit(1);
            }
        }
    }

    let device = device.unwrap_or_default();
    if let Some(path) = file {
        run_file(
            &path,
            dest,
            ssrc,
            encoding,
            pt,
            packet_ms,
            looping,
            iface.as_deref(),
            ttl,
            out_rate,
        );
    } else {
        if looping {
            eprintln!("pcmsend: --loop applies only to file mode; ignoring in live mode");
        }
        run_live(
            &device,
            dest,
            ssrc,
            encoding,
            pt,
            packet_ms,
            iface.as_deref(),
            ttl,
            out_rate,
            verbose,
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn run_file(
    path: &std::path::Path,
    dest: SocketAddr,
    ssrc: u32,
    encoding: Encoding,
    pt: Option<u8>,
    packet_ms: u32,
    looping: bool,
    iface: Option<&str>,
    ttl: u8,
    out_rate: Option<u32>,
) {
    let mut f = File::open(path).unwrap_or_else(|e| {
        eprintln!("pcmsend: {}: {e}", path.display());
        exit(1)
    });
    let info = WavInfo::read(&mut f).unwrap_or_else(|e| {
        eprintln!("pcmsend: {}: {e}", path.display());
        exit(1)
    });
    let mut samples = info.read_samples(&mut f).unwrap_or_else(|e| {
        eprintln!("pcmsend: {}: {e}", path.display());
        exit(1)
    });
    let rate = out_rate.unwrap_or(info.sample_rate);
    if rate != info.sample_rate {
        let mut rs = LinearResampler::new(
            info.sample_rate,
            rate,
            info.channels.max(1) as usize,
            info.channels.max(1) as usize,
        );
        samples = rs.process(&samples);
    }
    let channels = info.channels.max(1);
    let frame_len = ((rate as f64 * packet_ms as f64 / 1000.0) as usize).max(1) * channels as usize;
    let sender = UdpSender::new(dest, ttl, true, iface).unwrap_or_else(|e| {
        eprintln!("pcmsend: {e}");
        exit(1)
    });
    let pt = pt.unwrap_or_else(|| {
        ka9q_radio::rtp::PayloadMap::new()
            .find_or_alloc(rate, channels as u8, encoding)
            .unwrap_or(122)
    });
    let mut rtp = RtpSender::new(ssrc, pt);
    let mut payload = Vec::new();
    let mut packet = Vec::new();
    let mut pos = 0usize;
    let start = Instant::now();
    let mut sent = 0u64;
    loop {
        if pos >= samples.len() {
            if looping {
                pos = 0;
            } else {
                break;
            }
        }
        let end = (pos + frame_len).min(samples.len());
        let chunk = &samples[pos..end];
        encode_pcm(chunk, encoding, &mut payload);
        let frames = chunk.len() / channels as usize;
        rtp.packet(&payload, frames as u32, false, &mut packet);
        if sender.send(&packet).is_err() {
            break;
        }
        sent += 1;
        pos = end;
        // Pace to real time.
        let target = start + Duration::from_micros(sent * packet_ms as u64 * 1000);
        let now = Instant::now();
        if target > now {
            std::thread::sleep(target - now);
        }
    }
    let _ = f32_to_i16_sat(0.0);
    eprintln!(
        "pcmsend: sent {sent} packets ({} Hz, {} ch, {})",
        rate,
        channels,
        encoding.name()
    );
}

#[allow(clippy::too_many_arguments)]
fn run_live(
    device: &str,
    dest: SocketAddr,
    ssrc: u32,
    encoding: Encoding,
    pt: Option<u8>,
    packet_ms: u32,
    iface: Option<&str>,
    ttl: u8,
    out_rate: Option<u32>,
    verbose: u8,
) {
    let rate = out_rate.unwrap_or(LIVE_RATE);
    let channels = LIVE_CHANNELS;
    let capture_frames = ((LIVE_RATE as f64 * packet_ms as f64 / 1000.0) as usize).max(1);
    install_shutdown_handlers();
    let mut capture = Capture::open(device, LIVE_RATE, channels, capture_frames as u32)
        .unwrap_or_else(|e| {
            eprintln!("pcmsend: {e}");
            exit(1)
        });
    if verbose > 0 {
        eprintln!("pcmsend: capturing {}", capture.description());
    }
    let sender = UdpSender::new(dest, ttl, true, iface).unwrap_or_else(|e| {
        eprintln!("pcmsend: {e}");
        exit(1)
    });
    let pt = pt.unwrap_or_else(|| {
        ka9q_radio::rtp::PayloadMap::new()
            .find_or_alloc(rate, channels as u8, encoding)
            .unwrap_or(122)
    });
    let mut rtp = RtpSender::new(ssrc, pt);
    let mut resampler =
        (rate != LIVE_RATE).then(|| LinearResampler::new(LIVE_RATE, rate, channels, channels));
    let mut payload = Vec::new();
    let mut packet = Vec::new();
    let mut capture_buf = vec![0.0f32; capture_frames * channels];
    let mut sent = 0u64;
    loop {
        if shutdown_requested() {
            break;
        }
        match capture.read_f32(capture_frames, &mut capture_buf) {
            Ok(true) => {}
            Ok(false) => {
                eprintln!("pcmsend: capture ended");
                break;
            }
            Err(e) => {
                eprintln!("pcmsend: capture: {e}");
                break;
            }
        }
        let samples = match resampler.as_mut() {
            Some(rs) => rs.process(&capture_buf),
            None => capture_buf.clone(),
        };
        if samples.is_empty() {
            continue;
        }
        encode_pcm(&samples, encoding, &mut payload);
        let frames = samples.len() / channels;
        rtp.packet(&payload, frames as u32, false, &mut packet);
        if sender.send(&packet).is_err() {
            break;
        }
        sent += 1;
        if verbose > 1 && sent % 200 == 0 {
            eprintln!("pcmsend: {sent} live packets");
        }
    }
    eprintln!(
        "pcmsend: sent {sent} live packets ({} Hz, {} ch, {})",
        rate,
        channels,
        encoding.name()
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ttl_defaults_to_one_like_c() {
        assert_eq!(DEFAULT_TTL, 1);
        // An explicit --ttl overrides it; the parser preserves values > 1.
        let ttl: u8 = "10".parse().unwrap();
        assert_eq!(ttl, 10);
        let ttl: u8 = "0".parse().unwrap();
        assert_eq!(ttl, 0);
    }

    #[test]
    fn live_capture_uses_c_defaults() {
        assert_eq!(LIVE_RATE, 48_000);
        assert_eq!(LIVE_CHANNELS, 2);
        // 5 ms at 48 kHz is C's fixed 240-frame packet.
        assert_eq!((LIVE_RATE as f64 * 5.0 / 1000.0) as usize, 240);
    }
}
