//! `tune` — send a one-shot command to a radiod channel and report the reply.
//!
//! The option set follows C `tune.c`: frequency, mode/preset, gain and RF
//! gain/attenuation, filter edges, sample rate, channels, encoding, AGC,
//! destination/source sockets, lifetime, max delay and the sweep parameters.
//! Long options are the C names; `--status/--radio` select the status group.
//! When `--ssrc` is omitted the previous auto-selection behaviour is kept.

use std::net::{IpAddr, SocketAddr};
use std::path::PathBuf;
use std::process::exit;
use std::time::{Duration, Instant};

use ka9q_radio::config::Dictionary;
use ka9q_radio::control::{parse_ssrc, section_data_group, select_channel, ControlClient};
use ka9q_radio::rtp::Encoding;
use ka9q_radio::status::StatusType;
use ka9q_radio::util::voltage2dB;

/// libopus application codes carried by `OPUS_APPLICATION` (`opus_defines.h`).
const OPUS_APPLICATION_VOIP: i64 = 2048;
const OPUS_APPLICATION_AUDIO: i64 = 2049;

/// Frequency arguments use C `parse_frequency(s, true)` heuristics.
fn parse_freq(s: &str) -> Option<f64> {
    ka9q_radio::config::parse_frequency(s, true)
}

#[derive(Debug, Default)]
struct Opts {
    status: Option<String>,
    section: Option<String>,
    iface: Option<String>,
    source: Option<String>,
    locale: Option<String>,
    ssrc: Option<u32>,
    freq: Option<f64>,
    config: Option<PathBuf>,
    gain: Option<f32>,
    agc: bool,
    rf_gain: Option<f32>,
    rf_atten: Option<f32>,
    low: Option<f32>,
    high: Option<f32>,
    mode: Option<String>,
    samprate: Option<u32>,
    channels: Option<u8>,
    encoding: Option<Encoding>,
    buffer: Option<i32>,
    lifetime: Option<i64>,
    dest: Option<SocketAddr>,
    sweep_rate: Option<f64>,
    sweep_start: Option<f64>,
    sweep_duration: Option<f64>,
    sweep_period: Option<f64>,
    quiet: bool,
    verbose: u8,
    help: bool,
    version: bool,
}

fn usage() {
    println!(
        "usage: tune [options] [FREQ] [config.conf]\n\
         \n\
           -r, --radio NAME       radiod status group (also --status)\n\
           -s, --ssrc ID          channel SSRC (decimal or 0x hex)\n\
           -c, --channels N       output channels (numeric -c)\n\
               --channel SECTION  config section for data-group selection\n\
           -f, --frequency HZ     frequency (C parse_frequency heuristics)\n\
           -m, --mode NAME        preset/mode\n\
           -g, --gain DB          channel gain in dB (turns AGC off)\n\
           -a, --agc              enable channel AGC\n\
           -G, --rfgain DB        front-end RF gain\n\
           -A, --rfatten DB       front-end RF attenuation\n\
           -L, --low HZ           filter low edge\n\
           -H, --high HZ          filter high edge\n\
           -R, --samprate HZ      output sample rate\n\
           -e, --encoding NAME    s16le/s16be/f32le/opus/opus-voip/...\n\
           -b, --buffer N         MAXDELAY blocks\n\
           -t, --lifetime N       channel lifetime\n\
           -D, --destination ADDR output data destination socket\n\
           -o, --source ADDR      accept status only from this source\n\
           -i, --iface IFACE      network interface\n\
           -w, --sweep-rate HZ/S  sweep rate\n\
           -S, --sweep-start SEC  sweep start\n\
           -d, --sweep-duration S sweep duration\n\
           -p, --sweep-period SEC sweep period\n\
           -l, --locale LOCALE    accepted for C compatibility (UTF-8)\n\
           -q, --quiet            do not print the reply summary\n\
           -v, --verbose          diagnostics\n\
           -V, --version          print version\n\
           -h, --help             this text"
    );
}

fn value<I: Iterator<Item = String>>(it: &mut I, opt: &str) -> Result<String, String> {
    it.next().ok_or_else(|| format!("{opt}: missing argument"))
}

fn number(text: &str, opt: &str, heuristics: bool) -> Result<f64, String> {
    ka9q_radio::config::parse_frequency(text, heuristics)
        .ok_or_else(|| format!("{opt}: invalid value {text}"))
}

fn parse_args<I>(args: I) -> Result<Opts, String>
where
    I: IntoIterator<Item = String>,
{
    let mut opts = Opts::default();
    let mut it = args.into_iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "-h" | "--help" => opts.help = true,
            "-V" | "--version" => opts.version = true,
            "-a" | "--agc" => opts.agc = true,
            "-q" | "--quiet" => opts.quiet = true,
            "-v" | "--verbose" => opts.verbose = opts.verbose.saturating_add(1),
            "-r" | "--radio" | "--status" => opts.status = Some(value(&mut it, &a)?),
            "-s" | "--ssrc" => {
                let v = value(&mut it, &a)?;
                opts.ssrc = Some(parse_ssrc(&v).ok_or_else(|| format!("{a}: invalid SSRC {v}"))?);
            }
            "-c" => {
                let v = value(&mut it, &a)?;
                if v.chars().all(|c| c.is_ascii_digit()) && !v.is_empty() {
                    opts.channels = Some(
                        v.parse()
                            .map_err(|_| format!("{a}: invalid channel count {v}"))?,
                    );
                } else {
                    opts.section = Some(v);
                }
            }
            "--channels" => {
                let v = value(&mut it, &a)?;
                opts.channels = Some(
                    v.parse()
                        .map_err(|_| format!("{a}: invalid channel count {v}"))?,
                );
            }
            "--channel" | "--section" => opts.section = Some(value(&mut it, &a)?),
            "-f" | "--frequency" => {
                let v = value(&mut it, &a)?;
                opts.freq = Some(number(&v, &a, true)?);
            }
            "-m" | "--mode" | "--preset" => opts.mode = Some(value(&mut it, &a)?),
            "-g" | "--gain" => {
                let v = value(&mut it, &a)?;
                opts.gain = Some(v.parse().map_err(|_| format!("{a}: invalid gain {v}"))?);
            }
            "-G" | "--rfgain" | "--fegain" => {
                let v = value(&mut it, &a)?;
                opts.rf_gain = Some(v.parse().map_err(|_| format!("{a}: invalid RF gain {v}"))?);
            }
            "-A" | "--rfatten" | "--featten" => {
                let v = value(&mut it, &a)?;
                opts.rf_atten = Some(
                    v.parse()
                        .map_err(|_| format!("{a}: invalid RF attenuation {v}"))?,
                );
            }
            "-L" | "--low" => {
                let v = value(&mut it, &a)?;
                opts.low = Some(number(&v, &a, false)? as f32);
            }
            "-H" | "--high" => {
                let v = value(&mut it, &a)?;
                opts.high = Some(number(&v, &a, false)? as f32);
            }
            "-R" | "--samprate" | "--rate" => {
                let v = value(&mut it, &a)?;
                let rate = number(&v, &a, false)?;
                if !rate.is_finite() || rate < 0.0 {
                    return Err(format!("{a}: invalid sample rate {v}"));
                }
                opts.samprate = Some(rate.round() as u32);
            }
            "-e" | "--encoding" => {
                let v = value(&mut it, &a)?;
                opts.encoding = Some(Encoding::parse(&v).ok_or_else(|| {
                    format!("{a}: unknown encoding {v} (s16le s16be f32le f16le opus opus-voip)")
                })?);
            }
            "-b" | "--buffer" => {
                let v = value(&mut it, &a)?;
                opts.buffer = Some(v.parse().map_err(|_| format!("{a}: invalid buffer {v}"))?);
            }
            "-t" | "--lifetime" => {
                let v = value(&mut it, &a)?;
                opts.lifetime = Some(
                    v.parse()
                        .map_err(|_| format!("{a}: invalid lifetime {v}"))?,
                );
            }
            "-D" | "--destination" | "--dest" => {
                let v = value(&mut it, &a)?;
                opts.dest = Some(
                    ka9q_radio::multicast::parse_dest(&v, ka9q_radio::DEFAULT_RTP_PORT)
                        .map_err(|e| format!("{a}: {e}"))?,
                );
            }
            "-o" | "--source" => opts.source = Some(value(&mut it, &a)?),
            "-i" | "--iface" => opts.iface = Some(value(&mut it, &a)?),
            "-w" | "--sweep-rate" => {
                let v = value(&mut it, &a)?;
                opts.sweep_rate = Some(
                    v.parse()
                        .map_err(|_| format!("{a}: invalid sweep rate {v}"))?,
                );
            }
            "-S" | "--sweep-start" => {
                let v = value(&mut it, &a)?;
                opts.sweep_start = Some(
                    v.parse()
                        .map_err(|_| format!("{a}: invalid sweep start {v}"))?,
                );
            }
            "-d" | "--sweep-duration" => {
                let v = value(&mut it, &a)?;
                opts.sweep_duration = Some(
                    v.parse()
                        .map_err(|_| format!("{a}: invalid sweep duration {v}"))?,
                );
            }
            "-p" | "--sweep-period" => {
                let v = value(&mut it, &a)?;
                opts.sweep_period = Some(
                    v.parse()
                        .map_err(|_| format!("{a}: invalid sweep period {v}"))?,
                );
            }
            "-l" | "--locale" => opts.locale = Some(value(&mut it, &a)?),
            other if other.starts_with('-') => {
                return Err(format!("unknown option {other}"));
            }
            other => {
                if opts.freq.is_none() {
                    // C parse_frequency(s, true): a bare `147` is 147 MHz.
                    opts.freq = Some(
                        parse_freq(other).ok_or_else(|| format!("invalid frequency {other}"))?,
                    );
                } else {
                    opts.config = Some(PathBuf::from(other));
                }
            }
        }
    }
    // C swaps a reversed passband before sending the command.
    if let (Some(low), Some(high)) = (opts.low, opts.high) {
        if low > high {
            opts.low = Some(high);
            opts.high = Some(low);
        }
    }
    Ok(opts)
}

fn resolve_source(text: &str) -> Option<IpAddr> {
    if let Ok(sa) = ka9q_radio::multicast::parse_dest(text, 0) {
        return Some(sa.ip());
    }
    text.parse().ok()
}

fn main() {
    let opts = parse_args(std::env::args().skip(1)).unwrap_or_else(|e| {
        eprintln!("tune: {e}");
        usage();
        exit(2);
    });
    if opts.help {
        usage();
        exit(0);
    }
    if opts.version {
        println!("tune {}", ka9q_radio::VERSION);
        exit(0);
    }
    if let Some(locale) = &opts.locale {
        // Rust string handling is already locale independent.
        if opts.verbose > 0 {
            eprintln!("tune: locale {locale} accepted (output is always UTF-8)");
        }
    }
    if opts.ssrc == Some(0) {
        eprintln!("tune: may not tune ssrc 0; it is read only");
        exit(2);
    }

    let mut status = opts.status.clone();
    let mut section_data = None;
    if let Some(path) = &opts.config {
        if let Ok(d) = Dictionary::load(path) {
            if status.is_none() {
                status = Some(d.get_string("global", "status", "radiod.local").to_string());
            }
            if let Some(sec) = &opts.section {
                section_data = section_data_group(&d, sec);
            }
        }
    }
    let spec = status.unwrap_or_else(|| "radiod.local".into());
    let source_ip = opts.source.as_deref().and_then(resolve_source);
    if opts.verbose > 0 {
        eprintln!("tune: status group {spec}");
        if let Some(source) = &opts.source {
            eprintln!("tune: listening only for source {source}");
        }
    }
    let mut client = ControlClient::connect_filtered(&spec, opts.iface.as_deref(), source_ip)
        .unwrap_or_else(|e| {
            eprintln!("tune: {e}");
            exit(1)
        });

    let ssrc = match opts.ssrc {
        Some(ssrc) => ssrc,
        None => {
            client.poll_all(0).unwrap_or_else(|e| {
                eprintln!("tune: {e}");
                exit(1)
            });
            let _ = client.wait(Duration::from_millis(800));
            // Deterministic: exact preset, then the config section's data
            // group, then a unique substring.  No silent "first channel".
            let selected = select_channel(&client.channels, opts.section.as_deref(), section_data)
                .unwrap_or_else(|e| {
                    eprintln!("tune: {e}");
                    exit(1)
                });
            if selected == 0 {
                eprintln!("tune: may not tune ssrc 0; it is read only");
                exit(1);
            }
            selected
        }
    };

    let tag = (ka9q_radio::util::unix_time_ns() as u64 & 0xffff_ffff).max(1);
    let send = |client: &ControlClient| {
        client.send_raw(ssrc, tag, |e| {
            if let Some(lifetime) = opts.lifetime {
                if lifetime >= 0 {
                    e.int(StatusType::LIFETIME, lifetime);
                }
            }
            if let Some(mode) = &opts.mode {
                e.string(StatusType::PRESET, mode);
            }
            if let Some(rate) = opts.samprate.filter(|r| *r != 0) {
                e.int(StatusType::OUTPUT_SAMPRATE, rate as i64);
            }
            if let Some(channels) = opts.channels.filter(|c| *c != 0) {
                e.int(StatusType::OUTPUT_CHANNELS, channels as i64);
            }
            if let Some(buffer) = opts.buffer.filter(|b| *b != -1) {
                e.int(StatusType::MAXDELAY, buffer as i64);
            }
            if let Some(low) = opts.low {
                e.float(StatusType::LOW_EDGE, low);
            }
            if let Some(high) = opts.high {
                e.float(StatusType::HIGH_EDGE, high);
            }
            if let Some(freq) = opts.freq {
                e.double(StatusType::RADIO_FREQUENCY, freq);
            }
            if let Some(gain) = opts.gain {
                e.float(StatusType::GAIN, gain);
                e.boolean(StatusType::AGC_ENABLE, false);
            } else if opts.agc {
                e.boolean(StatusType::AGC_ENABLE, true);
            }
            if let Some(enc) = opts.encoding {
                match enc {
                    Encoding::OpusVoip => {
                        e.int(StatusType::OPUS_APPLICATION, OPUS_APPLICATION_VOIP);
                        e.int(StatusType::OUTPUT_ENCODING, Encoding::Opus as i32 as i64);
                    }
                    Encoding::Opus => {
                        e.int(StatusType::OPUS_APPLICATION, OPUS_APPLICATION_AUDIO);
                        e.int(StatusType::OUTPUT_ENCODING, Encoding::Opus as i32 as i64);
                    }
                    Encoding::NoEncoding => {}
                    other => {
                        e.int(StatusType::OUTPUT_ENCODING, other as i32 as i64);
                    }
                }
            }
            if let Some(rf_gain) = opts.rf_gain {
                e.float(StatusType::RF_GAIN, rf_gain);
            }
            if let Some(rf_atten) = opts.rf_atten {
                e.float(StatusType::RF_ATTEN, rf_atten);
            }
            if let Some(dest) = &opts.dest {
                e.socket(StatusType::OUTPUT_DATA_DEST_SOCKET, dest);
            }
            if let Some(v) = opts.sweep_rate {
                e.double(StatusType::SWEEP_RATE, v);
            }
            if let Some(v) = opts.sweep_start {
                e.double(StatusType::SWEEP_START, v);
            }
            if let Some(v) = opts.sweep_duration {
                e.double(StatusType::SWEEP_DURATION, v);
            }
            if let Some(v) = opts.sweep_period {
                e.double(StatusType::SWEEP_PERIOD, v);
            }
        })
    };

    // C resends the command until it sees a reply carrying its tag.  Keep a
    // bounded version of that loop; the passive status group is also polled.
    let mut acknowledged = false;
    for _attempt in 0..3 {
        if let Err(e) = send(&client) {
            eprintln!("tune: {e}");
            exit(1);
        }
        let deadline = Instant::now() + Duration::from_millis(400);
        while Instant::now() < deadline {
            let _ = client.wait(Duration::from_millis(100));
            if client
                .channels
                .get(&ssrc)
                .is_some_and(|channel| channel.tag == tag)
            {
                acknowledged = true;
                break;
            }
        }
        if acknowledged {
            break;
        }
    }
    if !acknowledged && opts.verbose > 0 {
        eprintln!("tune: no tagged reply; printing the latest status");
    }
    if !opts.quiet {
        print_reply(&client, ssrc, &opts);
    }
}

fn print_reply(client: &ControlClient, ssrc: u32, opts: &Opts) {
    let Some(c) = client.channels.get(&ssrc) else {
        if let Some(freq) = opts.freq {
            println!("{:08x} tuned to {:.6} MHz", ssrc, freq / 1e6);
        } else {
            println!("{:08x} command sent", ssrc);
        }
        return;
    };

    println!("SSRC {ssrc}");
    if c.lifetime != 0 {
        println!("Lifetime {}", c.lifetime);
    }
    if !c.preset.is_empty() {
        println!("Preset {}", c.preset);
    }
    if c.output_samprate != 0 {
        println!("Sample rate {} Hz", c.output_samprate);
    }
    if c.output_channels != 0 {
        println!("Channels {}", c.output_channels);
    }
    if let Some(dest) = c.output_dest {
        println!("Destination socket: {dest}");
    }
    if matches!(c.output_encoding, Encoding::Opus | Encoding::OpusVoip) {
        let mode = if c.opus_application == OPUS_APPLICATION_VOIP as i32 {
            "voip"
        } else if c.opus_application == OPUS_APPLICATION_AUDIO as i32 {
            "audio"
        } else {
            "restricted lowdelay"
        };
        println!("Opus mode {mode}");
    } else if c.output_encoding != Encoding::NoEncoding {
        println!("Encoding {}", c.output_encoding.name());
    }
    if c.tune_freq.is_finite() && c.tune_freq != 0.0 {
        println!("Frequency {:.3} Hz", c.tune_freq);
    }
    println!("Channel AGC {}", if c.agc { "on" } else { "off" });
    if c.gain.is_finite() && c.gain > 0.0 {
        println!("Channel Gain {:.1} dB", voltage2dB(c.gain));
    }
    if client.frontend.rf_gain.is_finite() {
        println!("RF Gain {:.1} dB", client.frontend.rf_gain);
    }
    if client.frontend.rf_atten.is_finite() {
        println!("RF Atten {:.1} dB", client.frontend.rf_atten);
    }
    if c.filter_low != 0.0 || c.filter_high != 0.0 {
        println!("Passband {:.1} Hz to {:.1} Hz", c.filter_low, c.filter_high);
    }
    if c.maxdelay != 0 {
        println!("Buffers: {}", c.maxdelay);
    }
    if c.sweep_start != 0.0 {
        println!("Sweep start: {:.6} sec", c.sweep_start);
    }
    if c.sweep_period != 0.0 {
        println!("Sweep period {:.6} sec", c.sweep_period);
    }
    if c.sweep_rate != 0.0 {
        println!("Sweep rate {:.6} Hz/sec", c.sweep_rate);
    }
    if c.sweep_duration != 0.0 {
        println!("Sweep duration {:.6} sec", c.sweep_duration);
    }

    // Keep the original one-line summary as the final line.
    println!("{:08x} tuned to {:.6} MHz", ssrc, c.tune_freq / 1e6);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(items: &[&str]) -> Opts {
        parse_args(items.iter().map(|s| s.to_string())).unwrap()
    }

    #[test]
    fn frequency_arguments_use_c_heuristics() {
        // Bare numbers below 500 are MHz, below 100000 are kHz.
        assert_eq!(parse_freq("147"), Some(147_000_000.0));
        assert_eq!(parse_freq("7125"), Some(7_125_000.0));
        assert_eq!(parse_freq("14074000"), Some(14_074_000.0));
        // SI/frequency shorthand.
        assert_eq!(parse_freq("147m435"), Some(147_435_000.0));
        assert_eq!(parse_freq("29m7"), Some(29_700_000.0));
        // A radix (or suffix) suppresses the heuristic, exactly like C.
        assert_eq!(parse_freq("147.435"), Some(147.435));
        assert_eq!(parse_freq("14.074m"), Some(14.074e6));
        // parse_frequency ignores non-digits, so C also yields 0 here.
        assert_eq!(parse_freq("nope"), Some(0.0));
    }

    #[test]
    fn c_short_options_are_parsed() {
        let o = args(&[
            "-r",
            "radio.local",
            "-s",
            "0x1234",
            "-f",
            "14.074m",
            "-m",
            "usb",
            "-g",
            "12.5",
            "-G",
            "20",
            "-A",
            "6",
            "-L",
            "-3000",
            "-H",
            "3000",
            "-R",
            "48000",
            "-c",
            "2",
            "-e",
            "f32le",
            "-b",
            "4",
            "-t",
            "60",
            "-D",
            "239.1.2.3:5004",
            "-o",
            "10.0.0.2",
            "-w",
            "100",
            "-S",
            "1.5",
            "-d",
            "30",
            "-p",
            "60",
            "-a",
            "-q",
            "-v",
        ]);
        assert_eq!(o.status.as_deref(), Some("radio.local"));
        assert_eq!(o.ssrc, Some(0x1234));
        assert_eq!(o.freq, Some(14_074_000.0));
        assert_eq!(o.mode.as_deref(), Some("usb"));
        assert_eq!(o.gain, Some(12.5));
        assert_eq!(o.rf_gain, Some(20.0));
        assert_eq!(o.rf_atten, Some(6.0));
        assert_eq!(o.low, Some(-3000.0));
        assert_eq!(o.high, Some(3000.0));
        assert_eq!(o.samprate, Some(48_000));
        assert_eq!(o.channels, Some(2));
        assert_eq!(o.encoding, Some(Encoding::F32Le));
        assert_eq!(o.buffer, Some(4));
        assert_eq!(o.lifetime, Some(60));
        assert_eq!(o.dest, Some("239.1.2.3:5004".parse().unwrap()));
        assert_eq!(o.source.as_deref(), Some("10.0.0.2"));
        assert_eq!(o.sweep_rate, Some(100.0));
        assert_eq!(o.sweep_start, Some(1.5));
        assert_eq!(o.sweep_duration, Some(30.0));
        assert_eq!(o.sweep_period, Some(60.0));
        assert!(o.agc && o.quiet && o.verbose == 1);
    }

    #[test]
    fn long_options_and_numeric_c_add_section_fallback() {
        let o = args(&[
            "--radio",
            "r",
            "--ssrc",
            "4660",
            "--frequency",
            "7125",
            "--mode",
            "fm",
            "--low",
            "-5000",
            "--high",
            "5000",
            "--samprate",
            "24000",
            "--channels",
            "1",
            "--encoding",
            "opus-voip",
            "--rfgain",
            "10",
            "--rfatten",
            "3",
            "--lifetime",
            "0",
            "--sweep-rate",
            "50",
            "--dest",
            "239.0.0.9",
            "example.conf",
        ]);
        assert_eq!(o.ssrc, Some(4660));
        assert_eq!(o.freq, Some(7_125_000.0));
        assert_eq!(o.channels, Some(1));
        assert_eq!(o.encoding, Some(Encoding::OpusVoip));
        assert_eq!(o.config, Some(PathBuf::from("example.conf")));
        // Non-numeric -c remains the port's config-section spelling.
        let o = args(&["-c", "default", "-s", "1"]);
        assert_eq!(o.section.as_deref(), Some("default"));
    }

    #[test]
    fn reversed_passband_is_swapped_like_c() {
        let o = args(&["-L", "3000", "-H", "-3000"]);
        assert_eq!(o.low, Some(-3000.0));
        assert_eq!(o.high, Some(3000.0));
    }

    #[test]
    fn unknown_and_bad_encoding_are_explicit_errors() {
        assert!(parse_args(["--bogus".to_string()]).is_err());
        assert!(parse_args(["-e".to_string(), "nope".to_string()]).is_err());
        assert!(parse_args(["-s".to_string(), "not-a-number".to_string()]).is_err());
    }
}
