//! CW/Morse generator (`cwd.c`): reads messages from a FIFO and sends
//! 8 kHz mono S16BE RTP to a multicast group.

use std::ffi::CString;
use std::fs::OpenOptions;
use std::io::{BufRead, BufReader};
use std::net::SocketAddr;
use std::os::unix::ffi::OsStrExt;
use std::process::exit;
use std::time::{Duration, Instant};

use ka9q_radio::multicast::{parse_dest, UdpSender};
use ka9q_radio::rtp::{Encoding, PayloadMap, RtpSender};

const SAMPRATE: usize = 8_000;
const PCM_BUFSIZE: usize = (1500 - 100) / 2;

fn usage() {
    eprintln!(
        "cwd {}\n\
         usage: cwd [-v] [-I fifo_name] [-s ssrc] -R mcast_group\n\
                    [-S speed_wpm] [-P pitch_hz] [-L level_dB]",
        ka9q_radio::VERSION
    );
}

fn morse(c: char) -> Option<&'static str> {
    Some(match c.to_ascii_uppercase() {
        'A' => ".-",
        'B' => "-...",
        'C' => "-.-.",
        'D' => "-..",
        'E' => ".",
        'F' => "..-.",
        'G' => "--.",
        'H' => "....",
        'I' => "..",
        'J' => ".---",
        'K' => "-.-",
        'L' => ".-..",
        'M' => "--",
        'N' => "-.",
        'O' => "---",
        'P' => ".--.",
        'Q' => "--.-",
        'R' => ".-.",
        'S' => "...",
        'T' => "-",
        'U' => "..-",
        'V' => "...-",
        'W' => ".--",
        'X' => "-..-",
        'Y' => "-.--",
        'Z' => "--..",
        '0' => "-----",
        '1' => ".----",
        '2' => "..---",
        '3' => "...--",
        '4' => "....-",
        '5' => ".....",
        '6' => "-....",
        '7' => "--...",
        '8' => "---..",
        '9' => "----.",
        '.' => ".-.-.-",
        ',' => "--..--",
        '?' => "..--..",
        '\'' => ".----.",
        '!' => "-.-.--",
        '/' => "-..-.",
        '(' => "-.--.",
        ')' => "-.--.-",
        '&' => ".-...",
        ':' => "---...",
        ';' => "-.-.-.",
        '=' => "-...-",
        '+' => ".-.-.",
        '-' => "-....-",
        '_' => "..--.-",
        '"' => ".-..-.",
        '$' => "...-..-",
        '@' => ".--.-.",
        ' ' => " ",
        _ => return None,
    })
}

struct Keyer {
    dit: usize,
    amp: f32,
    phase: f64,
    increment: f64,
    env: f32,
    attack: f32,
}

impl Keyer {
    fn new(wpm: f64, pitch: f64, level_db: f64) -> Self {
        let dit = (SAMPRATE as f64 * 1.2 / wpm.max(0.1)).round() as usize;
        let amplitude = 10f32.powf(-level_db.abs() as f32 / 20.0);
        let tau = 0.005f64;
        let attack = (1.0 - (-1.0 / (SAMPRATE as f64 * tau)).exp()) as f32;
        Self {
            dit: dit.max(1),
            amp: amplitude,
            phase: 0.0,
            increment: pitch / SAMPRATE as f64,
            env: 0.0,
            attack,
        }
    }

    fn tone(&mut self, units: usize, out: &mut Vec<f32>) {
        for _ in 0..units * self.dit {
            self.env += self.attack * (1.0 - self.env);
            let s = self.amp * self.env * (std::f64::consts::TAU * self.phase).cos() as f32;
            out.push(s);
            self.phase = (self.phase + self.increment).fract();
        }
    }

    fn gap(&mut self, units: usize, out: &mut Vec<f32>) {
        out.extend(std::iter::repeat(0.0f32).take(units * self.dit));
        self.env = 0.0;
    }

    fn character(&mut self, c: char, out: &mut Vec<f32>) {
        let Some(code) = morse(c) else {
            return;
        };
        for e in code.chars() {
            match e {
                '.' => {
                    self.tone(1, out);
                    self.gap(1, out);
                }
                '-' => {
                    self.tone(3, out);
                    self.gap(1, out);
                }
                ' ' => self.gap(4, out),
                _ => {}
            }
        }
        // Three dits total between letters (the element ended with one).
        self.gap(2, out);
    }
}

fn main() {
    let mut input = "/run/cw/input".to_string();
    let mut target: Option<String> = None;
    let mut ssrc: u32 = 100;
    let mut wpm = 18.0f64;
    let mut pitch = 500.0f64;
    let mut level = -29.0f64;
    let mut iface: Option<String> = None;
    let mut verbose = false;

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
            "-v" | "--verbose" => verbose = true,
            "-I" | "--input" => input = need(),
            "-s" | "--ssrc" => ssrc = need().parse().unwrap_or(ssrc),
            "-R" | "--target" => target = Some(need()),
            "-S" | "--speed" => wpm = need().parse().unwrap_or(wpm),
            "-P" | "--pitch" => pitch = need().parse().unwrap_or(pitch),
            "-L" | "--level" => level = need().parse().unwrap_or(level),
            "--iface" => iface = Some(need()),
            _ => {
                usage();
                exit(2);
            }
        }
    }
    let Some(target) = target else {
        eprintln!("Must specify -R mcast_group");
        exit(2);
    };
    let dest: SocketAddr = parse_dest(&target, 5004).unwrap_or_else(|e| {
        eprintln!("cwd: {e}");
        exit(1);
    });
    let sender = UdpSender::new(dest, 1, true, iface.as_deref()).unwrap_or_else(|e| {
        eprintln!("cwd: {e}");
        exit(1);
    });

    // Create the FIFO if needed, then open it read/write so it never sees EOF
    // when no writer is attached (C holds a second write descriptor open).
    let cpath = CString::new(std::path::Path::new(&input).as_os_str().as_bytes()).unwrap();
    let rc = unsafe { libc::mkfifo(cpath.as_ptr(), 0o666) };
    if rc != 0 {
        let err = std::io::Error::last_os_error();
        if err.raw_os_error() != Some(libc::EEXIST) {
            eprintln!("cwd: cannot create FIFO {input}: {err}");
            exit(1);
        }
    }
    let fifo = OpenOptions::new()
        .read(true)
        .write(true)
        .open(&input)
        .unwrap_or_else(|e| {
            eprintln!("cwd: cannot open {input}: {e}");
            exit(1);
        });
    let reader = BufReader::new(fifo);

    let pt = PayloadMap::find_or_alloc_global(SAMPRATE as u32, 1, Encoding::S16Be).unwrap_or(122);
    let mut rtp = RtpSender::new(ssrc, pt);
    rtp.prime(0);
    let mut keyer = Keyer::new(wpm, pitch, level);
    if verbose {
        eprintln!(
            "cwd: {} wpm, {:.0} Hz, {:.1} dB, group {dest}, ssrc {ssrc}, fifo {input}",
            wpm, pitch, level
        );
    }

    let mut samples = Vec::new();
    let mut payload = Vec::new();
    let mut packet = Vec::new();
    let mut sent_frames = 0u64;
    let start = Instant::now();
    for line in reader.lines() {
        let Ok(line) = line else { break };
        samples.clear();
        for c in line.chars() {
            if c == '\r' || c == '\n' {
                continue;
            }
            keyer.character(c, &mut samples);
        }
        let mut off = 0;
        let mut marker = true;
        while off < samples.len() {
            let n = (samples.len() - off).min(PCM_BUFSIZE);
            payload.clear();
            for &s in &samples[off..off + n] {
                let v = (s * 32768.0).clamp(-32768.0, 32767.0) as i16;
                payload.extend_from_slice(&v.to_be_bytes());
            }
            rtp.packet(&payload, n as u32, marker, &mut packet);
            marker = false;
            if let Err(e) = sender.send(&packet) {
                eprintln!("cwd: send: {e}");
            }
            off += n;
            sent_frames += n as u64;
            let deadline =
                start + Duration::from_nanos(sent_frames * 1_000_000_000 / SAMPRATE as u64);
            let now = Instant::now();
            if deadline > now {
                std::thread::sleep(deadline - now);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn morse_table_and_keying_lengths() {
        assert_eq!(morse('a'), Some(".-"));
        assert_eq!(morse('S'), Some("..."));
        assert_eq!(morse('5'), Some("....."));
        assert_eq!(morse('\u{00e9}'), None);
        let mut k = Keyer::new(18.0, 500.0, -29.0);
        let mut out = Vec::new();
        k.character('e', &mut out);
        // One dit on, one off, plus two inter-letter dits.
        assert_eq!(out.len(), k.dit * 4);
        assert!(out[..k.dit].iter().any(|s| s.abs() > 0.0));
        assert!(out[k.dit..].iter().all(|s| *s == 0.0));
    }
}
