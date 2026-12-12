//! Live audio capture for `pcmsend` and `opussend`.
//!
//! The C tools always capture from PortAudio at 48 kHz.  This port keeps that
//! path when PortAudio and an input device are available: `PortAudioInput`
//! loads `libportaudio` at run time and uses the blocking `Pa_ReadStream`
//! API, so no build-time audio dependency is introduced.  If the library or
//! device cannot be opened, it falls back to an external capture process:
//!
//! * `arecord` (ALSA), or
//! * `parecord` (PulseAudio/PipeWire).
//!
//! Both are asked for raw little-endian f32 at the requested rate/channels.
//! The fallback is deliberately loud on stderr: a missing microphone or a
//! mistyped `-I` device must not look like a silent, empty transmission.

use std::io::Read;
use std::process::{Child, ChildStdout, Command, Stdio};

use crate::portaudio::PortAudioInput;
use crate::{Error, Result};

/// A live capture source at a fixed rate and channel count.
pub enum Capture {
    PortAudio(PortAudioInput),
    External(ExternalCapture),
}

impl Capture {
    /// Open PortAudio input, falling back to `arecord`/`parecord`.
    ///
    /// `device` uses the C tools' PortAudio convention: empty means the
    /// system default, a decimal integer is a device index and anything else
    /// is an exact device name.  External capture receives the same string
    /// (`-D` for arecord, `--device` for parecord); an explicit PortAudio
    /// index therefore only works on the PortAudio path.
    pub fn open(device: &str, rate: u32, channels: usize, frames_per_buffer: u32) -> Result<Self> {
        match PortAudioInput::open(device, rate, channels, frames_per_buffer) {
            Ok(input) => Ok(Capture::PortAudio(input)),
            Err(pa_err) => {
                eprintln!("capture: PortAudio input unavailable: {pa_err}");
                eprintln!("capture: trying arecord/parecord fallback");
                // A numeric -I is a PortAudio index, not an ALSA/Pulse name.
                // If PortAudio can still enumerate devices, translate the
                // index so the fallback uses the device the user selected.
                let mut ext_device = device.to_string();
                if let Ok(index) = device.trim().parse::<i32>() {
                    if let Ok((devices, _)) = crate::portaudio::list_input_devices() {
                        if let Some(info) = devices.iter().find(|d| d.index == index) {
                            ext_device = info.name.clone();
                            eprintln!(
                                "capture: translating PortAudio input index {index} to '{}'",
                                ext_device
                            );
                        } else {
                            eprintln!(
                                "capture: PortAudio input index {index} not found; external capture will use it literally"
                            );
                        }
                    }
                }
                ExternalCapture::spawn(&ext_device, rate, channels).map(Capture::External)
            }
        }
    }

    pub fn description(&self) -> String {
        match self {
            Capture::PortAudio(input) => {
                format!(
                    "PortAudio input {} ({} Hz, {} ch)",
                    input.device(),
                    input.rate(),
                    input.channels()
                )
            }
            Capture::External(ext) => ext.description(),
        }
    }

    pub fn read_f32(&mut self, frames: usize, out: &mut [f32]) -> Result<bool> {
        match self {
            Capture::PortAudio(input) => input.read_f32(frames, out),
            Capture::External(ext) => ext.read_f32(frames, out),
        }
    }
}

/// Raw f32 capture through an external program's standard output.
pub struct ExternalCapture {
    child: Child,
    stdout: ChildStdout,
    program: String,
    device: String,
    rate: u32,
    channels: usize,
    bytes: Vec<u8>,
}

impl ExternalCapture {
    fn spawn(device: &str, rate: u32, channels: usize) -> Result<Self> {
        let mut errors = Vec::new();
        for candidate in external_candidates(device, rate, channels) {
            match candidate.spawn() {
                Ok(mut child) => {
                    let Some(stdout) = child.stdout.take() else {
                        errors.push(format!("{}: no stdout pipe", candidate.program));
                        let _ = child.kill();
                        continue;
                    };
                    return Ok(Self {
                        child,
                        stdout,
                        program: candidate.program.to_string(),
                        device: device.to_string(),
                        rate,
                        channels: channels.max(1),
                        bytes: Vec::new(),
                    });
                }
                Err(e) => errors.push(format!("{}: {e}", candidate.program)),
            }
        }
        Err(Error::Unavailable(format!(
            "no live audio input: PortAudio failed and no arecord/parecord capture could start ({})",
            errors.join("; ")
        )))
    }

    fn description(&self) -> String {
        let device = if self.device.trim().is_empty() {
            "default".to_string()
        } else {
            self.device.clone()
        };
        format!(
            "{} input {device} ({} Hz, {} ch)",
            self.program, self.rate, self.channels
        )
    }

    fn read_f32(&mut self, frames: usize, out: &mut [f32]) -> Result<bool> {
        if frames == 0 {
            return Ok(true);
        }
        let samples = frames * self.channels;
        if out.len() < samples {
            return Err(Error::other(format!(
                "capture buffer {} < {samples} samples",
                out.len()
            )));
        }
        let bytes = samples * 4;
        self.bytes.resize(bytes, 0);
        match self.stdout.read_exact(&mut self.bytes) {
            Ok(()) => {
                for (dst, src) in out[..samples].iter_mut().zip(self.bytes.chunks_exact(4)) {
                    *dst = f32::from_le_bytes([src[0], src[1], src[2], src[3]]);
                }
                Ok(true)
            }
            Err(e) if e.kind() == std::io::ErrorKind::UnexpectedEof => Ok(false),
            Err(e) => Err(Error::Io(e)),
        }
    }
}

impl Drop for ExternalCapture {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

struct Candidate {
    program: &'static str,
    args: Vec<String>,
}

impl Candidate {
    fn spawn(&self) -> std::io::Result<Child> {
        Command::new(self.program)
            .args(&self.args)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
    }
}

fn external_candidates(device: &str, rate: u32, channels: usize) -> Vec<Candidate> {
    let channels = channels.max(1);
    let mut arecord = vec![
        "-q".to_string(),
        "-t".into(),
        "raw".into(),
        "-f".into(),
        "FLOAT_LE".into(),
        "-r".into(),
        rate.to_string(),
        "-c".into(),
        channels.to_string(),
    ];
    let mut parecord = vec![
        "--raw".into(),
        "--format=float32le".into(),
        format!("--rate={rate}"),
        format!("--channels={channels}"),
    ];
    let device = device.trim();
    if !device.is_empty() && device != "default" {
        arecord.push("-D".into());
        arecord.push(device.into());
        parecord.push(format!("--device={device}"));
    }
    vec![
        Candidate {
            program: "arecord",
            args: arecord,
        },
        Candidate {
            program: "parecord",
            args: parecord,
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn external_candidates_request_raw_float_and_device() {
        let candidates = external_candidates("hw:1,0", 48_000, 2);
        assert_eq!(candidates[0].program, "arecord");
        assert!(candidates[0]
            .args
            .windows(2)
            .any(|w| w == ["-f", "FLOAT_LE"]));
        assert!(candidates[0].args.windows(2).any(|w| w == ["-D", "hw:1,0"]));
        assert_eq!(candidates[1].program, "parecord");
        assert!(candidates[1]
            .args
            .contains(&"--format=float32le".to_string()));
        assert!(candidates[1].args.contains(&"--device=hw:1,0".to_string()));
    }

    #[test]
    fn default_device_is_omitted() {
        let candidates = external_candidates("", 48_000, 1);
        assert!(!candidates[0].args.iter().any(|a| a == "-D"));
        assert!(!candidates[1].args.iter().any(|a| a.starts_with("--device")));
    }
}
