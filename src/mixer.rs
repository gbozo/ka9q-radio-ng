//! RTP audio mixing shared by `monitor` and its output backends.
//!
//! Every accepted session is converted to the configured output rate and
//! channel count with [`LinearResampler`] and summed, mirroring C `monitor`'s
//! PortAudio/pipe mixer.  The mixer itself is deliberately free of audio
//! hardware and timing dependencies so it can be unit-tested; the PortAudio
//! callback (or the monitor's wall-clock pacer for pipe/stdout) consumes the
//! frames it produces.

use std::collections::{HashMap, VecDeque};
use std::time::{Duration, Instant};

use crate::audio::LinearResampler;
use crate::netaudio::{AudioPacket, MAX_GAP_FRAMES};

/// Per-session state for the raw (stdout/exec/pipe/PortAudio) mixer.
struct MixSession {
    in_rate: u32,
    in_ch: u8,
    resampler: LinearResampler,
    /// Interleaved samples already converted to the output rate/channels.
    pending: VecDeque<f32>,
    last_seen: Instant,
    /// Most recent RTP timestamp.  A backward jump means the sender restarted;
    /// discard the old queued audio rather than mixing two timelines.
    last_timestamp: Option<u32>,
}

/// Resamples every accepted session to the configured output format and sums
/// them, mirroring C `monitor`'s PortAudio/pipe mixer.  The output is
/// interleaved f32 at `rate`/`channels`.
pub struct RawMixer {
    rate: u32,
    channels: usize,
    /// Minimum frames buffered before mixing, from C `-p/--playout`.
    playout_frames: usize,
    sessions: HashMap<u32, MixSession>,
}

impl RawMixer {
    pub fn new(rate: u32, channels: u8) -> Self {
        Self {
            rate: rate.max(1),
            channels: channels.max(1) as usize,
            playout_frames: 0,
            sessions: HashMap::new(),
        }
    }

    pub fn set_playout_ms(&mut self, ms: f64) {
        self.playout_frames = if ms > 0.0 {
            (ms / 1000.0 * self.rate as f64).round() as usize * self.channels
        } else {
            0
        };
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }

    pub fn channels(&self) -> usize {
        self.channels
    }

    /// Frames buffered by the session with the least audio.  A PortAudio
    /// backend can report this next to its callback clock to show per-session
    /// playout health.
    pub fn buffered_frames(&self) -> usize {
        self.sessions
            .values()
            .map(|s| s.pending.len() / self.channels)
            .min()
            .unwrap_or(0)
    }

    pub fn session_count(&self) -> usize {
        self.sessions.len()
    }

    /// Convert one packet to the output format, add any lost-frame silence
    /// and return the frames that every queued session can provide now.
    pub fn push(&mut self, pkt: &AudioPacket) -> Vec<f32> {
        let out_rate = self.rate;
        let out_ch = self.channels;
        let in_rate = pkt.rate.max(1);
        let in_ch = pkt.channels.max(1);
        let entry = self.sessions.entry(pkt.ssrc).or_insert_with(|| MixSession {
            in_rate,
            in_ch,
            resampler: LinearResampler::new(in_rate, out_rate, in_ch as usize, out_ch),
            pending: VecDeque::new(),
            last_seen: Instant::now(),
            last_timestamp: None,
        });
        if entry.in_rate != in_rate || entry.in_ch != in_ch {
            // Sender restarted with a different format: start clean so the
            // old rate's samples are not replayed at the new one.
            *entry = MixSession {
                in_rate,
                in_ch,
                resampler: LinearResampler::new(in_rate, out_rate, in_ch as usize, out_ch),
                pending: VecDeque::new(),
                last_seen: Instant::now(),
                last_timestamp: None,
            };
        }
        entry.last_seen = Instant::now();
        if let Some(previous) = entry.last_timestamp {
            let delta = pkt.timestamp.wrapping_sub(previous) as i32;
            if delta < 0 {
                // C's restart/old-sequence path resets the playout pointer.
                entry.pending.clear();
                entry.resampler = LinearResampler::new(in_rate, out_rate, in_ch as usize, out_ch);
            }
        }
        entry.last_timestamp = Some(pkt.timestamp);
        if pkt.gap_samples > 0 {
            let frames = (pkt.gap_samples.min(MAX_GAP_FRAMES) as f64 * out_rate as f64
                / in_rate as f64)
                .round() as usize;
            entry
                .pending
                .extend(std::iter::repeat(0.0).take(frames * out_ch));
        }
        for s in entry.resampler.process(&pkt.samples) {
            entry.pending.push_back(s);
        }
        // Bound latency if a session somehow runs far ahead of the others.
        // C resets a playout queue above 1.5 s; dropping the oldest samples
        // keeps the output clock from accumulating unbounded delay.
        let cap = 3 * out_rate as usize / 2 * out_ch;
        while entry.pending.len() > cap {
            entry.pending.pop_front();
        }
        self.mix_available()
    }

    /// Pop the frames every queued session can provide and sum them.
    pub fn mix_available(&mut self) -> Vec<f32> {
        let out_ch = self.channels;
        let frames = self
            .sessions
            .values()
            .filter(|s| s.pending.len() >= out_ch)
            .map(|s| s.pending.len() / out_ch)
            .min()
            .unwrap_or(0);
        let need = (self.playout_frames / out_ch).max(1);
        if frames < need {
            return Vec::new();
        }
        let samples = frames * out_ch;
        let mut mixed = vec![0.0f32; samples];
        for session in self.sessions.values_mut() {
            let take = samples.min(session.pending.len());
            for (dst, src) in mixed.iter_mut().zip(session.pending.iter()).take(take) {
                *dst += *src;
            }
            session.pending.drain(..take);
            // A partial frame (should not happen) can never be played and
            // would otherwise pin the mix to zero frames forever.
            if session.pending.len() < out_ch {
                session.pending.clear();
            }
        }
        // Forget sessions that have been quiet for a while so a transient
        // stream cannot pin memory or the mix forever.
        let now = Instant::now();
        self.sessions
            .retain(|_, s| now.duration_since(s.last_seen) < Duration::from_secs(10));
        mixed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rtp::Encoding;

    fn raw_packet(ssrc: u32, rate: u32, channels: u8, frames: usize, value: f32) -> AudioPacket {
        AudioPacket {
            source: "127.0.0.1:5004".parse().unwrap(),
            ssrc,
            payload_type: 113,
            sequence: 1,
            timestamp: 0,
            marker: false,
            rate,
            channels,
            encoding: Encoding::S16Be,
            samples: vec![value; frames * channels as usize],
            payload_len: frames * channels as usize * 2,
            payload: Vec::new(),
            gap_samples: 0,
            marker_gap: 0,
        }
    }

    #[test]
    fn raw_mixer_resamples_and_converts_channels() {
        // 20 ms of 24 kHz mono into a 48 kHz stereo pipe: 960 output frames
        // and each mono sample duplicated into both channels.
        let mut m = RawMixer::new(48_000, 2);
        let out = m.push(&raw_packet(1, 24_000, 1, 480, 0.25));
        assert_eq!(out.len(), 960 * 2);
        assert!(out.iter().all(|s| (*s - 0.25).abs() < 1e-6));
        // 48 kHz stereo input passes through unchanged.
        let mut m = RawMixer::new(48_000, 2);
        let out = m.push(&raw_packet(1, 48_000, 2, 960, -0.5));
        assert_eq!(out.len(), 960 * 2);
        assert!(out.iter().all(|s| (*s + 0.5).abs() < 1e-6));
        // A mono pipe averages the two input channels.
        let mut m = RawMixer::new(24_000, 1);
        let out = m.push(&raw_packet(1, 48_000, 2, 960, 0.5));
        assert_eq!(out.len(), 480);
    }

    #[test]
    fn raw_mixer_resets_on_backward_timestamp() {
        let mut m = RawMixer::new(48_000, 2);
        m.set_playout_ms(100.0);
        let mut first = raw_packet(1, 48_000, 2, 960, 0.25);
        first.timestamp = 10_000;
        m.push(&first);
        let before = m.sessions[&1].pending.len();
        assert!(before > 0);
        let mut restarted = raw_packet(1, 48_000, 2, 960, -0.25);
        restarted.timestamp = 10;
        m.push(&restarted);
        // The old 20 ms queue is discarded; only the restarted packet's
        // resampled frames remain.
        assert_eq!(m.sessions[&1].pending.len(), before);
        assert_eq!(m.sessions[&1].last_timestamp, Some(10));
    }

    #[test]
    fn raw_mixer_sums_sessions() {
        let mut m = RawMixer::new(48_000, 2);
        for ssrc in [0x11, 0x22] {
            m.sessions.insert(
                ssrc,
                MixSession {
                    in_rate: 48_000,
                    in_ch: 2,
                    resampler: LinearResampler::new(48_000, 48_000, 2, 2),
                    pending: VecDeque::from(vec![0.25f32; 16]),
                    last_seen: Instant::now(),
                    last_timestamp: None,
                },
            );
        }
        let out = m.mix_available();
        assert_eq!(out.len(), 16);
        assert!(out.iter().all(|s| (*s - 0.5).abs() < 1e-6));
    }

    #[test]
    fn raw_mixer_pads_only_the_missing_frames() {
        let mut m = RawMixer::new(48_000, 1);
        let mut p = raw_packet(1, 24_000, 1, 480, 0.0);
        p.gap_samples = 240; // 10 ms at 24 kHz -> 480 frames at 48 kHz
        let out = m.push(&p);
        // 480 silence frames + 480 input frames resampled to 960 at 48 kHz.
        assert_eq!(out.len(), 480 + 960);
        assert!(out.iter().all(|s| *s == 0.0));
        // Bogus multi-second jumps are capped like the other tools.
        let mut m = RawMixer::new(48_000, 1);
        let mut p = raw_packet(1, 48_000, 1, 1, 0.0);
        p.gap_samples = u32::MAX;
        let out = m.push(&p);
        assert_eq!(out.len(), MAX_GAP_FRAMES as usize + 1);
    }

    #[test]
    fn raw_mixer_playout_holds_audio_until_the_cushion_fills() {
        let mut m = RawMixer::new(48_000, 2);
        m.set_playout_ms(40.0);
        // 20 ms of stereo audio is not enough for a 40 ms cushion.
        assert!(m.push(&raw_packet(1, 48_000, 2, 960, 0.25)).is_empty());
        assert_eq!(m.buffered_frames(), 960);
        // The next packet crosses the threshold and releases both.
        let out = m.push(&raw_packet(1, 48_000, 2, 960, 0.25));
        assert_eq!(out.len(), 1920 * 2);
        assert!(out.iter().all(|s| (*s - 0.25).abs() < 1e-6));
    }
}
