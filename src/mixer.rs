//! RTP audio mixing shared by `monitor` and its output backends.
//!
//! Every accepted session is converted to the configured output rate and
//! channel count with [`LinearResampler`] and summed, mirroring C `monitor`'s
//! PortAudio/pipe mixer.  The mixer itself is deliberately free of audio
//! hardware and timing dependencies so it can be unit-tested; the PortAudio
//! callback (or the monitor's wall-clock pacer for pipe/stdout) consumes the
//! frames it produces.
//!
//! For the PortAudio path the mixer writes each session's resampled output
//! into its own C-style ring (see [`crate::portaudio::SessionRings`]).  The
//! callback owns the global read clock; each session keeps a write cursor in
//! output frames.  RTP timestamp jumps move the write cursor, markers/restarts
//! put it back at `playout + Output_time`, and a queue outside C's 0..1.5 s
//! window is reset instead of accumulating unbounded latency.  A reset only
//! touches that session's ring, so it abandons that session's queued frames
//! without disturbing any other session.  The accounting is independent of
//! the audio device so tests can drive it with a manual clock.

use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::audio::LinearResampler;
use crate::netaudio::{AudioPacket, MAX_GAP_FRAMES};
use crate::portaudio::{OutputClock, SessionRing, SessionRings};

/// C `monitor.h`'s `BUFFERSIZE`, in interleaved output samples.  C compares a
/// queue depth in frames against `BUFFERSIZE/2`; keep the same number for the
/// early/trim counters.
const C_BUFFERSIZE: i64 = 1 << 18;

/// Per-session playout counters, matching the useful parts of C `sess_t`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PlayoutStats {
    /// Next write position in output frames, C `sp->wptr`.
    pub wptr: Option<u64>,
    /// Frames still to be played, C `qlen(sp)`.
    pub queue_frames: i64,
    /// `queue_frames - playout`: positive means the sender ran ahead of the
    /// callback clock, negative means it fell behind.
    pub drift_frames: i64,
    /// Number of `reset_playout()` calls (restart, marker, or bad queue).
    pub resets: u64,
    /// Queue observations above C `BUFFERSIZE/2`.
    pub earlies: u64,
    /// Queue observations below zero.
    pub lates: u64,
    /// Frames discarded by reset/trim/overrun handling.
    pub dropped_frames: u64,
    /// Silence frames inserted by reset/refill/timestamp-gap handling.
    pub inserted_frames: u64,
}

/// C `sess_t` write-pointer state for one input session, in output-rate
/// frames.  Pending audio itself stays in [`MixSession::pending`]; this
/// struct owns the clock-relative position and diagnostics.
#[derive(Debug, Clone)]
struct SessionPlayout {
    playout_frames: u64,
    wptr: Option<u64>,
    next_timestamp: Option<u32>,
    next_seq: Option<u16>,
    last_timestamp: Option<u32>,
    last_queue: i64,
    resets: u64,
    earlies: u64,
    lates: u64,
    dropped_frames: u64,
    inserted_frames: u64,
    consec_earlies: u32,
    consec_lates: u32,
    consec_out_of_order: u32,
}

impl SessionPlayout {
    fn new(playout_frames: usize) -> Self {
        Self {
            playout_frames: playout_frames as u64,
            wptr: None,
            next_timestamp: None,
            next_seq: None,
            last_timestamp: None,
            last_queue: 0,
            resets: 0,
            earlies: 0,
            lates: 0,
            dropped_frames: 0,
            inserted_frames: 0,
            consec_earlies: 0,
            consec_lates: 0,
            consec_out_of_order: 0,
        }
    }

    /// C `qlen(sp)`: write cursor minus the callback read position, including
    /// the part of the current callback buffer already consumed.
    fn queue_len(&self, clock: &dyn OutputClock) -> i64 {
        let Some(wptr) = self.wptr else {
            return 0;
        };
        let rptr = clock
            .frames_played()
            .saturating_add(clock.frames_in_callback());
        (wptr as i128 - rptr as i128).clamp(i64::MIN as i128, i64::MAX as i128) as i64
    }

    /// C `reset_playout()`: place the write cursor `playout` frames after the
    /// callback's current read position.  Returns `(rptr, new_wptr, dropped)`
    /// where `dropped` counts queued frames abandoned beyond the new cushion.
    /// The caller applies the new cursor to the session's own ring; no other
    /// session is touched.
    fn begin_reset(&mut self, clock: &dyn OutputClock) -> (u64, u64, usize) {
        let rptr = clock.frames_played();
        let old_q = self.queue_len(clock);
        let wptr = self.playout_frames.saturating_add(rptr);
        self.resets = self.resets.saturating_add(1);
        self.wptr = Some(wptr);
        self.inserted_frames = self.inserted_frames.saturating_add(self.playout_frames);
        self.consec_earlies = 0;
        self.consec_lates = 0;
        self.last_queue = self.queue_len(clock);
        let dropped = if old_q > self.playout_frames as i64 {
            (old_q - self.playout_frames as i64) as usize
        } else {
            0
        };
        (rptr, wptr, dropped)
    }

    fn stats(&self, clock: &dyn OutputClock) -> PlayoutStats {
        let queue_frames = self.queue_len(clock);
        PlayoutStats {
            wptr: self.wptr,
            queue_frames,
            drift_frames: queue_frames - self.playout_frames as i64,
            resets: self.resets,
            earlies: self.earlies,
            lates: self.lates,
            dropped_frames: self.dropped_frames,
            inserted_frames: self.inserted_frames,
        }
    }
}

/// Per-session state for the raw (stdout/exec/pipe/PortAudio) mixer.
struct MixSession {
    in_rate: u32,
    in_ch: u8,
    resampler: LinearResampler,
    /// Interleaved samples already converted to the output rate/channels.
    /// Used only by the legacy pipe/stdout/WAV path; the PortAudio path writes
    /// directly into [`Self::ring`].
    pending: VecDeque<f32>,
    last_seen: Instant,
    /// Legacy (no callback clock) timestamp tracking.
    last_timestamp: Option<u32>,
    playout: SessionPlayout,
    /// The session's own output ring on the PortAudio path.
    ring: Option<Arc<SessionRing>>,
}

impl MixSession {
    fn new(
        in_rate: u32,
        in_ch: u8,
        out_rate: u32,
        out_ch: usize,
        playout_frames: usize,
        ring: Option<Arc<SessionRing>>,
    ) -> Self {
        Self {
            in_rate,
            in_ch,
            resampler: LinearResampler::new(in_rate, out_rate, in_ch as usize, out_ch),
            pending: VecDeque::new(),
            last_seen: Instant::now(),
            last_timestamp: None,
            playout: SessionPlayout::new(playout_frames),
            ring,
        }
    }

    fn frames(&self, out_ch: usize) -> usize {
        self.pending.len() / out_ch
    }

    fn push_silence(&mut self, frames: usize, out_ch: usize) {
        self.pending
            .extend(std::iter::repeat(0.0).take(frames.saturating_mul(out_ch)));
    }
}

/// Resamples every accepted session to the configured output format and sums
/// them, mirroring C `monitor`'s PortAudio/pipe mixer.  The output is
/// interleaved f32 at `rate`/`channels`.
pub struct RawMixer {
    rate: u32,
    channels: usize,
    /// Minimum frames buffered before mixing, from C `-p/--playout`.  For the
    /// PortAudio path this is also the per-session cushion used by resets.
    playout_frames: usize,
    /// Sessions are keyed by `(input group << 32) | SSRC` when `monitor`
    /// mixes several multicast groups.  A single-group caller can keep using
    /// [`push`](Self::push), which keys by the bare SSRC.
    sessions: HashMap<u64, MixSession>,
    clock: Option<Arc<dyn OutputClock>>,
    rings: Option<Arc<SessionRings>>,
    gain: f32,
}

impl RawMixer {
    pub fn new(rate: u32, channels: u8) -> Self {
        Self {
            rate: rate.max(1),
            channels: channels.max(1) as usize,
            playout_frames: 0,
            sessions: HashMap::new(),
            clock: None,
            rings: None,
            gain: 1.0,
        }
    }

    pub fn set_playout_ms(&mut self, ms: f64) {
        self.playout_frames = if ms > 0.0 {
            (ms / 1000.0 * self.rate as f64).round() as usize
        } else {
            0
        };
    }

    /// Attach the PortAudio callback clock and its per-session rings.  Without
    /// them the mixer keeps the legacy wall/packet-paced pending queue used by
    /// pipe/stdout/WAV.
    pub fn set_playback(&mut self, clock: Arc<dyn OutputClock>, rings: Arc<SessionRings>) {
        self.clock = Some(clock);
        self.rings = Some(rings);
    }

    /// Global output gain applied on the PortAudio path before samples enter a
    /// session ring.  The legacy mixer path is scaled by `monitor` itself.
    pub fn set_gain(&mut self, gain: f32) {
        self.gain = gain;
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
        match (&self.clock, &self.rings) {
            (Some(clock), Some(_)) => self
                .sessions
                .values()
                .filter_map(|s| s.ring.as_ref())
                .map(|ring| ring.buffered_frames(clock.frames_played()))
                .min()
                .unwrap_or(0),
            _ => self
                .sessions
                .values()
                .map(|s| s.frames(self.channels))
                .min()
                .unwrap_or(0),
        }
    }

    pub fn session_count(&self) -> usize {
        self.sessions.len()
    }

    /// Per-session `wptr`/`qlen` diagnostics.  Before a packet arrives the
    /// session does not exist and returns `None`.
    pub fn session_playout(&self, ssrc: u32) -> Option<PlayoutStats> {
        self.session_playout_key(ssrc as u64)
    }

    /// Per-session diagnostics addressed by the same composite key passed to
    /// [`push_keyed`](Self::push_keyed).
    pub fn session_playout_key(&self, key: u64) -> Option<PlayoutStats> {
        self.sessions.get(&key).map(|s| self.stats_for(s))
    }

    /// All session diagnostics, sorted by key for stable status output.
    pub fn session_stats(&self) -> Vec<(u64, PlayoutStats)> {
        let mut stats: Vec<_> = self
            .sessions
            .iter()
            .map(|(&key, session)| (key, self.stats_for(session)))
            .collect();
        stats.sort_by_key(|(key, _)| *key);
        stats
    }

    fn stats_for(&self, session: &MixSession) -> PlayoutStats {
        match &self.clock {
            Some(clock) => session.playout.stats(clock.as_ref()),
            None => {
                let queue_frames = session.frames(self.channels) as i64;
                PlayoutStats {
                    wptr: None,
                    queue_frames,
                    drift_frames: queue_frames,
                    ..PlayoutStats::default()
                }
            }
        }
    }

    /// Convert one packet to the output format.  On the PortAudio path the
    /// resampled frames go straight into this SSRC's own ring and the return
    /// value is empty; the callback pulls and sums them.  On the legacy path
    /// this returns the frames every queued session can provide now.
    pub fn push(&mut self, pkt: &AudioPacket) -> Vec<f32> {
        self.push_keyed(pkt.ssrc as u64, pkt)
    }

    /// Convert one packet from a named input group.  `key` must uniquely
    /// identify the session; `monitor` uses `(group << 32) | ssrc` so two
    /// multicast groups carrying the same SSRC keep independent RTP and ring
    /// state.
    pub fn push_keyed(&mut self, key: u64, pkt: &AudioPacket) -> Vec<f32> {
        let out_rate = self.rate;
        let out_ch = self.channels;
        let in_rate = pkt.rate.max(1);
        let in_ch = pkt.channels.max(1);

        // Sender restarted with a different format: start clean so the old
        // rate's samples are not replayed at the new one.  Dropping the
        // session also deactivates only that session's ring.
        if self
            .sessions
            .get(&key)
            .is_some_and(|s| s.in_rate != in_rate || s.in_ch != in_ch)
        {
            self.remove_session(key);
        }
        let playout_frames = self.playout_frames;
        let clock = self.clock.clone();
        let rings = self.rings.clone();
        let gain = self.gain;
        let entry = self.sessions.entry(key).or_insert_with(|| {
            let ring = match (&clock, &rings) {
                (Some(_), Some(rings)) => Some(rings.join(key)),
                _ => None,
            };
            MixSession::new(in_rate, in_ch, out_rate, out_ch, playout_frames, ring)
        });
        entry.last_seen = Instant::now();

        let output_ring = entry.ring.clone();
        match (clock.as_deref(), output_ring.as_ref()) {
            (Some(clock), Some(ring)) => {
                clocked_packet(entry, pkt, clock, out_rate, out_ch, gain, ring)
            }
            _ => legacy_packet(entry, pkt, out_rate, out_ch),
        }

        if self.clock.is_some() && self.rings.is_some() {
            self.cleanup_sessions();
            Vec::new()
        } else {
            self.mix_available()
        }
    }

    fn remove_session(&mut self, key: u64) {
        self.sessions.remove(&key);
        if let Some(rings) = &self.rings {
            rings.leave(key);
        }
    }

    /// Forget sessions that have been quiet for a while.  This only marks the
    /// session's ring inactive; the callback keeps the allocation until the
    /// stream closes.
    fn cleanup_sessions(&mut self) {
        let now = Instant::now();
        let stale: Vec<u64> = self
            .sessions
            .iter()
            .filter(|(_, session)| now.duration_since(session.last_seen) >= Duration::from_secs(10))
            .map(|(&key, _)| key)
            .collect();
        for key in stale {
            self.remove_session(key);
        }
    }

    /// Pop the frames every queued session can provide and sum them.
    pub fn mix_available(&mut self) -> Vec<f32> {
        let out_ch = self.channels;
        let frames = self
            .sessions
            .values()
            .filter(|s| s.pending.len() >= out_ch)
            .map(|s| s.frames(out_ch))
            .min()
            .unwrap_or(0);
        let need = self.playout_frames.max(1);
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
        self.cleanup_sessions();
        mixed
    }
}

/// Legacy pending-queue path: no callback clock, so keep the old timestamp
/// reset, gap padding and 1.5 s bound unchanged.
fn legacy_packet(entry: &mut MixSession, pkt: &AudioPacket, out_rate: u32, out_ch: usize) {
    let in_rate = pkt.rate.max(1);
    let in_ch = pkt.channels.max(1);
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
        let frames = (pkt.gap_samples.min(MAX_GAP_FRAMES) as f64 * out_rate as f64 / in_rate as f64)
            .round() as usize;
        entry.push_silence(frames, out_ch);
    }
    for s in entry.resampler.process(&pkt.samples) {
        entry.pending.push_back(s);
    }
    // Bound latency if a session somehow runs far ahead of the others.
    // C resets a playout queue above 1.5 s; dropping the oldest samples
    // keeps the output clock from accumulating unbounded delay.
    let cap = 3 * out_rate as usize / 2;
    let max_samples = cap.max(1) * out_ch;
    while entry.pending.len() > max_samples {
        entry.pending.pop_front();
    }
}

/// PortAudio-clock path: C `monitor`'s per-session `wptr`/`qlen` correction.
fn clocked_packet(
    entry: &mut MixSession,
    pkt: &AudioPacket,
    clock: &dyn OutputClock,
    out_rate: u32,
    out_ch: usize,
    gain: f32,
    ring: &SessionRing,
) {
    let in_rate = pkt.rate.max(1);
    let in_ch = pkt.channels.max(1);
    let in_frames = pkt.samples.len() / in_ch as usize;

    let seq_diff = entry
        .playout
        .next_seq
        .map(|next| pkt.sequence.wrapping_sub(next) as i16)
        .unwrap_or(0);
    if seq_diff < 0 {
        entry.playout.consec_out_of_order = entry.playout.consec_out_of_order.saturating_add(1);
    } else {
        entry.playout.consec_out_of_order = 0;
    }
    let first_packet = entry.playout.next_timestamp.is_none();
    let restart =
        first_packet || pkt.marker || (seq_diff < 0 && entry.playout.consec_out_of_order >= 6);

    if restart {
        // First packet, marker, or a resynchronization: C sets
        // next_timestamp to this packet and calls reset_playout().
        entry.playout.next_timestamp = Some(pkt.timestamp);
        reset_session(entry, clock, ring);
    } else if seq_diff > 0 {
        // Give up on the missing packets and jump to the current timestamp.
        // C does not advance wptr for a plain sequence gap.
        entry.playout.next_timestamp = Some(pkt.timestamp);
    }

    entry.playout.next_seq = Some(pkt.sequence.wrapping_add(1));
    entry.playout.last_timestamp = Some(pkt.timestamp);

    // A timestamp discontinuity relative to the previous packet moves the
    // write cursor by the equivalent number of output frames.  Forward jumps
    // materialize silence; backward jumps leave the newer samples unread.
    if let Some(expected) = entry.playout.next_timestamp {
        let jump = pkt.timestamp.wrapping_sub(expected) as i32;
        if jump != 0 {
            let adjust = (jump as i64 * out_rate as i64) / in_rate as i64;
            if adjust != 0 {
                let wptr = entry.playout.wptr.unwrap_or_else(|| clock.frames_played());
                if adjust > 0 {
                    let frames = adjust as usize;
                    ring.write_silence_at(wptr, frames);
                    let new_wptr = wptr.wrapping_add(adjust as u64);
                    entry.playout.wptr = Some(new_wptr);
                    ring.set_wptr(new_wptr);
                    entry.playout.inserted_frames =
                        entry.playout.inserted_frames.saturating_add(frames as u64);
                } else {
                    let frames = (-adjust) as u64;
                    let new_wptr = wptr.saturating_sub(frames);
                    entry.playout.wptr = Some(new_wptr);
                    ring.set_wptr(new_wptr);
                    entry.playout.dropped_frames = entry
                        .playout
                        .dropped_frames
                        .saturating_add(frames.min(wptr));
                }
            }
        }
    }
    entry.playout.next_timestamp = Some(pkt.timestamp.wrapping_add(in_frames as u32));

    // Limit the queue before adding the current packet, exactly where C runs
    // its qlen() checks.  Underrun/late (q<0) and overrun/early (q>1.5 s)
    // both reset to a fresh playout cushion.
    let q = entry.playout.queue_len(clock);
    entry.playout.last_queue = q;
    let max_q = 3 * out_rate as i64 / 2;
    let mut reset = false;
    if q < 0 {
        entry.playout.lates = entry.playout.lates.saturating_add(1);
        entry.playout.consec_lates = entry.playout.consec_lates.saturating_add(1);
        entry.playout.consec_earlies = 0;
        reset = true;
    } else if q > max_q {
        entry.playout.earlies = entry.playout.earlies.saturating_add(1);
        entry.playout.consec_earlies = entry.playout.consec_earlies.saturating_add(1);
        entry.playout.consec_lates = 0;
        reset = true;
    } else if q > C_BUFFERSIZE / 2 {
        entry.playout.earlies = entry.playout.earlies.saturating_add(1);
        entry.playout.consec_earlies = entry.playout.consec_earlies.saturating_add(1);
        entry.playout.consec_lates = 0;
    } else {
        entry.playout.consec_lates = 0;
        entry.playout.consec_earlies = 0;
    }
    if !reset && (entry.playout.consec_lates > 6 || entry.playout.consec_earlies > 6) {
        reset = true;
    }
    if reset {
        reset_session(entry, clock, ring);
    }

    let mut output = entry.resampler.process(&pkt.samples);
    let output_frames = output.len() / out_ch;
    if output_frames > 0 {
        // The old S16 ring saturated on write.  Keep the same bound now that
        // samples stay f32, so a hot input or positive gain cannot overflow
        // the sound card's float format.
        for sample in &mut output {
            *sample = (*sample * gain).clamp(-1.0, 1.0);
        }
        let wptr = entry.playout.wptr.unwrap_or_else(|| clock.frames_played());
        let written = ring.write_at(wptr, &output);
        let new_wptr = wptr.wrapping_add(written as u64);
        entry.playout.wptr = Some(new_wptr);
        ring.set_wptr(new_wptr);
        if written < output_frames {
            entry.playout.dropped_frames = entry
                .playout
                .dropped_frames
                .saturating_add((output_frames - written) as u64);
        }
    }
}

/// C `reset_playout()`: move only this session's write cursor and make its
/// fresh cushion silent.  Other sessions' rings are untouched.
fn reset_session(entry: &mut MixSession, clock: &dyn OutputClock, ring: &SessionRing) {
    let (rptr, wptr, dropped) = entry.playout.begin_reset(clock);
    ring.reset_at(rptr, wptr, dropped);
    entry.playout.dropped_frames = entry.playout.dropped_frames.saturating_add(dropped as u64);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rtp::Encoding;
    use std::sync::atomic::{AtomicU64, Ordering};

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

    #[derive(Default)]
    struct ManualClock {
        frames: AtomicU64,
        partial: AtomicU64,
        quantum: AtomicU64,
    }

    impl ManualClock {
        fn set(&self, frames: u64, partial: u64, quantum: u64) {
            self.frames.store(frames, Ordering::Relaxed);
            self.partial.store(partial, Ordering::Relaxed);
            self.quantum.store(quantum, Ordering::Relaxed);
        }
    }

    impl OutputClock for ManualClock {
        fn frames_played(&self) -> u64 {
            self.frames.load(Ordering::Relaxed)
        }

        fn frames_in_callback(&self) -> u64 {
            self.partial.load(Ordering::Relaxed)
        }

        fn callback_quantum(&self) -> u64 {
            self.quantum.load(Ordering::Relaxed)
        }
    }

    fn clocked_mixer(playout_ms: f64) -> (RawMixer, Arc<ManualClock>, Arc<SessionRings>) {
        let clock = Arc::new(ManualClock::default());
        clock.set(0, 0, 960);
        let rings = SessionRings::new(2, 48_000);
        let mut m = RawMixer::new(48_000, 2);
        m.set_playout_ms(playout_ms);
        m.set_playback(clock.clone(), rings.clone());
        (m, clock, rings)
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
            m.sessions
                .insert(ssrc, MixSession::new(48_000, 2, 48_000, 2, 0, None));
            m.sessions.get_mut(&ssrc).unwrap().pending = VecDeque::from(vec![0.25f32; 16]);
        }
        let out = m.mix_available();
        assert_eq!(out.len(), 16);
        assert!(out.iter().all(|s| (*s - 0.5).abs() < 1e-6));
    }

    #[test]
    fn keyed_sessions_from_two_groups_sum_without_colliding() {
        let mut m = RawMixer::new(48_000, 2);
        let shared_ssrc = 0x2222u32;
        let first = shared_ssrc as u64;
        let second = (1u64 << 32) | shared_ssrc as u64;
        for (key, value) in [(first, 0.25f32), (second, 0.5f32)] {
            m.sessions
                .insert(key, MixSession::new(48_000, 2, 48_000, 2, 0, None));
            m.sessions.get_mut(&key).unwrap().pending = VecDeque::from(vec![value; 16]);
        }
        let out = m.mix_available();
        assert_eq!(out.len(), 16);
        // The same SSRC on two groups is two independent sessions and both
        // contribute to the mix.
        assert!(out.iter().all(|s| (*s - 0.75).abs() < 1e-6), "{out:?}");
        assert_eq!(m.session_count(), 2);
    }

    #[test]
    fn keyed_clocked_sessions_isolate_same_ssrc_across_groups() {
        let (mut m, clock, rings) = clocked_mixer(0.0);
        clock.set(0, 0, 960);
        let shared_ssrc = 0xCAFEu32;
        let first = shared_ssrc as u64;
        let second = (1u64 << 32) | shared_ssrc as u64;

        let mut a = raw_packet(shared_ssrc, 48_000, 2, 480, 0.25);
        a.timestamp = 0;
        a.sequence = 1;
        let mut b = raw_packet(shared_ssrc, 48_000, 2, 480, -0.5);
        b.timestamp = 0;
        b.sequence = 1;
        m.push_keyed(first, &a);
        m.push_keyed(second, &b);

        assert_eq!(m.session_count(), 2);
        assert_eq!(rings.active_sessions(), 2);
        assert_eq!(m.session_playout_key(first).unwrap().wptr, Some(480));
        assert_eq!(m.session_playout_key(second).unwrap().wptr, Some(480));
        // The bare-SSRC lookup remains group 0 for single-group callers.
        assert_eq!(m.session_playout(shared_ssrc).unwrap().wptr, Some(480));

        let ring_a = m.sessions[&first].ring.clone().unwrap();
        let ring_b = m.sessions[&second].ring.clone().unwrap();
        let mut out_a = vec![0.0f32; 480 * 2];
        let mut out_b = vec![0.0f32; 480 * 2];
        assert_eq!(ring_a.sum_into(0, 480, &mut out_a), 480);
        assert_eq!(ring_b.sum_into(0, 480, &mut out_b), 480);
        assert!(out_a.iter().all(|s| (*s - 0.25).abs() < 1e-6));
        assert!(out_b.iter().all(|s| (*s + 0.5).abs() < 1e-6));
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

    #[test]
    fn playout_timestamp_jump_advances_wptr_and_inserts_silence() {
        let (mut m, _clock, _rings) = clocked_mixer(0.0);
        let mut first = raw_packet(1, 48_000, 2, 480, 0.25);
        first.timestamp = 1_000;
        first.sequence = 10;
        m.push(&first);
        let after_first = m.session_playout(1).unwrap();
        // First packet resets wptr to the playout cushion (0 here).
        assert_eq!(after_first.wptr, Some(480));

        // Contiguous sequence, but the timestamp jumps forward by 240 input
        // frames.  C advances wptr by the same number of output frames and
        // the missing time becomes silence.
        let mut jumped = raw_packet(1, 48_000, 2, 480, -0.25);
        jumped.timestamp = 1_000 + 480 + 240;
        jumped.sequence = 11;
        m.push(&jumped);
        let stats = m.session_playout(1).unwrap();
        assert_eq!(stats.wptr, Some(480 + 240 + 480));
        assert_eq!(stats.inserted_frames, 240);
        assert_eq!(stats.resets, 1);
    }

    #[test]
    fn playout_marker_resets_to_playout_plus_callback_time() {
        let (mut m, clock, _rings) = clocked_mixer(100.0);
        clock.set(10_000, 0, 960);
        let mut first = raw_packet(1, 48_000, 2, 480, 0.25);
        first.timestamp = 1_000;
        m.push(&first);
        assert_eq!(
            m.session_playout(1).unwrap().wptr,
            Some(10_000 + 4_800 + 480)
        );

        clock.set(10_100, 0, 960);
        let mut marker = raw_packet(1, 48_000, 2, 480, -0.25);
        marker.timestamp = 99_999;
        marker.marker = true;
        m.push(&marker);
        let stats = m.session_playout(1).unwrap();
        assert_eq!(stats.resets, 2);
        assert_eq!(stats.wptr, Some(10_100 + 4_800 + 480));
        // Each reset inserted one 100 ms cushion.
        assert_eq!(stats.inserted_frames, 4_800 * 2);
    }

    #[test]
    fn playout_negative_jump_trims_newest_frames() {
        let clock = ManualClock::default();
        clock.set(0, 0, 960);
        let rings = SessionRings::new(2, 48_000);
        let ring = rings.join(1);
        let mut session = MixSession::new(48_000, 2, 48_000, 2, 0, Some(ring.clone()));
        let mut first = raw_packet(1, 48_000, 2, 480, 0.25);
        first.timestamp = 1_000;
        first.sequence = 1;
        clocked_packet(&mut session, &first, &clock, 48_000, 2, 1.0, &ring);

        let mut second = raw_packet(1, 48_000, 2, 480, 0.25);
        second.timestamp = 1_480;
        second.sequence = 2;
        clocked_packet(&mut session, &second, &clock, 48_000, 2, 1.0, &ring);
        assert_eq!(session.playout.wptr, Some(960));
        assert_eq!(ring.wptr(), 960);

        // The next packet overlaps by 240 input frames.  C moves wptr back,
        // so the overlapping (newest) frames are no longer queued.
        let mut overlap = raw_packet(1, 48_000, 2, 480, -0.25);
        overlap.timestamp = 1_960 - 240;
        overlap.sequence = 3;
        clocked_packet(&mut session, &overlap, &clock, 48_000, 2, 1.0, &ring);
        let stats = session.playout.stats(&clock);
        assert_eq!(stats.dropped_frames, 240);
        assert_eq!(stats.wptr, Some(960 - 240 + 480));
        assert_eq!(ring.wptr(), 960 - 240 + 480);
    }

    #[test]
    fn playout_queue_overrun_resets_and_refills() {
        let (mut m, clock, _rings) = clocked_mixer(0.0);
        clock.set(0, 0, 960);
        // Push more than 1.5 s without the callback advancing.
        let mut reset = false;
        for seq in 0..200u16 {
            let mut p = raw_packet(1, 48_000, 2, 480, 0.1);
            p.timestamp = seq as u32 * 480;
            p.sequence = seq;
            m.push(&p);
            let stats = m.session_playout(1).unwrap();
            assert!(stats.queue_frames <= 48_000 * 3 / 2 + 480);
            if stats.resets > 1 {
                reset = true;
            }
        }
        assert!(reset, "queue overrun did not reset the playout pointer");
        let stats = m.session_playout(1).unwrap();
        assert!(stats.earlies > 0);
        assert_eq!(stats.lates, 0);
        assert!(stats.dropped_frames > 0);
    }

    #[test]
    fn playout_late_session_refills_with_playout_silence() {
        let (mut m, clock, _rings) = clocked_mixer(100.0);
        clock.set(0, 0, 960);
        let mut first = raw_packet(1, 48_000, 2, 480, 0.25);
        first.timestamp = 0;
        first.sequence = 1;
        m.push(&first);
        assert_eq!(m.session_playout(1).unwrap().resets, 1);

        // The callback runs far ahead of the sender: qlen goes negative.
        clock.set(10_000, 0, 960);
        let mut late = raw_packet(1, 48_000, 2, 480, -0.25);
        late.timestamp = 480;
        late.sequence = 2;
        m.push(&late);
        let stats = m.session_playout(1).unwrap();
        assert_eq!(stats.resets, 2);
        assert!(stats.lates > 0);
        // Reset put wptr at playout + callback time, then the packet advanced.
        assert_eq!(stats.wptr, Some(10_000 + 4_800 + 480));
    }

    #[test]
    fn playout_consecutive_earlies_trigger_c_drift_reset() {
        // At 192 kHz C's BUFFERSIZE/2 threshold (131072 frames, 0.68 s) is
        // below the 1.5 s hard bound, so the seven-consecutive-early counter
        // is reachable.
        let clock = Arc::new(ManualClock::default());
        clock.set(0, 0, 480);
        let rings = SessionRings::new(2, 192_000);
        let mut m = RawMixer::new(192_000, 2);
        m.set_playout_ms(0.0);
        m.set_playback(clock, rings);
        for seq in 0..400u16 {
            let mut p = raw_packet(1, 192_000, 2, 480, 0.0);
            p.timestamp = seq as u32 * 480;
            p.sequence = seq;
            m.push(&p);
        }
        let stats = m.session_playout(1).unwrap();
        assert!(stats.resets >= 2, "consecutive earlies did not reset");
        assert!(stats.earlies >= 7);
        assert!(stats.wptr.unwrap() < 131_072, "reset kept a stale wptr");
    }

    #[test]
    fn playout_marker_reset_is_session_local() {
        let (mut m, clock, _rings) = clocked_mixer(0.0);
        clock.set(0, 0, 960);
        for seq in 0..2u16 {
            let mut a = raw_packet(0xAAAA, 48_000, 2, 480, 0.5);
            a.timestamp = seq as u32 * 480;
            a.sequence = seq;
            m.push(&a);
            let mut b = raw_packet(0xBBBB, 48_000, 2, 480, 0.25);
            b.timestamp = seq as u32 * 480;
            b.sequence = seq;
            m.push(&b);
        }
        assert_eq!(m.session_playout(0xAAAA).unwrap().wptr, Some(960));
        assert_eq!(m.session_playout(0xBBBB).unwrap().wptr, Some(960));

        // The callback has consumed the first 480 frames.  A marker on A must
        // abandon A's queued 480 frames and refill from its own ring only.
        clock.set(480, 0, 960);
        let mut marker = raw_packet(0xAAAA, 48_000, 2, 480, -0.5);
        marker.timestamp = 99_999;
        marker.sequence = 10;
        marker.marker = true;
        m.push(&marker);

        let a = m.session_playout(0xAAAA).unwrap();
        let b = m.session_playout(0xBBBB).unwrap();
        assert_eq!(a.resets, 2);
        assert_eq!(b.resets, 1);
        assert!(a.dropped_frames >= 480);
        assert_eq!(b.dropped_frames, 0);
        assert_eq!(a.wptr, Some(960));
        assert_eq!(b.wptr, Some(960));

        // The rings themselves show A's fresh marker audio and B's untouched
        // original audio for the same absolute frames.
        let ring_a = m.sessions[&0xAAAA].ring.clone().unwrap();
        let ring_b = m.sessions[&0xBBBB].ring.clone().unwrap();
        let mut out_a = vec![0.0f32; 480 * 2];
        let mut out_b = vec![0.0f32; 480 * 2];
        assert_eq!(ring_a.sum_into(480, 480, &mut out_a), 480);
        assert_eq!(ring_b.sum_into(480, 480, &mut out_b), 480);
        assert!(out_a.iter().all(|s| (*s + 0.5).abs() < 1e-6));
        assert!(out_b.iter().all(|s| (*s - 0.25).abs() < 1e-6));
    }

    #[test]
    fn playout_queue_len_subtracts_partial_callback_buffer() {
        let (mut m, clock, _rings) = clocked_mixer(0.0);
        clock.set(1_000, 0, 960);
        let mut first = raw_packet(1, 48_000, 2, 480, 0.25);
        first.timestamp = 0;
        first.sequence = 1;
        m.push(&first);
        let whole = m.session_playout(1).unwrap().queue_frames;
        assert_eq!(whole, 480);

        // C's qlen subtracts the frames elapsed inside the current callback.
        clock.set(1_000, 100, 960);
        let partial = m.session_playout(1).unwrap().queue_frames;
        assert_eq!(partial, 380);
        assert_eq!(m.session_playout(1).unwrap().drift_frames, 380);
    }
}
