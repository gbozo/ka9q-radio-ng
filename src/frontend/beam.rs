//! Two-input beam combiners.
//!
//! `hardware = beam` combines two IQ/WAV files sample-for-sample.  This is a
//! convenience for offline work and keeps the original Rust behaviour.
//!
//! `hardware = beam-live` opens two real front ends (two independent
//! [`Source`] instances), reads them in lock step and applies the configured
//! complex weights.
//!
//! # Relationship to C
//!
//! C's `filter.c` applies beam weights only in the complex-input/complex-output
//! path (`if(slave->beam)` around line 816) as
//!
//! ```text
//! alpha * X[k] + beta * conj(X[N-k])
//! ```
//!
//! with `alpha`/`beta` derived by `set_filter_weights()`.  For a stream whose
//! `I` and `Q` are two independent *real* antennas from one dual-channel
//! device (Fobos direct-sampling mode), that is exactly `a_weight * I +
//! b_weight * Q`; see the Fobos comment "select or combine them on a
//! per-channel basis by selecting output filter type BEAM".  C never opens
//! two separately-timed devices for beamforming.
//!
//! A constant complex weight in the frequency domain is the same linear
//! time-invariant gain as a constant complex weight in the time domain, so the
//! closest correct live equivalent is
//!
//! ```text
//! out[n] = alpha * a[n] + beta * b[n]
//! ```
//!
//! applied to two equal-rate complex baseband streams after per-input level
//! normalisation.  The weights are therefore shared by every channel; the
//! ordinary single-input filter applies C's per-channel `beam` weights
//! separately in its complex->complex path (`src/dsp/filter.rs`).
//!
//! Both beam sources also support fixed signed sample delays (`a-delay`,
//! `b-delay`) and an optional `coherence = auto` mode.  Auto mode estimates
//! the least-squares complex gain from B to A over each read block and slowly
//! removes it before the user weights are applied.  This compensates a
//! deterministic startup delay and slowly varying phase/amplitude differences
//! between the two chains.
//!
//! It does **not** create physical phase coherence.  Two free-running clocks
//! or local oscillators drift independently and a common phase reference is
//! still required; the software path cannot recover that information.  It can
//! only remove a fixed delay and track a slowly varying relative phase that is
//! still observable in the sampled data.

use std::collections::VecDeque;

use num_complex::Complex32;

use super::file::FileSource;
use super::{FrontendConfig, Source};
use crate::{Error, Result};

/// Largest accepted fixed sample delay, in samples.  Keeps the delay line
/// bounded; the live pair cannot buffer minutes of history by accident.
pub(crate) const MAX_BEAM_DELAY: i64 = 1 << 24;

/// Read-ahead granularity when a delayed input runs dry.  This bounds buffer
/// latency to a few milliseconds at normal SDR rates while amortising reads.
const READ_CHUNK: usize = 4096;

/// Below this per-sample power an input is treated as silent and the
/// automatic coherence tracker keeps its previous correction.
const MIN_COHERENCE_POWER: f32 = 1e-12;

/// Reject absurd least-squares gains instead of letting one noisy block
/// collapse the B input or blow it up.
const MIN_CORRECTION_GAIN: f32 = 1e-3;
const MAX_CORRECTION_GAIN: f32 = 1e3;

fn wrap_phase(p: f32) -> f32 {
    let two_pi = 2.0 * std::f32::consts::PI;
    p - two_pi * ((p + std::f32::consts::PI) / two_pi).floor()
}

/// Fixed signed delay for one input.
///
/// `delay > 0` inserts zeros before the first sample (the input is late);
/// `delay < 0` discards that many samples at startup (the input is early).
/// The queue is bounded by the configured delay plus one read chunk; nothing
/// grows per sample.
struct DelayedInput {
    source: Box<dyn Source>,
    raw: VecDeque<Complex32>,
    ready: VecDeque<Complex32>,
    scratch: Vec<Complex32>,
    zero_left: usize,
    skip_left: usize,
    eof: bool,
}

impl DelayedInput {
    fn new(source: Box<dyn Source>, delay: i64) -> Self {
        let (zero_left, skip_left) = if delay >= 0 {
            (delay as usize, 0)
        } else {
            (0, delay.unsigned_abs() as usize)
        };
        Self {
            source,
            raw: VecDeque::new(),
            ready: VecDeque::new(),
            scratch: Vec::new(),
            zero_left,
            skip_left,
            eof: false,
        }
    }

    fn read_more(&mut self, target: usize) -> Result<()> {
        if self.eof {
            return Ok(());
        }
        let want = target.max(READ_CHUNK);
        self.scratch.resize(want, Complex32::new(0.0, 0.0));
        let n = self.source.read(&mut self.scratch[..want])?;
        if n == 0 {
            self.eof = true;
        } else {
            self.raw.extend(self.scratch[..n].iter().copied());
        }
        Ok(())
    }

    /// Ensure `n` aligned samples are queued, or that the input has ended.
    fn fill(&mut self, n: usize) -> Result<()> {
        while self.ready.len() < n {
            if self.zero_left > 0 {
                let count = (n - self.ready.len()).min(self.zero_left);
                self.ready
                    .resize(self.ready.len() + count, Complex32::new(0.0, 0.0));
                self.zero_left -= count;
                continue;
            }
            if self.skip_left > 0 {
                if self.raw.is_empty() {
                    if self.eof {
                        break;
                    }
                    self.read_more(n - self.ready.len())?;
                    continue;
                }
                let drop = self.skip_left.min(self.raw.len());
                self.raw.drain(..drop);
                self.skip_left -= drop;
                continue;
            }
            if self.raw.is_empty() {
                if self.eof {
                    break;
                }
                self.read_more(n - self.ready.len())?;
                continue;
            }
            let count = (n - self.ready.len()).min(self.raw.len());
            for _ in 0..count {
                self.ready.push_back(self.raw.pop_front().unwrap());
            }
        }
        Ok(())
    }

    fn reset_alignment(&mut self) {
        self.raw.clear();
        self.ready.clear();
    }
}

/// Slow B-to-A complex correction estimated by block correlation.
///
/// The estimate is `sum(a * conj(b)) / sum(|b|^2)`, i.e. the least-squares
/// multiplier that makes B look like A.  Magnitude and phase are smoothed
/// separately so a 180-degree correction does not pass through zero gain.
struct CoherenceTracker {
    enabled: bool,
    tau: f32,
    min_coherence: f32,
    correction: Complex32,
    gain: f32,
    phase: f32,
    metric: f32,
}

impl CoherenceTracker {
    fn new(enabled: bool, tau: f32, min_coherence: f32) -> Self {
        Self {
            enabled,
            tau,
            min_coherence,
            correction: Complex32::new(1.0, 0.0),
            gain: 1.0,
            phase: 0.0,
            metric: f32::NAN,
        }
    }

    fn correction(&self) -> Complex32 {
        self.correction
    }

    fn metric(&self) -> Option<f32> {
        (self.enabled && self.metric.is_finite()).then_some(self.metric)
    }

    fn reset(&mut self) {
        self.correction = Complex32::new(1.0, 0.0);
        self.gain = 1.0;
        self.phase = 0.0;
        self.metric = f32::NAN;
    }

    fn observe(&mut self, sum_ab: Complex32, power_a: f32, power_b: f32, n: usize, fs: f64) {
        if !self.enabled || n == 0 {
            return;
        }
        let denom = (power_a * power_b).sqrt();
        let metric = if denom > 0.0 {
            (sum_ab.norm() / denom).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.metric = metric;

        // Silence, a dead input, or an uncorrelated block must never rotate or
        // rescale B; keep the last good correction and bypass this block.
        if power_a / n as f32 <= MIN_COHERENCE_POWER
            || power_b / n as f32 <= MIN_COHERENCE_POWER
            || metric < self.min_coherence
            || power_b <= 0.0
        {
            return;
        }
        let estimate = sum_ab / power_b;
        if !estimate.re.is_finite() || !estimate.im.is_finite() {
            return;
        }
        let est_gain = estimate
            .norm()
            .clamp(MIN_CORRECTION_GAIN, MAX_CORRECTION_GAIN);
        let est_phase = estimate.arg();
        let k = if self.tau <= 0.0 || !fs.is_finite() || fs <= 0.0 {
            1.0
        } else {
            (1.0 - (-(n as f32) / (self.tau * fs as f32)).exp()).clamp(0.0, 1.0)
        };
        self.gain += k * (est_gain - self.gain);
        self.phase = wrap_phase(self.phase + k * wrap_phase(est_phase - self.phase));
        self.correction =
            Complex32::new(self.gain * self.phase.cos(), self.gain * self.phase.sin());
    }
}

/// Offline two-file beam source (`hardware = beam`).
pub struct BeamSource {
    a: DelayedInput,
    b: DelayedInput,
    alpha: Complex32,
    beta: Complex32,
    samprate: f64,
    frequency: f64,
    tracker: CoherenceTracker,
}

impl BeamSource {
    pub fn open(cfg: &FrontendConfig) -> Result<Self> {
        let a_path = cfg
            .beam_a
            .clone()
            .ok_or_else(|| Error::config("beam source requires a = FILE"))?;
        let b_path = cfg
            .beam_b
            .clone()
            .ok_or_else(|| Error::config("beam source requires b = FILE"))?;
        let a = FileSource::open(a_path, cfg.samprate, cfg.frequency, cfg.loop_file)?;
        let b = FileSource::open(b_path, cfg.samprate, cfg.frequency, cfg.loop_file)?;
        let rate_a = a.sample_rate();
        let rate_b = b.sample_rate();
        if !rates_compatible(rate_a, rate_b) {
            return Err(Error::config(format!(
                "beam files have incompatible sample rates ({rate_a} Hz vs {rate_b} Hz)"
            )));
        }
        let frequency = a.frequency();
        if !frequencies_compatible(frequency, b.frequency()) {
            return Err(Error::config(
                "beam files report different centre frequencies",
            ));
        }
        Ok(Self {
            a: DelayedInput::new(Box::new(a), cfg.beam_a_delay),
            b: DelayedInput::new(Box::new(b), cfg.beam_b_delay),
            alpha: beam_weight(cfg.beam_a_amp, cfg.beam_a_phase),
            beta: beam_weight(cfg.beam_b_amp, cfg.beam_b_phase),
            samprate: rate_a,
            frequency,
            tracker: CoherenceTracker::new(
                cfg.beam_coherence,
                cfg.beam_coherence_time,
                cfg.beam_coherence_min,
            ),
        })
    }
}

impl Source for BeamSource {
    fn sample_rate(&self) -> f64 {
        self.samprate
    }
    fn frequency(&self) -> f64 {
        self.frequency
    }
    fn is_real(&self) -> bool {
        self.a.source.is_real()
            && self.b.source.is_real()
            && self.alpha.im.abs() < 1e-6
            && self.beta.im.abs() < 1e-6
            && !self.tracker.enabled
    }
    fn bits_per_sample(&self) -> u32 {
        16
    }
    fn description(&self) -> String {
        format!(
            "beam({} + {})",
            self.a.source.description(),
            self.b.source.description()
        )
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        if out.is_empty() {
            return Ok(0);
        }
        self.a.fill(out.len())?;
        self.b.fill(out.len())?;
        // Use the shorter stream so a truncated input cannot inject zeros
        // into the combined signal indefinitely.
        let n = self.a.ready.len().min(self.b.ready.len()).min(out.len());
        if n == 0 {
            return Ok(0);
        }
        let corr = self.tracker.correction();
        let mut sum_ab = Complex32::new(0.0, 0.0);
        let mut power_a = 0.0;
        let mut power_b = 0.0;
        for slot in out[..n].iter_mut() {
            let a = self.a.ready.pop_front().unwrap();
            let b = self.b.ready.pop_front().unwrap();
            *slot = self.alpha * a + self.beta * (b * corr);
            if self.tracker.enabled {
                sum_ab += a * b.conj();
                power_a += a.norm_sqr();
                power_b += b.norm_sqr();
            }
        }
        self.tracker
            .observe(sum_ab, power_a, power_b, n, self.samprate);
        Ok(n)
    }
    fn coherence(&self) -> Option<f32> {
        self.tracker.metric()
    }
    fn tune(&mut self, hz: f64) -> Result<f64> {
        self.a.source.tune(hz)?;
        self.b.source.tune(hz)?;
        self.frequency = hz;
        // A new LO has a new phase relationship; acquire it again rather than
        // applying the old correction to unrelated samples.
        self.tracker.reset();
        self.a.reset_alignment();
        self.b.reset_alignment();
        Ok(hz)
    }
    fn shutdown(&mut self) -> Result<()> {
        self.a.source.shutdown()?;
        self.b.source.shutdown()
    }
}

/// Live two-front-end beam source (`hardware = beam-live`).
///
/// Each input is parsed/opened from its own section (`[a]` and `[b]` by
/// default) and may use any supported `hardware =`.  Both inputs must report
/// the same actual sample rate and centre frequency; mismatches are rejected
/// rather than resampled or silently mixed.  Optional signed delays and the
/// `coherence = auto` tracker are described in the module documentation.
pub struct BeamLiveSource {
    a: DelayedInput,
    b: DelayedInput,
    cfg_a: FrontendConfig,
    cfg_b: FrontendConfig,
    alpha: Complex32,
    beta: Complex32,
    samprate: f64,
    frequency: f64,
    tracker: CoherenceTracker,
    failed: bool,
    last_gain: Option<f32>,
    last_atten: Option<f32>,
}

/// Beam settings that are independent of the two input front ends.
struct BeamOptions {
    alpha: Complex32,
    beta: Complex32,
    delay_a: i64,
    delay_b: i64,
    coherence: bool,
    coherence_time: f32,
    coherence_min: f32,
}

impl BeamOptions {
    #[cfg(test)]
    fn static_weights(alpha: Complex32, beta: Complex32) -> Self {
        Self {
            alpha,
            beta,
            delay_a: 0,
            delay_b: 0,
            coherence: false,
            coherence_time: 0.5,
            coherence_min: 0.15,
        }
    }
}

impl BeamLiveSource {
    pub fn open(cfg: &FrontendConfig) -> Result<Self> {
        let a_cfg = cfg
            .beam_live_a
            .as_deref()
            .ok_or_else(|| Error::config("beam-live source requires an [a] input section"))?;
        let b_cfg = cfg
            .beam_live_b
            .as_deref()
            .ok_or_else(|| Error::config("beam-live source requires a [b] input section"))?;
        let mut a = super::create_source(a_cfg)?;
        let b = match super::create_source(b_cfg) {
            Ok(b) => b,
            Err(e) => {
                let _ = a.shutdown();
                return Err(e);
            }
        };
        Self::from_sources_with(
            a,
            b,
            a_cfg.clone(),
            b_cfg.clone(),
            BeamOptions {
                alpha: beam_weight(cfg.beam_a_amp, cfg.beam_a_phase),
                beta: beam_weight(cfg.beam_b_amp, cfg.beam_b_phase),
                delay_a: cfg.beam_a_delay,
                delay_b: cfg.beam_b_delay,
                coherence: cfg.beam_coherence,
                coherence_time: cfg.beam_coherence_time,
                coherence_min: cfg.beam_coherence_min,
            },
        )
    }

    /// Validate and construct from already-open sources.  Kept separate so the
    /// rate/frequency/real checks are unit-testable without hardware.
    #[cfg(test)]
    fn from_sources(
        a: Box<dyn Source>,
        b: Box<dyn Source>,
        cfg_a: FrontendConfig,
        cfg_b: FrontendConfig,
        alpha: Complex32,
        beta: Complex32,
    ) -> Result<Self> {
        Self::from_sources_with(a, b, cfg_a, cfg_b, BeamOptions::static_weights(alpha, beta))
    }

    fn from_sources_with(
        mut a: Box<dyn Source>,
        mut b: Box<dyn Source>,
        cfg_a: FrontendConfig,
        cfg_b: FrontendConfig,
        opts: BeamOptions,
    ) -> Result<Self> {
        let rate_a = a.sample_rate();
        let rate_b = b.sample_rate();
        if !rates_compatible(rate_a, rate_b) {
            let _ = a.shutdown();
            let _ = b.shutdown();
            return Err(Error::config(format!(
                "beam-live inputs have incompatible sample rates ({rate_a} Hz vs {rate_b} Hz); \
                 no resampling is performed"
            )));
        }
        let freq_a = a.frequency();
        let freq_b = b.frequency();
        if !frequencies_compatible(freq_a, freq_b) {
            let _ = a.shutdown();
            let _ = b.shutdown();
            return Err(Error::config(format!(
                "beam-live inputs are tuned to different frequencies ({freq_a} Hz vs {freq_b} Hz)"
            )));
        }
        if a.is_real() != b.is_real() {
            let _ = a.shutdown();
            let _ = b.shutdown();
            return Err(Error::config(
                "beam-live inputs must both be real or both be complex",
            ));
        }
        Ok(Self {
            a: DelayedInput::new(a, opts.delay_a),
            b: DelayedInput::new(b, opts.delay_b),
            cfg_a,
            cfg_b,
            alpha: opts.alpha,
            beta: opts.beta,
            samprate: rate_a,
            frequency: freq_a,
            tracker: CoherenceTracker::new(opts.coherence, opts.coherence_time, opts.coherence_min),
            failed: false,
            last_gain: None,
            last_atten: None,
        })
    }

    /// Stop the beam permanently after an unrecoverable input error.  A read
    /// error means the two streams may no longer be sample-aligned, so retrying
    /// would silently mix unrelated data.
    fn fail<T>(&mut self, e: Error) -> Result<T> {
        self.failed = true;
        let _ = self.a.source.shutdown();
        let _ = self.b.source.shutdown();
        Err(e)
    }
}

fn rates_compatible(a: f64, b: f64) -> bool {
    a.is_finite()
        && b.is_finite()
        && a > 0.0
        && b > 0.0
        && (a - b).abs() <= 0.01f64.max(a.abs().max(b.abs()) * 1e-9)
}

fn frequencies_compatible(a: f64, b: f64) -> bool {
    a.is_finite() && b.is_finite() && ((a == 0.0 && b == 0.0) || (a - b).abs() <= 1.0)
}

/// Per-input digital level correction, matching the reader's `scale_AD()`.
///
/// A single front-end status cannot describe two different gain settings, so
/// the live beam normalises each input here and reports
/// [`Source::applies_configured_gain`] to keep the reader from applying a
/// second, shared correction on top.
fn input_scale(source: &dyn Source, cfg: &FrontendConfig) -> f32 {
    if source.applies_configured_gain() {
        return 1.0;
    }
    let gain = source.gain_db().or(cfg.gain).unwrap_or(f32::NAN);
    let atten = source
        .attenuation_db()
        .or(cfg.atten)
        .map(f32::abs)
        .unwrap_or(f32::NAN);
    let level_cal = cfg.gaincal.unwrap_or(f32::NAN);
    super::scale_ad(gain, atten, level_cal, source.is_real())
}

impl Source for BeamLiveSource {
    fn sample_rate(&self) -> f64 {
        self.samprate
    }
    fn frequency(&self) -> f64 {
        self.frequency
    }
    /// Two independently weighted real/complex inputs always produce a
    /// complex output, even when both inputs are real.
    fn is_real(&self) -> bool {
        false
    }
    fn bits_per_sample(&self) -> u32 {
        self.a
            .source
            .bits_per_sample()
            .min(self.b.source.bits_per_sample())
    }
    fn description(&self) -> String {
        format!(
            "beam-live({} + {})",
            self.a.source.description(),
            self.b.source.description()
        )
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        if out.is_empty() {
            return Ok(0);
        }
        if self.failed {
            return Err(Error::frontend("beam-live source previously failed"));
        }
        let need = out.len();
        if let Err(e) = self.a.fill(need) {
            return self.fail(Error::frontend(format!("beam-live input A: {e}")));
        }
        // Never keep reading the other side once this side has ended: the
        // combined stream must stop rather than emit unpaired samples.
        if self.a.eof && self.a.ready.is_empty() {
            return Ok(0);
        }
        if let Err(e) = self.b.fill(need) {
            return self.fail(Error::frontend(format!("beam-live input B: {e}")));
        }
        if self.b.eof && self.b.ready.is_empty() {
            return Ok(0);
        }
        let n = self.a.ready.len().min(self.b.ready.len()).min(need);
        if n == 0 {
            return Ok(0);
        }
        let scale_a = input_scale(self.a.source.as_ref(), &self.cfg_a);
        let scale_b = input_scale(self.b.source.as_ref(), &self.cfg_b);
        let corr = self.tracker.correction();
        let mut sum_ab = Complex32::new(0.0, 0.0);
        let mut power_a = 0.0;
        let mut power_b = 0.0;
        for slot in out[..n].iter_mut() {
            let a = self.a.ready.pop_front().unwrap() * scale_a;
            let b = self.b.ready.pop_front().unwrap() * scale_b;
            *slot = self.alpha * a + self.beta * (b * corr);
            if self.tracker.enabled {
                sum_ab += a * b.conj();
                power_a += a.norm_sqr();
                power_b += b.norm_sqr();
            }
        }
        self.tracker
            .observe(sum_ab, power_a, power_b, n, self.samprate);
        Ok(n)
    }
    fn coherence(&self) -> Option<f32> {
        self.tracker.metric()
    }
    fn tune(&mut self, hz: f64) -> Result<f64> {
        if self.failed {
            return Err(Error::frontend("beam-live source previously failed"));
        }
        let actual_a = match self.a.source.tune(hz) {
            Ok(v) => v,
            Err(e) => {
                return self.fail(Error::frontend(format!("beam-live input A tune: {e}")));
            }
        };
        let actual_b = match self.b.source.tune(actual_a) {
            Ok(v) => v,
            Err(e) => {
                return self.fail(Error::frontend(format!("beam-live input B tune: {e}")));
            }
        };
        if !frequencies_compatible(actual_a, actual_b) {
            return self.fail(Error::config(format!(
                "beam-live tune mismatch: A={actual_a} Hz, B={actual_b} Hz"
            )));
        }
        self.frequency = actual_a;
        // A new LO phase relationship invalidates the old estimate and any
        // samples buffered at the old tune.
        self.tracker.reset();
        self.a.reset_alignment();
        self.b.reset_alignment();
        Ok(actual_a)
    }
    fn set_calibration(&mut self, cal: f64) -> Result<()> {
        self.a.source.set_calibration(cal)?;
        self.b.source.set_calibration(cal)
    }
    fn set_ppm(&mut self, ppm: i32) -> Result<()> {
        self.a.source.set_ppm(ppm)?;
        self.b.source.set_ppm(ppm)
    }
    /// The live beam applies each input's own gain correction before
    /// combining; the shared reader must not add another.
    fn applies_configured_gain(&self) -> bool {
        true
    }
    fn set_agc(&mut self, on: bool) -> Result<()> {
        self.a.source.set_agc(on)?;
        self.b.source.set_agc(on)
    }
    fn set_direct_sampling(&mut self, mode: i32) -> Result<()> {
        self.a.source.set_direct_sampling(mode)?;
        self.b.source.set_direct_sampling(mode)
    }
    fn set_offset_tuning(&mut self, on: bool) -> Result<()> {
        self.a.source.set_offset_tuning(on)?;
        self.b.source.set_offset_tuning(on)
    }
    fn agc_enabled(&self) -> bool {
        self.a.source.agc_enabled() || self.b.source.agc_enabled()
    }
    fn set_gain(&mut self, db: f32) -> Result<f32> {
        let actual = self.a.source.set_gain(db)?;
        self.b.source.set_gain(db)?;
        self.last_gain = Some(actual);
        Ok(actual)
    }
    fn gain_db(&self) -> Option<f32> {
        self.a
            .source
            .gain_db()
            .or_else(|| self.b.source.gain_db())
            .or(self.last_gain)
    }
    fn attenuation_db(&self) -> Option<f32> {
        self.a
            .source
            .attenuation_db()
            .or_else(|| self.b.source.attenuation_db())
            .or(self.last_atten)
    }
    fn set_attenuation(&mut self, db: f32) -> Result<f32> {
        let actual = self.a.source.set_attenuation(db)?;
        self.b.source.set_attenuation(db)?;
        self.last_atten = Some(actual);
        Ok(actual)
    }
    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        self.a.source.set_bias_tee(on)?;
        self.b.source.set_bias_tee(on)
    }
    fn samples(&self) -> u64 {
        // The coherent stream can only contain as many pairs as the shorter
        // input has produced.
        self.a.source.samples().min(self.b.source.samples())
    }
    fn overranges(&self) -> u64 {
        self.a
            .source
            .overranges()
            .saturating_add(self.b.source.overranges())
    }
    fn shutdown(&mut self) -> Result<()> {
        let a = self.a.source.shutdown();
        let b = self.b.source.shutdown();
        a.and(b)
    }
}

fn beam_weight(amp: f32, phase_deg: f32) -> Complex32 {
    let phase = std::f32::consts::PI * phase_deg / 180.0;
    Complex32::new(phase.cos(), phase.sin()) * amp
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Dictionary;

    struct MockSource {
        data: Vec<Complex32>,
        pos: usize,
        rate: f64,
        freq: f64,
        real: bool,
        chunk: usize,
        error: Option<String>,
        applies_gain: bool,
    }

    impl MockSource {
        fn new(data: Vec<Complex32>, rate: f64, freq: f64) -> Self {
            Self {
                data,
                pos: 0,
                rate,
                freq,
                real: false,
                chunk: usize::MAX,
                error: None,
                applies_gain: true,
            }
        }
    }

    impl Source for MockSource {
        fn sample_rate(&self) -> f64 {
            self.rate
        }
        fn frequency(&self) -> f64 {
            self.freq
        }
        fn is_real(&self) -> bool {
            self.real
        }
        fn description(&self) -> String {
            "mock".into()
        }
        fn read(&mut self, buf: &mut [Complex32]) -> Result<usize> {
            if let Some(e) = &self.error {
                return Err(Error::frontend(e.clone()));
            }
            let remaining = self.data.len() - self.pos;
            let n = remaining.min(buf.len()).min(self.chunk);
            buf[..n].copy_from_slice(&self.data[self.pos..self.pos + n]);
            self.pos += n;
            Ok(n)
        }
        fn tune(&mut self, hz: f64) -> Result<f64> {
            self.freq = hz;
            Ok(hz)
        }
        fn applies_configured_gain(&self) -> bool {
            self.applies_gain
        }
    }

    fn live(
        a: Vec<Complex32>,
        b: Vec<Complex32>,
        alpha: Complex32,
        beta: Complex32,
    ) -> BeamLiveSource {
        live_with(a, b, BeamOptions::static_weights(alpha, beta))
    }

    fn live_with(a: Vec<Complex32>, b: Vec<Complex32>, opts: BeamOptions) -> BeamLiveSource {
        let rate = 2_400_000.0;
        let freq = 100_000_000.0;
        BeamLiveSource::from_sources_with(
            Box::new(MockSource::new(a, rate, freq)),
            Box::new(MockSource::new(b, rate, freq)),
            FrontendConfig::default(),
            FrontendConfig::default(),
            opts,
        )
        .unwrap()
    }

    #[test]
    fn weights_match_c_phase_convention() {
        let w = beam_weight(2.0, 180.0);
        assert!((w.re + 2.0).abs() < 1e-5);
        assert!(w.im.abs() < 1e-5);
        let w = beam_weight(1.0, 90.0);
        assert!(w.re.abs() < 1e-5);
        assert!((w.im - 1.0).abs() < 1e-5);
    }

    #[test]
    fn equal_rate_streams_combine_with_complex_weights() {
        let a = vec![
            Complex32::new(1.0, 0.0),
            Complex32::new(2.0, 0.0),
            Complex32::new(3.0, 0.0),
        ];
        let b = vec![
            Complex32::new(0.0, 1.0),
            Complex32::new(0.0, 2.0),
            Complex32::new(0.0, 3.0),
        ];
        // alpha = 1, beta = 1: a + b.
        let mut beam = live(
            a.clone(),
            b.clone(),
            Complex32::new(1.0, 0.0),
            Complex32::new(1.0, 0.0),
        );
        let mut out = vec![Complex32::new(0.0, 0.0); 3];
        assert_eq!(beam.read(&mut out).unwrap(), 3);
        for i in 0..3 {
            let expected = a[i] + b[i];
            assert!((out[i] - expected).norm() < 1e-6);
        }

        // alpha = i, beta = 0: a rotated by +90 degrees.
        let mut beam = live(
            a.clone(),
            b,
            Complex32::new(0.0, 1.0),
            Complex32::new(0.0, 0.0),
        );
        let mut out = vec![Complex32::new(0.0, 0.0); 3];
        assert_eq!(beam.read(&mut out).unwrap(), 3);
        assert!((out[0] - Complex32::new(0.0, 1.0)).norm() < 1e-6);
        assert!((out[2] - Complex32::new(0.0, 3.0)).norm() < 1e-6);
    }

    #[test]
    fn signed_sample_delays_align_before_weighting() {
        let a = vec![
            Complex32::new(1.0, 0.0),
            Complex32::new(2.0, 0.0),
            Complex32::new(3.0, 0.0),
            Complex32::new(4.0, 0.0),
        ];
        let b = vec![
            Complex32::new(10.0, 0.0),
            Complex32::new(20.0, 0.0),
            Complex32::new(30.0, 0.0),
            Complex32::new(40.0, 0.0),
        ];
        // A arrives two samples late: y[n] = a[n-2] + b[n].
        let mut opts =
            BeamOptions::static_weights(Complex32::new(1.0, 0.0), Complex32::new(1.0, 0.0));
        opts.delay_a = 2;
        let mut beam = live_with(a.clone(), b.clone(), opts);
        let mut out = vec![Complex32::new(0.0, 0.0); 4];
        assert_eq!(beam.read(&mut out).unwrap(), 4);
        assert!((out[0] - b[0]).norm() < 1e-6);
        assert!((out[1] - b[1]).norm() < 1e-6);
        assert!((out[2] - (a[0] + b[2])).norm() < 1e-6);
        assert!((out[3] - (a[1] + b[3])).norm() < 1e-6);

        // B arrives two samples early: y[n] = a[n] + b[n+2], and the stream
        // ends when B runs out rather than padding zeros.
        let mut opts =
            BeamOptions::static_weights(Complex32::new(1.0, 0.0), Complex32::new(1.0, 0.0));
        opts.delay_b = -2;
        let mut beam = live_with(a.clone(), b.clone(), opts);
        let mut out = vec![Complex32::new(0.0, 0.0); 4];
        assert_eq!(beam.read(&mut out).unwrap(), 2);
        assert!((out[0] - (a[0] + b[2])).norm() < 1e-6);
        assert!((out[1] - (a[1] + b[3])).norm() < 1e-6);
        assert_eq!(beam.read(&mut out).unwrap(), 0);
    }

    #[test]
    fn coherence_recovers_complex_b_to_a_gain() {
        let a_val = Complex32::new(0.7, -0.2);
        let b_mult = Complex32::from_polar(0.5, 1.1);
        let a = vec![a_val; 128];
        let b = vec![a_val * b_mult; 128];
        let mut opts =
            BeamOptions::static_weights(Complex32::new(1.0, 0.0), Complex32::new(1.0, 0.0));
        opts.coherence = true;
        opts.coherence_time = 0.0; // acquire on the first block
        opts.coherence_min = 0.1;
        let mut beam = live_with(a.clone(), b.clone(), opts);
        let mut out = vec![Complex32::new(0.0, 0.0); 64];
        // First block is combined with the initial (identity) correction but
        // estimates the real one.
        assert_eq!(beam.read(&mut out).unwrap(), 64);
        // Second block must be phase/amplitude aligned, so B adds coherently.
        assert_eq!(beam.read(&mut out).unwrap(), 64);
        for z in &out {
            assert!((*z - a_val * 2.0).norm() < 1e-4, "{z} vs {}", a_val * 2.0);
        }
        let coh = beam.coherence().expect("coherence should be reported");
        assert!((coh - 1.0).abs() < 1e-4, "coherence {coh}");

        // A reset (as on retune) returns to the identity correction.
        beam.tune(100e6).unwrap();
        assert_eq!(beam.tracker.correction, Complex32::new(1.0, 0.0));
        assert!(beam.tracker.metric.is_nan());
    }

    #[test]
    fn low_signal_and_uncorrelated_blocks_bypass_automatic_correction() {
        // A correlated pair followed by silence and then an orthogonal pair.
        let mut a = vec![Complex32::new(1.0, 0.0); 32];
        let mut b = vec![Complex32::from_polar(1.0, 0.8); 32];
        a.extend(std::iter::repeat(Complex32::new(0.0, 0.0)).take(32));
        b.extend(std::iter::repeat(Complex32::new(0.0, 0.0)).take(32));
        a.extend(std::iter::repeat(Complex32::new(1.0, 0.0)).take(32));
        b.extend((0..32).map(|i| {
            if i % 2 == 0 {
                Complex32::new(1.0, 0.0)
            } else {
                Complex32::new(-1.0, 0.0)
            }
        }));
        let mut opts =
            BeamOptions::static_weights(Complex32::new(1.0, 0.0), Complex32::new(1.0, 0.0));
        opts.coherence = true;
        opts.coherence_time = 0.0;
        opts.coherence_min = 0.15;
        let min_coherence = opts.coherence_min;
        let mut beam = live_with(a, b, opts);
        let mut out = vec![Complex32::new(0.0, 0.0); 32];

        assert_eq!(beam.read(&mut out).unwrap(), 32);
        let acquired = beam.tracker.correction;
        assert!((acquired.norm() - 1.0).abs() < 1e-4);
        assert!((acquired.arg() + 0.8).abs() < 1e-4, "{}", acquired.arg());

        // Silence: no update, metric reports zero.
        assert_eq!(beam.read(&mut out).unwrap(), 32);
        assert_eq!(beam.tracker.correction, acquired);
        assert_eq!(beam.coherence(), Some(0.0));

        // Uncorrelated: also no update.
        assert_eq!(beam.read(&mut out).unwrap(), 32);
        assert_eq!(beam.tracker.correction, acquired);
        assert!(beam.coherence().unwrap() < min_coherence);
    }

    #[test]
    fn coherence_smoothing_uses_the_configured_time_constant() {
        let fs = 2_400_000.0;
        let n = 2400;
        let a = Complex32::new(2.0, 0.0);
        let b = Complex32::from_polar(1.0, 0.5);
        let mut tracker = CoherenceTracker::new(true, 1.0, 0.0);
        let sum_ab = a * b.conj() * n as f32;
        let power_a = a.norm_sqr() * n as f32;
        let power_b = b.norm_sqr() * n as f32;

        tracker.observe(sum_ab, power_a, power_b, n, fs);
        let k = 1.0 - (-(n as f32) / fs as f32).exp();
        assert!((tracker.metric - 1.0).abs() < 1e-5);
        // One block moves only a small fraction of the way to the estimate.
        assert!((tracker.gain - (1.0 + k)).abs() < 1e-5);
        assert!((tracker.phase + k * 0.5).abs() < 1e-5);

        // Many time constants converge without overshoot.
        for _ in 0..10_000 {
            tracker.observe(sum_ab, power_a, power_b, n, fs);
        }
        assert!((tracker.gain - 2.0).abs() < 2e-3, "{}", tracker.gain);
        assert!((tracker.phase + 0.5).abs() < 2e-3, "{}", tracker.phase);
    }

    #[test]
    fn offline_file_beam_applies_signed_delay() {
        use std::io::Write;

        fn write_iq(name: &str, samples: &[(i16, i16)]) -> std::path::PathBuf {
            let path =
                std::env::temp_dir().join(format!("ka9q-beam-{}-{name}.raw", std::process::id()));
            let mut f = std::fs::File::create(&path).unwrap();
            for (i, q) in samples {
                f.write_all(&i.to_le_bytes()).unwrap();
                f.write_all(&q.to_le_bytes()).unwrap();
            }
            path
        }

        let a_path = write_iq("a", &[(1000, 0), (2000, 0), (3000, 0), (4000, 0)]);
        let b_path = write_iq("b", &[(1000, 0), (2000, 0), (3000, 0), (4000, 0)]);
        let mut cfg = FrontendConfig::default();
        cfg.hardware = "beam".into();
        cfg.beam_a = Some(a_path.clone());
        cfg.beam_b = Some(b_path.clone());
        cfg.samprate = 2_400_000.0;
        cfg.frequency = 100e6;
        cfg.loop_file = false;
        cfg.beam_a_delay = 2;
        // alpha = beta = 1.
        let mut beam = BeamSource::open(&cfg).unwrap();
        let mut out = vec![Complex32::new(0.0, 0.0); 4];
        assert_eq!(beam.read(&mut out).unwrap(), 4);
        let a0 = 1000.0 / 32768.0;
        let a1 = 2000.0 / 32768.0;
        let b0 = 1000.0 / 32768.0;
        let b1 = 2000.0 / 32768.0;
        let b2 = 3000.0 / 32768.0;
        let b3 = 4000.0 / 32768.0;
        assert!((out[0].re - b0).abs() < 1e-6);
        assert!((out[1].re - b1).abs() < 1e-6);
        assert!((out[2].re - (a0 + b2)).abs() < 1e-6);
        assert!((out[3].re - (a1 + b3)).abs() < 1e-6);
        let _ = std::fs::remove_file(a_path);
        let _ = std::fs::remove_file(b_path);
    }

    #[test]
    fn partial_reads_stay_sample_aligned() {
        let a: Vec<_> = (0..6).map(|i| Complex32::new(i as f32, 0.0)).collect();
        let b: Vec<_> = (0..6).map(|i| Complex32::new(0.0, i as f32)).collect();
        let mut sa = MockSource::new(a.clone(), 2_400_000.0, 100e6);
        sa.chunk = 2;
        let mut sb = MockSource::new(b.clone(), 2_400_000.0, 100e6);
        sb.chunk = 3;
        let mut beam = BeamLiveSource::from_sources(
            Box::new(sa),
            Box::new(sb),
            FrontendConfig::default(),
            FrontendConfig::default(),
            Complex32::new(1.0, 0.0),
            Complex32::new(1.0, 0.0),
        )
        .unwrap();
        let mut out = vec![Complex32::new(0.0, 0.0); 4];
        let mut got = Vec::new();
        loop {
            let n = beam.read(&mut out).unwrap();
            if n == 0 {
                break;
            }
            got.extend_from_slice(&out[..n]);
        }
        assert_eq!(got.len(), 6);
        for (i, z) in got.iter().enumerate() {
            assert!((z - (a[i] + b[i])).norm() < 1e-6);
        }
    }

    #[test]
    fn per_input_gain_is_normalised_before_weighting() {
        let a = vec![Complex32::new(1.0, 0.0); 2];
        let b = vec![Complex32::new(1.0, 0.0); 2];
        let mut sa = MockSource::new(a, 2_400_000.0, 100e6);
        sa.applies_gain = false;
        let mut sb = MockSource::new(b, 2_400_000.0, 100e6);
        sb.applies_gain = false;
        let mut cfg_a = FrontendConfig::default();
        cfg_a.gain = Some(20.0); // scale = 0.1
        let cfg_b = FrontendConfig::default(); // scale = 1
        let mut beam = BeamLiveSource::from_sources(
            Box::new(sa),
            Box::new(sb),
            cfg_a,
            cfg_b,
            Complex32::new(1.0, 0.0),
            Complex32::new(1.0, 0.0),
        )
        .unwrap();
        let mut out = [Complex32::new(0.0, 0.0); 1];
        assert_eq!(beam.read(&mut out).unwrap(), 1);
        assert!((out[0].re - 1.1).abs() < 1e-6);
        assert!(beam.applies_configured_gain());
    }

    #[test]
    fn one_input_eof_stops_the_combined_stream() {
        let mut beam = live(
            Vec::new(),
            vec![Complex32::new(1.0, 0.0); 4],
            Complex32::new(1.0, 0.0),
            Complex32::new(1.0, 0.0),
        );
        let mut out = [Complex32::new(0.0, 0.0); 2];
        assert_eq!(beam.read(&mut out).unwrap(), 0);
    }

    #[test]
    fn input_error_is_bounded_and_not_retried() {
        let mut sa = MockSource::new(Vec::new(), 2_400_000.0, 100e6);
        sa.error = Some("usb gone".into());
        let mut beam = BeamLiveSource::from_sources(
            Box::new(sa),
            Box::new(MockSource::new(Vec::new(), 2_400_000.0, 100e6)),
            FrontendConfig::default(),
            FrontendConfig::default(),
            Complex32::new(1.0, 0.0),
            Complex32::new(1.0, 0.0),
        )
        .unwrap();
        let mut out = [Complex32::new(0.0, 0.0); 2];
        let first = beam.read(&mut out).unwrap_err().to_string();
        assert!(first.contains("input A"), "{first}");
        // The stream is marked failed instead of mixing unaligned data.
        assert!(beam.read(&mut out).is_err());
    }

    fn open_error(a: Box<dyn Source>, b: Box<dyn Source>) -> String {
        match BeamLiveSource::from_sources(
            a,
            b,
            FrontendConfig::default(),
            FrontendConfig::default(),
            Complex32::new(1.0, 0.0),
            Complex32::new(1.0, 0.0),
        ) {
            Ok(_) => panic!("expected the live beam to reject its inputs"),
            Err(e) => e.to_string(),
        }
    }

    #[test]
    fn incompatible_sample_rates_are_rejected() {
        let a = Box::new(MockSource::new(Vec::new(), 2_400_000.0, 100e6));
        let b = Box::new(MockSource::new(Vec::new(), 4_800_000.0, 100e6));
        let err = open_error(a, b);
        assert!(err.contains("incompatible sample rates"), "{err}");
    }

    #[test]
    fn different_tuning_is_rejected() {
        let a = Box::new(MockSource::new(Vec::new(), 2_400_000.0, 100e6));
        let b = Box::new(MockSource::new(Vec::new(), 2_400_000.0, 100.001e6));
        let err = open_error(a, b);
        assert!(err.contains("different frequencies"), "{err}");
    }

    #[test]
    fn mixed_real_and_complex_inputs_are_rejected() {
        let mut sa = MockSource::new(Vec::new(), 2_400_000.0, 100e6);
        sa.real = true;
        let b = Box::new(MockSource::new(Vec::new(), 2_400_000.0, 100e6));
        let err = open_error(Box::new(sa), b);
        assert!(err.contains("both be real or both be complex"), "{err}");
    }

    #[test]
    fn beam_live_config_parses_per_input_sections_and_weights() {
        let d = Dictionary::parse(
            "[global]\n\
             hardware = beam-live\n\
             samprate = 2400000\n\
             frequency = 100m\n\
             [beam-live]\n\
             a-section = rx-a\n\
             b-section = rx-b\n\
             a-amp = 2\n\
             a-phase = 90\n\
             b-amp = 0.5\n\
             b-phase = 180\n\
             a-delay = -3\n\
             b-delay = 5\n\
             coherence = auto\n\
             coherence-time = 2.5\n\
             coherence-min = 0.3\n\
             [rx-a]\n\
             hardware = sig_gen\n\
             device = antenna-A\n\
             serial = A001\n\
             args = remote=tcp://127.0.0.1\n\
             gain = 12\n\
             converter = 1000000\n\
             [rx-b]\n\
             hardware = sig_gen\n\
             device = antenna-B\n\
             serial = B002\n\
             gain = 18\n\
             converter = 2000000\n",
        )
        .unwrap();
        let cfg = FrontendConfig::from_dictionary(&d).unwrap();
        assert_eq!(cfg.hardware, "beam-live");
        assert_eq!(cfg.beam_live_a_section.as_deref(), Some("rx-a"));
        assert_eq!(cfg.beam_live_b_section.as_deref(), Some("rx-b"));
        assert_eq!(cfg.beam_a_amp, 2.0);
        assert_eq!(cfg.beam_a_phase, 90.0);
        assert_eq!(cfg.beam_b_amp, 0.5);
        assert_eq!(cfg.beam_b_phase, 180.0);
        assert_eq!(cfg.beam_a_delay, -3);
        assert_eq!(cfg.beam_b_delay, 5);
        assert!(cfg.beam_coherence);
        assert_eq!(cfg.beam_coherence_time, 2.5);
        assert_eq!(cfg.beam_coherence_min, 0.3);
        let a = cfg.beam_live_a.as_ref().unwrap();
        let b = cfg.beam_live_b.as_ref().unwrap();
        assert_eq!(a.hardware, "sig_gen");
        assert_eq!(b.hardware, "sig_gen");
        assert_eq!(a.device, "antenna-A");
        assert_eq!(b.device, "antenna-B");
        assert_eq!(a.serial.as_deref(), Some("A001"));
        assert_eq!(b.serial.as_deref(), Some("B002"));
        assert_eq!(a.gain, Some(12.0));
        assert_eq!(b.gain, Some(18.0));
        assert_eq!(a.converter, 1_000_000.0);
        assert_eq!(b.converter, 2_000_000.0);
        assert!(a
            .soapy_args
            .iter()
            .any(|(k, v)| k == "remote" && v == "tcp://127.0.0.1"));
        assert_eq!(a.samprate, 2_400_000.0);
        assert_eq!(b.samprate, 2_400_000.0);
        assert_eq!(a.frequency, 100_000_000.0);
    }

    #[test]
    fn beam_live_defaults_to_a_and_b_sections() {
        let d = Dictionary::parse(
            "[global]\nhardware = beam-live\nsamprate = 2400000\n\
             [a]\nhardware = sig_gen\n[b]\nhardware = sig_gen\n",
        )
        .unwrap();
        let cfg = FrontendConfig::from_dictionary(&d).unwrap();
        assert_eq!(cfg.beam_live_a_section.as_deref(), Some("a"));
        assert_eq!(cfg.beam_live_b_section.as_deref(), Some("b"));
        assert_eq!(cfg.beam_live_a.as_ref().unwrap().hardware, "sig_gen");
        assert_eq!(cfg.beam_live_b.as_ref().unwrap().hardware, "sig_gen");
    }

    #[test]
    fn beam_live_rejects_bad_alignment_settings() {
        for (extra, want) in [
            ("a-delay = 1.5\n", "integer"),
            ("b-delay = 999999999\n", "within"),
            ("coherence = maybe\n", "coherence must be"),
            ("coherence-time = -1\n", "non-negative"),
            ("coherence-min = 2\n", "between 0 and 1"),
        ] {
            let d = Dictionary::parse(&format!(
                "[global]\nhardware = beam-live\n[beam-live]\n{extra}\
                 [a]\nhardware = sig_gen\n[b]\nhardware = sig_gen\n"
            ))
            .unwrap();
            let err = FrontendConfig::from_dictionary(&d).unwrap_err().to_string();
            assert!(err.contains(want), "{extra}: {err}");
        }
    }

    #[test]
    fn beam_live_inputs_inherit_the_beam_rate_and_frequency() {
        let d = Dictionary::parse(
            "[global]\nhardware = beam-live\n\
             [beam-live]\nsamprate = 960000\nfrequency = 50m\n\
             [a]\nhardware = sig_gen\n[b]\nhardware = sig_gen\n",
        )
        .unwrap();
        let cfg = FrontendConfig::from_dictionary(&d).unwrap();
        for child in [
            cfg.beam_live_a.as_ref().unwrap(),
            cfg.beam_live_b.as_ref().unwrap(),
        ] {
            assert_eq!(child.samprate, 960_000.0);
            assert_eq!(child.frequency, 50_000_000.0);
        }
    }

    #[test]
    fn create_source_dispatches_to_the_live_beam() {
        let d = Dictionary::parse(
            "[global]\nhardware = beam-live\nsamprate = 2400000\nfrequency = 100m\n\
             [a]\nhardware = sig_gen\n[b]\nhardware = sig_gen\n",
        )
        .unwrap();
        let cfg = FrontendConfig::from_dictionary(&d).unwrap();
        let src = crate::frontend::create_source(&cfg).unwrap();
        assert_eq!(src.sample_rate(), 2_400_000.0);
        assert_eq!(src.frequency(), 100_000_000.0);
        assert!(!src.is_real());
        assert!(src.description().starts_with("beam-live("));
    }

    #[test]
    fn beam_live_input_requires_a_hardware_keyword() {
        let d = Dictionary::parse(
            "[global]\nhardware = beam-live\n[a]\ndevice = x\n[b]\nhardware = sig_gen\n",
        )
        .unwrap();
        let err = FrontendConfig::from_dictionary(&d).unwrap_err().to_string();
        assert!(err.contains("[a] requires hardware"), "{err}");
    }

    #[test]
    fn beam_live_rejects_nested_beam_live() {
        let d = Dictionary::parse(
            "[global]\nhardware = beam-live\n\
             [a]\nhardware = beam-live\n[b]\nhardware = sig_gen\n",
        )
        .unwrap();
        let err = FrontendConfig::from_dictionary(&d).unwrap_err().to_string();
        assert!(
            err.contains("cannot themselves use hardware = beam-live"),
            "{err}"
        );
    }

    #[test]
    fn rate_and_frequency_tolerances_are_explicit() {
        assert!(rates_compatible(2_400_000.0, 2_400_000.0));
        assert!(rates_compatible(2_400_000.0, 2_400_000.005));
        assert!(!rates_compatible(2_400_000.0, 2_400_001.0));
        assert!(!rates_compatible(0.0, 0.0));
        assert!(frequencies_compatible(100e6, 100e6 + 0.5));
        assert!(frequencies_compatible(0.0, 0.0));
        assert!(!frequencies_compatible(100e6, 100.001e6));
    }
}
