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
//! normalisation.  The weights are therefore shared by every channel; C's
//! per-channel `beam` weights in the single-input filter remain parsed but
//! unused.  True phase coherence still requires the two devices to share a
//! reference clock/LO; this code can only enforce equal actual rates and
//! frequencies and pair samples by position.

use std::collections::VecDeque;

use num_complex::Complex32;

use super::file::FileSource;
use super::{FrontendConfig, Source};
use crate::{Error, Result};

/// Offline two-file beam source (`hardware = beam`).
pub struct BeamSource {
    a: FileSource,
    b: FileSource,
    alpha: Complex32,
    beta: Complex32,
    samprate: f64,
    frequency: f64,
    buf_a: Vec<Complex32>,
    buf_b: Vec<Complex32>,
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
        Ok(Self {
            a,
            b,
            alpha: beam_weight(cfg.beam_a_amp, cfg.beam_a_phase),
            beta: beam_weight(cfg.beam_b_amp, cfg.beam_b_phase),
            samprate: cfg.samprate,
            frequency: cfg.frequency,
            buf_a: Vec::new(),
            buf_b: Vec::new(),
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
        self.a.is_real() && self.b.is_real()
    }
    fn bits_per_sample(&self) -> u32 {
        16
    }
    fn description(&self) -> String {
        format!("beam({} + {})", self.a.description(), self.b.description())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        if out.is_empty() {
            return Ok(0);
        }
        self.buf_a.resize(out.len(), Complex32::new(0.0, 0.0));
        self.buf_b.resize(out.len(), Complex32::new(0.0, 0.0));
        let na = self.a.read(&mut self.buf_a)?;
        let nb = self.b.read(&mut self.buf_b)?;
        // Use the shorter stream so a truncated input cannot inject zeros
        // into the combined signal indefinitely.
        let n = na.min(nb);
        for i in 0..n {
            out[i] = self.alpha * self.buf_a[i] + self.beta * self.buf_b[i];
        }
        Ok(n)
    }
    fn tune(&mut self, hz: f64) -> Result<f64> {
        self.a.tune(hz)?;
        self.b.tune(hz)?;
        self.frequency = hz;
        Ok(hz)
    }
    fn shutdown(&mut self) -> Result<()> {
        self.a.shutdown()?;
        self.b.shutdown()
    }
}

/// Live two-front-end beam source (`hardware = beam-live`).
///
/// Each input is parsed/opened from its own section (`[a]` and `[b]` by
/// default) and may use any supported `hardware =`.  Both inputs must report
/// the same actual sample rate and centre frequency; mismatches are rejected
/// rather than resampled or silently mixed.
pub struct BeamLiveSource {
    a: Box<dyn Source>,
    b: Box<dyn Source>,
    cfg_a: FrontendConfig,
    cfg_b: FrontendConfig,
    alpha: Complex32,
    beta: Complex32,
    samprate: f64,
    frequency: f64,
    buf_a: VecDeque<Complex32>,
    buf_b: VecDeque<Complex32>,
    scratch_a: Vec<Complex32>,
    scratch_b: Vec<Complex32>,
    eof_a: bool,
    eof_b: bool,
    failed: bool,
    last_gain: Option<f32>,
    last_atten: Option<f32>,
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
        Self::from_sources(
            a,
            b,
            a_cfg.clone(),
            b_cfg.clone(),
            beam_weight(cfg.beam_a_amp, cfg.beam_a_phase),
            beam_weight(cfg.beam_b_amp, cfg.beam_b_phase),
        )
    }

    /// Validate and construct from already-open sources.  Kept separate so the
    /// rate/frequency/real checks are unit-testable without hardware.
    fn from_sources(
        mut a: Box<dyn Source>,
        mut b: Box<dyn Source>,
        cfg_a: FrontendConfig,
        cfg_b: FrontendConfig,
        alpha: Complex32,
        beta: Complex32,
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
            a,
            b,
            cfg_a,
            cfg_b,
            alpha,
            beta,
            samprate: rate_a,
            frequency: freq_a,
            buf_a: VecDeque::new(),
            buf_b: VecDeque::new(),
            scratch_a: Vec::new(),
            scratch_b: Vec::new(),
            eof_a: false,
            eof_b: false,
            failed: false,
            last_gain: None,
            last_atten: None,
        })
    }

    fn fill_a(&mut self, need: usize) -> Result<()> {
        if self.buf_a.len() >= need || self.eof_a {
            return Ok(());
        }
        let want = need - self.buf_a.len();
        self.scratch_a.resize(want, Complex32::new(0.0, 0.0));
        let n = self.a.read(&mut self.scratch_a[..want])?;
        if n == 0 {
            self.eof_a = true;
        } else {
            self.buf_a.extend(self.scratch_a[..n].iter().copied());
        }
        Ok(())
    }

    fn fill_b(&mut self, need: usize) -> Result<()> {
        if self.buf_b.len() >= need || self.eof_b {
            return Ok(());
        }
        let want = need - self.buf_b.len();
        self.scratch_b.resize(want, Complex32::new(0.0, 0.0));
        let n = self.b.read(&mut self.scratch_b[..want])?;
        if n == 0 {
            self.eof_b = true;
        } else {
            self.buf_b.extend(self.scratch_b[..n].iter().copied());
        }
        Ok(())
    }

    /// Stop the beam permanently after an unrecoverable input error.  A read
    /// error means the two streams may no longer be sample-aligned, so retrying
    /// would silently mix unrelated data.
    fn fail<T>(&mut self, e: Error) -> Result<T> {
        self.failed = true;
        let _ = self.a.shutdown();
        let _ = self.b.shutdown();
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
        self.a.bits_per_sample().min(self.b.bits_per_sample())
    }
    fn description(&self) -> String {
        format!(
            "beam-live({} + {})",
            self.a.description(),
            self.b.description()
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
        if let Err(e) = self.fill_a(need) {
            return self.fail(Error::frontend(format!("beam-live input A: {e}")));
        }
        // Never keep reading the other side once this side has ended: the
        // combined stream must stop rather than emit unpaired samples.
        if self.eof_a && self.buf_a.is_empty() {
            return Ok(0);
        }
        if let Err(e) = self.fill_b(need) {
            return self.fail(Error::frontend(format!("beam-live input B: {e}")));
        }
        if self.eof_b && self.buf_b.is_empty() {
            return Ok(0);
        }
        let n = self.buf_a.len().min(self.buf_b.len()).min(need);
        if n == 0 {
            return Ok(0);
        }
        let scale_a = input_scale(self.a.as_ref(), &self.cfg_a);
        let scale_b = input_scale(self.b.as_ref(), &self.cfg_b);
        for slot in out[..n].iter_mut() {
            let a = self.buf_a.pop_front().unwrap() * scale_a;
            let b = self.buf_b.pop_front().unwrap() * scale_b;
            *slot = self.alpha * a + self.beta * b;
        }
        Ok(n)
    }
    fn tune(&mut self, hz: f64) -> Result<f64> {
        if self.failed {
            return Err(Error::frontend("beam-live source previously failed"));
        }
        let actual_a = match self.a.tune(hz) {
            Ok(v) => v,
            Err(e) => {
                return self.fail(Error::frontend(format!("beam-live input A tune: {e}")));
            }
        };
        let actual_b = match self.b.tune(actual_a) {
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
        Ok(actual_a)
    }
    fn set_calibration(&mut self, cal: f64) -> Result<()> {
        self.a.set_calibration(cal)?;
        self.b.set_calibration(cal)
    }
    fn set_ppm(&mut self, ppm: i32) -> Result<()> {
        self.a.set_ppm(ppm)?;
        self.b.set_ppm(ppm)
    }
    /// The live beam applies each input's own gain correction before
    /// combining; the shared reader must not add another.
    fn applies_configured_gain(&self) -> bool {
        true
    }
    fn set_agc(&mut self, on: bool) -> Result<()> {
        self.a.set_agc(on)?;
        self.b.set_agc(on)
    }
    fn set_direct_sampling(&mut self, mode: i32) -> Result<()> {
        self.a.set_direct_sampling(mode)?;
        self.b.set_direct_sampling(mode)
    }
    fn set_offset_tuning(&mut self, on: bool) -> Result<()> {
        self.a.set_offset_tuning(on)?;
        self.b.set_offset_tuning(on)
    }
    fn agc_enabled(&self) -> bool {
        self.a.agc_enabled() || self.b.agc_enabled()
    }
    fn set_gain(&mut self, db: f32) -> Result<f32> {
        let actual = self.a.set_gain(db)?;
        self.b.set_gain(db)?;
        self.last_gain = Some(actual);
        Ok(actual)
    }
    fn gain_db(&self) -> Option<f32> {
        self.a
            .gain_db()
            .or_else(|| self.b.gain_db())
            .or(self.last_gain)
    }
    fn attenuation_db(&self) -> Option<f32> {
        self.a
            .attenuation_db()
            .or_else(|| self.b.attenuation_db())
            .or(self.last_atten)
    }
    fn set_attenuation(&mut self, db: f32) -> Result<f32> {
        let actual = self.a.set_attenuation(db)?;
        self.b.set_attenuation(db)?;
        self.last_atten = Some(actual);
        Ok(actual)
    }
    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        self.a.set_bias_tee(on)?;
        self.b.set_bias_tee(on)
    }
    fn samples(&self) -> u64 {
        // The coherent stream can only contain as many pairs as the shorter
        // input has produced.
        self.a.samples().min(self.b.samples())
    }
    fn overranges(&self) -> u64 {
        self.a.overranges().saturating_add(self.b.overranges())
    }
    fn shutdown(&mut self) -> Result<()> {
        let a = self.a.shutdown();
        let b = self.b.shutdown();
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
        let rate = 2_400_000.0;
        let freq = 100_000_000.0;
        BeamLiveSource::from_sources(
            Box::new(MockSource::new(a, rate, freq)),
            Box::new(MockSource::new(b, rate, freq)),
            FrontendConfig::default(),
            FrontendConfig::default(),
            alpha,
            beta,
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
