//! Two-input beam combiner for coherent file sources.
//!
//! C applies per-channel beam weights while selecting bins from two coherent
//! front-end inputs.  The Rust pipeline currently has one source, so this
//! source combines two IQ/WAV files sample-for-sample using the same complex
//! weights (`a-amp`/`a-phase`, `b-amp`/`b-phase`) and gives the rest of the
//! pipeline a single beamformed stream.

use num_complex::Complex32;

use super::file::FileSource;
use super::{FrontendConfig, Source};
use crate::{Error, Result};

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

fn beam_weight(amp: f32, phase_deg: f32) -> Complex32 {
    let phase = std::f32::consts::PI * phase_deg / 180.0;
    Complex32::new(phase.cos(), phase.sin()) * amp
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn weights_match_c_phase_convention() {
        let w = beam_weight(2.0, 180.0);
        assert!((w.re + 2.0).abs() < 1e-5);
        assert!(w.im.abs() < 1e-5);
        let w = beam_weight(1.0, 90.0);
        assert!(w.re.abs() < 1e-5);
        assert!((w.im - 1.0).abs() < 1e-5);
    }
}
