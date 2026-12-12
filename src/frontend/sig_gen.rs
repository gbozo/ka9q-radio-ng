//! Synthetic front end (`sig_gen.c`): Gaussian noise plus one or more
//! carriers, used for testing and the `demo` / `sig_gen` hardware keyword.

use num_complex::Complex32;
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};

use super::Source;
use crate::config::{parse_bool, parse_number, Dictionary};
use crate::util::dB2voltage;
use crate::Result;

#[derive(Debug, Clone)]
pub struct SigGenConfig {
    pub tones: Vec<(f64, f32)>, // (offset Hz, amplitude)
    pub noise: f32,
    pub real: bool,
    pub seed: u64,
    /// Frequency-modulation tone in Hz (0 disables FM).
    pub fm_tone: f64,
    /// Peak FM deviation in Hz.
    pub fm_deviation: f32,
    /// Amplitude-modulation tone in Hz (0 disables AM).
    pub am_tone: f64,
    pub am_depth: f32,
}

impl Default for SigGenConfig {
    fn default() -> Self {
        Self {
            // C defaults: -10 dBFS carrier, noise off.
            tones: vec![(0.0, dB2voltage(-10.0))],
            noise: 0.0,
            // C sig_gen.c defaults to a real front end.
            real: true,
            seed: 0x4b_41_39_51,
            fm_tone: 0.0,
            fm_deviation: 3000.0,
            am_tone: 0.0,
            am_depth: 0.5,
        }
    }
}

impl SigGenConfig {
    pub fn from_dictionary(
        dict: &Dictionary,
        section: &str,
        samprate: f64,
        _frequency: f64,
    ) -> Self {
        let mut c = Self::default();
        // C sig_gen.c: amplitude and noise are dBFS; noise=101 is "off".
        let noise = dict
            .get(section, "noise")
            .and_then(parse_number)
            .map(|v| v as f32)
            .unwrap_or(101.0);
        let n0 = dict
            .get(section, "n0")
            .and_then(parse_number)
            .map(|v| v as f32)
            .unwrap_or(101.0);
        if noise != 101.0 {
            c.noise = dB2voltage(noise);
        } else if n0 != 101.0 {
            c.noise = dB2voltage(n0) * 0.5 * samprate.max(1.0).sqrt() as f32;
        }
        if let Some(v) = dict.get(section, "amplitude").and_then(parse_number) {
            if let Some(t) = c.tones.first_mut() {
                t.1 = dB2voltage(v as f32);
            }
        }
        if let Some(v) = dict.get(section, "real") {
            c.real = parse_bool(v);
        }
        if let Some(v) = dict.get(section, "complex") {
            c.real = !parse_bool(v);
        }
        if let Some(v) = dict.get(section, "seed").and_then(parse_number) {
            c.seed = v as u64;
        }
        if let Some(v) = dict.get(section, "mod").and_then(parse_number) {
            c.fm_tone = v;
        }
        if let Some(v) = dict.get(section, "modulation").and_then(parse_number) {
            c.fm_tone = v;
        }
        if let Some(v) = dict
            .get(section, "deviation")
            .or_else(|| dict.get(section, "fm-deviation"))
            .and_then(parse_number)
        {
            c.fm_deviation = v as f32;
        }
        if let Some(v) = dict.get(section, "am-tone").and_then(parse_number) {
            c.am_tone = v;
        }
        if let Some(v) = dict.get(section, "am-depth").and_then(parse_number) {
            c.am_depth = v as f32;
        }
        let mut tones = Vec::new();
        for key in [
            "tone", "tone0", "tone1", "tone2", "tone3", "tone4", "tone5", "tone6", "tone7",
            "tone8", "tone9", "carrier",
        ] {
            if let Some(v) = dict.get(section, key) {
                for part in v.split(',') {
                    if let Some(f) = parse_number(part) {
                        tones.push((f, 0.5));
                    }
                }
            }
        }
        if !tones.is_empty() {
            c.tones = tones;
        }
        c
    }
}

pub struct SigGen {
    cfg: SigGenConfig,
    samprate: f64,
    frequency: f64,
    phases: Vec<f64>,
    mod_phase: f64,
    am_phase: f64,
    rng: StdRng,
    sample_index: u64,
    gain_db: f32,
    atten_db: f32,
}

impl SigGen {
    pub fn new(cfg: SigGenConfig, samprate: f64, frequency: f64) -> Self {
        let phases = vec![0.0; cfg.tones.len()];
        let seed = cfg.seed;
        Self {
            cfg,
            samprate,
            frequency,
            phases,
            mod_phase: 0.0,
            am_phase: 0.0,
            rng: StdRng::seed_from_u64(seed),
            sample_index: 0,
            gain_db: 0.0,
            atten_db: 0.0,
        }
    }

    fn gaussian(&mut self) -> f32 {
        // Box–Muller with a uniform source from rand.
        let u1: f64 = self.rng.gen_range(1e-12..1.0);
        let u2: f64 = self.rng.gen_range(0.0..1.0);
        ((-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()) as f32
    }
}

impl Source for SigGen {
    fn sample_rate(&self) -> f64 {
        self.samprate
    }
    fn frequency(&self) -> f64 {
        self.frequency
    }
    fn is_real(&self) -> bool {
        self.cfg.real
    }
    fn bits_per_sample(&self) -> u32 {
        // sig_gen.c reports the floating-point input, not a 16-bit A/D.
        1
    }
    fn description(&self) -> String {
        "sig_gen".into()
    }
    fn read(&mut self, buf: &mut [Complex32]) -> Result<usize> {
        let fs = self.samprate;
        for s in buf.iter_mut() {
            let fm = if self.cfg.fm_tone > 0.0 {
                (self.mod_phase * std::f64::consts::TAU).sin() as f32 * self.cfg.fm_deviation
            } else {
                0.0
            };
            let am = if self.cfg.am_tone > 0.0 {
                1.0 + self.cfg.am_depth * (self.am_phase * std::f64::consts::TAU).cos() as f32
            } else {
                1.0
            };
            let mut i = self.gaussian() * self.cfg.noise;
            let mut q = self.gaussian() * self.cfg.noise;
            for (k, &(off, amp)) in self.cfg.tones.iter().enumerate() {
                let phase = self.phases[k];
                i += amp * am * (phase * std::f64::consts::TAU).cos() as f32;
                q += amp * am * (phase * std::f64::consts::TAU).sin() as f32;
                self.phases[k] = (phase + (off + fm as f64) / fs).rem_euclid(1.0);
            }
            self.mod_phase = (self.mod_phase + self.cfg.fm_tone / fs).rem_euclid(1.0);
            self.am_phase = (self.am_phase + self.cfg.am_tone / fs).rem_euclid(1.0);
            if self.cfg.real {
                q = 0.0;
            }
            let g = 10f32.powf((self.gain_db - self.atten_db) / 20.0);
            *s = Complex32::new(i * g, q * g);
            self.sample_index += 1;
        }
        Ok(buf.len())
    }
    fn tune(&mut self, hz: f64) -> Result<f64> {
        self.frequency = hz;
        Ok(hz)
    }
    fn set_gain(&mut self, db: f32) -> Result<f32> {
        self.gain_db = db;
        Ok(db)
    }
    fn set_attenuation(&mut self, db: f32) -> Result<f32> {
        let db = db.abs();
        self.atten_db = db;
        Ok(db)
    }
    /// The generator bakes gain and attenuation into its tone amplitudes, so
    /// the reader must not apply the analog-gain correction on top.
    fn applies_configured_gain(&self) -> bool {
        true
    }
    fn samples(&self) -> u64 {
        self.sample_index
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn produces_samples() {
        let mut s = SigGen::new(SigGenConfig::default(), 2_400_000.0, 100e6);
        let mut buf = vec![Complex32::new(0.0, 0.0); 1000];
        assert_eq!(s.read(&mut buf).unwrap(), 1000);
        assert!(buf.iter().any(|z| z.norm() > 0.1));
    }

    #[test]
    fn rf_gain_and_attenuation_are_absolute() {
        let cfg = SigGenConfig {
            tones: vec![(0.0, 0.5)],
            noise: 0.0,
            ..Default::default()
        };
        let mut s = SigGen::new(cfg, 48_000.0, 100e6);
        s.set_gain(6.0).unwrap();
        s.set_gain(6.0).unwrap();
        let mut sample = [Complex32::new(0.0, 0.0); 1];
        s.read(&mut sample).unwrap();
        let expected = 0.5 * 10f32.powf(6.0 / 20.0);
        assert!((sample[0].re - expected).abs() < 1e-5);
        s.set_attenuation(3.0).unwrap();
        s.set_attenuation(3.0).unwrap();
        let mut sample = [Complex32::new(0.0, 0.0); 1];
        s.read(&mut sample).unwrap();
        let expected = expected * 10f32.powf(-3.0 / 20.0);
        assert!((sample[0].re - expected).abs() < 1e-5);
    }

    #[test]
    fn amplitude_and_noise_are_dbfs() {
        let d = Dictionary::parse("[s]\namplitude = -10\nnoise = -60\n").unwrap();
        let cfg = SigGenConfig::from_dictionary(&d, "s", 48_000.0, 0.0);
        assert!((cfg.tones[0].1 - dB2voltage(-10.0)).abs() < 1e-6);
        assert!((cfg.noise - dB2voltage(-60.0)).abs() < 1e-9);
        let off = Dictionary::parse("[s]\nnoise = 101\n").unwrap();
        let cfg = SigGenConfig::from_dictionary(&off, "s", 48_000.0, 0.0);
        assert_eq!(cfg.noise, 0.0);
    }
}
