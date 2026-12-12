//! Spectrum-analysis pseudo-demodulator (`spectrum.c`).

use num_complex::Complex32;
use std::sync::Arc;

use super::{DemodBlock, DemodStats};
use crate::dsp::fft::{next_fast_len, plan, FftPlan};
use crate::dsp::filter::{InputFrame, InputSpec};
use crate::dsp::window::{make_window_periodic, noise_bandwidth, normalize_coherent, WindowType};
use crate::modes::ChannelConfig;
use crate::pipeline::SharedInput;

/// Build the analysis window the way `generate_window()` in spectrum.c does:
/// periodic (length `n + 1` evaluated at `n` points) and normalized to unity
/// coherent gain, so `sum(window) == n`.
fn analysis_window(kind: WindowType, n: usize, shape: f32) -> Vec<f32> {
    let mut w = make_window_periodic(kind, n, shape);
    normalize_coherent(&mut w);
    w
}

pub struct SpectrumDemod {
    fs: f64,
    fft_n: usize,
    window: Vec<f32>,
    window_type: WindowType,
    wideband: bool,
    plan: Arc<FftPlan>,
    /// Contiguous raw input samples for the wideband path, newest last,
    /// rebuilt from the shared FFT frames (see [`Self::push_raw_history`]).
    raw: Vec<Complex32>,
    /// Sample index expected next in `raw`; a mismatch means the frame stream
    /// jumped (channel idle or a dropped frame) and the history is reseeded.
    raw_next: Option<u64>,
    /// Narrowband analysis ring (`chan->spectrum.ring`): the last
    /// `avg_target * fft_n` downconverted samples, oldest at `ring_idx`.
    ring: Vec<Complex32>,
    ring_idx: usize,
    avg_target: i32,
    /// Number of overlapped FFTs actually averaged into the last published
    /// bins (wideband and narrowband paths).
    avg_effective: i32,
    overlap: f32,
    bins: Vec<f32>,
    byte_bins: Vec<u8>,
    bin_count: usize,
    /// True when the channel has both a nonzero RBW and a bin count, i.e. C's
    /// `chan->spectrum.rbw != 0 && chan->spectrum.bin_count >= 1`.  Until then
    /// `demod_spectrum()` only sleeps and publishes no bins.
    configured: bool,
    rbw_override: f32,
    bin_width: f32,
    /// Equivalent noise bandwidth of the current bins, in bins.
    noise_bw_bins: f32,
    crossover: f32,
    shape: f32,
    base: f32,
    step: f32,
    base_override: Option<f32>,
    step_override: Option<f32>,
    noise_bw: f32,
    stats: DemodStats,
}

fn goodchoice(n: usize) -> bool {
    if n == 0 {
        return false;
    }
    let mut k = n;
    for p in [2usize, 3, 5, 7] {
        while k % p == 0 {
            k /= p;
        }
    }
    let mut e11 = 0;
    let mut e13 = 0;
    while k % 11 == 0 {
        k /= 11;
        e11 += 1;
    }
    while k % 13 == 0 {
        k /= 13;
        e13 += 1;
    }
    k == 1 && e11 + e13 <= 1
}

fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let t = b;
        b = a % b;
        a = t;
    }
    a
}

fn lcm(a: u64, b: u64) -> u64 {
    if a == 0 || b == 0 {
        0
    } else {
        (a / gcd(a, b)) * b
    }
}

/// Compute the narrowband output FFT size/rate like spectrum.c
/// `setup_narrowband()`.  Returns `None` for wideband mode.
pub fn narrowband_setup(
    cfg: &ChannelConfig,
    blocktime: f64,
    spec: &InputSpec,
) -> Option<(usize, u32)> {
    if cfg.spectrum_rbw <= 0.0
        || cfg.spectrum_rbw > cfg.spectrum_crossover
        || cfg.spectrum_bin_count <= 0
        || blocktime <= 0.0
        || spec.points == 0
    {
        return None;
    }
    let rbw = cfg.spectrum_rbw as f64;
    let margin = 400.0;
    let blockrate = (1.0 / blocktime).round() as u64;
    let ratio = (spec.block_len as f64 * blockrate as f64 / spec.points as f64).round() as u64;
    let samprate_base = lcm(blockrate, ratio);
    if samprate_base == 0 {
        return None;
    }
    let mut fft_n = (cfg.spectrum_bin_count as f64 + margin / rbw).round() as usize;
    while fft_n < 65536
        && (!goodchoice(fft_n) || ((fft_n as f64 * rbw).round() as u64) % samprate_base != 0)
    {
        fft_n += 1;
    }
    let rate = ((fft_n as f64 * rbw).round() as u32).max(1000);
    Some((fft_n, rate))
}

impl SpectrumDemod {
    pub fn new(cfg: &ChannelConfig, blocktime: f64, input_rate: u32) -> Self {
        let fs = input_rate.max(1000) as f64;
        let configured = cfg.spectrum_rbw > 0.0 && cfg.spectrum_bin_count > 0;
        let narrowband = cfg.spectrum_rbw > 0.0
            && cfg.spectrum_rbw <= cfg.spectrum_crossover
            && cfg.spectrum_bin_count > 0;
        let fft_n = if narrowband {
            // `narrowband_setup` already chose `rate = round(fft_n * rbw)`, so
            // this recovers exactly that FFT size.  Do not add slack here: the
            // C bin spacing is `rbw` and the reported RESOLUTION_BW would lie
            // if the analysis size were bumped.
            ((fs / cfg.spectrum_rbw as f64).round() as usize).max(1)
        } else {
            // Aim for a few hundred Hz per bin, but keep the FFT comfortable.
            let target_n = ((fs * blocktime * 8.0) as usize).clamp(256, 16384);
            next_fast_len(target_n)
        };
        let window = analysis_window(cfg.spectrum_window, fft_n, cfg.spectrum_shape);
        let plan = plan(fft_n);
        let noise_bw_bins = noise_bandwidth(&window);
        let bin_width = fs as f32 / fft_n as f32;
        // C only computes the window/noise bandwidth once setup_*() has a
        // nonzero RBW.  Leave the reported value at zero while unconfigured.
        let noise_bw = if configured {
            noise_bw_bins * bin_width
        } else {
            0.0
        };
        Self {
            fs,
            fft_n,
            window,
            window_type: cfg.spectrum_window,
            wideband: !narrowband,
            plan,
            raw: Vec::new(),
            raw_next: None,
            ring: Vec::new(),
            ring_idx: 0,
            avg_target: cfg.spectrum_avg.max(1),
            avg_effective: 1,
            overlap: cfg.spectrum_overlap.clamp(0.0, 0.95),
            bins: Vec::new(),
            byte_bins: Vec::new(),
            bin_count: cfg.spectrum_bin_count.max(0) as usize,
            configured,
            rbw_override: cfg.spectrum_rbw,
            bin_width,
            noise_bw_bins,
            crossover: cfg.spectrum_crossover,
            shape: cfg.spectrum_shape,
            base: -150.0,
            step: 0.5,
            base_override: None,
            step_override: None,
            noise_bw,
            stats: DemodStats::default(),
        }
    }

    /// Apply the live-safe spectrum settings.  `spectrum.c` watches
    /// window/shape/overlap/avg and regenerates the window or changes the
    /// averaging on the fly; RBW, bin count and crossover change the
    /// downconverter rate and FFT plan, so those are handled by a runtime
    /// rebuild ([`crate::channel::preset_needs_restart`]).
    pub fn apply_config(&mut self, cfg: &ChannelConfig) {
        let window_changed = cfg.spectrum_window != self.window_type;
        let shape_changed = cfg.spectrum_shape != self.shape;
        if window_changed || shape_changed {
            self.window = analysis_window(cfg.spectrum_window, self.fft_n, cfg.spectrum_shape);
            self.window_type = cfg.spectrum_window;
            self.shape = cfg.spectrum_shape;
            self.noise_bw_bins = noise_bandwidth(&self.window);
        }
        self.overlap = cfg.spectrum_overlap.clamp(0.0, 0.95);
        self.avg_target = cfg.spectrum_avg.max(1);
        self.crossover = cfg.spectrum_crossover;
        self.rbw_override = cfg.spectrum_rbw;
        self.update_noise_bw();
    }

    pub fn is_narrowband(&self) -> bool {
        !self.wideband
    }

    pub fn reset(&mut self) {
        self.raw.clear();
        self.raw_next = None;
        self.ring.fill(Complex32::new(0.0, 0.0));
        self.ring_idx = 0;
        self.avg_effective = 1;
        self.bins.clear();
        self.byte_bins.clear();
    }

    /// Append downconverted baseband to the narrowband ring and recompute the
    /// bin set from the newest overlapping windows.
    ///
    /// `spectrum.c` keeps a ring of `fft_avg * fft_n` samples and runs the
    /// whole average again in `narrowband_poll()` every time a response is
    /// due.  It never waits for a fresh full average window, so a status poll
    /// right after a tuner change already reflects the most recent samples.
    pub fn process(&mut self, baseband: &[Complex32], n0: f32) -> DemodBlock {
        self.stats.n0 = n0;
        self.stats.bb_power = if baseband.is_empty() {
            0.0
        } else {
            baseband.iter().map(|z| z.norm_sqr()).sum::<f32>() / baseband.len() as f32
        };
        // Wideband uses the shared FFT (`process_input`); C never runs
        // narrowband_poll() in that mode.  An unconfigured channel idles too.
        if self.wideband || !self.configured {
            self.stats.output_samples = self
                .stats
                .output_samples
                .wrapping_add(baseband.len() as u64);
            return DemodBlock::silence(0, 1);
        }
        let ring_size = self.avg_target.max(1) as usize * self.fft_n;
        if self.ring.len() != ring_size {
            self.ring = vec![Complex32::new(0.0, 0.0); ring_size];
            self.ring_idx = 0;
        }
        if !baseband.is_empty() {
            for z in baseband {
                self.ring[self.ring_idx] = *z;
                self.ring_idx += 1;
                if self.ring_idx == self.ring.len() {
                    self.ring_idx = 0;
                }
            }
        }
        self.narrowband_poll();
        self.stats.output_samples = self
            .stats
            .output_samples
            .wrapping_add(baseband.len() as u64);
        DemodBlock::silence(0, 1)
    }

    /// `narrowband_poll()`: recompute the average from the sliding ring.
    fn narrowband_poll(&mut self) {
        let fft_n = self.fft_n;
        let ring_size = self.ring.len();
        if fft_n == 0 || ring_size == 0 {
            return;
        }
        let overlap = self.overlap.clamp(0.0, 0.95);
        // C: avg_limit = floor(1 + ((ring_size/fft_n) - 1)/(1-overlap)),
        // then clamp the configured average to it (never more FFTs than the
        // ring can supply).
        let avg_limit =
            (1.0 + ((ring_size as f32 / fft_n as f32) - 1.0) / (1.0 - overlap)).floor() as i32;
        let fft_avg = self.avg_target.max(1).min(avg_limit.max(1));
        let span = (fft_n as f32 * (1.0 + (fft_avg - 1) as f32 * (1.0 - overlap))).round_ties_even()
            as isize;
        let mut rp = self.ring_idx as isize - span;
        while rp < 0 {
            rp += ring_size as isize;
        }
        let bin_count = self.bin_count.min(fft_n);
        if bin_count == 0 {
            return;
        }
        let gain = 1.0 / (fft_n as f32 * fft_n as f32 * fft_avg as f32);
        let hop = (fft_n as f32 * overlap).round_ties_even() as isize;
        let mut powers = vec![0.0f32; bin_count];
        let mut buf = vec![Complex32::new(0.0, 0.0); fft_n];
        for _ in 0..fft_avg {
            for (i, b) in buf.iter_mut().enumerate() {
                *b = self.ring[rp as usize] * self.window[i];
                rp += 1;
                if rp == ring_size as isize {
                    rp = 0;
                }
            }
            self.plan.forward(&mut buf);
            for (i, p) in powers.iter_mut().enumerate() {
                // DC and positive bins first, then the negative bins (C's
                // `narrowband_poll()` order).
                let bin = if i < bin_count / 2 {
                    i
                } else {
                    fft_n - bin_count + i
                };
                *p += buf[bin].norm_sqr() * gain;
            }
            // Step back by the overlap so the next window starts `hop`
            // samples after this one.
            rp -= hop;
            while rp < 0 {
                rp += ring_size as isize;
            }
        }
        self.avg_effective = fft_avg;
        self.bin_width = (self.fs / fft_n as f64) as f32;
        self.publish_block(powers);
    }

    /// Analyze the shared front-end FFT.  This is the wideband path used by
    /// `SPECT_DEMOD`/`SPECT2_DEMOD`, so a spectrum channel sees the full
    /// front-end span instead of only its channel filter.
    pub fn process_input(
        &mut self,
        frame: &InputFrame,
        shift: i32,
        input_rate: f64,
        input_real: bool,
        raw: Option<&SharedInput>,
    ) {
        let n = frame.spectrum.len();
        if n < 8 {
            return;
        }
        // `demod_spectrum()` refuses to do any work until both a nonzero RBW
        // and a bin count have arrived: it sleeps and sends no fresh bins.
        // Never fall back to grouping the front-end FFT's raw bins, which
        // would skip the analysis window and the real-input half/blanking
        // rules that `wideband_poll()` applies.
        if !self.configured {
            return;
        }
        // C's wideband path is only selected when rbw > crossover; below that
        // the downconverter/narrowband path (`process`) runs instead.
        if !(self.rbw_override > self.crossover && self.rbw_override.is_finite()) {
            return;
        }
        // Window a time-domain block of input_rate/rbw samples and FFT it,
        // like wideband_poll().
        let fft_n = ((input_rate / self.rbw_override as f64).round() as usize)
            .clamp(64, frame.block_len.max(64));
        if fft_n >= 32 {
            self.push_raw_history(frame, input_real, fft_n, raw);
            self.wideband_powers(shift, input_rate, fft_n, input_real, frame.points);
        }
    }

    /// Maintain a contiguous raw-sample history for the wideband path.
    ///
    /// C's `wideband_poll()` reads the front-end's mirrored input ring buffer
    /// directly.  The reader now retains the same raw samples in
    /// [`SharedInput`], so the demod prefers that window and only falls back
    /// to reconstructing the overlap-save window from the DFT when the ring
    /// has already lapped it (a slow or newly started channel):
    ///
    /// * On a fresh start (or after a jump in `sample_index`, i.e. a dropped
    ///   frame or an idle channel) the whole window is used.
    /// * Otherwise only the window's newest `block_len` samples are appended;
    ///   consecutive windows overlap by exactly those samples (`filter.c`'s
    ///   overlap-save contract), so the ring stays contiguous.
    ///
    /// The ring is trimmed to the `avg_target` overlapped frames the current
    /// analysis size needs (`fft_n + avg_target * hop`).
    fn push_raw_history(
        &mut self,
        frame: &InputFrame,
        input_real: bool,
        fft_n: usize,
        shared: Option<&SharedInput>,
    ) {
        let hop = ((fft_n as f32 * (1.0 - self.overlap)) as usize).max(1);
        let keep = fft_n + self.avg_target.max(1) as usize * hop;
        let end = frame.sample_index + frame.block_len as u64;
        if let Some(window) = shared.and_then(|s| s.raw_window(end, keep)) {
            self.raw = window;
            self.raw_next = Some(end);
            return;
        }
        if let Some(window) = shared.and_then(|s| s.raw_window(end, fft_n)) {
            self.raw = window;
            self.raw_next = Some(end);
            return;
        }
        let mut win = frame.time_domain_full();
        if input_real {
            // C reads the A/D ring directly; our real sources are stored as
            // I + j0, so drop the FFT roundoff in the quadrature channel.
            for z in win.iter_mut() {
                z.im = 0.0;
            }
        }
        let block = frame.block_len;
        let contiguous = self.raw_next == Some(frame.sample_index);
        if contiguous {
            // Consecutive windows share the previous block as history.
            let tail = frame.history_len();
            self.raw.extend_from_slice(&win[tail..]);
        } else {
            self.raw.clear();
            self.raw.extend_from_slice(&win);
        }
        self.raw_next = Some(frame.sample_index + block as u64);
        if self.raw.len() > keep {
            let excess = self.raw.len() - keep;
            self.raw.drain(..excess);
        }
    }

    fn wideband_powers(
        &mut self,
        shift: i32,
        input_rate: f64,
        fft_n: usize,
        input_real: bool,
        points: usize,
    ) {
        let want = self.bin_count.min(fft_n).max(8);
        let window = analysis_window(self.window_type, fft_n, self.shape);
        let time = &self.raw;
        if time.len() < fft_n {
            return;
        }
        let mut buf = vec![Complex32::new(0.0, 0.0); fft_n];
        let plan = plan(fft_n);
        let gain = if input_real {
            2.0 / (fft_n as f32 * fft_n as f32)
        } else {
            1.0 / (fft_n as f32 * fft_n as f32)
        };
        // Real front end with a negative bin shift: `wideband_poll()` flips the
        // sign of every other time sample, shifting the spectrum up by fs/2 so
        // the inverted (high-side injection) side becomes "right side up".
        // The channel centre then sits at fft_n/2 + shift in the flipped FFT.
        let flip = input_real && shift < 0;
        let shift_base = shift as i64 * fft_n as i64 / points as i64;
        let shift_fft = if flip {
            fft_n as i64 / 2 + shift_base
        } else {
            shift_base
        };
        // C clamps `fft_avg` to the number of overlapping frames the input ring
        // can supply (`avg_limit`) instead of silently averaging fewer.
        let hop = ((fft_n as f32 * (1.0 - self.overlap)) as usize).max(1);
        let available = 1 + (time.len() - fft_n) / hop;
        let avg = (self.avg_target.max(1) as usize).min(available).max(1);
        let mut powers = vec![0.0f32; want];
        let half = fft_n as i64 / 2;
        for iter in 0..avg {
            let back = iter * hop;
            let start = time.len() - fft_n - back;
            for i in 0..fft_n {
                buf[i] = time[start + i] * window[i];
                if flip && (i & 1) == 1 {
                    buf[i] = -buf[i];
                }
            }
            if flip && (fft_n & 1) == 1 {
                // C forgets the odd last sample of a flipped block.
                buf[fft_n - 1] = Complex32::new(0.0, 0.0);
            }
            plan.forward(&mut buf);
            for (i, p) in powers.iter_mut().enumerate() {
                let offset = if i < want / 2 {
                    i as i64
                } else {
                    i as i64 - want as i64
                };
                let b = shift_fft + offset;
                // A real front end only has the positive half of the (flipped)
                // spectrum; C leaves bins outside [0, fft_n/2] at zero.
                let valid = if input_real {
                    b >= 0 && b <= half
                } else {
                    b >= -half && b < (fft_n as i64 + 1) / 2
                };
                if !valid {
                    continue;
                }
                let bin = if b < 0 { b + fft_n as i64 } else { b };
                *p += buf[bin as usize].norm_sqr() * gain;
            }
        }
        if avg > 1 {
            let inv = 1.0 / avg as f32;
            for p in &mut powers {
                *p *= inv;
            }
        }
        self.noise_bw_bins = noise_bandwidth(&window);
        self.fft_n = fft_n;
        self.window = window;
        self.avg_effective = avg as i32;
        self.bin_width = (input_rate / fft_n as f64) as f32;
        self.publish_block(powers);
    }

    fn publish_block(&mut self, powers: Vec<f32>) {
        self.bins = powers;
        self.bin_count = self.bins.len();
        self.update_noise_bw();
        self.build_bytes();
    }

    /// Per-bin noise bandwidth in Hz, as `generate_window()` computes it:
    /// `sum(w^2) * rbw / fft_n`, i.e. the window's equivalent noise bandwidth
    /// in bins times the achieved bin width.
    fn update_noise_bw(&mut self) {
        self.noise_bw = self.noise_bw_bins * self.bin_width;
    }

    fn build_bytes(&mut self) {
        let mut max_power = 0.0f32;
        let mut min_power = f32::INFINITY;
        for &p in &self.bins {
            if p < min_power {
                min_power = p;
            }
            if p > max_power {
                max_power = p;
            }
        }
        // spectrum.c only updates base/step when both extremes are positive,
        // so a single exactly-zero bin doesn't collapse the byte range.
        if max_power > 0.0 && min_power > 0.0 && min_power.is_finite() {
            self.base = self
                .base_override
                .unwrap_or(crate::util::power2dB(min_power));
            // spectrum.c uses a 1/256 dB step across the observed range.
            self.step = self
                .step_override
                .unwrap_or(((crate::util::power2dB(max_power) - self.base) / 256.0).max(0.01));
        }
        if let Some(b) = self.base_override {
            self.base = b;
        }
        if let Some(s) = self.step_override {
            self.step = s;
        }
        self.byte_bins.clear();
        // encode_byte_data() starts at the most-negative bin (bin_count/2)
        // and wraps through DC to positive frequencies.
        let n = self.bins.len();
        self.byte_bins.extend((0..n).map(|k| {
            let p = self.bins[(n / 2 + k) % n];
            let x = (crate::util::power2dB(p) - self.base) / self.step;
            // spectrum.c clamps first and then uses lrint() (ties to even).
            let x = if x < 0.0 {
                0.0
            } else if x > 255.0 {
                255.0
            } else {
                x
            };
            x.round_ties_even() as u8
        }));
    }

    pub fn stats(&self) -> DemodStats {
        self.stats.clone()
    }

    pub fn bins(&self) -> &[f32] {
        &self.bins
    }
    pub fn byte_bins(&self) -> &[u8] {
        &self.byte_bins
    }
    pub fn base(&self) -> f32 {
        self.base
    }
    pub fn step(&self) -> f32 {
        self.step
    }
    pub fn fft_n(&self) -> usize {
        self.fft_n
    }
    pub fn window_type(&self) -> WindowType {
        self.window_type
    }
    pub fn shape(&self) -> f32 {
        self.shape
    }
    pub fn overlap(&self) -> f32 {
        self.overlap
    }
    pub fn avg_target(&self) -> i32 {
        self.avg_target
    }
    pub fn noise_bw(&self) -> f32 {
        self.noise_bw
    }
    /// Number of overlapped FFTs actually averaged into the last published bin
    /// set.  `spectrum.c` clamps `fft_avg` to the data on hand the same way.
    pub fn avg_count(&self) -> i32 {
        self.avg_effective.max(1)
    }

    /// Resolution bandwidth reported in the status beacon.  `spectrum.c`
    /// reports `chan->spectrum.rbw`, i.e. the *configured* value, and keeps the
    /// achieved bin width separately in `noise_bw`/`fft_n`.  An unconfigured
    /// channel reports 0, exactly like `chan->spectrum.rbw` before a
    /// RESOLUTION_BW command arrives.
    pub fn rbw(&self) -> f32 {
        if self.configured && self.rbw_override > 0.0 && self.rbw_override.is_finite() {
            self.rbw_override
        } else {
            0.0
        }
    }

    /// Achieved bin width in Hz for the bins currently published (input rate
    /// divided by the analysis FFT size or display group size).
    pub fn rbw_achieved(&self) -> f32 {
        if self.bin_width > 0.0 {
            self.bin_width
        } else {
            (self.fs / self.fft_n.max(1) as f64) as f32
        }
    }

    pub fn set_bin_count(&mut self, n: usize) {
        if n >= 8 {
            self.bin_count = n;
        }
    }

    pub fn set_base_step(&mut self, base: Option<f32>, step: Option<f32>) {
        if let Some(b) = base {
            if b.is_finite() {
                self.base_override = Some(b);
            }
        }
        if let Some(s) = step {
            if s.is_finite() && s > 0.0 {
                self.step_override = Some(s);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::modes::ChannelConfig;
    use crate::status::DemodType;

    #[test]
    fn narrowband_setup_and_bins() {
        let cfg = ChannelConfig {
            demod: DemodType::Spectrum,
            samprate: 24000,
            spectrum_rbw: 100.0,
            spectrum_bin_count: 256,
            spectrum_crossover: 200.0,
            spectrum_avg: 1,
            ..Default::default()
        };
        let spec = InputSpec {
            block_len: 480,
            impulse_len: 121,
            points: 600,
            overlap: 5,
            input_real: false,
        };
        let (fft_n, rate) = narrowband_setup(&cfg, 0.02, &spec).unwrap();
        assert!(fft_n >= 256);
        assert!(rate > 0);
        let mut d = SpectrumDemod::new(&cfg, 0.02, rate);
        assert!(d.is_narrowband());
        // The analysis FFT must be exactly the size `narrowband_setup` chose;
        // otherwise the bins are not `rbw` apart.
        assert_eq!(d.fft_n(), fft_n);
        let frames = (rate as f64 * 0.02).round() as usize;
        let block: Vec<Complex32> = (0..frames)
            .map(|i| {
                let a = std::f32::consts::TAU * 1000.0 * i as f32 / rate as f32;
                Complex32::new(a.cos(), a.sin())
            })
            .collect();
        for _ in 0..4 {
            d.process(&block, 0.0);
        }
        assert_eq!(d.bins().len(), 256);
    }

    /// A preset that changes only window/shape/overlap/avg must update the
    /// running analyzer in place: the FFT size stays fixed, but the window
    /// coefficients and averaging/overlap parameters follow the new config.
    #[test]
    fn apply_config_updates_live_spectrum_fields() {
        let cfg = ChannelConfig {
            demod: DemodType::Spectrum,
            samprate: 24000,
            spectrum_avg: 1,
            spectrum_bin_count: 256,
            spectrum_window: WindowType::Hann,
            spectrum_shape: 7.0,
            spectrum_overlap: 0.0,
            ..Default::default()
        };
        let mut d = SpectrumDemod::new(&cfg, 0.02, 24000);
        let fft_n = d.fft_n();
        let old_noise_bw = d.noise_bw();

        let mut next = cfg.clone();
        next.spectrum_window = WindowType::BlackmanHarris;
        next.spectrum_shape = 2.5;
        next.spectrum_overlap = 0.5;
        next.spectrum_avg = 4;
        d.apply_config(&next);

        assert_eq!(d.fft_n(), fft_n, "FFT geometry must not change in place");
        assert_eq!(d.window_type(), WindowType::BlackmanHarris);
        assert_eq!(d.shape(), 2.5);
        assert_eq!(d.overlap(), 0.5);
        assert_eq!(d.avg_target(), 4);
        assert_eq!(d.window.len(), fft_n);
        assert_ne!(d.noise_bw(), old_noise_bw);
    }

    #[test]
    fn produces_bins() {
        let cfg = narrowband_cfg();
        let mut d = SpectrumDemod::new(&cfg, 0.02, cfg.samprate);
        let fs = cfg.samprate as f32;
        let block: Vec<Complex32> = (0..240)
            .map(|i| {
                let a = std::f32::consts::TAU * 1000.0 * i as f32 / fs;
                Complex32::new(a.cos(), a.sin())
            })
            .collect();
        for _ in 0..80 {
            d.process(&block, 0.0);
            if !d.bins().is_empty() {
                break;
            }
        }
        assert!(!d.bins().is_empty());
    }

    fn narrowband_cfg() -> ChannelConfig {
        ChannelConfig {
            demod: DemodType::Spectrum,
            samprate: 64000,
            spectrum_rbw: 100.0,
            spectrum_bin_count: 256,
            spectrum_crossover: 200.0,
            spectrum_avg: 1,
            ..Default::default()
        }
    }

    /// Bin values use spectrum.c's scale: with the unity-coherent-gain window
    /// and `1/(fft_n^2 * avg)` the unnormalized DFT, a full-scale complex tone
    /// sitting on a bin reads 0 dB (power 1.0) and the reported noise
    /// bandwidth is `ENBW_bins * rbw` Hz.
    #[test]
    fn narrowband_bin_scale_is_db_fs() {
        let cfg = narrowband_cfg();
        let fs = 64000.0f32;
        let mut d = SpectrumDemod::new(&cfg, 0.02, 64000);
        assert_eq!(d.fft_n(), 640);
        assert!(d.is_narrowband());
        let bin = 8usize;
        let f = bin as f32 * 100.0;
        let block: Vec<Complex32> = (0..640)
            .map(|i| {
                let a = std::f32::consts::TAU * f * i as f32 / fs;
                Complex32::new(a.cos(), a.sin())
            })
            .collect();
        d.process(&block, 0.0);
        let bins = d.bins();
        assert_eq!(bins.len(), 256);
        assert!(
            (bins[bin] - 1.0).abs() < 0.02,
            "bin={} expected 1.0 (-0 dBFS)",
            bins[bin]
        );
        // Periodic Hann: ENBW = 1.5 bins => 150 Hz at 100 Hz RBW.
        assert!(
            (d.noise_bw() - 150.0).abs() < 2.0,
            "noise_bw={}",
            d.noise_bw()
        );
        // encode_byte_data(): bytes run from the most negative bin (index
        // bin_count/2), through DC, to the most positive.
        let bytes = d.byte_bins();
        assert_eq!(bytes.len(), 256);
        let enc = |i: usize| -> u8 {
            let x = (crate::util::power2dB(bins[i]) - d.base()) / d.step();
            x.round().clamp(0.0, 255.0) as u8
        };
        for k in 0..256 {
            assert_eq!(bytes[k], enc((128 + k) % 256), "byte {k}");
        }
        assert_eq!(bytes[128 + bin], 255, "loudest bin maps to 255");
        assert_eq!(bytes[128], enc(0), "DC sits at byte 128");
    }

    fn tone_frame(points: usize, block_len: usize, bin: usize, amp: f32) -> InputFrame {
        let mut spectrum = vec![Complex32::new(0.0, 0.0); points];
        spectrum[bin] = Complex32::new(amp * points as f32, 0.0);
        InputFrame {
            jobnum: 0,
            sample_index: 0,
            block_len,
            points,
            spectrum,
        }
    }

    /// Build a frame whose spectrum is the DFT of a raw time-domain block (so
    /// `process_input`'s overlap-save reconstruction recovers exactly those
    /// samples for the windowed wideband path).
    fn frame_from_time(time: Vec<Complex32>) -> InputFrame {
        let points = time.len();
        let mut spectrum = time;
        plan(points).forward(&mut spectrum);
        InputFrame {
            jobnum: 0,
            sample_index: 0,
            block_len: points,
            points,
            spectrum,
        }
    }

    /// C's `demod_spectrum()` sleeps until both `rbw != 0` and
    /// `bin_count >= 1`; the old Rust fallback published grouped front-end
    /// bins with no window before either arrived.
    #[test]
    fn wideband_idles_until_rbw_and_bin_count_configured() {
        let points = 240usize;
        let frame = tone_frame(points, points, 16, 1.0);
        for (rbw, bins) in [(0.0f32, 0i32), (100.0, 0), (0.0, 256)] {
            let cfg = ChannelConfig {
                demod: DemodType::Spectrum,
                samprate: 24000,
                spectrum_rbw: rbw,
                spectrum_crossover: 10.0,
                spectrum_bin_count: bins,
                spectrum_avg: 1,
                ..Default::default()
            };
            let mut d = SpectrumDemod::new(&cfg, 0.02, 24000);
            d.process_input(&frame, 0, 24000.0, false, None);
            assert!(
                d.bins().is_empty(),
                "rbw={rbw} bins={bins} published {} bins",
                d.bins().len()
            );
            assert!(d.byte_bins().is_empty());
            assert_eq!(d.rbw(), 0.0);
        }
    }

    /// The wideband path must window a time-domain block like
    /// `wideband_poll()`, not group raw front-end FFT bins.  A tone exactly
    /// half way between bins gives the periodic-Hann split
    /// (`0.7205/0.7205`, next sidelobes ~0.0288); the rectangular response is
    /// `0.4053/0.4053` with much higher sidelobes.
    #[test]
    fn wideband_applies_the_configured_analysis_window() {
        let points = 240usize;
        let rate = 24000.0;
        let time: Vec<Complex32> = (0..points)
            .map(|i| {
                let a = std::f32::consts::TAU * 16.5 * i as f32 / points as f32;
                Complex32::new(a.cos(), a.sin())
            })
            .collect();
        let frame = frame_from_time(time);
        let measure = |window: WindowType| {
            let cfg = ChannelConfig {
                demod: DemodType::Spectrum,
                samprate: rate as u32,
                spectrum_rbw: 100.0,
                spectrum_crossover: 10.0,
                spectrum_bin_count: points as i32,
                spectrum_avg: 1,
                spectrum_window: window,
                spectrum_overlap: 0.0,
                ..Default::default()
            };
            let mut d = SpectrumDemod::new(&cfg, 0.02, rate as u32);
            d.process_input(&frame, 0, rate, false, None);
            (d.bins().to_vec(), d.noise_bw())
        };
        let (hann, noise_bw) = measure(WindowType::Hann);
        assert_eq!(hann.len(), points);
        assert!((hann[16] - 0.7205).abs() < 0.01, "hann[16]={}", hann[16]);
        assert!((hann[17] - 0.7205).abs() < 0.01, "hann[17]={}", hann[17]);
        assert!((hann[15] - 0.0288).abs() < 0.005, "hann[15]={}", hann[15]);
        assert!((hann[18] - 0.0288).abs() < 0.005, "hann[18]={}", hann[18]);
        // Periodic Hann ENBW is 1.5 bins = 150 Hz at the 100 Hz bin width.
        assert!((noise_bw - 150.0).abs() < 2.0, "noise_bw={noise_bw}");

        let (rect, _) = measure(WindowType::Rect);
        assert!((rect[16] - 0.4053).abs() < 0.01, "rect[16]={}", rect[16]);
        assert!((rect[17] - 0.4053).abs() < 0.01, "rect[17]={}", rect[17]);
        assert!(rect[18] > 0.04, "rect[18]={} (sidelobe)", rect[18]);
        assert!(
            hann[18] < rect[18] * 0.8,
            "Hann sidelobe {} vs rect {}",
            hann[18],
            rect[18]
        );
    }

    fn frame_from(
        spectrum: Vec<Complex32>,
        points: usize,
        block_len: usize,
        sample_index: u64,
    ) -> InputFrame {
        InputFrame {
            jobnum: sample_index / block_len.max(1) as u64,
            sample_index,
            block_len,
            points,
            spectrum,
        }
    }

    fn wideband_cfg(rbw: f32, bins: usize, avg: i32, overlap: f32) -> ChannelConfig {
        ChannelConfig {
            demod: DemodType::Spectrum,
            samprate: 24000,
            spectrum_rbw: rbw,
            spectrum_crossover: 10.0, // rbw > crossover => wideband
            spectrum_bin_count: bins as i32,
            spectrum_avg: avg,
            spectrum_overlap: overlap,
            spectrum_window: WindowType::Hann,
            spectrum_shape: 7.0,
            ..Default::default()
        }
    }

    /// Real front end with a negative bin shift (high-side injection, e.g.
    /// Airspy R2/HydraSDR): `wideband_poll()` flips every other time sample,
    /// which puts the inverted side right side up and moves the channel centre
    /// to `fft_n/2 + shift`.  Only the (flipped) positive half exists, so the
    /// opposite image is blanked instead of shown mirrored.
    #[test]
    fn wideband_real_negative_shift_inverts_spectrum() {
        let points = 240usize;
        let cfg = wideband_cfg(100.0, points, 1, 0.0);
        let mut d = SpectrumDemod::new(&cfg, 0.02, 24000);
        assert!(!d.is_narrowband());
        // Real cosine at a quarter of the sample rate: bins 60 and 180.
        let mut spectrum = vec![Complex32::new(0.0, 0.0); points];
        let a = points as f32 / 2.0;
        spectrum[60] = Complex32::new(a, 0.0);
        spectrum[180] = Complex32::new(a, 0.0);
        let frame = frame_from(spectrum, points, points, 0);
        // shift < 0 => inverted front end; the signal is 60 bins below centre.
        d.process_input(&frame, -60, 24000.0, true, None);
        let bins = d.bins();
        assert_eq!(bins.len(), points);
        // The -f image lands on the centre bin with the usual Hann sidelobes.
        assert!((bins[0] - 0.5).abs() < 0.02, "centre bin {}", bins[0]);
        assert!((bins[1] - 0.125).abs() < 0.02, "upper sidelobe {}", bins[1]);
        assert!(
            (bins[points - 1] - 0.125).abs() < 0.02,
            "lower sidelobe {}",
            bins[points - 1]
        );
        // Everything outside the flipped positive half is blank (C's
        // `binp < 0 || binp > fft_n/2` check); the +f image is not mirrored in.
        assert!(
            bins[2..=points / 2].iter().all(|&p| p < 1e-9),
            "unexpected energy outside the flipped half"
        );
        // The status reports the configured RBW, like chan->spectrum.rbw; the
        // achieved bin width stays consistent.
        assert_eq!(d.rbw(), 100.0);
        assert!((d.rbw_achieved() - 100.0).abs() < 0.01);
        assert!(
            (d.noise_bw() - 150.0).abs() < 2.0,
            "noise_bw={}",
            d.noise_bw()
        );
    }

    /// Upright real front end (shift >= 0): C only reads bins
    /// `0 .. fft_n/2`, so the negative-frequency image inside the requested
    /// span is blanked rather than mirrored in ("don't cross input DC").
    #[test]
    fn wideband_real_positive_shift_blanks_negative_bins() {
        let points = 240usize;
        let cfg = wideband_cfg(100.0, points, 1, 0.0);
        let mut d = SpectrumDemod::new(&cfg, 0.02, 24000);
        let mut spectrum = vec![Complex32::new(0.0, 0.0); points];
        let a = points as f32 / 2.0;
        spectrum[60] = Complex32::new(a, 0.0);
        spectrum[180] = Complex32::new(a, 0.0);
        let frame = frame_from(spectrum, points, points, 0);
        d.process_input(&frame, 60, 24000.0, true, None);
        let bins = d.bins();
        assert!((bins[0] - 0.5).abs() < 0.02, "centre bin {}", bins[0]);
        // The -f image would need a negative input bin: blanked.
        assert!(bins[120] < 1e-9, "mirrored image leaked in: {}", bins[120]);
        assert!(
            bins[61..=179].iter().all(|&p| p < 1e-9),
            "unexpected energy across DC"
        );
    }

    /// Complex wideband path: full-scale tone reads 0 dBFS, and the reported    /// RBW is the configured value even when the achieved FFT size rounds to a
    /// slightly different bin width (C reports `chan->spectrum.rbw`).
    #[test]
    fn wideband_complex_scale_and_reported_rbw() {
        let points = 241usize; // 24050 Hz / 100 Hz rounds up to 241
        let rate = 24050.0f64;
        let cfg = wideband_cfg(100.0, points, 1, 0.0);
        let mut d = SpectrumDemod::new(&cfg, 0.02, rate as u32);
        let mut spectrum = vec![Complex32::new(0.0, 0.0); points];
        spectrum[16] = Complex32::new(points as f32, 0.0); // unit complex tone
        let frame = frame_from(spectrum, points, points, 0);
        d.process_input(&frame, 0, rate, false, None);
        let bins = d.bins();
        assert!((bins[16] - 1.0).abs() < 0.02, "bin {}", bins[16]);
        assert_eq!(d.rbw(), 100.0, "configured RBW");
        let achieved = rate as f32 / points as f32;
        assert!(
            (d.rbw_achieved() - achieved).abs() < 0.01,
            "achieved {} vs {achieved}",
            d.rbw_achieved()
        );
        assert!(d.rbw() > d.rbw_achieved());
        // NOISE_BW follows the achieved bin width, not the configured RBW.
        assert!(
            (d.noise_bw() - 1.5 * achieved).abs() < 0.5,
            "noise_bw={}",
            d.noise_bw()
        );
    }

    /// `spectrum.c` clamps the averaging count to the frames the input ring can
    /// supply instead of silently averaging fewer; the published power is still
    /// normalised by the count actually used.
    #[test]
    fn wideband_average_clamped_to_available_history() {
        let points = 400usize;
        let block = 200usize;
        let rate = 10000.0f64; // 100 Hz RBW => fft_n = 100
        let cfg = wideband_cfg(100.0, 100, 5, 0.0);
        let mut d = SpectrumDemod::new(&cfg, 0.02, rate as u32);
        // Unit complex tone at 0.04 cycles/sample = bin 4 of the 100-point FFT.
        let mut spectrum = vec![Complex32::new(0.0, 0.0); points];
        spectrum[16] = Complex32::new(points as f32, 0.0);

        // First frame: the ring is seeded with a single 400-sample window, so
        // only 1 + (400-100)/100 = 4 of the 5 requested frames exist.
        d.process_input(
            &frame_from(spectrum.clone(), points, block, 0),
            0,
            rate,
            false,
            None,
        );
        assert_eq!(d.avg_count(), 4, "clamped to the available frames");
        assert!(
            (d.bins()[4] - 1.0).abs() < 0.05,
            "bin {} diluted by the clamp",
            d.bins()[4]
        );

        // Next contiguous frame adds one more overlapped block.
        d.process_input(
            &frame_from(spectrum.clone(), points, block, block as u64),
            0,
            rate,
            false,
            None,
        );
        assert_eq!(d.avg_count(), 5);

        // A jumped sample index means dropped frames: the history is reseeded
        // (never concatenated across the gap) and re-clamps.
        d.process_input(
            &frame_from(spectrum, points, block, 100 * block as u64),
            0,
            rate,
            false,
            None,
        );
        assert_eq!(d.avg_count(), 4);
    }

    /// C's `narrowband_poll()` recomputes the whole average from the sliding
    /// ring on every status poll.  It publishes immediately even when
    /// SPECTRUM_AVG is large, and the next block shifts the average instead of
    /// waiting for another full window.
    #[test]
    fn narrowband_publishes_from_the_sliding_ring_each_poll() {
        let fft_n = 640usize;
        let mut cfg = narrowband_cfg();
        cfg.spectrum_avg = 8;
        let mut d = SpectrumDemod::new(&cfg, 0.02, cfg.samprate);
        assert_eq!(d.fft_n(), fft_n);
        let tone = |bin: usize, first: usize| -> Vec<Complex32> {
            (first..first + fft_n)
                .map(|i| {
                    let a = std::f32::consts::TAU * bin as f32 * i as f32 / fft_n as f32;
                    Complex32::new(a.cos(), a.sin())
                })
                .collect()
        };

        // One block is enough for the first published bin set, even with
        // SPECTRUM_AVG = 8 (the old code waited for eight fresh FFTs).
        d.process(&tone(8, 0), 0.0);
        assert_eq!(d.bins().len(), 256, "published on the first poll");
        assert!(d.bins()[8] > 0.05, "first A bin {}", d.bins()[8]);

        // A full ring of tone A averages to unity on-bin power.
        for k in 1..8 {
            d.process(&tone(8, k * fft_n), 0.0);
        }
        assert!(
            (d.bins()[8] - 1.0).abs() < 0.02,
            "full-ring A bin {}",
            d.bins()[8]
        );

        // One new block of tone B takes exactly 1/8 of the average right
        // away; the remaining 7/8 still holds tone A.
        d.process(&tone(24, 8 * fft_n), 0.0);
        assert!(
            (d.bins()[24] - 0.125).abs() < 0.02,
            "sliding B bin {}",
            d.bins()[24]
        );
        assert!(
            (d.bins()[8] - 0.875).abs() < 0.02,
            "retained A bin {}",
            d.bins()[8]
        );
    }

    #[test]
    fn wideband_prefers_shared_raw_ring() {
        let cfg = ChannelConfig {
            demod: DemodType::Spectrum,
            samprate: 96000,
            spectrum_bin_count: 64,
            spectrum_avg: 1,
            spectrum_rbw: 20000.0,
            ..Default::default()
        };
        let mut d = SpectrumDemod::new(&cfg, 0.02, 96000);
        let shared = SharedInput::new(4, 128);
        let mut raw = Vec::new();
        for n in 0..64 {
            let ph = std::f32::consts::TAU * 8.0 * n as f32 / 64.0;
            raw.push(Complex32::new(ph.cos(), ph.sin()));
        }
        shared.push_raw(0, &raw);
        let frame = InputFrame {
            jobnum: 0,
            sample_index: 0,
            block_len: 64,
            points: 128,
            spectrum: vec![Complex32::new(0.0, 0.0); 128],
        };
        d.process_input(&frame, 0, 96000.0, false, Some(&shared));
        let bins = d.bins();
        assert_eq!(bins.len(), 64);
        let peak = bins
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, _)| i)
            .unwrap();
        assert_eq!(peak, 8, "raw ring tone should land in bin 8: {bins:?}");
    }
}
