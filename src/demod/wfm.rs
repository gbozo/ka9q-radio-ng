//! Wideband FM stereo demodulator with pilot recovery, de-emphasis and an
//! optional RDS decoder (`wfm.c`, `rdsd.c`).
//!
//! The downconverter delivers a 256 kHz complex baseband (the C
//! `Composite_samprate`).  This demodulator runs the same secondary
//! fast-convolution filter bank as `wfm.c`: the discriminator output (MPX) is
//! filtered by independent output filters that decimate to 48 kHz — one for
//! the L+R mono component, one for the 19 kHz pilot, one for the 38 kHz L-R
//! subcarrier, and one for the 57 kHz RDS subcarrier.

use std::path::PathBuf;
use std::sync::Arc;

use num_complex::Complex32;

use super::rds::{RdsData, RdsDataStream, RdsDecoder, TmcDatabase};
use super::{DemodBlock, DemodStats};
use crate::dsp::filter::{FilterInput, FilterOutput, InputFrame, InputSpec};
use crate::modes::{ChannelConfig, WFM_OUTPUT_SAMPRATE};
use crate::util::cargpif;

const PILOT_HZ: f64 = 19_000.0;
const SUB_CARRIER_HZ: f64 = 38_000.0;
const RDS_HZ: f64 = 57_000.0;
/// RDS2 repeats the group stream on two additional phase-locked carriers.
const RDS2_HZ: f64 = 66_500.0;
const RDS2B_HZ: f64 = 71_250.0;
const RDS3_HZ: f64 = 76_000.0;
const LOW_CUT: f32 = 50.0;
const HIGH_CUT: f32 = 15_000.0;
const PILOT_BW: f32 = 50.0;
// rdsd.c uses a 2 kHz-wide subcarrier filter (RDS occupies +/-2.4 kHz but
// the C receiver's skirts are set at +/-1 kHz).
const RDS_BW: f32 = 2_000.0;

/// One output filter plus its fixed fine-tuning values.
struct WfmFilter {
    filter: FilterOutput,
    shift: i32,
    fine: f64,
}

impl WfmFilter {
    fn new(
        spec: InputSpec,
        audio_len: usize,
        rate: f64,
        low: f32,
        high: f32,
        beta: f32,
        real_output: bool,
    ) -> Self {
        let out_points = spec.output_points(audio_len).unwrap_or_else(|| {
            ((audio_len as f64 * spec.points as f64 / spec.block_len as f64).round() as usize)
                .max(1)
        });
        let mut filter = FilterOutput::with_len(spec, audio_len, out_points, rate);
        // `wfm.c` creates the L+R (mono) filter with REAL output, so its
        // passband is folded onto positive frequencies and the c2r mirror
        // reconstructs both sidebands.  The pilot, L-R and RDS filters stay
        // complex because they need baseband fine tuning / quadrature.
        filter.set_output_real(real_output);
        filter.set_filter(low, high, beta);
        Self {
            filter,
            shift: 0,
            fine: 0.0,
        }
    }

    fn set_tuning(&mut self, shift: i32, fine: f64) {
        self.shift = shift;
        self.fine = fine;
        // wfm.c drives its internal filters with execute_filter_output(),
        // which has no fine-tuning NCO/phase adjustment.  Priming bin_shift
        // directly avoids the sentinel phase jump.
        self.filter.set_tuning_direct(shift, fine);
    }

    fn process(&mut self, frame: &InputFrame, out: &mut Vec<Complex32>) {
        self.filter.process_into(frame, out);
    }

    /// Re-apply the Kaiser window to the existing passband (in-place
    /// `kaiser-beta` change).
    fn set_kaiser_beta(&mut self, beta: f32) {
        self.filter
            .set_filter(self.filter.low, self.filter.high, beta);
    }
}

/// Load the optional ISO 14819-2/3 CSV tables, logging (but not failing the
/// channel) when a configured file cannot be read.
fn load_tmc_database(cfg: &ChannelConfig) -> Option<Arc<TmcDatabase>> {
    match (&cfg.tmc_events, &cfg.tmc_locations) {
        (Some(events), Some(locations)) => match TmcDatabase::load(events, locations) {
            Ok(db) => Some(Arc::new(db)),
            Err(e) => {
                eprintln!(
                    "wfm: cannot load TMC tables {} / {}: {e}",
                    events.display(),
                    locations.display()
                );
                None
            }
        },
        _ => None,
    }
}

/// Build one RDS decoder with the current TMC database, service keys and
/// tuned frequency.
fn make_rds_decoder(
    audio_rate: u32,
    cfg: &ChannelConfig,
    tmc_db: Option<&Arc<TmcDatabase>>,
    stream: RdsDataStream,
) -> RdsDecoder {
    let mut r = RdsDecoder::new_for_stream(audio_rate as f32, stream);
    if let Some(db) = tmc_db {
        r.set_tmc_database(db.clone());
    }
    r.set_tuned_frequency_mhz(Some((cfg.freq / 1e6) as f32));
    r.set_tmc_keys(&cfg.tmc_keys);
    r
}

pub struct WfmDemod {
    fs_in: u32,
    audio_rate: u32,
    bw: f32,
    output_gain: f32,
    foffset_alpha: f32,
    audio_len: usize,
    squelch_open: f32,
    squelch_close: f32,
    squelch_tail: i32,
    squelch_state: i32,
    deemph_rate: f32,
    deemph_gain: f32,
    deemph_l: f32,
    deemph_r: f32,
    /// Separate mono de-emphasis state, as C's `mono_deemph` (the stereo path
    /// keeps its own `stereo_deemph` state across pilot dropouts).
    deemph_mono: f32,
    previous: Complex32,
    composite: FilterInput,
    mono: WfmFilter,
    pilot: WfmFilter,
    lminusr: WfmFilter,
    rds_filter: WfmFilter,
    rds: Option<RdsDecoder>,
    rds2_filter: Option<WfmFilter>,
    rds2: Option<RdsDecoder>,
    rds3_filter: Option<WfmFilter>,
    rds3: Option<RdsDecoder>,
    rds4_filter: Option<WfmFilter>,
    rds4: Option<RdsDecoder>,
    /// Paths and loaded tables of the optional external TMC databases.  They
    /// are compared on each live update so a preset only reloads when the
    /// configured files actually change.
    tmc_events: Option<PathBuf>,
    tmc_locations: Option<PathBuf>,
    tmc_db: Option<Arc<TmcDatabase>>,
    tmc_keys: Vec<(u8, u16)>,
    stereo_enable: bool,
    /// Last output channel count, used for squelch-close silence blocks.
    squelch_channels: u8,
    stats: DemodStats,
}

impl WfmDemod {
    pub fn new(cfg: &ChannelConfig, blocktime: f64, input_rate: u32) -> Self {
        let fs_in = input_rate.max(200_000);
        let audio_rate = WFM_OUTPUT_SAMPRATE;
        let composite_len = ((fs_in as f64 * blocktime).round() as usize).max(8);
        let audio_len = ((audio_rate as f64 * blocktime).round() as usize).max(8);
        // 2:1 overlap, exactly like wfm.c (composite_M = composite_L + 1).
        let mut composite = FilterInput::new(composite_len, fs_in as f64, 2);
        // wfm.c creates this intermediate filter bank with REAL input; the
        // discriminator output is a real signal carried as I + j0 here.
        composite.set_real_input(true);
        let spec = composite.spec();
        let fs = fs_in as f64;
        let audio = audio_rate as f64;
        let beta = cfg.kaiser_beta;
        let mono = WfmFilter::new(spec, audio_len, audio, LOW_CUT, HIGH_CUT, beta, true);
        let mut pilot = WfmFilter::new(spec, audio_len, audio, -PILOT_BW, PILOT_BW, beta, false);
        let mut lminusr = WfmFilter::new(spec, audio_len, audio, -HIGH_CUT, HIGH_CUT, beta, false);
        let mut rds_filter = WfmFilter::new(spec, audio_len, audio, -RDS_BW, RDS_BW, beta, false);
        let mut rds2_filter = cfg
            .rds2
            .then(|| WfmFilter::new(spec, audio_len, audio, -RDS_BW, RDS_BW, beta, false));
        let mut rds3_filter = cfg
            .rds2
            .then(|| WfmFilter::new(spec, audio_len, audio, -RDS_BW, RDS_BW, beta, false));
        let mut rds4_filter = cfg
            .rds2
            .then(|| WfmFilter::new(spec, audio_len, audio, -RDS_BW, RDS_BW, beta, false));
        // Bin shift is computed on the composite input; the residual (Hz) is
        // applied by the output filter at the 48 kHz audio rate, exactly as in
        // downconvert().
        for (f, hz) in [
            (&mut pilot, PILOT_HZ),
            (&mut lminusr, SUB_CARRIER_HZ),
            (&mut rds_filter, RDS_HZ),
        ] {
            if let Some((shift, fine)) = FilterOutput::compute_tuning(spec.points, fs, hz) {
                f.set_tuning(shift, fine);
            }
        }
        for (filter, hz) in [
            (&mut rds2_filter, RDS2_HZ),
            (&mut rds3_filter, RDS2B_HZ),
            (&mut rds4_filter, RDS3_HZ),
        ] {
            if let Some(filter) = filter {
                if let Some((shift, fine)) = FilterOutput::compute_tuning(spec.points, fs, hz) {
                    filter.set_tuning(shift, fine);
                }
            }
        }
        let bw = (cfg.high - cfg.low).abs().max(1.0);
        // C: output.gain = 2 * headroom * Composite_samprate / |max_IF-min_IF|.
        // The discriminator output is in cycles/sample, so the audio filters
        // and this gain stay in the same units as wfm.c.
        let output_gain = 2.0 * cfg.headroom * fs_in as f32 / bw;
        let tmc_db = load_tmc_database(cfg);
        let make_rds = |stream| make_rds_decoder(audio_rate, cfg, tmc_db.as_ref(), stream);
        let rds = Some(make_rds(RdsDataStream::Data0));
        let rds2 = cfg.rds2.then(|| make_rds(RdsDataStream::Data1));
        let rds3 = cfg.rds2.then(|| make_rds(RdsDataStream::Data2));
        let rds4 = cfg.rds2.then(|| make_rds(RdsDataStream::Data3));
        Self {
            fs_in,
            audio_rate,
            bw,
            output_gain,
            foffset_alpha: 1.0 - (-(blocktime as f32) / 1.0).exp(),
            audio_len,
            squelch_open: cfg.squelch_open,
            squelch_close: cfg.squelch_close,
            squelch_tail: cfg.squelch_tail,
            squelch_state: 0,
            deemph_rate: cfg.deemph_rate(audio_rate),
            deemph_gain: cfg.deemph_gain,
            deemph_l: 0.0,
            deemph_r: 0.0,
            deemph_mono: 0.0,
            previous: Complex32::new(0.0, 0.0),
            composite,
            mono,
            pilot,
            lminusr,
            rds_filter,
            rds,
            rds2_filter,
            rds2,
            rds3_filter,
            rds3,
            rds4_filter,
            rds4,
            tmc_events: cfg.tmc_events.clone(),
            tmc_locations: cfg.tmc_locations.clone(),
            tmc_db,
            tmc_keys: cfg.tmc_keys.clone(),
            stereo_enable: cfg.channels != 1,
            squelch_channels: if cfg.channels == 1 { 1 } else { 2 },
            stats: DemodStats::default(),
        }
    }

    pub fn reset(&mut self) {
        self.previous = Complex32::new(0.0, 0.0);
        self.deemph_l = 0.0;
        self.deemph_r = 0.0;
        self.deemph_mono = 0.0;
        self.squelch_state = 0;
        self.composite.reset();
        for r in [
            &mut self.rds,
            &mut self.rds2,
            &mut self.rds3,
            &mut self.rds4,
        ]
        .into_iter()
        .flatten()
        {
            r.reset();
        }
    }

    /// Update live parameters in place: squelch, de-emphasis, output gain,
    /// the filter-bank Kaiser beta, RDS2 carriers and the TMC key/table
    /// configuration.  Channel-count changes still rebuild the runtime
    /// because they change the payload/encoder layout.
    pub fn apply_config(&mut self, cfg: &ChannelConfig) {
        self.bw = (cfg.high - cfg.low).abs().max(1.0);
        self.output_gain = 2.0 * cfg.headroom * self.fs_in as f32 / self.bw;
        self.squelch_open = cfg.squelch_open;
        self.squelch_close = cfg.squelch_close;
        self.squelch_tail = cfg.squelch_tail;
        self.deemph_rate = cfg.deemph_rate(self.audio_rate);
        self.deemph_gain = cfg.deemph_gain;
        self.stereo_enable = cfg.channels != 1;
        self.squelch_channels = if cfg.channels == 1 { 1 } else { 2 };
        for f in [
            &mut self.mono,
            &mut self.pilot,
            &mut self.lminusr,
            &mut self.rds_filter,
        ] {
            f.set_kaiser_beta(cfg.kaiser_beta);
        }
        for f in [
            &mut self.rds2_filter,
            &mut self.rds3_filter,
            &mut self.rds4_filter,
        ]
        .into_iter()
        .flatten()
        {
            f.set_kaiser_beta(cfg.kaiser_beta);
        }

        let db_changed =
            cfg.tmc_events != self.tmc_events || cfg.tmc_locations != self.tmc_locations;
        if db_changed {
            self.tmc_events = cfg.tmc_events.clone();
            self.tmc_locations = cfg.tmc_locations.clone();
            self.tmc_db = load_tmc_database(cfg);
        }
        if cfg.rds2 && self.rds2.is_none() {
            self.enable_rds2(cfg);
        } else if !cfg.rds2 && self.rds2.is_some() {
            self.disable_rds2();
        }
        if db_changed {
            for r in [
                &mut self.rds,
                &mut self.rds2,
                &mut self.rds3,
                &mut self.rds4,
            ]
            .into_iter()
            .flatten()
            {
                match &self.tmc_db {
                    Some(db) => r.set_tmc_database(db.clone()),
                    None => r.clear_tmc_database(),
                }
            }
        }
        if cfg.tmc_keys != self.tmc_keys {
            self.tmc_keys = cfg.tmc_keys.clone();
            for r in [
                &mut self.rds,
                &mut self.rds2,
                &mut self.rds3,
                &mut self.rds4,
            ]
            .into_iter()
            .flatten()
            {
                r.replace_tmc_keys(&cfg.tmc_keys);
            }
        }
    }

    /// Add the three extra RDS2 carriers (66.5, 71.25 and 76 kHz) to a
    /// running filter bank.  Existing RDS state is left untouched.
    fn enable_rds2(&mut self, cfg: &ChannelConfig) {
        let spec = self.composite.spec();
        let make_filter = |hz: f64| {
            let mut f = WfmFilter::new(
                spec,
                self.audio_len,
                self.audio_rate as f64,
                -RDS_BW,
                RDS_BW,
                cfg.kaiser_beta,
                false,
            );
            if let Some((shift, fine)) =
                FilterOutput::compute_tuning(spec.points, self.fs_in as f64, hz)
            {
                f.set_tuning(shift, fine);
            }
            f
        };
        let rds2_filter = make_filter(RDS2_HZ);
        let rds3_filter = make_filter(RDS2B_HZ);
        let rds4_filter = make_filter(RDS3_HZ);
        let db = self.tmc_db.as_ref();
        let rds2 = make_rds_decoder(self.audio_rate, cfg, db, RdsDataStream::Data1);
        let rds3 = make_rds_decoder(self.audio_rate, cfg, db, RdsDataStream::Data2);
        let rds4 = make_rds_decoder(self.audio_rate, cfg, db, RdsDataStream::Data3);
        self.rds2_filter = Some(rds2_filter);
        self.rds3_filter = Some(rds3_filter);
        self.rds4_filter = Some(rds4_filter);
        self.rds2 = Some(rds2);
        self.rds3 = Some(rds3);
        self.rds4 = Some(rds4);
    }

    fn disable_rds2(&mut self) {
        self.rds2_filter = None;
        self.rds3_filter = None;
        self.rds4_filter = None;
        self.rds2 = None;
        self.rds3 = None;
        self.rds4 = None;
    }

    /// True when the optional 66.5/71.25/76 kHz carriers are running.
    pub fn rds2_enabled(&self) -> bool {
        self.rds2.is_some()
    }

    pub fn process(&mut self, baseband: &[Complex32], n0: f32) -> DemodBlock {
        let n = baseband.len();
        if n == 0 {
            return DemodBlock::silence(0, 2);
        }
        let inv_n = 1.0 / n as f32;
        self.stats.n0 = n0;
        self.stats.bb_power = baseband.iter().map(|z| z.norm_sqr()).sum::<f32>() * inv_n;
        let snr = if n0 > 0.0 {
            (self.stats.bb_power / (n0 * self.bw) - 1.0).max(0.0)
        } else {
            f32::INFINITY
        };
        self.stats.fm_snr = snr;
        // Power squelch with the same hysteresis/tail sequencer as wfm.c.
        let max_state = self.squelch_tail + 1;
        if snr >= self.squelch_open || (self.squelch_state > 0 && snr >= self.squelch_close) {
            self.squelch_state = max_state;
        } else if self.squelch_state > 0 {
            self.squelch_state -= 1;
        } else {
            self.squelch_state = 0;
        }
        if self.squelch_state == 0 {
            self.stats.output_power = 0.0;
            self.stats.gain = self.output_gain;
            self.stats.squelch_open = false;
            self.stats.output_channels = self.squelch_channels;
            // wfm.c sets `phase_memory = 0` on close, i.e. the next block's
            // first sample is measured against zero phase.
            self.previous = Complex32::new(1.0, 0.0);
            return DemodBlock::silence(self.audio_len, self.squelch_channels);
        }
        self.stats.squelch_open = true;

        // FM discriminator: phase difference in cycles, then scale to Hz.
        let mut mpx = Vec::with_capacity(n);
        let mut foffset_sum = 0.0f32;
        let mut peak_pos = 0.0f32;
        let mut peak_neg = 0.0f32;
        for &s in baseband {
            let z = s * self.previous.conj();
            let phase = cargpif(z);
            self.previous = s;
            foffset_sum += phase;
            peak_pos = peak_pos.max(phase);
            peak_neg = peak_neg.min(phase);
            // Stay in half-cycles/sample like wfm.c; the output gain below
            // converts to full-scale audio.
            mpx.push(Complex32::new(phase, 0.0));
        }
        // C only updates the smoothed offset and peak deviation while the
        // squelch is fully open; in the tail they keep their last values.
        if self.squelch_state == max_state {
            let foffset = foffset_sum / n as f32 * self.fs_in as f32 * 0.5;
            self.stats.foffset += self.foffset_alpha * (foffset - self.stats.foffset);
            let hz_per_unit = self.fs_in as f32 * 0.5;
            let peak_pos = peak_pos * hz_per_unit - self.stats.foffset;
            let peak_neg = peak_neg * hz_per_unit - self.stats.foffset;
            self.stats.peak_deviation = peak_pos.max(-peak_neg);
        }
        let frames = self.composite.push(&mpx);

        let mut out = Vec::with_capacity(frames.len() * self.audio_rate as usize / 50 * 2);
        let mut energy = 0.0f32;
        let mut out_frames = 0usize;
        let mut block_channels = if self.stereo_enable { 2 } else { 1 };
        let mut mono_buf = Vec::new();
        let mut pilot_buf = Vec::new();
        let mut lr_buf = Vec::new();
        let mut rds_buf = Vec::new();
        let mut rds2_buf = Vec::new();
        let mut rds3_buf = Vec::new();
        let mut rds4_buf = Vec::new();
        for frame in &frames {
            self.mono.process(frame, &mut mono_buf);
            self.pilot.process(frame, &mut pilot_buf);
            self.lminusr.process(frame, &mut lr_buf);
            self.rds_filter.process(frame, &mut rds_buf);
            if let Some(f) = &mut self.rds2_filter {
                f.process(frame, &mut rds2_buf);
            }
            if let Some(f) = &mut self.rds3_filter {
                f.process(frame, &mut rds3_buf);
            }
            if let Some(f) = &mut self.rds4_filter {
                f.process(frame, &mut rds4_buf);
            }
            let count = self.mono.filter.block_len.min(mono_buf.len());
            // wfm.c uses the average pilot power to decide mono vs stereo.
            let pilot_power = if self.stereo_enable && count > 0 {
                let p = pilot_buf[..count].iter().map(|z| z.norm_sqr()).sum::<f32>() / count as f32;
                // wfm.c publishes the pilot-filter power as test point TP1.
                self.stats.tp1 = p;
                p
            } else {
                0.0
            };
            let stereo = self.stereo_enable && pilot_power > 1e-6;
            block_channels = if stereo { 2 } else { 1 };
            for i in 0..count {
                let p = pilot_buf.get(i).copied().unwrap_or_default();
                let pn = p.norm().max(1e-9);
                let pu = p / pn;
                let subc = pu * pu;
                // The RDS subcarrier is the third harmonic of the pilot
                // (19 kHz * 3 = 57 kHz).  Cubing the recovered pilot gives a
                // DC phasor that coherently demodulates the RDS filter output.
                let rds_ref = subc * pu;
                let lr = lr_buf.get(i).copied().unwrap_or_default();
                // C: 2 * imag(conj(subc) * lminusr)
                let lr_diff = 2.0 * (subc.conj() * lr).im;
                // The L+R filter is a REAL-output filter (`mono.output.r` in
                // wfm.c): its output is already real and carries the c2r
                // scaling, so take `.re` without any extra gain.
                let mono = mono_buf[i].re;
                let (mut left, mut right) = if stereo {
                    (mono + lr_diff, mono - lr_diff)
                } else {
                    (mono, mono)
                };
                if self.deemph_rate != 1.0 {
                    let r = self.deemph_rate;
                    let g = self.deemph_gain;
                    if stereo {
                        // C filters the complex stereo matrix with a separate
                        // state and the mono fallback with `mono_deemph`.
                        self.deemph_l += r * (g * left - self.deemph_l);
                        self.deemph_r += r * (g * right - self.deemph_r);
                        left = self.deemph_l;
                        right = self.deemph_r;
                    } else {
                        self.deemph_mono += r * (g * left - self.deemph_mono);
                        left = self.deemph_mono;
                        right = self.deemph_mono;
                    }
                }
                let lg = left * self.output_gain;
                let rg = right * self.output_gain;
                // C sends unclamped floats; S16/F16 export clips at the
                // packetiser, exactly as import.h does.
                out.push(lg);
                if stereo {
                    out.push(rg);
                    energy += lg * lg + rg * rg;
                } else {
                    energy += lg * lg;
                }
                out_frames += 1;
                if let Some(rds) = &mut self.rds {
                    // The RDS filter has already mixed 57 kHz to DC.  Feed
                    // the full complex baseband and let the decoder mix it
                    // coherently with the cubed pilot; taking only the real
                    // part here throws away half the BPSK information and
                    // fails when the residual carrier phase is in quadrature.
                    rds.process_complex(rds_buf.get(i).copied().unwrap_or_default(), rds_ref);
                }
                if let Some(rds) = &mut self.rds2 {
                    let half = Complex32::from_polar(1.0, 0.5 * pu.arg());
                    rds.process_complex(
                        rds2_buf.get(i).copied().unwrap_or_default(),
                        rds_ref * half,
                    );
                }
                if let Some(rds) = &mut self.rds3 {
                    // 71.25 kHz = 3.75 x pilot.
                    let quarter = Complex32::from_polar(1.0, -0.25 * pu.arg());
                    rds.process_complex(
                        rds3_buf.get(i).copied().unwrap_or_default(),
                        subc * subc * quarter,
                    );
                }
                if let Some(rds) = &mut self.rds4 {
                    rds.process_complex(rds4_buf.get(i).copied().unwrap_or_default(), subc * subc);
                }
            }
        }

        self.stats.output_power = if out_frames > 0 {
            energy / (out_frames as f32 * block_channels as f32)
        } else {
            0.0
        };
        self.stats.gain = self.output_gain;
        self.stats.output_channels = block_channels;
        self.squelch_channels = block_channels;
        self.stats.output_samples = self.stats.output_samples.wrapping_add(out_frames as u64);
        // `stats.foffset` and `stats.fm_snr` were updated above.
        DemodBlock::audio(out, block_channels)
    }

    pub fn stats(&self) -> DemodStats {
        self.stats.clone()
    }

    pub fn rds(&mut self) -> Option<&mut RdsDecoder> {
        self.rds.as_mut()
    }

    /// Read-only view of the decoded RDS state, for status beacons.  With
    /// RDS2 enabled this is the carrier with the most group syncs; use
    /// [`WfmDemod::rds_data_for`] or [`WfmDemod::rds_carriers`] to inspect
    /// each data-stream independently.
    pub fn rds_data(&self) -> Option<&RdsData> {
        self.rds_carriers()
            .into_iter()
            .flatten()
            .max_by_key(|data| (data.synced as u8, data.groups))
    }

    /// Decoded RDS state for one data-stream, independent of the other
    /// carriers.  Stream 0 is always present; streams 1-3 are present when
    /// RDS2 decoding is enabled.
    pub fn rds_data_for(&self, stream: RdsDataStream) -> Option<&RdsData> {
        match stream {
            RdsDataStream::Data0 => self.rds.as_ref(),
            RdsDataStream::Data1 => self.rds2.as_ref(),
            RdsDataStream::Data2 => self.rds3.as_ref(),
            RdsDataStream::Data3 => self.rds4.as_ref(),
        }
        .map(|decoder| decoder.data())
    }

    /// All four per-carrier RDS states, in data-stream order.  Upper entries
    /// are `None` unless RDS2 decoding is enabled.
    pub fn rds_carriers(&self) -> [Option<&RdsData>; 4] {
        [
            self.rds.as_ref(),
            self.rds2.as_ref(),
            self.rds3.as_ref(),
            self.rds4.as_ref(),
        ]
        .map(|decoder| decoder.map(|decoder| decoder.data()))
    }

    /// Update the tuned frequency used to classify RDS AF Method B pairs.
    pub fn set_tuned_frequency_hz(&mut self, hz: f64) {
        for r in [
            &mut self.rds,
            &mut self.rds2,
            &mut self.rds3,
            &mut self.rds4,
        ]
        .into_iter()
        .flatten()
        {
            r.set_tuned_frequency_mhz(Some((hz / 1e6) as f32));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::demod::rds::Rds2Function;
    use crate::modes::ChannelConfig;
    use crate::status::DemodType;
    use std::f32::consts::TAU;

    fn rds_syndrome(mut block: u32) -> u16 {
        for i in (10..26).rev() {
            if block & (1 << i) != 0 {
                block ^= 0x5B9 << (i - 10);
            }
        }
        (block & 0x3ff) as u16
    }

    fn rds_block(info: u16, offset: u16) -> u32 {
        let raw = (info as u32) << 10;
        raw | (rds_syndrome(raw) ^ offset) as u32
    }

    const OFFSET_A: u16 = 0x0FC;
    const OFFSET_B: u16 = 0x198;
    const OFFSET_C: u16 = 0x168;
    const OFFSET_D: u16 = 0x1B4;

    /// Encode four-block groups as differentially coded biphase symbols.
    fn rds_symbols_from_groups(groups: &[[u16; 4]]) -> Vec<f32> {
        let mut bits = Vec::new();
        for group in groups {
            for (info, offset) in group.iter().zip([OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D]) {
                let block = rds_block(*info, offset);
                for bit in (0..26).rev() {
                    bits.push(block >> bit & 1 != 0);
                }
            }
        }

        let mut prev = false;
        let mut symbols = Vec::with_capacity(bits.len() * 2);
        for bit in bits {
            let raw = bit ^ prev;
            prev = bit;
            symbols.push(if raw { 1.0 } else { -1.0 });
            symbols.push(if raw { -1.0 } else { 1.0 });
        }
        symbols
    }

    /// Repeating 0A PS groups.  A non-zero `pi` is a legacy data-stream 0
    /// group; `pi = 0` makes the same payload a tunnelled group inside an
    /// RDS2 type C container (block 1 carries the deleted PI).
    fn legacy_ps_groups(pi: u16, ps: &[u8; 8]) -> Vec<[u16; 4]> {
        let mut groups = Vec::new();
        for _ in 0..6 {
            for segment in 0..4 {
                let b = (1u16 << 10) | (10u16 << 5) | segment as u16;
                let d = ((ps[segment * 2] as u16) << 8) | ps[segment * 2 + 1] as u16;
                groups.push([pi, b, 0, d]);
            }
        }
        groups
    }

    /// A repeating 0A PS sequence, differentially and biphase encoded for the
    /// 57 kHz subcarrier.
    fn rds_symbols() -> Vec<f32> {
        rds_symbols_from_groups(&legacy_ps_groups(0x1234, b"TESTFM  "))
    }

    /// A live preset that changes only `rds2`/`tmc-key` must update the
    /// running filter bank and every RDS decoder, including removing keys
    /// that the new preset no longer lists.
    #[test]
    fn apply_config_toggles_rds2_and_replaces_tmc_keys() {
        let mut cfg = ChannelConfig {
            demod: DemodType::Wfm,
            samprate: 256_000,
            channels: 2,
            ..Default::default()
        };
        let mut d = WfmDemod::new(&cfg, 0.02, 256_000);
        assert!(!d.rds2_enabled());
        assert!(d.rds2_filter.is_none());

        cfg.rds2 = true;
        cfg.tmc_keys = vec![(31, 0xf3d5)];
        d.apply_config(&cfg);
        assert!(d.rds2_enabled());
        assert!(d.rds2_filter.is_some() && d.rds3_filter.is_some() && d.rds4_filter.is_some());
        assert_eq!(d.rds().unwrap().tmc_key(31), Some(0xf3d5));
        assert_eq!(d.rds2.as_ref().unwrap().tmc_key(31), Some(0xf3d5));

        cfg.rds2 = false;
        cfg.tmc_keys = vec![(7, 0x1234)];
        d.apply_config(&cfg);
        assert!(!d.rds2_enabled());
        assert!(d.rds2_filter.is_none() && d.rds3_filter.is_none() && d.rds4_filter.is_none());
        assert_eq!(d.rds().unwrap().tmc_key(31), None);
        assert_eq!(d.rds().unwrap().tmc_key(7), Some(0x1234));
    }

    /// Changing the TMC CSV paths reloads the tables and installs/removes them
    /// on the running decoders.
    #[test]
    fn apply_config_reloads_tmc_tables() {
        let dir = std::env::temp_dir().join(format!("ka9q-wfm-tmc-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let events = dir.join("events.csv");
        let locations = dir.join("locations.csv");
        std::fs::write(&events, "5,queue\n").unwrap();
        std::fs::write(&locations, "10,Main St\n").unwrap();

        let mut cfg = ChannelConfig {
            demod: DemodType::Wfm,
            samprate: 256_000,
            channels: 2,
            ..Default::default()
        };
        let mut d = WfmDemod::new(&cfg, 0.02, 256_000);
        assert!(!d.rds().unwrap().has_tmc_database());

        cfg.tmc_events = Some(events);
        cfg.tmc_locations = Some(locations);
        d.apply_config(&cfg);
        assert!(d.rds().unwrap().has_tmc_database());

        cfg.tmc_events = None;
        cfg.tmc_locations = None;
        d.apply_config(&cfg);
        assert!(!d.rds().unwrap().has_tmc_database());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn stereo_pilot_matrix() {
        let cfg = ChannelConfig {
            demod: DemodType::Wfm,
            samprate: 256_000,
            channels: 2,
            ..Default::default()
        };
        let mut d = WfmDemod::new(&cfg, 0.02, 256_000);
        // Generate MPX = pilot + (L+R) with L=R=0.2 tone.
        let fs = 256_000.0f32;
        let mut phase = 0.0f32;
        let block: Vec<Complex32> = (0..5120)
            .map(|i| {
                let t = i as f32 / fs;
                let audio = 0.2 * (std::f32::consts::TAU * 440.0 * t).sin();
                let pilot = 0.09 * (std::f32::consts::TAU * 19_000.0 * t).sin();
                let dev = (audio + pilot) * 75_000.0;
                phase = (phase + dev / fs).rem_euclid(1.0);
                let a = phase * std::f32::consts::TAU;
                Complex32::new(a.cos(), a.sin())
            })
            .collect();
        let out = d.process(&block, 0.0);
        // 5120 composite samples at 256 kHz = 20 ms; the filter bank must
        // decimate them to 960 stereo frames at 48 kHz.
        assert_eq!(out.samples.len(), 960 * 2);
    }

    #[test]
    fn rds_feed_uses_complex_baseband_and_pilot_cube() {
        let cfg = ChannelConfig {
            demod: DemodType::Wfm,
            samprate: 256_000,
            channels: 2,
            ..Default::default()
        };
        let mut d = WfmDemod::new(&cfg, 0.02, 256_000);
        let fs = 256_000.0f32;
        let symbols = rds_symbols();
        let pilot_phase = std::f32::consts::FRAC_PI_6;
        // Deliberately put the RDS carrier in quadrature to the pilot cube.
        // A real-only feed (or a unity carrier) cannot recover this.
        let rds_phase = 3.0 * pilot_phase + std::f32::consts::FRAC_PI_2;
        let total = (symbols.len() as f32 / 2375.0 * fs) as usize;
        let mut phase = 0.0f32;
        let mut sym_pos = 0.0f32;
        let mut block = Vec::with_capacity(5120);
        let mut consumed = 0usize;
        for n in 0..total {
            let t = n as f32 / fs;
            let symbol = symbols[(sym_pos as usize).min(symbols.len() - 1)];
            let pilot = 0.09 * (TAU * 19_000.0 * t + pilot_phase).cos();
            let rds = 0.03 * symbol * (TAU * 57_000.0 * t + rds_phase).cos();
            let dev = (pilot + rds) * 75_000.0;
            phase = (phase + dev / fs).rem_euclid(1.0);
            let a = phase * TAU;
            block.push(Complex32::new(a.cos(), a.sin()));
            sym_pos += 2375.0 / fs;
            if block.len() == 5120 {
                d.process(&block, 0.0);
                block.clear();
                consumed += 5120;
            }
        }
        assert!(consumed > 0);
        let rds = d.rds().expect("RDS decoder");
        let data = rds.data();
        assert!(data.synced, "RDS did not sync");
        assert_eq!(data.pi, 0x1234);
        assert_eq!(data.ps, "TESTFM");
        assert_eq!(data.pty, 10);
        // The status projection exposes the same decoded fields.
        let status = crate::status::RdsStatus::from_rds(d.rds_data().expect("RDS data"));
        assert_eq!(status.pi, 0x1234);
        assert_eq!(status.ps, "TESTFM");
        assert_eq!(status.pty, 10);
        assert!(status.synced);
    }

    /// Modulate one or more biphase symbol streams onto coherent RDS/RDS2
    /// carriers and run the WFM demodulator over the resulting MPX.  The
    /// tuple is (symbols, subcarrier Hz, symbol offset in symbols).
    fn run_rds_carriers(d: &mut WfmDemod, carriers: &[(&[f32], f32, f32)]) {
        let fs = 256_000.0f32;
        let pilot_phase = std::f32::consts::FRAC_PI_6;
        let total = carriers
            .iter()
            .map(|(symbols, _, _)| (symbols.len() as f32 / 2375.0 * fs) as usize)
            .max()
            .unwrap_or(0);
        let mut phase = 0.0f32;
        // Each bit is two biphase half-symbol entries in the test stream.
        let mut positions: Vec<f32> = carriers.iter().map(|(_, _, off)| 2.0 * off).collect();
        let mut block = Vec::with_capacity(5120);
        for n in 0..total {
            let t = n as f32 / fs;
            let pilot = 0.09 * (TAU * 19_000.0 * t + pilot_phase).cos();
            let mut rds = 0.0;
            for (i, (symbols, carrier_hz, _)) in carriers.iter().enumerate() {
                let symbol = symbols[(positions[i] as usize).min(symbols.len() - 1)];
                // The RDS/RDS2 subcarriers are locked to the pilot; each
                // carrier phase is the pilot-phase multiple given by its
                // subcarrier frequency ratio (3, 3.5, 3.75 or 4).
                let carrier_phase =
                    (carrier_hz / 19_000.0) * pilot_phase + std::f32::consts::FRAC_PI_2;
                rds += symbol * (TAU * carrier_hz * t + carrier_phase).cos();
                positions[i] += 2375.0 / fs;
            }
            let dev = (pilot + 0.03 * rds) * 75_000.0;
            phase = (phase + dev / fs).rem_euclid(1.0);
            let a = phase * TAU;
            block.push(Complex32::new(a.cos(), a.sin()));
            if block.len() == 5120 {
                d.process(&block, 0.0);
                block.clear();
            }
        }
    }

    #[test]
    fn rds2_per_carrier_state_is_independent() {
        let cfg = ChannelConfig {
            demod: DemodType::Wfm,
            samprate: 256_000,
            channels: 2,
            rds2: true,
            ..Default::default()
        };
        // Two upper streams carry different tunnelled 0A PS names.  Use
        // separate demodulators because a coherent noiseless test signal
        // leaks through the finite stopband strongly enough for the
        // amplitude-insensitive slicer of another stream to decode it.
        let a = rds_symbols_from_groups(&legacy_ps_groups(0, b"RDS2A   "));
        let mut d1 = WfmDemod::new(&cfg, 0.02, 256_000);
        run_rds_carriers(
            &mut d1,
            &[(&a, RDS2_HZ as f32, RdsDataStream::Data1.symbol_offset())],
        );
        let b = rds_symbols_from_groups(&legacy_ps_groups(0, b"RDS2B   "));
        let mut d3 = WfmDemod::new(&cfg, 0.02, 256_000);
        run_rds_carriers(
            &mut d3,
            &[(&b, RDS3_HZ as f32, RdsDataStream::Data3.symbol_offset())],
        );

        let data1 = d1
            .rds_data_for(RdsDataStream::Data1)
            .expect("stream 1 state");
        let data3 = d3
            .rds_data_for(RdsDataStream::Data3)
            .expect("stream 3 state");
        assert!(data1.synced, "66.5 kHz stream did not sync");
        assert!(data3.synced, "76 kHz stream did not sync");
        assert_eq!(data1.stream, RdsDataStream::Data1);
        assert_eq!(data3.stream, RdsDataStream::Data3);
        assert_eq!(
            data1.ps, "RDS2A",
            "stream1 groups {} last {:?}",
            data1.groups, data1.last_group
        );
        assert_eq!(
            data3.ps, "RDS2B",
            "stream3 groups {} last {:?}",
            data3.groups, data3.last_group
        );
        assert_eq!(
            data1.rds2.last_group.expect("type C group").function,
            Rds2Function::LegacyTunnel
        );
        assert_eq!(
            data3.rds2.last_group.expect("type C group").function,
            Rds2Function::LegacyTunnel
        );
        let carriers = d1.rds_carriers();
        assert!(carriers.iter().all(Option::is_some));
    }

    #[test]
    fn rds2_71_25_carrier_decodes_type_c_oda_channel() {
        let cfg = ChannelConfig {
            demod: DemodType::Wfm,
            samprate: 256_000,
            channels: 2,
            rds2: true,
            ..Default::default()
        };
        let mut d = WfmDemod::new(&cfg, 0.02, 256_000);
        // FH=10 000000 assigns channel 5 to AID 0xCD46; FH=01 000101 is a
        // type C ODA group on channel 5 with a distinctive 7-byte payload.
        let mut groups = Vec::new();
        for _ in 0..10 {
            groups.push([0x8005, 0xcd46, 0x0102, 0x0304]);
            groups.push([0x4511, 0x2233, 0x4455, 0x6677]);
        }
        // End on the payload so a mutually complete final group is the last
        // one the decoder publishes.
        groups.push([0x4511, 0x2233, 0x4455, 0x6677]);
        let symbols = rds_symbols_from_groups(&groups);
        run_rds_carriers(
            &mut d,
            &[(
                &symbols,
                RDS2B_HZ as f32,
                RdsDataStream::Data2.symbol_offset(),
            )],
        );

        let data = d
            .rds_data_for(RdsDataStream::Data2)
            .expect("71.25 kHz state");
        assert!(
            data.synced,
            "71.25 kHz stream did not sync (groups {})",
            data.groups
        );
        assert_eq!(data.stream, RdsDataStream::Data2);
        assert_eq!(data.rds2.channel_aid(5), Some(0xcd46));
        let group = data.rds2.last_group.expect("type C group");
        assert_eq!(
            group.function,
            Rds2Function::OdaChannel { channel: 5 },
            "groups {} last {:?}",
            data.groups,
            group
        );
        assert_eq!(
            group.payload,
            Some([0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77])
        );
        assert_eq!(
            data.rds2.channel_payload(5).expect("payload").data,
            [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77]
        );
    }

    #[test]
    fn stereo_matrix_recovers_l_minus_r() {
        let fs = 256_000.0f64;
        let block_len = 5120usize;
        let blocks = 60usize;
        let audio_hz = 1_000.0f64;
        let df = 15_000.0f64;
        let cfg = ChannelConfig {
            demod: DemodType::Wfm,
            samprate: 256_000,
            channels: 2,
            low: -100_000.0,
            high: 100_000.0,
            ..Default::default()
        };
        let mut d = WfmDemod::new(&cfg, 0.02, 256_000);
        let mut phase = 0.0f32;
        let mut n = 0usize;
        let mut energy = [0.0f64; 2];
        let mut count = 0usize;
        for b in 0..blocks {
            let mut block = Vec::with_capacity(block_len);
            for _ in 0..block_len {
                let t = n as f64 / fs;
                let angle = std::f64::consts::TAU * audio_hz * t;
                let pilot_angle = std::f64::consts::TAU * 19_000.0 * t;
                let left = angle.sin();
                let right = 0.0;
                let mono = 0.5 * (left + right);
                let diff = 0.5 * (left - right);
                // Pilot sine and L-R on the quadrature 38 kHz sine are the
                // convention wfm.c demodulates (`Carrier is in quadrature`).
                let dev = (df * (mono + diff * (2.0 * pilot_angle).sin())
                    + 6_750.0 * pilot_angle.sin())
                    / fs;
                phase = (phase + dev as f32).rem_euclid(1.0);
                let a = phase * TAU;
                block.push(Complex32::new(a.cos(), a.sin()));
                n += 1;
            }
            let out = d.process(&block, 0.0);
            if out.channels == 2 && b >= 15 {
                for (i, s) in out.samples.iter().enumerate() {
                    energy[i % 2] += (*s as f64) * (*s as f64);
                }
                count += out.samples.len() / 2;
            }
        }
        let left = (energy[0] / count as f64).sqrt();
        let right = (energy[1] / count as f64).sqrt();
        assert!(left > 0.01, "L-R was not recovered (left RMS {left})");
        assert!(
            left > 8.0 * right,
            "stereo separation lost: left {left}, right {right}"
        );
    }

    /// The WFM L+R (mono) path is a REAL-output filter, like `mono.output.r`
    /// in wfm.c.  For a sinusoidal deviation of peak `df` the discriminator
    /// emits `2*df/fs` (half-cycles/sample), the real filter applies its
    /// `sqrt(2)` c2r gain and the output gain is `2*headroom*fs/bw`, so the
    /// audio RMS is exactly `4*df*headroom/bw` — flat de-emphasis, tone near
    /// the middle of the 50 Hz..15 kHz passband.  The old code took `.re` of a
    /// complex filter, which is half that (6 dB low).
    #[test]
    fn mono_and_stereo_lr_levels_use_the_real_filter() {
        let fs = 256_000.0f32;
        let block_len = 5120usize; // 20 ms of composite at 256 kHz
        let blocks = 50usize;
        // 7.5 kHz audio tone at 15 kHz peak deviation; stereo adds the pilot.
        let audio_hz = 7_500.0f32;
        let df_hz = 15_000.0f32;
        let run = |channels: u8, pilot: bool| -> (f32, f32) {
            let cfg = ChannelConfig {
                demod: DemodType::Wfm,
                samprate: 256_000,
                channels,
                low: -100_000.0,
                high: 100_000.0,
                ..Default::default()
            };
            let mut d = WfmDemod::new(&cfg, 0.02, 256_000);
            let mut phase = 0.0f32;
            let mut n = 0usize;
            let mut energy = [0.0f64; 2];
            let mut count = 0usize;
            for b in 0..blocks {
                let mut block = Vec::with_capacity(block_len);
                for _ in 0..block_len {
                    // f64 time: f32 loses enough phase precision over ~1 s to
                    // smear the 19 kHz pilot outside its +/-50 Hz filter.
                    let t = n as f64 / fs as f64;
                    let audio = (audio_hz as f64 * t * std::f64::consts::TAU).sin() as f32;
                    let p = if pilot {
                        0.09 * (19_000.0f64 * t * std::f64::consts::TAU).sin() as f32
                    } else {
                        0.0
                    };
                    let dev = (df_hz * audio + 75_000.0 * p) / fs;
                    phase = (phase + dev).rem_euclid(1.0);
                    let a = phase * TAU;
                    block.push(Complex32::new(a.cos(), a.sin()));
                    n += 1;
                }
                let out = d.process(&block, 0.0);
                let ch = out.channels.max(1) as usize;
                // Skip the filter warm-up (first 10 blocks).
                if b >= 10 {
                    for (i, s) in out.samples.iter().enumerate() {
                        energy[i % ch] += (*s as f64) * (*s as f64);
                    }
                    count += out.samples.len() / ch;
                }
            }
            let e = energy[0] / count as f64;
            let e2 = if channels == 2 {
                energy[1] / count as f64
            } else {
                e
            };
            ((e.sqrt()) as f32, e2.sqrt() as f32)
        };
        // Expected RMS from the wfm.c gain chain (no de-emphasis, rate == 1).
        let cfg = ChannelConfig::default();
        let bw = 200_000.0f32;
        let expected = 4.0 * df_hz * cfg.headroom / bw;
        let (mono_l, _) = run(1, false);
        assert!(
            (mono_l / expected - 1.0).abs() < 0.05,
            "mono RMS {mono_l}, expected {expected}"
        );
        // With a pilot and L == R there is no 38 kHz difference signal, so
        // both stereo outputs must carry the same mono level (L+R correct).
        let (left, right) = run(2, true);
        assert!(
            (left / expected - 1.0).abs() < 0.05,
            "stereo L RMS {left}, expected {expected}"
        );
        assert!(
            (right / expected - 1.0).abs() < 0.05,
            "stereo R RMS {right}, expected {expected}"
        );
        assert!(
            (left - right).abs() < 1e-3,
            "L and R differ for an L==R signal: {left} vs {right}"
        );
    }
}
