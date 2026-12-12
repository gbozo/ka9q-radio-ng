//! Front-end sources (`sig_gen.c`, `rtlsdr.c`, `soapy.c`, ...).
//!
//! All sources expose the same blocking [`Source`] trait.  Hardware is opened
//! at run time (`libRTL-SDR` and SoapySDR via `dlopen`), so building the port
//! does not require any SDR SDK.

pub mod airspy;
pub mod airspyhf;
pub mod beam;
pub mod bladerf;
pub mod file;
pub mod hackrf;
pub mod hydrasdr;
pub mod librtlsdr;
pub mod rtl_tcp;
pub mod sig_gen;
pub mod soapy;

use std::net::SocketAddr;
use std::path::PathBuf;

use num_complex::Complex32;

use crate::config::{parse_bool_opt, parse_number, Dictionary};
use crate::multicast::parse_dest;
use crate::{Error, Result};

/// A source of complex (or real-as-I) baseband samples.
pub trait Source: Send {
    /// Nominal sample rate in Hz.
    fn sample_rate(&self) -> f64;
    /// Current centre frequency in Hz.
    fn frequency(&self) -> f64;
    /// True if the device delivers real samples (the Q component is zero).
    fn is_real(&self) -> bool;
    /// Number of bits per A/D sample (for level calibration).
    fn bits_per_sample(&self) -> u32 {
        16
    }
    /// Front-end description for status beacons.
    fn description(&self) -> String;
    /// Blocking read of up to `buf.len()` complex samples.  Returns the number
    /// of samples written; `Ok(0)` means end of stream.
    fn read(&mut self, buf: &mut [Complex32]) -> Result<usize>;
    /// Tune to a new frequency.  Returns the actual frequency.
    fn tune(&mut self, hz: f64) -> Result<f64>;
    /// Set fractional frequency calibration (`calibrate`).
    fn set_calibration(&mut self, _cal: f64) -> Result<()> {
        Ok(())
    }
    /// Set the crystal correction in parts per million, where the driver or
    /// protocol exposes it separately from `calibrate`.
    fn set_ppm(&mut self, _ppm: i32) -> Result<()> {
        Err(Error::Unavailable(
            "frequency correction not supported by this front end".into(),
        ))
    }
    /// True when the source already applies the configured RF gain and
    /// attenuation to its own samples (the synthetic generator does), so the
    /// reader must not apply the analog-gain correction again.
    fn applies_configured_gain(&self) -> bool {
        false
    }
    /// Enable/disable hardware AGC.
    fn set_agc(&mut self, _on: bool) -> Result<()> {
        Ok(())
    }
    /// Set RTL-SDR direct sampling mode (0/1/2).
    fn set_direct_sampling(&mut self, _mode: i32) -> Result<()> {
        Ok(())
    }
    /// Enable/disable offset tuning.
    fn set_offset_tuning(&mut self, _on: bool) -> Result<()> {
        Ok(())
    }
    /// Whether hardware AGC is currently enabled, where the driver knows.
    fn agc_enabled(&self) -> bool {
        false
    }
    /// Set gain in dB.  Returns the actual gain.
    fn set_gain(&mut self, _db: f32) -> Result<f32> {
        Ok(0.0)
    }
    /// Current RF gain in dB, where the source tracks it.  Used to seed the
    /// front-end status (and therefore `scale_AD`) before the first command.
    fn gain_db(&self) -> Option<f32> {
        None
    }
    /// Current attenuation in dB, where the source tracks it.  Used to seed
    /// the front-end status when the loss came from a hardware setting rather
    /// than an explicit `atten =` request.
    fn attenuation_db(&self) -> Option<f32> {
        None
    }
    /// Set attenuation in dB (RX-888 style).
    fn set_attenuation(&mut self, _db: f32) -> Result<f32> {
        Ok(0.0)
    }
    /// Bias tee control, where supported.
    fn set_bias_tee(&mut self, _on: bool) -> Result<()> {
        Err(Error::Unavailable("bias tee not supported".into()))
    }
    /// Total sample count delivered since start.
    fn samples(&self) -> u64 {
        0
    }
    /// Count of A/D overranges, if reported.
    fn overranges(&self) -> u64 {
        0
    }
    /// Latest beam coherence estimate (0..1), where a combiner provides one.
    /// `None` means the source is not a beam or automatic alignment is off.
    fn coherence(&self) -> Option<f32> {
        None
    }
    fn shutdown(&mut self) -> Result<()> {
        Ok(())
    }
}

/// Front-end configuration, parsed from `[global]` and the hardware section.
#[derive(Debug, Clone)]
pub struct FrontendConfig {
    pub hardware: String,
    pub device: String,
    pub description: String,
    /// True when `description` came from the config file rather than the
    /// default; sources that report a device name use this to decide whether
    /// the operator's text wins.
    pub description_explicit: bool,
    pub samprate: f64,
    pub frequency: f64,
    pub calibrate: f64,
    /// Upconverter/downconverter offset in Hz (added when tuning, subtracted
    /// from the reported LO), as in `airspy.c`/`hydrasdr.c`.
    pub converter: f64,
    /// Crystal correction in ppm, passed to drivers that expose it.
    pub ppm: i32,
    pub iface: Option<String>,
    pub gain: Option<f32>,
    pub atten: Option<f32>,
    /// Front-end level calibration added to `gaincal`/`rf_level_cal`.
    pub gaincal: Option<f32>,
    pub agc: bool,
    pub bias: bool,
    pub is_real: bool,
    pub bits: u32,
    /// RTL-SDR direct sampling: 0 = tuner, 1 = I, 2 = Q.
    pub direct_sampling: i32,
    /// RTL-SDR offset tuning (the R82xx rejects it, but keep the request).
    pub offset_tuning: bool,
    pub if_fraction: f32,
    pub min_if: f32,
    pub max_if: f32,
    pub device_index: usize,
    pub serial: Option<String>,
    /// SoapySDR RX channel number.
    pub soapy_channel: usize,
    /// SoapySDR stream format: CF32, CS16 or CS8.
    pub soapy_format: Option<String>,
    /// SoapySDR antenna name (`antenna =`).
    pub antenna: Option<String>,
    /// Explicit SoapySDR library path (`library =`), overriding the built-in
    /// search list.
    pub library: Option<String>,
    /// Requested device bandwidth in Hz (`bandwidth =`), applied through
    /// `SoapySDRDevice_setBandwidth` or a driver-specific setting.
    pub bandwidth: Option<f64>,
    /// Per-element gain requests (`gain-stages = LNA=24,IF=40`), applied in
    /// order after the generic gain/attenuation for devices whose gain is
    /// split across named stages.
    pub gain_stages: Vec<(String, f64)>,
    /// Native HackRF stage settings: `lna-gain` is C's antenna/amp enable,
    /// `mixer-gain` is libhackrf LNA and `if-gain` is VGA.
    pub hackrf_amp: Option<u32>,
    pub hackrf_lna: Option<u32>,
    pub hackrf_vga: Option<u32>,
    /// Native Airspy gain controls and AGC modes.
    pub airspy_lna: Option<u8>,
    pub airspy_mixer: Option<u8>,
    pub airspy_vga: Option<u8>,
    pub airspy_gainstep: Option<u32>,
    pub airspy_linearity: bool,
    pub airspy_lna_agc: bool,
    pub airspy_mixer_agc: bool,
    /// Native Airspy HF+ controls.
    pub airspyhf_agc: bool,
    pub airspyhf_agc_threshold: bool,
    pub airspyhf_att: bool,
    pub airspyhf_lna: bool,
    pub airspyhf_lib_dsp: bool,
    /// Native HydraSDR stage gains and AGC settings.
    pub hydrasdr_lna: Option<u8>,
    pub hydrasdr_rf: Option<u8>,
    pub hydrasdr_mixer: Option<u8>,
    pub hydrasdr_filter: Option<u8>,
    pub hydrasdr_vga: Option<u8>,
    pub hydrasdr_gainstep: Option<u32>,
    pub hydrasdr_linearity: bool,
    pub hydrasdr_lna_agc: bool,
    pub hydrasdr_rf_agc: bool,
    pub hydrasdr_mixer_agc: bool,
    pub hydrasdr_filter_agc: bool,
    /// Coherent spur frequencies to notch in the input FFT (Hz).
    pub spurs: Vec<f64>,
    /// Two-input coherent file beamformer (`hardware = beam`).
    pub beam_a: Option<PathBuf>,
    pub beam_b: Option<PathBuf>,
    pub beam_a_amp: f32,
    pub beam_a_phase: f32,
    pub beam_b_amp: f32,
    pub beam_b_phase: f32,
    /// Fixed signed sample alignment applied before weighting.  Positive
    /// delays that input by inserting zeros; negative advances it by dropping
    /// samples at startup.
    pub beam_a_delay: i64,
    pub beam_b_delay: i64,
    /// Estimate and remove the slowly varying B-to-A complex gain before
    /// applying the user weights.
    pub beam_coherence: bool,
    /// Smoothing time constant for the automatic correction, in seconds.
    pub beam_coherence_time: f32,
    /// Minimum block coherence needed to update the automatic correction.
    pub beam_coherence_min: f32,
    /// Live two-front-end beamformer (`hardware = beam-live`).  Each input is
    /// a complete front-end configuration parsed from its own section.
    pub beam_live_a: Option<Box<FrontendConfig>>,
    pub beam_live_b: Option<Box<FrontendConfig>>,
    /// Section names supplying the live beam inputs (`[a]`/`[b]` by
    /// default).  Kept so radiod does not mistake them for channel sections.
    pub beam_live_a_section: Option<String>,
    pub beam_live_b_section: Option<String>,
    pub file: Option<PathBuf>,
    pub loop_file: bool,
    pub rtl_tcp: Option<SocketAddr>,
    pub soapy_args: Vec<(String, String)>,
    pub siggen: sig_gen::SigGenConfig,
}

impl Default for FrontendConfig {
    fn default() -> Self {
        Self {
            hardware: "sig_gen".into(),
            device: String::new(),
            description: "synthetic".into(),
            description_explicit: false,
            samprate: 2_400_000.0,
            frequency: 100_000_000.0,
            calibrate: 0.0,
            converter: 0.0,
            ppm: 0,
            iface: None,
            gain: None,
            atten: None,
            gaincal: None,
            agc: false,
            bias: false,
            is_real: false,
            bits: 16,
            direct_sampling: 0,
            offset_tuning: false,
            if_fraction: 0.5,
            min_if: -0.5,
            max_if: 0.5,
            device_index: 0,
            serial: None,
            soapy_channel: 0,
            soapy_format: None,
            antenna: None,
            library: None,
            bandwidth: None,
            gain_stages: Vec::new(),
            hackrf_amp: None,
            hackrf_lna: None,
            hackrf_vga: None,
            airspy_lna: None,
            airspy_mixer: None,
            airspy_vga: None,
            airspy_gainstep: None,
            airspy_linearity: false,
            airspy_lna_agc: false,
            airspy_mixer_agc: false,
            airspyhf_agc: false,
            airspyhf_agc_threshold: false,
            airspyhf_att: false,
            airspyhf_lna: false,
            airspyhf_lib_dsp: true,
            hydrasdr_lna: None,
            hydrasdr_rf: None,
            hydrasdr_mixer: None,
            hydrasdr_filter: None,
            hydrasdr_vga: None,
            hydrasdr_gainstep: None,
            hydrasdr_linearity: false,
            hydrasdr_lna_agc: false,
            hydrasdr_rf_agc: false,
            hydrasdr_mixer_agc: false,
            hydrasdr_filter_agc: false,
            spurs: Vec::new(),
            beam_a: None,
            beam_b: None,
            beam_a_amp: 1.0,
            beam_a_phase: 0.0,
            beam_b_amp: 1.0,
            beam_b_phase: 0.0,
            beam_a_delay: 0,
            beam_b_delay: 0,
            beam_coherence: false,
            beam_coherence_time: 0.5,
            beam_coherence_min: 0.15,
            beam_live_a: None,
            beam_live_b: None,
            beam_live_a_section: None,
            beam_live_b_section: None,
            file: None,
            loop_file: true,
            rtl_tcp: None,
            soapy_args: Vec::new(),
            siggen: sig_gen::SigGenConfig::default(),
        }
    }
}

/// True for both spellings of the live beam keyword.
fn is_beam_live_hw(hardware: &str) -> bool {
    matches!(hardware, "beam-live" | "beam_live")
}

impl FrontendConfig {
    /// Parse `[global]` plus the hardware section named by `hardware =`.
    pub fn from_dictionary(dict: &Dictionary) -> Result<Self> {
        Self::from_dictionary_section(dict, None)
    }

    /// Parse one input of a `hardware = beam-live` source.
    ///
    /// With `input_section = Some("a")` the hardware keyword and every
    /// per-device key come from `[a]` instead of `[<hardware>]`, while
    /// `[global]` still supplies the defaults (rate, frequency, interface).
    fn from_dictionary_section(dict: &Dictionary, input_section: Option<&str>) -> Result<Self> {
        let hardware = match input_section {
            Some(section) => dict
                .get_string(section, "hardware", "")
                .to_ascii_lowercase(),
            None => dict
                .get_string("global", "hardware", "")
                .to_ascii_lowercase(),
        };
        let hardware = if hardware.is_empty() {
            if let Some(section) = input_section {
                return Err(Error::config(format!(
                    "beam-live input [{section}] requires hardware = ..."
                )));
            }
            "sig_gen".to_string()
        } else {
            hardware
        };
        // All per-device keys are read from this section.  For a normal
        // source it is the hardware section; for a beam-live input it is the
        // input section itself.
        let hwsec: &str = input_section.unwrap_or(hardware.as_str());
        let mut cfg = Self::default();
        cfg.hardware = hardware.clone();
        cfg.if_fraction = if matches!(
            hardware.as_str(),
            "rtlsdr" | "rtl-sdr" | "rtl" | "soapy" | "bladerf" | "funcube"
        ) {
            0.47
        } else {
            0.5
        };
        if let Some(v) = dict.get("global", "description") {
            cfg.description = v.to_string();
            cfg.description_explicit = true;
        } else {
            // Keep the historical default text for callers that read
            // `FrontendConfig::description` directly; status uses the source
            // description when the operator did not set one.
            cfg.description = "ka9q-radio".to_string();
        }
        cfg.samprate = dict
            .get("global", "samprate")
            .and_then(parse_number)
            .unwrap_or(cfg.samprate);
        cfg.frequency = dict
            .get("global", "frequency")
            .and_then(parse_number)
            .unwrap_or(cfg.frequency);
        cfg.iface = dict
            .get("global", "iface")
            .filter(|s| !s.is_empty())
            .map(str::to_string);
        if let Some(dev) = dict.get(hwsec, "device") {
            cfg.device = dev.to_string();
        }
        if let Some(v) = dict.get(hwsec, "description") {
            cfg.description = v.to_string();
            cfg.description_explicit = true;
        }
        if let Some(v) = dict.get(hwsec, "samprate").and_then(parse_number) {
            cfg.samprate = v;
        } else if let Some(v) = dict.get("global", &format!("{hardware}-samprate")) {
            cfg.samprate = parse_number(v).unwrap_or(cfg.samprate);
        }
        if let Some(v) = dict.get(hwsec, "frequency").and_then(parse_number) {
            cfg.frequency = v;
        }
        if let Some(v) = dict.get(hwsec, "calibrate").and_then(parse_number) {
            cfg.calibrate = v;
        }
        if let Some(v) = dict.get(hwsec, "converter").and_then(parse_number) {
            cfg.converter = v;
        }
        if let Some(v) = dict
            .get(hwsec, "ppm")
            .or_else(|| dict.get(hwsec, "ppm-correction"))
            .or_else(|| dict.get(hwsec, "ppm_correction"))
            .and_then(parse_number)
        {
            cfg.ppm = v.round() as i32;
        }
        if let Some(v) = dict
            .get(hwsec, "if-fraction")
            .or_else(|| dict.get(hwsec, "if_fraction"))
            .and_then(parse_number)
        {
            if v > 0.0 && v <= 0.5 {
                cfg.if_fraction = v as f32;
            }
        }
        for key in ["gain", "rfgain", "rxgain", "fegain", "rf-gain", "rf_gain"] {
            if let Some(v) = dict.get(hwsec, key).and_then(parse_number) {
                cfg.gain = Some(v as f32);
                break;
            }
        }
        for key in [
            "atten", "att", "rfatten", "featten", "rf-att", "rf_att", "rf-gr", "rf_gr",
        ] {
            if let Some(v) = dict.get(hwsec, key).and_then(parse_number) {
                cfg.atten = Some(v as f32);
                break;
            }
        }
        if let Some(v) = dict
            .get(hwsec, "gaincal")
            .or_else(|| dict.get(hwsec, "gain-cal"))
            .and_then(parse_number)
        {
            cfg.gaincal = Some(v as f32);
        }
        if let Some(v) = dict.get(hwsec, "agc") {
            cfg.agc = crate::config::parse_bool(v);
        } else if hardware == "funcube" {
            // funcube.c defaults AGC on.
            cfg.agc = true;
        }
        let bias_key = ["bias", "bias-t", "bias_tee", "bias-tee"]
            .iter()
            .find(|k| dict.get(hwsec, k).is_some());
        if let Some(v) = bias_key.and_then(|k| dict.get(hwsec, k)) {
            cfg.bias = crate::config::parse_bool(v);
        }
        if let Some(v) = dict.get(hwsec, "isreal") {
            cfg.is_real = crate::config::parse_bool(v);
        }
        if let Some(v) = dict.get(hwsec, "bits") {
            cfg.bits = v.parse().unwrap_or(cfg.bits);
        }
        if let Some(v) = dict
            .get(hwsec, "direct_sampling")
            .or_else(|| dict.get(hwsec, "direct-sampling"))
        {
            cfg.direct_sampling =
                v.parse()
                    .unwrap_or_else(|_| if crate::config::parse_bool(v) { 1 } else { 0 });
        }
        if cfg.gaincal.is_none() {
            // C's native drivers have per-device reference levels.
            cfg.gaincal = match hardware.as_str() {
                "rx888" => Some(1.4),
                "fobos" => Some(if cfg.direct_sampling != 0 { -0.8 } else { -7.1 }),
                _ => None,
            };
        }
        if let Some(v) = dict
            .get(hwsec, "offset_tuning")
            .or_else(|| dict.get(hwsec, "offset-tuning"))
        {
            cfg.offset_tuning = crate::config::parse_bool(v);
        }
        if let Some(v) = dict.get(hwsec, "serial") {
            cfg.serial = Some(v.to_string());
        }
        if let Some(v) = dict.get(hwsec, "index") {
            cfg.device_index = v.parse().unwrap_or(0);
        }
        if let Some(v) = dict.get(hwsec, "channel") {
            cfg.soapy_channel = v.parse().unwrap_or(0);
        }
        if let Some(v) = dict.get(hwsec, "format") {
            cfg.soapy_format = Some(v.trim().to_ascii_uppercase());
        }
        if let Some(v) = dict.get(hwsec, "antenna") {
            if !v.is_empty() {
                cfg.antenna = Some(v.to_string());
            }
        }
        if let Some(v) = dict.get(hwsec, "library") {
            if !v.is_empty() {
                cfg.library = Some(v.to_string());
            }
        }
        if let Some(v) = dict
            .get(hwsec, "bandwidth")
            .or_else(|| dict.get(hwsec, "bw"))
            .and_then(parse_number)
        {
            if v.is_finite() && v > 0.0 {
                cfg.bandwidth = Some(v);
            }
        }
        if let Some(v) = dict
            .get(hwsec, "gain-stages")
            .or_else(|| dict.get(hwsec, "gain_stages"))
            .or_else(|| dict.get(hwsec, "gain-elements"))
            .or_else(|| dict.get(hwsec, "gainstages"))
        {
            cfg.gain_stages = parse_gain_stages(v)?;
        }
        // C names the per-stage controls in the hardware section.  Soapy
        // modules expose the same stages under vendor names; translate the
        // common ones so existing configs keep their gain split.
        for (key, element) in c_gain_stage_keys(&hardware) {
            if let Some(v) = dict.get(hwsec, key).and_then(parse_number) {
                cfg.gain_stages.push(((*element).to_string(), v));
            }
        }
        if hardware == "hackrf" {
            cfg.hackrf_amp = dict
                .get(hwsec, "lna-gain")
                .and_then(|s| s.parse::<u32>().ok());
            cfg.hackrf_lna = dict
                .get(hwsec, "mixer-gain")
                .and_then(|s| s.parse::<u32>().ok());
            cfg.hackrf_vga = dict
                .get(hwsec, "if-gain")
                .and_then(|s| s.parse::<u32>().ok());
        }
        if hardware == "airspy" {
            cfg.airspy_lna = dict
                .get(hwsec, "lna-gain")
                .and_then(|s| s.parse::<u8>().ok());
            cfg.airspy_mixer = dict
                .get(hwsec, "mixer-gain")
                .and_then(|s| s.parse::<u8>().ok());
            cfg.airspy_vga = dict
                .get(hwsec, "vga-gain")
                .and_then(|s| s.parse::<u8>().ok());
            cfg.airspy_gainstep = dict
                .get(hwsec, "gainstep")
                .and_then(|s| s.parse::<u32>().ok());
            cfg.airspy_linearity = dict
                .get(hwsec, "linearity")
                .map(crate::config::parse_bool)
                .unwrap_or(false);
            cfg.airspy_lna_agc = dict
                .get(hwsec, "lna-agc")
                .map(crate::config::parse_bool)
                .unwrap_or(false);
            cfg.airspy_mixer_agc = dict
                .get(hwsec, "mixer-agc")
                .map(crate::config::parse_bool)
                .unwrap_or(false);
        }
        if hardware == "airspyhf" {
            let get = |key: &str, default: bool| {
                dict.get(hwsec, key)
                    .map(crate::config::parse_bool)
                    .unwrap_or(default)
            };
            cfg.airspyhf_agc = get("hf-agc", false);
            cfg.airspyhf_agc_threshold = get("agc-thresh", false);
            cfg.airspyhf_att = get("hf-att", false);
            cfg.airspyhf_lna = get("hf-lna", false);
            cfg.airspyhf_lib_dsp = get("lib-dsp", true);
        }
        if hardware == "hydrasdr" {
            let gain = |key: &str| dict.get(hwsec, key).and_then(|s| s.parse::<u8>().ok());
            let flag = |key: &str| {
                dict.get(hwsec, key)
                    .map(crate::config::parse_bool)
                    .unwrap_or(false)
            };
            cfg.hydrasdr_lna = gain("lna-gain");
            cfg.hydrasdr_rf = gain("rf-gain");
            cfg.hydrasdr_mixer = gain("mixer-gain");
            cfg.hydrasdr_filter = gain("filter-gain");
            cfg.hydrasdr_vga = gain("vga-gain");
            cfg.hydrasdr_gainstep = dict
                .get(hwsec, "gainstep")
                .and_then(|s| s.parse::<u32>().ok());
            cfg.hydrasdr_linearity = flag("linearity");
            cfg.hydrasdr_lna_agc = flag("lna-agc");
            cfg.hydrasdr_rf_agc = flag("rf-agc");
            cfg.hydrasdr_mixer_agc = flag("mixer-agc");
            cfg.hydrasdr_filter_agc = flag("filter-agc");
        }
        if let Some(list) = dict.get(hwsec, "spurs").or_else(|| dict.get(hwsec, "spur")) {
            for item in list.split(',') {
                if let Some(hz) = parse_number(item) {
                    if hz.is_finite() {
                        cfg.spurs.push(hz);
                    }
                }
            }
        }
        if let Some(v) = dict.get(hwsec, "file").or_else(|| dict.get(hwsec, "path")) {
            cfg.file = Some(PathBuf::from(v));
        }
        if hardware == "beam" || is_beam_live_hw(&hardware) {
            if hardware == "beam" {
                if let Some(v) = dict.get(hwsec, "a").or_else(|| dict.get(hwsec, "input-a")) {
                    cfg.beam_a = Some(PathBuf::from(v));
                }
                if let Some(v) = dict.get(hwsec, "b").or_else(|| dict.get(hwsec, "input-b")) {
                    cfg.beam_b = Some(PathBuf::from(v));
                }
            }
            if let Some(v) = dict.get(hwsec, "a-amp").and_then(parse_number) {
                cfg.beam_a_amp = v as f32;
            }
            if let Some(v) = dict.get(hwsec, "a-phase").and_then(parse_number) {
                cfg.beam_a_phase = v as f32;
            }
            if let Some(v) = dict.get(hwsec, "b-amp").and_then(parse_number) {
                cfg.beam_b_amp = v as f32;
            }
            if let Some(v) = dict.get(hwsec, "b-phase").and_then(parse_number) {
                cfg.beam_b_phase = v as f32;
            }
            for (key, delay) in [
                ("a-delay", &mut cfg.beam_a_delay),
                ("b-delay", &mut cfg.beam_b_delay),
            ] {
                if let Some(v) = dict.get(hwsec, key) {
                    let samples = parse_number(v).ok_or_else(|| {
                        Error::config(format!("{key} must be a number of samples"))
                    })?;
                    if !samples.is_finite() || samples.fract() != 0.0 {
                        return Err(Error::config(format!("{key} must be an integer")));
                    }
                    let samples = samples as i64;
                    if samples.unsigned_abs() > beam::MAX_BEAM_DELAY as u64 {
                        return Err(Error::config(format!(
                            "{key} must be within +/-{} samples",
                            beam::MAX_BEAM_DELAY
                        )));
                    }
                    *delay = samples;
                }
            }
            if let Some(v) = dict.get(hwsec, "coherence") {
                let enabled = if v.trim().eq_ignore_ascii_case("auto") {
                    Some(true)
                } else {
                    parse_bool_opt(v)
                };
                cfg.beam_coherence = enabled.ok_or_else(|| {
                    Error::config("coherence must be auto, yes, on, no, off, 1 or 0")
                })?;
            }
            if let Some(v) = dict
                .get(hwsec, "coherence-time")
                .or_else(|| dict.get(hwsec, "coherence-tau"))
                .and_then(parse_number)
            {
                if !v.is_finite() || v < 0.0 {
                    return Err(Error::config(
                        "coherence-time must be a non-negative number of seconds",
                    ));
                }
                cfg.beam_coherence_time = v as f32;
            }
            if let Some(v) = dict
                .get(hwsec, "coherence-min")
                .or_else(|| dict.get(hwsec, "coherence-threshold"))
                .and_then(parse_number)
            {
                if !v.is_finite() || !(0.0..=1.0).contains(&v) {
                    return Err(Error::config("coherence-min must be between 0 and 1"));
                }
                cfg.beam_coherence_min = v as f32;
            }
        }
        if is_beam_live_hw(&hardware) {
            // A beam-live input may not itself request a live beam: that would
            // silently nest two independently timed combiners.
            if input_section.is_some() {
                return Err(Error::config(
                    "beam-live inputs cannot themselves use hardware = beam-live",
                ));
            }
            let a_section = dict
                .get(hwsec, "a-section")
                .or_else(|| dict.get(hwsec, "input-a-section"))
                .unwrap_or("a")
                .to_string();
            let b_section = dict
                .get(hwsec, "b-section")
                .or_else(|| dict.get(hwsec, "input-b-section"))
                .unwrap_or("b")
                .to_string();
            if a_section.eq_ignore_ascii_case(&b_section) {
                return Err(Error::config(
                    "beam-live a-section and b-section must name different sections",
                ));
            }
            let mut a = Self::from_dictionary_section(dict, Some(&a_section))?;
            let mut b = Self::from_dictionary_section(dict, Some(&b_section))?;
            // The input sections are the most specific place to override rate
            // and frequency; when they are silent, inherit the [beam-live]
            // values (which in turn fall back to [global]/defaults) rather
            // than the generic defaults.  This keeps a single common rate and
            // tune for the pair.
            if dict.get(&a_section, "samprate").is_none() {
                a.samprate = cfg.samprate;
            }
            if dict.get(&b_section, "samprate").is_none() {
                b.samprate = cfg.samprate;
            }
            if dict.get(&a_section, "frequency").is_none() {
                a.frequency = cfg.frequency;
            }
            if dict.get(&b_section, "frequency").is_none() {
                b.frequency = cfg.frequency;
            }
            cfg.beam_live_a_section = Some(a_section);
            cfg.beam_live_b_section = Some(b_section);
            cfg.beam_live_a = Some(Box::new(a));
            cfg.beam_live_b = Some(Box::new(b));
        }
        if let Some(v) = dict.get(hwsec, "loop") {
            cfg.loop_file = crate::config::parse_bool(v);
        }
        if let Some(v) = dict
            .get(hwsec, "rtl_tcp")
            .or_else(|| dict.get(hwsec, "host"))
        {
            cfg.rtl_tcp = parse_dest(v, 1234).ok();
        }
        // Soapy arguments come from `device = driver=...,serial=...`, an
        // explicit `driver =` key, and `args = ...` for any hardware alias.
        {
            if let Some(driver) = dict.get(hwsec, "driver") {
                let driver = driver
                    .trim()
                    .strip_prefix("driver=")
                    .unwrap_or(driver.trim());
                if !driver.is_empty() {
                    cfg.soapy_args
                        .push(("driver".to_string(), driver.to_string()));
                }
            }
            for part in cfg
                .device
                .split(',')
                .chain(dict.get(hwsec, "args").unwrap_or("").split(','))
            {
                if let Some((k, v)) = part.split_once('=') {
                    let k = k.trim();
                    let v = v.trim();
                    if !k.is_empty() && !v.is_empty() {
                        cfg.soapy_args.push((k.to_string(), v.to_string()));
                    }
                }
            }
        }
        if hardware == "soapy"
            && dict.get(hwsec, "frequency").is_none()
            && dict.get("global", "frequency").is_none()
        {
            // soapy.c leaves the device untuned unless `frequency` is set.
            cfg.frequency = 0.0;
        }
        cfg.siggen =
            sig_gen::SigGenConfig::from_dictionary(dict, hwsec, cfg.samprate, cfg.frequency);
        if matches!(
            hardware.as_str(),
            "sig_gen" | "siggen" | "sim" | "demo" | "test"
        ) {
            cfg.is_real = cfg.siggen.real;
        }
        Ok(cfg)
    }

    /// Front-end passband edges reported in status.  C uses per-driver edges,
    /// not one symmetric fraction for every device.
    pub fn fe_edges_hz(&self) -> (f32, f32) {
        self.fe_edges_hz_at(self.samprate as f32)
    }

    /// Passband edges for a specific actual sample rate (Soapy may snap the
    /// requested rate).
    pub fn fe_edges_hz_at(&self, fs: f32) -> (f32, f32) {
        // The live beam's passband is that of its inputs, not a synthetic
        // symmetric fraction.  Use the A input (the phase reference).
        if is_beam_live_hw(&self.hardware) {
            if let Some(a) = &self.beam_live_a {
                return a.fe_edges_hz_at(fs);
            }
        }
        let frac = self.if_fraction * fs;
        match self.hardware.as_str() {
            "airspy" => (-0.47 * fs, -600_000.0),
            "airspyhf" => (-0.43 * fs, 0.43 * fs),
            "hackrf" => {
                let bw = self.bandwidth.unwrap_or(fs as f64 / 2.0) as f32;
                let bw = bw.min(fs / 2.0);
                (-bw, bw)
            }
            "bladerf" => (-fs, fs),
            "funcube" => (-75_000.0, 75_000.0),
            "sdrplay" => (-0.46 * fs, 0.46 * fs),
            "fobos" | "hydrasdr" => (-0.47 * fs, 0.47 * fs),
            "rx888" => {
                if self.direct_sampling != 0 {
                    (15_000.0, 0.5 * fs)
                } else {
                    (-0.5 * fs, -15_000.0)
                }
            }
            "sig_gen" | "siggen" | "sim" | "demo" | "test" if self.is_real => (0.0, 0.5 * fs),
            _ => (-frac, frac),
        }
    }

    pub fn fe_low_edge_hz(&self) -> f32 {
        self.fe_edges_hz().0
    }
    pub fn fe_high_edge_hz(&self) -> f32 {
        self.fe_edges_hz().1
    }
    pub fn min_if_hz(&self) -> f32 {
        self.fe_low_edge_hz()
    }
    pub fn max_if_hz(&self) -> f32 {
        self.fe_high_edge_hz()
    }
}

/// Map C's per-driver gain keys to SoapySDR gain-element names.
///
/// Only the stages whose names are common across the vendor modules are
/// translated; unknown names are ignored rather than failing the device.
fn c_gain_stage_keys(hardware: &str) -> &'static [(&'static str, &'static str)] {
    match hardware {
        "airspy" => &[
            ("lna-gain", "LNA"),
            ("mixer-gain", "MIX"),
            ("vga-gain", "VGA"),
        ],
        "hydrasdr" => &[
            ("lna-gain", "LNA"),
            ("mixer-gain", "MIXER"),
            ("vga-gain", "VGA"),
        ],
        "hackrf" => &[
            ("lna-gain", "AMP"),
            ("mixer-gain", "LNA"),
            ("if-gain", "VGA"),
        ],
        "fobos" => &[("lna-gain", "LNA"), ("vga-gain", "VGA")],
        _ => &[],
    }
}

/// Parse a `gain-stages = NAME=DB, ...` list.
///
/// The names are matched case-insensitively against the driver's
/// `SoapySDRDevice_listGains` output.  Entries are comma-separated in the INI
/// file (a semicolon would start a comment); the parser also accepts
/// semicolons for callers that build the list programmatically.
pub fn parse_gain_stages(text: &str) -> Result<Vec<(String, f64)>> {
    let mut stages = Vec::new();
    for part in text.split([',', ';']) {
        let part = part.trim();
        if part.is_empty() {
            continue;
        }
        let (name, value) = part.split_once('=').ok_or_else(|| {
            Error::config(format!(
                "invalid gain-stages entry '{part}' (expected NAME=DB)"
            ))
        })?;
        let name = name.trim();
        if name.is_empty() {
            return Err(Error::config(format!(
                "invalid gain-stages entry '{part}': empty element name"
            )));
        }
        let value = parse_number(value.trim()).ok_or_else(|| {
            Error::config(format!(
                "invalid gain-stages value '{}' for {name}",
                value.trim()
            ))
        })?;
        stages.push((name.to_string(), value));
    }
    Ok(stages)
}

/// Convert normalised mean sample power (full-scale ±1 per component) to the
/// A/D-full-scale ratio carried by `IF_POWER`.
///
/// Sources already divide integer samples by `2^(bits-1)`, so the bit width
/// cancels; C's `scale_ADpower2FS()` contributes the extra 3 dB for real
/// inputs (a real sine carries half the power of the equivalent I/Q pair).
pub fn if_power_full_scale(normalised_power: f32, is_real: bool) -> f32 {
    if is_real {
        normalised_power * 2.0
    } else {
        normalised_power
    }
}

/// Analog-gain correction applied to every input sample, i.e. C's `scale_AD()`.
///
/// Sources hand the reader samples normalised to ±1 per component, so the A/D
/// width factor of `scale_AD()` cancels out; what remains is the gain that
/// brings a `rf_gain` dB signal down to dBFS: `rf_gain - rf_atten - gaincal`,
/// with the extra 3 dB for real inputs that `scale_ADpower2FS()` also carries.
/// Non-finite fields are ignored, exactly like the C helper.
pub fn scale_ad(rf_gain: f32, rf_atten: f32, rf_level_cal: f32, is_real: bool) -> f32 {
    let mut analog_gain = 0.0f32;
    if rf_gain.is_finite() {
        analog_gain += rf_gain;
    }
    if rf_atten.is_finite() {
        analog_gain -= rf_atten;
    }
    if rf_level_cal.is_finite() {
        analog_gain -= rf_level_cal;
    }
    if is_real {
        analog_gain -= 3.0;
    }
    crate::util::dB2voltage(-analog_gain)
}

/// Instantiate the configured source.
pub fn create_source(cfg: &FrontendConfig) -> Result<Box<dyn Source>> {
    match cfg.hardware.as_str() {
        "sig_gen" | "siggen" | "sim" | "demo" | "test" => Ok(Box::new(sig_gen::SigGen::new(
            cfg.siggen.clone(),
            cfg.samprate,
            cfg.frequency,
        ))),
        "file" | "iq" | "wav" | "rtl_tcp_file" => Ok(Box::new(file::FileSource::open(
            cfg.file
                .clone()
                .ok_or_else(|| Error::config("file source requires file ="))?,
            cfg.samprate,
            cfg.frequency,
            cfg.loop_file,
        )?)),
        "rtl_tcp" | "rtltcp" => Ok(Box::new(rtl_tcp::RtlTcpSource::connect(
            cfg.rtl_tcp
                .ok_or_else(|| Error::config("rtl_tcp source requires host ="))?,
            cfg.samprate,
            cfg.frequency,
        )?)),
        "rtlsdr" | "rtl-sdr" | "rtl" => Ok(Box::new(open_rtlsdr(cfg)?)),
        "beam" => Ok(Box::new(beam::BeamSource::open(cfg)?)),
        "beam-live" | "beam_live" => Ok(Box::new(beam::BeamLiveSource::open(cfg)?)),
        "airspy" => match airspy::AirspySource::open(cfg) {
            Ok(source) => Ok(Box::new(source)),
            Err(e) => {
                eprintln!("airspy: native driver unavailable ({e}); falling back to SoapySDR");
                Ok(Box::new(soapy::SoapySource::open(cfg)?))
            }
        },
        "airspyhf" => match airspyhf::AirspyHfSource::open(cfg) {
            Ok(source) => Ok(Box::new(source)),
            Err(e) => {
                eprintln!("airspyhf: native driver unavailable ({e}); falling back to SoapySDR");
                Ok(Box::new(soapy::SoapySource::open(cfg)?))
            }
        },
        "bladerf" => match bladerf::BladeRfSource::open(cfg) {
            Ok(source) => Ok(Box::new(source)),
            Err(e) => {
                eprintln!("bladerf: native driver unavailable ({e}); falling back to SoapySDR");
                Ok(Box::new(soapy::SoapySource::open(cfg)?))
            }
        },
        "hydrasdr" => match hydrasdr::HydraSdrSource::open(cfg) {
            Ok(source) => Ok(Box::new(source)),
            Err(e) => {
                eprintln!("hydrasdr: native driver unavailable ({e}); falling back to SoapySDR");
                Ok(Box::new(soapy::SoapySource::open(cfg)?))
            }
        },
        "hackrf" => match hackrf::HackRfSource::open(cfg) {
            Ok(source) => Ok(Box::new(source)),
            Err(e) => {
                eprintln!("hackrf: native driver unavailable ({e}); falling back to SoapySDR");
                Ok(Box::new(soapy::SoapySource::open(cfg)?))
            }
        },
        "soapy" | "funcube" | "elad" | "rx888" | "pluto" | "sdrplay" | "lime" | "fobos" => {
            Ok(Box::new(soapy::SoapySource::open(cfg)?))
        }
        other => Err(Error::config(format!(
            "unknown hardware '{other}' (use sig_gen, file, rtl_tcp, rtlsdr or soapy)"
        ))),
    }
}

/// Open the dlopen-based RTL-SDR source and apply the generic front-end
/// settings before the reader starts.
fn open_rtlsdr(cfg: &FrontendConfig) -> Result<librtlsdr::RtlSdrSource> {
    let mut source = if let Some(serial) = cfg.serial.as_deref() {
        librtlsdr::RtlSdrSource::open_serial(serial, cfg.samprate, cfg.frequency)?
    } else {
        librtlsdr::RtlSdrSource::open(cfg.device_index, cfg.samprate, cfg.frequency)?
    };
    if cfg.ppm != 0 {
        source.set_ppm(cfg.ppm);
    }
    if cfg.calibrate != 0.0 {
        source.set_calibration(cfg.calibrate)?;
    }
    if cfg.direct_sampling != 0 {
        source.set_direct_sampling(cfg.direct_sampling)?;
        // C enables direct sampling before programming the LO.  librtlsdr
        // reconfigures the tuner path, so re-apply the frequency afterwards.
        source.tune(cfg.frequency)?;
    }
    if cfg.offset_tuning {
        source.set_offset_tuning(true)?;
    }
    if cfg.bias {
        source.set_bias_tee(true)?;
    }
    if cfg.agc {
        source.set_agc(true)?;
    } else if let Some(gain) = cfg.gain {
        source.set_gain(gain)?;
    }
    Ok(source)
}

/// Resolve the hardware "driver" keyword to a Soapy driver name.
pub fn soapy_driver_name(hardware: &str) -> &str {
    match hardware {
        "rtlsdr" => "rtlsdr",
        "airspy" => "airspy",
        "airspyhf" => "airspyhf",
        "hackrf" => "hackrf",
        "lime" => "lime",
        "bladerf" => "bladerf",
        "pluto" => "plutosdr",
        "sdrplay" => "sdrplay",
        "hydrasdr" => "hydrasdr",
        "fobos" => "fobos",
        "funcube" => "fcdpp",
        "rx888" => "rx888",
        other => other,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn soapy_keys_are_parsed_from_the_hardware_section() {
        let d = Dictionary::parse(
            "[global]\n\
             hardware = soapy\n\
             samprate = 2400000\n\
             [soapy]\n\
             driver = rtlsdr\n\
             args = serial=00000001,remote=tcp://127.0.0.1\n\
             channel = 2\n\
             format = cs16\n\
             antenna = RX2\n\
             gaincal = -91.4\n\
             if-fraction = 0.45\n\
             ppm = -3\n\
             offset_tuning = yes\n\
             description = SDR playground\n",
        )
        .unwrap();
        let cfg = FrontendConfig::from_dictionary(&d).unwrap();
        assert_eq!(cfg.hardware, "soapy");
        assert!(cfg.description_explicit);
        assert_eq!(cfg.description, "SDR playground");
        assert_eq!(cfg.soapy_channel, 2);
        assert_eq!(cfg.soapy_format.as_deref(), Some("CS16"));
        assert_eq!(cfg.antenna.as_deref(), Some("RX2"));
        assert_eq!(cfg.gaincal, Some(-91.4));
        assert_eq!(cfg.ppm, -3);
        assert!(cfg.offset_tuning);
        assert!((cfg.if_fraction - 0.45).abs() < 1e-6);
        assert!(cfg
            .soapy_args
            .iter()
            .any(|(k, v)| k == "driver" && v == "rtlsdr"));
        assert!(cfg
            .soapy_args
            .iter()
            .any(|(k, v)| k == "serial" && v == "00000001"));
    }

    #[test]
    fn soapy_library_bandwidth_and_gain_stages_are_parsed() {
        let d = Dictionary::parse(
            "[global]\nhardware = soapy\n\
             [soapy]\ndriver = sdrplay\n\
             library = /opt/soapy/libSoapySDR.so\n\
             bandwidth = 1536k\n\
             gain-stages = LNA=24, IF = 37, AUX=2\n",
        )
        .unwrap();
        let cfg = FrontendConfig::from_dictionary(&d).unwrap();
        assert_eq!(cfg.library.as_deref(), Some("/opt/soapy/libSoapySDR.so"));
        assert_eq!(cfg.bandwidth, Some(1_536_000.0));
        assert_eq!(
            cfg.gain_stages,
            vec![
                ("LNA".to_string(), 24.0),
                ("IF".to_string(), 37.0),
                ("AUX".to_string(), 2.0),
            ]
        );
    }

    #[test]
    fn gain_stage_syntax_rejects_malformed_entries() {
        assert!(parse_gain_stages("LNA=24,IF=37").is_ok());
        assert!(matches!(parse_gain_stages("LNA"), Err(Error::Config(_))));
        assert!(matches!(parse_gain_stages("=12"), Err(Error::Config(_))));
        assert!(matches!(
            parse_gain_stages("LNA=abc"),
            Err(Error::Config(_))
        ));
        assert_eq!(parse_gain_stages(" , ; ").unwrap(), Vec::new());
    }

    #[test]
    fn soapy_description_is_not_marked_explicit_without_a_config_value() {
        let d =
            Dictionary::parse("[global]\nhardware = soapy\n[soapy]\ndriver = airspy\n").unwrap();
        let cfg = FrontendConfig::from_dictionary(&d).unwrap();
        assert!(!cfg.description_explicit);
        assert_eq!(cfg.description, "ka9q-radio");
    }

    #[test]
    fn gain_and_attenuation_accept_the_c_synonyms() {
        let d = Dictionary::parse(
            "[global]\nhardware = rx888\n[rx888]\nrfgain = 12.5\nrfatten = -3.25\n",
        )
        .unwrap();
        let cfg = FrontendConfig::from_dictionary(&d).unwrap();
        assert_eq!(cfg.gain, Some(12.5));
        assert_eq!(cfg.atten, Some(-3.25));
    }

    #[test]
    fn front_end_edges_use_if_fraction_of_the_sample_rate() {
        let cfg = FrontendConfig {
            samprate: 2_400_000.0,
            if_fraction: 0.47,
            ..FrontendConfig::default()
        };
        assert!((cfg.fe_low_edge_hz() + 1_128_000.0).abs() < 1.0);
        assert!((cfg.fe_high_edge_hz() - 1_128_000.0).abs() < 1.0);
        assert!((cfg.min_if_hz() + 1_128_000.0).abs() < 1.0);
        assert!((cfg.max_if_hz() - 1_128_000.0).abs() < 1.0);
    }

    #[test]
    fn if_power_is_referenced_to_adc_full_scale() {
        assert!((if_power_full_scale(0.25, false) - 0.25).abs() < 1e-6);
        // Real inputs get the same 3 dB that C's scale_ADpower2FS() adds.
        assert!((if_power_full_scale(0.25, true) - 0.5).abs() < 1e-6);
    }

    #[test]
    fn scale_ad_applies_gain_attenuation_and_gaincal() {
        // No calibration: unity, matching C's scale_AD() with all fields NaN.
        assert!((scale_ad(f32::NAN, f32::NAN, f32::NAN, false) - 1.0).abs() < 1e-6);
        // 20 dB of RF gain is scaled back down to dBFS.
        assert!((scale_ad(20.0, f32::NAN, f32::NAN, false) - 0.1).abs() < 1e-5);
        // Attenuation and gaincal are subtracted from that gain.
        assert!((scale_ad(20.0, 6.0, f32::NAN, false) - 10f32.powf(-14.0 / 20.0)).abs() < 1e-5);
        // A finite gaincal raises the analog gain, so it scales samples down:
        // 0 dBm at full scale is the convention.
        assert!((scale_ad(0.0, f32::NAN, -91.4, false) - 10f32.powf(-91.4 / 20.0)).abs() < 1e-8);
        // Real inputs carry an extra 3 dB, like scale_AD().
        assert!(
            (scale_ad(f32::NAN, f32::NAN, f32::NAN, true) - 10f32.powf(3.0 / 20.0)).abs() < 1e-6
        );
        // A zero gaincal is finite and therefore contributes nothing.
        assert!((scale_ad(0.0, 0.0, 0.0, false) - 1.0).abs() < 1e-6);
    }
}
