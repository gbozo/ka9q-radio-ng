//! Native HydraSDR source loaded at run time with `dlopen`.
//!
//! HydraSDR's host library exposes an Airspy-style callback API but with a
//! single `set_gain(type, value)` entry point for LNA/RF/mixer/filter/VGA and
//! AGC controls.  This backend requests INT16 IQ, normalizes to ±1 and keeps
//! C's stage/AGC configuration keys.

use std::collections::VecDeque;
use std::os::raw::{c_char, c_int, c_void};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};

use libloading::Library;
use num_complex::Complex32;

use super::{FrontendConfig, Source};
use crate::{Error, Result};

type OpenFn = unsafe extern "C" fn(*mut *mut c_void) -> c_int;
type OpenSnFn = unsafe extern "C" fn(*mut *mut c_void, u64) -> c_int;
type CloseFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type SetSampleTypeFn = unsafe extern "C" fn(*mut c_void, c_int) -> c_int;
type SetSampleRateFn = unsafe extern "C" fn(*mut c_void, u32) -> c_int;
type SetFreqFn = unsafe extern "C" fn(*mut c_void, u64) -> c_int;
type SetGainFn = unsafe extern "C" fn(*mut c_void, c_int, u8) -> c_int;
type SetBiasFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type StartRxFn = unsafe extern "C" fn(*mut c_void, RxCallback, *mut c_void) -> c_int;
type StopRxFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type ErrorNameFn = unsafe extern "C" fn(c_int) -> *const c_char;

const SAMPLE_INT16_IQ: c_int = 2;
const GAIN_LNA: c_int = 0;
const GAIN_RF: c_int = 1;
const GAIN_MIXER: c_int = 2;
const GAIN_FILTER: c_int = 3;
const GAIN_VGA: c_int = 4;
const GAIN_LINEARITY: c_int = 5;
const GAIN_SENSITIVITY: c_int = 6;
const GAIN_LNA_AGC: c_int = 7;
const GAIN_RF_AGC: c_int = 8;
const GAIN_MIXER_AGC: c_int = 9;
const GAIN_FILTER_AGC: c_int = 10;

#[repr(C)]
struct HydrasdrTransfer {
    device: *mut c_void,
    ctx: *mut c_void,
    samples: *mut c_void,
    sample_count: c_int,
    dropped_samples: u64,
    sample_type: c_int,
}

type RxCallback = unsafe extern "C" fn(*mut HydrasdrTransfer) -> c_int;

struct Api {
    _lib: Arc<Library>,
    open: OpenFn,
    open_sn: Option<OpenSnFn>,
    close: CloseFn,
    set_sample_type: SetSampleTypeFn,
    set_sample_rate: SetSampleRateFn,
    set_freq: SetFreqFn,
    set_gain: SetGainFn,
    set_bias: Option<SetBiasFn>,
    start_rx: StartRxFn,
    stop_rx: StopRxFn,
    error_name: Option<ErrorNameFn>,
}

impl Api {
    fn load() -> Result<Self> {
        let mut lib = None;
        let mut last = None;
        for name in [
            "libhydrasdr.so.0",
            "libhydrasdr.so",
            "/usr/lib/x86_64-linux-gnu/libhydrasdr.so.0",
            "/usr/local/lib/libhydrasdr.so",
        ] {
            match unsafe { Library::new(name) } {
                Ok(l) => {
                    lib = Some(Arc::new(l));
                    break;
                }
                Err(e) => last = Some(e),
            }
        }
        let lib = lib.ok_or_else(|| {
            Error::Unavailable(format!(
                "libhydrasdr not found ({}); use hardware = soapy",
                last.map(|e| e.to_string()).unwrap_or_default()
            ))
        })?;
        unsafe {
            Ok(Self {
                open: *lib.get(b"hydrasdr_open")?,
                open_sn: lib.get(b"hydrasdr_open_sn").ok().map(|s| *s),
                close: *lib.get(b"hydrasdr_close")?,
                set_sample_type: *lib.get(b"hydrasdr_set_sample_type")?,
                set_sample_rate: *lib.get(b"hydrasdr_set_samplerate")?,
                set_freq: *lib.get(b"hydrasdr_set_freq")?,
                set_gain: *lib.get(b"hydrasdr_set_gain")?,
                set_bias: lib.get(b"hydrasdr_set_rf_bias").ok().map(|s| *s),
                start_rx: *lib.get(b"hydrasdr_start_rx")?,
                stop_rx: *lib.get(b"hydrasdr_stop_rx")?,
                error_name: lib.get(b"hydrasdr_error_name").ok().map(|s| *s),
                _lib: lib,
            })
        }
    }

    fn error(&self, rc: c_int, what: &str) -> Error {
        let name = self
            .error_name
            .map(|f| unsafe {
                let p = f(rc);
                if p.is_null() {
                    String::new()
                } else {
                    std::ffi::CStr::from_ptr(p).to_string_lossy().into_owned()
                }
            })
            .unwrap_or_default();
        Error::frontend(format!("{what}: {name} ({rc})"))
    }

    fn set(&self, dev: *mut c_void, kind: c_int, value: u8, what: &str) -> Result<()> {
        let rc = unsafe { (self.set_gain)(dev, kind, value) };
        if rc != 0 {
            Err(self.error(rc, what))
        } else {
            Ok(())
        }
    }
}

struct Queue {
    samples: VecDeque<Complex32>,
    stopped: bool,
    error: Option<String>,
}

struct CallbackCtx {
    queue: Mutex<Queue>,
    cond: Condvar,
}

unsafe extern "C" fn rx_callback(transfer: *mut HydrasdrTransfer) -> c_int {
    if transfer.is_null() {
        return -1;
    }
    let t = unsafe { &*transfer };
    if t.ctx.is_null() || t.samples.is_null() || t.sample_count <= 0 {
        return 0;
    }
    let ctx = unsafe { &*(t.ctx as *const CallbackCtx) };
    let n = t.sample_count as usize;
    let raw = unsafe { std::slice::from_raw_parts(t.samples as *const i16, n * 2) };
    let mut q = ctx.queue.lock().unwrap();
    for pair in raw.chunks_exact(2) {
        q.samples.push_back(Complex32::new(
            pair[0] as f32 / 32768.0,
            pair[1] as f32 / 32768.0,
        ));
    }
    while q.samples.len() > 8 * 1024 * 1024 {
        q.samples.pop_front();
    }
    ctx.cond.notify_all();
    0
}

pub struct HydraSdrSource {
    api: Api,
    dev: *mut c_void,
    ctx: Arc<CallbackCtx>,
    samprate: f64,
    frequency: f64,
    converter: f64,
    calibrate: f64,
    gains: [u8; 5],
    overranges: u64,
    stopped: AtomicBool,
}

unsafe impl Send for HydraSdrSource {}

impl HydraSdrSource {
    pub fn open(cfg: &FrontendConfig) -> Result<Self> {
        let api = Api::load()?;
        let mut dev: *mut c_void = std::ptr::null_mut();
        let rc = if let (Some(serial), Some(open_sn)) = (cfg.serial.as_deref(), api.open_sn) {
            let sn = serial
                .parse::<u64>()
                .map_err(|_| Error::config(format!("invalid HydraSDR serial '{serial}'")))?;
            unsafe { open_sn(&mut dev, sn) }
        } else {
            unsafe { (api.open)(&mut dev) }
        };
        if rc != 0 || dev.is_null() {
            return Err(api.error(rc, "hydrasdr_open"));
        }

        let ctx = Arc::new(CallbackCtx {
            queue: Mutex::new(Queue {
                samples: VecDeque::new(),
                stopped: false,
                error: None,
            }),
            cond: Condvar::new(),
        });
        let gains = initial_gains(cfg);
        let setup = (|| -> Result<()> {
            let rc = unsafe { (api.set_sample_type)(dev, SAMPLE_INT16_IQ) };
            if rc != 0 {
                return Err(api.error(rc, "hydrasdr_set_sample_type"));
            }
            let rc = unsafe { (api.set_sample_rate)(dev, cfg.samprate.round() as u32) };
            if rc != 0 {
                return Err(api.error(rc, "hydrasdr_set_samplerate"));
            }
            let device_hz = ((cfg.frequency + cfg.converter) / (1.0 + cfg.calibrate))
                .round()
                .max(0.0) as u64;
            let rc = unsafe { (api.set_freq)(dev, device_hz) };
            if rc != 0 {
                return Err(api.error(rc, "hydrasdr_set_freq"));
            }
            if let Some(step) = cfg.hydrasdr_gainstep {
                let preset = if cfg.hydrasdr_linearity {
                    GAIN_LINEARITY
                } else {
                    GAIN_SENSITIVITY
                };
                let _ = api.set(dev, preset, step.min(31) as u8, "hydrasdr_set_gain(preset)");
            }
            for (kind, value, name) in [
                (GAIN_LNA, gains[0], "hydrasdr_set_gain(LNA)"),
                (GAIN_RF, gains[1], "hydrasdr_set_gain(RF)"),
                (GAIN_MIXER, gains[2], "hydrasdr_set_gain(MIXER)"),
                (GAIN_FILTER, gains[3], "hydrasdr_set_gain(FILTER)"),
                (GAIN_VGA, gains[4], "hydrasdr_set_gain(VGA)"),
                (
                    GAIN_LNA_AGC,
                    u8::from(cfg.hydrasdr_lna_agc),
                    "hydrasdr_set_gain(LNA_AGC)",
                ),
                (
                    GAIN_RF_AGC,
                    u8::from(cfg.hydrasdr_rf_agc),
                    "hydrasdr_set_gain(RF_AGC)",
                ),
                (
                    GAIN_MIXER_AGC,
                    u8::from(cfg.hydrasdr_mixer_agc),
                    "hydrasdr_set_gain(MIXER_AGC)",
                ),
                (
                    GAIN_FILTER_AGC,
                    u8::from(cfg.hydrasdr_filter_agc),
                    "hydrasdr_set_gain(FILTER_AGC)",
                ),
            ] {
                api.set(dev, kind, value, name)?;
            }
            if let Some(set) = api.set_bias {
                let _ = unsafe { set(dev, u8::from(cfg.bias)) };
            }
            Ok(())
        })();
        if let Err(e) = setup {
            unsafe {
                (api.close)(dev);
            }
            return Err(e);
        }

        let source = Self {
            api,
            dev,
            ctx,
            samprate: cfg.samprate,
            frequency: cfg.frequency,
            converter: cfg.converter,
            calibrate: cfg.calibrate,
            gains,
            overranges: 0,
            stopped: AtomicBool::new(false),
        };
        let ctx_ptr = Arc::as_ptr(&source.ctx) as *mut c_void;
        let rc = unsafe { (source.api.start_rx)(source.dev, rx_callback, ctx_ptr) };
        if rc != 0 {
            unsafe {
                (source.api.close)(source.dev);
            }
            return Err(source.api.error(rc, "hydrasdr_start_rx"));
        }
        Ok(source)
    }
}

fn initial_gains(cfg: &FrontendConfig) -> [u8; 5] {
    [
        cfg.hydrasdr_lna.unwrap_or(14),
        cfg.hydrasdr_rf.unwrap_or(14),
        cfg.hydrasdr_mixer.unwrap_or(12),
        cfg.hydrasdr_filter.unwrap_or(12),
        cfg.hydrasdr_vga.unwrap_or(13),
    ]
}

impl Source for HydraSdrSource {
    fn sample_rate(&self) -> f64 {
        self.samprate
    }
    fn frequency(&self) -> f64 {
        self.frequency
    }
    fn is_real(&self) -> bool {
        false
    }
    fn bits_per_sample(&self) -> u32 {
        16
    }
    fn description(&self) -> String {
        "HydraSDR (libhydrasdr)".into()
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let mut q = self.ctx.queue.lock().unwrap();
        while q.samples.is_empty() && !q.stopped {
            q = self.ctx.cond.wait(q).unwrap();
        }
        if let Some(e) = &q.error {
            return Err(Error::frontend(e.clone()));
        }
        let n = out.len().min(q.samples.len());
        for slot in out.iter_mut().take(n) {
            *slot = q.samples.pop_front().unwrap();
        }
        Ok(n)
    }
    fn tune(&mut self, hz: f64) -> Result<f64> {
        let device_hz = ((hz + self.converter) / (1.0 + self.calibrate))
            .round()
            .max(0.0);
        let rc = unsafe { (self.api.set_freq)(self.dev, device_hz as u64) };
        if rc != 0 {
            return Err(self.api.error(rc, "hydrasdr_set_freq"));
        }
        self.frequency = device_hz * (1.0 + self.calibrate) - self.converter;
        Ok(self.frequency)
    }
    fn set_calibration(&mut self, cal: f64) -> Result<()> {
        self.calibrate = cal;
        let hz = self.frequency;
        self.tune(hz)?;
        Ok(())
    }
    fn set_gain(&mut self, db: f32) -> Result<f32> {
        let vga = db.clamp(0.0, 15.0).round() as u8;
        self.api
            .set(self.dev, GAIN_VGA, vga, "hydrasdr_set_gain(VGA)")?;
        self.gains[4] = vga;
        Ok(vga as f32)
    }
    fn gain_db(&self) -> Option<f32> {
        Some(self.gains.iter().map(|v| *v as f32).sum())
    }
    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        if let Some(set) = self.api.set_bias {
            let rc = unsafe { set(self.dev, u8::from(on)) };
            if rc != 0 {
                return Err(self.api.error(rc, "hydrasdr_set_rf_bias"));
            }
        }
        Ok(())
    }
    fn overranges(&self) -> u64 {
        self.overranges
    }
    fn shutdown(&mut self) -> Result<()> {
        if !self.stopped.swap(true, Ordering::SeqCst) {
            unsafe {
                (self.api.stop_rx)(self.dev);
                (self.api.close)(self.dev);
            }
            let mut q = self.ctx.queue.lock().unwrap();
            q.stopped = true;
            self.ctx.cond.notify_all();
        }
        Ok(())
    }
}

impl Drop for HydraSdrSource {
    fn drop(&mut self) {
        let _ = self.shutdown();
    }
}
