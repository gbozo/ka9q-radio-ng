//! Native Airspy HF+ source loaded at run time with `dlopen`.
//!
//! libairspyhf delivers complex float samples.  The exposed controls match
//! `airspyhf.c`: HF AGC/threshold, attenuation, LNA/preamp and the library
//! IQ-correction/DSP block.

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
type SetSampleRateFn = unsafe extern "C" fn(*mut c_void, u32) -> c_int;
type GetSampleRatesFn = unsafe extern "C" fn(*mut c_void, *mut u32, u32) -> c_int;
type SetFreqFn = unsafe extern "C" fn(*mut c_void, u32) -> c_int;
type SetAgcFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type SetAttFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type SetLnaFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type SetDspFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type SetCalibrationFn = unsafe extern "C" fn(*mut c_void, i32) -> c_int;
type StartFn = unsafe extern "C" fn(*mut c_void, RxCallback, *mut c_void) -> c_int;
type StopFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type ErrorNameFn = unsafe extern "C" fn(c_int) -> *const c_char;

#[repr(C)]
struct AirspyhfComplex {
    re: f32,
    im: f32,
}

#[repr(C)]
struct AirspyhfTransfer {
    device: *mut c_void,
    ctx: *mut c_void,
    samples: *mut AirspyhfComplex,
    sample_count: c_int,
    dropped_samples: u64,
}

type RxCallback = unsafe extern "C" fn(*mut AirspyhfTransfer) -> c_int;

struct Api {
    _lib: Arc<Library>,
    open: OpenFn,
    open_sn: Option<OpenSnFn>,
    close: CloseFn,
    set_sample_rate: SetSampleRateFn,
    get_sample_rates: Option<GetSampleRatesFn>,
    set_freq: SetFreqFn,
    set_agc: Option<SetAgcFn>,
    set_agc_threshold: Option<SetAgcFn>,
    set_att: Option<SetAttFn>,
    set_lna: Option<SetLnaFn>,
    set_dsp: Option<SetDspFn>,
    set_calibration: Option<SetCalibrationFn>,
    start: StartFn,
    stop: StopFn,
    error_name: Option<ErrorNameFn>,
}

impl Api {
    fn load() -> Result<Self> {
        let mut lib = None;
        let mut last = None;
        for name in [
            "libairspyhf.so.1",
            "libairspyhf.so",
            "/usr/lib/x86_64-linux-gnu/libairspyhf.so.1",
            "/usr/local/lib/libairspyhf.so",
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
                "libairspyhf not found ({}); use hardware = soapy",
                last.map(|e| e.to_string()).unwrap_or_default()
            ))
        })?;
        unsafe {
            Ok(Self {
                open: *lib.get(b"airspyhf_open")?,
                open_sn: lib.get(b"airspyhf_open_sn").ok().map(|s| *s),
                close: *lib.get(b"airspyhf_close")?,
                set_sample_rate: *lib.get(b"airspyhf_set_samplerate")?,
                get_sample_rates: lib.get(b"airspyhf_get_samplerates").ok().map(|s| *s),
                set_freq: *lib.get(b"airspyhf_set_freq")?,
                set_agc: lib.get(b"airspyhf_set_hf_agc").ok().map(|s| *s),
                set_agc_threshold: lib.get(b"airspyhf_set_hf_agc_threshold").ok().map(|s| *s),
                set_att: lib.get(b"airspyhf_set_hf_att").ok().map(|s| *s),
                set_lna: lib.get(b"airspyhf_set_hf_lna").ok().map(|s| *s),
                set_dsp: lib.get(b"airspyhf_set_lib_dsp").ok().map(|s| *s),
                set_calibration: lib.get(b"airspyhf_set_calibration").ok().map(|s| *s),
                start: *lib.get(b"airspyhf_start")?,
                stop: *lib.get(b"airspyhf_stop")?,
                error_name: lib.get(b"airspyhf_error_name").ok().map(|s| *s),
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

unsafe extern "C" fn rx_callback(transfer: *mut AirspyhfTransfer) -> c_int {
    if transfer.is_null() {
        return -1;
    }
    let t = unsafe { &*transfer };
    if t.ctx.is_null() || t.samples.is_null() || t.sample_count <= 0 {
        return 0;
    }
    let ctx = unsafe { &*(t.ctx as *const CallbackCtx) };
    let n = t.sample_count as usize;
    let raw = unsafe { std::slice::from_raw_parts(t.samples, n) };
    let mut q = ctx.queue.lock().unwrap();
    for s in raw {
        q.samples.push_back(Complex32::new(s.re, s.im));
    }
    while q.samples.len() > 8 * 1024 * 1024 {
        q.samples.pop_front();
    }
    ctx.cond.notify_all();
    0
}

pub struct AirspyHfSource {
    api: Api,
    dev: *mut c_void,
    ctx: Arc<CallbackCtx>,
    samprate: f64,
    frequency: f64,
    calibrate: f64,
    overranges: u64,
    stopped: AtomicBool,
}

unsafe impl Send for AirspyHfSource {}

impl AirspyHfSource {
    pub fn open(cfg: &FrontendConfig) -> Result<Self> {
        let api = Api::load()?;
        let mut dev: *mut c_void = std::ptr::null_mut();
        let rc = if let (Some(serial), Some(open_sn)) = (cfg.serial.as_deref(), api.open_sn) {
            let sn = serial
                .parse::<u64>()
                .map_err(|_| Error::config(format!("invalid Airspy HF+ serial '{serial}'")))?;
            unsafe { open_sn(&mut dev, sn) }
        } else {
            unsafe { (api.open)(&mut dev) }
        };
        if rc != 0 || dev.is_null() {
            return Err(api.error(rc, "airspyhf_open"));
        }

        let ctx = Arc::new(CallbackCtx {
            queue: Mutex::new(Queue {
                samples: VecDeque::new(),
                stopped: false,
                error: None,
            }),
            cond: Condvar::new(),
        });
        let mut samprate = cfg.samprate;
        let mut rc = unsafe { (api.set_sample_rate)(dev, samprate.round() as u32) };
        if rc != 0 {
            // HF+ has a fixed list of rates; use its first entry, like C.
            if let Some(get) = api.get_sample_rates {
                let mut buf = [0u32; 16];
                let count = unsafe { get(dev, buf.as_mut_ptr(), 0) };
                if count > 0 {
                    let count = (count as usize).min(buf.len());
                    let count = unsafe { get(dev, buf.as_mut_ptr(), count as u32) }.max(0);
                    if count > 0 {
                        let rate = buf[0];
                        rc = unsafe { (api.set_sample_rate)(dev, rate) };
                        if rc == 0 {
                            samprate = rate as f64;
                        }
                    }
                }
            }
        }
        if rc != 0 {
            unsafe {
                (api.close)(dev);
            }
            return Err(api.error(rc, "airspyhf_set_samplerate"));
        }
        let device_hz = (cfg.frequency / (1.0 + cfg.calibrate)).round().max(0.0) as u32;
        let rc = unsafe { (api.set_freq)(dev, device_hz) };
        if rc != 0 {
            unsafe {
                (api.close)(dev);
            }
            return Err(api.error(rc, "airspyhf_set_freq"));
        }
        if let Some(set) = api.set_agc {
            let _ = unsafe { set(dev, u8::from(cfg.airspyhf_agc)) };
        }
        if let Some(set) = api.set_agc_threshold {
            let _ = unsafe { set(dev, u8::from(cfg.airspyhf_agc_threshold)) };
        }
        if let Some(set) = api.set_att {
            let _ = unsafe { set(dev, u8::from(cfg.airspyhf_att)) };
        }
        if let Some(set) = api.set_lna {
            let _ = unsafe { set(dev, u8::from(cfg.airspyhf_lna)) };
        }
        if let Some(set) = api.set_dsp {
            let _ = unsafe { set(dev, u8::from(cfg.airspyhf_lib_dsp)) };
        }
        if cfg.ppm != 0 {
            if let Some(set) = api.set_calibration {
                let _ = unsafe { set(dev, cfg.ppm * 1000) };
            }
        }

        let source = Self {
            api,
            dev,
            ctx,
            samprate,
            frequency: device_hz as f64 * (1.0 + cfg.calibrate),
            calibrate: cfg.calibrate,
            overranges: 0,
            stopped: AtomicBool::new(false),
        };
        let ctx_ptr = Arc::as_ptr(&source.ctx) as *mut c_void;
        let rc = unsafe { (source.api.start)(source.dev, rx_callback, ctx_ptr) };
        if rc != 0 {
            unsafe {
                (source.api.close)(source.dev);
            }
            return Err(source.api.error(rc, "airspyhf_start"));
        }
        Ok(source)
    }
}

impl Source for AirspyHfSource {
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
        1
    }
    fn description(&self) -> String {
        "Airspy HF+ (libairspyhf)".into()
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
        let device_hz = (hz / (1.0 + self.calibrate)).round().max(0.0) as u32;
        let rc = unsafe { (self.api.set_freq)(self.dev, device_hz) };
        if rc != 0 {
            return Err(self.api.error(rc, "airspyhf_set_freq"));
        }
        self.frequency = device_hz as f64 * (1.0 + self.calibrate);
        Ok(self.frequency)
    }
    fn set_calibration(&mut self, cal: f64) -> Result<()> {
        self.calibrate = cal;
        let hz = self.frequency;
        self.tune(hz)?;
        Ok(())
    }
    fn set_agc(&mut self, on: bool) -> Result<()> {
        if let Some(set) = self.api.set_agc {
            let rc = unsafe { set(self.dev, u8::from(on)) };
            if rc != 0 {
                return Err(self.api.error(rc, "airspyhf_set_hf_agc"));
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
                (self.api.stop)(self.dev);
                (self.api.close)(self.dev);
            }
            let mut q = self.ctx.queue.lock().unwrap();
            q.stopped = true;
            self.ctx.cond.notify_all();
        }
        Ok(())
    }
}

impl Drop for AirspyHfSource {
    fn drop(&mut self) {
        let _ = self.shutdown();
    }
}
