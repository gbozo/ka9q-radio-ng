//! Native HackRF source loaded at run time with `dlopen`.
//!
//! This mirrors the parts of `hackrf.c` that matter to radiod: int8 I/Q
//! samples, LNA/VGA/amp settings, bias/antenna power and a persistent RX
//! stream.  libhackrf is callback based, so the callback feeds a bounded
//! queue that [`Source::read`] drains.

use std::collections::VecDeque;
use std::ffi::CString;
use std::os::raw::{c_char, c_int, c_void};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};

use libloading::Library;
use num_complex::Complex32;

use super::{FrontendConfig, Source};
use crate::{Error, Result};

type InitFn = unsafe extern "C" fn() -> c_int;
type ExitFn = unsafe extern "C" fn() -> c_int;
type OpenFn = unsafe extern "C" fn(*mut *mut c_void) -> c_int;
type OpenSerialFn = unsafe extern "C" fn(*mut *mut c_void, *const c_char) -> c_int;
type CloseFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type SetSampleRateFn = unsafe extern "C" fn(*mut c_void, f64) -> c_int;
type SetBasebandFn = unsafe extern "C" fn(*mut c_void, u32) -> c_int;
type SetFreqFn = unsafe extern "C" fn(*mut c_void, u64) -> c_int;
type SetLnaFn = unsafe extern "C" fn(*mut c_void, u32) -> c_int;
type SetVgaFn = unsafe extern "C" fn(*mut c_void, u32) -> c_int;
type SetAntennaFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type StartRxFn = unsafe extern "C" fn(*mut c_void, RxCallback, *mut c_void) -> c_int;
type StopRxFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type ComputeBwFn = unsafe extern "C" fn(u32) -> u32;
type ErrorNameFn = unsafe extern "C" fn(c_int) -> *const c_char;

#[repr(C)]
struct HackrfTransfer {
    device: *mut c_void,
    buffer: *mut u8,
    buffer_length: c_int,
    valid_length: c_int,
    rx_ctx: *mut c_void,
    tx_ctx: *mut c_void,
}

type RxCallback = unsafe extern "C" fn(*mut HackrfTransfer) -> c_int;

struct Api {
    _lib: Arc<Library>,
    init: InitFn,
    exit: ExitFn,
    open: OpenFn,
    open_serial: Option<OpenSerialFn>,
    close: CloseFn,
    set_sample_rate: SetSampleRateFn,
    set_baseband: Option<SetBasebandFn>,
    set_freq: SetFreqFn,
    set_lna: SetLnaFn,
    set_vga: SetVgaFn,
    set_antenna: SetAntennaFn,
    start_rx: StartRxFn,
    stop_rx: StopRxFn,
    compute_bw: Option<ComputeBwFn>,
    error_name: Option<ErrorNameFn>,
}

impl Api {
    fn load() -> Result<Self> {
        let mut lib = None;
        let mut last = None;
        for name in [
            "libhackrf.so.0",
            "libhackrf.so",
            "/usr/lib/x86_64-linux-gnu/libhackrf.so.0",
            "/usr/local/lib/libhackrf.so",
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
                "libhackrf not found ({}); use hardware = soapy",
                last.map(|e| e.to_string()).unwrap_or_default()
            ))
        })?;
        unsafe {
            Ok(Self {
                init: *lib.get(b"hackrf_init")?,
                exit: *lib.get(b"hackrf_exit")?,
                open: *lib.get(b"hackrf_open")?,
                open_serial: lib.get(b"hackrf_open_by_serial").ok().map(|s| *s),
                close: *lib.get(b"hackrf_close")?,
                set_sample_rate: *lib.get(b"hackrf_set_sample_rate")?,
                set_baseband: lib
                    .get(b"hackrf_set_baseband_filter_bandwidth")
                    .ok()
                    .map(|s| *s),
                set_freq: *lib.get(b"hackrf_set_freq")?,
                set_lna: *lib.get(b"hackrf_set_lna_gain")?,
                set_vga: *lib.get(b"hackrf_set_vga_gain")?,
                set_antenna: *lib.get(b"hackrf_set_antenna_enable")?,
                start_rx: *lib.get(b"hackrf_start_rx")?,
                stop_rx: *lib.get(b"hackrf_stop_rx")?,
                compute_bw: lib
                    .get(b"hackrf_compute_baseband_filter_bw_round_down_lt")
                    .ok()
                    .map(|s| *s),
                error_name: lib.get(b"hackrf_error_name").ok().map(|s| *s),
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

unsafe extern "C" fn rx_callback(transfer: *mut HackrfTransfer) -> c_int {
    if transfer.is_null() {
        return -1;
    }
    let t = unsafe { &*transfer };
    if t.rx_ctx.is_null() {
        return -1;
    }
    let ctx = unsafe { &*(t.rx_ctx as *const CallbackCtx) };
    let len = t.valid_length.max(0) as usize;
    if !t.buffer.is_null() && len >= 2 {
        let raw = unsafe { std::slice::from_raw_parts(t.buffer as *const i8, len) };
        let mut q = ctx.queue.lock().unwrap();
        for pair in raw.chunks_exact(2) {
            q.samples.push_back(Complex32::new(
                pair[0] as f32 / 128.0,
                pair[1] as f32 / 128.0,
            ));
        }
        // Bound the queue so a stalled reader cannot grow memory without
        // limit; C's libhackrf transfer queue drops naturally.
        while q.samples.len() > 8 * 1024 * 1024 {
            q.samples.pop_front();
        }
        ctx.cond.notify_all();
    }
    0
}

pub struct HackRfSource {
    api: Api,
    dev: *mut c_void,
    ctx: Arc<CallbackCtx>,
    samprate: f64,
    frequency: f64,
    converter: f64,
    calibrate: f64,
    lna: u32,
    vga: u32,
    overranges: u64,
    stopped: AtomicBool,
}

unsafe impl Send for HackRfSource {}

impl HackRfSource {
    pub fn open(cfg: &FrontendConfig) -> Result<Self> {
        let api = Api::load()?;
        let rc = unsafe { (api.init)() };
        if rc != 0 {
            return Err(api.error(rc, "hackrf_init"));
        }
        let mut dev: *mut c_void = std::ptr::null_mut();
        let rc = if let (Some(serial), Some(open_serial)) = (cfg.serial.as_deref(), api.open_serial)
        {
            let serial = CString::new(serial).map_err(|_| Error::config("bad HackRF serial"))?;
            unsafe { open_serial(&mut dev, serial.as_ptr()) }
        } else {
            unsafe { (api.open)(&mut dev) }
        };
        if rc != 0 || dev.is_null() {
            unsafe {
                (api.exit)();
            }
            return Err(api.error(rc, "hackrf_open"));
        }

        let ctx = Arc::new(CallbackCtx {
            queue: Mutex::new(Queue {
                samples: VecDeque::new(),
                stopped: false,
                error: None,
            }),
            cond: Condvar::new(),
        });
        let lna = cfg.hackrf_lna.unwrap_or(24);
        let vga = cfg.hackrf_vga.unwrap_or(20);
        let amp = cfg.hackrf_amp.unwrap_or(14) != 0;

        let setup = (|| -> Result<()> {
            let rc = unsafe { (api.set_sample_rate)(dev, cfg.samprate) };
            if rc != 0 {
                return Err(api.error(rc, "hackrf_set_sample_rate"));
            }
            if let Some(compute) = api.compute_bw {
                if let Some(set) = api.set_baseband {
                    let bw = unsafe { compute(cfg.samprate as u32) };
                    let rc = unsafe { set(dev, bw) };
                    if rc != 0 {
                        return Err(api.error(rc, "hackrf_set_baseband_filter_bandwidth"));
                    }
                }
            }
            let device_hz = ((cfg.frequency + cfg.converter) / (1.0 + cfg.calibrate))
                .round()
                .max(0.0) as u64;
            let rc = unsafe { (api.set_freq)(dev, device_hz) };
            if rc != 0 {
                return Err(api.error(rc, "hackrf_set_freq"));
            }
            let rc = unsafe { (api.set_lna)(dev, lna) };
            if rc != 0 {
                return Err(api.error(rc, "hackrf_set_lna_gain"));
            }
            let rc = unsafe { (api.set_vga)(dev, vga) };
            if rc != 0 {
                return Err(api.error(rc, "hackrf_set_vga_gain"));
            }
            let rc = unsafe { (api.set_antenna)(dev, u8::from(amp || cfg.bias)) };
            if rc != 0 {
                return Err(api.error(rc, "hackrf_set_antenna_enable"));
            }
            Ok(())
        })();
        if let Err(e) = setup {
            unsafe {
                (api.close)(dev);
                (api.exit)();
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
            lna,
            vga,
            overranges: 0,
            stopped: AtomicBool::new(false),
        };
        let ctx_ptr = Arc::as_ptr(&source.ctx) as *mut c_void;
        let rc = unsafe { (source.api.start_rx)(source.dev, rx_callback, ctx_ptr) };
        if rc != 0 {
            unsafe {
                (source.api.close)(source.dev);
                (source.api.exit)();
            }
            return Err(source.api.error(rc, "hackrf_start_rx"));
        }
        Ok(source)
    }
}

impl Source for HackRfSource {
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
        8
    }
    fn description(&self) -> String {
        "HackRF One (libhackrf)".into()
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
            return Err(self.api.error(rc, "hackrf_set_freq"));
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
        // C HackRF uses the stage keys; the generic gain maps onto the LNA
        // stage as a best-effort for control RF_GAIN commands.
        let lna = db.clamp(0.0, 40.0).round() as u32;
        let rc = unsafe { (self.api.set_lna)(self.dev, lna) };
        if rc != 0 {
            return Err(self.api.error(rc, "hackrf_set_lna_gain"));
        }
        self.lna = lna;
        Ok(lna as f32)
    }
    fn gain_db(&self) -> Option<f32> {
        Some((self.lna + self.vga) as f32)
    }
    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        let rc = unsafe { (self.api.set_antenna)(self.dev, u8::from(on)) };
        if rc != 0 {
            return Err(self.api.error(rc, "hackrf_set_antenna_enable"));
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
                (self.api.exit)();
            }
            let mut q = self.ctx.queue.lock().unwrap();
            q.stopped = true;
            self.ctx.cond.notify_all();
        }
        Ok(())
    }
}

impl Drop for HackRfSource {
    fn drop(&mut self) {
        let _ = self.shutdown();
    }
}
