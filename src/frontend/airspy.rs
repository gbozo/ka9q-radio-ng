//! Native Airspy source loaded at run time with `dlopen`.
//!
//! C's `airspy.c` uses the device's raw real-sampling mode and models the
//! R820T/ADC path itself.  This backend uses libairspy's INT16 IQ stream,
//! which gives the same RF controls (LNA/mixer/VGA, AGC, bias, converter)
//! without duplicating the firmware's real-to-complex conversion.  The rest
//! of radiod sees a normal complex source.

use std::collections::VecDeque;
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
type OpenSnFn = unsafe extern "C" fn(*mut *mut c_void, u64) -> c_int;
type CloseFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type SetSampleTypeFn = unsafe extern "C" fn(*mut c_void, c_int) -> c_int;
type SetSampleRateFn = unsafe extern "C" fn(*mut c_void, u32) -> c_int;
type SetFreqFn = unsafe extern "C" fn(*mut c_void, u32) -> c_int;
type SetGainFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type SetAgcFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type SetBiasFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type SetPackingFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type SetConversionFn = unsafe extern "C" fn(*mut c_void, u8) -> c_int;
type StartRxFn = unsafe extern "C" fn(*mut c_void, RxCallback, *mut c_void) -> c_int;
type StopRxFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type ErrorNameFn = unsafe extern "C" fn(c_int) -> *const c_char;

const AIRSPY_SAMPLE_INT16_IQ: c_int = 2;

#[repr(C)]
struct AirspyTransfer {
    device: *mut c_void,
    ctx: *mut c_void,
    samples: *mut c_void,
    sample_count: c_int,
    dropped_samples: u64,
    sample_type: c_int,
}

type RxCallback = unsafe extern "C" fn(*mut AirspyTransfer) -> c_int;

struct Api {
    _lib: Arc<Library>,
    init: InitFn,
    exit: ExitFn,
    open: OpenFn,
    open_sn: Option<OpenSnFn>,
    close: CloseFn,
    set_sample_type: SetSampleTypeFn,
    set_sample_rate: SetSampleRateFn,
    set_freq: SetFreqFn,
    set_lna_gain: SetGainFn,
    set_mixer_gain: SetGainFn,
    set_vga_gain: SetGainFn,
    set_lna_agc: SetAgcFn,
    set_mixer_agc: SetAgcFn,
    set_bias: SetBiasFn,
    set_packing: Option<SetPackingFn>,
    set_conversion: Option<SetConversionFn>,
    start_rx: StartRxFn,
    stop_rx: StopRxFn,
    error_name: Option<ErrorNameFn>,
}

impl Api {
    fn load() -> Result<Self> {
        let mut lib = None;
        let mut last = None;
        for name in [
            "libairspy.so.0",
            "libairspy.so",
            "/usr/lib/x86_64-linux-gnu/libairspy.so.0",
            "/usr/local/lib/libairspy.so",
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
                "libairspy not found ({}); use hardware = soapy",
                last.map(|e| e.to_string()).unwrap_or_default()
            ))
        })?;
        unsafe {
            Ok(Self {
                init: *lib.get(b"airspy_init")?,
                exit: *lib.get(b"airspy_exit")?,
                open: *lib.get(b"airspy_open")?,
                open_sn: lib.get(b"airspy_open_sn").ok().map(|s| *s),
                close: *lib.get(b"airspy_close")?,
                set_sample_type: *lib.get(b"airspy_set_sample_type")?,
                set_sample_rate: *lib.get(b"airspy_set_samplerate")?,
                set_freq: *lib.get(b"airspy_set_freq")?,
                set_lna_gain: *lib.get(b"airspy_set_lna_gain")?,
                set_mixer_gain: *lib.get(b"airspy_set_mixer_gain")?,
                set_vga_gain: *lib.get(b"airspy_set_vga_gain")?,
                set_lna_agc: *lib.get(b"airspy_set_lna_agc")?,
                set_mixer_agc: *lib.get(b"airspy_set_mixer_agc")?,
                set_bias: *lib.get(b"airspy_set_rf_bias")?,
                set_packing: lib.get(b"airspy_set_packing").ok().map(|s| *s),
                set_conversion: lib
                    .get(b"airspy_set_conversion_filter_int16")
                    .ok()
                    .map(|s| *s),
                start_rx: *lib.get(b"airspy_start_rx")?,
                stop_rx: *lib.get(b"airspy_stop_rx")?,
                error_name: lib.get(b"airspy_error_name").ok().map(|s| *s),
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

unsafe extern "C" fn rx_callback(transfer: *mut AirspyTransfer) -> c_int {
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
            pair[0] as f32 / 2048.0,
            pair[1] as f32 / 2048.0,
        ));
    }
    while q.samples.len() > 8 * 1024 * 1024 {
        q.samples.pop_front();
    }
    ctx.cond.notify_all();
    0
}

// C airspy.c's linearity/sensitivity gain-step tables.
const GAIN_COUNT: usize = 22;
const LINEARITY_VGA: [u8; GAIN_COUNT] = [
    13, 12, 11, 11, 11, 11, 11, 10, 10, 10, 10, 10, 10, 10, 10, 10, 9, 8, 7, 6, 5, 4,
];
const LINEARITY_MIXER: [u8; GAIN_COUNT] = [
    12, 12, 11, 9, 8, 7, 6, 6, 5, 0, 0, 1, 0, 0, 2, 2, 1, 1, 1, 1, 0, 0,
];
const LINEARITY_LNA: [u8; GAIN_COUNT] = [
    14, 14, 14, 13, 12, 10, 9, 9, 8, 9, 8, 6, 5, 3, 1, 0, 0, 0, 0, 0, 0, 0,
];
const SENSITIVITY_VGA: [u8; GAIN_COUNT] = [
    13, 12, 11, 10, 9, 8, 7, 6, 5, 5, 5, 5, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4,
];
const SENSITIVITY_MIXER: [u8; GAIN_COUNT] = [
    12, 12, 12, 12, 11, 10, 10, 9, 9, 8, 7, 4, 4, 4, 3, 2, 2, 1, 0, 0, 0, 0,
];
const SENSITIVITY_LNA: [u8; GAIN_COUNT] = [
    14, 14, 14, 14, 14, 14, 14, 14, 14, 13, 12, 12, 9, 9, 8, 7, 6, 5, 3, 2, 1, 0,
];

pub struct AirspySource {
    api: Api,
    dev: *mut c_void,
    ctx: Arc<CallbackCtx>,
    samprate: f64,
    frequency: f64,
    converter: f64,
    calibrate: f64,
    lna: u8,
    mixer: u8,
    vga: u8,
    overranges: u64,
    stopped: AtomicBool,
}

unsafe impl Send for AirspySource {}

impl AirspySource {
    pub fn open(cfg: &FrontendConfig) -> Result<Self> {
        let api = Api::load()?;
        let rc = unsafe { (api.init)() };
        if rc != 0 {
            return Err(api.error(rc, "airspy_init"));
        }
        let mut dev: *mut c_void = std::ptr::null_mut();
        let rc = if let (Some(serial), Some(open_sn)) = (cfg.serial.as_deref(), api.open_sn) {
            let serial = serial.trim();
            let sn = if let Some(hex) = serial.strip_prefix("0x") {
                u64::from_str_radix(hex, 16)
            } else {
                serial.parse::<u64>()
            }
            .map_err(|_| Error::config(format!("invalid Airspy serial '{serial}'")))?;
            unsafe { open_sn(&mut dev, sn) }
        } else {
            unsafe { (api.open)(&mut dev) }
        };
        if rc != 0 || dev.is_null() {
            unsafe {
                (api.exit)();
            }
            return Err(api.error(rc, "airspy_open"));
        }

        let ctx = Arc::new(CallbackCtx {
            queue: Mutex::new(Queue {
                samples: VecDeque::new(),
                stopped: false,
                error: None,
            }),
            cond: Condvar::new(),
        });
        let (lna, mixer, vga) = initial_gains(cfg);
        let setup = (|| -> Result<()> {
            let rc = unsafe { (api.set_sample_type)(dev, AIRSPY_SAMPLE_INT16_IQ) };
            if rc != 0 {
                return Err(api.error(rc, "airspy_set_sample_type"));
            }
            if let Some(pack) = api.set_packing {
                let _ = unsafe { pack(dev, 0) };
            }
            if let Some(filter) = api.set_conversion {
                let _ = unsafe { filter(dev, 0) };
            }
            let rc = unsafe { (api.set_sample_rate)(dev, cfg.samprate.round() as u32) };
            if rc != 0 {
                return Err(api.error(rc, "airspy_set_samplerate"));
            }
            let device_hz = ((cfg.frequency + cfg.converter) / (1.0 + cfg.calibrate))
                .round()
                .max(0.0) as u32;
            let rc = unsafe { (api.set_freq)(dev, device_hz) };
            if rc != 0 {
                return Err(api.error(rc, "airspy_set_freq"));
            }
            let lna_agc = cfg.airspy_lna_agc;
            let mixer_agc = cfg.airspy_mixer_agc;
            let _ = unsafe { (api.set_lna_agc)(dev, u8::from(lna_agc)) };
            let _ = unsafe { (api.set_mixer_agc)(dev, u8::from(mixer_agc)) };
            for (set, val, name) in [
                (api.set_lna_gain, lna, "airspy_set_lna_gain"),
                (api.set_mixer_gain, mixer, "airspy_set_mixer_gain"),
                (api.set_vga_gain, vga, "airspy_set_vga_gain"),
            ] {
                let rc = unsafe { set(dev, val) };
                if rc != 0 {
                    return Err(api.error(rc, name));
                }
            }
            let rc = unsafe { (api.set_bias)(dev, u8::from(cfg.bias)) };
            if rc != 0 {
                return Err(api.error(rc, "airspy_set_rf_bias"));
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
            mixer,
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
            return Err(source.api.error(rc, "airspy_start_rx"));
        }
        Ok(source)
    }
}

fn initial_gains(cfg: &FrontendConfig) -> (u8, u8, u8) {
    let i = cfg
        .airspy_gainstep
        .unwrap_or((GAIN_COUNT - 1) as u32)
        .min((GAIN_COUNT - 1) as u32) as usize;
    let (mut lna, mut mixer, mut vga) = if cfg.airspy_linearity {
        (LINEARITY_LNA[i], LINEARITY_MIXER[i], LINEARITY_VGA[i])
    } else {
        (SENSITIVITY_LNA[i], SENSITIVITY_MIXER[i], SENSITIVITY_VGA[i])
    };
    // C applies each explicit stage independently, starting from the gain
    // step chosen above.
    if let Some(v) = cfg.airspy_lna {
        lna = v;
    }
    if let Some(v) = cfg.airspy_mixer {
        mixer = v;
    }
    if let Some(v) = cfg.airspy_vga {
        vga = v;
    }
    (lna, mixer, vga)
}

impl Source for AirspySource {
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
        12
    }
    fn description(&self) -> String {
        "Airspy (libairspy)".into()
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
        let rc = unsafe { (self.api.set_freq)(self.dev, device_hz as u32) };
        if rc != 0 {
            return Err(self.api.error(rc, "airspy_set_freq"));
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
        // Map a combined dB request onto the VGA stage, the closest thing to
        // C's generic RF gain command for an Airspy.
        let vga = db.clamp(0.0, 15.0).round() as u8;
        let rc = unsafe { (self.api.set_vga_gain)(self.dev, vga) };
        if rc != 0 {
            return Err(self.api.error(rc, "airspy_set_vga_gain"));
        }
        self.vga = vga;
        Ok(vga as f32)
    }
    fn gain_db(&self) -> Option<f32> {
        Some((self.lna + self.mixer + self.vga) as f32)
    }
    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        let rc = unsafe { (self.api.set_bias)(self.dev, u8::from(on)) };
        if rc != 0 {
            return Err(self.api.error(rc, "airspy_set_rf_bias"));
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

impl Drop for AirspySource {
    fn drop(&mut self) {
        let _ = self.shutdown();
    }
}
