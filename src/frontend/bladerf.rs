//! Native BladeRF source loaded at run time with `dlopen`.
//!
//! Uses libbladeRF's synchronous RX API (SC16_Q11), matching `bladerf.c`'s
//! complex 12-bit samples, gain/AGC choice and bias tee.

use std::ffi::CString;
use std::os::raw::{c_char, c_int, c_void};
use std::sync::atomic::{AtomicBool, Ordering};

use libloading::Library;
use num_complex::Complex32;

use super::{FrontendConfig, Source};
use crate::{Error, Result};

type OpenFn = unsafe extern "C" fn(*mut *mut c_void, *const c_char) -> c_int;
type CloseFn = unsafe extern "C" fn(*mut c_void);
type SetSampleRateFn = unsafe extern "C" fn(*mut c_void, c_int, u64, *mut u64) -> c_int;
type SetBandwidthFn = unsafe extern "C" fn(*mut c_void, c_int, u32, *mut u32) -> c_int;
type SetFrequencyFn = unsafe extern "C" fn(*mut c_void, c_int, u64) -> c_int;
type SetGainFn = unsafe extern "C" fn(*mut c_void, c_int, c_int) -> c_int;
type GetGainFn = unsafe extern "C" fn(*mut c_void, c_int, *mut c_int) -> c_int;
type SetGainModeFn = unsafe extern "C" fn(*mut c_void, c_int, c_int) -> c_int;
type SyncConfigFn = unsafe extern "C" fn(*mut c_void, c_int, c_int, u32, u32, u32, u32) -> c_int;
type SyncRxFn = unsafe extern "C" fn(*mut c_void, *mut c_void, u32, *mut c_void, u32) -> c_int;
type EnableModuleFn = unsafe extern "C" fn(*mut c_void, c_int, bool) -> c_int;
type SetBiasFn = unsafe extern "C" fn(*mut c_void, c_int, bool) -> c_int;
type StrErrorFn = unsafe extern "C" fn(c_int) -> *const c_char;

const CH_RX: c_int = 0;
const LAYOUT_RX_X1: c_int = 0;
const FORMAT_SC16_Q11: c_int = 0;
const GAIN_DEFAULT: c_int = 0;
const GAIN_MGC: c_int = 1;
const SYNC_TIMEOUT_MS: u32 = 1000;

struct Api {
    _lib: Arc<Library>,
    open: OpenFn,
    close: CloseFn,
    set_sample_rate: SetSampleRateFn,
    set_bandwidth: Option<SetBandwidthFn>,
    set_frequency: SetFrequencyFn,
    set_gain: SetGainFn,
    get_gain: Option<GetGainFn>,
    set_gain_mode: SetGainModeFn,
    sync_config: SyncConfigFn,
    sync_rx: SyncRxFn,
    enable_module: EnableModuleFn,
    set_bias: Option<SetBiasFn>,
    strerror: Option<StrErrorFn>,
}

use std::sync::Arc;

impl Api {
    fn load() -> Result<Self> {
        let mut lib = None;
        let mut last = None;
        for name in [
            "libbladeRF.so.2",
            "libbladeRF.so",
            "/usr/lib/x86_64-linux-gnu/libbladeRF.so.2",
            "/usr/local/lib/libbladeRF.so",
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
                "libbladeRF not found ({}); use hardware = soapy",
                last.map(|e| e.to_string()).unwrap_or_default()
            ))
        })?;
        unsafe {
            Ok(Self {
                open: *lib.get(b"bladerf_open")?,
                close: *lib.get(b"bladerf_close")?,
                set_sample_rate: *lib.get(b"bladerf_set_sample_rate")?,
                set_bandwidth: lib.get(b"bladerf_set_bandwidth").ok().map(|s| *s),
                set_frequency: *lib.get(b"bladerf_set_frequency")?,
                set_gain: *lib.get(b"bladerf_set_gain")?,
                get_gain: lib.get(b"bladerf_get_gain").ok().map(|s| *s),
                set_gain_mode: *lib.get(b"bladerf_set_gain_mode")?,
                sync_config: *lib.get(b"bladerf_sync_config")?,
                sync_rx: *lib.get(b"bladerf_sync_rx")?,
                enable_module: *lib.get(b"bladerf_enable_module")?,
                set_bias: lib.get(b"bladerf_set_bias_tee").ok().map(|s| *s),
                strerror: lib.get(b"bladerf_strerror").ok().map(|s| *s),
                _lib: lib,
            })
        }
    }

    fn error(&self, rc: c_int, what: &str) -> Error {
        let msg = self
            .strerror
            .map(|f| unsafe {
                let p = f(rc);
                if p.is_null() {
                    String::new()
                } else {
                    std::ffi::CStr::from_ptr(p).to_string_lossy().into_owned()
                }
            })
            .unwrap_or_default();
        Error::frontend(format!("{what}: {msg} ({rc})"))
    }
}

pub struct BladeRfSource {
    api: Api,
    dev: *mut c_void,
    samprate: f64,
    frequency: f64,
    gain: i32,
    overranges: u64,
    stopped: AtomicBool,
    iq: Vec<i16>,
}

unsafe impl Send for BladeRfSource {}

impl BladeRfSource {
    pub fn open(cfg: &FrontendConfig) -> Result<Self> {
        let api = Api::load()?;
        let mut dev: *mut c_void = std::ptr::null_mut();
        let serial = cfg
            .serial
            .clone()
            .or_else(|| (!cfg.device.is_empty()).then(|| cfg.device.clone()));
        let id = serial.map(|s| {
            if s.contains(':') {
                s
            } else {
                format!("*:serial={s}")
            }
        });
        let cid = id
            .as_deref()
            .map(CString::new)
            .transpose()
            .map_err(|_| Error::config("bad BladeRF device identifier"))?;
        let rc = unsafe {
            (api.open)(
                &mut dev,
                cid.as_ref().map_or(std::ptr::null(), |s| s.as_ptr()),
            )
        };
        if rc != 0 || dev.is_null() {
            return Err(api.error(rc, "bladerf_open"));
        }

        let gain = cfg.gain.unwrap_or(0.0).round() as i32;
        let setup = (|| -> Result<()> {
            let mut actual_rate = 0u64;
            let rc = unsafe {
                (api.set_sample_rate)(dev, CH_RX, cfg.samprate.round() as u64, &mut actual_rate)
            };
            if rc != 0 {
                return Err(api.error(rc, "bladerf_set_sample_rate"));
            }
            if let (Some(set), Some(bw)) = (api.set_bandwidth, cfg.bandwidth) {
                let mut actual_bw = 0u32;
                let rc = unsafe { set(dev, CH_RX, bw.round() as u32, &mut actual_bw) };
                if rc != 0 {
                    return Err(api.error(rc, "bladerf_set_bandwidth"));
                }
            }
            let rc = unsafe { (api.set_frequency)(dev, CH_RX, cfg.frequency.round() as u64) };
            if rc != 0 {
                return Err(api.error(rc, "bladerf_set_frequency"));
            }
            if gain != 0 {
                let rc = unsafe { (api.set_gain_mode)(dev, CH_RX, GAIN_MGC) };
                if rc != 0 {
                    return Err(api.error(rc, "bladerf_set_gain_mode"));
                }
                let rc = unsafe { (api.set_gain)(dev, CH_RX, gain) };
                if rc != 0 {
                    return Err(api.error(rc, "bladerf_set_gain"));
                }
            } else {
                let rc = unsafe { (api.set_gain_mode)(dev, CH_RX, GAIN_DEFAULT) };
                if rc != 0 {
                    return Err(api.error(rc, "bladerf_set_gain_mode"));
                }
            }
            if let Some(set) = api.set_bias {
                let _ = unsafe { set(dev, CH_RX, cfg.bias) };
            }
            let rc = unsafe {
                (api.sync_config)(
                    dev,
                    LAYOUT_RX_X1,
                    FORMAT_SC16_Q11,
                    16,
                    8192,
                    8,
                    SYNC_TIMEOUT_MS,
                )
            };
            if rc != 0 {
                return Err(api.error(rc, "bladerf_sync_config"));
            }
            let rc = unsafe { (api.enable_module)(dev, CH_RX, true) };
            if rc != 0 {
                return Err(api.error(rc, "bladerf_enable_module"));
            }
            Ok(())
        })();
        if let Err(e) = setup {
            unsafe {
                (api.close)(dev);
            }
            return Err(e);
        }

        Ok(Self {
            api,
            dev,
            samprate: cfg.samprate,
            frequency: cfg.frequency,
            gain,
            overranges: 0,
            stopped: AtomicBool::new(false),
            iq: Vec::new(),
        })
    }
}

impl Source for BladeRfSource {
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
        "BladeRF (libbladeRF)".into()
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        if out.is_empty() {
            return Ok(0);
        }
        self.iq.resize(out.len() * 2, 0);
        let rc = unsafe {
            (self.api.sync_rx)(
                self.dev,
                self.iq.as_mut_ptr() as *mut c_void,
                out.len() as u32,
                std::ptr::null_mut(),
                SYNC_TIMEOUT_MS,
            )
        };
        if rc < 0 {
            return Err(self.api.error(rc, "bladerf_sync_rx"));
        }
        for (i, slot) in out.iter_mut().enumerate() {
            let i0 = self.iq[i * 2];
            let q0 = self.iq[i * 2 + 1];
            if i0 == i16::MIN || i0 == i16::MAX {
                self.overranges += 1;
            }
            if q0 == i16::MIN || q0 == i16::MAX {
                self.overranges += 1;
            }
            // Q11: values in [-2048, 2048) represent [-1, 1).
            *slot = Complex32::new(i0 as f32 / 2048.0, q0 as f32 / 2048.0);
        }
        Ok(out.len())
    }
    fn tune(&mut self, hz: f64) -> Result<f64> {
        let rc = unsafe { (self.api.set_frequency)(self.dev, CH_RX, hz.round() as u64) };
        if rc != 0 {
            return Err(self.api.error(rc, "bladerf_set_frequency"));
        }
        self.frequency = hz;
        Ok(hz)
    }
    fn set_gain(&mut self, db: f32) -> Result<f32> {
        let gain = db.round() as c_int;
        let rc = unsafe { (self.api.set_gain_mode)(self.dev, CH_RX, GAIN_MGC) };
        if rc != 0 {
            return Err(self.api.error(rc, "bladerf_set_gain_mode"));
        }
        let rc = unsafe { (self.api.set_gain)(self.dev, CH_RX, gain) };
        if rc != 0 {
            return Err(self.api.error(rc, "bladerf_set_gain"));
        }
        self.gain = gain;
        let actual = self
            .api
            .get_gain
            .map(|get| unsafe {
                let mut v = 0;
                if get(self.dev, CH_RX, &mut v) == 0 {
                    v
                } else {
                    gain
                }
            })
            .unwrap_or(gain);
        Ok(actual as f32)
    }
    fn gain_db(&self) -> Option<f32> {
        Some(self.gain as f32)
    }
    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        if let Some(set) = self.api.set_bias {
            let rc = unsafe { set(self.dev, CH_RX, on) };
            if rc != 0 {
                return Err(self.api.error(rc, "bladerf_set_bias_tee"));
            }
        }
        Ok(())
    }
    fn set_agc(&mut self, on: bool) -> Result<()> {
        let mode = if on { GAIN_DEFAULT } else { GAIN_MGC };
        let rc = unsafe { (self.api.set_gain_mode)(self.dev, CH_RX, mode) };
        if rc != 0 {
            return Err(self.api.error(rc, "bladerf_set_gain_mode"));
        }
        Ok(())
    }
    fn overranges(&self) -> u64 {
        self.overranges
    }
    fn shutdown(&mut self) -> Result<()> {
        if !self.stopped.swap(true, Ordering::SeqCst) {
            unsafe {
                (self.api.enable_module)(self.dev, CH_RX, false);
                (self.api.close)(self.dev);
            }
        }
        Ok(())
    }
}

impl Drop for BladeRfSource {
    fn drop(&mut self) {
        let _ = self.shutdown();
    }
}
