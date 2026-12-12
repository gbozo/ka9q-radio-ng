//! PortAudio output for the Rust `monitor`, loaded at run time with `dlopen`.
//!
//! The C `monitor` uses PortAudio as its playback clock: the callback walks
//! every active session's own output buffer, sums the samples at a single
//! global read position and writes the sound card's output.  This module keeps
//! the same shape without a build-time dependency on PortAudio.
//!
//! [`SessionRings`] owns one bounded, lock-free f32 ring per session, indexed
//! by absolute output-frame position exactly like C `monitor`'s
//! `BINDEX(rptr, ...)`.  The receive/mixing thread is the only producer; the
//! PortAudio callback is the only consumer.  Because each session has its own
//! ring, resetting one session cannot disturb another or leave that session's
//! already-mixed frames queued in a shared buffer.
//!
//! The callback never locks, allocates or blocks: it loads each session's
//! write pointer, sums the available frames, leaves silence for every
//! shortfall and advances a shared [`PlaybackClock`].
//!
//! If `libportaudio` is not installed, or the requested device cannot be
//! opened, the constructor returns [`crate::Error::Unavailable`] and the
//! caller can fall back to `aplay`, a named pipe, stdout or a WAV file.

use std::collections::HashMap;
use std::ffi::CStr;
use std::os::raw::{c_char, c_int, c_ulong, c_void};
use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Instant;

use libloading::Library;

use crate::{Error, Result};

const PA_NO_ERROR: c_int = 0;
const PA_CONTINUE: c_int = 0;
const PA_ABORT: c_int = 2;
const PA_FLOAT32: c_ulong = 0x0000_0001;
/// PortAudio's `paFramesPerBufferUnspecified`: let the host choose.
pub const PA_FRAMES_PER_BUFFER_UNSPECIFIED: u32 = 0;

#[repr(C)]
#[derive(Clone, Copy)]
struct PaStreamParameters {
    device: c_int,
    channel_count: c_int,
    sample_format: c_ulong,
    suggested_latency: f64,
    host_api_specific_stream_info: *mut c_void,
}

#[repr(C)]
struct PaStreamCallbackTimeInfo {
    input_buffer_adc_time: f64,
    current_time: f64,
    output_buffer_dac_time: f64,
}

#[repr(C)]
struct PaDeviceInfo {
    struct_version: c_int,
    name: *const c_char,
    host_api: c_int,
    max_input_channels: c_int,
    max_output_channels: c_int,
    default_low_input_latency: f64,
    default_low_output_latency: f64,
    default_high_input_latency: f64,
    default_high_output_latency: f64,
    default_sample_rate: f64,
}

type PaInitializeFn = unsafe extern "C" fn() -> c_int;
type PaTerminateFn = unsafe extern "C" fn() -> c_int;
type PaGetErrorTextFn = unsafe extern "C" fn(c_int) -> *const c_char;
type PaGetDeviceCountFn = unsafe extern "C" fn() -> c_int;
type PaGetDeviceInfoFn = unsafe extern "C" fn(c_int) -> *const PaDeviceInfo;
type PaGetDefaultOutputDeviceFn = unsafe extern "C" fn() -> c_int;
type PaGetDefaultInputDeviceFn = unsafe extern "C" fn() -> c_int;
type PaReadStreamFn = unsafe extern "C" fn(*mut c_void, *mut c_void, c_ulong) -> c_int;
type PaOpenStreamFn = unsafe extern "C" fn(
    *mut *mut c_void,
    *const PaStreamParameters,
    *const PaStreamParameters,
    f64,
    c_ulong,
    c_ulong,
    Option<PaStreamCallback>,
    *mut c_void,
) -> c_int;
type PaCloseStreamFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type PaStartStreamFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type PaStopStreamFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type PaAbortStreamFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type PaIsStreamStoppedFn = unsafe extern "C" fn(*mut c_void) -> c_int;

type PaStreamCallback = unsafe extern "C" fn(
    *const c_void,
    *mut c_void,
    c_ulong,
    *const PaStreamCallbackTimeInfo,
    c_ulong,
    *mut c_void,
) -> c_int;

/// One PortAudio output device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceInfo {
    pub index: i32,
    pub name: String,
    pub max_input_channels: i32,
    pub max_output_channels: i32,
    pub default_sample_rate: u32,
    pub is_default: bool,
}

/// A user's `-R/--device` argument, following C `monitor`'s rules: an empty
/// string means PortAudio's default output, a decimal integer selects an
/// index and anything else is an exact device name.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeviceSpec {
    Default,
    Index(i32),
    Name(String),
}

impl DeviceSpec {
    pub fn parse(spec: &str) -> Self {
        let trimmed = spec.trim();
        if trimmed.is_empty() {
            Self::Default
        } else if let Ok(index) = trimmed.parse::<i32>() {
            Self::Index(index)
        } else {
            Self::Name(trimmed.to_string())
        }
    }
}

impl std::fmt::Display for DeviceSpec {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Default => f.write_str("default"),
            Self::Index(i) => write!(f, "{i}"),
            Self::Name(n) => f.write_str(n),
        }
    }
}

struct Api {
    _lib: Library,
    initialize: PaInitializeFn,
    terminate: PaTerminateFn,
    get_error_text: PaGetErrorTextFn,
    get_device_count: PaGetDeviceCountFn,
    get_device_info: PaGetDeviceInfoFn,
    get_default_output_device: PaGetDefaultOutputDeviceFn,
    get_default_input_device: PaGetDefaultInputDeviceFn,
    open_stream: PaOpenStreamFn,
    read_stream: PaReadStreamFn,
    close_stream: PaCloseStreamFn,
    start_stream: PaStartStreamFn,
    stop_stream: PaStopStreamFn,
    abort_stream: PaAbortStreamFn,
    is_stream_stopped: PaIsStreamStoppedFn,
    initialized: bool,
}

impl Api {
    fn load() -> Result<Self> {
        // The ABI is PortAudio 19 (libportaudio.so.2).  Look in the usual
        // places so a non-system install still works without LD_LIBRARY_PATH.
        let names = [
            "libportaudio.so.2",
            "libportaudio.so",
            "libportaudio.2.dylib",
            "libportaudio.dylib",
            "/usr/lib/x86_64-linux-gnu/libportaudio.so.2",
            "/usr/lib/aarch64-linux-gnu/libportaudio.so.2",
            "/usr/local/lib/libportaudio.so",
        ];
        let mut lib = None;
        let mut last = None;
        for name in names {
            match unsafe { Library::new(name) } {
                Ok(l) => {
                    lib = Some(l);
                    break;
                }
                Err(e) => last = Some(e),
            }
        }
        let lib = lib.ok_or_else(|| {
            Error::Unavailable(format!(
                "libportaudio not found ({}); use aplay, -P, stdout or a WAV file",
                last.map(|e| e.to_string()).unwrap_or_default()
            ))
        })?;

        let api = unsafe {
            Self {
                initialize: *lib.get(b"Pa_Initialize")?,
                terminate: *lib.get(b"Pa_Terminate")?,
                get_error_text: *lib.get(b"Pa_GetErrorText")?,
                get_device_count: *lib.get(b"Pa_GetDeviceCount")?,
                get_device_info: *lib.get(b"Pa_GetDeviceInfo")?,
                get_default_output_device: *lib.get(b"Pa_GetDefaultOutputDevice")?,
                get_default_input_device: *lib.get(b"Pa_GetDefaultInputDevice")?,
                open_stream: *lib.get(b"Pa_OpenStream")?,
                read_stream: *lib.get(b"Pa_ReadStream")?,
                close_stream: *lib.get(b"Pa_CloseStream")?,
                start_stream: *lib.get(b"Pa_StartStream")?,
                stop_stream: *lib.get(b"Pa_StopStream")?,
                abort_stream: *lib.get(b"Pa_AbortStream")?,
                is_stream_stopped: *lib.get(b"Pa_IsStreamStopped")?,
                initialized: false,
                _lib: lib,
            }
        };

        let code = unsafe { (api.initialize)() };
        if code != PA_NO_ERROR {
            return Err(Error::Unavailable(format!(
                "Pa_Initialize: {}",
                api.error_text(code)
            )));
        }
        let mut api = api;
        api.initialized = true;
        Ok(api)
    }

    fn error_text(&self, code: c_int) -> String {
        unsafe {
            let p = (self.get_error_text)(code);
            if p.is_null() {
                format!("PortAudio error {code}")
            } else {
                CStr::from_ptr(p).to_string_lossy().into_owned()
            }
        }
    }

    fn terminate(&mut self) {
        if self.initialized {
            self.initialized = false;
            unsafe {
                let _ = (self.terminate)();
            }
        }
    }

    fn device_count(&self) -> Result<i32> {
        let count = unsafe { (self.get_device_count)() };
        if count < 0 {
            return Err(Error::Unavailable(format!(
                "Pa_GetDeviceCount: {}",
                self.error_text(count)
            )));
        }
        Ok(count)
    }

    fn device_info(&self, index: i32) -> Option<&PaDeviceInfo> {
        let info = unsafe { (self.get_device_info)(index) };
        if info.is_null() {
            None
        } else {
            Some(unsafe { &*info })
        }
    }

    fn devices(&self) -> Result<Vec<DeviceInfo>> {
        self.devices_for(false)
    }

    /// Enumerate devices, marking the default input or output device.  The
    /// same `DeviceInfo` shape carries both channel counts, so `-L` can print
    /// one list just like the C tools.
    fn devices_for(&self, input: bool) -> Result<Vec<DeviceInfo>> {
        let count = self.device_count()?;
        let default = unsafe {
            if input {
                (self.get_default_input_device)()
            } else {
                (self.get_default_output_device)()
            }
        };
        let mut out = Vec::with_capacity(count as usize);
        for index in 0..count {
            if let Some(info) = self.device_info(index) {
                out.push(DeviceInfo {
                    index,
                    name: if info.name.is_null() {
                        format!("device {index}")
                    } else {
                        unsafe { CStr::from_ptr(info.name) }
                            .to_string_lossy()
                            .into_owned()
                    },
                    max_input_channels: info.max_input_channels,
                    max_output_channels: info.max_output_channels,
                    default_sample_rate: info.default_sample_rate.max(0.0).round() as u32,
                    is_default: index == default,
                });
            }
        }
        Ok(out)
    }

    fn resolve_device(&self, spec: &DeviceSpec, channels: usize) -> Result<(i32, DeviceInfo)> {
        let devices = self.devices()?;
        if devices.is_empty() {
            return Err(Error::Unavailable("PortAudio reports no devices".into()));
        }
        let selected = match spec {
            DeviceSpec::Default => devices
                .iter()
                .find(|d| d.is_default && d.max_output_channels as usize >= channels)
                .or_else(|| devices.iter().find(|d| d.is_default))
                .or_else(|| {
                    devices
                        .iter()
                        .find(|d| d.max_output_channels as usize >= channels)
                })
                .cloned(),
            DeviceSpec::Index(index) => {
                if *index < 0 {
                    None
                } else {
                    devices.iter().find(|d| d.index == *index).cloned()
                }
            }
            DeviceSpec::Name(name) => devices.iter().find(|d| d.name == *name).cloned(),
        };
        let Some(device) = selected else {
            let names = devices
                .iter()
                .map(|d| format!("{}: {}", d.index, d.name))
                .collect::<Vec<_>>()
                .join(", ");
            return Err(Error::Unavailable(format!(
                "PortAudio output device {spec} not found; devices: {names}"
            )));
        };
        if device.max_output_channels < channels as i32 {
            return Err(Error::Unavailable(format!(
                "PortAudio device {} ({}) has {} output channels, need {}",
                device.index, device.name, device.max_output_channels, channels
            )));
        }
        Ok((device.index, device))
    }

    fn resolve_input_device(
        &self,
        spec: &DeviceSpec,
        channels: usize,
    ) -> Result<(i32, DeviceInfo)> {
        let devices = self.devices_for(true)?;
        if devices.is_empty() {
            return Err(Error::Unavailable("PortAudio reports no devices".into()));
        }
        let selected = match spec {
            DeviceSpec::Default => devices
                .iter()
                .find(|d| d.is_default && d.max_input_channels as usize >= channels)
                .or_else(|| devices.iter().find(|d| d.is_default))
                .or_else(|| {
                    devices
                        .iter()
                        .find(|d| d.max_input_channels as usize >= channels)
                })
                .cloned(),
            DeviceSpec::Index(index) => {
                if *index < 0 {
                    None
                } else {
                    devices.iter().find(|d| d.index == *index).cloned()
                }
            }
            DeviceSpec::Name(name) => devices.iter().find(|d| d.name == *name).cloned(),
        };
        let Some(device) = selected else {
            let names = devices
                .iter()
                .map(|d| format!("{}: {}", d.index, d.name))
                .collect::<Vec<_>>()
                .join(", ");
            return Err(Error::Unavailable(format!(
                "PortAudio input device {spec} not found; devices: {names}"
            )));
        };
        if device.max_input_channels < channels as i32 {
            return Err(Error::Unavailable(format!(
                "PortAudio device {} ({}) has {} input channels, need {}",
                device.index, device.name, device.max_input_channels, channels
            )));
        }
        Ok((device.index, device))
    }
}

impl Drop for Api {
    fn drop(&mut self) {
        self.terminate();
    }
}

/// Monotonic nanoseconds since the first lookup.  Used only for the
/// callback-time/interpolation side of the playout clock; the audio callback
/// remains lock-free and allocation-free.
fn monotonic_ns() -> u64 {
    static EPOCH: OnceLock<Instant> = OnceLock::new();
    EPOCH
        .get_or_init(Instant::now)
        .elapsed()
        .as_nanos()
        .min(u64::MAX as u128) as u64
}

/// Read side of the PortAudio frame clock.
///
/// C `monitor` keeps a global `Output_time` plus `Last_callback_time`; its
/// `qlen()` subtracts the frames elapsed since the callback started so a
/// session's queue depth is measured against the sound card, not merely
/// against the last completed callback.  [`PlaybackClock`] implements the
/// production version.  Tests and the pipe/stdout mixer can provide a manual
/// clock with the same semantics.
pub trait OutputClock: Send + Sync {
    /// Frames the device has consumed at the start of the current callback
    /// (C `Output_time`).
    fn frames_played(&self) -> u64;

    /// Frames consumed since that callback started, clamped to one callback
    /// quantum (C's `Pa_GetStreamTime() - Last_callback_time` term).
    fn frames_in_callback(&self) -> u64;

    /// Frames per callback (C `Callback_quantum`); 0 when unknown.
    fn callback_quantum(&self) -> u64 {
        0
    }
}

/// Shared callback clock.  The callback is the authoritative frame clock;
/// the receive thread can use [`frames_played`](Self::frames_played) for
/// playout/buffer accounting without touching the audio stream.
#[derive(Debug, Default)]
pub struct PlaybackClock {
    frames: AtomicU64,
    callbacks: AtomicU64,
    silent_frames: AtomicU64,
    last_dac_delay_us: AtomicU64,
    quantum: AtomicU64,
    callback_start_ns: AtomicU64,
    first_callback_ns: AtomicU64,
    sample_rate: AtomicU64,
}

impl PlaybackClock {
    fn set_sample_rate(&self, rate: u32) {
        self.sample_rate.store(rate as u64, Ordering::Relaxed);
    }

    /// Called at the beginning of a callback, before samples are read.
    fn begin_callback(&self, frames: usize, dac_delay: f64) {
        let now = monotonic_ns();
        if self.first_callback_ns.load(Ordering::Relaxed) == 0 {
            self.first_callback_ns.store(now.max(1), Ordering::Relaxed);
        }
        self.callback_start_ns.store(now.max(1), Ordering::Release);
        self.quantum.store(frames as u64, Ordering::Release);
        if dac_delay.is_finite() && dac_delay >= 0.0 {
            self.last_dac_delay_us
                .store((dac_delay * 1e6) as u64, Ordering::Relaxed);
        }
    }

    /// Called when the callback has finished filling its buffer.
    fn finish_callback(&self, frames: usize, played_frames: usize) {
        self.frames.fetch_add(frames as u64, Ordering::Release);
        self.callbacks.fetch_add(1, Ordering::Relaxed);
        self.silent_frames.fetch_add(
            frames.saturating_sub(played_frames) as u64,
            Ordering::Relaxed,
        );
        // Between callbacks the read pointer is exactly `frames`; only an
        // active callback has an interpolated elapsed portion.
        self.callback_start_ns.store(0, Ordering::Release);
    }

    /// Frames the sound card has consumed since the stream started.
    pub fn frames_played(&self) -> u64 {
        self.frames.load(Ordering::Acquire)
    }

    pub fn callbacks(&self) -> u64 {
        self.callbacks.load(Ordering::Relaxed)
    }

    pub fn silent_frames(&self) -> u64 {
        self.silent_frames.load(Ordering::Relaxed)
    }

    /// Last reported output-buffer DAC delay in microseconds, if known.
    pub fn last_dac_delay_us(&self) -> Option<u64> {
        match self.last_dac_delay_us.load(Ordering::Relaxed) {
            0 => None,
            v => Some(v),
        }
    }

    /// Difference between the frames the callback has consumed and the frames
    /// the nominal sample rate predicts for the elapsed stream time.  Positive
    /// means the device callback clock is ahead of wall time (or the mixer is
    /// falling behind); negative the reverse.  This is diagnostic only.
    pub fn clock_drift_frames(&self) -> i64 {
        let first = self.first_callback_ns.load(Ordering::Relaxed);
        let rate = self.sample_rate.load(Ordering::Relaxed);
        if first == 0 || rate == 0 {
            return 0;
        }
        let elapsed = monotonic_ns().saturating_sub(first);
        let expected = (elapsed as u128 * rate as u128 / 1_000_000_000) as i64;
        self.frames_played() as i64 - expected
    }
}

impl OutputClock for PlaybackClock {
    fn frames_played(&self) -> u64 {
        self.frames.load(Ordering::Acquire)
    }

    fn frames_in_callback(&self) -> u64 {
        let quantum = self.quantum.load(Ordering::Acquire);
        let start = self.callback_start_ns.load(Ordering::Acquire);
        let rate = self.sample_rate.load(Ordering::Relaxed);
        if quantum == 0 || start == 0 || rate == 0 {
            return 0;
        }
        let elapsed = monotonic_ns().saturating_sub(start);
        let frames = (elapsed as u128 * rate as u128 / 1_000_000_000) as u64;
        frames.min(quantum)
    }

    fn callback_quantum(&self) -> u64 {
        self.quantum.load(Ordering::Acquire)
    }
}

/// C `monitor.h` `BUFFERSIZE`: interleaved output samples in one session's
/// ring.  It is a power of two so the callback can mask instead of dividing.
pub const SESSION_BUFFER_SAMPLES: usize = 1 << 18;

/// C `monitor.h` `NSESSIONS`: the maximum number of session slots.  Ring
/// storage is allocated lazily, so unused slots cost only an atomic pointer.
pub const MAX_SESSIONS: usize = 1000;

/// One session's output ring.  Samples are addressed by absolute output
/// frame position; there is deliberately no per-session read pointer.
pub struct SessionRing {
    data: Box<[AtomicU32]>,
    sample_capacity: usize,
    channels: usize,
    wptr: AtomicU64,
    underruns: AtomicU64,
    underflow_frames: AtomicU64,
    dropped_frames: AtomicU64,
    overruns: AtomicU64,
}

impl SessionRing {
    fn new(channels: usize) -> Self {
        let channels = channels.max(1);
        let sample_capacity = SESSION_BUFFER_SAMPLES.max(channels);
        let data = (0..sample_capacity)
            .map(|_| AtomicU32::new(0))
            .collect::<Vec<_>>()
            .into_boxed_slice();
        Self {
            data,
            sample_capacity,
            channels,
            wptr: AtomicU64::new(0),
            underruns: AtomicU64::new(0),
            underflow_frames: AtomicU64::new(0),
            dropped_frames: AtomicU64::new(0),
            overruns: AtomicU64::new(0),
        }
    }

    pub fn channels(&self) -> usize {
        self.channels
    }

    /// Frames the ring can hold.
    pub fn capacity_frames(&self) -> usize {
        self.sample_capacity / self.channels
    }

    /// C `sp->wptr`: next absolute output frame to write, in device frames.
    pub fn wptr(&self) -> u64 {
        self.wptr.load(Ordering::Acquire)
    }

    /// Update the write cursor without touching samples (used when a
    /// timestamp jump trims or advances the queue).
    pub fn set_wptr(&self, wptr: u64) {
        self.wptr.store(wptr, Ordering::Release);
    }

    /// Frames queued for playback at `rptr` (C `wptr - Output_time`).
    pub fn buffered_frames(&self, rptr: u64) -> usize {
        self.wptr()
            .saturating_sub(rptr)
            .min(self.capacity_frames() as u64) as usize
    }

    pub fn dropped_frames(&self) -> u64 {
        self.dropped_frames.load(Ordering::Relaxed)
    }

    pub fn overruns(&self) -> u64 {
        self.overruns.load(Ordering::Relaxed)
    }

    fn mask(&self) -> usize {
        self.sample_capacity - 1
    }

    fn base_sample(&self, frame: u64) -> usize {
        (frame as usize).wrapping_mul(self.channels) & self.mask()
    }

    /// Write interleaved f32 samples starting at absolute frame `start`.
    /// Oversized writes keep the newest frames.  Returns frames written.
    pub fn write_at(&self, start: u64, samples: &[f32]) -> usize {
        let ch = self.channels;
        let total_frames = samples.len() / ch;
        let frames = total_frames.min(self.capacity_frames());
        let skip = (total_frames - frames) * ch;
        let src = &samples[skip..];
        if skip > 0 {
            self.dropped_frames
                .fetch_add((skip / ch) as u64, Ordering::Relaxed);
            self.overruns.fetch_add(1, Ordering::Relaxed);
        }
        let mask = self.mask();
        let mut index = self.base_sample(start);
        for &sample in src {
            self.data[index].store(sample.to_bits(), Ordering::Relaxed);
            index = (index + 1) & mask;
        }
        frames
    }

    /// Materialize `frames` of silence starting at absolute frame `start`.
    pub fn write_silence_at(&self, start: u64, frames: usize) {
        let frames = frames.min(self.capacity_frames());
        let mask = self.mask();
        let mut index = self.base_sample(start);
        for _ in 0..frames * self.channels {
            self.data[index].store(0, Ordering::Relaxed);
            index = (index + 1) & mask;
        }
    }

    /// Append at the current write pointer.  Convenience for the hardware
    /// probe and direct users; the mixer usually calls [`write_at`] so it can
    /// update C's `wptr` in the same step as a timestamp adjustment.
    pub fn push(&self, samples: &[f32]) -> usize {
        let start = self.wptr();
        let frames = self.write_at(start, samples);
        self.set_wptr(start.wrapping_add(frames as u64));
        frames
    }

    /// C `reset_playout()` store: place the write cursor at `wptr` and make
    /// the fresh playout cushion silent.  `dropped` is diagnostic and counts
    /// audio abandoned beyond the new cushion.
    pub fn reset_at(&self, rptr: u64, wptr: u64, dropped: usize) {
        if wptr > rptr {
            self.write_silence_at(rptr, (wptr - rptr) as usize);
        }
        self.set_wptr(wptr);
        if dropped > 0 {
            self.dropped_frames
                .fetch_add(dropped as u64, Ordering::Relaxed);
        }
    }

    /// Zero the whole ring (slot reuse).  Called by the producer while the
    /// slot is inactive.
    fn clear(&self) {
        for sample in self.data.iter() {
            sample.store(0, Ordering::Relaxed);
        }
        self.wptr.store(0, Ordering::Release);
        self.underruns.store(0, Ordering::Relaxed);
        self.underflow_frames.store(0, Ordering::Relaxed);
        self.dropped_frames.store(0, Ordering::Relaxed);
        self.overruns.store(0, Ordering::Relaxed);
    }

    /// Sum this session into `out` for `frames` output frames starting at
    /// absolute frame `rptr`.  Missing frames stay untouched (silence).
    /// Returns frames contributed.
    pub(crate) fn sum_into(&self, rptr: u64, frames: usize, out: &mut [f32]) -> usize {
        let wptr = self.wptr.load(Ordering::Acquire);
        if wptr <= rptr {
            return 0;
        }
        let available = (wptr - rptr) as usize;
        // C treats a queue at or beyond the whole buffer as "all too early":
        // the read pointer is no longer inside the valid data window.
        if available >= self.capacity_frames() {
            return 0;
        }
        let frames = frames.min(available);
        if frames == 0 {
            return 0;
        }
        let ch = self.channels;
        let mask = self.mask();
        let mut index = self.base_sample(rptr);
        for frame in 0..frames {
            for channel in 0..ch {
                let value = f32::from_bits(self.data[index].load(Ordering::Relaxed));
                out[frame * ch + channel] += value;
                index = (index + 1) & mask;
            }
        }
        frames
    }

    fn note_underrun(&self, missing: usize) {
        if missing > 0 {
            self.underruns.fetch_add(1, Ordering::Relaxed);
            self.underflow_frames
                .fetch_add(missing as u64, Ordering::Relaxed);
        }
    }
}

struct SessionSlot {
    ring: AtomicPtr<SessionRing>,
    active: AtomicBool,
    /// Session key.  `monitor` uses `(input group << 32) | SSRC` so two
    /// groups carrying the same SSRC still get independent rings.
    ssrc: AtomicU64,
    /// Ring generation when this slot was last joined.  The callback skips a
    /// slot that joined during the current callback, so a reused slot cannot
    /// contribute stale/partially cleared audio for one buffer.
    ready_epoch: AtomicU64,
}

#[derive(Default)]
struct RegistryState {
    map: HashMap<u64, usize>,
    free: Vec<usize>,
    rings: Vec<Option<Arc<SessionRing>>>,
}

/// The registry of per-session rings shared by the mixer and the PortAudio
/// callback.  The producer is the only thread that joins/leaves sessions; the
/// callback only walks the slot array and reads active rings.
pub struct SessionRings {
    slots: Box<[SessionSlot]>,
    registry: Mutex<RegistryState>,
    channels: usize,
    rate: u32,
    /// Callback generation, used to keep a just-reused slot out of the
    /// callback that may have observed its old data.
    epoch: AtomicU64,
}

/// Aggregate result of one callback read across all sessions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MixRead {
    /// Largest number of frames any active session supplied.
    pub frames_with_audio: usize,
    /// Active sessions examined.
    pub sessions: usize,
}

/// Aggregate per-session counters for status reporting.
#[derive(Debug, Clone, Default)]
pub struct SessionAggregate {
    pub sessions: usize,
    pub buffered_frames: usize,
    pub min_buffered_frames: usize,
    pub underruns: u64,
    pub underflow_frames: u64,
    pub dropped_frames: u64,
    pub overruns: u64,
}

impl SessionRings {
    pub fn new(channels: usize, rate: u32) -> Arc<Self> {
        let channels = channels.max(1);
        let slots = (0..MAX_SESSIONS)
            .map(|_| SessionSlot {
                ring: AtomicPtr::new(std::ptr::null_mut()),
                active: AtomicBool::new(false),
                ssrc: AtomicU64::new(0),
                ready_epoch: AtomicU64::new(0),
            })
            .collect::<Vec<_>>()
            .into_boxed_slice();
        let free = (0..MAX_SESSIONS).rev().collect();
        Arc::new(Self {
            slots,
            registry: Mutex::new(RegistryState {
                map: HashMap::new(),
                free,
                rings: (0..MAX_SESSIONS).map(|_| None).collect(),
            }),
            channels,
            rate,
            epoch: AtomicU64::new(0),
        })
    }

    pub fn channels(&self) -> usize {
        self.channels
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }

    /// Attach `session` to a slot and return its ring.  Reuses a free slot and
    /// its lazily allocated ring when possible.  The key is normally an SSRC;
    /// callers mixing several input groups can combine group and SSRC.
    pub fn join(&self, session: u64) -> Arc<SessionRing> {
        let mut registry = self.registry.lock().expect("session registry");
        if let Some(&index) = registry.map.get(&session) {
            self.slots[index].active.store(true, Ordering::Release);
            return registry.rings[index]
                .as_ref()
                .expect("joined session ring")
                .clone();
        }
        let index = registry.free.pop().expect("session slots exhausted");
        let ring = match registry.rings[index].as_ref() {
            Some(ring) => {
                ring.clear();
                ring.clone()
            }
            None => {
                let ring = Arc::new(SessionRing::new(self.channels));
                registry.rings[index] = Some(ring.clone());
                ring
            }
        };
        let slot = &self.slots[index];
        slot.ready_epoch
            .store(self.epoch.load(Ordering::Acquire), Ordering::Release);
        slot.ring
            .store(Arc::as_ptr(&ring).cast_mut(), Ordering::Release);
        slot.ssrc.store(session, Ordering::Relaxed);
        slot.active.store(true, Ordering::Release);
        registry.map.insert(session, index);
        ring
    }

    /// Mark a session inactive.  The ring allocation is retained for reuse
    /// and stays valid for the callback until the stream is closed.
    pub fn leave(&self, session: u64) {
        let mut registry = self.registry.lock().expect("session registry");
        let Some(index) = registry.map.remove(&session) else {
            return;
        };
        let slot = &self.slots[index];
        slot.active.store(false, Ordering::Release);
        slot.ssrc.store(0, Ordering::Relaxed);
        registry.free.push(index);
    }

    pub fn active_sessions(&self) -> usize {
        self.slots
            .iter()
            .filter(|slot| slot.active.load(Ordering::Acquire))
            .count()
    }

    /// Start a callback generation.  A slot joined after this point carries
    /// the new epoch and is skipped until the next callback.
    pub fn next_epoch(&self) -> u64 {
        self.epoch.fetch_add(1, Ordering::AcqRel) + 1
    }

    /// Sum every active session at `rptr` into `out` (which must be zeroed
    /// first), counting per-session shortfalls.
    pub fn sum_at(&self, rptr: u64, frames: usize, out: &mut [f32]) -> MixRead {
        self.sum_at_epoch(rptr, frames, out, u64::MAX)
    }

    fn sum_at_epoch(
        &self,
        rptr: u64,
        frames: usize,
        out: &mut [f32],
        callback_epoch: u64,
    ) -> MixRead {
        let mut read = MixRead::default();
        for slot in self.slots.iter() {
            if !slot.active.load(Ordering::Acquire) {
                continue;
            }
            // A slot joined during this callback may still be clearing the
            // previous session's ring; leave it silent until the next one.
            if slot.ready_epoch.load(Ordering::Acquire) >= callback_epoch {
                continue;
            }
            let ptr = slot.ring.load(Ordering::Acquire);
            if ptr.is_null() {
                continue;
            }
            // The ring allocation lives in the registry until the stream is
            // dropped, so a slot reuse cannot invalidate this pointer.
            let ring = unsafe { &*ptr };
            let supplied = ring.sum_into(rptr, frames, out);
            ring.note_underrun(frames.saturating_sub(supplied));
            read.frames_with_audio = read.frames_with_audio.max(supplied);
            read.sessions += 1;
        }
        read
    }

    /// Everything buffered by the session with the most audio (used to start
    /// the stream once the first session has something to play).
    pub fn max_buffered_frames(&self, rptr: u64) -> usize {
        self.slots
            .iter()
            .filter(|slot| slot.active.load(Ordering::Acquire))
            .filter_map(|slot| {
                let ptr = slot.ring.load(Ordering::Acquire);
                (!ptr.is_null()).then(|| unsafe { &*ptr }.buffered_frames(rptr))
            })
            .max()
            .unwrap_or(0)
    }

    pub fn aggregate(&self, rptr: u64) -> SessionAggregate {
        let mut aggregate = SessionAggregate {
            min_buffered_frames: usize::MAX,
            ..SessionAggregate::default()
        };
        for slot in self.slots.iter() {
            if !slot.active.load(Ordering::Acquire) {
                continue;
            }
            let ptr = slot.ring.load(Ordering::Acquire);
            if ptr.is_null() {
                continue;
            }
            let ring = unsafe { &*ptr };
            aggregate.sessions += 1;
            let buffered = ring.buffered_frames(rptr);
            aggregate.buffered_frames = aggregate.buffered_frames.max(buffered);
            aggregate.min_buffered_frames = aggregate.min_buffered_frames.min(buffered);
            aggregate.underruns += ring.underruns.load(Ordering::Relaxed);
            aggregate.underflow_frames += ring.underflow_frames.load(Ordering::Relaxed);
            aggregate.dropped_frames += ring.dropped_frames.load(Ordering::Relaxed);
            aggregate.overruns += ring.overruns.load(Ordering::Relaxed);
        }
        if aggregate.min_buffered_frames == usize::MAX {
            aggregate.min_buffered_frames = 0;
        }
        aggregate
    }
}

struct CallbackState {
    rings: Arc<SessionRings>,
    clock: Arc<PlaybackClock>,
    /// Per-channel state for C's `opus_pcm_soft_clip()`.
    softclip: [f32; 2],
}

/// Snapshot of playback health for status reporting.
#[derive(Debug, Clone, Default)]
pub struct PlaybackStats {
    pub device: String,
    pub rate: u32,
    pub channels: u32,
    pub frames_played: u64,
    pub callbacks: u64,
    pub silent_frames: u64,
    pub buffered_frames: usize,
    pub underruns: u64,
    pub underflow_frames: u64,
    pub dropped_samples: u64,
    pub overruns: u64,
    pub dac_delay_us: Option<u64>,
    /// Callback frames relative to the nominal sample-rate clock.
    pub clock_drift_frames: i64,
    /// Most recent callback quantum in frames, when known.
    pub callback_quantum: u64,
}

/// A running (or pre-filled, not yet started) PortAudio output stream.
pub struct PortAudioOutput {
    api: Api,
    stream: *mut c_void,
    state: *mut CallbackState,
    clock: Arc<PlaybackClock>,
    rings: Arc<SessionRings>,
    /// Implicit session for callers that push already-mixed f32 samples
    /// directly (the hardware probe).  The monitor mixer writes each SSRC's
    /// ring itself and never uses this.
    aux_ring: Option<Arc<SessionRing>>,
    started: bool,
    prefill_frames: usize,
    first_write: Option<Instant>,
    device: String,
    rate: u32,
    channels: usize,
}

// The stream and callback state are owned by the monitor thread; the
// callback itself runs on PortAudio's thread and only touches the Arc/ring.
unsafe impl Send for PortAudioOutput {}

impl PortAudioOutput {
    /// Open an output stream.  `frames_per_buffer` may be
    /// [`PA_FRAMES_PER_BUFFER_UNSPECIFIED`] to let PortAudio choose.
    /// `playout_ms` is the number of frames buffered before the stream is
    /// started (0 starts on the first write).  `buffer_seconds` is retained
    /// for API compatibility; C sizes each session ring with `BUFFERSIZE`, so
    /// this port does the same.
    pub fn open(
        device: &str,
        rate: u32,
        channels: u8,
        frames_per_buffer: u32,
        playout_ms: f64,
        _buffer_seconds: f64,
    ) -> Result<Self> {
        if rate == 0 {
            return Err(Error::Config("PortAudio sample rate must be > 0".into()));
        }
        let channels = channels.max(1) as usize;
        if channels > 2 {
            return Err(Error::Config(format!(
                "PortAudio supports 1 or 2 output channels, got {channels}"
            )));
        }

        let api = Api::load()?;
        let spec = DeviceSpec::parse(device);
        let (index, info) = api.resolve_device(&spec, channels)?;

        let prefill_frames = if playout_ms > 0.0 {
            (playout_ms / 1000.0 * rate as f64).round() as usize
        } else {
            0
        };
        let rings = SessionRings::new(channels, rate);
        let clock = Arc::new(PlaybackClock::default());
        clock.set_sample_rate(rate);
        let mut state = Box::new(CallbackState {
            rings: Arc::clone(&rings),
            clock: Arc::clone(&clock),
            softclip: [0.0; 2],
        });

        let params = PaStreamParameters {
            device: index,
            channel_count: channels as c_int,
            sample_format: PA_FLOAT32,
            suggested_latency: 0.02,
            host_api_specific_stream_info: std::ptr::null_mut(),
        };
        let mut stream: *mut c_void = std::ptr::null_mut();
        let code = unsafe {
            (api.open_stream)(
                &mut stream,
                std::ptr::null(),
                &params,
                rate as f64,
                frames_per_buffer as c_ulong,
                0, // paNoFlag
                Some(pa_callback),
                (&mut *state as *mut CallbackState).cast(),
            )
        };
        if code != PA_NO_ERROR {
            // PortAudio does not retain userData after a failed open.
            drop(state);
            return Err(Error::Unavailable(format!(
                "Pa_OpenStream({}, {} Hz, {} ch): {}",
                info.name,
                rate,
                channels,
                api.error_text(code)
            )));
        }

        Ok(Self {
            api,
            stream,
            state: Box::into_raw(state),
            clock,
            rings,
            aux_ring: None,
            started: false,
            prefill_frames,
            first_write: None,
            device: info.name,
            rate,
            channels,
        })
    }

    pub fn device(&self) -> &str {
        &self.device
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }

    pub fn channels(&self) -> usize {
        self.channels
    }

    pub fn clock(&self) -> Arc<PlaybackClock> {
        Arc::clone(&self.clock)
    }

    /// The per-session rings shared with the mixer.  Attach this to
    /// [`crate::mixer::RawMixer::set_playback`] so packet writes land in the
    /// callback's clock domain.
    pub fn rings(&self) -> Arc<SessionRings> {
        Arc::clone(&self.rings)
    }

    pub fn buffered_frames(&self) -> usize {
        self.rings.max_buffered_frames(self.clock.frames_played())
    }

    /// Push already-mixed f32 samples into a dedicated aux session ring and
    /// start the stream once the configured playout cushion (or a one-second
    /// timeout) is available.  The monitor mixer writes per-SSRC rings
    /// directly; this convenience path is used by the hardware probe.
    pub fn push_f32(&mut self, samples: &[f32], gain: f32) -> Result<()> {
        if samples.is_empty() {
            return Ok(());
        }
        if self.first_write.is_none() {
            self.first_write = Some(Instant::now());
        }
        if self.aux_ring.is_none() {
            self.aux_ring = Some(self.rings.join(u64::MAX));
        }
        let scaled: Vec<f32> = if gain == 1.0 {
            samples.to_vec()
        } else {
            samples.iter().map(|&sample| sample * gain).collect()
        };
        self.aux_ring.as_ref().expect("aux ring").push(&scaled);
        self.start_if_ready()
    }

    /// Start the stream when enough audio is buffered.  Called on packet
    /// arrival and from the monitor's 250 ms receive timeout so a partial
    /// prefill still starts.
    pub fn start_if_ready(&mut self) -> Result<()> {
        if self.started {
            return Ok(());
        }
        if self.first_write.is_none() && self.rings.active_sessions() > 0 {
            self.first_write = Some(Instant::now());
        }
        let buffered = self.rings.max_buffered_frames(self.clock.frames_played());
        let enough = (self.prefill_frames == 0 && buffered > 0)
            || buffered >= self.prefill_frames && self.prefill_frames > 0
            || self
                .first_write
                .map(|t| t.elapsed().as_millis() >= 1000)
                .unwrap_or(false);
        if enough {
            self.start()?;
        }
        Ok(())
    }

    fn start(&mut self) -> Result<()> {
        if self.started {
            return Ok(());
        }
        let code = unsafe { (self.api.start_stream)(self.stream) };
        if code != PA_NO_ERROR {
            return Err(Error::Unavailable(format!(
                "Pa_StartStream: {}",
                self.api.error_text(code)
            )));
        }
        self.started = true;
        Ok(())
    }

    /// Stop playback.  Safe to call more than once.  Buffered audio is not
    /// drained; C's `cleanup()` stops the stream the same way.
    pub fn stop(&mut self) {
        if self.stream.is_null() {
            return;
        }
        unsafe {
            if (self.api.is_stream_stopped)(self.stream) == 0 {
                let code = (self.api.stop_stream)(self.stream);
                if code != PA_NO_ERROR {
                    // A stuck host API should not keep the process alive.
                    let _ = (self.api.abort_stream)(self.stream);
                }
            }
        }
        self.started = false;
    }

    pub fn is_started(&self) -> bool {
        self.started
    }

    pub fn stats(&self) -> PlaybackStats {
        let rptr = self.clock.frames_played();
        let aggregate = self.rings.aggregate(rptr);
        PlaybackStats {
            device: self.device.clone(),
            rate: self.rate,
            channels: self.channels as u32,
            frames_played: rptr,
            callbacks: self.clock.callbacks(),
            silent_frames: self.clock.silent_frames(),
            buffered_frames: aggregate.buffered_frames,
            underruns: aggregate.underruns,
            underflow_frames: aggregate.underflow_frames,
            dropped_samples: aggregate.dropped_frames,
            overruns: aggregate.overruns,
            dac_delay_us: self.clock.last_dac_delay_us(),
            clock_drift_frames: self.clock.clock_drift_frames(),
            callback_quantum: self.clock.callback_quantum(),
        }
    }
}

impl Drop for PortAudioOutput {
    fn drop(&mut self) {
        if !self.stream.is_null() {
            unsafe {
                if (self.api.is_stream_stopped)(self.stream) == 0 {
                    let code = (self.api.stop_stream)(self.stream);
                    if code != PA_NO_ERROR {
                        let _ = (self.api.abort_stream)(self.stream);
                    }
                }
                let _ = (self.api.close_stream)(self.stream);
            }
            self.stream = std::ptr::null_mut();
        }
        if !self.state.is_null() {
            // PortAudio guarantees no further callbacks after close.
            unsafe {
                drop(Box::from_raw(self.state));
            }
            self.state = std::ptr::null_mut();
        }
        self.api.terminate();
    }
}

unsafe extern "C" fn pa_callback(
    _input: *const c_void,
    output: *mut c_void,
    frames_per_buffer: c_ulong,
    time_info: *const PaStreamCallbackTimeInfo,
    _status_flags: c_ulong,
    user_data: *mut c_void,
) -> c_int {
    if output.is_null() || user_data.is_null() {
        return PA_ABORT;
    }
    let state = &mut *(user_data as *mut CallbackState);
    let frames = frames_per_buffer as usize;
    if frames == 0 {
        return PA_CONTINUE;
    }
    let channels = state.rings.channels();
    let samples = frames.saturating_mul(channels);
    let dac_delay = if time_info.is_null() {
        0.0
    } else {
        (*time_info).output_buffer_dac_time - (*time_info).current_time
    };
    // Start the callback clock before reading, so producers measuring queue
    // depth while this buffer plays see the elapsed portion (C's
    // Last_callback_time).
    state.clock.begin_callback(frames, dac_delay);
    let callback_epoch = state.rings.next_epoch();
    let rptr = state.clock.frames_played();
    let out = std::slice::from_raw_parts_mut(output as *mut f32, samples);
    out.fill(0.0);
    let read = state.rings.sum_at_epoch(rptr, frames, out, callback_epoch);
    soft_clip(out, channels, &mut state.softclip);
    state.clock.finish_callback(frames, read.frames_with_audio);
    PA_CONTINUE
}

/// Port of libopus `opus_pcm_soft_clip()` used by C `monitor` after summing
/// all session rings.  `mem` carries the nonlinearity state between blocks.
pub fn soft_clip(buffer: &mut [f32], channels: usize, mem: &mut [f32; 2]) {
    if channels == 0 || buffer.is_empty() {
        return;
    }
    for sample in buffer.iter_mut() {
        *sample = sample.clamp(-2.0, 2.0);
    }
    let frames = buffer.len() / channels;
    for c in 0..channels.min(2) {
        let mut a = mem[c];
        let mut i = 0usize;
        while i < frames && buffer[i * channels + c] * a >= 0.0 {
            let x = buffer[i * channels + c];
            buffer[i * channels + c] = x + a * x * x;
            i += 1;
        }
        let x0 = buffer[c];
        let mut curr = 0usize;
        loop {
            let mut peak_pos;
            let mut i = curr;
            while i < frames && !(buffer[i * channels + c] > 1.0 || buffer[i * channels + c] < -1.0)
            {
                i += 1;
            }
            if i == frames {
                a = 0.0;
                break;
            }
            peak_pos = i;
            let mut start = i;
            let mut end = i;
            let mut maxval = buffer[i * channels + c].abs();
            while start > 0 && buffer[i * channels + c] * buffer[(start - 1) * channels + c] >= 0.0
            {
                start -= 1;
            }
            while end < frames && buffer[i * channels + c] * buffer[end * channels + c] >= 0.0 {
                if buffer[end * channels + c].abs() > maxval {
                    maxval = buffer[end * channels + c].abs();
                    peak_pos = end;
                }
                end += 1;
            }
            let special = start == 0 && buffer[i * channels + c] * buffer[c] >= 0.0;
            a = (maxval - 1.0) / (maxval * maxval);
            a += a * 2.4e-7;
            if buffer[i * channels + c] > 0.0 {
                a = -a;
            }
            for j in start..end {
                let x = buffer[j * channels + c];
                buffer[j * channels + c] = x + a * x * x;
            }
            if special && peak_pos >= 2 {
                let mut offset = x0 - buffer[c];
                let delta = offset / peak_pos as f32;
                for j in curr..peak_pos {
                    offset -= delta;
                    let x = buffer[j * channels + c] + offset;
                    buffer[j * channels + c] = x.clamp(-1.0, 1.0);
                }
            }
            curr = end;
            if curr == frames {
                break;
            }
        }
        mem[c] = a;
    }
}

/// A blocking PortAudio input stream for `pcmsend`/`opussend` live capture.
///
/// PortAudio is still loaded at run time.  The callback-free API keeps the
/// capture path simple: the sender thread reads exactly one packet's worth of
/// f32 frames and the device is the clock.  When the library or an input
/// device is unavailable the caller falls back to `arecord`/`parecord`.
pub struct PortAudioInput {
    api: Api,
    stream: *mut c_void,
    device: String,
    rate: u32,
    channels: usize,
}

impl PortAudioInput {
    pub fn open(
        device_spec: &str,
        rate: u32,
        channels: usize,
        frames_per_buffer: u32,
    ) -> Result<Self> {
        let api = Api::load()?;
        let spec = DeviceSpec::parse(device_spec);
        let (index, info) = api.resolve_input_device(&spec, channels.max(1))?;
        let params = PaStreamParameters {
            device: index,
            channel_count: channels.max(1) as c_int,
            sample_format: PA_FLOAT32,
            suggested_latency: frames_per_buffer.max(1) as f64 / rate.max(1) as f64,
            host_api_specific_stream_info: std::ptr::null_mut(),
        };
        let mut stream: *mut c_void = std::ptr::null_mut();
        let code = unsafe {
            (api.open_stream)(
                &mut stream,
                &params,
                std::ptr::null(),
                rate as f64,
                frames_per_buffer as c_ulong,
                0,
                None,
                std::ptr::null_mut(),
            )
        };
        if code != PA_NO_ERROR {
            return Err(Error::Unavailable(format!(
                "Pa_OpenStream input {}: {}",
                info.name,
                api.error_text(code)
            )));
        }
        let code = unsafe { (api.start_stream)(stream) };
        if code != PA_NO_ERROR {
            unsafe {
                let _ = (api.stop_stream)(stream);
                let _ = (api.close_stream)(stream);
            }
            return Err(Error::Unavailable(format!(
                "Pa_StartStream input {}: {}",
                info.name,
                api.error_text(code)
            )));
        }
        Ok(Self {
            api,
            stream,
            device: info.name,
            rate,
            channels: channels.max(1),
        })
    }

    pub fn device(&self) -> &str {
        &self.device
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }

    pub fn channels(&self) -> usize {
        self.channels
    }

    /// Read exactly `frames` interleaved f32 frames.  Returns `false` when the
    /// stream has ended or been stopped.
    pub fn read_f32(&mut self, frames: usize, out: &mut [f32]) -> Result<bool> {
        if frames == 0 {
            return Ok(true);
        }
        let needed = frames * self.channels;
        if out.len() < needed {
            return Err(Error::Other(format!(
                "capture buffer {} < {} samples",
                out.len(),
                needed
            )));
        }
        let code = unsafe {
            (self.api.read_stream)(self.stream, out.as_mut_ptr().cast(), frames as c_ulong)
        };
        if code != PA_NO_ERROR {
            return Err(Error::Unavailable(format!(
                "Pa_ReadStream input {}: {}",
                self.device,
                self.api.error_text(code)
            )));
        }
        Ok(true)
    }
}

impl Drop for PortAudioInput {
    fn drop(&mut self) {
        unsafe {
            let _ = (self.api.stop_stream)(self.stream);
            let _ = (self.api.close_stream)(self.stream);
        }
    }
}

/// Enumerate PortAudio output devices.  Returns the devices and, if known,
/// the default output index.  Loads and terminates the library itself.
pub fn list_output_devices() -> Result<(Vec<DeviceInfo>, Option<i32>)> {
    let api = Api::load()?;
    let devices = api.devices()?;
    let default = devices.iter().find(|d| d.is_default).map(|d| d.index);
    Ok((devices, default))
}

/// Enumerate PortAudio devices with the default *input* device marked.
pub fn list_input_devices() -> Result<(Vec<DeviceInfo>, Option<i32>)> {
    let api = Api::load()?;
    let devices = api.devices_for(true)?;
    let default = devices.iter().find(|d| d.is_default).map(|d| d.index);
    Ok((devices, default))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn render(state: &CallbackState, frames: usize) -> Vec<f32> {
        let channels = state.rings.channels();
        let mut out = vec![f32::NAN; frames * channels];
        let ret = unsafe {
            pa_callback(
                std::ptr::null(),
                out.as_mut_ptr().cast(),
                frames as c_ulong,
                std::ptr::null(),
                0,
                state as *const CallbackState as *mut c_void,
            )
        };
        assert_eq!(ret, PA_CONTINUE);
        out
    }

    fn test_state(rings: &Arc<SessionRings>) -> (CallbackState, Arc<PlaybackClock>) {
        let clock = Arc::new(PlaybackClock::default());
        clock.set_sample_rate(rings.rate());
        (
            CallbackState {
                rings: Arc::clone(rings),
                clock: Arc::clone(&clock),
                softclip: [0.0; 2],
            },
            clock,
        )
    }

    #[test]
    fn soft_clip_matches_opus_bounds_and_continuity() {
        let mut mem = [0.0f32; 2];
        let mut block = [2.5f32, -2.5, 0.5, -0.5, 1.5, -1.5];
        soft_clip(&mut block, 2, &mut mem);
        assert!(block.iter().all(|s| s.abs() <= 1.0), "{block:?}");
        // The soft-clip nonlinearity applies to the whole zero-crossing
        // segment, so small samples in the same segment move too.
        assert!(block[2] > 0.0 && block[3] < 0.0);
        // A following frame continues the previous channel's nonlinearity.
        let mut next = [-2.0f32, 2.0, 1.2, -1.2];
        soft_clip(&mut next, 2, &mut mem);
        assert!(next.iter().all(|s| s.abs() <= 1.0), "{next:?}");
    }

    #[test]
    fn session_ring_round_trips_and_wraps() {
        let ring = SessionRing::new(2);
        assert_eq!(ring.channels(), 2);
        let capacity = ring.capacity_frames();
        // Write the last in-ring frame and one that wraps to sample zero.
        let start = capacity as u64 - 1;
        assert_eq!(ring.write_at(start, &[1.0, -1.0, 2.0, -2.0]), 2);
        ring.set_wptr(start + 2);
        assert_eq!(ring.wptr(), start + 2);
        assert_eq!(ring.buffered_frames(start), 2);

        let mut out = vec![0.0f32; 4];
        assert_eq!(ring.sum_into(start, 2, &mut out), 2);
        assert_eq!(out, vec![1.0, -1.0, 2.0, -2.0]);
        assert_eq!(ring.dropped_frames(), 0);
    }

    #[test]
    fn session_ring_oversized_write_keeps_newest_frames() {
        let ring = SessionRing::new(1);
        let capacity = ring.capacity_frames();
        let mut samples = vec![7.0f32; capacity + 3];
        samples[..3].fill(1.0);
        assert_eq!(ring.write_at(0, &samples), capacity);
        ring.set_wptr(capacity as u64);
        assert_eq!(ring.dropped_frames(), 3);
        assert_eq!(ring.overruns(), 1);
        let mut out = vec![0.0f32; 1];
        assert_eq!(ring.sum_into(3, 1, &mut out), 1);
        assert_eq!(out, vec![7.0]);
    }

    #[test]
    fn callback_sums_two_sessions_with_different_writes() {
        let rings = SessionRings::new(2, 48_000);
        let (state, clock) = test_state(&rings);
        let a = rings.join(0x1111);
        let b = rings.join(0x2222);
        // A has two stereo frames, B has four.  The first two callback frames
        // are the sum; the last two are B alone.
        a.push(&[0.5; 4]);
        b.push(&[0.25; 8]);

        let out = render(&state, 4);
        assert_eq!(out.len(), 8);
        for (i, sample) in out.iter().enumerate() {
            let expected = if i < 4 { 0.75 } else { 0.25 };
            assert!((*sample - expected).abs() < 1e-6, "sample {i} = {sample}");
        }
        assert_eq!(clock.frames_played(), 4);
        assert_eq!(clock.callbacks(), 1);
        // A supplied two of four frames, so its shortfall is two frames.
        assert_eq!(rings.aggregate(4).underruns, 1);
        assert_eq!(rings.aggregate(4).underflow_frames, 2);
    }

    #[test]
    fn callback_underrun_fills_silence() {
        let rings = SessionRings::new(1, 48_000);
        let (state, _clock) = test_state(&rings);
        let a = rings.join(1);
        a.push(&[0.5]);
        let out = render(&state, 4);
        assert_eq!(out, vec![0.5, 0.0, 0.0, 0.0]);
        let agg = rings.aggregate(4);
        assert_eq!(agg.underruns, 1);
        assert_eq!(agg.underflow_frames, 3);
    }

    #[test]
    fn reset_isolates_one_session_from_the_other() {
        let rings = SessionRings::new(2, 48_000);
        let (state, _clock) = test_state(&rings);
        let a = rings.join(0xAAAA);
        let b = rings.join(0xBBBB);
        a.push(&[0.5; 8]);
        b.push(&[0.25; 8]);
        let out = render(&state, 4);
        assert!(out.iter().all(|s| (*s - 0.75).abs() < 1e-6));

        // Both sessions now have a second four-frame block queued at frame 4.
        a.push(&[0.5; 8]);
        b.push(&[0.25; 8]);

        // Reset only A back to the current read pointer, abandoning its four
        // queued frames, then write a fresh negative block.
        a.reset_at(4, 4, 4);
        a.push(&[-0.5; 8]);

        let out = render(&state, 4);
        // A's old +0.5 block is gone; B's +0.25 block is untouched.
        assert!(out.iter().all(|s| (*s + 0.25).abs() < 1e-6), "{out:?}");
        assert_eq!(b.wptr(), 8);
        assert_eq!(a.wptr(), 8);
        assert_eq!(a.dropped_frames(), 4);
        assert_eq!(b.dropped_frames(), 0);
    }

    #[test]
    fn reset_playout_cushion_is_silent_and_session_local() {
        let rings = SessionRings::new(2, 48_000);
        let (state, _clock) = test_state(&rings);
        let a = rings.join(1);
        let b = rings.join(2);
        a.push(&[0.5; 8]);
        b.push(&[0.25; 8]);
        assert!(render(&state, 4).iter().all(|s| (*s - 0.75).abs() < 1e-6));

        a.push(&[0.5; 8]);
        b.push(&[0.25; 8]);
        // Reset A with a two-frame cushion at the current read pointer.
        a.reset_at(4, 6, 4);
        let out = render(&state, 2);
        // A contributes silence for its cushion; B still contributes audio.
        assert!(out.iter().all(|s| (*s - 0.25).abs() < 1e-6), "{out:?}");
        assert_eq!(a.wptr(), 6);
        assert_eq!(b.wptr(), 8);
    }

    #[test]
    fn join_and_leave_do_not_leak_audio_between_sessions() {
        let rings = SessionRings::new(2, 48_000);
        let (state, _clock) = test_state(&rings);
        let a = rings.join(0xDEAD);
        a.push(&[0.5; 4]);
        rings.leave(0xDEAD);
        assert_eq!(rings.active_sessions(), 0);

        // The slot (and its lazy ring) is reused, but it must start silent.
        let b = rings.join(0xBEEF);
        b.push(&[0.25; 4]);
        let out = render(&state, 2);
        assert!(out.iter().all(|s| (*s - 0.25).abs() < 1e-6), "{out:?}");
        assert_eq!(rings.active_sessions(), 1);

        rings.leave(0xBEEF);
        let out = render(&state, 2);
        assert!(out.iter().all(|s| *s == 0.0));
        assert_eq!(rings.active_sessions(), 0);
    }

    #[test]
    fn playout_clock_counts_callbacks_and_silence() {
        let clock = PlaybackClock::default();
        clock.set_sample_rate(48_000);
        assert_eq!(clock.frames_played(), 0);
        clock.begin_callback(960, 0.02);
        clock.finish_callback(960, 960);
        clock.begin_callback(960, 0.021);
        clock.finish_callback(960, 480);
        assert_eq!(clock.frames_played(), 1920);
        assert_eq!(clock.callbacks(), 2);
        assert_eq!(clock.silent_frames(), 480);
        assert_eq!(clock.last_dac_delay_us(), Some(21_000));
        assert_eq!(clock.callback_quantum(), 960);
    }

    #[test]
    fn device_spec_follows_c_monitor() {
        assert_eq!(DeviceSpec::parse(""), DeviceSpec::Default);
        assert_eq!(DeviceSpec::parse("   "), DeviceSpec::Default);
        assert_eq!(DeviceSpec::parse("3"), DeviceSpec::Index(3));
        assert_eq!(DeviceSpec::parse("-1"), DeviceSpec::Index(-1));
        assert_eq!(
            DeviceSpec::parse("USB Audio Device"),
            DeviceSpec::Name("USB Audio Device".into())
        );
        // C's strtol check requires the whole argument to be numeric, so a
        // name that merely starts with a digit is a name.
        assert_eq!(
            DeviceSpec::parse("2i2 USB"),
            DeviceSpec::Name("2i2 USB".into())
        );
    }

    /// Integration test, gated so `cargo test` never needs audio hardware or
    /// libportaudio.  Run with:
    /// `cargo test --lib portaudio_device_probe -- --ignored`
    #[test]
    #[ignore = "requires libportaudio and a usable output device"]
    fn portaudio_device_probe() {
        let (devices, default) = list_output_devices().expect("PortAudio available");
        assert!(!devices.is_empty());
        assert!(default.is_none() || devices.iter().any(|d| Some(d.index) == default));
        let mut out = PortAudioOutput::open("", 48_000, 2, 960, 0.0, 1.0)
            .expect("open default output device");
        assert_eq!(out.channels(), 2);
        assert!(!out.device().is_empty());
        // Start on the first session write and let a few callbacks run.
        let ring = out.rings().join(1);
        ring.push(&[0.0; 960 * 2]);
        out.start_if_ready().expect("start stream");
        std::thread::sleep(std::time::Duration::from_millis(60));
        let stats = out.stats();
        assert!(stats.callbacks > 0, "callback clock did not advance");
        assert!(stats.frames_played >= 960);
        out.stop();
    }
}
