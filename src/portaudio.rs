//! PortAudio output for the Rust `monitor`, loaded at run time with `dlopen`.
//!
//! The C `monitor` uses PortAudio as its playback clock: a callback pulls
//! mixed samples from per-session buffers and writes the sound card's output.
//! This module keeps the same shape without a build-time dependency on
//! PortAudio.  [`PortAudioOutput`] owns a PortAudio stream and a single
//! bounded, lock-free S16 ring.  The producer side is the monitor receive
//! loop; the consumer side is the PortAudio callback.  The callback never
//! locks, allocates or blocks: it drains the ring, fills any shortfall with
//! silence and advances a shared [`PlaybackClock`].
//!
//! If `libportaudio` is not installed, or the requested device cannot be
//! opened, the constructor returns [`crate::Error::Unavailable`] and the
//! caller can fall back to `aplay`, a named pipe, stdout or a WAV file.

use std::ffi::CStr;
use std::os::raw::{c_char, c_int, c_ulong, c_void};
use std::sync::atomic::{AtomicU16, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::Instant;

use libloading::Library;

use crate::util::f32_to_i16_sat;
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
    open_stream: PaOpenStreamFn,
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
                open_stream: *lib.get(b"Pa_OpenStream")?,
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
        let count = self.device_count()?;
        let default = unsafe { (self.get_default_output_device)() };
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

struct RingShared {
    data: Box<[AtomicU16]>,
    capacity: usize,
    channels: usize,
    read: AtomicUsize,
    write: AtomicUsize,
    dropped: AtomicU64,
    overruns: AtomicU64,
    underruns: AtomicU64,
    underflow_frames: AtomicU64,
}

/// A bounded interleaved S16 ring.  One producer (the receive/mixing thread)
/// and one consumer (the PortAudio callback) share it without locks.
pub struct PlaybackRing;

impl PlaybackRing {
    /// Create a ring holding `frames` interleaved frames of `channels` S16
    /// samples.  Returns the producer and consumer halves.
    pub fn new(frames: usize, channels: usize) -> (RingProducer, RingConsumer) {
        let channels = channels.max(1);
        let frames = frames.max(1);
        let capacity = frames.saturating_mul(channels);
        let data = (0..capacity)
            .map(|_| AtomicU16::new(0))
            .collect::<Vec<_>>()
            .into_boxed_slice();
        let shared = Arc::new(RingShared {
            data,
            capacity,
            channels,
            read: AtomicUsize::new(0),
            write: AtomicUsize::new(0),
            dropped: AtomicU64::new(0),
            overruns: AtomicU64::new(0),
            underruns: AtomicU64::new(0),
            underflow_frames: AtomicU64::new(0),
        });
        (
            RingProducer {
                inner: Arc::clone(&shared),
            },
            RingConsumer { inner: shared },
        )
    }
}

/// Producer half of a [`PlaybackRing`].
pub struct RingProducer {
    inner: Arc<RingShared>,
}

impl RingProducer {
    pub fn channels(&self) -> usize {
        self.inner.channels
    }

    pub fn capacity_frames(&self) -> usize {
        self.inner.capacity / self.inner.channels
    }

    /// Frames currently waiting for the callback.
    pub fn buffered_frames(&self) -> usize {
        self.available_samples() / self.inner.channels
    }

    fn available_samples(&self) -> usize {
        let write = self.inner.write.load(Ordering::Acquire);
        let read = self.inner.read.load(Ordering::Acquire);
        write.wrapping_sub(read).min(self.inner.capacity)
    }

    /// Discard all buffered samples (used on stop/restart).
    pub fn clear(&self) {
        let write = self.inner.write.load(Ordering::Acquire);
        self.inner.read.store(write, Ordering::Release);
    }

    /// Total samples discarded because the ring was full.  The newest
    /// samples win: the oldest unread samples are dropped.
    pub fn dropped_samples(&self) -> u64 {
        self.inner.dropped.load(Ordering::Relaxed)
    }

    /// Number of writes that had to discard at least one sample.
    pub fn overruns(&self) -> u64 {
        self.inner.overruns.load(Ordering::Relaxed)
    }

    /// Interleaved S16 samples written.  Returns the number of input samples
    /// accepted (after any overrun trimming).
    pub fn write_i16(&self, samples: &[i16]) -> usize {
        self.write_checked(samples)
    }

    /// Convert interleaved f32 samples to S16 and write them.  `gain` is a
    /// linear multiplier applied before saturating conversion.
    pub fn write_f32(&self, samples: &[f32], gain: f32) -> usize {
        let cap = self.inner.capacity;
        let (samples, mut dropped) = if samples.len() > cap {
            let skip = samples.len() - cap;
            (&samples[skip..], skip)
        } else {
            (samples, 0)
        };
        dropped += self.reserve(samples.len());
        self.note_overrun(dropped);

        let write = self.inner.write.load(Ordering::Relaxed);
        for (i, &sample) in samples.iter().enumerate() {
            let value = f32_to_i16_sat(sample * gain * 32768.0) as u16;
            self.inner.data[(write + i) % cap].store(value, Ordering::Relaxed);
        }
        self.inner
            .write
            .store(write.wrapping_add(samples.len()), Ordering::Release);
        samples.len()
    }

    fn write_checked(&self, samples: &[i16]) -> usize {
        let cap = self.inner.capacity;
        let (samples, mut dropped) = if samples.len() > cap {
            let skip = samples.len() - cap;
            (&samples[skip..], skip)
        } else {
            (samples, 0)
        };
        dropped += self.reserve(samples.len());
        self.note_overrun(dropped);

        let write = self.inner.write.load(Ordering::Relaxed);
        for (i, &sample) in samples.iter().enumerate() {
            self.inner.data[(write + i) % cap].store(sample as u16, Ordering::Relaxed);
        }
        self.inner
            .write
            .store(write.wrapping_add(samples.len()), Ordering::Release);
        samples.len()
    }

    /// Make room for `len` samples by advancing the consumer's read pointer
    /// (dropping the oldest unread samples).  Returns samples dropped.
    fn reserve(&self, len: usize) -> usize {
        if len == 0 {
            return 0;
        }
        let cap = self.inner.capacity;
        let mut dropped = 0usize;
        loop {
            let write = self.inner.write.load(Ordering::Relaxed);
            let read = self.inner.read.load(Ordering::Acquire);
            let used = write.wrapping_sub(read);
            if used.saturating_add(len) <= cap {
                return dropped;
            }
            // `len <= cap`, so `need <= used`: never advance past `write`.
            let need = used + len - cap;
            let new_read = read.wrapping_add(need);
            let previous = self.inner.read.fetch_max(new_read, Ordering::AcqRel);
            if previous == read {
                dropped += need;
            }
            // If the consumer moved the read pointer concurrently, retry with
            // the new occupancy instead of counting a phantom drop.
        }
    }

    fn note_overrun(&self, dropped: usize) {
        if dropped > 0 {
            self.inner
                .dropped
                .fetch_add(dropped as u64, Ordering::Relaxed);
            self.inner.overruns.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// Consumer half of a [`PlaybackRing`]; used by the audio callback.
pub struct RingConsumer {
    inner: Arc<RingShared>,
}

impl RingConsumer {
    pub fn channels(&self) -> usize {
        self.inner.channels
    }

    pub fn buffered_frames(&self) -> usize {
        let write = self.inner.write.load(Ordering::Acquire);
        let read = self.inner.read.load(Ordering::Acquire);
        write.wrapping_sub(read).min(self.inner.capacity) / self.inner.channels
    }

    pub fn underruns(&self) -> u64 {
        self.inner.underruns.load(Ordering::Relaxed)
    }

    pub fn underflow_frames(&self) -> u64 {
        self.inner.underflow_frames.load(Ordering::Relaxed)
    }

    /// Read up to `out.len()` interleaved f32 samples.  Missing samples are
    /// filled with silence.  Returns the number of samples actually read.
    pub fn read_f32(&self, out: &mut [f32]) -> usize {
        let channels = self.inner.channels;
        let out_frames = out.len() / channels;
        let available = self.available_samples() / channels;
        let frames = out_frames.min(available);
        let samples = frames * channels;
        out.fill(0.0);
        let read = self.inner.read.load(Ordering::Relaxed);
        for (i, slot) in out[..samples].iter_mut().enumerate() {
            let value =
                self.inner.data[(read + i) % self.inner.capacity].load(Ordering::Relaxed) as i16;
            *slot = value as f32 / 32768.0;
        }
        self.inner
            .read
            .fetch_max(read.wrapping_add(samples), Ordering::AcqRel);
        self.note_underrun(samples, out.len());
        samples
    }

    /// Read interleaved S16 samples (test/debug path).
    pub fn read_i16(&self, out: &mut [i16]) -> usize {
        let channels = self.inner.channels;
        let out_frames = out.len() / channels;
        let available = self.available_samples() / channels;
        let frames = out_frames.min(available);
        let samples = frames * channels;
        out[samples..].fill(0);
        let read = self.inner.read.load(Ordering::Relaxed);
        for (i, slot) in out[..samples].iter_mut().enumerate() {
            *slot =
                self.inner.data[(read + i) % self.inner.capacity].load(Ordering::Relaxed) as i16;
        }
        self.inner
            .read
            .fetch_max(read.wrapping_add(samples), Ordering::AcqRel);
        self.note_underrun(samples, out.len());
        samples
    }

    fn available_samples(&self) -> usize {
        let write = self.inner.write.load(Ordering::Acquire);
        let read = self.inner.read.load(Ordering::Acquire);
        write.wrapping_sub(read).min(self.inner.capacity)
    }

    fn note_underrun(&self, read: usize, requested: usize) {
        if read < requested {
            self.inner.underruns.fetch_add(1, Ordering::Relaxed);
            self.inner.underflow_frames.fetch_add(
                (requested.saturating_sub(read) / self.inner.channels) as u64,
                Ordering::Relaxed,
            );
        }
    }
}

struct CallbackState {
    ring: RingConsumer,
    clock: Arc<PlaybackClock>,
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
    producer: RingProducer,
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
    /// started (0 starts on the first write).  `buffer_seconds` sizes the
    /// ring that absorbs arrival jitter and overruns.
    pub fn open(
        device: &str,
        rate: u32,
        channels: u8,
        frames_per_buffer: u32,
        playout_ms: f64,
        buffer_seconds: f64,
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
        let nominal = (buffer_seconds.max(0.25) * rate as f64).round() as usize;
        let ring_frames = nominal
            .max(prefill_frames.saturating_mul(2))
            .max(frames_per_buffer as usize * 4)
            .max(rate as usize / 4)
            .max(1024);
        let (producer, consumer) = PlaybackRing::new(ring_frames, channels);
        let clock = Arc::new(PlaybackClock::default());
        clock.set_sample_rate(rate);
        let mut state = Box::new(CallbackState {
            ring: consumer,
            clock: Arc::clone(&clock),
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
            producer,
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

    pub fn buffered_frames(&self) -> usize {
        self.producer.buffered_frames()
    }

    /// Push mixed f32 samples into the ring and start the stream once the
    /// configured playout cushion (or a one-second timeout) is available.
    pub fn push_f32(&mut self, samples: &[f32], gain: f32) -> Result<()> {
        if samples.is_empty() {
            return Ok(());
        }
        if self.first_write.is_none() {
            self.first_write = Some(Instant::now());
        }
        self.producer.write_f32(samples, gain);
        self.start_if_ready()
    }

    /// Start the stream when enough audio is buffered.  Called on packet
    /// arrival and from the monitor's 250 ms receive timeout so a partial
    /// prefill still starts.
    pub fn start_if_ready(&mut self) -> Result<()> {
        if self.started {
            return Ok(());
        }
        let enough = self.prefill_frames == 0
            || self.producer.buffered_frames() >= self.prefill_frames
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
        PlaybackStats {
            device: self.device.clone(),
            rate: self.rate,
            channels: self.channels as u32,
            frames_played: self.clock.frames_played(),
            callbacks: self.clock.callbacks(),
            silent_frames: self.clock.silent_frames(),
            buffered_frames: self.producer.buffered_frames(),
            underruns: self
                .state
                .is_null()
                .then_some(0)
                .unwrap_or_else(|| unsafe { (*self.state).ring.underruns() }),
            underflow_frames: if self.state.is_null() {
                0
            } else {
                unsafe { (*self.state).ring.underflow_frames() }
            },
            dropped_samples: self.producer.dropped_samples(),
            overruns: self.producer.overruns(),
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
    let state = &*(user_data as *const CallbackState);
    let frames = frames_per_buffer as usize;
    if frames == 0 {
        return PA_CONTINUE;
    }
    let channels = state.ring.channels();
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
    let out = std::slice::from_raw_parts_mut(output as *mut f32, samples);
    let played = state.ring.read_f32(out);
    state.clock.finish_callback(frames, played / channels);
    PA_CONTINUE
}

/// Enumerate PortAudio output devices.  Returns the devices and, if known,
/// the default output index.  Loads and terminates the library itself.
pub fn list_output_devices() -> Result<(Vec<DeviceInfo>, Option<i32>)> {
    let api = Api::load()?;
    let devices = api.devices()?;
    let default = devices.iter().find(|d| d.is_default).map(|d| d.index);
    Ok((devices, default))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drain_i16(consumer: &RingConsumer, n: usize) -> Vec<i16> {
        let mut out = vec![0i16; n];
        let got = consumer.read_i16(&mut out);
        assert_eq!(got, n);
        out
    }

    #[test]
    fn ring_round_trips_and_wraps() {
        let (producer, consumer) = PlaybackRing::new(8, 2);
        assert_eq!(producer.capacity_frames(), 8);
        assert_eq!(producer.channels(), 2);
        assert_eq!(producer.write_i16(&[1, 2, 3, 4, 5, 6]), 6);
        assert_eq!(producer.buffered_frames(), 3);
        assert_eq!(drain_i16(&consumer, 6), vec![1, 2, 3, 4, 5, 6]);
        assert_eq!(consumer.buffered_frames(), 0);

        // Wrap: write across the physical end of the ring, then read it back.
        assert_eq!(producer.write_i16(&[10, 11, 12, 13, 14, 15]), 6);
        assert_eq!(drain_i16(&consumer, 6), vec![10, 11, 12, 13, 14, 15]);
        assert_eq!(producer.dropped_samples(), 0);
        assert_eq!(consumer.underruns(), 0);
    }

    #[test]
    fn ring_overrun_drops_oldest_samples() {
        let (producer, consumer) = PlaybackRing::new(4, 1);
        producer.write_i16(&[1, 2, 3, 4]);
        // Six more samples into a four-sample ring: the first two are
        // discarded, the newest four remain.
        producer.write_i16(&[5, 6, 7, 8, 9, 10]);
        // The ring was already full with 1..4; keeping the newest four means
        // dropping those four plus the first two new samples.
        assert_eq!(producer.dropped_samples(), 6);
        assert_eq!(producer.overruns(), 1);
        assert_eq!(drain_i16(&consumer, 4), vec![7, 8, 9, 10]);
    }

    #[test]
    fn ring_underrun_fills_silence() {
        let (producer, consumer) = PlaybackRing::new(16, 2);
        producer.write_i16(&[100, -100, 200, -200]);
        let mut out = vec![1.0f32; 8];
        let got = consumer.read_f32(&mut out);
        assert_eq!(got, 4);
        assert!(out[0] > 0.0);
        assert!(out[1] < 0.0);
        assert_eq!(out[4..], [0.0, 0.0, 0.0, 0.0]);
        assert_eq!(consumer.underruns(), 1);
        // Two frames were requested but only two were available, so two
        // frames of silence were inserted.
        assert_eq!(consumer.underflow_frames(), 2);
    }

    #[test]
    fn ring_bounds_oversized_writes_to_newest_samples() {
        let (producer, consumer) = PlaybackRing::new(3, 1);
        producer.write_i16(&[1, 2, 3, 4, 5]);
        assert_eq!(producer.dropped_samples(), 2);
        assert_eq!(drain_i16(&consumer, 3), vec![3, 4, 5]);
    }

    #[test]
    fn ring_clear_discards_buffered_audio() {
        let (producer, consumer) = PlaybackRing::new(8, 1);
        producer.write_i16(&[1, 2, 3]);
        producer.clear();
        assert_eq!(producer.buffered_frames(), 0);
        let mut out = vec![0i16; 2];
        assert_eq!(consumer.read_i16(&mut out), 0);
        assert_eq!(out, vec![0, 0]);
        assert_eq!(consumer.underruns(), 1);
    }

    #[test]
    fn ring_converts_f32_with_gain_and_saturation() {
        let (producer, consumer) = PlaybackRing::new(8, 1);
        producer.write_f32(&[0.5, -0.5, 2.0, -2.0], 2.0);
        // 0.5*2 -> 1.0 -> 32767; -2.0*2 saturates to -32767.
        assert_eq!(drain_i16(&consumer, 4), vec![32767, -32767, 32767, -32767]);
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
    fn callback_pulls_from_ring_and_counts_silence_without_hardware() {
        let (producer, consumer) = PlaybackRing::new(8, 2);
        let clock = Arc::new(PlaybackClock::default());
        let state = Box::new(CallbackState {
            ring: consumer,
            clock: Arc::clone(&clock),
        });
        let user = Box::into_raw(state).cast::<c_void>();
        producer.write_f32(&[0.25; 4], 1.0); // two stereo frames

        let mut out = vec![0.0f32; 8]; // four stereo frames requested
        let ret = unsafe {
            pa_callback(
                std::ptr::null(),
                out.as_mut_ptr().cast(),
                4,
                std::ptr::null(),
                0,
                user,
            )
        };
        assert_eq!(ret, PA_CONTINUE);
        // First two frames carry audio; the missing two become silence.
        assert!(out[..4].iter().all(|s| (*s - 0.25).abs() < 1e-6));
        assert_eq!(out[4..], [0.0; 4]);
        assert_eq!(clock.frames_played(), 4);
        assert_eq!(clock.callbacks(), 1);
        assert_eq!(clock.silent_frames(), 2);
        unsafe {
            drop(Box::from_raw(user.cast::<CallbackState>()));
        }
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
        // Start on the first write and let a few callbacks run.
        out.push_f32(&[0.0; 960 * 2], 1.0).expect("start stream");
        std::thread::sleep(std::time::Duration::from_millis(60));
        let stats = out.stats();
        assert!(stats.callbacks > 0, "callback clock did not advance");
        assert!(stats.frames_played >= 960);
        out.stop();
    }
}
