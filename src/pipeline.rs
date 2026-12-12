//! Threaded receive pipeline.
//!
//! This is the Rust equivalent of the C `radiod` threading model:
//!
//! * one **front-end reader** thread owns the blocking [`Source`] and assembles
//!   input blocks (`write_cfilter` / `write_rfilter`);
//! * one or more **FFT worker** threads run the shared forward FFT
//!   (`run_fft`) — enabled with the `fft-threads` config key;
//! * a **shared input ring** publishes completed frames by job number, with
//!   per-slot completion counters and a condvar (`completed_jobs` /
//!   `completion_counter` in filter.c);
//! * one **demodulator worker** thread per channel waits for its next job,
//!   runs the output IFFT, demodulator, RTP send and status beacons
//!   (`demod_thread` in radio.c).
//!
//! Keeping channels on their own threads means a slow channel (Opus, RDS, WFM)
//! cannot stall the front end or the other channels, exactly as in the C
//! version.

use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crossbeam_channel::{bounded, unbounded, Receiver, RecvTimeoutError, Sender, TryRecvError};
use num_complex::Complex32;

use crate::channel::{ChannelCommand, ChannelRuntime, FrameOutput};
use crate::config::Dictionary;
use crate::dsp::filter::{FilterInput, InputFrame, InputSpec, TimeBlock};
use crate::frontend::{if_power_full_scale, scale_ad, Source};
use crate::multicast::UdpSender;
use crate::report::{
    rtcp_compound, sap_destination, sap_packet, RtcpReport, SapMedia, SapMediaKind, SapSession,
};
use crate::status::{encode_channel_status, ChannelStatus, DemodType, FrontendStatus};
use crate::util::{gps_time_ns, unix_time_ns};
use crate::{Error, Result, DEFAULT_RTCP_PORT};

/// Completed frames shared by the reader and every channel worker.
struct RingInner {
    slots: Vec<Option<Arc<InputFrame>>>,
    /// Job number stored in each slot; `None` means "never written".
    completed: Vec<Option<u64>>,
    /// One past the highest published job number.
    highest: u64,
}

pub struct SharedInput {
    inner: Mutex<RingInner>,
    cond: Condvar,
    nd: usize,
    /// Raw front-end samples retained for `wideband_poll()`, independent of
    /// the FFT ring.  C's input ring holds the same mirrored A/D data.
    raw: Mutex<RawRing>,
}

struct RawRing {
    samples: Vec<Complex32>,
    /// Absolute sample index of `samples[0]`.
    base: u64,
    capacity: usize,
}

impl RawRing {
    fn push(&mut self, start: u64, samples: &[Complex32]) {
        let expected = self.base + self.samples.len() as u64;
        if start != expected {
            self.samples.clear();
            self.base = start;
        }
        self.samples.extend_from_slice(samples);
        if self.samples.len() > self.capacity {
            let drop = self.samples.len() - self.capacity;
            self.samples.drain(..drop);
            self.base += drop as u64;
        }
    }

    fn window(&self, end: u64, len: usize) -> Option<Vec<Complex32>> {
        if len == 0 || end < len as u64 {
            return None;
        }
        let start = end - len as u64;
        let base_end = self.base + self.samples.len() as u64;
        if start < self.base || end > base_end {
            return None;
        }
        let off = (start - self.base) as usize;
        Some(self.samples[off..off + len].to_vec())
    }
}

impl SharedInput {
    /// `nd` ring slots (the `ring` config key).  It must be at least
    /// `fft_threads + 1` so a worker can never overwrite an in-flight frame.
    pub fn new(nd: usize, points: usize) -> Arc<Self> {
        let nd = nd.max(2);
        // Enough for the longest wideband FFT plus its averaged frames.  The
        // cap bounds memory when `points` is unusually large.
        let capacity = (nd * points.max(1024) * 2).max(65_536).min(8 * 1024 * 1024);
        Arc::new(Self {
            inner: Mutex::new(RingInner {
                slots: (0..nd).map(|_| None).collect(),
                completed: vec![None; nd],
                highest: 0,
            }),
            cond: Condvar::new(),
            nd,
            raw: Mutex::new(RawRing {
                samples: Vec::with_capacity(capacity.min(262_144)),
                base: 0,
                capacity,
            }),
        })
    }

    /// Append raw front-end samples.  `start` is the absolute sample index.
    pub fn push_raw(&self, start: u64, samples: &[Complex32]) {
        if samples.is_empty() {
            return;
        }
        self.raw.lock().unwrap().push(start, samples);
    }

    /// Copy a contiguous raw window ending at `end` (exclusive).  Returns
    /// `None` if the ring has already advanced past it; callers then fall back
    /// to reconstructing the overlap-save window.
    pub fn raw_window(&self, end: u64, len: usize) -> Option<Vec<Complex32>> {
        self.raw.lock().unwrap().window(end, len)
    }

    pub fn nd(&self) -> usize {
        self.nd
    }

    /// Publish a completed input frame.  Frames may arrive out of order when
    /// several FFT workers are active; consumers wait on the slot for their
    /// exact job number.
    pub fn publish(&self, frame: InputFrame) {
        let job = frame.jobnum;
        let mut g = self.inner.lock().unwrap();
        let slot = (job % self.nd as u64) as usize;
        if let Some(old) = g.slots[slot].as_ref() {
            // A very slow consumer may still hold an Arc clone, so dropping
            // the ring reference is safe.
            let _ = old;
        }
        g.slots[slot] = Some(Arc::new(frame));
        g.completed[slot] = Some(job);
        g.highest = g.highest.max(job + 1);
        self.cond.notify_all();
    }

    /// Create a cursor positioned at the next frame to be published.
    pub fn cursor(self: &Arc<Self>) -> FrameCursor {
        let g = self.inner.lock().unwrap();
        FrameCursor {
            shared: self.clone(),
            next_jobnum: g.highest,
            dropped: 0,
        }
    }
}

/// Per-channel read cursor into [`SharedInput`].  Blocks until the next job is
/// available and skips forward (counting drops) if the ring has lapped it.
pub struct FrameCursor {
    shared: Arc<SharedInput>,
    next_jobnum: u64,
    pub dropped: u64,
}

impl FrameCursor {
    pub fn shared(&self) -> &Arc<SharedInput> {
        &self.shared
    }

    fn take_locked(&mut self, g: &mut RingInner) -> Option<Arc<InputFrame>> {
        loop {
            let slot = (self.next_jobnum % self.shared.nd as u64) as usize;
            match g.completed[slot] {
                Some(job) if job >= self.next_jobnum => {
                    if let Some(frame) = g.slots[slot].as_ref() {
                        if frame.jobnum == self.next_jobnum {
                            let out = frame.clone();
                            self.next_jobnum += 1;
                            return Some(out);
                        }
                        // The ring advanced past this job while we were not
                        // scheduled.  Account for the skip and continue.
                        self.dropped += frame.jobnum - self.next_jobnum;
                        self.next_jobnum = frame.jobnum;
                        continue;
                    }
                }
                _ => {}
            }
            // If the writer has lapped the ring, jump to the oldest slot that
            // may still be live instead of waiting forever for a lost job.
            if g.highest > self.next_jobnum + self.shared.nd as u64 {
                let target = g.highest - self.shared.nd as u64;
                if target > self.next_jobnum {
                    self.dropped += target - self.next_jobnum;
                    self.next_jobnum = target;
                    continue;
                }
            }
            return None;
        }
    }

    /// Block until the next frame is ready.
    pub fn next(&mut self) -> Option<Arc<InputFrame>> {
        let shared = self.shared.clone();
        let mut g = shared.inner.lock().unwrap();
        loop {
            if let Some(f) = self.take_locked(&mut g) {
                return Some(f);
            }
            g = shared.cond.wait(g).unwrap();
        }
    }

    /// Wait up to `timeout` for the next frame.  Used by worker loops so they
    /// can still service commands when the front end is idle or out of range.
    pub fn next_timeout(&mut self, timeout: Duration) -> Option<Arc<InputFrame>> {
        let shared = self.shared.clone();
        let mut g = shared.inner.lock().unwrap();
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(f) = self.take_locked(&mut g) {
                return Some(f);
            }
            let now = Instant::now();
            if now >= deadline {
                return None;
            }
            let (next, _) = shared.cond.wait_timeout(g, deadline - now).unwrap();
            g = next;
        }
    }
}

/// Commands sent to the front-end reader thread.  Keeping the blocking
/// `Source::read` on its own thread means tuning never has to wait for the
/// demodulators and vice versa.
/// Best-effort CPU pinning like sched.c; failure is ignored.
pub fn apply_affinity(cpu: Option<usize>) {
    #[cfg(target_os = "linux")]
    if let Some(cpu) = cpu {
        unsafe {
            let mut set: libc::cpu_set_t = std::mem::zeroed();
            libc::CPU_ZERO(&mut set);
            libc::CPU_SET(cpu, &mut set);
            libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set);
        }
    }
    #[cfg(not(target_os = "linux"))]
    let _ = cpu;
}

/// Online CPU ids, in ascending order.
pub fn online_cpus() -> Vec<usize> {
    #[cfg(target_os = "linux")]
    unsafe {
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        if libc::sched_getaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &mut set) == 0 {
            let mut out = Vec::new();
            for cpu in 0..libc::CPU_SETSIZE as usize {
                if libc::CPU_ISSET(cpu, &set) {
                    out.push(cpu);
                }
            }
            return out;
        }
    }
    Vec::new()
}

/// Best-effort SCHED_FIFO like sched.c `realtime()`; failure is ignored.
pub fn apply_priority(prio: i32) {
    if prio <= 0 {
        return;
    }
    let _ = set_thread_scheduler(prio, true);
}

/// Apply a live priority change to the calling channel worker.
///
/// A positive priority selects SCHED_FIFO; zero returns the thread to
/// SCHED_OTHER (the config's "no realtime" value).  Returns false when the
/// kernel rejects the change, which leaves the old scheduler state intact.
pub(crate) fn set_runtime_priority(prio: i32) -> bool {
    set_thread_scheduler(prio.max(0), prio > 0)
}

#[cfg(target_os = "linux")]
fn set_thread_scheduler(prio: i32, realtime: bool) -> bool {
    let policy = if realtime {
        libc::SCHED_FIFO
    } else {
        libc::SCHED_OTHER
    };
    unsafe {
        let mut p: libc::sched_param = std::mem::zeroed();
        p.sched_priority = prio;
        libc::pthread_setschedparam(libc::pthread_self(), policy, &p) == 0
    }
}

#[cfg(not(target_os = "linux"))]
fn set_thread_scheduler(_prio: i32, _realtime: bool) -> bool {
    // C's realtime()/norealtime() are Linux-only; treat the request as a
    // successful no-op so status keeps the configured effective value.
    true
}

/// Effective channel priority: a section `prio` overrides the global value.
pub(crate) fn channel_priority(section: i32, global: i32) -> i32 {
    if section != 0 {
        section.max(0)
    } else {
        global.max(0)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PriorityOutcome {
    Unchanged,
    Applied,
    /// The kernel rejected this desired priority; the effective value is kept.
    Rejected,
    /// This desired priority already failed once; do not retry or re-report.
    Suppressed,
}

/// Tracks the worker's retained priority and rejected attempts.
#[derive(Debug, Clone, Copy)]
pub(crate) struct PriorityRuntime {
    pub effective: i32,
    rejected: Option<i32>,
}

impl PriorityRuntime {
    pub(crate) fn new(effective: i32) -> Self {
        Self {
            effective: effective.max(0),
            rejected: None,
        }
    }

    /// Reconcile with a desired priority.  A rejection keeps `effective` and
    /// remembers the failed value so the worker does not retry (or log) every
    /// block; a later, different request is attempted normally.
    pub(crate) fn sync<F>(&mut self, desired: i32, apply: F) -> PriorityOutcome
    where
        F: FnOnce(i32) -> bool,
    {
        let desired = desired.max(0);
        if desired == self.effective {
            self.rejected = None;
            return PriorityOutcome::Unchanged;
        }
        if self.rejected == Some(desired) {
            return PriorityOutcome::Suppressed;
        }
        if apply(desired) {
            self.effective = desired;
            self.rejected = None;
            PriorityOutcome::Applied
        } else {
            self.rejected = Some(desired);
            PriorityOutcome::Rejected
        }
    }
}

pub enum SourceCommand {
    Tune(f64, Sender<Result<f64>>),
    SetGain(f32, Sender<Result<f32>>),
    SetAttenuation(f32, Sender<Result<f32>>),
    Shutdown,
}

/// Front-end reader thread.
#[allow(clippy::too_many_arguments)]
pub fn spawn_reader(
    mut source: Box<dyn Source>,
    mut input: FilterInput,
    shared: Arc<SharedInput>,
    frontend: Arc<Mutex<FrontendStatus>>,
    running: Arc<AtomicBool>,
    cmd_rx: Receiver<SourceCommand>,
    fft_tx: Option<Sender<TimeBlock>>,
    pace: bool,
    prio: i32,
    cpu: Option<usize>,
) -> JoinHandle<()> {
    thread::Builder::new()
        .name("radio input".into())
        .spawn(move || {
            apply_affinity(cpu);
            apply_priority(prio + 2);
            let sample_rate = source.sample_rate().max(1.0);
            let apply_scale = !source.applies_configured_gain();
            let mut readbuf = vec![Complex32::new(0.0, 0.0); 16384];
            let pace_start = Instant::now();
            let mut paced_samples = 0u64;
            let mut last_overranges = 0u64;
            let mut scale = 1.0f32;
            let mut shutdown = false;
            let mut read_errors = 0u32;
            while running.load(Ordering::Relaxed) && !shutdown {
                // Apply pending source commands before blocking on the device.
                while let Ok(cmd) = cmd_rx.try_recv() {
                    if apply_source_command(&mut *source, &frontend, cmd) {
                        shutdown = true;
                    }
                }
                if shutdown {
                    break;
                }
                let n = match source.read(&mut readbuf) {
                    Ok(0) => {
                        std::thread::sleep(Duration::from_millis(5));
                        continue;
                    }
                    Ok(n) => {
                        read_errors = 0;
                        n
                    }
                    Err(e) => {
                        // A transient USB/network read error must not take down
                        // every channel.  Retry briefly, then give up only if
                        // the source remains dead.
                        read_errors += 1;
                        if read_errors == 1 {
                            eprintln!("front end read: {e}");
                        }
                        if read_errors >= 50 {
                            running.store(false, Ordering::Relaxed);
                            break;
                        }
                        std::thread::sleep(Duration::from_millis(20));
                        continue;
                    }
                };
                {
                    let mut fe = frontend.lock().unwrap();
                    fe.samples += n as u64;
                    if let Some(c) = source.coherence() {
                        fe.beam_coherence = c;
                    }
                    if n > 0 {
                        let p = readbuf[..n].iter().map(|z| z.norm_sqr()).sum::<f32>() / n as f32;
                        let p = if_power_full_scale(p, fe.isreal);
                        let alpha = 1.0 - (-(n as f64 / (0.1 * sample_rate))).exp();
                        if fe.if_power.is_finite() {
                            fe.if_power += alpha as f32 * (p - fe.if_power);
                        } else {
                            fe.if_power = p;
                        }
                        if !fe.if_power_max.is_finite() || fe.if_power > fe.if_power_max {
                            fe.if_power_max = fe.if_power;
                        }
                    }
                    let overranges = source.overranges();
                    if overranges > last_overranges {
                        fe.overranges += overranges - last_overranges;
                        fe.samp_since_over = 0;
                    } else {
                        fe.samp_since_over = fe.samp_since_over.saturating_add(n as u64);
                    }
                    last_overranges = overranges;
                    // C normalises with scale_AD(); IF_POWER is measured before
                    // this correction so it stays referenced to A/D full scale.
                    if apply_scale {
                        scale = scale_ad(fe.rf_gain, fe.rf_atten, fe.rf_level_cal, fe.isreal);
                    }
                }
                if scale != 1.0 {
                    for z in readbuf[..n].iter_mut() {
                        *z *= scale;
                    }
                }
                shared.push_raw(paced_samples, &readbuf[..n]);
                paced_samples += n as u64;
                if pace {
                    let target = Duration::from_secs_f64(paced_samples as f64 / sample_rate);
                    let elapsed = pace_start.elapsed();
                    if target > elapsed {
                        std::thread::sleep(target - elapsed);
                    }
                }
                for block in input.push_blocks(&readbuf[..n]) {
                    match &fft_tx {
                        Some(tx) => {
                            let _ = tx.send(block);
                        }
                        None => shared.publish(block.complete()),
                    }
                }
            }
            let _ = source.shutdown();
        })
        .expect("spawn radio input thread")
}

/// Returns true when the reader should shut down.
fn apply_source_command(
    source: &mut dyn Source,
    frontend: &Arc<Mutex<FrontendStatus>>,
    cmd: SourceCommand,
) -> bool {
    match cmd {
        SourceCommand::Tune(hz, reply) => {
            let r = source.tune(hz);
            if let Ok(actual) = r {
                frontend.lock().unwrap().frequency = actual;
            }
            let _ = reply.send(r);
            false
        }
        SourceCommand::SetGain(db, reply) => {
            let r = source.set_gain(db);
            if let Ok(actual) = r {
                let mut fe = frontend.lock().unwrap();
                fe.rf_gain = actual;
                fe.rf_agc = source.agc_enabled();
            }
            let _ = reply.send(r);
            false
        }
        SourceCommand::SetAttenuation(db, reply) => {
            let r = source.set_attenuation(db);
            if let Ok(actual) = r {
                let mut fe = frontend.lock().unwrap();
                fe.rf_atten = actual;
                fe.rf_agc = source.agc_enabled();
            }
            let _ = reply.send(r);
            false
        }
        SourceCommand::Shutdown => true,
    }
}

/// One or more forward-FFT workers (`run_fft`).
pub fn spawn_fft_worker(
    rx: Receiver<TimeBlock>,
    shared: Arc<SharedInput>,
    running: Arc<AtomicBool>,
    prio: i32,
    cpu: Option<usize>,
) -> JoinHandle<()> {
    thread::Builder::new()
        .name("radio fft".into())
        .spawn(move || {
            apply_affinity(cpu);
            apply_priority(prio + 1);
            while running.load(Ordering::Relaxed) {
                match rx.recv_timeout(Duration::from_millis(100)) {
                    Ok(block) => shared.publish(block.complete()),
                    Err(RecvTimeoutError::Timeout) => {}
                    Err(RecvTimeoutError::Disconnected) => break,
                }
            }
        })
        .expect("spawn radio fft thread")
}

/// A command bundle routed to one channel worker.
pub struct ChannelRequest {
    pub tag: u64,
    pub commands: Vec<ChannelCommand>,
    /// Staggered all-channel poll (`chan->status.global_timer` in radio.c):
    /// reply with one status beacon on the global metadata group, and leave
    /// the tag, command counter and lifetime untouched.
    pub global_poll: bool,
}

pub enum ChannelEvent {
    /// A channel worker has exited.  `generation` identifies the exact
    /// `ChannelHandle` that owned this worker: SSRCs are reused when a dynamic
    /// channel is deleted and recreated, so the SSRC alone cannot tell a stale
    /// exit from the current channel.
    Finished { ssrc: u32, generation: u64 },
}

/// Per-channel worker (`demod_thread`).  It owns the `ChannelRuntime`, so all
/// filter/demod/RTP state is single-threaded; only the shared input ring and
/// the front-end snapshot are shared.
#[allow(clippy::too_many_arguments)]
pub fn spawn_channel(
    mut runtime: ChannelRuntime,
    mut cursor: FrameCursor,
    // Monotonic id of the owning `ChannelHandle`, echoed in `Finished`.
    generation: u64,
    frontend: Arc<Mutex<FrontendStatus>>,
    spec: InputSpec,
    blocktime: f64,
    presets: Arc<Dictionary>,
    cmd_rx: Receiver<ChannelRequest>,
    event_tx: Sender<ChannelEvent>,
    status_shared: Arc<Mutex<ChannelStatus>>,
    cfg_shared: Arc<Mutex<crate::modes::ChannelConfig>>,
    status_addr: SocketAddr,
    metadata_ttl: u8,
    iface: Option<String>,
    source_cmd: Option<Sender<SourceCommand>>,
    rtcp: bool,
    sap: bool,
    hostname: Arc<String>,
    running: Arc<AtomicBool>,
    prio: i32,
    cpu: Option<usize>,
) -> JoinHandle<()> {
    let ssrc = runtime.ssrc;
    let name = format!("{} {:08x}", runtime.cfg.demod.name(), ssrc);
    // A section may opt into a specific real-time priority; otherwise the
    // global `[global] prio` applies (C calls `realtime(chan->prio)`).
    let initial_priority = channel_priority(runtime.cfg.prio, prio);
    // `[global] status` keeps whatever port the configuration named: C sends
    // front-end and poll-reply metadata to `Frontend.metadata_dest_socket`
    // verbatim.  Only per-channel beacons use `data-group:5006`, which the
    // runtime sets up in `status_out`.
    let global_status =
        UdpSender::new_radio(status_addr, metadata_ttl, true, iface.as_deref()).ok();
    let mut rtcp_out = if rtcp {
        runtime.cfg.dest.and_then(|d| {
            // rtcp.c always reports through the TTL-1 output socket, even for
            // a ttl = 0 channel.
            UdpSender::new(rtcp_destination(d), 1, true, iface.as_deref()).ok()
        })
    } else {
        None
    };
    // Track the output destination/TTL that the current RTCP/SAP sockets were
    // created for.  OUTPUT_DATA_DEST_SOCKET changes cfg.dest and rebuilds the
    // data sockets inside ChannelRuntime, so these side channels must follow.
    let mut rtcp_dest = runtime.cfg.dest;
    // sap.mcast.net:9875
    let mut sap_out = if sap {
        match UdpSender::new_radio(sap_destination(), runtime.cfg.ttl, true, iface.as_deref()) {
            Ok(s) => Some(s),
            Err(e) => {
                eprintln!("sap socket: {e}");
                None
            }
        }
    } else {
        None
    };
    let mut sap_ttl = runtime.cfg.ttl;
    thread::Builder::new()
        .name(name)
        .spawn(move || {
            apply_affinity(cpu);
            let mut priority = PriorityRuntime::new(0);
            if priority.sync(initial_priority, set_runtime_priority) == PriorityOutcome::Rejected {
                eprintln!(
                    "channel {ssrc:08x} realtime priority {initial_priority} rejected; keeping {}",
                    priority.effective
                );
            }
            runtime.priority = priority.effective;
            let mut last_dropped = 0u64;
            let rtcp_start = gps_time_ns();
            let mut last_rtcp = Instant::now() - Duration::from_secs(1);
            let sap_start = unix_time_ns() / 1_000_000_000 + crate::NTP_EPOCH;
            let sap_id = (ssrc ^ sap_start as u32) as u16;
            // sap_send() announces immediately, then every 5 s.
            let mut last_sap = Instant::now() - Duration::from_secs(5);
            let mut pending_status: Option<bool> = None;
            loop {
                if !running.load(Ordering::Relaxed) {
                    break;
                }
                if let Some(out) = &rtcp_out {
                    if last_rtcp.elapsed() >= Duration::from_secs(1) {
                        last_rtcp = Instant::now();
                        send_rtcp(out, &runtime, rtcp_start, hostname.as_str());
                    }
                }
                if let Some(out) = &sap_out {
                    if last_sap.elapsed() >= Duration::from_secs(5) {
                        last_sap = Instant::now();
                        let fe = frontend.lock().unwrap().clone();
                        send_sap(out, &runtime, &fe, hostname.as_str(), sap_start, sap_id);
                    }
                }
                // 1. Service commands.
                let mut restart = false;
                loop {
                    match cmd_rx.try_recv() {
                        Ok(req) => {
                            runtime.note_request(req.tag, req.global_poll);
                            for cmd in req.commands {
                                if let ChannelCommand::SetPreset(ref p) = cmd {
                                    if presets.section(p).is_some() {
                                        let old_cfg = runtime.cfg.clone();
                                        runtime.cfg.preset = p.to_string();
                                        runtime.cfg.apply_section(&presets, p, blocktime);
                                        // modes.c quantises every applied
                                        // `samprate` key.
                                        runtime.cfg.samprate = crate::modes::round_samprate(
                                            runtime.cfg.samprate,
                                            blocktime,
                                            spec.overlap,
                                        );
                                        runtime.cfg.apply_demod_defaults();
                                        // A preset `data =` key retargets the
                                        // stream (and its status socket) in
                                        // place, as loadpreset() does.
                                        if let Some(section) = presets.section(p) {
                                            if section.get("data").is_some() {
                                                runtime.cfg.resolve_dest_with_dns(
                                                    crate::DEFAULT_RTP_PORT,
                                                    runtime.cfg.use_dns,
                                                );
                                                if let Some(dest) = runtime.cfg.dest {
                                                    runtime.apply(
                                                        ChannelCommand::SetOutputDest(dest),
                                                        blocktime,
                                                    );
                                                }
                                            }
                                        }
                                        // Structural preset fields rebuild the
                                        // runtime; everything else (gain,
                                        // filters, TTL/update, RDS2/TMC and
                                        // linear dc-cut) is applied live.
                                        if crate::channel::preset_needs_restart(
                                            &old_cfg,
                                            &runtime.cfg,
                                        ) {
                                            restart = true;
                                        } else {
                                            runtime.apply_preset_in_place(&old_cfg);
                                        }
                                        continue;
                                    }
                                }
                                // Front-end gain/attenuation is owned by the
                                // reader thread, not the demodulator.
                                match cmd {
                                    ChannelCommand::SetRfGain(db) => {
                                        send_source_command(&source_cmd, |reply| {
                                            SourceCommand::SetGain(db, reply)
                                        });
                                        continue;
                                    }
                                    ChannelCommand::SetRfAttenuation(db) => {
                                        send_source_command(&source_cmd, |reply| {
                                            SourceCommand::SetAttenuation(db, reply)
                                        });
                                        continue;
                                    }
                                    ChannelCommand::SetFirstLo(hz) => {
                                        send_source_tune(&source_cmd, hz.abs());
                                        continue;
                                    }
                                    _ => {}
                                }
                                if runtime.apply(cmd, blocktime) {
                                    restart = true;
                                }
                            }
                            if restart {
                                let fe = frontend.lock().unwrap().clone();
                                if let Err(e) =
                                    runtime.rebuild(&spec, blocktime, &fe, iface.as_deref())
                                {
                                    eprintln!("channel {ssrc:08x} restart: {e}");
                                }
                                restart = false;
                            }
                            // C's response() runs on the *next* demod
                            // iteration, after downconvert() has refreshed
                            // second_LO and the power estimates.  Defer the
                            // reply until the next processed frame.
                            pending_status = Some(req.global_poll);
                        }
                        Err(TryRecvError::Empty) => break,
                        Err(TryRecvError::Disconnected) => {
                            return finish(ssrc, generation, &event_tx);
                        }
                    }
                }
                // A preset may change `prio` while the worker is already
                // running.  Apply it to this thread; a rejected request keeps
                // the old priority and is reported once per value.
                let desired_priority = channel_priority(runtime.cfg.prio, prio);
                let outcome = priority.sync(desired_priority, set_runtime_priority);
                if outcome == PriorityOutcome::Rejected {
                    eprintln!(
                        "channel {ssrc:08x} priority {desired_priority} rejected; keeping {}",
                        priority.effective
                    );
                }
                runtime.priority = priority.effective;
                // Publish the post-command configuration so radiod's channel
                // list, retune decisions and Avahi records stay current.
                *cfg_shared.lock().unwrap() = runtime.cfg.clone();
                // OUTPUT_DATA_DEST_SOCKET (or a TTL command) rebuilds the
                // data sockets inside ChannelRuntime; the RTCP and SAP side
                // channels were created from the old destination and must be
                // recreated too.
                if rtcp && runtime.cfg.dest != rtcp_dest {
                    rtcp_dest = runtime.cfg.dest;
                    rtcp_out = rtcp_dest.and_then(|d| {
                        UdpSender::new(rtcp_destination(d), 1, true, iface.as_deref()).ok()
                    });
                }
                if sap && runtime.cfg.ttl != sap_ttl {
                    sap_ttl = runtime.cfg.ttl;
                    sap_out =
                        UdpSender::new_radio(sap_destination(), sap_ttl, true, iface.as_deref())
                            .ok();
                }
                if runtime.deleted {
                    break;
                }
                // 2. Wait for the next input frame (with a timeout so
                //    commands are serviced when the front end is idle).
                let dropped_before = last_dropped;
                let frame = match cursor.next_timeout(Duration::from_millis(50)) {
                    Some(f) => f,
                    None => continue,
                };
                if cursor.dropped != last_dropped {
                    runtime.filter_drops = cursor.dropped.min(i32::MAX as u64) as i32;
                    last_dropped = cursor.dropped;
                    // Keep timestamps continuous across a ring lapse.  C emits
                    // a zero block for a small lag; one zero block per lapse is
                    // a close match for the skipped-frame case.
                    if cursor.dropped > dropped_before {
                        // C emits one zero block per skipped job (filter.c),
                        // not one for the whole lapse.
                        for _ in dropped_before..cursor.dropped {
                            let _ = runtime.send_gap();
                        }
                    }
                }
                let fe = frontend.lock().unwrap().clone();
                let result = runtime.process(&frame, fe.frequency, Some(cursor.shared()));
                match result {
                    Ok(Some(FrameOutput::Audio(samples))) => {
                        let silent = runtime.silence;
                        if runtime.send(&samples, silent).is_err() {
                            // Keep the worker alive; a transient socket error
                            // must not take the channel down.
                        }
                    }
                    Ok(Some(FrameOutput::Flush)) => {
                        let _ = runtime.flush();
                    }
                    Ok(None) => {}
                    Err(e) => eprintln!("channel {ssrc:08x} process: {e}"),
                }
                // 3. Status.  This is `response()` in radio.c: becoming active
                //    arms the output timer, `response_needed` (a squelch close
                //    or a poll) forces an immediate beacon, and the timer only
                //    restarts while the channel is producing audio.
                let mut status_due = false;
                let mut forced = false;
                let timer_was_idle = runtime.output_timer == 0;
                if runtime.update != 0 && runtime.output_timer == 0 && !runtime.silence {
                    runtime.output_timer = 1;
                }
                let armed = timer_was_idle && runtime.output_timer != 0;
                if let Some(global_poll) = pending_status.take() {
                    // Deferred command/poll reply, built after this frame was
                    // processed (C's response() runs on the next iteration).
                    runtime.response_needed = false;
                    runtime.output_timer = runtime.update;
                    let status = runtime.status(&fe);
                    *status_shared.lock().unwrap() = status.clone();
                    send_status(
                        &mut runtime,
                        &fe,
                        &status,
                        &status_addr,
                        global_status.as_ref(),
                        !global_poll,
                        global_poll,
                    );
                } else {
                    if runtime.response_needed {
                        runtime.response_needed = false;
                        runtime.output_timer = runtime.update;
                        status_due = true;
                        forced = true;
                    } else if !armed && runtime.update != 0 && runtime.output_timer > 0 {
                        runtime.output_timer -= 1;
                        if runtime.output_timer == 0 {
                            if !runtime.silence {
                                runtime.output_timer = runtime.update;
                            }
                            status_due = true;
                        }
                    }
                    if status_due {
                        let status = runtime.status(&fe);
                        *status_shared.lock().unwrap() = status.clone();
                        // A timer expiry is output-stream status only; a
                        // forced response (squelch close) also publishes on
                        // the metadata group, as radio.c `response()` does.
                        // Spectrum has no data-group copy of a poll/forced
                        // response, even when `forced` is set.
                        send_status(
                            &mut runtime,
                            &fe,
                            &status,
                            &status_addr,
                            global_status.as_ref(),
                            forced,
                            false,
                        );
                    }
                }
                // 4. Lifetime.
                if runtime.lifetime > 0 {
                    runtime.lifetime -= 1;
                    if runtime.lifetime == 0 {
                        runtime.deleted = true;
                    }
                }
                if runtime.deleted {
                    break;
                }
            }
            finish(ssrc, generation, &event_tx);
        })
        .expect("spawn channel worker")
}

fn finish(ssrc: u32, generation: u64, event_tx: &Sender<ChannelEvent>) {
    let _ = event_tx.send(ChannelEvent::Finished { ssrc, generation });
}

/// Send a compound RTCP SR + SDES packet like rtcp.c.
fn send_rtcp(out: &UdpSender, runtime: &ChannelRuntime, start_gps_ns: u64, hostname: &str) {
    let packet = rtcp_compound(&RtcpReport {
        ssrc: runtime.rtp.ssrc,
        rtp_timestamp: ((gps_time_ns().saturating_sub(start_gps_ns)) / 1_000_000_000) as u32,
        packet_count: runtime.rtp.seq as u32,
        byte_count: runtime.rtp.bytes as u32,
        cname_host: hostname,
        session_name: "KA9Q Radio Program",
    });
    let _ = out.send(&packet);
}

/// Build and send a SAP/SDP announcement like rtcp.c `sap_send()`.
fn send_sap(
    out: &UdpSender,
    runtime: &ChannelRuntime,
    frontend: &FrontendStatus,
    hostname: &str,
    start_time: u64,
    id: u16,
) {
    let Some(dest) = runtime.cfg.dest else {
        return;
    };
    // rtcp.c `sap_send()` announces the output socket's source address.
    // Resolve it after the first send so an unconnected socket reports the
    // egress address rather than the wildcard bind address.
    let source_ip = runtime
        .out
        .as_ref()
        .and_then(|s| s.source_addr().ok())
        .map(|a| a.ip())
        .or_else(|| match dest {
            std::net::SocketAddr::V4(_) => {
                Some(std::net::IpAddr::V4(std::net::Ipv4Addr::UNSPECIFIED))
            }
            std::net::SocketAddr::V6(_) => {
                Some(std::net::IpAddr::V6(std::net::Ipv6Addr::UNSPECIFIED))
            }
        })
        .unwrap();
    let user = std::env::var("USER").unwrap_or_else(|_| "-".into());
    let rate = if runtime.opus.is_some() {
        if crate::rtp::legal_opus_samprate(runtime.audio_rate) {
            runtime.audio_rate
        } else {
            runtime.opus_rate
        }
    } else {
        runtime.audio_rate
    };
    let channels = if runtime.opus.is_some() {
        runtime.opus_channels
    } else {
        runtime.demod_channels()
    };
    let info = format!(
        "PCM output stream from ka9q-radio on {}",
        frontend.description
    );
    let packet = sap_packet(&SapSession {
        id,
        source_ip,
        user: &user,
        hostname,
        start_time,
        session_name: &format!("radio {}", frontend.description),
        info: &info,
        dest,
        ttl: runtime.cfg.ttl,
        media: SapMedia {
            kind: SapMediaKind::Audio,
            port: 5004,
            payload_type: runtime.payload_type,
            encoding: runtime.cfg.encoding.name(),
            rate,
            channels,
        },
    });
    if let Err(e) = out.send(&packet) {
        eprintln!("sap send: {e}");
    }
}

fn send_source_tune(tx: &Option<Sender<SourceCommand>>, hz: f64) {
    if let Some(tx) = tx {
        let (reply, rx) = bounded(1);
        if tx.send(SourceCommand::Tune(hz, reply)).is_ok() {
            let _ = rx.recv_timeout(Duration::from_secs(1));
        }
    }
}

fn send_source_command<F>(tx: &Option<Sender<SourceCommand>>, make: F)
where
    F: FnOnce(Sender<Result<f32>>) -> SourceCommand,
{
    if let Some(tx) = tx {
        let (reply, rx) = bounded(1);
        if tx.send(make(reply)).is_ok() {
            let _ = rx.recv_timeout(Duration::from_secs(1));
        }
    }
}

/// RTCP always uses the channel's data destination on port 5005
/// (`chan->output.rtcp_dest_socket`).
fn rtcp_destination(mut dest: SocketAddr) -> SocketAddr {
    dest.set_port(DEFAULT_RTCP_PORT);
    dest
}

/// Destinations for one status packet, deduplicated in send order.
///
/// C's `response()` has three paths:
/// * a periodic output-stream beacon goes only to `chan->status.dest_socket`
///   (the data group on port 5006);
/// * a single-channel poll/command reply goes to that status destination and
///   to `Frontend.metadata_dest_socket`;
/// * a staggered all-channel poll reply goes only to the metadata socket.
///
/// C never unicasts to the command source.  Deduplication keeps a configured
/// metadata group that happens to be the channel's status group from making
/// clients see the same beacon twice.
fn status_destinations(
    status_out: Option<SocketAddr>,
    metadata_addr: SocketAddr,
    poll_reply: bool,
    global_only: bool,
) -> Vec<SocketAddr> {
    let mut out: Vec<SocketAddr> = Vec::new();
    let mut push = |addr: SocketAddr| {
        if !out.contains(&addr) {
            out.push(addr);
        }
    };
    if global_only {
        push(metadata_addr);
        return out;
    }
    // radio.c sends the metadata copy of a poll/command reply first.
    if poll_reply {
        push(metadata_addr);
    }
    // Periodic channel status belongs on the channel's data group:5006.
    push(status_out.unwrap_or(metadata_addr));
    out
}

/// Full destination set for one channel status packet, including the
/// spectrum-only rule from radio.c.
fn status_packet_destinations(
    demod: DemodType,
    status_out: Option<SocketAddr>,
    metadata_addr: SocketAddr,
    poll_reply: bool,
    global_only: bool,
) -> Vec<SocketAddr> {
    if matches!(demod, DemodType::Spectrum | DemodType::Spectrum2) && poll_reply {
        // radio.c sends a spectrum poll reply only to the metadata socket;
        // the full BIN_DATA vector is not copied to the channel data group.
        vec![metadata_addr]
    } else {
        status_destinations(status_out, metadata_addr, poll_reply, global_only)
    }
}

fn send_status(
    runtime: &mut ChannelRuntime,
    frontend: &FrontendStatus,
    status: &ChannelStatus,
    metadata_addr: &SocketAddr,
    global: Option<&UdpSender>,
    poll_reply: bool,
    global_only: bool,
) {
    let fe_packet = encode_channel_status(frontend, status);
    let status_dest = runtime.status_out.as_ref().map(|s| s.dest());
    let destinations = status_packet_destinations(
        runtime.cfg.demod,
        status_dest,
        *metadata_addr,
        poll_reply,
        global_only,
    );
    // radio_status.c increments OUTPUT_METADATA_PACKETS before each send
    // call, once per destination actually used.
    runtime.status_packets = runtime
        .status_packets
        .saturating_add(destinations.len() as u64);
    let mut failures = 0u64;
    for addr in destinations {
        // The metadata group belongs on radiod's metadata socket (its own
        // interface/TTL); channel:5006 belongs on the channel data socket.
        // Using the data socket for both loses the split-interface metadata
        // path that C preserves.
        let failed = if addr == *metadata_addr {
            if let Some(s) = global {
                s.send_to(&fe_packet, &addr).is_err()
            } else if let Some(s) = &runtime.status_out {
                s.send_to(&fe_packet, &addr).is_err()
            } else if let Some(s) = &runtime.out {
                s.send_to(&fe_packet, &addr).is_err()
            } else {
                false
            }
        } else if let Some(s) = &runtime.out {
            s.send_to(&fe_packet, &addr).is_err()
        } else if let Some(s) = &runtime.status_out {
            s.send_to(&fe_packet, &addr).is_err()
        } else if let Some(s) = global {
            s.send_to(&fe_packet, &addr).is_err()
        } else {
            false
        };
        if failed {
            failures += 1;
        }
    }
    runtime.errors = runtime.errors.saturating_add(failures);
}

/// Convenience wrapper used by the controller to tune the front end.
pub fn tune_source(tx: &Sender<SourceCommand>, hz: f64) -> Result<f64> {
    let (reply, rx) = crossbeam_channel::bounded(1);
    tx.send(SourceCommand::Tune(hz, reply))
        .map_err(|_| Error::other("front-end reader stopped"))?;
    rx.recv_timeout(Duration::from_secs(2))
        .map_err(|_| Error::other("front-end tune timed out"))?
}

/// Drain a receiver of command bundles (used by tests and worker loops).
pub fn try_drain<T>(rx: &Receiver<T>) -> Vec<T> {
    let mut out = Vec::new();
    while let Ok(v) = rx.try_recv() {
        out.push(v);
    }
    out
}

#[allow(dead_code)]
fn _assert_send<T: Send>() {}
#[allow(dead_code)]
fn _assertions() {
    _assert_send::<ChannelRuntime>();
    _assert_send::<FilterInput>();
    let _ = unbounded::<u8>();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(job: u64, points: usize) -> InputFrame {
        InputFrame {
            jobnum: job,
            sample_index: job * 8,
            block_len: 8,
            points,
            spectrum: vec![Complex32::new(job as f32, 0.0); points],
        }
    }

    #[test]
    fn channel_priority_prefers_section_then_global() {
        assert_eq!(channel_priority(1, 5), 1);
        assert_eq!(channel_priority(0, 5), 5);
        assert_eq!(channel_priority(2, 0), 2);
        // Negative priorities mean "no realtime", never a negative nice value.
        assert_eq!(channel_priority(-1, 0), 0);
        assert_eq!(channel_priority(0, -3), 0);
    }

    #[test]
    fn rejected_priority_change_keeps_old_value_and_reports_once() {
        let mut state = PriorityRuntime::new(1);
        let mut attempts = Vec::new();
        let outcome = state.sync(2, |p| {
            attempts.push(p);
            false
        });
        assert_eq!(outcome, PriorityOutcome::Rejected);
        assert_eq!(state.effective, 1, "rejection must keep the old priority");
        assert_eq!(attempts, vec![2]);

        // The same rejected value is not retried (or logged) every block.
        let outcome = state.sync(2, |p| {
            attempts.push(p);
            true
        });
        assert_eq!(outcome, PriorityOutcome::Suppressed);
        assert_eq!(attempts, vec![2]);
        assert_eq!(state.effective, 1);

        // Returning to the retained value is a no-op and clears the failure
        // memory, so the rejected value can be tried again after a new change.
        assert_eq!(
            state.sync(1, |_| panic!("no scheduler call for an unchanged value")),
            PriorityOutcome::Unchanged
        );
        let outcome = state.sync(2, |p| {
            attempts.push(p);
            true
        });
        assert_eq!(outcome, PriorityOutcome::Applied);
        assert_eq!(state.effective, 2);
        assert_eq!(attempts, vec![2, 2]);

        // A different value is attempted normally.
        let outcome = state.sync(3, |p| {
            attempts.push(p);
            true
        });
        assert_eq!(outcome, PriorityOutcome::Applied);
        assert_eq!(state.effective, 3);
        assert_eq!(attempts, vec![2, 2, 3]);
    }

    #[test]
    fn ring_reorders_out_of_order_completions() {
        let shared = SharedInput::new(4, 32);
        let mut cursor = shared.cursor();
        shared.publish(frame(1, 32));
        shared.publish(frame(0, 32));
        shared.publish(frame(2, 32));
        let a = cursor.next_timeout(Duration::from_millis(10)).unwrap();
        let b = cursor.next_timeout(Duration::from_millis(10)).unwrap();
        let c = cursor.next_timeout(Duration::from_millis(10)).unwrap();
        assert_eq!((a.jobnum, b.jobnum, c.jobnum), (0, 1, 2));
        assert_eq!(cursor.dropped, 0);
    }

    #[test]
    fn ring_skips_when_consumer_laps() {
        let shared = SharedInput::new(2, 32);
        let mut cursor = shared.cursor();
        for job in 0..6 {
            shared.publish(frame(job, 32));
        }
        // Slot 0 now holds job 4; the cursor must skip 0..3 and count drops.
        let first = cursor.next_timeout(Duration::from_millis(10)).unwrap();
        assert_eq!(first.jobnum, 4);
        assert!(cursor.dropped >= 4);
    }

    #[test]
    fn raw_ring_returns_contiguous_windows() {
        let shared = SharedInput::new(4, 32);
        let a: Vec<_> = (0..64).map(|i| Complex32::new(i as f32, 0.0)).collect();
        shared.push_raw(0, &a);
        let w = shared.raw_window(64, 16).unwrap();
        assert_eq!(w[0], Complex32::new(48.0, 0.0));
        assert_eq!(w[15], Complex32::new(63.0, 0.0));
        // A gap resets the ring rather than inventing continuity.
        shared.push_raw(100, &a[..8]);
        assert!(shared.raw_window(64, 16).is_none());
        assert_eq!(shared.raw_window(108, 8).unwrap().len(), 8);
    }

    #[test]
    fn rtcp_uses_the_data_destination_on_port_5005() {
        let dest: SocketAddr = "239.1.2.3:5004".parse().unwrap();
        assert_eq!(
            rtcp_destination(dest),
            "239.1.2.3:5005".parse::<SocketAddr>().unwrap()
        );
    }

    /// Exact destination matrix from radio.c `response()`/radio_status.c:
    ///
    /// | path                         | metadata | channel status |
    /// |------------------------------|----------|----------------|
    /// | SSRC 0 front-end poll        | yes      | no             |
    /// | numbered poll / command      | yes      | yes            |
    /// | all-channel poll             | yes      | no             |
    /// | periodic output beacon       | no       | yes            |
    /// | spectrum poll                | yes      | no             |
    ///
    /// The command source is never a destination.
    #[test]
    fn status_destination_matrix_matches_c() {
        let channel: SocketAddr = "239.1.2.3:5006".parse().unwrap();
        let configured: SocketAddr = "239.10.0.1:5017".parse().unwrap();
        // Numbered poll / command reply.
        assert_eq!(
            status_packet_destinations(DemodType::Linear, Some(channel), configured, true, false),
            vec![configured, channel]
        );
        // Periodic output-stream beacon.
        assert_eq!(
            status_packet_destinations(DemodType::Linear, Some(channel), configured, false, false),
            vec![channel]
        );
        // Staggered all-channel poll: metadata only.
        assert_eq!(
            status_packet_destinations(DemodType::Linear, Some(channel), configured, true, true),
            vec![configured]
        );
        assert_eq!(
            status_packet_destinations(DemodType::Linear, Some(channel), configured, false, true),
            vec![configured]
        );
        // Spectrum polls go to the metadata socket only, even for a numbered
        // channel, because the BIN_DATA vector is not copied to the data group.
        assert_eq!(
            status_packet_destinations(DemodType::Spectrum, Some(channel), configured, true, false),
            vec![configured]
        );
        assert_eq!(
            status_packet_destinations(
                DemodType::Spectrum2,
                Some(channel),
                configured,
                true,
                false
            ),
            vec![configured]
        );
        // Spectrum has no automatic output interval, but a forced response
        // still uses the channel status destination like C's timer path.
        assert_eq!(
            status_packet_destinations(
                DemodType::Spectrum,
                Some(channel),
                configured,
                false,
                false
            ),
            vec![channel]
        );
    }

    /// A configured data-group interface from `data = group,iface` must not
    /// change where the per-channel status goes.
    #[test]
    fn channel_status_stays_on_the_data_group() {
        let data: SocketAddr = "239.1.2.3:5004".parse().unwrap();
        assert_eq!(
            crate::multicast::channel_status_addr(data),
            "239.1.2.3:5006".parse::<SocketAddr>().unwrap()
        );
    }

    /// A poll reply that names the channel's own status group must not make
    /// `send_status` transmit the same packet twice.
    #[test]
    fn poll_reply_destinations_are_deduplicated() {
        let status: SocketAddr = "239.1.2.3:5006".parse().unwrap();
        let global: SocketAddr = "239.0.0.1:5006".parse().unwrap();
        assert_eq!(
            status_destinations(Some(status), global, true, false),
            vec![global, status]
        );
        assert_eq!(
            status_destinations(Some(status), global, false, false),
            vec![status]
        );
        // Metadata and the channel status destination may be the same group.
        assert_eq!(
            status_destinations(Some(global), global, true, false),
            vec![global]
        );
        assert_eq!(status_destinations(None, global, true, true), vec![global]);
        // An all-channel poll has only the metadata destination, even if a
        // command source was recorded elsewhere.
        assert_eq!(
            status_destinations(Some(status), global, true, true),
            vec![global]
        );
    }

    fn test_frontend() -> FrontendStatus {
        FrontendStatus {
            samprate: 24_000.0,
            frequency: 10_000_000.0,
            bitspersample: 16,
            ..Default::default()
        }
    }

    fn test_runtime() -> ChannelRuntime {
        let input = FilterInput::new(480, 24_000.0, 4);
        let spec = input.spec();
        let mut cfg = crate::modes::ChannelConfig::default();
        cfg.name = "test".into();
        cfg.demod = DemodType::Linear;
        cfg.freq = 10_000_000.0;
        cfg.samprate = 12_000;
        cfg.low = -3_000.0;
        cfg.high = 3_000.0;
        cfg.dest = Some("127.0.0.1:5004".parse().unwrap());
        ChannelRuntime::new(cfg, 0x1234, &spec, 0.02, &test_frontend(), None).unwrap()
    }

    /// A failed status `sendto` increments OUTPUT_ERRORS once per failed
    /// destination; successful copies do not.
    #[test]
    fn status_send_failures_increment_output_errors() {
        let mut rt = test_runtime();
        let fe = test_frontend();
        let status = rt.status(&fe);
        let bad: SocketAddr = "127.0.0.1:0".parse().unwrap();
        rt.out.as_mut().unwrap().set_dest(bad).unwrap();
        rt.status_out.as_mut().unwrap().set_dest(bad).unwrap();

        // All-channel/global path: one bad destination.
        let before_errors = rt.errors;
        let before_packets = rt.status_packets;
        send_status(&mut rt, &fe, &status, &bad, None, true, true);
        assert_eq!(rt.errors, before_errors + 1);
        assert_eq!(rt.status_packets, before_packets + 1);

        // Periodic channel status: one bad destination.
        let before_errors = rt.errors;
        let before_packets = rt.status_packets;
        send_status(&mut rt, &fe, &status, &bad, None, false, false);
        assert_eq!(rt.errors, before_errors + 1);
        assert_eq!(rt.status_packets, before_packets + 1);

        // Numbered poll: status group fails, a distinct metadata group
        // succeeds.  The counter advances for both destinations but only the
        // failure is charged to OUTPUT_ERRORS.
        let good: SocketAddr = "127.0.0.1:5006".parse().unwrap();
        let before_errors = rt.errors;
        let before_packets = rt.status_packets;
        send_status(&mut rt, &fe, &status, &good, None, true, false);
        assert_eq!(rt.errors, before_errors + 1);
        assert_eq!(rt.status_packets, before_packets + 2);
    }

    /// A deduplicated poll reply transmits and counts one packet, not two.
    #[test]
    fn deduplicated_poll_reply_counts_one_send() {
        let mut rt = test_runtime();
        let fe = test_frontend();
        let status = rt.status(&fe);
        let same: SocketAddr = "127.0.0.1:5006".parse().unwrap();
        rt.out.as_mut().unwrap().set_dest(same).unwrap();
        rt.status_out.as_mut().unwrap().set_dest(same).unwrap();
        let before_packets = rt.status_packets;
        let before_errors = rt.errors;
        send_status(&mut rt, &fe, &status, &same, None, true, false);
        assert_eq!(rt.status_packets, before_packets + 1);
        assert_eq!(rt.errors, before_errors);
    }

    /// The worker's exit event identifies the exact channel generation so a
    /// stale exit cannot be mistaken for a recreated channel with the same SSRC.
    #[test]
    fn finished_event_carries_the_channel_generation() {
        let (tx, rx) = crossbeam_channel::unbounded();
        finish(0x1234_5678, 7, &tx);
        match rx.try_recv() {
            Ok(ChannelEvent::Finished { ssrc, generation }) => {
                assert_eq!(ssrc, 0x1234_5678);
                assert_eq!(generation, 7);
            }
            _ => panic!("expected a Finished event"),
        }
    }
}
