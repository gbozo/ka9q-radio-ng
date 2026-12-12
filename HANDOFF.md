# ka9q-radio-ng handoff

This repository is the Rust port of **ka9q-radio**. A new session should treat
this repo as the only working tree.

## Repository layout

- Rust project: `/usr/local/src/no-sdr/ka9q_radio_rust`
- Remote: `https://github.com/gbozo/ka9q-radio-ng.git`
- Branch: `main`
- It is also a submodule of `/usr/local/src/no-sdr`:
  - parent remote: `https://github.com/gbozo/no-sdr.git`
  - submodule path: `ka9q_radio_rust`
- Official C reference: `/usr/local/src/ka9q-radio`
  - upstream: `https://github.com/ka9q/ka9q-radio.git`
  - current reference HEAD when this was written: `d6fde79d`
  - `/tmp/opencode/ka9q-radio` is a symlink to the official clone.

Do not edit the parent `no-sdr` repository from the new session unless the
parent submodule pointer is being intentionally updated.

## Build and test

Use the Cargo installation available in this environment:

```bash
cd /usr/local/src/no-sdr/ka9q_radio_rust
PATH=/root/.cargo/bin:$PATH CARGO_HOME=/home/opencode/.cargo cargo test --lib
PATH=/root/.cargo/bin:$PATH CARGO_HOME=/home/opencode/.cargo cargo test --all-targets
PATH=/root/.cargo/bin:$PATH CARGO_HOME=/home/opencode/.cargo cargo check --all-targets
PATH=/root/.cargo/bin:$PATH CARGO_HOME=/home/opencode/.cargo cargo check --no-default-features
```

Current baseline at handoff:

- `cargo test --lib`: **539 passed (1 hardware probe ignored)**
- `cargo test --all-targets`: all suites pass
- `cargo check --all-targets`: clean
- `cargo check --no-default-features`: clean
- Builds use sccache automatically via `.cargo/config.toml` +
  `scripts/sccache-wrapper.sh` when it is installed; incremental compilation
  is disabled so sccache can cache artifacts.
- `serverrs` and its sdroxide native-driver/raw-decoder stack have been
  removed. Hardware is librtlsdr (RTL-SDR), SoapySDR (all other drivers),
  rtl_tcp, IQ files and the synthetic generator.
- A fresh five-way convergence audit (demods, DSP, config/modes,
  daemon/pipeline, CLI tools) was applied in five local commits on
  2026-12-11; see the latest entries in `PARITY_LOG.md` and `tasks.md`.
  No remaining P0/P1 issues are known.

Release build:

```bash
PATH=/root/.cargo/bin:$PATH CARGO_HOME=/home/opencode/.cargo \
  cargo build --release --bin radiod --bin control --bin monitor \
  --bin powers --bin metadump --bin pcmrecord --bin pcmcat --bin packetd
```

## Start by reading

1. `PARITY_LOG.md` — checkpoints, rules, remaining accepted gaps.
2. `README.md` and `PORTING.md` — architecture and porting notes.
3. `tasks.md` — backlog/design notes (long; search rather than read whole).
4. Upstream C under `/usr/local/src/ka9q-radio/src`.

## Architecture map

```
src/radiod.rs        daemon/controller: static + dynamic channels, polls, status,
                     Avahi, DNS/status port handling, lifecycle generations
src/pipeline.rs      front-end reader, FFT worker pool, shared ring, channel
                     workers, RTP/RTCP/SAP send scheduling, poll staggering
src/channel.rs       per-channel runtime: filter/filter2, demod, output queue,
                     Opus encoder rebuilds, status, commands, ISB
src/dsp/filter.rs    fast-convolution filter, real/complex input and real output
src/dsp/noise.rs     C n0.c estimator
src/demod/           linear, FM, WFM, spectrum, RDS/TMC
src/status.rs        TLV wire protocol plus RDS extension TLVs 122-132
src/rtp.rs           RTP/RTCP/G.711, per-sender payload maps
src/multicast.rs     sockets, TTL 0 loopback, interface joins, TTL/iface semantics
src/frontend/        sig_gen, file, rtl_tcp, librtlsdr, SoapySDR
src/decoders.rs      WSJT-family decoder slots
src/oggopus.rs       Ogg Opus muxer
src/record.rs        pcmrecord naming/segmentation/exec helpers
src/wd.rs            wd-record sync state machine, PPS detector, notch, diagnostics
src/bin/             radiod, control, monitor, powers, metadump, pcmrecord,
                     pcmcat, packetd, opusd, opussend, pcmsend, decoderd, ...
```

## Recent parity work to preserve

- Front-end reader, FFT workers, shared ring and one worker per channel.
- C-compatible control/status port **5006**, data groups on **5004**, per-channel
  status on `data-group:5006`.
- Status destination matrix follows C: SSRC 0 and all-channel polls publish
  on the metadata group only; numbered polls/commands publish metadata plus
  `data-group:5006` (spectrum: metadata only); periodic beacons publish only
  `data-group:5006`.  The command source is never a destination.
- `OUTPUT_DATA_SOURCE_SOCKET`/SAP announce the data output socket's resolved
  egress address (TTL-0 loopback, explicit interface, or a route probe when
  the kernel leaves an unconnected socket at `0.0.0.0`), preserving the bound
  source port.
- TTL 0 means loopback/IGMP semantics; TTL > 0 joins output groups.
- Dynamic RTP payload maps are kept per sender (with a shared fallback); status `RTP_PT` and packets agree.
- Real-output WFM `(L+R)` filter; complex DC quadrature preserved (19 kHz pilot).
- Squelch-tail flush/status cadence and four-channel staggered global polls.
- AFSK Gardner clock recovery + 900-2500 Hz analytic bandpass.
- Spectrum analysis: unconfigured channels idle until RBW/bin count arrive;
  wideband always windows the raw input with C's real half/blanking rules;
  narrowband recomputes the `fft_avg * fft_n` sliding ring on every poll; and
  complex->complex filters place odd-size output FFT bins like `filter.c`.
- Packetd nonblocking per-SSRC sessions, RTCP SR/RR/BYE, SAP/Avahi.
- Ogg Opus recording with standard silence packet gap padding.
- `wd-record` native WSPRDaemon path: `-W` minute state machine, PPS sync
  (`--sync-*`), 500 Hz I/Q notch, resync/short files, `-E`/`-q`/`-Y`, the
  C shared-memory diagnostic block, raw-arrival RTP diagnostics before
  resequencing, and the per-second `check_stream_skew()` log.  Status beacons
  are serviced by `AudioStream::recv_with_status()`, which polls the data and
  status descriptors together, and are applied to existing sessions, so the
  skew clock advances during status-only periods even when no audio packets
  arrive.
  Non-`-W` recording still uses pcmrecord; `-x` forwards a one-shot length
  limit (`pcmrecord --one-shot`) instead of reusing pcmrecord's `-L`
  segmentation.
- C CLI parity: `tune` accepts the full C option set (gain/RF gain/atten,
  filter edges, mode, sample rate, channels, encoding, AGC, buffer, lifetime,
  destination/source, sweep, quiet/verbose) and reports the tagged reply.
  `pcmsend`/`opussend` live capture uses runtime PortAudio input with an
  `arecord`/`parecord` fallback (WAV file mode is still available).
  `monitor` receives every repeated `-I`/`-d`/positional group on its own
  thread and mixes them; sessions/rings are keyed by group+SSRC, and a failed
  group is reported without stopping the others.  WAV output remains one
  stream and records the first joined group's latched SSRC.
- RDS: group sync correction, PS/RT, AF Method A/B, EON, ODA/RT+/TMC subsets,
  RDS2 group type C containers with per-carrier state, generic RFT file
  reassembly and ODA channel accumulation, status extension TLVs.
- TMC: 3A LTN is the conditional-access authority; EAG supplies ENCID/LTNBE
  without forcing encryption, and clear-LTN 3A clears stale administration
  data.
- WSJT-family foreground decoding remains available through `decoders.rs`.
- Optional Avahi publication via `avahi-publish-*` or static `/etc/avahi`.

## 2026-12-12 — fresh non-driver audit

Four read-only audits compared the port against C `d6fde79d` (drivers
excluded).  Fixed: `sig_gen` dBFS/noise semantics, beam file rate and
real/complex classification, monitor playout/soft-clip/device handling, Ogg
retune serials, rotator TCP, mandatory `aprsfeed -u`, S16BE xattrs, runtime
`OUTPUT_CHANNELS`/`FILTER2`, NaN command rejection, ring-lapse padding,
spectrum poll destinations, Opus `OUTPUT_SAMPLES`, preset TTL/update,
`FIRST_LO`, dynamic-channel defaults, RTP re-priming, `GAIN`/AGC semantics,
Linear gain-dB reporting, the 71.25 kHz RDS2 carrier, RDS2 group type C /
per-carrier state, and TMC EAG/LTN conditional-access handling.

Live PRESET reconfiguration is now split explicitly: `preset_needs_restart()`
rebuilds only for demod/rate/channel/encoding/filter2/decoder changes and the
structural spectrum geometry (`resolution-bw`, `bin-count`, `crossover`);
window/shape/overlap/avg, RDS2/TMC keys and tables, `dc-cut`, TTL/update and
the ordinary gain/squelch/filter fields reach the running demod in place.
PRESET Opus settings are classified by `opus_apply_plan()`: bitrate/bandwidth/
FEC/DTX update the encoder in place, an application change recreates only the
encoder (keeping queued PCM and the RTP PT), and rate/channel changes use the
normal rebuild.  A preset `prio` is applied to the running worker with
`pthread_setschedparam`; a rejected change is logged once and the old effective
priority is kept in `ChannelStatus.prio` (extension TLV 134).
Per-channel C `beam` weights are applied by the main complex->complex filter.
Spectrum analysis now idles until RBW/bin-count are configured, always windows
wideband input, uses C's sliding narrowband ring, and handles odd output FFT
sizes without a one-bin rotation.  RDS2 upper streams now decode group type C
containers and expose per-carrier state; RFT pipes reassemble complete files
from variant-0 length and variant-1 CRC metadata with bounded memory and
timeout, and ODA channels accumulate opaque 7-byte payloads per AID/channel.
TMC encryption follows the 3A LTN while EAGs only update ENCID/LTNBE.

Still open: application-specific type C ODA semantics.  RFT and legacy
channels are reassembled/accumulated generically.

## Known accepted gaps

See `PARITY_LOG.md` open items. Highlights:

- PortAudio input for `pcmsend`/`opussend` uses the blocking `Pa_ReadStream`
  path; without a usable input device it falls back to `arecord`/`parecord`.
  A numeric PortAudio input index is translated to the enumerated device name
  for the fallback when PortAudio can still enumerate devices.
  `opussend -f N` sets in-band FEC and the expected packet-loss percentage.
- `wd-record -x` is one-shot for files; with `--stdout`/`--exec` it still
  streams until the idle timeout because cat mode has no file length.
- `monitor` mixes all input groups for PortAudio/stdout/`--exec`/`-P`; WAV
  (`-o`) records one latched session, selectable with `--record-group N` or
  defaulting to the first joined group.
- Live `prio` changes use Linux `pthread_setschedparam`; other platforms treat
  the request as a successful no-op.  On Linux, lacking CAP_SYS_NICE makes the
  kernel reject a new realtime priority: the worker logs it once, keeps the old
  effective priority, and status continues to report that old value.
- `tune` follows C's short options where they conflict: `-s` is SSRC (not the
  status group) and numeric `-c` is the channel count; use `--status` and
  `--channel`/`--section` for the old port spellings.
- Full ISO RDS/TMC databases and a standalone `rdsd` are not implemented.
  TMC ISO 14819-6 location decryption and optional multi-carrier RDS2 are in.
  RDS2 upper streams (66.5/71.25/76 kHz) decode group type C containers:
  tunnelled legacy A/B groups, ODA channel payloads and channel-to-AID
  assignments.  RFT files are reassembled from the type C RFT containers
  (pipe/toggle/segment address, variant-0 length and variant-1 CRC) with a
  163 840-byte cap and inactivity timeout; group type C ODA channels keep a
  bounded opaque payload history per AID/channel.  Application-specific ODA
  interpretation is still left to callers.  `WfmDemod::rds_data_for`/
  `rds_carriers` expose each carrier independently while `rds_data` keeps the
  best stream for status beacons.
- Beam weights are used by the two-file `hardware = beam` source and by the
  live two-front-end `hardware = beam-live` source.  The ordinary single-input
  complex->complex filter also applies C's per-channel `beam` weights
  (`a-amp`/`a-phase`/`b-amp`/`b-phase`, including the filter.c DC/Nyquist
  special bins); real-input and real-output filters ignore them, as in C.
  Both external beam paths support signed
  per-input sample delays (`a-delay`/`b-delay`) before weighting and an
  optional `coherence = auto` tracker that estimates the slow B-to-A complex
  gain by block correlation and applies it before the user weights.  The
  tracker bypasses silence/uncorrelated blocks, smooths magnitude and phase
  separately with `coherence-time`, and reports the latest coherence through
  `Source::coherence()` and the `BEAM_COHERENCE` status extension.  The live
  source still rejects unequal actual sample rates or frequencies instead of
  resampling.  It cannot make two free-running devices phase-coherent: a
  shared reference clock/LO is still required, and only a deterministic delay
  and slowly varying observable phase/amplitude differences can be removed.
- SDRplay / Airspy HF+ / ELAD have attenuator-only gain, not calibrated dB gain.
- F16 WAV uses C's nonstandard format; locale grouping is approximate.
- Monitor playback now defaults to a runtime `dlopen` PortAudio output; the
  callback is the clock.  Like C, each session has its own output ring and the
  callback sums every active session at the global `Output_time` read pointer
  (silence on underrun, C's early/late trimming on overrun).  Each session
  tracks C's `wptr`/`qlen`: timestamp jumps insert/trim frames, markers and
  restarts reset to `playout + Output_time`, and queues outside 0..1.5 s are
  reset.  A reset only touches that session's ring, so its queued frames are
  abandoned without disturbing other sessions.  Per-session queue, drift,
  reset, inserted/dropped-frame and callback-clock counters are public for
  tests.  PortAudio failure falls back to `aplay`, then WAV.
- Spectrum wideband prefers the raw A/D ring and only reconstructs from
  overlap-save blocks after a ring lapse.
- Receiver payload maps are per sender, with a shared fallback for tools.
- `if_power_max` has no C status TLV.
- WD `--raw` now keeps C's WAV header, the xattr set includes timing/drift,
  `Start timesnap` and linear non-AGC `gain` fields, sequence/timestamp
  diagnostics use raw socket arrival order, `/proc/net/udp` queue depths feed
  the diagnostics, sessions use C's `{SSRC, PT, sender}` identity, queue
  maxima reset per file, and the per-second stream-skew log follows C.  The
  `AudioStream::poll_status()` drains status beacons during status-only
  periods and existing sessions are refreshed from them, so status clocktime
  and skew checks keep advancing even when no audio packets arrive.  The
  non-WD `starting offset` xattr remains zero (as in C's WD path); non-`-W`
  recording still delegates to `pcmrecord`.
- PortAudio now has C's one-ring-per-session architecture.  The callback sums
  every active session at a single global read pointer, so a
  timestamp-jump/marker/queue reset abandons only the reset session's queued
  frames.  Per-session `wptr`/`qlen`, timestamp-jump trim/silence,
  marker/restart resets, 0..1.5 s bounds and callback-clock accounting are
  preserved.  The callback applies C's `opus_pcm_soft_clip()` and slot reuse
  waits one callback epoch so a recycled ring cannot contribute stale audio.

## External-tooling caveat

Some automation outside this repo has occasionally deleted root files in the
parent `no-sdr` tree (TODO/WORK/rustport/tasks/plan/.graphifyignore). That is
outside this repository. If working only in `ka9q-radio-ng`, ignore it; if the
parent files disappear, restore them with `git checkout HEAD -- <file>`.

## Commit/push rules

- This repo is the new working home: commit here.
- Push to `origin main` when instructed.
- If the parent should pick up a new submodule commit:
  ```bash
  cd /usr/local/src/no-sdr
  git add ka9q_radio_rust
  git commit -m "chore: update ka9q_radio_rust submodule"
  git push origin main   # only when asked
  ```
- Keep parent `config/config.yaml` untouched.
