# ka9q_radio_rust parity log

Working rules for this pass:

- Only `ka9q_radio_rust/` is touched.
- No pushes. Commits are local checkpoints.
- Upstream reference: `/tmp/opencode/ka9q-radio/src`.
- Build/test: `PATH=/root/.cargo/bin:$PATH CARGO_HOME=/home/opencode/.cargo cargo test --lib`.
- Every checkpoint: run tests, update this log and `tasks.md`.

## Checklist

| Area | State | Notes |
|---|---|---|
| Threaded reader / FFT pool / ring / channel workers | done | `src/pipeline.rs` |
| Fast-convolution filter, overlap, exact geometry | done | `src/dsp/filter.rs` |
| Noise estimator, real-input gain, IQ correction hooks | done | `src/dsp/noise.rs`, filter |
| Linear / FM / WFM / RDS / spectrum demods | mostly | RDS sync correction, 2A/2B, AF/clock/DI/ECC/PTYN; RDS2 type C containers, RFT reassembly and per-carrier state |
| WFM stereo pilot, squelch, RDS feed | done | pilot-cubed coherent RDS feed |
| Spectrum wideband/narrowband, goodchoice/lcm, bytes | yes | windowed raw wideband, sliding-ring narrowband |
| Status encode/decode, RTCP, SAP, RTP queue | done | `src/status.rs`, `src/pipeline.rs` |
| RF gain/atten, sweep, prio, affinity | done | `src/radiod.rs`, `src/channel.rs` |
| Config parser / presets / band plans | audit needed | `src/config.rs`, `src/modes.rs` |
| Front-end drivers | audit needed | `src/frontend/` |
| control / monitor / pcm tools | audit needed | `src/bin/`, `src/control.rs` |

## Checkpoints

- `2026-12-12` monitor multi-group input: every configured `-d`/`-I`/
  positional group is now joined and received on its own thread, then
  multiplexed to the existing decode/mix loop over a bounded channel.
  `AudioStream` already owns a group's socket, RTP reorder/SSRC state,
  payload map, status beacons and source filtering, so those stay independent
  per group.  The mixer and PortAudio ring registry are keyed by
  `(group << 32) | SSRC`, preventing a repeated SSRC on two groups from
  sharing a session/ring/playout cursor.  A group whose join fails, or whose
  data socket returns five consecutive errors, is marked failed and removed
  from service while the remaining groups keep playing; group packet/byte/
  last-SSRC/last-audio health is reported periodically and at shutdown.
  `--stdout`, `--exec`, `-P`, `aplay` and PortAudio mix all healthy groups.
  WAV (`-o`) remains single-stream: it records the first group that joined
  and latches one SSRC from that group.  Tests cover config+CLI group
  assembly, group/SSRC key isolation, simultaneous packets from two groups
  with the same SSRC (legacy and clocked ring paths), and failure isolation
  in the health tracker.
- `2026-12-12` PRESET-driven Opus and live channel priority:
  - `channel::opus_apply_plan()` classifies an Opus configuration change
    without constructing an encoder.  Bitrate, bandwidth, FEC and DTX are
    applied in place with libopus controls; an application change recreates
    only the encoder, and rate/channel/encoding changes keep their existing
    rebuild path.  A PRESET now passes the pre-preset config through
    `apply_preset_in_place(old)`, so those fields reach the running encoder;
    `OPUS_*` commands use the same path instead of their old one-field-at-a-
    time `else if` chain.
  - An application rebuild preserves `out_queue`, the queue age and the RTP
    payload type, matching C `setup_opus()` (which destroys the encoder but
    leaves `output.queue` alone).  Rate/channel changes still flush before
    rebuilding because the queued PCM layout changes.
  - The channel worker applies a preset `prio` to its own running thread with
    `pthread_setschedparam`: positive values select SCHED_FIFO and zero returns
    to SCHED_OTHER.  A rejected change is logged once per value and the old
    effective priority is kept; `ChannelStatus.prio` records the retained
    value and is exposed as extension TLV 134 (C has no priority TLV).
  - Tests: pure Opus plan classification (in-place vs application/rate/
    channel/encoding rebuild), an application change preserving queued audio
    without an early flush, priority selection/policy (section over global,
    rejection keeps the old value, suppressed retry and recovery), and status
    carrying the effective priority.  Full lib suite: 524 passed, 1 ignored.
- `2026-12-12` status/source/destination parity:
  - C destination matrix now matched exactly.  SSRC 0 front-end polls send
    one beacon to `Frontend.metadata_dest_socket` (no output-group copy, no
    command-source unicast).  Numbered channel polls and commands send to the
    metadata group and to the channel's `data-group:5006` status destination
    (spectrum polls: metadata only, because C does not copy `BIN_DATA` to the
    data group).  Staggered all-channel polls send metadata only.  Periodic
    output-timer beacons send only to `data-group:5006`.  Forced
    `response_needed` updates (squelch close) use the poll destination set.
    `ChannelRequest`/`PollScheduler` no longer carry a requester address;
    tools (`control`, `metadump`, `powers`) listen on the proper status
    group/address instead of command-source unicast replies.
  - `OUTPUT_DATA_SOURCE_SOCKET` is resolved while encoding from the data
    output socket (`UdpSender::source_addr()`), not from the bind-time
    snapshot.  On platforms where an unconnected UDP socket keeps `0.0.0.0`,
    the egress address is resolved from an explicit interface, TTL-0
    loopback, or a connected probe socket (C `get_local_address_for`
    semantics); the bound source port is preserved.  SAP/SDP uses the same
    source address.
  - `OUTPUT_METADATA_PACKETS` advances once per destination actually sent
    (deduplicated); a failed `sendto` increments `OUTPUT_ERRORS` once, and a
    front-end-only failure does not charge a channel.  Tests cover the full
    destination matrix, spectrum/all-channel/front-end cases, deduplication,
    source-address population (TTL 0 and unicast) and send-error counting.

- `2026-12-12` per-channel complex beam weights: the main downconverter now
  applies C's `filter.c` complex->complex beam synthesis for channels with
  `beam = yes`.  `a-amp`/`a-phase` and `b-amp`/`b-phase` are converted by
  `set_filter_weights()` (`alpha = (a - jb)/2`, `beta = (a + jb)/2`) and used
  as `alpha*X[k] + beta*conj(X[N-k])`; DC and even-length Nyquist bins use
  C's literal `(alpha+beta)*Re(X) + (alpha-beta)*Im(X)` special case.  The
  weights are applied only to complex-input/complex-output filters, refreshed
  by live preset/filter updates, and never passed to `filter2`.  New tests
  cover distinct I/Q inputs with 90/180-degree phases, the special bins,
  the unchanged non-beam path, real input/output ignoring beam, and live
  weight/preset updates.
- `2026-12-12` live-PRESET reconfiguration: `pipeline.rs` now classifies a
  preset through `channel::preset_needs_restart()` instead of its old
  rate/demod/channels/encoding/filter2 list.  In-place presets reach the
  running demod: `LinearDemod::apply_config` updates the `dc-cut` high-pass
  coefficient, `WfmDemod::apply_config` toggles the 66.5/71.25/76 kHz RDS2
  carriers and reloads/replaces TMC CSV tables and ISO 14819-6 service keys,
  and `SpectrumDemod::apply_config` regenerates the window and applies
  shape/overlap/avg.  Structural spectrum fields (`resolution-bw`/`bin-count`/
  `crossover`) rebuild the runtime so the downconverter rate, filter and FFT
  plan match the new geometry.  TTL/update/lifetime retain their existing
  in-place behaviour.  Classification:
  - live: `freq`, `shift`, `low`, `high`, `kaiser-beta`,
    `filter2-kaiser-beta`, `gain`, `headroom`, `threshold`,
    `recovery-rate`, `hang-time`, squelch fields, AGC/PLL/square/envelope/
    threshold-extend, tone/de-emphasis, `ttl`, `update`/`status-interval`,
    `lifetime`, `buffer`, `pacing`, sweep fields, `dc-cut`, `rds2`,
    `tmc-key`, `tmc-events`, `tmc-locations`, `window`, `spectrum-shape`,
    `spectrum-overlap`, `spectrum-avg`, and `data` (destination applied in
    place).
  - restart: `demod`, `samprate`, `channels`, `encoding`, `filter2`
    blocking, `decoder`, and structural spectrum `resolution-bw`/
    `bin-count`/`crossover`; enabling ISB without stereo/filter2 also
    rebuilds so the setup is forced like `new_inner()`.
  - superseded by the latest checkpoint above: `prio` and PRESET-driven Opus
    encoder changes now reach the running worker/encoder in place.
  Tests cover RDS2/TMC-only, spectrum window/shape/overlap and `dc-cut`
  presets reaching the running demod, plus RBW/bin-count rebuilding with the
  expected narrowband FFT size and output rate.
- `2026-12-12` spectrum-analysis parity (unconfigured idle/window, narrowband
  sliding ring, odd FFT placement):
  - `SpectrumDemod` now publishes no bins until both RBW and bin count are
    configured, mirroring `demod_spectrum()`'s sleep loop.  The old shared-FFT
    bin-grouping fallback (no analysis window and no real-input half/blanking
    rules) is gone: configured wideband always window-frames the raw input as
    `wideband_poll()` does, including the +3 dB real-input gain and the
    `[0, fft_n/2]` / `[-fft_n/2, (fft_n+1)/2)` out-of-range blanking.
  - Narrowband keeps C's `ring_size = fft_avg * fft_n` sliding ring and
    recomputes every overlapping window on each poll, so a high
    `SPECTRUM_AVG` / low RBW channel publishes immediately instead of waiting
    for a full fresh average window.
  - `FilterOutput` complex->complex selection now uses
    `wp = (s_bins + 1) / 2` with `q = shift - s_bins / 2`, fixing the one-bin
    rotation when the output FFT size is odd.
  - Tests cover the windowed wideband response (Hann vs rectangular half-bin
    tone), real-image blanking, unconfigured idle, narrowband sliding-ring
    cadence, and an odd `out_points` centered tone.
- `2026-12-12` remaining CLI parity gaps:
  `tune` gained the C short/long option set (gain, RF gain/attenuation,
  filter edges, mode/preset, sample rate, channels, encoding, AGC, buffer,
  lifetime, destination, source, sweep rate/start/duration/period, quiet and
  verbose), sends them in one tagged command, and reports the reply fields.
  `pcmsend`/`opussend` regained C live mode (`-I`, `-R`, `-L`, `-p`, `-T`, and
  `-B`/`-o`/`-x`/`-f` for Opus) using runtime PortAudio input with an
  `arecord`/`parecord` fallback, while WAV file mode is unchanged.
  `wd-record -x` without `-W` now asks `pcmrecord` for a one-shot length limit
  (`--one-shot`) instead of segmenting.  `monitor` retains repeated `-I` and
  positional groups (all groups are now received; see the multi-group entry
  above).  Tests cover option parsing, one-shot file accounting, group
  retention and the capture fallback argv.
- `2026-12-12` RDS2 type C and TMC conditional access:
  RDS2 streams 1-3 are no longer parsed as bare version-A/B groups.  Their
  block 1 high byte is the IEC 62106-2 group type C Function Header; FH=00
  tunnels legacy A/B groups, FH=01 carries 7-byte group type C ODA channel
  payloads, FH=10 000000 assigns channels to AIDs, and FH=10xxxx/11xxxxxx are
  reserved.  `RdsData` carries `stream` and `rds2` state (`last_group`,
  `oda_channels`, `oda_payloads`); `WfmDemod::rds_data_for` and
  `rds_carriers` expose 66.5/71.25/76 kHz independently while `rds_data`
  keeps the best-carrier status view.  RDS2 symbol offsets (1/2, 1/4, 3/4
  symbol) are exposed and exercised in tests; 71.25 kHz no longer shares the
  old 76 kHz test assumption.  TMC encryption now follows 3A LTN alone:
  LTN 0 sets encrypted, any clear LTN clears it.  An EAG updates ENCID/LTNBE
  but never forces encryption, and a later clear/nonmatching 3A clears stale
  LTNBE/ENCID/test state.  `effective_location_table` only prefers LTNBE
  while the service is encrypted.  Tests cover per-carrier state, type C
  containers/tunnelling, channel assignment, EAG-after-clear, stale clearing,
  encrypted-to-clear transitions and ISO 14819-6 round-trip decryption.
- `2026-12-12` RDS2 RFT and group type C ODA accumulation:
  type C RFT containers (`FH=0010yyyy`) are now reassembled per pipe.
  Assignment method 1 variant 0 supplies the file version/ID/size and CRC
  flag; variant 1 supplies chunk CRC mode/address/CRC.  The RFT data group's
  toggle bit and 15-bit segment address drive first/last/completeness, with
  duplicate and out-of-order segment accounting.  Incomplete files expire
  after 5 000 groups or 60 s of an injected wall clock; buffers are capped at
  the protocol's 163 840 bytes per pipe, with at most 16 pipes and 8 retained
  completed files per data-stream.  Completed payloads, metadata and optional
  CRC verdict are exposed in `Rds2Data::rft_files`/`completed_rft_file`;
  active state is in `rft_pipes`/`rft_pipe`.  Group type C ODA channels now
  keep an opaque bounded payload history per AID/channel in `oda_states`
  (`channel_state`); assignment methods 1-4 retain their application bytes,
  and a channel reassignment starts fresh state.  Unknown applications are
  not interpreted.  Tests cover multi-container reassembly, missing /
  duplicate / out-of-order segments, timeout, bounded memory/history, CRC,
  ODA accumulation/truncation/reassignment, and tunnelled legacy groups
  coexisting with type C ODA data.  Per-carrier `RdsData` and the
  best-carrier `rds_data()` view are unchanged.

- `2026-12-12` WD stream-skew trigger during status-only periods:
  `AudioStream::recv_with_status()` polls the data and status descriptors
  together; `wd-record` refreshes existing sessions from `status_channels`, so
  fresh status beacons advance the skew clock even when no audio packets
  arrive.
  C's `check_stream_skew()` `last_skew_ns` gate is ported as the pure
  `wd::StreamSkewGate`, with tests covering status-only intervals, active/idle
  filtering and the 1 Hz gate without sockets.
- `2026-12-12` monitor PortAudio per-session output rings: replaced the one
  shared mixed S16 ring with a C-style ring per SSRC.  The receive/mixing
  thread writes each session's resampled f32 frames at that session's `wptr`;
  the PortAudio callback sums every active session at the global
  `Output_time` read pointer.  A reset (`reset_playout()`) now moves only the
  reset session's cursor and silences its fresh cushion, so queued frames are
  abandoned without disturbing other sessions.  Join/leave reuses fixed slots
  while keeping ring storage valid for the callback, and underrun/overrun,
  timestamp jump, marker/restart and callback-clock accounting are unchanged.
  The callback applies C's `opus_pcm_soft_clip()`, and a slot reused during a
  callback is skipped until the next epoch.  Hardware-free tests cover
  two-session summation with different writes, join/leave reuse,
  underrun/overrun, playout-cushion resets and reset isolation.
- `2026-12-12` monitor PortAudio per-session playout clock: each SSRC now
  carries C's `wptr`/`qlen` state against the callback frame clock.  RTP
  timestamp jumps move the write cursor and insert silence or trim newest
  frames; restart/marker resets place the cursor at `playout + Output_time`;
  queues outside C's 0..1.5 s window reset with a fresh cushion.  Diagnostics
  (`wptr`, queue/drift frames, resets, inserted/dropped frames, callback
  quantum/drift) are exposed without hardware, and the mixer keeps the legacy
  gap/queue path for pipes and stdout.
- `2026-12-12` native `wd-record` WSPRDaemon path: minute/PPS sync state
  machine, 500 Hz I/Q notch, pretrigger, resync/short-file rotation, `-E`,
  `-q`, `-Y`, shared-memory diagnostics and parser/state-machine/notch tests.
  Ordinary (non-`-W`) recording remains delegated to `pcmrecord`.
- `2026-12-12` `wd-record` arrival-order diagnostics: `AudioStream` gained a
  header-only raw-packet observation queue (`take_raw_packets`) so `wd_check()`
  sees sequence/timestamp/queue errors before resequencing, matching C's
  `input_loop()`; added the per-second `check_stream_skew()` status-clock log
  and the missing `Start timesnap` / linear non-AGC `gain` xattrs.
- `2026-12-11` removed the vendored `serverrs`/sdroxide stack: native
  serverrs drivers, raw-IQ decoders and SQLite persistence are gone. Hardware
  is now librtlsdr, SoapySDR, rtl_tcp, IQ files and the synthetic generator.
- `2026-12-11` fresh convergence audit fixes: C `GPS_TIME` epoch convention
  (status/pcmrecord/powers/metadump), pcmrecord/monitor signal finalization,
  pcmrecord `--stdout`/`--exec` WAV streams and `--raw` S16BE byte order,
  duplicate-RTP dropping, opusd status republishing, control command parity,
  daemon control-socket multicast isolation, non-blocking output sockets,
  narrowband spectrum FFT size, FM/WFM squelch-tail offset handling, PL
  phase-jump mute, linear AGC/PLL live-update semantics, `kaiser-beta = 0`,
  Kaiser endpoints, Opus status/SDP sample rate, C pcmrecord/opusd command
  lines, mu-law/A-law WAV retention, `.local` status target naming,
  per-section dns/prio, in-place Opus updates, and bounded daemon shutdown.
- `b6d0f3b` threaded front end, FFT workers, channel demods.
- `151de32` DSP/config/status alignment with C.
- `5955e3b` RF gain commands, WFM squelch/stereo, C multicast hash.
- `28f2deb` RTCP, spectrum TLVs, MTU-sized RTP.
- `8579867` SAP, SCHED_FIFO, RTP queueing.
- `14650bd` CPU affinity.
- `17d11a9` spectrum BIN_DATA linear power.
- `5d50af5` status completeness + RTP receiver accounting.
- `f4192e7` narrowband/windowed spectrum.
- `cd07d43` goodchoice/lcm + history averaging.
- `f064640` ring-gap blocks + sweep NCO chirp.
- `b048ba9` front-end stream buffering, sig-gen absolute RF gain/atten,
  startup gain/atten/bias application.
- `ba5dcef` direct sampling forwarded to native front ends.
- `b8ac25d` RDS group sync/correction + pilot-cubed feed.
- `a4613d6` config/modes/status defaults and TLVs.
- `8a6516b` tool status/payload handling.
- `8206b3a` AFSK NRZI, GPS+18 s, channel/front-end commands.
- `7c76bfa` status fields, presets, maxdelay/filter2, RDS/WFM details.
- `30c3682` RDS EON/language/character tables.
- `02d72d4` powers spectrum CSV, RTP gap padding, packetd SSRC/rate.
- `294fe04` Soapy/native front-end parity, IF-power scaling.
- `ad45594` direct sampling/offset tuning at startup.
- `046523a` linear AGC, FM PLL, spectrum window/scale parity.
- `d81c92b` zero-frequency mute + pcmcat byte order.
- `5f603bc` spectrum negative-shift/averaging parity.
- `75965f8` metadump polling, powers SSM, WAV auxi.
- `df8d2a6` RDS EON variants and ODA registry.
- `449a0bb` template sample-rate fallback + mono squelch silence.
- `8fe9273` pcmrecord sessions/segmentation, metadump packet time, multicast isolation.
- `10e592c` RDS AF Method B, LF/MF tables, ODA routing.
- `c3e81c1` Soapy rate/gain, scale_AD, driver gain tables.
- `c910376` WFM tuned frequency -> RDS AF classification.
- `5a7389a` Ogg Opus recording.
- `6ba3e87` A-law/RTCP/status/channel lifecycle parity.
- `0860416` Opus encoder settings + DTX clock.
- `5a60093` RDS region-2 AF and RT+ ODA.
- `3e8d53b` frequency-less sections and dynamic defaults.
- `1a609a9` RTP epoch from job number + static startup LO.
- `b686863` colon config separators.
- `1639836` real-input filter bin selection.
- `f9c84e8` RDS RT+ slicing + basic TMC.
- `f00ef83` pcmrecord default Ogg/exact raw/exec substitutions.
- `de47b64` spectrum base/step commands.
- `343c84d` status/RTP/RTCP wire parity.
- `e1f455b` remaining front-end attenuation controls.
- `2caad60` Opus reset after silence.
- `210a41b` config/global/preset completeness + beam weights.
- `5cb8816` global TOS on sockets.
- `2ecd2c5` control filter2/sweep/ISB options.
- `df7875c` HDLC/AFSK/decoder/packetd parity.
- `0f2f529` filter2 Kaiser beta.
- `46d6ff4` control maxdelay/update options.
- `c0e2894` RDS TMC events/locations/system info.
- `c62d4c6` foreground decode persistence + AFSK bandpass.
- `87a9fc7` packetd RTCP/SAP, float WAV, metadump formatting.
- `42dbaea` control port/polls/stream edge fixes.
- `3324e89` monitor raw payload encoding.
- `6e885ab` adaptive AFSK clock recovery + analytic filter.
- `481efe9` squelch-tail cadence + staggered all-channel polls.
- `cef5346` dns=no destination/status resolution.
- `c411f28` radiod Avahi/DNS-SD advertisements.
- `7c80863` packetd RTCP RR/BYE + Avahi.
- `745ba0d` nonblocking packetd/sub-12k decoders.
- `b042be1` monitor/pcmcat output + control selection.
- `ad19e03` live cfg, Opus rebuilds, RDS status TLVs.
- `f2292e1` wideband spectrum output channels.
- `ee2780b` front-end read retry + status interval.
- `e226d06` opus tool defaults, pcmcat latch, pipe mixing.
- `8efa0b8` multicast TTL, status ports, dynamic groups.
- `cec7bdc` Ogg gap padding + unicast polls.
- `8b486be` real WFM mono, PT sync, in-place commands, ISB.
- `6be79ee` channel generation IDs.
- `bb20fc7` deterministic packetd join retry.
- `4c4cb66` global payload map, decoder reset, TTL sockets.
- `babfb9e` multicast status socket device binding fix.

## 2026-12-12 — fresh non-driver audit

Read-only audits covered demods/DSP/RDS, daemon/pipeline/control, tools/CLI and
non-driver front ends.  Actionable fixes landed for sig_gen levels, beam
rates/real classification, monitor playout/soft clip, Ogg retune serials,
rotator TCP, aprsfeed `-u`, runtime channel/FILTER2 commands, NaN rejection,
ring-gap padding, spectrum poll destinations, Opus `OUTPUT_SAMPLES`, preset
TTL/update, FIRST_LO, dynamic-channel defaults, RTP re-priming and 71.25 kHz
RDS2.  Remaining findings are tracked in HANDOFF.

## Open items

1. RDS: EON/ODA/AF/RT+/TMC subsets, RDS2-style UCS-2 text, ISO 14819-6
   location decryption (`tmc-key = ENCID:KEY`) and optional 66.5/71.25/76 kHz
   RDS2 carriers (`rds2 = yes`) are in.  Upper streams decode group type C
   containers (legacy tunnelling, ODA channel payloads and channel-to-AID
   assignments); RFT files are reassembled generically (variant-0 length,
   segment addresses, toggle, CRC, bounded memory/timeout) and ODA channels
   keep bounded opaque payload histories.  Application-specific type C ODA
   semantics remain with callers.  A standalone `rdsd` remains.
2. Config/modes: per-channel beam weights and GlobalConfig are parsed.  The
   main complex->complex filter now applies the per-channel weights exactly
   as C `filter.c` does (including the DC/Nyquist special bins); real-input or
   real-output filters ignore them.  `hardware = beam-live` remains a separate
   live two-front-end combiner using the front-end
   `a-amp`/`a-phase`/`b-amp`/`b-phase` weights.  `advertise`/`dns`/
   `static` are wired to the Avahi helper, with static mode requiring write
   access to /etc/avahi.
3. Tools: powers/monitor/pcmrecord/pcmcat/packetd/metadump/opusd/opussend
   now cover the main C flows, including RTCP/SAP/Avahi, TTL defaults, pipe
   mixing, exact payloads and deterministic control selection. Remaining:
   F16 WAV uses C's nonstandard format, locale grouping is approximate.
   Monitor's PortAudio path now has one output ring per session like C: the
   callback sums every active session at a global `Output_time`, and a
   timestamp/marker/queue reset only abandons that session's own queued
   frames.  Per-session `wptr`/`qlen`, playout cushion, 1.5 s bounds and
   callback-clock accounting are preserved.
4. Front-end backends: native librtlsdr, libhackrf, libairspy, libairspyhf,
   libbladeRF and libhydrasdr paths exist; SDRplay/RX-888/ELAD still use
   SoapySDR.
   SoapySDR gain/attenuation now depends on the vendor module, and
   `if_power_max` has no C TLV.
5. Packetd now follows per-SSRC sessions, status-driven input joins/rate
   changes, RTCP SR/RR/SDES/BYE, SAP and Avahi; only unicast RTCP feedback
   needs a source-port model upstream does not provide.
6. Receiver: bounded RTP gap padding is in monitor/pcmrecord/pcmcat/packetd;
   full reorder/resequence queues are not.  AFSK now uses Gardner-style clock
   recovery and a 900-2500 Hz analytic filter.
7. Spectrum wideband now handles negative-shift inversion, mirror blanking,
   averaging clamps and full-span groups; wideband history now uses a true
   front-end raw-sample ring and only reconstructs from overlap-save blocks
   when the ring has lapped the requested window.
8. Real-input filter bin selection, RTP epoch, static startup LO, C control
   port 5006, fresh poll responses, raw tool payloads, squelch-tail/poll
   cadence, DNS gating, Avahi, TTL-0 loopback and IGMP output joins now match C.
   Metadata status copies use radiod's dedicated metadata socket/interface;
   channel:5006 status uses the channel data socket.
9. Convergence audit found no remaining P0/P1 issues.  Residual P2s:
   per-sender receiver payload maps, full RDS databases/rdsd, two-device live
   beam coherence, SDRplay/Airspy HF+ gain, F16 WAV, approximate locale formatting,
   per-session clock-drift tracking in monitor, full in-place command
   updates, extra status beacon copies, per-tool TOS defaults, and P2/P3
   tool CLI details (monitor option names, pcmrecord short-option meanings,
   opusd option subset).
10. Tests: 538 lib tests (1 hardware probe ignored) plus all bin/integration targets pass.

## Post-serverrs convergence audit (2026-12-12)

A fresh four-way audit against C `d6fde79d` found two P1s and several P2s.
Fixed in this pass:

- **AudioStream** now keeps RTP sequence/timestamp and Opus decoder state per
  SSRC; multi-channel groups no longer reset loss accounting or share a
  decoder.  `pcmrecord` finalizes the old segment when an SSRC changes source,
  payload type, rate, channels or encoding.
- **WFM stereo**: the internal pilot/L-R/RDS filters no longer inherit the
  downconverter's `bin_shift` sentinel phase, which had rotated L-R by +j and
  collapsed stereo to mono.
- Front ends: Soapy bias tee and `bias-t`, converter offsets, C per-stage gain
  keys, `.local` destination resolution, RTL-SDR serial selection, R820 true
  frequency, overrange counting, AGC/gain seeds, C per-driver IF edges based
  on the actual rate, RX888/Fobos gaincal defaults, Funcube AGC default,
  Funcube Soapy module name, Soapy hardware-key descriptions, and all-hardware
  `args`/`driver` harvesting.
- Daemon: radiod output/status/SAP wire TTL is 0/1 while the configured TTL is
  reported, retune decisions include SHIFT/filter-edge/preset changes, PRESET,
  FILTER2 and OUTPUT_DATA_DEST_SOCKET apply in place where C does, status
  interval survives rebuilds, front-end status arming matches C, RTCP starts
  immediately with a short hostname, and multicast receivers disable
  `IP_MULTICAST_ALL` (IPv4 and IPv6).
- Tools: per-SSRC receiver state; pcmrecord finalizes replaced sessions,
  swaps S16BE for `--stdout/--exec --raw`, pads WAV/Raw through marker gaps,
  writes core `user.*` xattrs and honors `--flush` for Ogg files; packetd
  recovers from backward timestamp restarts; opusd keys sessions by SSRC+IP
  and suppresses DTX frames; aprsfeed builds the C `qAO,USER` path, applies
  C's filters, computes the APRS-IS passcode and accepts C `-h/-u/-p/-f`;
  pcmcat uses C's payload-type byte-swap rule; metadump prints Opus bandwidth
  in Hz; spectrum byte bins use `lrint` (ties-to-even).

Remaining accepted gaps:

1. RDS: core groups, AF/EON/RT+/TMC framing, RDS2-style UCS-2 text, external
   ISO 14819-2/3 CSV event/location tables (`tmc-events`, `tmc-locations`),
   ISO 14819-6 location decryption (`tmc-key`) and optional RDS2 carriers at
   66.5/76 kHz (`rds2 = yes`) are present.  A standalone `rdsd` and full
   provider key-table management remain.
2. Two-file `hardware = beam` and live two-front-end `hardware = beam-live`
   combining, configurable coherent spur notches and a true raw-A/D sample
   ring are in.  Both beam paths support fixed signed `a-delay`/`b-delay`
   sample alignment and an optional `coherence = auto` B-to-A tracker with a
   configurable smoothing time, silence/low-correlation bypass and a status
   coherence metric.  The live combiner still requires equal actual rates and
   frequencies and a shared reference clock; without one it can remove a
   deterministic delay and slowly varying observable phase/amplitude error,
   but cannot create physical coherence or stop independent clock drift.
   Wideband history reads the ring; overlap-save
   reconstruction remains as a fallback after a ring lapse.
3. Native HackRF (`libhackrf`), Airspy (`libairspy`, INT16 IQ), Airspy HF+
   (`libairspyhf`), BladeRF (`libbladeRF`) and HydraSDR (`libhydrasdr`) are
   wired ahead of Soapy with C gain-stage/AGC/bias/converter semantics.
   SDRplay/RX-888/ELAD/etc. still use Soapy vendor modules and do not have
   native software AGC or `isreal`/bits overrides.
4. RTP reordering is now bounded per SSRC (80 ms hold, 64-packet window);
   the remaining receiver gap is stream-specific behaviour that C's monitor
   derives from its PortAudio clock.
5. pcmrecord splits WAV/Raw at segment budgets, writes C's extended S16
   `fmt`/`fact` chunks, uses C's EOS silence packet, restarts the Ogg logical
   stream on retune and falls back to /dev/null after filename failures.
   Remaining Ogg difference is exact comment tag text/numbering.
6. monitor accepts the C option names for rate/channels/device/playout/gain/
   config and blocksize, supports `-P` named-pipe output and `--source` SSM
   filtering, and now uses a runtime `dlopen` PortAudio output whose callback
   is the clock (bounded S16 ring, silence on underrun, drop-oldest overrun).
   `-L` lists devices, `-R` selects by index/name or the default, and
   stdout/exec/named-pipe/WAV remain available; PortAudio failure falls back
   to `aplay` and then WAV.  Each session now tracks C's `wptr` against the
   callback clock (`Output_time` plus the elapsed part of the current
   callback), with timestamp-jump silence/trim, marker/restart cushion
   resets, and C's 0..1.5 s queue bounds; per-session queue/drift/reset and
   inserted/dropped frames are exposed for non-hardware tests.  Remaining
   difference is architectural: C gives every session its own ring, while
   this port mixes into one S16 ring, so a reset cannot remove that session's
   already-mixed frames.  control/powers/
   metadump P3 CLI details remain.  C-style rotator `aprs` is now available as
   `aprs-rotator`; the original `aprs` binary keeps the AFSK decoder role.
7. `cwd` is ported.  `wd-record` now has a native WSPRDaemon path
   (`src/wd.rs` + `src/bin/wd_record.rs`): the `-W` startup/armed/active/
   resync/done state machine, minute-:00 starts, `--sync-ssrc`,
   `--sync-frequency`, `--sync-record`, PPS `--sync-pretrigger`, 500 Hz I/Q
   notch, `-E`/`-q`/`-Y`, and the C `/pcmrecord.bpsk-<pid>` diagnostic block.
   Non-WD recording still delegates to `pcmrecord`.  WD `--raw` keeps C's WAV
   header, xattrs cover timing/drift/`Start timesnap`/linear `gain`, sequence
   and timestamp diagnostics run on raw socket arrival order (before
   resequencing), `/proc/net/udp` queue depths feed diagnostics, sessions use
   C's `{SSRC, PT, sender}` identity, queue maxima reset per file, and the
   per-second stream-skew log follows C.  Status beacons are also drained and
   applied to existing sessions during status-only periods, so the skew clock
   keeps advancing when no audio packets arrive.  Obsolete `setfilt`,
   `set_xcvr`, `show-pkt`, `show-sig` are not ported.  `pcmspawn`,
   `jt-decoded`, `rdsd` and `stereod` have functional replacements.

