# Porting map: C → Rust

The reference C tree is the upstream `ka9q-radio` sources.  This document
tracks where each subsystem lives in the Rust port and what remains.

## Core daemon

| C file(s) | Rust module | Notes |
|-----------|-------------|-------|
| `main.c` | `src/bin/radiod.rs`, `src/radiod.rs` | Argument parsing, signal handling, daemon loop |
| `radio.c` | `src/channel.rs`, `src/radiod.rs` | Channel creation, tuning, command/status plumbing |
| `modes.c`, `defaults.h`, `share/presets.conf` | `src/modes.rs`, `data/presets.conf` | Preset tables, defaults, sample-rate rounding |
| `filter.c`, `filter.h` | `src/dsp/filter.rs` | Shared forward FFT and per-channel bin-select/IFFT |
| `fft-gen.c` | `src/bin/fft_gen.rs` | Plans/benchmarks filter FFT sizes |
| `window.c` | `src/dsp/window.rs` | All window functions, Kaiser I0 |
| `nco.h`, `sincospi*.c` | `src/dsp/nco.rs` | 64-bit phase accumulator, mixdown/chirp |
| `pll.c` | `src/dsp/pll.rs` | Second-order loop with limits |
| `iir.c` | `src/dsp/iir.rs` | Lowpass, notch, DC block, Goertzel |
| `n0.c` | `src/dsp/noise.rs` | 10th-percentile noise estimator |
| `linear.c` | `src/demod/linear.rs` | AM/DSB/SSB/CW/IQ, AGC, PLL, squelch |
| `fm.c` | `src/demod/fm.rs` | NBFM/PM, threshold extension, CTCSS |
| `wfm.c` | `src/demod/wfm.rs` | Pilot recovery, stereo matrix, de-emphasis |
| `rdsd.c` (decoder) | `src/demod/rds.rs` | 57 kHz BPSK, biphase, BCH sync, groups 0A/2A/4A |
| `spectrum.c` | `src/demod/spectrum.rs` | Windowed FFT averaging, byte bins |
| `radio_status.c` | `src/status.rs` | TLV encode/decode |
| `decode_status.c` | `src/status.rs` (`ChannelStatus::apply`) | Status consumer |
| `multicast.c` | `src/multicast.rs` | SO_REUSEADDR/PORT, TTL, TOS, SSM |
| `rtp.c`, `rtp.h` | `src/rtp.rs` | Payload table, headers, RTCP, μ-law/A-law, Opus rates |
| `audio.c` | `src/audio.rs`, `src/netaudio.rs` | PCM/Opus formatting, stream reception |
| `monitor.c`, `monitor-data.c` | `src/bin/monitor.rs`, `src/mixer.rs`, `src/portaudio.rs` | Concurrent per-group receivers, RTP mixing keyed by group+SSRC, per-session playout, runtime PortAudio callback clock |
| `opusd.c` | `src/bin/opusd.rs` | PCM → Opus transcoder |

## Front ends

| C driver | Rust |
|----------|------|
| `sig_gen.c` | `src/frontend/sig_gen.rs` (noise, carriers, FM/AM modulation) |
| IQ file (not upstream) | `src/frontend/file.rs` (WAV/raw) |
| `rtl_tcp` (not upstream) | `src/frontend/rtl_tcp.rs` |
| `rtlsdr.c` | `src/frontend/librtlsdr.rs` (runtime `dlopen`) |
| `hackrf.c` | `src/frontend/hackrf.rs` (runtime `libhackrf`; Soapy fallback) |
| `airspy.c` | `src/frontend/airspy.rs` (runtime `libairspy` INT16 IQ; Soapy fallback) |
| `airspyhf.c` | `src/frontend/airspyhf.rs` (runtime `libairspyhf` complex float; Soapy fallback) |
| `bladerf.c` | `src/frontend/bladerf.rs` (runtime `libbladeRF` synchronous SC16_Q11; Soapy fallback) |
| `hydrasdr.c` | `src/frontend/hydrasdr.rs` (runtime `libhydrasdr` INT16 IQ; Soapy fallback) |
| `soapy.c` | `src/frontend/soapy.rs` (runtime `dlopen`) |
| `fobos.c`, `lime.c`, `pluto.c`, `sdrplay.c`, `rx888.c`, `funcube.c`, `elad.c` | SoapySDR via `src/frontend/soapy.rs` (runtime `dlopen`); use `hardware = soapy` or one of the driver names |
| two-input beam (C `filter.c` weights) | `src/dsp/filter.rs` per-channel complex->complex weights; `src/frontend/beam.rs` (`hardware = beam`, two IQ/WAV files; `hardware = beam-live`, two live sources) |

## User programs

| C program | Rust | Status |
|-----------|------|--------|
| `control` | `src/bin/control.rs` | Tune, mode, filters, squelch, gain, encoding, interactive mode |
| `monitor` | `src/bin/monitor.rs` | PortAudio (runtime `dlopen`), WAV/stdout/`--exec`; device list/selection, playout/block size; all repeated/positional input groups are received concurrently and mixed, with per-group health; WAV records the first joined group (single latched SSRC) |
| `pcmrecord` | `src/bin/pcmrecord.rs` | WAV/Ogg Opus/stdout/exec; `--one-shot` internal one-file length limit |
| `pcmcat` | `src/bin/pcmcat.rs` | stdout/exec |
| `pcmsend` | `src/bin/pcmsend.rs` | WAV → RTP and C live mode (`-I/-R/-L/-p/-T`) through runtime PortAudio input or `arecord`/`parecord` |
| `opussend` | `src/bin/opussend.rs` | WAV → Opus RTP and C live mode (`-I/-R/-L/-p/-T/-B/-o/-x/-f`) through runtime PortAudio input or `arecord`/`parecord` |
| `metadump` | `src/bin/metadump.rs` | Raw and decoded status |
| `powers` | `src/bin/powers.rs` | CSV |
| `tune` | `src/bin/tune.rs` | One-shot C option set: gain/RF gain/atten, filter edges, mode, rate, channels, encoding, AGC, sweep, lifetime, destination/source.  C short options win: `-s` is SSRC and `-c` numeric is channels; use `--status`/`--radio` for the status group and `--channel` for a config section |
| `fft-gen` | `src/bin/fft_gen.rs` | Benchmarks and `fft.log` |
| band configs | `config/bands/*.conf`, `scripts/gen_band_configs.py` | 160 m through 70 cm, generated from one table |
| `ctcss` | `src/bin/ctcss.rs` | Tone generator/detector |
| `wait-for-lan` | `src/bin/wait_for_lan.rs` | Interface/multicast readiness |
| `aprs`, `aprsfeed`, `packetd` | `src/ax25.rs`, `src/afsk.rs`, corresponding bins | 1200 baud AFSK, HDLC, AX.25 and APRS position/status parsing |
| `aprs` (rotator) | `src/bin/aprs_rotator.rs` | AX.25 RTP position → az/el/range and rotctld `set_pos` |
| `cwd` | `src/bin/cwd.rs` | CW/Morse generator from a FIFO |
| `jt-decoded` | `src/bin/decoderd.rs` | Native FT8/FT4/FST4/Q65/JT65/JT9/WSPR/MSK144 decoding from PCM RTP |
| `wd-record` | `src/bin/wd_record.rs`, `src/wd.rs` | Native WSPRDaemon recorder: `-W` minute state machine, `--sync-ssrc`/`--sync-frequency` PPS start, `--sync-record`, `--sync-pretrigger`, 500 Hz I/Q notch, `-E`/`-q`/`-Y` and the C shared-memory sync diagnostics.  Non-WD recording reuses `pcmrecord`; `-x` is forwarded as a one-shot length limit (`pcmrecord --one-shot`) rather than segmentation |
| `rdsd`, `stereod` | — | RDS/stereo DSP exists inside `radiod`; standalone daemons are not needed for the native path |
| `pcmspawn` | covered by `pcmcat --exec` / `pcmrecord --exec` | Functional equivalent |

`pcmrecord --ogg` muxes the exact RTP Opus payloads into Ogg Opus
(`OpusHead`/`OpusTags`, 48 kHz granule positions, `.opus` names and
segmentation).  Non-Opus streams still use the decoded-WAV path, which keeps
the SDR Console `auxi` chunk.  As in C, Opus files publish a 312-sample
pre-skip and 48 kHz input rate.

## Wire compatibility

Everything on the wire is intentionally compatible:

* RTP payload types and encodings (`rtp.c` table reproduced in `rtp.rs`).
* RTCP SR/RR/SDES/BYE.
* TLV status/command packets, including zero-length integer compression,
  extended lengths, socket encoding (6/18 bytes), and optional `COMMAND_TAG`.
* Frequency/sampling values are exchanged as floating-point bit patterns in
  big-endian order, exactly like `encode_float`/`encode_double`.
* Opus always uses the 48 kHz virtual clock and PT 111.

## Known gaps / next steps

1. **Threaded channels.**  Implemented in `src/pipeline.rs`, mirroring
   `demod_thread`/`run_fft`: a front-end reader thread, `fft-threads`
   forward-FFT workers, a shared completed-input ring (`ring` slots, per-slot
   job numbers, condvar wakeups and drop accounting), and one worker thread
   per channel with its own command queue.  `radiod` itself only creates and
   reaps channels and handles front-end commands.  CPU affinity/priority
   (`sched.c` `affinity`/`prio`) is the remaining scheduling difference.
2. **Wideband spectrum algorithm.**  Implemented: `SPECT_DEMOD`/
   `SPECT2_DEMOD` read the shared front-end FFT directly (`SpectrumDemod::
   process_input`) and report a full-span bin vector.  TMC events/locations
   can be loaded from CSV with `tmc-events` / `tmc-locations` in a channel
   or preset section.  Encrypted TMC locations use ISO 14819-6 service keys
   from `tmc-key = ENCID:KEY`; `rds2 = yes` adds the 66.5, 71.25 and 76 kHz
   phase-locked RDS2 data-streams.  Upper streams are decoded as group type C
   (tunnelled legacy A/B groups plus group type C ODA containers), and
   `WfmDemod::rds_data_for`/`rds_carriers` expose each carrier independently.
   RFT pipes are reassembled from variant-0 length and variant-1 CRC metadata
   with bounded memory and timeout; group type C ODA channels accumulate
   opaque payloads per AID/channel.
3. **Vendor drivers.**  RTL-SDR uses `librtlsdr`; HackRF uses `libhackrf`;
   Airspy uses `libairspy` (INT16 IQ); Airspy HF+ uses `libairspyhf`;
   BladeRF uses `libbladeRF`; HydraSDR uses `libhydrasdr`.  ELAD, RX-888,
   Pluto, SDRplay, Lime, Fobos and Funcube use SoapySDR via `dlopen`.  The vendored
   `serverrs` native drivers have been removed.
   Coherent spur notches are applied in the shared input FFT; two-file beam
   combining and the live two-front-end `beam-live` source live in
   `src/frontend/beam.rs`.  C's `filter.c` per-channel frequency-domain
   weighting on one dual-real-channel stream is applied by the ordinary
   complex->complex filter in `src/dsp/filter.rs`; real-input/real-output
   filters ignore `beam`, as in C.  Both external beam paths support signed
   per-input sample delays and optional `coherence = auto` block-correlation
   tracking of the slow B-to-A complex gain, with the latest coherence in the
   status extensions.  The Rust live path applies the equivalent constant
   complex weights in the time domain and rejects unequal
   rates/frequencies instead of resampling.  A shared reference clock/LO is
   still required for true phase coherence.
4. **Aux decoders.**  APRS/AX.25 and Bell 202 AFSK are native (`ax25.rs`,
   `afsk.rs`, `packetd`, `aprs`, `aprsfeed`).  The WSJT family is native via
   `decoderd` and `mfsk-core`, and `radiod` can run a decoder on any channel
   with `decoder = ft8` (etc.).  There are no ADS-B/AIS/VDL2/HFDL/ISM/NAVTEX/
   SSTV/WEFAX workers and no SQLite decoder persistence; those came from the
   removed `serverrs` tree.
5. **FFTW wisdom parity.**  Implemented as a rustfft plan cache keyed by FFT
   size, with `prewarm()` and `prewarm_from_file()` reading `cfN` lines from a
   wisdom file.  `radiod` pre-warms the shared input and every channel output
   size at startup.
6. **WAV sample-rate conversion.**  `pcmsend --rate` now resamples with the
   shared `LinearResampler`, and `opussend` already resamples to 48 kHz.
7. **Decimation parity.**  `FilterInput` now uses the exact C geometry
   `M = L / (overlap - 1) + 1`, `N = L + M - 1` (no "round up to a nice FFT
   size"), so `N / L = overlap / (overlap - 1)` and each rounded output rate is
   an exact number of output bins.  `filter2` is implemented as the same
   secondary fast-convolution stage as `set_channel_filter()` in radio.c, and
   the WFM composite filter bank (L+R, pilot, L-R, RDS → 48 kHz) replaces the
   old boxcar decimator.
