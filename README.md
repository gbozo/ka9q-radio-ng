# ka9q-radio — Rust port

This is a Rust port of Phil Karn's [ka9q-radio](https://github.com/ka9q/ka9q-radio)
multichannel software-defined radio.  The wire protocols (RTP payload mappings,
RTCP, and the ka9q-radio TLV status/command protocol) are byte-compatible with
the C implementation, so Rust and C components can share a LAN.

The port currently builds one library (`ka9q_radio`) and the following
programs:

| Program | Purpose |
|---------|---------|
| `radiod` | Multichannel downconverter/demodulator daemon |
| `control` | Tune/configure channels, interactive and one-shot |
| `monitor` | Receive/play one or more audio RTP streams (PortAudio, WAV, stdout, or `--exec` player) |
| `pcmrecord` | Record PCM/Opus RTP to WAV, Ogg Opus, raw stdout, or a child process |
| `pcmcat` | Pipe an RTP PCM stream to stdout or a player |
| `pcmsend` | Send a WAV file as PCM over RTP |
| `opussend` | Send a WAV file as Opus over RTP |
| `opusd` | Transcode a PCM RTP stream to Opus RTP |
| `metadump` | Dump status beacons and TLVs |
| `powers` | Log power/SNR measurements as CSV |
| `tune` | One-shot frequency change |
| `fft-gen` | Plan/benchmark FFT sizes used by the filters |
| `sig_gen` | Standalone synthetic IQ generator |
| `cwd` | FIFO-driven CW/Morse generator |
| `ctcss` | CTCSS tone generator/detector and tone table |
| `packetd` | Decode 1200 baud AFSK AX.25 from PCM and re-multicast frames |
| `aprs` | Decode APRS from PCM and optionally feed APRS-IS |
| `aprs-rotator` | C-style AX.25 APRS az/el/range and rotctld control |
| `aprsfeed` | Forward AX.25/APRS RTP frames to APRS-IS |
| `wd-record` | Native WSPRDaemon recorder (`-W` minute/PPS sync, notch, diagnostics); non-WD modes use `pcmrecord` |
| `decoderd` | Native FT8/FT4/FST4/Q65/JT65/JT9/WSPR/MSK144 decoder |
| `wait-for-lan` | Block until an interface and multicast group are ready |

## Build

```bash
cargo build --release
cargo test
```

Builds go through [sccache](https://github.com/mozilla/sccache) when it is
installed: `.cargo/config.toml` points Cargo at
`scripts/sccache-wrapper.sh`, which falls back to plain `rustc` on machines
without sccache. Incremental compilation is disabled there because sccache
cannot cache incremental artifacts. Override the cache location with
`SCCACHE_DIR`, or point `RUSTC_WRAPPER` at a different wrapper if needed.

The vendored `serverrs` and its `sdroxide` dependencies are gone. The port
now depends only on ka9q-radio functionality plus `librtlsdr` and SoapySDR for
hardware; there are no raw-IQ ADS-B/AIS/VDL2/HFDL/ISM/NAVTEX/SSTV/WEFAX
workers and no SQLite decoder persistence.

The default features include Opus (`libopus` must be present).  A
dependency-free build is:

```bash
cargo build --release --no-default-features
```

The native RTL-SDR path is loaded at run time with `dlopen` (no build-time
library), and SoapySDR is also opened at run time.  HackRF (`hardware =
hackrf`) and Airspy (`hardware = airspy`) have native libhackrf/libairspy
paths with SoapySDR fallback.  Airspy HF+ uses a native libairspyhf path, BladeRF uses native libbladeRF and
HydraSDR uses native libhydrasdr.  ELAD, RX-888, Pluto, SDRplay, Lime, Fobos
and Funcube are supported through SoapySDR when `hardware = soapy`.
`hardware = beam` combines two coherent IQ files using the same complex
`a-amp`/`a-phase` and `b-amp`/`b-phase` weights as C.  `hardware = beam-live`
combines two live front ends instead, each configured in its own `[a]`/`[b]`
section.  Both inputs must report the same actual sample rate and frequency;
mismatches are rejected rather than resampled or silently mixed.  On an
ordinary complex source, a channel or preset with `beam = yes` also applies
C's per-channel `filter.c` weights in the downconverter; real-input and
real-output filters ignore them, as C does.  `spur =
14.074m,...` enables the input-FFT coherent spur notches.

```ini
[global]
hardware = beam-live
samprate = 2400000
frequency = 100m

[beam-live]
a-section = a
b-section = b
a-amp = 1.0
a-phase = 0
b-amp = 1.0
b-phase = 0

# Optional fixed sample alignment, applied before the weights.  Positive
# numbers delay that input (zeros at startup); negative numbers advance it by
# dropping samples at startup.  Integer samples, bounded to +/-16777216.
a-delay = 0
b-delay = 0

# Optional slow B-to-A phase/amplitude tracking.  `coherence = auto` measures
# block correlation and removes the estimated complex gain before the user
# weights; silence and blocks below `coherence-min` leave the correction
# unchanged.  `coherence-time` is the smoothing time constant in seconds.
coherence = auto
coherence-time = 0.5
coherence-min = 0.15

[a]
hardware = rtlsdr
serial = 00000001
gain = 20

[b]
hardware = rtlsdr
serial = 00000002
gain = 20
```

The latest block coherence (0..1) is available from `Source::coherence()`,
published in the front-end status extension `BEAM_COHERENCE`, and updated by
the reader once per read block.

True phase coherence needs the two devices to share a reference clock/local
oscillator.  Delays remove a deterministic sample offset between captures and
auto mode removes a slowly varying complex gain that is observable in the
data; neither can recover an unshared LO or stop independent clock drift.

`monitor` also opens `libportaudio.so.2` at run time, so no PortAudio
development package is needed to build.  `monitor -L` lists output devices,
`-R INDEX|NAME` selects one, and the default output device is used when `-R`
is absent.  If PortAudio or the requested device is unavailable, monitor
reports the error and falls back to `aplay`, then to a WAV file.  Repeat
`-d`/`-I` or pass several positional groups to receive and mix all of them;
each group has its own RTP/SSRC/source-filter state and a failing group is
reported without stopping the others.  `-o` still writes one WAV stream: it
records the first group that joined and latches one SSRC from it.

## Quick start (synthetic front end)

```bash
./target/release/radiod config/radiod.conf
./target/release/control -s 239.1.2.3 --list
./target/release/control -s 239.1.2.3 --tune 100.1m --preset usb
./target/release/monitor -d 239.1.2.6 --duration 5 -o usb.wav
```

The example config declares a synthetic 2.4 MHz front end on 100 MHz with an
FM channel, a 2.7 kHz-wide USB channel, a spectrum channel, an Opus channel,
and an inline FT8 decoder.

### Band configurations

`config/bands/` contains one ready-to-edit radiod configuration per amateur
band from **160 m through 70 cm**: 160, 80, 60, 40, 30, 20, 17, 15, 12, 10, 6,
4, 2, 1.25 m and 70 cm.  Each file has a wideband spectrum channel plus CW,
FT8, SSB, FM and WSPR sections where applicable.  The files default to
SoapySDR devices (`driver=rx888` for HF/70 cm, `driver=airspy` for VHF/UHF);
change `[soapy] device` to match your receiver.  See `config/bands/README.md`
for the band/centre/driver table.

## Architecture

```
sig_gen / librtlsdr / SoapySDR / rtl_tcp / IQ file
        │  blocking Source::read()          (radio input thread)
        ▼
FilterInput  ──► TimeBlock ──► forward FFT   (1..N `fft-threads`)
        │  completed-input ring (`ring` slots)
        ▼
SharedInput: jobnum + per-slot completion counter + condvar
        │  FrameCursor (one per channel)
        ├─► channel worker thread #1          (demod_thread)
        │     ├─ FilterOutput: bin shift + Kaiser response + IFFT
        │     ├─ optional filter2 secondary stage (1:1, sharper skirts)
        │     ├─ Demod: linear/AM/SSB/CW, NBFM, WFM stereo+RDS, spectrum
        │     └─ RTP packetiser (PCM, μ-law/A-law, float, Opus)
        ├─► channel worker thread #2 ...
        └─► status beacons (TLV) + command channel (multicast UDP)
```

The FFT filter bank follows Mark Borgerding's overlap-save multiband method
used by the C program: a single forward FFT per input block is shared, and each
channel selects an independent frequency slice and inverse-transforms it at its
own output rate.  This gives independent tuning, bandwidth, sample rate and
mode for every channel.  As in the C version, the block geometry is exactly
`M = L / (overlap - 1) + 1`, `N = L + M - 1`, so `N / L` is the rational
overlap ratio and every rounded output rate is an exact number of FFT bins —
that is the decimation mechanism of the filter bank.

`[global]` accepts the C tuning keys:

| Key | Default | Meaning |
|-----|---------|---------|
| `blocktime` | `0.02` | Block duration in seconds |
| `overlap` | `5` | Fast-convolution overlap factor (5 = 20%) |
| `ring` | `4` | Completed-input ring slots (2–16) |
| `fft-threads` | `1` | Independent forward-FFT worker threads (0 = inline) |

Channels preserve the C rate structure: the main output IFFT decimates to the
channel's `samprate`, `filter2` adds the optional 1:1 secondary filter used by
the narrow CW presets, and WFM runs its downconverter at the 256 kHz composite
rate before a four-filter bank (L+R, 19 kHz pilot, 38 kHz L-R, 57 kHz RDS)
decimates to 48 kHz audio.

### Configuration

The INI dialect is the same as iniparser, including `;`/`#` comments, quoted
values, `k`/`m`/`g` multipliers, and frequency shorthand (`14m074000`).
`radiod` reads `config.conf` plus an optional `config.conf.d/*.conf` tree.

Presets are loaded from `data/presets.conf` (the original `presets.conf`).
Set `mode-file = /path/to/presets.conf` in `[global]` to override.

### Status and control

Status packets start with byte 0 and commands with byte 1, followed by
big-endian TLVs.  Integers suppress leading zero bytes; strings/vectors use the
high-bit length extension.  `control` and `metadump` decode the same packet
format as the C tools.

## Hardware

| Front end | How it is opened |
|-----------|------------------|
| `sig_gen` / `demo` | Built in |
| IQ file (WAV/raw) | Built in |
| `rtl_tcp` | Built in TCP client |
| RTL-SDR | `dlopen("librtlsdr.so.0")` |
| Airspy, Airspy HF+, HackRF, BladeRF, HydraSDR | Native `libairspy`/`libairspyhf`/`libhackrf`/`libbladeRF`/`libhydrasdr` |
| ELAD, RX-888, PlutoSDR, SDRplay, LimeSDR, Fobos, Funcube | `dlopen("libSoapySDR.so")` |

Set `hardware = rtlsdr` or `hardware = soapy`; Soapy arguments can be given as
`device = driver=airspy,serial=...`.

## Differences / current limitations

* The front end, forward FFT and each channel run on their own threads, like
  the C version.
* FFT planning is dynamic (`rustfft`), so there is no FFTW wisdom file.  The
  `fft-gen` tool measures the same sizes and writes `fft.log`.
* Audio playback uses PortAudio when `libportaudio.so.2` is available at run
  time (`monitor -R`, `-L`, `-p`, `-b`), with `monitor --exec 'aplay ...'`,
  `-P`, stdout or a WAV file as explicit alternatives.  If PortAudio is
  missing, monitor falls back to `aplay` and then to WAV.
* Optional RTCP SR/SDES reports and SAP/SDP announcements are available with
  `[global] rtcp = yes` and `[global] sap = yes`.
* `[global] prio = N` opts into SCHED_FIFO priorities and
  `[global] affinity = yes` pins threads round-robin across online CPUs.
* Spectrum analysis implements both wideband and narrowband paths with the C
  `goodchoice`/lcm setup; wideband history comes from the front-end raw
  sample ring, with overlap-save reconstruction as a fallback after a lapse.
* RDS decoding is integrated in WFM but is not a full standalone `rdsd`
  behavioral match.  Ring-lap drops emit one zero block to preserve RTP
  timestamp continuity.

See [PORTING.md](PORTING.md) for a file-by-file map from the C sources.

## License

GPL-3.0-or-later, matching the original ka9q-radio.
