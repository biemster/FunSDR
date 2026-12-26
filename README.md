# FunSDR

**LoRa-style + LTE on a $3 ESP32-S3 — no modem chip, no ESP-IDF.**

FunSDR turns the ESP32-S3's Wi-Fi radio into a software-defined radio (raw I/Q
capture and transmit) and runs two air interfaces on it:

- **LoRa-style chirp packets** (send + receive) — PHY ported from
  [LORA32 "INFO19"](https://github.com/lozaning/LORA32), an experimental
  SF7 CSS-chirp serial modem, running at FunSDR's 4 MHz critical rate
  (see [Rate conversion](#rate-conversion)). Custom framing; *not*
  Semtech-LoRa interoperable, not LoRaWAN.
- **LTE downlink cell scanning** (receive) — PSS/SSS cell search ported from
  [NoModem](https://github.com/jonathanmuller/NoModem)'s `cell_scan` app, on
  top of its IDF-less-able `esp_sdr` radio component. PHY-level TX bursts are
  provided as an experimental hook; a full UE stack (attach, SoftSIM, turbo
  decoding) is out of scope — see [Limits](#limits).

Everything is built on [ESP32fun](https://github.com/ot0tot/ESP32fun): direct
register access, ROM bootloader, **no ESP-IDF, no FreeRTOS, no Arduino**. The
whole firmware is one project directory with **one Makefile**.

```
antenna → LNA/mixer → filter → ADC ──→ Wi-Fi modem (ignored)
                              │
                              └──→ "dump engine" ──→ SRAM bank ──→ CPU → demod
computed I/Q ──→ radio DAC ──→ mixer → antenna            (the SDR path)
```

## Quick start

Requirements: Linux/macOS/Windows host with Python 3.12+, GNU make (optional —
the raw Python build works without it), an ESP32-S3 board (LilyGO T-Dongle S3,
DevKitC-1, …), and the ESP32fun checkout as a sibling directory:

```
workspace/
├── ESP32fun/     <- git clone https://github.com/ot0tot/ESP32fun
└── FunSDR/       <- this project
```

```sh
cd FunSDR
make setup                      # one-time: pinned xtensa GCC into ESP32fun/.tools
make build                      # -> build/esp32s3/ images
make flash PORT=/dev/ttyACM0    # or COM5 on Windows
make monitor PORT=/dev/ttyACM0
```

Without GNU make, the equivalent of `make build` is:

```sh
python3 ../ESP32fun/tools/esp32fun.py build --chip esp32s3 --project . \
    -DFUN_CONSOLE_USB=1 -DSDR_BANK_ADDR=0x3fcd0000
```

Open the console (115200 baud on a UART bridge, or the S3's native USB with
`FUN_CONSOLE_USB=1`, the default here) and type `help`.

## Console commands

```
freq <mhz>            set LO frequency (700..2600 MHz)
xtal <ppb>            crystal correction, ppb (-200..200)
lpf <code|-1>         RX analog LPF code (0 widest..63 narrowest, -1 auto)
lora info             show PHY parameters
lora tx <text>        encode + transmit a LoRa-style burst (prefix-only for now)
lora rx               stream-decode ~3 s and report
lora monitor          continuous decode until 'q'
lte scan <m1> [m2] [step_khz]   scan LTE downlink (PSS/SSS)
lte cells             list last scan results
stats / sdr stats     radio counters
reboot                reset the chip
```

Examples:

```
fun> phyinit 2437
phy up: 2437 MHz, gain 65, RFPLL LOCKED — 'capture [n] [gain]' snapshots
fun> lora tx hi
TX 2 bytes @ 2437 MHz: full frame 2xxx samples = 2xxxx words @40 MS/s exceeds the 16380-word burst; emitted prefix 1568 samples -> 15680 words (392 us): preamble+sync+downchirp
fun> lte scan 2110 2170 1000
scanning 2110..2170 MHz step 1000 kHz (downlink only)...
scan done: 1 cell(s)
fun> lte cells
 2140 MHz  PCI  37  pss+ sss+  snr 9.6 dB  off 120 Hz
```

## How it works (the SDR capability)

The S3's Wi-Fi radio contains a factory-test **dump engine** that copies raw
baseband I/Q samples from the receiver ADC into an SRAM bank — documented by
ESPARGOS [esp-sdr](https://github.com/ESPARGOS/esp-sdr) in
`docs/how-it-works.md`. FunSDR's `sdr_*` layer (ported from NoModem's
`esp_sdr` component) drives it with plain register writes:

| Piece | ESP32-S3 address / mechanism |
|---|---|
| Capture bank | `0x3fcd0000` (outside ESP32fun's DRAM/stack windows) |
| SRAM owner register | `0x600c101c` |
| Dump control | `0x60033d5c` (count, clock divider, trigger, done) |
| Lane select (I/Q) | `0x60033d90` |
| Sample word | bits 9..0 = I, 19..10 = Q (10-bit signed), 27..20 = gain index |

Frequency tuning goes through the chip-i2c bridge to the RF PLL registers
(blocks `0x62`/`0x63`, LO divider selector `0x65`), using the **ESP32-S3 ROM's
PHY function library** (`rom_chip_i2c_readReg` @ `0x40005cd0`, pbus power
control, RX/TX clocks, …) at the fixed addresses Espressif's own ROM linker
fragment publishes — see `sdr_rom.h`. No SDK involved: the functions are
called through typed pointers at literal addresses, the ESP32fun way.

TX plays computed I/Q samples into the radio's DAC. The verified path is
`sdr_phy_tx.c`: a Bank-1 session at the DAC's real 40 MS/s rate (zsdr
measured — there is no 16 MS/s DAC rate), riding the `phyinit` LO with the
RFPLL locked. The legacy `sdr_tx.c` session (NoModem port, Bank 2) stays
gated off by default. LoRa bursts and LTE test preambles need no radio
chip.

## Rate conversion

The dump engine runs at 16/40/80 MS/s; the air-interface DSPs want much
slower rates. FunSDR's `rateconv.c` bridges them with integer factors: RX and
LTE ride the 16 MS/s capture clock (the rate INFO19's hardware-validated
modem ring ran at), LoRa TX goes up to the DAC's real 40 MS/s (there is no
16 MS/s DAC rate — zsdr measured):

```
LoRa RX:  ring @16 MS/s ──÷4 boxcar──▶ 4 MS/s ──▶ lora_rx (128 samp/symbol)
LoRa TX:  lora_encode @4 MS/s ──×10 zero-stuff + 64-tap FIR──▶ 40 MS/s DAC words (Bank 1)
LTE:      snapshot @16 MS/s (1.0 ms) ──×3/25 resampler──▶ 1.92 MS/s ──▶ PSS/SSS
```

- **LoRa band = 4 MHz** (`bw_khz = 4000`): symbol time 32 µs, 128 samples per
  chirp symbol at the 4 MS/s critical rate. The lora DSP is rate-independent
  (the chirp table is 128 chips per symbol at *any* Fs), so TX and RX stay
  self-consistent at this rate. The ÷4 boxcar is INFO19's own decimation
  stage (`modem_decoder_native`); its 8-phase NCO mix is omitted because
  FunSDR tunes zero-IF via `sdr_tune()`/fast-lock.
- **Burst budget:** the DAC runs at 40 MS/s (no 16 MS/s rate exists — trigger
  bit 15 = 80 MS/s, clear = 40; zsdr measured), so a 16380-word burst is
  409.5 µs ≈ 12.8 chirp symbols — less than any full INFO19 frame (≥ 26.25
  symbols = 3360 baseband samples = 33600 words at ×10). One pass emits the
  largest clean prefix that fits (preamble + sync + downchirp = 1568 samples
  → 15680 words, 392 µs at pre=8); full-packet TX needs staged multi-bank
  fire (future work — architecture.md §12b).
- **LTE** keeps NoModem's exact-integer 1.92 MS/s grid (128-sample OFDM
  symbols, 9-sample CP) via a 3-phase ×3/25 rational resampler that reads the
  capture bank in place — no full-rate staging buffer.
- **Anti-alias honesty:** the S3's analog LPF only reaches ~13 MHz
  (LORA32 calibration), so it cannot isolate the LoRa band; the ÷4 boxcar's
  first null sits at 4 MHz and the chirp's ~21 dB processing gain covers the
  rest. On real hardware, narrow the RX LPF (`lpf 63`) in quiet bands and
  verify the TX image leak (≥ ~25 dB down, outside the band) on a spectrum
  analyzer. The ×10 TX interpolation runs on the DAC's real 40 MS/s rate
  (zsdr measured: bit 15 = 80 MS/s, clear = 40; bit 16 is inert on the DAC
  side — the old "16 MS/s" premise is resolved); the near-image case is
  unchanged from the ×4 design it replaces (same normalized cutoff), the far
  images move out to 34–38 MHz where the FIR has more room. Verify the leak
  (≥ ~25 dB down) on a spectrum analyzer.

## Project layout

One flat directory — ESP32fun compiles the top-level sources of a project, so
modules are file prefixes, not subdirectories:

| Prefix | Module | Ported from |
|---|---|---|
| `sdr_*` | radio: bring-up, tuning, dump-engine capture, TX DAC | NoModem `components/esp_sdr` (AGPL-3.0), ESPARGOS esp-sdr (GPL-3.0) |
| `lora_*`, `modem_*`, `css_symbol.h` | LoRa-style PHY DSP + xtensa kernels | LORA32 INFO19 (GPL-3.0) |
| `lte_*` | LTE downlink PSS/SSS scanner | NoModem `apps/cell_scan` + `components/lte_phy` (AGPL-3.0) |
| `main.c` | console shell, mode dispatch, shared sample pool | — |
| `funsdr.h`, `sdr.h`, `lora_modem.h`, `lte_scan.h` | interfaces | — |
| `sdr_rom.h` | ESP32-S3 ROM PHY function table (addresses from ESP-IDF v5.3.1 `esp32s3.rom.ld`) | facts only |

`PLAN.md` holds the full design plan, source→target mapping and porting rules.

## Memory budget and the one-line SDK patch

ESP32fun's stock `esp32s3` profile reserves **20 KB DRAM** (`.data`+`.bss`,
`0x3FCE2700`..`0x3FCE7700`) + 8 KB stack and 40 KB IRAM. FunSDR's static
buffers (~13 KB: LoRa DSP/rings/tables ~5 KB, LTE scan capture ~4.6 KB,
console state, strings) plus the shared sample pool need more than the stock
20 KB, so **FunSDR expects this one-line-class patch to the ESP32fun
checkout** (already applied in this workspace):

```jsonc
// ESP32fun/esp32fun/targets/profiles.json, "esp32s3" entry:
"dram_length": 57344,        // was 20480  → DRAM 0x3FCE2700..0x3FCF0700
"stack": 1070532352          // was 0x3FCE7700 → stack 0x3FCF0700..0x3FCF2700
```

Why this is safe: the ESP32-S3 carries 512 KB of SRAM
(`0x3FC80000..0x3FD00000`); NoModem (hardware-verified) reserves
`0x3fcb0000..0x3fce0000` as ordinary RAM for its dump banks, and ESP32fun
itself already treats `0x3FCE2700`+ as plain RAM. The patch grows DRAM to
56 KB and slides the 8 KB stack window up to `0x3FCF0700..0x3FCF2700`, so
the `.data`+`.bss`+stack tile (`0x3FCE2700..0x3FCF2700`, 64 KB) stays clear
of the dump banks and ends ~55 KB below the `0x3FD00000` SRAM ceiling. The
64 KB capture bank (`0x3fcd0000`) and the TX DAC banks (`0x3fcb0000/
0x3fcc0000`, NoModem layout) stay **outside** every linker window — they are
addressed by fixed pointer, never by the allocator.

With the patched profile, `FUNSDR_POOL_SAMPLES` defaults to 4096 (16 KB pool,
enough for ~40-symbol bursts ≈ 30-byte LoRa payloads). **Unpatched fallback:**
set `FUNSDR_POOL_SAMPLES=1024` in `main.c` (or `-DFUNSDR_POOL_SAMPLES=1024`)
to fit the stock 20 KB profile — short payloads only.

IRAM note: all code links into the 40 KB IRAM window. If a future build
overflows it, the same `profiles.json` (`iram_length`) is the tuning point —
verify the extended region against the ESP32-S3 memory map on real hardware
first; this workspace could not.

## Hardware validation checklist

This project was assembled **without a cross-compiler or target hardware** in
its development workspace; the code is statically consistent but unproven on
air. Before trusting it on a bench:

1. `make build` with the pinned toolchain; fix any `-Werror` findings.
2. Flash; confirm the console banner and `sdr stats` (rx ready).
3. `freq 2437` + a second board running `lora monitor`; verify chirp bursts on
   a spectrum analyzer around 2.437 GHz (check LO accuracy with `xtal <ppb>`).
4. Verify dump-engine capture: `lora rx` should report noise-floor decodes
   only when idle, real packets when a neighbor transmits.
5. **RF PLL tuning for arbitrary LTE frequencies is best-effort** (marked
   `TODO(hardware-validation)` in `sdr_tune.c`): verify with `lte scan` against
   a known cell, or a signal generator, before relying on band scans.
6. TX power/EVM measurements before any repeated transmission.

## Legal

- **Receiving** LTE broadcast (what `lte scan` does) is allowed in most
  countries. **Transmitting** on licensed cellular frequencies (LTE uplink,
  or any strong TX experiment) requires a lab setup / operator permission —
  NoModem's README makes the same point, and FunSDR inherits it. LoRa-style
  TX at 2.4 GHz should stay within your local ISM band rules.
- **License: AGPL-3.0-or-later** (see `LICENSE`). FunSDR incorporates code
  from NoModem (AGPL-3.0), LORA32 (GPL-3.0) and ESPARGOS esp-sdr (GPL-3.0);
  it builds on ESP32fun (MIT). Derived-work obligations apply; keep notices.

## Limits

- INFO19 PHY is an experimental prototype: custom framing, SF7/1.25 MHz, no
  Semtech interoperability, no LoRaWAN, known upstream quirks (USB disconnect
  errors, intermittent delivery) inherited as-is.
- LTE support is **downlink scan only** at PHY level (PSS/SSS). No PBCH/SIB1
  decode, no random access, no attach, no SoftSIM, no user IP — that is the
  full NoModem/srsRAN stack, far beyond a single firmware port.
- The SDR TX path is provided for bursts/preambles; it is not a certified
  transmitter. Measure before you amplify.
- ESP32-S3 only (the dump-engine path is characterized for S3 in the
  references); other chips need their own register tables.