# FunSDR — Detailed Project Plan

**Goal:** ESP32-S3 firmware that uses the S3 Wi-Fi radio as a software-defined radio
(the "dump engine" + ROM PHY capability recently demonstrated by ESPARGOS esp-sdr,
LORA32 and NoModem) to **send and receive LoRa-style chirp packets and LTE signals**,
built **without ESP-IDF** as a single-Makefile project on the **ESP32fun** SDK.

---

## 1. Reference repositories (cloned into this workspace)

| Repo | What it is | License | Role in FunSDR |
|---|---|---|---|
| `ESP32fun-main` (ot0tot/ESP32fun) | IDF-less ESP32 toolchain: direct register access, ROM bootloader, Python/Make build, no FreeRTOS/Arduino | MIT | **The SDK.** Build system, startup, console, register access, flashing |
| `LORA32-main` (lozaning/LORA32) | "INFO19" LoRa-style serial modem on S3 Wi-Fi radio: CSS chirp codec, coherent RX demod, FFT kernels, packet framing | GPLv3 | **LoRa PHY source.** `main/common/*` DSP + `targets/esp32s3/*` kernels |
| `NoModem-main` (jonathanmuller/NoModem) | LTE on S3: `esp_sdr` radio component (RX dump banks, TX DAC), `lte_phy` (srsRAN-derived), `cell_scan` app (PSS/SSS cell search) | AGPLv3 | **SDR radio layer + LTE downlink scan source.** `components/esp_sdr`, `apps/cell_scan`, parts of `components/lte_phy` |
| `esp-sdr-main` (ESPARGOS/esp-sdr, fetched as upstream reference) | The original SDR capability: `docs/how-it-works.md` documents the dump engine, per-chip registers, capture word format | GPLv3 | **Register-level documentation** for the radio layer |
| `zsdr-main` (cyber-murmel/esp-sdr-zephyr, fetched as reference) | Zephyr port; `lib/zsdr/src/zsdr_priv.h` catalogs every ROM/libphy entry point per chip | GPLv3 | **ROM symbol catalog** reference |
| `idf-refs/esp32s3.rom.ld` (fetched from ESP-IDF v5.3.1) | ESP32-S3 ROM linker fragment: **exact ROM addresses** of the whole `rom_phy` function group | Apache-2.0 (facts only) | **ROM function addresses** for the IDF-less port |

## 2. Key technical findings (research phase results)

1. **The SDR capability is register-level and fully documentable.**
   - RX: the S3 "dump engine" copies baseband I/Q samples from the receiver ADC into
     an SRAM bank. ESP32-S3: capture memory `0x3fcd0000`, SRAM-owner register
     `0x600c101c`, dump control `0x60033d5c`, lane select `0x60033d90`
     (source: ESPARGOS `docs/how-it-works.md`). Each sample word:
     bits 9..0 = I (10-bit signed), 19..10 = Q (10-bit signed), 27..20 = gain index.
   - TX: NoModem `esp_sdr_tx.c` drives the radio's DAC from computed I/Q
     (`esp_sdr_dac_begin/end`), plus `stop_tx_tone`/tone-generator hooks.
2. **The S3 ROM contains a complete PHY function library at fixed addresses**
   (`idf-refs/esp32s3.rom.ld`, group `rom_phy`), including:
   `rom_chip_i2c_readReg=0x40005cd0`, `rom_chip_i2c_writeReg=0x40005cdc`,
   `rom_pbus_workmode=0x40005e2c`, `rom_pbus_xpd_rx_on/off`, `rom_pbus_xpd_tx_on/off`,
   `rom_set_rxclk_en=0x40005f10`, `rom_set_txclk_en`, `rom_write_chan_freq=0x40006084`,
   `rom_mhz2ieee`, `rom_chan_to_freq`, `rom_force_txon=0x40006054`,
   `rom_phy_bbpll_cal`, `rom_enter/exit_critical_phy`, `rom_disable_agc`,
   `rom_rx_gain_force`, `rom_i2c_readReg/writeReg`, `rom_get_i2c_hostid`, ...
   → We call these through **typed function pointers at literal addresses**
   (the ESP32fun idiom: direct access, no SDK, no linker changes needed).
3. **`set_chanfreq`/`set_rf_freq_offset` live in Espressif's closed prebuilt
   `libphy`** (not in the IDF git tree). The IDF-less port therefore tunes the
   RF PLL itself via `rom_chip_i2c_*` writes to the RFPLL blocks
   (0x62 cap codes, 0x63 SDM word + 0x07→0x17 latch, 0x65:0 bit4 = 5/6 LO divider
   selector — layout documented by NoModem `esp_sdr.c` fast-lock code and
   upstream `rx_lo.h`), using ROM `rom_write_chan_freq`/`rom_mhz2ieee` where they
   cover Wi-Fi-channel frequencies. Exact divider/SDM synthesis for arbitrary
   LTE-center frequencies is implemented best-effort and **flagged for hardware
   validation** (no compiler/target hardware exists in this workspace).
4. **ESP32fun build constraints** (verified in `tools/esp32fun.py` + `targets.py`):
   - Only **top-level** `*.c/*.S/*.cpp` files of the project directory are compiled
     → FunSDR uses a **flat layout** with module-prefixed filenames.
   - Flags: `-std=c11 -Os -Wall -Wextra -Werror -ffreestanding -mlongcalls`,
     with `esp32s3.h` force-included (register facts + `FUN_REG()` available).
   - Generated linker script: `.text*` → IRAM (0x40370000, 40 KB), `.data/.bss` →
     DRAM (0x3FCB0000, 20 KB), stack 0x3FCCC000 (8 KB). The dump bank at
     `0x3fcd0000` lies **outside** all three regions → safe to use via a fixed
     address pointer, no linker support needed.
   - LORA32's asm kernels use `.section .iram1` which ESP32fun's linker does not
     match → renamed to `.text.<name>` during the port (matches `.text.*`).
   - Build entry: `python tools/esp32fun.py build --chip esp32s3 --project DIR`
     (GNU Make is the optional wrapper — our single Makefile is that wrapper).
5. **Licensing:** NoModem is AGPLv3, LORA32/esp-sdr GPLv3, ESP32fun MIT →
   FunSDR is released **AGPL-3.0-or-later** with attribution in README/headers.

## 3. Target architecture

```
 FunSDR/                      (flat layout — ESP32fun compiles top-level sources only)
 ├── Makefile                 THE single build entry point (build/flash/monitor/clean/size)
 ├── README.md  PLAN.md  LICENSE (AGPL-3.0-or-later)
 ├── main.c                   app: console shell + mode dispatch (lora rx/tx, lte scan, freq…)
 ├── funsdr.h                 project config, shared types, error codes
 │
 │  ── SDR radio layer (port of NoModem components/esp_sdr + ESPARGOS regs) ──
 ├── sdr.h                    radio API implemented below
 ├── sdr_rom.h                typed ROM function-pointer table (addresses from esp32s3.rom.ld)
 ├── sdr_regs.h               dump-engine/BB/RF register definitions
 ├── sdr_radio.c              power-up, PHY bring-up sequence, retune orchestration
 ├── sdr_rx.c                 dump-engine snapshot capture + word→I/Q unpack
 ├── sdr_tx.c                 TX DAC path (play I/Q, tone hooks)
 ├── sdr_tune.c               LO/PLL tuning via rom_chip_i2c (RFPLL 0x62/0x63/0x65)
 │
 │  ── LoRa PHY (port of LORA32 INFO19 main/common + targets/esp32s3 kernels) ──
 ├── lora_modem.h             modem API (encode/decode/poll)
 ├── lora_codec.c             CSS chirp symbol generation (from lora_codec.c)
 ├── lora_rx.c                dechirp/FFT demod + CRC framing (from lora_rx.c)
 ├── modem_dsp.c              FFT/dechirp glue (from modem_dsp.c)
 ├── modem_ring.c             sample/packet ring buffers (from modem_ring.c)
 ├── css_symbol.h             chirp slope/symbol tables (from LORA32)
 ├── modem_fft.S              radix-2 int16 FFT kernel (section renamed from .iram1)
 └── modem_vector.S           PIE dechirp/complex-mul kernel (section renamed)
 │
 │  ── LTE downlink (port of NoModem apps/cell_scan + lte_phy sequence code) ──
 ├── lte_scan.h               scan API (cell list, PSS/SSS results)
 ├── lte_scan.c               scan engine over SDR captures (from scan.c)
 ├── lte_pss.c                PSS detection: 3 ZC sequences, correlated (from pss.c)
 ├── lte_sss.c                SSS detection (from sss.c)
 └── lte_zc.c                 Zadoff-Chu root/sequence generation (from lte_phy zc_sequence.c, sequence.c)
```

### Layering rules
- `lora_*` and `lte_*` are **pure DSP** — no hardware, no ESP32fun headers; they
  operate on `int16_t` I/Q buffers. (Host-testable in principle.)
- `sdr_*` is the only hardware layer: S3 registers via `FUN_REG()`, ROM PHY via
  function pointers, ESP32fun `Delay_Us`/`fun_cycle_count` for timing.
- `main.c` is the only place that mixes layers: console commands, mode state machine.
- No FreeRTOS anywhere: single-threaded cooperative polling (ESP32fun style).
  LORA32's FreeRTOS task/queue/esp_timer usage is replaced by poll loops + ring
  buffers; NoModem's mutexes become no-ops (single thread), `sdr_os` logging maps
  to `fun_printf`.

### Radio API contract (`sdr.h`) — the seam between layers
```c
int  sdr_init(void);                          /* PHY power-up + RX path ready */
int  sdr_set_freq_mhz(uint32_t mhz);          /* retune; 2400-2500 (LoRa) / LTE centers */
int  sdr_set_freq_corr_ppb(int32_t ppb);      /* crystal calibration */
uint32_t sdr_get_freq_mhz(void);
int  sdr_capture(int16_t *i, int16_t *q, uint32_t n);  /* n <= SDR_CAPTURE_MAX; snapshot */
int  sdr_tx(const int16_t *i, const int16_t *q, uint32_t n); /* play out at current freq */
int  sdr_tx_tone(int enable, int32_t offset_hz, int atten_db);/* diagnostic tone */
```

### Modem API contracts
```c
/* lora_modem.h */
int lora_tx_text(const char *text);                    /* encode + sdr_tx() */
int lora_rx_poll(uint8_t *payload, uint32_t *len);    /* capture+demod; 1=packet, 0=none */

/* lte_scan.h */
typedef struct { uint32_t freq_mhz; uint8_t pci; int16_t snr_db; int16_t rssi_db; } lte_cell_t;
int lte_scan_at(uint32_t freq_mhz, lte_cell_t *out);  /* PSS/SSS detect at one freq */
int lte_scan_band(uint32_t start_mhz, uint32_t stop_mhz, uint32_t step_mhz,
                  lte_cell_t *out, uint32_t max_cells, uint32_t *found);
```

## 4. Porting specifications (source → target mapping)

### 4.1 SDR radio layer (from NoModem `components/esp_sdr`, ESPARGOS docs)
| Source | Target | Transformation |
|---|---|---|
| `esp_sdr.c` (321 ln) | `sdr_radio.c` + `sdr_tune.c` | Drop `esp_phy_init.h`/`periph_ctrl`/`sdr_os`/mutexes; `radio_up()` becomes ROM/registro sequence (pbus workmode, xpd rx/tx, rxclk, BBPLL cal via `rom_phy_bbpll_cal`); LO plan from upstream `rx_lo.h` inlined; fast-lock cache kept (pure register logic) |
| `esp_sdr_rx.c` (337 ln) | `sdr_rx.c` | Dump-engine sequence per ESPARGOS table (owner reg 0x600c101c, ctrl 0x60033d5c, lane 0x60033d90); marker fill 0xa5a0055a; word unpack to int16 I/Q; `SOC_RESERVE_MEMORY_REGION` → fixed-address bank pointer `0x3fcd0000` |
| `esp_sdr_tx.c` (291 ln) | `sdr_tx.c` | DAC begin/feed/end; `rom_force_txon`, tone hooks; IDF timer waits → `fun_cycle_count` spin + `Delay_Us` |
| `esp_sdr_priv.h`, `rx_lo.h`, `rx_tuning.h`, `rx_bandwidth.h` | `sdr_regs.h`, folded into `sdr_tune.c` | Register macros → `FUN_REG()`; `CONFIG_IDF_TARGET_*` → `ESP32FUN_ESP32S3` |
| `idf-refs/esp32s3.rom.ld` | `sdr_rom.h` | `PROVIDE(x=0x…)` → `typedef` + `((fn_t)0x…)` macros, only the ~25 symbols actually used |
| `heap_memory_layout.h`, `radio_guard.ld` | (dropped) | Bank at 0x3fcd0000 is outside ESP32fun's DRAM/stack windows; documented in README |

### 4.2 LoRa PHY (from LORA32)
| Source | Target | Transformation |
|---|---|---|
| `main/common/lora_codec.c/.h` | `lora_codec.c` | Strip `sdkconfig.h`, `esp_attr`; keep pure math; `IRAM_ATTR` → `fun_section_iram` equivalent or plain (text is all in IRAM anyway) |
| `main/common/lora_rx.c/.h` | `lora_rx.c` | Same; esp_timer → cycle-count deltas passed in by caller |
| `main/common/modem_dsp.c/.h` | `modem_dsp.c` | Keep -O3 kernels; IDF FFT decls → our `modem_fft.S` proto |
| `main/common/modem_ring.c/.h` | `modem_ring.c` | FreeRTOS semaphores → lock-free single-producer/single-consumer ring (poll-based) |
| `main/common/css_symbol.h`, `rx_bandwidth.h`, `rx_tuning.h`, `burst_*.h` | `css_symbol.h` (+folded) | Constants only; keep |
| `main/targets/esp32s3/modem_fft.S`, `modem_vector.S` | same names | `.section .iram1` → `.section .text.fft`/`.text.vec`; keep xtensa vector (ee.*) instructions |
| `main/targets/esp32s3/receiver.c` (758 ln) | `main.c` (LoRa parts) + `lora_modem.c` glue | Full rewrite of the IDF glue: esp_wifi/nvs/FreeRTOS/USB-JTAG → sdr.h calls + ESP32fun console; keep the protocol/framing logic (AT-like commands, burst serial) |

### 4.3 LTE downlink (from NoModem)
| Source | Target | Transformation |
|---|---|---|
| `apps/cell_scan/main/scan.c/.h` (481+53 ln) | `lte_scan.c` | IDF task/esp_timer → poll loop over `sdr_capture`; band table kept |
| `apps/cell_scan/main/pss.c` (259 ln) | `lte_pss.c` | srsRAN includes → self-contained ZC corr from `lte_zc.c` |
| `apps/cell_scan/main/sss.c` (122 ln) | `lte_sss.c` | Same |
| `components/lte_phy/zc_sequence.c`, `sequence.c` (root seq tables) | `lte_zc.c` | Extract ZC root tables for LTE PCI 0..503 (u/v pairs); drop srsRAN types |
| `apps/cell_scan/main/synth.c`, `sib1.c` | (deferred) | SIB1 decode needs full PDSCH chain — documented as future work |
| Full UE stack (`lte_ue`, `lte20`, turbo, SoftSIM) | **out of scope** | README: uplink attach requires the complete srsRAN-derived stack; FunSDR provides PHY-level LTE TX (PRACH-style preamble burst via `sdr_tx`) as the experimental transmit hook |

### 4.4 Application (`main.c`)
Console shell over ESP32fun USB/UART console (`fun_getchar`/`fun_printf`), commands:
```
help            freq <mhz>          xtal <ppb>
lora rx [n]     lora tx <text>      lora info
lte scan <mhz> [mhz2]   lte stop    lte cells
sdr stats       reboot
```

## 5. Build system — the single Makefile

`FunSDR/Makefile` (the only build file in the project):
```make
# FunSDR — single-Makefile build. Requires the ESP32fun checkout (no ESP-IDF).
ESP32FUN ?= ../ESP32fun
CHIP     ?= esp32s3
DEFINES  += FUN_CONSOLE_USB=1 SDR_BANK_ADDR=0x3fcd0000
include $(ESP32FUN)/esp32fun/esp32fun.mk
```
Targets inherited: `make build`, `make flash PORT=…`, `make monitor`, `make clean`,
`make size`. ESP32fun's `esp32fun.mk` is a thin wrapper over `tools/esp32fun.py`
("GNU Make is an optional wrapper" — upstream design), which compiles every
top-level `.c/.S`, generates `target.ld`, links and produces the flashable image.
No IDF, no CMake, no FreeRTOS, no Arduino anywhere in the tree.

**Toolchain note:** `ESP32fun/tools/setup.py --chip esp32s3` installs the pinned
xtensa GCC into `ESP32fun/.tools/` (one-time, needs network). This workspace has
no cross-compiler installed, so compilation is not exercised here; the code is
verified by static consistency review instead (see §7).

## 6. Execution phases & subagent orchestration

Provider policy (per user): **nvidia** provider subagents; **GLM-5.3-Flash
(`nvidia/z-ai/glm-5.3-flash`) preferred for coding**; if a non-nemotron model is
overloaded/unavailable, fall back to a nemotron model and **do not retry-storm**
the overloaded one.

| Phase | Owner | Work |
|---|---|---|
| 0. Research & clone | lead (done) | Repos cloned; ROM addresses, dump-engine regs, build constraints established |
| 1. Scaffold + contracts | lead | Project dir, `funsdr.h`, `sdr.h`, `lora_modem.h`, `lte_scan.h`, Makefile, README skeleton, PLAN.md |
| 2a. SDR layer port | subagent A (GLM-5.3) | `sdr_rom.h sdr_regs.h sdr_radio.c sdr_rx.c sdr_tx.c sdr_tune.c` implementing `sdr.h` |
| 2b. LoRa PHY port | subagent B (GLM-5.3) | `lora_codec.c lora_rx.c modem_dsp.c modem_ring.c css_symbol.h modem_fft.S modem_vector.S` |
| 2c. LTE scan port | subagent C (GLM-5.3) | `lte_scan.c lte_pss.c lte_sss.c lte_zc.c` |
| 3. Integration | lead | `main.c` console app wiring all layers; cross-check includes/symbols; Makefile/README/LICENSE finalize |
| 4. Static verification | lead | Include/symbol cross-reference audit, `-Werror` hazard scan (unused vars, sign casts), linker-budget sanity (IRAM/DRAM), license/attribution pass |

Write scopes are disjoint per module directory-prefix (flat files with distinct
prefixes), so 2a/2b/2c run in parallel without conflict. Shared tasks track status.

## 7. Verification strategy (no compiler/hardware in this workspace)

1. **Symbol/include cross-audit:** every `#include "x.h"` resolves to a project
   file; every external symbol called across modules exists in a header; no IDF/
   FreeRTOS/Arduino symbols remain (`rg` sweep for `esp_`, `freertos`, `driver/`,
   `sdkconfig`, `IDF_`).
2. **Warning-hazard scan:** `-Werror -Wall -Wextra` hazards reviewed manually
   (unused params → `(void)`, int/pointer casts explicit, `size_t` printf formats).
3. **Memory budget:** static estimate of IRAM (.text incl. kernels) ≤ 40 KB and
   DRAM (.data+.bss) ≤ 20 KB; capture bank verified outside both windows.
4. **Makefile check:** `make -n build` dry-run semantics against esp32fun.mk
   variables (works when GNU make + toolchain exist; python fallback documented).
5. **Hardware validation checklist** shipped in README (flash offsets, dump-bank
   ownership, PLL tuning on real spectrum, LTE scan against a real cell) — clearly
   separated from what is verified here.

## 8. Risks & honest limits

- **RF tuning fidelity:** arbitrary-frequency PLL synthesis (LTE bands) is
  best-effort from register documentation; expect bench iteration on real hardware.
  Wi-Fi-channel tuning (2.400–2.483 GHz, LoRa mode) rides documented ROM paths.
- **LTE TX:** PHY-level burst transmission is provided; a real network attach
  (RRC/NAS/SoftSIM/turbo decoding) is the full NoModem stack — out of scope,
  documented. **Transmitting on licensed LTE frequencies requires a lab setup**
  (legal note in README).
- **LORA32 status:** upstream itself calls INFO19 an experimental prototype
  (custom framing, not Semtech-interoperable); we port it as-is.
- No compilation or on-hardware testing is possible in this workspace; phase-4
  static checks mitigate but do not replace a real build.
---

## Addendum (integration phase): memory budget resolution

Static analysis during integration found total static usage ~27 KB (shared
4096-sample pool 16 KB + LTE capture 4 KB + LoRa/LTE DSP tables ~6 KB +
strings), exceeding ESP32fun's stock 20 KB esp32s3 DRAM window. Resolution:
documented one-patch expansion of `ESP32fun/esp32fun/targets/profiles.json`
(esp32s3): `dram_length` 20480→49152, stack origin moved 0x3FCE7700→
0x3FCEE700 (stack now ends 0x3FCF0700). Safe per NoModem's hardware-verified
SRAM usage (banks 0x3fcb0000..0x3fce0000) and the S3's 512 KB SRAM total;
capture/TX banks (0x3fcd0000, 0x3fcc0000, 0x3fcb0000) remain outside all
linker windows. Unpatched fallback: FUNSDR_POOL_SAMPLES=1024. IRAM (40 KB,
all code) flagged for build-time verification on a machine with the
toolchain. See README "Memory budget and the one-line SDK patch".

## Addendum 2 (integration phase): the rate chain, resolved

Deep-dive into the references during integration resolved how samples flow
between the dump engine (16/40/80 MS/s) and the DSPs:

- INFO19's hardware-validated modem pipeline (main/common/modem_ring.c +
  modem_dsp.c `modem_decoder_native`) runs a 16 MS/s ring (lane set
  0x000c2040, circular ctrl 0x00024000|rate|RUN, write-index register
  0x60033d60) and feeds its decoder through an 8-phase NCO mix + **÷4
  boxcar** — i.e. a 4 MS/s decoder input with 128 samples per chirp symbol.
  The FunSDR lora DSP (agent port) is rate-independent in the same way
  (128 chips/symbol at any Fs), so FunSDR standardises on the **4 MHz
  critical rate (bw_khz=4000)**: RX ring @16 MS/s ÷4 boxcar (INFO19's own
  stage, NCO omitted — zero-IF via sdr_tune); TX lora_encode @4 MS/s → ×4
  zero-stuff + 64-tap FIR (tools/gen_taps.py) → IQ10-packed 16 MS/s DAC
  words → one ≤16380-word burst (1.024 ms ≈ 32 symbols ≈ preamble+header+
  ~8 payload bytes; longer text = future app-layer fragmentation).
- The 40 MS/s DAC alternative cannot hold a full INFO19-style packet in one
  burst (409 µs < preamble+header alone), hence the 16 MS/s DAC path
  (`sdr_tx_fire16`, sdr_ring.c). NoModem's rate enum lists 16 MS/s but its
  S3 DAC code only proves 80/40 — bit 16 on the DAC trigger mirror is
  inferred from the RX layout: TODO(hardware-validation).
- LTE keeps NoModem's exact-integer 1.92 MS/s grid via a new 3-phase ×3/25
  rational resampler (rateconv.c, taps generated by tools/gen_taps.py) fed
  directly from a 16000-word (1.0 ms) 16 MS/s bank snapshot — no full-rate
  staging buffer (the stock 20 KB DRAM could not afford one).
- `sdr_tx()` word packing is NoModem-faithful (low-10-bit IQ10 contract,
  callers pre-scale): verified against NoModem esp_sdr_tx.h:29 — identical.
- Anti-alias reality: the S3 analog LPF reaches only ~13 MHz (LORA32
  rx_bandwidth.h calibration); `lpf <code>` console command exposes the
  NoModem BBTOP codes (0x67:4/5, 6-bit). Folding noise is handled by the ÷4
  boxcar null at 4 MHz + chirp processing gain; verify on hardware.
- Static checker (tools/check_funsdr.py): no errors; ~35 KB of the patched
  48 KB DRAM budget.

## Addendum 3 (bench round 1): the Wi-Fi module clock gate

First hardware run crashed in sdr_init (two variants: with/without the
UNVERIFIED ROM wrappers). Root cause found via the zsdr (esp-sdr-zephyr)
CONFIG_ZSDR_PHY_ONLY radio_up() reference + IDF v5.3.1's OPEN-SOURCE HAL:
the Wi-Fi module's digital clock must be enabled before any analog-domain
access. IDF's periph_ll_wifi_module_enable_clk_clear_rst() (clk_gate_ll.h)
sets bit 6 of SYSCON_WIFI_CLK_EN_REG (0x60026014, syscon_reg.h; register
default 0xfffce030 has the bit clear = clock off at boot). Without it the
chip-i2c bridge returns garbage (observed: LoadProhibited loading
0x06828040 from the tune path). sdr_radio.c now calls sdr_wifi_module_enable()
first in the bring-up sequence. The four UNVERIFIED ROM wrappers remain
bisectable via the FUNSDR_ROM_* knobs; the boot banner prints the config.
