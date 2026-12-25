# FunSDR Architecture & Reverse-Engineering Notes

**ESP32-S3 Wi-Fi radio as an SDR — LoRa + LTE, no ESP-IDF, on the ESP32fun SDK.**

This document records everything decoded so far about the ESP32-S3 "dump engine" SDR
path: the ROM trampoline structure, the closed PHY object model, the dump-engine
register set, the bring-up sequences (working and hanging), and the open blockers.
It is written so that an RX/TX SDR on the ESP32 can be rebuilt from scratch, and so
the reverse-engineering state is not lost.

Status legend: ✅ = verified on hardware · ⚠️ = partial / inferred · ❌ = blocked.

---

## 1. The core idea

The ESP32-S3 Wi-Fi radio has a debug feature — the **"dump engine"** — that DMA-captures
the receive I/Q stream from the ADC into an SRAM "bank", and (symmetrically) plays I/Q
out of a bank through the DAC for transmit. ESPARGOS's `esp-sdr`, NoModem, and zsdr all
drive this engine to build software radios on Espressif chips. FunSDR does the same but
**without ESP-IDF**, on the bare-metal ESP32fun SDK, with a freestanding console shell.

The catch that dominates this whole project: **the analog/PHY bring-up is closed-source.**
Every working reference (ESPARGOS, NoModem, zsdr) runs on top of Espressif's `libphy`
(`esp_phy_enable`), which initializes a C++-style PHY object, loads RF calibration from
efuse, and powers the analog domain. The ROM exposes the engine and the PHY *methods*,
but the object's initialization lives in the closed library. FunSDR reconstructs enough
of it from ROM disassembly to get partway; the final gap is documented in §12.

---

## 2. Hardware platform

- **Chip:** ESP32-S3 (Xtensa LX7 dual-core, 240 MHz), native USB-Serial-JTAG console.
- **SDK:** ESP32fun (bare-metal, no IDF/RTOS). Builds with `xtensa-esp-elf-gcc 13.2.0`.
- **Console:** USB-Serial-JTAG CDC (`/dev/ttyACM0`). `FUN_CONSOLE_USB=1` routes
  `fun_putchar`/`fun_getchar` to ROM USB entry points. Note: miniterm sends **CRLF** on
  Enter; the shell swallows the trailing `\n` (patch 0015).
- **ROM data-access quirk (critical):** the ROM region `0x40000000..0x40060000` accepts
  **only 32-bit aligned word loads**; *byte* loads bus-error (`LoadStoreError`). ROM code
  *executes* fine (it's fetched, not data-loaded). The `peek` command was rewritten to
  read aligned `uint32` words and emit bytes little-endian (patch 0016). DRAM/RAM has no
  such restriction.

---

## 3. Build system

Single Makefile wrapping `ESP32fun/tools/esp32fun.py`. Key defines (merge via
`override DEFINES :=` so command-line `-D` wins):

```
FUN_CONSOLE_USB=1          USB-Serial-JTAG console
SDR_BANK_ADDR=0x3fcd0000   dump-engine capture bank (64 KiB, "bank 2")
LTE_SCAN_CAP_SAMPLES=1920  LTE PSS capture window (1.92 MS/s × 1 ms)
```

Build knobs (sdr.h): `FUNSDR_SDR_LOGS`, `FUNSDR_SDR_UNVERIFIED_ROM` (umbrella for the
`FUNSDR_ROM_*` wrapper enables), `FUNSDR_SDR_RX_GAIN_FORCE`, `FUNSDR_SKIP_TUNE`,
`FUNSDR_RX_FE_TXON`.

Typical bench build:
```sh
make build DEFINES="FUNSDR_SDR_UNVERIFIED_ROM=0 FUNSDR_ROM_I2CMST_INIT=1 \
                    FUNSDR_RX_FE_TXON=1 FUNSDR_SDR_RX_GAIN_FORCE=1"
make flash-only PORT=/dev/ttyACM0     # esptool write_flash 0x0, no rebuild
make monitor  PORT=/dev/ttyACM0
```

Linker budget (patched ESP32fun profile, §4): text ≈ 20 KB (IRAM), data+bss ≈ 45 KB
(DRAM, limit 48 KB). `-nostdlib` — no libc; string/parse helpers are local `fu_*`.

---

## 4. Memory map (ESP32-S3, as used by FunSDR)

| Region | Range | Notes |
|---|---|---|
| ROM | `0x40000000..0x40060000` | trampoline table + real PHY code (word-load only) |
| IRAM | `0x403C8700..` (40 KB) | `.text` (fun code + asm kernels) |
| **Capture bank** | `0x3fcd0000..0x3fce0000` (64 KB) | dump-engine "bank 2"; the SDR sample buffer |
| ESP32fun DRAM | `0x3FCE2700..0x3FCEE700` (48 KB, patched) | `.data`/`.bss` |
| Stack | `0x3FCEE700..0x3FCF0700` (8 KB) | ⚠️ **overlaps the PHY object — see below** |
| PHY object | `0x3fcef3d4` | ROM-boot-created; **inside the stack window** |
| phy_param_rom | `0x3fcef81c` | calibration table pointer (NULL until set) |
| ROM data | `0x3fce0000..` ("bank 3") | other ROM globals: `0x3fcef84c`, `0x3fcef858` |

**ESP32fun profile patch** (`esp32fun/targets/profiles.json`, esp32s3): stock `dram_length`
was 20 KB; FunSDR's statics need ~45 KB, so it was raised to 49152 and the stack moved to
`0x3FCEE700`. This was genuinely necessary — **but** it placed the stack window over the
ROM-created PHY object (`0x3fcef3d4`). Current shallow call chains survive (the LTE scan's
~3.5 KB peak still leaves ~1.3 KB margin), but this is a latent landmine: a deeper stack
or a direct write would corrupt the PHY object. **Fix pending:** relocate DRAM/stack below
`0x3fcef3d4`, or shrink statics. (See §12.)

The four 64 KiB dump banks: `0x3fcb0000` (bit 0), `0x3fcc0000` (bit 1), `0x3fcd0000`
(bit 2 = our capture bank), `0x3fce0000` (bit 3 = ROM data — do not use).

---

## 5. ROM reverse-engineering: the trampoline structure

**Every `esp32s3.rom.ld` "function" address is a trampoline, not code.** The region
`0x40005c58..0x4000642c` is a repeating 12-byte unit:

```
[literal: 4 bytes = real function address]
[trampoline: 8 bytes]  =  91 ff ff  →  l32r a9, [literal]   (load real addr)
                         a0 09 00  →  jx   a9               (indirect jump)
```

So calling a `rom.ld` symbol jumps to the real implementation in `0x4003xxxx`/`0x4005xxxx`.
This mechanism is proven working in FunSDR: the console's `fun_printf` (ROM `0x400005d0`)
runs through it.

**Method to read a trampoline's target:** the literal is the 4 bytes immediately *before*
the trampoline address. `peek <tramp_addr - 4> 4` gives the real address; then `peek` the
real body and disassemble with the xtensa toolchain (assemble `.byte` dumps → `objdump -d`).

### Key resolved addresses (real implementations)

| rom.ld trampoline | real address | kind |
|---|---|---|
| `wifi_rf_phy_disable` `0x40005ac0` | `0x4003ad4c` | method (needs obj globals) |
| `wifi_rf_phy_enable` `0x40005acc` | `0x4003ace0` | method — **globals `0x3fcef84c/858` are NULL → faults if called now** |
| `rom_chip_i2c_readReg` `0x40005cd0` | `0x40035548` | method on PHY obj (`[obj+0x154/15c/160/168]`) |
| `rom_pbus_xpd_rx_on` `0x40005e44` | `0x40035c2c` | method (`[obj+0x1AC](4,1,0)` etc.) |
| `rom_i2cmst_reg_init` `0x40006000` | `0x400389f0` | **plain function** — 2 register RMWs (sets bits 0x400, 0x40) |
| `rom_phy_bbpll_cal` `0x4000630c` | `0x40037348` | **plain function**, takes one `u32` (0→bit3, ≠0→bit2) |
| `rom_phy_reg_init` `0x40006330` | `0x4003737c` | method |
| `rom_phy_wakeup_init` `0x40006348` | `0x40037498` | method — reads `phy_param+0xd1/0xd2/0x1aa/0x1ba` |
| `rom_phy_param_addr` `0x40006324` | `0x40037370` | **setter**: `*phy_param_rom = arg` |

### The PHY object (at `0x3fcef3d4`)

ROM-boot creates a C++-style object with a **populated method table** (all slots non-NULL):

```
[obj+0x000] = 0x3fcef3d8        (self-pointer)
[obj+0x0C8] = 0x40038db4    [obj+0x154] = 0x40036d1c   [obj+0x1AC] = 0x40035acc
[obj+0x0D4] = 0x400391c0    [obj+0x15C] = 0x40035494   [obj+0x208] = 0x40036230
[obj+0x0F8] = 0x4003660c    [obj+0x160] = 0x400354bc   [obj+0x224] = 0x40055c7c
[obj+0x114] = 0x400368c4    [obj+0x164] = 0x40055bb8*  [obj+0x230] = 0x400371f0
[obj+0x168] = 0x40055bc0    [obj+0x194] = 0x40035880   [obj+0x238] = 0x4003726c
[obj+0x250] = 0x400373fc    [obj+0x254] = 0x40037498 (= wakeup_init)
```
\* `[obj+0x164]` is a **stub that just `return 0`** — evidence that libphy *replaces* ROM
stubs with real implementations at init.

- **Enable flag** `[obj+0x846]` = 0 (PHY not "enabled").
- **`phy_param_rom`** (`0x3fcef81c`) = NULL until `rom_phy_param_addr(&table)` sets it.
  The wakeup/reginit methods dereference it → NULL crashes (this was bench crash #1:
  `l8ui a13, [phy_param_rom], 0xd1` with a NULL table).
- `wifi_rf_phy_enable`'s handle globals (`0x3fcef84c`, `0x3fcef858`) are NULL → it faults
  if called before libphy populates them.

**Conclusion:** the ROM gives us the object and its methods, but the object is only
*half-initialized* — `phy_param` (calibration) and the handle globals are filled by the
closed `esp_phy_enable`. This is the crux of §12.

---

## 6. Dump-engine register set (ESP32-S3)

| Register | Address | Fields |
|---|---|---|
| `DUMP_CTRL_REG` | `0x60033d5c` | bit31 RUN · bit19 TRIGGER · bit18 DONE · bit17\|bit14 = circular (`0x24000`) · bit16 = 16 MS/s · bit15 = 40 MS/s · bits13:0 COUNT (≤ 16380) |
| `DUMP_CONFIG_REG` (lane) | `0x60033d90` | RX I/Q = `0x000c2040` (four 6-bit lane selectors, sources 0..3) |
| `DUMP_WRITE_INDEX_REG` | `0x60033d60` | write pointer; mask `0x3fff` (14-bit) |
| `DAC_TRIG_REG` | `0x60033d64` | DAC-side mirror of CTRL (TX); DAC 80 MS/s = bit15 |
| usage / bank-select | `0x600c101c` | one-hot bank grant to the engine (bits 0..3) |
| `AGC_FORCE_REG` | `0x6001c02c` | gain force: index 31:24, force bit 23, calibrated max 14:8 |
| FE force-TX | `0x60006000` bit 1 | front-end TX/RX select |
| BBTOP LPF | chip-i2c block `0x67` host 0, regs 4/5 | I/Q low-pass cap codes, mask `0x3F` |

`DUMP_CTRL_COUNT = GENMASK(13,0)` (confirmed against NoModem). The usage register is
`SENSITIVE_INTERNAL_SRAM_USAGE_3_REG`; NoModem computes the capture-bank bit as
`BIT(bank_index) << DUMP_USAGE_S` (bank 2 → bit 2 → value 4).

---

## 7. Bring-up sequences

### 7.1 What works (verified)

1. **Wi-Fi module clock** — FunSDR sets syscon `0x60026014` bit 6. ⚠️ Note: IDF's
   `wifi_module_enable()` on S3 reduces to `periph_ll_wifi_module_enable_clk_clear_rst()`
   = `SET_MASK(SYSTEM_WIFI_CLK_EN_REG, 0)` + `CLEAR_MASK(..., 0)` = **a no-op**
   (`SYSTEM_WIFI_CLK_WIFI_EN_V = 0`, shift 0). So this write was never the missing piece;
   the S3 Wi-Fi clock is otherwise always-on/controlled elsewhere.
2. **chip-i2c master init** — `rom_i2cmst_reg_init` (plain function, `0x400389f0`). Safe
   to call; enables analog block access.
3. **PHY param registration** — `rom_phy_param_addr(&table)` sets `phy_param_rom`. A
   1 KB zero-filled stand-in table is enough to get past the NULL derefs.
4. **PHY wakeup / reginit / bbpllcal** — `rom_phy_wakeup_init`, `rom_phy_reg_init`,
   `rom_phy_bbpll_cal`. After these, **the analog domain responds**: `probeall` reads
   return non-zero (RFPLL cap2 = `0x18`, SDM lsb = `0x29`, LOSEL = `0x63`).
5. **Tuning** — `freq <mhz>` synthesizes the LO via chip-i2c PLL writes; reports
   "LO set to N MHz". (Mechanically working; seed values are zero until calibration
   exists, so actual lock is unverified.)
6. **Front end + AGC** — FE force-TX clear (`0x60006000`) and AGC gain force
   (`0x6001c02c`) are now safe (the old "FE bus fault" was the double-`FUN_REG` bug,
   fixed in patch 0014) and enabled via knobs.

### 7.2 Snapshot capture sequence (NoModem `capture_locked`) — ❌ engine won't start

```c
words[0] = words[count-1] = SENTINEL;      // 0xa5a0055a
gain_refresh();                             // AGC force
saved = usage_read();
ctrl = 0;  config = IQ (0xc2040);  usage = (saved & ~mask) | bank_bit;
ctrl = RUN | rate_bits | count;             // arm
ctrl |= TRIGGER;  ctrl;                     // trigger pulse
wait DONE (bit18) with timeout;
ctrl = 0;  usage = saved;                   // disarm
```

FunSDR's `snaptest` command runs this step-by-step **without** `ROM_ENTER_CRITICAL_PHY`
(NoModem does not use it). **Result: steps through config fine, but the first `ctrl`
write with RUN (`0x80000000`) stalls the bus** — no crash dump, console/USB dies. The
engine will not start.

### 7.3 Ring capture sequence (ESPARGOS S3) — ❌ same hang

```c
ctrl = 0;  config = IQ;
ctrl = CIRCULAR (0x24000) | rate_bits;      // arm, NO RUN
select_banks(saved, mask);                  // usage handoff
ctrl |= RUN;                                // start
w0 = write_index & mask;
... rotate banks (0x3fcb0000/0x3fcc0000/0x3fcd0000) during run ...
```

Ring geometry: 3 banks × 64 KiB (`RING_BANK_BASE 0x3fcb0000`, stride `0x10000`),
`RING_PAIRS 16384`. ESPARGOS starts with bank mask = 1 (bit 0) and rotates. FunSDR's
`sdr_ring.c` started with bit 2 and a single RUN write — both differ, but `ringtest`
shows **the circular RUN write hangs regardless** of PHY state, bank bit, or order.

### 7.4 The reference bring-up we are missing

NoModem `radio_up()` / zsdr `radio_up()` (both agree):

```c
esp_timer_init();                    // PLL tracking timer
esp_wifi_bt_power_domain_on();       // power domain (⚠️ "no-op on S31" per zsdr; S3 unknown)
wifi_module_enable();                // = no-op on S3 (§7.1)
esp_phy_enable(PHY_MODEM_WIFI);      // *** CLOSED libphy ***
phy_wifi_enable_set(1);              // *** CLOSED libphy ***
// then esp_sdr_rx_prepare() → rx_front_end() before any capture
```

`esp_phy_enable` is the closed gap: it fills `phy_param` (RF calibration from efuse),
populates the handle globals, and completes the RF/MAC/engine power state. Our ROM-method
sequence covers the analog power-up but **not** the calibration or the final engine-enable
state. Consistent with this, the wakeup method's channel-set fails gracefully
(`set_chan error! 0`) against the zero table — the RF channel/ADC path is likely dead,
which would stall the engine's DMA source on RUN.

> **Update (§14):** found — `tools/funsdr-phy-probe.c` completes the full
> bare-metal bring-up (ROM trampolines + translated `phy_param`, no libphy) and
> captures 4096/4096 words. `esp_phy_enable`'s "closed gap" turned out to be the
> `phy_param` struct contents + the SoC/Wi-Fi clock gates — not an unfillable
> black box.

---

## 8. chip-i2c analog access

Analog blocks are reached through the chip-i2c master (`rom_chip_i2c_readReg/writeReg`,
which are methods on the PHY object). `probe`/`probeall` scan (block, host, reg):

- RFPLL: blocks `0x62`/`0x63` (cap codes, status), LO divider `0x65`.
- BBTOP: block `0x67` (I/Q LPF cap codes).
- Before PHY bring-up every read returns `0x00000000` (analog unpowered). After
  `phyparam → phywakeup → phyreginit → phybbpll`, reads return live values (§7.1.4).

`probeall` output is the quickest "is the analog alive" indicator.

---

## 9. Tuning / PLL

`sdr_tune.c` synthesizes the LO from a target MHz: PLL = `mhz × 1200 kHz` with a 5/6
divider path below 2210 MHz; fast-lock cache (4 slots); `sdr_pll_seed` reads the current
RFPLL registers (0x62:1/2, 0x63:3/4/5) as an anchor. With a zero seed the synthesis is
mechanically valid but the true calibration is missing — real lock verification is
pending a working calibration table (§12).

---

## 10. Rate conversion & modem ports

- **LoRa:** 4 MHz band (bw 4000 kHz), Fs = 4 MS/s. RX: ring/snapshot at 16 MS/s ÷ 4
  (boxcar) → 4 MS/s I/Q → INFO19 decoder. TX: `rateconv_lora_tx40` ×10 zero-stuff + 64-tap
  FIR → IQ10-packed words at 40 MS/s DAC (the DAC's real rate — no 16 MS/s exists; zsdr
  measured), fired as a Bank-1 session (`sdr_phy_tx.c`) riding the `phyinit` LO; one burst
  = the preamble+sync+downchirp prefix (full frames need staged fire, §12b item 5).
  Chirp symbols 128 samples (SF7).
- **LTE:** 1.92 MS/s grid. RX: 16 MS/s snapshot (16000 words) × 3/25 resampler (3-phase,
  31-tap) → 1.92 MS/s. Time-domain PSS correlation (DRAM-budget-driven, no FFT domain).
- Taps generated by `tools/gen_taps.py` → `resample_taps.h`, `lora_tx_taps.h`.
- **LoRa port** (from LORA32): INFO19 codec, Hamming(7,4) header, CRC16-CCITT (0x1021),
  streaming API `lora_rx_start/block/discontinuity/stats`.
- **LTE port** (from NoModem): `cell_scan`, PSS/SSS/ZC detectors; `pci` widened to
  `uint16_t` (full 0..503 range).

All DSP kernels (`modem_fft.S`, `modem_vector.S`) are byte-identical ports of the
references except section renames; the `deadbeef` reference vector reproduces in sim.

---

## 11. Console command reference

```
help / config            banner + active knob config
probe <blk> <host> <reg> chip-i2c read one analog register
probeall                 scan RFPLL/SDM/LOSEL across hosts 0..4
peek <addr> <len>        hex-dump RAM/ROM (word loads; hex 0x prefixes OK)
freq <mhz>               tune the LO
xtlp / lpf / fastlock    crystal, I/Q LPF, fast-lock cache
lora info|tx|rx|monitor  LoRa modem control
lte s|scan <m1> [m2 [step_khz]] | lte c|cells   LTE cell scanner
stats                    LO/corr/rx/capture/tx/timeout counters
reboot                   fun_reset()
phyparam                 register zero PHY-param table (experiment)
phywakeup|phyreginit     run ROM PHY wakeup / reg-init methods (experiment)
phybbpll [0|1]           run ROM BBPLL calibration (experiment)
ringtest                 step-wise ring-start isolation (debug)
snaptest [n]             step-wise snapshot capture, NoModem sequence (debug)
```

(`lte s`/`lte c` are the accepted subcommand spellings — the parser checks single chars;
the help text's "scan"/"cells" is a known cosmetic mismatch.)

---

## 12. libphy reverse-engineering (the calibration / init gap)

The closed gap (§7.4) is Espressif's `libphy`. It is **obtainable and analysable**:

- **Source:** `espressif/esp-phy-lib` (the `components/esp_phy/lib` submodule of IDF).
  `esp32s3/libphy.a` (~236 KB archive, 22 objects, **~46 KB of code**). Downloaded at the
  exact submodule SHA used by IDF v5.1.2 (matches the user's `esp-13.2.0_20230928`
  toolchain era). Disassembles cleanly with the xtensa toolchain.
- **The init flow is OPEN SOURCE** — IDF `components/esp_phy/src/phy_init.c` (1120 lines):

```c
void esp_phy_enable(modem) {
    esp_phy_common_clock_enable();            // -> wifi_bt_common_module_enable()
    if (!calibrated) esp_phy_load_cal_and_init();   // first enable
    else             phy_wakeup_init();
    phy_track_pll_init();                     // S3+
}
void esp_phy_load_cal_and_init(void) {
    init_data = esp_phy_get_init_data();      // 128-byte defaults (params[128])
    esp_phy_load_cal_data_from_nvs(cal_data); // or PHY_RF_CAL_FULL
    esp_efuse_mac_get_default(sta_mac);
    register_chipv7_phy(init_data, cal_data, PHY_RF_CAL_FULL);  // <-- THE libphy call
}
```

- **`register_chipv7_phy` is exported from libphy** (`phy_init.o`, global `T`). With
  `PHY_RF_CAL_FULL` and a **blank** `cal_data`, libphy performs full efuse calibration and
  fills `phy_param` itself. `g_phyFuns` (a libphy-internal function table, bss in
  `phy_init.o`) is filled by libphy at init.
- **Calibration is chip-specific** (derived from efuse at runtime) — there is **no static
  table to lift**; libphy computes it. `esp_phy_calibration_data_t` =
  `version[4] + mac[6] + opaque[1894]`; the wakeup method reads offsets `0xd1/0xd2/0x1aa/0x1ba`
  inside that opaque region — consistent with `phy_param_rom` pointing at a calibration
  structure, not the 128-byte init_data.
- **Power-domain sequence** (open source, `esp_wifi_bt_power_domain_on`): release
  `RTC_CNTL_DIG_PWC_REG`/`RTC_CNTL_DIG_ISO_REG` WiFi force-down/force-iso, and **pulse the
  modem reset** via `SYSCON_WIFI_RST_EN_REG` (`MODEM_RESET_FIELD_WHEN_PU`). FunSDR's
  `modemreset` command pulses the reset (WIFIBB|FE|WIFIMAC, bits 0..2 of `0x60026018`);
  **tested — it does not unstick the engine**, so the gap is deeper (calibration and/or the
  common clock / RTC power-domain release).
- libphy external deps (121 undefined symbols): mostly PHY-internal + libgcc math
  (`__divdf3`, `memcpy`…) + a few system hooks — notably `esp_recover_efuse_data`,
  `phy_enter_critical`/`phy_exit_critical`, and BT-calibration functions (`bt_*`, only for
  BT mode).

**Implication:** continuing to peel the ROM alone cannot supply the calibration (it lives in
libphy + efuse). The robust path is to **link `libphy.a` into the FunSDR build and call
`register_chipv7_phy` (or replicate `esp_phy_enable`)**, providing: efuse-read stub
(`esp_recover_efuse_data`), critical-section stubs, flash-resident text (libphy's ~46 KB
exceeds the 40 KB IRAM), and blank cal_data for full calibration. This uses the vendor PHY
*blob* but not the IDF framework/RTOS.

## 12b. Open issues & next steps

1. **✅ Dump-engine stall ROOT-CAUSED + bench-confirmed (engine RUN survives): missing
   Wi-Fi/BT common modem clock.** `0x60033xxx` is the **WDEV (Wi-Fi MAC)** block; its digital
   clocks are gated by `SYSCON_WIFI_CLK_EN_REG` (0x60026014) via
   **`SYSTEM_WIFI_CLK_WIFI_BT_COMMON_M = 0x78078F`** — **clear at reset and never set by
   FunSDR** (the old "bit 6" is not a Wi-Fi clock bit; `SYSTEM_WIFI_CLK_WIFI_EN` is 0x0 on
   S3). Writes *without* RUN succeed (the register file answers); RUN engages the MAC↔BB
   sample handshake, which never completes with BB/FE unclocked → the engine holds the bus →
   the CPU stalls with no exception. **Fix: `0x60026014 |= 0x78078F` before any WDEV/BB/MAC
   access** (= IDF `esp_phy_common_clock_enable()`, the first step of `esp_phy_enable`).
   Applied in `sdr_wifi_module_enable` (`SDR_WIFI_CLK_MASK`). Calibration is second-order
   (it decides whether captured I/Q is meaningful, not whether RUN stalls).
   Full analysis + minimal init sequence + C sketch: **`libphy-re/CALIBRATION_SPEC.md`**
   (739 lines, every claim cited to `phyobj/*.disr` + IDF soc headers).

   **Two implementation paths (CALIBRATION_SPEC §4):**
   - **Option A (recommended):** link `libphy.a` + `register_chipv7_phy(init_data|NULL,
     cal_buf[1912], 0)` — computes the real per-die calibration at runtime (efuse BLK10 +
     rf_init + bb_init, ending in the first successful `chip_v7_set_chan`). Stubs needed:
     `ets_delay_us`, `phy_printf` (no-op), `phy_enter/exit_critical` (no-op), memcpy/memset,
     libgcc doubles. `esp_recover_efuse_data` + all `ram_*` come from libphy itself.
   - **Option B (no libphy at runtime):** boot once with Option A, capture `phy_param`
     (0x2a8 B) + the 41 bytes at `+0x2a8`, bake them in, replay at boot via
     `rom_phy_param_addr` + `rom_phy_wakeup_init` + `rom_phy_reg_init` + `rom_phy_bbpll_cal(0)`
     + manual RFPLL chip-i2c writes. Die-specific (degraded RX on the same chip).

   **Bench test order (CALIBRATION_SPEC §5.4):** (1) `0x78078F` alone → snaptest — if RUN no
   longer stalls, the stall is closed (expect garbage I/Q until step 2); (2) Option A libphy
   init → live I/Q; (3) if RUN *still* stalls → check `0x6000E040` bit24
   (`I2C_MST_BBPLL_CAL_DONE`) + BBPLL/RFPLL clocks + `ROM_SET_RXCLK_EN(1)` before RUN.

   **set_chan / RFPLL calibration (CALIBRATION_SPEC §2):** `set_rfpll_freq` programs the SDM
   (block 0x63 regs 3/4/5 + reg7=0, reg0=23), pulses cal (0x62: reg0=6, reg5 0→1, reg0=6),
   then polls chip-i2c (0x62, host 1, reg 7) != 0, 100×20 µs — timeout prints
   "error: pll_cal exceeds 2ms!!!" (the ROM wakeup's "set_chan error! 0" is its equivalent).
   The bench's `RFPLL stat = 0x00` is that status register; **nothing in the ROM
   wakeup/reginit path ever triggers RFPLL calibration — it only happens inside set_chan.**
   The host argument to chip-i2c read/write is IGNORED (host is derived from the block,
   mask 0x227). `phy_param[0xd1]/[0xd2]` = BBPLL block 0x66 regs 9/10 (cached by libphy's
   `i2c_bbpll_set` in rf_init) — the two bytes the ROM wakeup restores.

2. **⚠️ PHY object / stack overlap — now critical.** `0x3fcef3d4` (the ROM PHY function-table
   object) sits inside the patched stack window. With libphy linked (Option A), `g_phyFuns`
   points *at this object* and the live method table is dispatched through it — a stack
   overwrite there now corrupts running PHY code. Relocate DRAM/stack below `0x3fcef3d4`
   (or shrink statics) before relying on Option A. (CALIBRATION_SPEC §4 linking notes.)

3. **⚠️ Real PLL lock unverified.** Tuning is mechanically correct but seed/calibration is
   zero; confirm lock once a calibration table exists.

4. **TODO(hardware-validation)** markers (20 grep hits tree-wide, this line included):
   gain tables, LPF auto-select,
   ROM signature guesses, staged multi-bank TX, etc. (RESOLVED since the last count:
   the DAC rate-bit inference — zsdr measured 40/80 MS/s only, bit 16 inert on the DAC
   side; LoRa TX now runs the verified Bank-1 40 MS/s session, `sdr_phy_tx.c`.)

5. **Staged multi-bank LoRa TX fire.** A full INFO19 frame (≥ 3360 baseband samples =
   33600 words at ×10) exceeds both the single 16380-word burst and the two linker-free
   banks (32768 words total). Plan: prefix→fire→repack→fire with the owner dance from
   `sdr_phy_tx.c`; NoModem's staged fire leaves an 84-cycle (14-sample) seam per bank
   switch (`ESP_SDR_SEAM_CYCLES`) — tolerable for LTE preambles, fatal mid-LoRa-header.
   A gapless variant would need the DAC hold mode (loops until DUMP_CTRL is cleared,
   zsdr doc 10) to mask the switch — unproven; measure the seam on a spectrum analyzer
   first.

## 12c. PHY-init hang deep-dive (the Option A blocker)

With the modem clock fixed (§12b), the dump engine's RUN write no longer stalls — but capturing
meaningful I/Q still needs a calibrated RF path, i.e. `register_chipv7_phy` (Option A) or a
replayed calibration table (Option B). **`register_chipv7_phy` hangs silently bare-metal** (no
panic, no libphy `phy_printf` output — it prints nothing before the stall; the USB-Serial-JTAG
wedges, requiring a physical reset). This is the current primary blocker. Option B's one-time
capture boot is unavailable (no ESP-IDF on the dev node or the workstation), so Option A is the
only route to a calibrated path.

### Exhaustively ruled out (all verified on hardware via the `phytest` firmware)

| layer | test | result |
|---|---|---|
| efuse BLK10 read | `peek 0x6000715C` | reads (all zeros, stock chip) |
| analog bring-up first | `bringup → phyinit` | still hangs |
| every analog reg **read** | `analogscan` (22 regs: `0x6000Exxx`, FE `0x60006110`, BB `0x6001Cxxx`, …) | all readable |
| every analog reg **write** | `wrscan` (same 22) | all writable |
| chip-i2c **read** | `probe` blocks 0x62/63/65/66/68/69/6a/6b | all respond |
| chip-i2c **write** | `ci2cwr` (timeout-protected) | busy clears (13 spins) |
| method table | `romfuncs` | valid ROM pointers @ `0x3fcef3d8` |
| `ets_delay_us` stub | ROM ELF symbol | real `__call_ets_delay_us` @ `0x40000600` |
| `rc_cal` loops | disassembly | bounded (xtensa hw `loop` counters) |
| mode value | mode 0 vs 2 | both hang |

Every layer libphy touches works when exercised directly, yet the call itself still hangs. So the
stall is a **ROM method dispatch that loops only under libphy's calling context**, or a **libphy
poll waiting on a hardware state** bare-metal never sets — not an externally-pokeable register/bus.

### Method table (ROM PHY object @ `0x3fcef3d4`, dumped via `romdump`)

Key slots `rf_init`/`bb_init` dispatch through (offset → ROM fn): `0x004 rom_enable_agc`,
`0x0a0 rom_i2cmst_reg_init`, `0x0b0 rom_bb_reg_init`, `0x0bc rom_force_txon`, `0x0c4
rom_set_rx_comp`, `0x0cc rom_write_chan_freq`, `0x110 rom_write_txrate_power_offset`, `0x1d8
rom_open_i2c_xpd`, `0x248 rom_phy_reg_init`, `0x254 rom_phy_i2c_init1`. libphy patches 27 slots
with its `ram_*` impls at runtime; the rest stay ROM — full list in `libphy-re/ROMFUNC_TABLE.md`.

### RE artifacts (`libphy-re/`)

- `CALIBRATION_SPEC.md` (739 lines) — full PHY-init/calibration RE, every claim cited.
- `esp32s3_rev0_rom.elf` — the S3 boot ROM ELF (symbols + disassembly for all ROM methods).
- `register_chipv7_phy.dis` (183 ln), `rf_init.dis` (113), `bb_init.dis` (123),
  `register_chipv7_phy_init_param.dis` (122) — exact libphy disassembly.
- `method_table_dump.txt` — the 168-entry ROM method table.
- `OPTIONB_CAPTURE.md` + `idf-capture/` — the (currently unusable, no-IDF) Option B capture kit.
- `phytest/` — the bench test firmware (links `libphy.a`): commands `clk`, `phyinit`, `snap`,
  `bringup`, `peek`, `probe`, `stat`, `romfuncs`, `analogscan`, `wrscan`, `ci2cwr`, `romdump`.

### Recommended next probe (turn the silent hang into a traced one)

`register_chipv7_phy` is only 183 disassembly lines. Reconstruct it from `register_chipv7_phy.dis`
into an instrumented `.c`/`.S` with `fun_printf` markers between each major phase (efuse →
rf_init → bb_init → bbpll_cal → …), link it **in place of** libphy's symbol (we cannot edit
printfs into the closed `libphy.a`), and run: the last marker before the hang localizes the stall.
Repeat for `rf_init`/`bb_init` if needed. This is the highest-value Option A follow-up.

---

## 12d. Manual RFPLL programming (Option C — bench-verified, WORKING)

With the libphy calibration path walled (§12c), the RF frequency synthesizer was
reimplemented directly over the ROM chip-i2c bridge — **no libphy, no IDF** — and
**bench-verified locking the PLL**:

- **Vendor SDM synthesis** (decoded from libphy `phy_rfpll`, `OPTIONB_CAPTURE.md`
  §3.3): `X = 500·mhz + 32·ofs − 32·D` (D = sel·3000; sel=0 → 120000), base-256
  digits with **32-bit wraparound** (the 2.4 GHz band runs negative). 2412 MHz →
  **`EB AB 2E`**. Byte order (bench-corrected): **reg3 = MSB (q0), reg5 = LSB** —
  the opposite of the old `sdr_pll_write()` seed-delta guess.
- **Sequence** (E6–E8): pre-writes `(0x62,11)←6`, `(0x62,2)←7` → SDM latch
  `(0x63,0)←0x07`, regs 3/4/5, `(0x63,0)←0x17` → cal trigger `(0x62,0)←6,5,5,6` →
  poll `(0x62,7) != 0` (≤100×20 µs).
- **Bench result** (`phytest` `rfpll 2412`): SDM `EB AB 2E`, `cal_done=1`
  (`reg7=04`), **PLL locked** (`reg12` bits 3:2 = 0). VCO cap search omitted —
  not needed for the 2412 MHz lock.

Integrated into FunSDR as **`sdr_rfpll_program(mhz)`** (`sdr_tune.c`; defines
`SDR_RFPLL_CALTRIG/CALDONE/PREW11_REG` in `sdr_regs.h`). It supersedes the
seed-delta synthesis in `sdr_pll_write()` (wrong byte order, no cal trigger).
**Limitation:** `X = 500·mhz` is the direct-LO form (≥2210 MHz, the 2.4 GHz band);
the 5/6-divided LO plan (<2210 MHz) needs `X = 600·mhz` (= `fpll_khz/2`) — wire
the divider plan in before sub-GHz use. **Not yet wired into `sdr_tune()`** (that
changes default tuning; do it after a bench tune sweep). The dump-engine BB/ADC
sample-enable gate (§12c) still blocks capture even with the PLL locked.

---

## 12e. The capture gate: dump engine gets zero samples (RESOLVED — see §14) + LORA32 lead

Even with the **full `register_chipv7_phy` reconstruction running end-to-end**
(`phyrecon`: rf_init → bb_init → post-init tail → get_temp_init), the manual
RFPLL locked, and the BBPLL bias programmed, the dump engine still captures
**zero samples** (`done=0`, the SRAM bank stays 100% sentinel `0xa5a0055a`).
The engine RUNs (clock fix §12) but the BB/ADC never feeds it.

**Ruled out as the gate (each tested):** PHY-init completeness (full
reconstruction runs; still `done=0`); BBPLL bias (block 0x66 regs 9/10
programmed via direct chip-i2c; still `done=0`); RFPLL lock (locks clean,
status 0; still `done=0`). Note: after phyrecon the PLL reads status=2 /
above-window — `chip_v7_set_chan` disturbs the LO plan; secondary, but a usable
SDR needs it fixed.

**Hangs mapped along the way** (bare-metal, no IDF): rf_init slots 0x13c/0x22c
(`ram_fe_i2c_reg_renew` — the ROM trampoline 0x400062dc works where the libphy
ram_ version hangs); bb_init `set_rx_gain_table` (internal hang); and
`i2c_bbpll_set`'s conditional BBPLL **reg5** write (a trigger reg that leaves
block 0x66 unresponsive mid-transaction; skipped via `phy_param[0x2A6]=1`).

**The lead — LORA32's working S3 `capture()`**
(`LORA32-main/main/targets/esp32s3/receiver.c`). Its engine config matches
FunSDR's on CONFIG (0xC2040), DONE (bit 18) and TRIGGER (bit 19), but differs
on **CTRL**: FunSDR's snap sets **bit 16 (the 16 MS/s hardware path)**
unconditionally; LORA32's default uses **rate_bits=0** (native clock; bit16 only
for divider=6, bit15 for divider=1). If the 16 MS/s path's clock isn't running
the engine samples nothing — the prime suspect. LORA32's `prepare_rx()` also
adds `phy_stop_tx_tone(1)` + `gain_apply()` + an RX filter via chip-i2c block
**0x67** (regs 4/5, bits 0-5).

**TESTED + RULED OUT:** LORA32's exact engine sequence (`lcap`, dividers 0/1/6 →
rate_bits 0/bit15/bit16) still gives `done=0`, all-sentinel. So the engine
registers are NOT the gate — CTRL bit16 vs rate_bits=0 makes no difference.

**Conclusion:** the gate is the BB/ADC not sampling — the radio/PHY *state*, not
the engine. LORA32's capture works under full ESP-IDF PHY init; our bare-metal
`phyrecon` skips three things that hang bare-metal: `set_rx_gain_table` (bb_init,
RX gain), rf_init slot 0x13c, and the BBPLL reg5 trigger. One of these (most
likely the RX-gain path) is the probable BB-sample enabler. Next (Option A):
reconstruct `set_rx_gain_table` with printfs to find its hang; if fixing it flips
`done=0`, port LORA32's capture + the phyrecon init into FunSDR.

**A1 results (gain workaround, clkfull, sub-function map):**
- Manual gain force — LORA32 CHAT runs "manual gain code 65"; the ROM entry
  `rx_gain_force` @ `0x4000642c` (called twice, verify via `0x6001c02c`) does
  **not stick** bare-metal: the AGC-force register reads back `0x00000000`
  (FunSDR had flagged this ROM entry UNVERIFIED). Capture unchanged (`done=0`).
- `set_rx_gain_table` internals mapped: `set_rx_gain_param` touches FE regs
  `0x60006110`/`0x6000607c` and calls `set_rx_gain_cal_iq`/`set_rx_gain_cal_dc`
  (IQ/DC calibration — poll-until-done hang candidates); `set_rf_freq_offset` →
  `set_rfpll_freq`; `wr_rx_gain_mem` loops the table writes.
- `clkfull` (`0x60026014 |= 0xFB9FCF`, a superset of `clk`) is a **regression**:
  the register reads back `0xFFFFFFFF` after the write and the engine RUN write
  then bus-stalls (with `clk` alone it survives). Bits 16/17/23 (BB/NRX region)
  destabilize the clock/register state. Keep `0x78078F`.

**Hardware verdict — the board is FINE (LORA32 INFO19 cross-test).** The tested
LORA32 ESP-IDF firmware was flashed to this board and exchanged messages
bidirectionally with a second board: our "HELLO FROM NODE 51" broadcast was
received by the peer, and the peer's "hi"/"hii" replies were captured here.
`MODEMSTATS`: `bb_samples=701,436,178`, `adc_overruns=0`, `bb_overruns=0`,
`frames=15`, `crc_fail=0`, `quality=37`; `MODEMLIFETIME`: `rx_sessions=4`,
`stream_failures=0`. **The RF/BB/ADC capture path is healthy under ESP-IDF** —
the bare-metal `done=0` is a software/PHY-init gap, not a hardware fault.

---

## 13. Bench methodology (how the ROM was decoded)

1. `peek <addr> <len>` dumps memory as words (word loads required for ROM).
2. Convert hex dumps to `.byte` assembly, assemble with `xtensa-esp32s3-elf-as`,
   disassemble with `objdump -d` (toolchain in `ESP32fun/.tools/xtensa-esp-13.2.0_20240530`).
3. Crash frames → `xtensa-esp32s3-elf-addr2line -pfia -e build/esp32s3/firmware.elf <pcs>`
   against the *exact* elf of the crashing build.
4. Board attached to the dev node over native USB (`/dev/ttyACM0`); a pyserial helper
   (`bench/console.py`) sends commands and captures until the `fun>` prompt returns.
   A hung chip is recovered with `esptool --chip esp32s3 -p /dev/ttyACM0 run` (no manual
   reset needed).

---

## 14. The capture gate is BROKEN — hardware-verified bare-metal probe (done=1, 4096/4096)

**Status: gate broken.** `tools/funsdr-phy-probe.c` (v2, hardware-verified on the
bench board; build via `make probe`, flash via `make flash-probe`) brings the WDEV
dump engine up from a cold start on pure ESP32fun — no ESP-IDF, no libphy, no ROM
PHY-object reconstruction — and captures **4096/4096 non-sentinel words** into SRAM
Bank 1 (`0x3FCC0000`), at gain 65 and gain 20. The §12e blocker is resolved; the
six missing facts (all now documented in the probe header) were:

1. **SoC clock switch — `0x600C0060` SOC_CLK_SEL (bits [11:10]) = 1 (PLL).**
   ESP-ROM/ESP32fun leave `SYSTEM_SYSCLK_CONF_REG` at `0x000A8001` (XTAL, 20 MHz
   CPU/APB). The BB/AGC APB slave (`0x6001C000..0x6001CD0C`) is clock-gated and
   reads back `0x00000000` until the switch to 80 MHz. *This — not the Wi-Fi clock
   gates — was the dead APB that made every BB/AGC register write vanish.*
2. **WDEV dump clock — BIT(6) of `SYSCON_WIFI_CLK_EN_REG` (`0x60026014`).**
   `0x0078078F` (WIFI_BT_COMMON) leaves `0x60033d5c/0x60033d90` write-ignored;
   `0x007807CF` adds BIT(6) (WDEV) with the BT clocks (bits 11/12/16/17) off.
   Independently matches eSpDR's `SYSTEM_WIFI_CLK_EN_REG |= 1<<6` finding.
3. **`ROM_PHY_PARAM_ADDR` (`0x40006324`) takes the translated 1024-byte
   `phy_param` struct**, not the raw 128-byte init blob: Entry 0 of ESP-IDF's
   `esp32s3/phy_multiple_init_data.bin` (bytes 176..303), offsets decoded from
   `phy_init.o:register_chipv7_phy_init_param`; `phy_param[0x1f2]` = channel.
   All-zeros → `rom_set_chan_reg` prints `set_chan error! 0` (§7.4's symptom).
4. **BBPLL reg5 skip** — with USB alive (`phy_param[0x2a6] != 0`), libphy's
   `i2c_bbpll_set` skips the reg5 retrigger because it would kill the running
   480 MHz CPU/USB clock. The probe writes only bias regs 9/10 (block `0x66`).
5. **Gain-force sandwich** — `ROM_PBUS_WORKMODE` (`0x40005e2c`) resets
   `0x6001c02c` back to gain 50. So: force gain (+1 ms settle) *before*
   `prepare_rx_chain()` — this moves FE reg `0x600060c0` into live ADC mode
   (`0xF1E0F013/0xFE1F0C13`) — then force gain *again* after.
6. **Bank/IRAM collision** — on S3, IRAM = DRAM + `0x006F0000`. Bank 2 (own=4,
   `0x3FCD0000`) overlaps ESP32fun's `.text` at `0x403C8700` → granting own=4 with
   RUN locks the CPU's own code bank (IllegalInstruction / trap). **Bank 1
   (own=2, `0x3FCC0000`) is free under ESP32fun and captures cleanly.** The old
   `0x3FCD0000` bank choice mapped straight onto the running firmware.

**Sample format** (`DUMP_LANE_REG 0x60033d90 = 0x000c2040`): each word = two
10-bit two's-complement samples, I = [9:0], Q = [19:10]; bits [27:20] echo the
active RX gain index (0x41=65, 0x14=20). HW RX DC-cal is skipped, so a static DC
offset remains; `remove_dc_offset()` subtracts the per-capture rounded mean and
emits zero-mean packed int16 (Q<<16 | I).

**eSpDR cross-reference** (`eSpDR-main/`, h0m3us3r): the alternative bare-metal
route — link vendor `libphy.a` + `register_chipv7_phy(PHY_RF_CAL_FULL, empty cal
record)` + 5 hook stubs (`phy_enter/exit_critical`, `phy_printf`,
`coex_pti_print`, `esp_timer_get_time`). Its register map, the `0x60033d90`
byte-selector write, and the RX bring-up order agree with the probe. Kept as
reference especially for **LO modes 5/6** (`eSpDR-main/docs/LO-EXTENSION.md`) —
the path to tuning below the Wi-Fi band (LoRa sub-GHz coverage).

**Next:** fold the probe sequence into the FunSDR firmware (`sdr_radio.c`), then
RF sensitivity / 80-entry RX gain LUT (`gen_rx_gain_table` + `wr_rx_gain_mem`),
channel tuning ch1–13 (`sdm_digits`), the WDEV rate divider, and the sub-GHz LO
plan.

---

*Generated during the FunSDR bench sessions. Patch chain 0001→0018 applied in order on
the user's tree; baseline tag `v0.1-baseline` = commit `4e2d500`.*