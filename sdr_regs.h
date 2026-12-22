/*
 * FunSDR — S3 dump-engine / baseband / RF-PLL register definitions, plus the
 * internal state and helpers shared by sdr_radio.c / sdr_rx.c / sdr_tx.c /
 * sdr_tune.c (the esp_sdr_priv.h equivalent; PLAN.md 4.1 maps that file here).
 *
 * Every register and constant carries its source: either the ESPARGOS esp-sdr
 * documentation (docs/how-it-works.md, per-chip register table, main/targets/
 * esp32s3/receiver.c — GPL-3.0) or NoModem components/esp_sdr (esp_sdr_priv.h,
 * esp_sdr.c, esp_sdr_rx.c, esp_sdr_tx.c and upstream rx_lo.h — AGPL-3.0/GPL-
 * 3.0). Register names are those of the reference projects; Espressif does not
 * document any of this hardware.
 *
 * Part of FunSDR (AGPL-3.0-or-later). Contains ported code from NoModem
 * (AGPL-3.0) and ESPARGOS esp-sdr (GPL-3.0).
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "esp32fun.h"   /* FUN_REG(), fun_cycle_count(), fun_cpu_mhz(), fun_printf() */
#include "funsdr.h"     /* SDR_BANK_ADDR, word layout, error codes */
#include "sdr.h"        /* public API + build-time knobs */
#include "sdr_rom.h"    /* ROM PHY table: ROM_PBUS_*, ROM_CHIP_I2C_*, ROM_*_CRITICAL_PHY */

/* Build-time knobs (FUNSDR_SDR_LOGS, FUNSDR_SDR_UNVERIFIED_ROM and the four
 * FUNSDR_ROM_* bisection knobs, FUNSDR_SDR_RX_GAIN_FORCE) live in sdr.h —
 * they are public build configuration, printed by the boot banner and the
 * `config` console command. */

/* ---- Wi-Fi module clock/reset (syscon block) ------------------------------
 * The missing bring-up step from the first bench crashes: with the module
 * clock off, the analog domain is unclocked -- chip-i2c reads return garbage
 * and the ROM PHY tables misbehave (LoadProhibited crashes at boot).
 *
 * Provenance: ESP-IDF v5.3.1 OPEN-SOURCE HAL (Apache-2.0), no guessing:
 *   - components/hal/esp32s3/include/hal/clk_gate_ll.h:
 *       periph_ll_wifi_module_enable_clk_clear_rst() =
 *         DPORT_SET_PERI_REG_MASK(SYSTEM_WIFI_CLK_EN_REG, SYSTEM_WIFI_CLK_WIFI_EN_M)
 *         DPORT_CLEAR_PERI_REG_MASK(SYSTEM_CORE_RST_EN_REG, 0)  (a no-op write)
 *   - components/soc/esp32s3/include/soc/syscon_reg.h:
 *       SYSTEM_WIFI_CLK_EN_REG = SYSCON_WIFI_CLK_EN_REG = SYSCON base (0x60026000) + 0x14
 *       SYSTEM_CORE_RST_EN_REG = SYSCON_WIFI_RST_EN_REG = base + 0x18
 *       Wi-Fi/BT common modem clock mask: SYSTEM_WIFI_CLK_WIFI_BT_COMMON_M =
 *       0x78078F (components/soc/esp32s3/.../syscon_reg.h). This is what
 *       esp_phy_common_clock_enable() sets FIRST inside IDF's esp_phy_enable();
 *       it clocks the WDEV (Wi-Fi MAC) block at 0x60033xxx where the dump
 *       engine lives. An earlier guess here used bit 6 from the IDF "Mask for
 *       all Wifi clock bits, 6" comment, but SYSTEM_WIFI_CLK_WIFI_EN is 0x0 on
 *       S3 (the field was removed) -- bit 6 is NOT a Wi-Fi clock bit, so the
 *       modem clocks were never enabled and the dump engine's RUN write
 *       bus-stalled (WDEV unclocked, MAC<->BB handshake never completes).
 *       Register default 0xfffce030 leaves the 0x78078F bits clear.
 *       Reset bits: WIFIBB=BIT(0), FE=BIT(1), WIFIMAC=BIT(2); default 0x0.
 *   - zsdr (esp-sdr-zephyr) CONFIG_ZSDR_PHY_ONLY radio_up() calls exactly
 *     this before esp_phy_enable() -- the same vendor sequence NoModem got
 *     from the IDF wifi driver. */
#define SDR_SYSCON_WIFI_CLK_EN_REG  FUN_REG(0x60026014u)
#define SDR_SYSCON_WIFI_RST_EN_REG  FUN_REG(0x60026018u)
#define SDR_WIFI_CLK_MASK           0x78078Fu  /* SYSTEM_WIFI_CLK_WIFI_BT_COMMON_M */
#define SDR_WIFI_RST_MASK           0x7u   /* WIFIBB | FE | WIFIMAC */

/* ---- Conditional logging (default off; -DFUNSDR_SDR_LOGS=1 to enable) ---- */

#if FUNSDR_SDR_LOGS
#define SDR_LOGI(...) fun_printf("[sdr] " __VA_ARGS__)
#define SDR_LOGW(...) fun_printf("[sdr] " __VA_ARGS__)
#define SDR_LOGE(...) fun_printf("[sdr] " __VA_ARGS__)
#else
#define SDR_LOGI(...) ((void)0)
#define SDR_LOGW(...) ((void)0)
#define SDR_LOGE(...) ((void)0)
#endif

/* ---- Dump engine, receive side -------------------------------------------
 * Undocumented Wi-Fi MAC debug path. All four facts below are the ESP32-S3 row
 * of the ESPARGOS per-chip register table (docs/how-it-works.md) and match
 * NoModem esp_sdr_priv.h; the bit recipe of the capture sequence is the one
 * coded in ESPARGOS main/targets/esp32s3/receiver.c.
 */

#define SDR_DUMP_CTRL_REG FUN_REG(0x60033d5cu)

#define SDR_DUMP_CTRL_RUN       0x80000000u /* bit 31: enable */
#define SDR_DUMP_CTRL_TRIGGER   0x00080000u /* bit 19: write 1 then 0 to start */
#define SDR_DUMP_CTRL_DONE      0x00040000u /* bit 18: set by hardware when finished */
#define SDR_DUMP_CTRL_RING      0x00020000u /* bit 17: circular mode (not used here) */
#define SDR_DUMP_CTRL_16MSPS    0x00010000u /* bit 16: 16 MS/s hardware path */
#define SDR_DUMP_CTRL_40MSPS    0x00008000u /* bit 15: half of the 80 MS/s native clock */
#define SDR_DUMP_CTRL_COUNT_M   0x00003fffu /* bits 13:0: word count */

/* Snapshot word count limit. 16380 is the characterized maximum of the
 * ESPARGOS S3 receiver (IQ_WORDS) and fits the 14-bit count field above;
 * 16384 (SDR_CAPTURE_MAX) would set bit 14, which NoModem identifies as the
 * ring/wide flag. */
#define SDR_CAPTURE_COUNT_MAX 16380u

/* Lane selector: four 6-bit fields on internal debug sources 0..3 = receive
 * I/Q (ESPARGOS how-it-works.md step 4; NoModem DUMP_CONFIG_IQ). */
#define SDR_DUMP_LANE_REG  FUN_REG(0x60033d90u)
#define SDR_DUMP_LANE_IQ   0x000c2040u /* 0 | 1<<6 | 2<<12 | 3<<18 */

/* SRAM owner: decides whether the CPU or the dump/DAC engine may use the
 * 0x3fcd0000 bank (ESPARGOS S3 row: "0x600c101c"; receiver.c writes
 * (owner & ~15u) | 4u for this bank and restores the saved value). While the
 * engine owns the bank, CPU reads return garbage and writes are lost. */
#define SDR_SRAM_OWNER_REG  FUN_REG(0x600c101cu)
#define SDR_SRAM_OWNER_M    0x0000000fu
#define SDR_SRAM_OWNER_BANK 0x00000004u /* one-hot bit 2 -> 0x3fcd0000 (64 KiB) */

#define SDR_DUMP_TIMEOUT_US 20000u /* NoModem DUMP_TIMEOUT_US */

/* ---- Dump engine, DAC-side mirror (transmit) ------------------------------
 * NoModem esp_sdr_priv.h: the DAC trigger register sits 8 bytes above the dump
 * control register and has the same bit layout; the DAC runs at 80 MS/s, bit
 * 15 selects 80, absence of it = 40 MS/s. The DAC engine reads the SRAM bank
 * the owner register points at.
 */

#define SDR_DAC_TRIG_REG FUN_REG(0x60033d64u)
#define SDR_DAC_80MSPS   0x00008000u /* same bit position as DUMP_CTRL_40MSPS */

/* FunSDR fixes both directions' rates (sdr.h has no rate parameter):
 * RX snapshots at 16 MS/s (the NoModem LTE scanner's primary rate and the
 * ESPARGOS default profile), TX bursts at 40 MS/s (the NoModem LTE TX rate;
 * 16380 words = 409.5 us of RF). */
#define SDR_RX_RATE_HZ 16000000u
#define SDR_TX_RATE_HZ 40000000u

/* ---- Wi-Fi AGC readback ----------------------------------------------------
 * NoModem esp_sdr_priv.h (AGC_FORCE_REG) + ESPARGOS burst_gain.h
 * (BURST_GAIN_REG): forced index bits 31:24, force flag bit 23, largest
 * calibrated low-table index bits 14:8 (pinned there by the vendor gain-table
 * code during tuning). Indexes above 82 point at uncalibrated slots on S3
 * (ESPARGOS burst_gain.h: "maximum <= 82" for the S3).
 */
#define SDR_AGC_FORCE_REG      FUN_REG(0x6001c02cu)
#define SDR_AGC_FORCE_INDEX_M  0xff000000u
#define SDR_AGC_FORCE_FLAG     0x00800000u
#define SDR_AGC_GAIN_MAX_M     0x00007f00u
#define SDR_AGC_GAIN_MAX_VALID 82u

/* ---- Front end force-TX-on -------------------------------------------------
 * zsdr_priv.h (S3, CONFIG_ZSDR_RFTEST): "en sets the front end's force-TX-on
 * bit (0x60006000 bit 1)" — the register-level effect of librftest's
 * force_txon_mode(en, mode, ofs), which NoModem calls with (1,0,0) to make the
 * MAC enable TX without a frame and (0,0,0) to hand the front end back to RX.
 */
#define SDR_FE_TXON_REG FUN_REG(0x60006000u)
#define SDR_FE_TXON_BIT 0x00000002u

/* ---- RF PLL analog registers (chip-i2c) ------------------------------------
 * Layout from NoModem esp_sdr.c's verified fast-lock code (it saves/restores
 * these registers around the vendor tune) and upstream rx_lo.h:
 *   0x62: RFPLL cap codes — reg 1 and reg 2 (bit 4 of reg 2 is part of the cap
 *         value); reg 12 bits 3:2 report the VCO window (0 inside, 1 below,
 *         2 above; the PLL still locks ~12 MHz outside).
 *   0x63: RFPLL SDM word in regs 3, 4, 5, latched by reg 0: write 0x07, the
 *         three SDM bytes, then 0x17 (NoModem esp_sdr_pll_fast_restore).
 *   0x65: LO divider selector — reg 0, bit 4 selects the 5/6 divider path
 *         (rx_lo.h non-ESP32 branch: RX_LO_BLOCK 0x65, RX_LO_REG 0,
 *         RX_LO_MASK 0x10). One physical LO selector feeds both mixers.
 * Host 1 is the chip-i2c host the upstream helpers use on every non-ESP32
 * target (rx_lo.h RX_LO_HOST default).
 */
#define SDR_I2C_HOST 1u

#define SDR_RFPLL_BLOCK       0x62u
#define SDR_RFPLL_CAP1_REG    1u
#define SDR_RFPLL_CAP2_REG    2u
#define SDR_RFPLL_STATUS_REG  12u
#define SDR_RFPLL_STATUS_VCO  0x0cu
#define SDR_RFPLL_CALTRIG_REG 0u   /* RFPLL cal trigger (OPTIONB_CAPTURE C1: reg0 <- 6,5,5,6) */
#define SDR_RFPLL_CALDONE_REG 7u   /* RFPLL cal-done status (!=0 = cal complete, E8) */
#define SDR_RFPLL_PREW11_REG  11u  /* set_rfpll_freq pre-write: <-6 before SDM (E6) */

#define SDR_RFSDM_BLOCK     0x63u
#define SDR_RFSDM_LATCH_REG 0u
#define SDR_RFSDM_LATCH_WR  0x07u
#define SDR_RFSDM_LATCH_RD  0x17u
#define SDR_RFSDM_REG_LSB   3u /* byte order within regs 3/4/5 is TODO(hardware-validation) */
#define SDR_RFSDM_REG_MID   4u
#define SDR_RFSDM_REG_MSB   5u

#define SDR_LOSEL_BLOCK    0x65u
#define SDR_LOSEL_REG      0u
#define SDR_LOSEL_DIV56    0x10u

/* ---- LO plan and tuning timing (upstream rx_lo.h / NoModem esp_sdr.c) ------ */

/* The VCO does not reach below ~2130-2180 MHz, so below 2210 MHz the 5/6
 * divider path is always better: the PLL then runs at mhz * 1200 kHz. */
#define SDR_LO_DIVIDER_BELOW_MHZ 2210u

/* Default calibration channel for direct PLL tuning (NoModem CAL_CHANNEL_MHZ). */
#define SDR_CAL_CHANNEL_MHZ 2412u

/* Settling after a retune (PLL relock) and with the fast-lock cache. */
#define SDR_RETUNE_SETTLE_US   3000u
#define SDR_FASTLOCK_SETTLE_US 300u

/* Wi-Fi channel arithmetic check (NoModem is_channel()), used for the tune log;
 * ROM_MHZ2IEEE cross-checks it at runtime (CONFIRMED entry). */
bool sdr_is_wifi_channel(uint32_t mhz);

/* ---- Cycle-count timing (replaces esp_timer waits) ------------------------- */

static inline uint32_t sdr_cycles_per_us(void)
{
    return fun_cpu_mhz();
}

/* Bounded spin for the microseconds the reference code spends in
 * esp_rom_delay_us()/sdr_busy_wait_us(); wrap-safe via unsigned delta. */
static inline void sdr_busy_wait_us(uint32_t us)
{
    uint32_t span = us * fun_cpu_mhz();
    uint32_t start = fun_cycle_count();
    while ((uint32_t)(fun_cycle_count() - start) < span) {
    }
}

/* ---- ROM pbus/clock calls (CONFIRMED entries, shared by radio/rx/tx) -------
 * sdr_rom.h types the pbus xpd_* entries as void(void) because the one
 * argument they take (zsdr catalog: "unsigned en") rides in a register and is
 * ignored by a no-arg call. Re-type the pointer through uintptr_t — a direct
 * function-pointer cast would trip -Wcast-function-type under -Wextra. */
static inline void sdr_rom_call_u32(uintptr_t addr, uint32_t en)
{
    void (*fn)(uint32_t) = (void (*)(uint32_t))addr;
    fn(en);
}

static inline void sdr_xpd_rx_on(uint32_t en) { sdr_rom_call_u32((uintptr_t)ROM_PBUS_XPD_RX_ON, en); }
static inline void sdr_xpd_rx_off(void)       { ROM_PBUS_XPD_RX_OFF(); }
static inline void sdr_xpd_tx_on(uint32_t en) { sdr_rom_call_u32((uintptr_t)ROM_PBUS_XPD_TX_ON, en); }
static inline void sdr_xpd_tx_off(void)       { ROM_PBUS_XPD_TX_OFF(); }
static inline void sdr_set_rxclk(uint32_t en) { ROM_SET_RXCLK_EN(en); }
static inline void sdr_set_txclk(uint32_t en) { ROM_SET_TXCLK_EN(en); }

/* force_txon_mode(en,0,0) of librftest, at register level (zsdr: the front
 * end's force-TX-on bit is 0x60006000 bit 1). */
static inline void sdr_fe_txon(uint32_t en)
{
    if (en) SDR_FE_TXON_REG |= SDR_FE_TXON_BIT;
    else    SDR_FE_TXON_REG &= ~SDR_FE_TXON_BIT;
}

/* ---- Internal shared state (sdr_radio.c) ----------------------------------- */

extern bool     sdr_ready;         /* sdr_init() brought the radio up */
extern uint32_t sdr_freq_mhz;      /* current LO frequency, MHz */
extern int32_t  sdr_corr_ppb;      /* crystal correction in force, ppb */
extern uint32_t sdr_stat_captures; /* successful snapshots */
extern uint32_t sdr_stat_tx_bursts;/* completed TX bursts */
extern uint32_t sdr_stat_timeouts; /* dump/DAC engine timeouts */

/* ---- Internal shared state (sdr_rx.c) -------------------------------------- */

extern int32_t sdr_gain_index;  /* 0 = hardware AGC (auto), 1..82 = manual index */
extern int32_t sdr_gain_latched;/* gain index of the last capture's last word, -1 = none */

/* ---- Internal shared state (sdr_tx.c) -------------------------------------- */

extern uint32_t sdr_dac_saved_owner; /* SRAM owner value saved at dac_begin */

/* ---- sdr_tune.c: LO/PLL programming ---------------------------------------- */

/* Tune the LO to sdr_freq_mhz (plus the crystal correction); lock-free,
 * single-threaded firmware. */
void sdr_tune(void);
/* True when the 5/6 LO divider path is in force at sdr_freq_mhz. */
bool sdr_lo_divided(void);
/* Select normal / 5-6-divided LO mode (chip-i2c 0x65:0 bit 4); takes the PHY
 * critical section itself. */
void sdr_lo_select(bool divided);
/* RFPLL status: true when the VCO is inside its window (0x62:12 bits 3:2). */
bool sdr_pll_in_window(void);
/* PLL setting in whole kHz above base_khz for want_hz, with the crystal
 * correction folded in; *exact_hz receives the unrounded target (the
 * esp_sdr_pll_khz() form, kept verbatim). */
int32_t sdr_pll_khz(uint64_t want_hz, uint32_t base_khz, int64_t *exact_hz);
/* Fast-lock cache (per-frequency RFPLL register snapshots). */
void sdr_fastlock_reset(void);
void sdr_fastlock_enable(int on);
int  sdr_fastlock_is_on(void);
uint32_t sdr_retune_settle_us(void);
int  sdr_pll_fast_restore(uint32_t mhz);
void sdr_pll_prof_save(uint32_t mhz);
/* Seed the PLL model from the analog state the ROM PHY init left behind. */
void sdr_pll_seed(void);
/* Bench-verified manual RFPLL programming (Option C): the vendor's exact
 * fractional-N synthesis + cal trigger + cal-done poll over the ROM chip-i2c
 * bridge only (no libphy). Returns true if RFPLL cal completed. sdr_tune.c. */
bool sdr_rfpll_program(uint32_t mhz);

/* ---- sdr_rx.c: receive front end ------------------------------------------- */

/* Front end to RX after a tuning change (retune) or a transmission (resume);
 * settle_us spins before returning. */
void sdr_rx_front_end(bool retune, uint32_t settle_us);
void sdr_rx_prepare(void);
void sdr_rx_resume(void);
/* sdr.h sdr_set_rx_gain_index() implementation; defined in sdr_rx.c because it
 * touches the gain state and the forced-index readback register. */
int  sdr_rx_set_gain(uint8_t index);

/* ---- sdr_tx.c: transmit front end ------------------------------------------ */

/* Front end to TX (workmode, RX off, TX on, force-TX-on). */
void sdr_tx_front_end(bool retune);
/* Begin a DAC session (front end + settle, saves the SRAM owner). */
int  sdr_dac_begin(void);
/* Stop playback, restore the owner, back to RX. */
void sdr_dac_end(void);
/* Arm, trigger and wait for one DAC pass over the SDR_BANK_ADDR bank; call
 * with the bank packed and CPU-owned. Returns FUNSDR_OK or FUNSDR_ETIMEOUT. */
int  sdr_dac_fire(uint32_t words);
