/*
 * FunSDR — hardware-verified PHY bring-up + Bank-1 snapshot capture.
 *
 * Direct port of tools/funsdr-phy-probe.c (probe v3) into the firmware.
 * Probe v3 is the corrected RX-chain bring-up that produced live IQ on
 * real silicon (ESP32-S3 QFN56 rev v0.2, verified on both bench chips):
 * the earlier "diffs=0" capture was a bring-up bug, not hardware. The
 * fixes encoded here are the exact clock-gating sequence, the CI2C reset +
 * BBPLL bias-before-cal ordering, the corrected RFPLL SDM word, the 80-entry
 * Wi-Fi RX gain LUT loaded through g_phyFuns[0x2C], and the PBUS force-mode
 * RX power-up sequence.
 *
 * Every register write, ordering constraint and delay here is the probe's
 * verified form. The only deliberate substitutions vs. the probe:
 *   - chip-i2c goes through the ROM bridge under the PHY critical section
 *     (firmware idiom from sdr_tune.c) instead of raw 0x6000E0xx writes;
 *   - the g_phyFuns pointer (0x3fcef3d4, inside the stack region) is read
 *     ONCE after ROM init at shallow depth and cached in a static, so it is
 *     never dereferenced from a deep call path;
 *   - the legacy sdr_rfpll_program()/sdr_pll_in_window() in sdr_tune.c are
 *     NOT used here: the probe's SDM formula (x = 4000*mhz - 32*120000) and
 *     reg7 bit-1 lock indicator supersede them for the PHY path.
 *
 * Provenance: ESP-IDF soc/syscon_reg.h + phy_init.c, esp32s3
 * phy_multiple_init_data.bin (Entry 0), Espressif libphy.a (php_init.o
 * register_chipv7_phy, phy_rfpll.o chip_v7_set_chan / rfpll_cap_init_cal,
 * phy_reg.o ram_bb_reg_init, phy_feature.o phy_chan_dump_cfg, phy_i2c.o
 * i2c_bbpll_set / phy_get_i2c_data, phy_rx_gain.o gen_rx_gain_table),
 * NoModem/esp-sdr + h0m3us3r/eSpDR WDEV dump recipe, ESP32-S3 rev v0.2
 * boot ROM entry points. See the probe header for the full list of
 * hardware findings this encodes.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

#include "sdr_phy.h"
#include "sdr_regs.h" /* esp32fun.h + funsdr.h + sdr.h + sdr_rom.h + dump regs */

/* ---- Verified-by-probe registers not yet promoted into sdr_regs.h --------
 * (sdr_regs.h already covers the dump engine, SRAM owner, AGC force, RFPLL
 *  SDM/RFPLL blocks and the ROM pbus/clock wrappers; these are the rest.) */

/* SYSTEM_SYSCLK_CONF 0x600C0060: SOC_CLK_SEL [11:10] — 0=XTAL (esp32fun's
 * boot state, 20 MHz CPU/APB, BB/AGC window 0x6001Cxxx clock-gated dead),
 * 1=PLL_CLK (80 MHz). The whole bring-up depends on this switch. */
#define SDR_PHY_SYSCLK_CONF_REG FUN_REG(0x600c0060u)
/* 0x6002600C bit 1: phy_wifi_enable_set(1) (libphy phy_reg.o). */
#define SDR_PHY_WIFI_BB_CFG_REG FUN_REG(0x6002600cu)
/* 0x60026010 bit 17: rx_11b_opt (libphy phy_reg.o). */
#define SDR_PHY_WIFI_CFG2_REG   FUN_REG(0x60026010u)
/* RTC digital power: bit 17 = WIFI_FORCE_PD, 0x60008094 bit 28 = FORCE_ISO. */
#define SDR_PHY_RTC_DIG_PWC_REG FUN_REG(0x60008090u)
#define SDR_PHY_RTC_DIG_ISO_REG FUN_REG(0x60008094u)
/* RTC analog/clock config written BEFORE the sysclk switch (probe STEP 1):
 * 0x60008034 bit 18 cleared then 0xF8400000 set; 0x60008000 = 0x1C008080;
 * 0x60008074 = 0x30C8069C. */
#define SDR_PHY_RTC_ANA_CONF_REG FUN_REG(0x60008034u)
#define SDR_PHY_RTC_OPTIONS0_REG FUN_REG(0x60008000u)
#define SDR_PHY_RTC_CLK_CONF_REG FUN_REG(0x60008074u)
/* ram_bb_reg_init / phy_chan_dump_cfg direct-APB writes (probe STEP 4). */
#define SDR_PHY_BB_C400_REG     FUN_REG(0x6001c400u) /* |= 0x6000 */
#define SDR_PHY_BB_CC48_REG     FUN_REG(0x6001cc48u) /* = 0x170433af */
#define SDR_PHY_BB_TOP_REG      FUN_REG(0x6001cd0cu) /* = 0x117 */
/* Probe STEP 4 BB/AGC/FE direct-APB window. */
#define SDR_PHY_BB_C0D0_REG     FUN_REG(0x6001c0d0u)
#define SDR_PHY_BB_C01C_REG     FUN_REG(0x6001c01cu)
#define SDR_PHY_BB_C034_REG     FUN_REG(0x6001c034u)
#define SDR_PHY_BB_C080_REG     FUN_REG(0x6001c080u)
#define SDR_PHY_BB_C11848_REG   FUN_REG(0x60011848u)
#define SDR_PHY_FE_607C_REG     FUN_REG(0x6000607cu)
#define SDR_PHY_AGC_C13C_REG    FUN_REG(0x6001c13cu)
/* Live ADC/FE status window (probe STEP 5 readback). */
#define SDR_PHY_FE_ADC_REG      FUN_REG(0x600060c0u)
/* 0x6001c0a4: AGC-window readback the probe prints after reg_init. */
#define SDR_PHY_AGC_C0A4_REG    FUN_REG(0x6001c0a4u)
/* 0x60026018: SYS_WIFI_RST (probe [1] readback). sdr_regs.h's
 * SDR_SYSCON_WIFI_RST_EN_REG is a different bit; use the probe's window. */
#define SDR_PHY_WIFI_RST_REG    FUN_REG(0x60026018u)
/* FE/PBUS/RXCLK control window (probe STEP 4 + RX bring-up). */
#define SDR_PHY_FE_RXCLK_REG    FUN_REG(0x60006100u) /* bits 17 & 20 */
#define SDR_PHY_PBUS_CTRL_REG   FUN_REG(0x60006104u) /* bit 0 = SW force */
#define SDR_PHY_PBUS_MODE_REG   FUN_REG(0x6000610cu) /* bit 27: 0=SW, 1=HW */
#define SDR_PHY_FE_TXRX_REG     FUN_REG(0x60006110u) /* |= 0x01000000 */
/* PBUS readback bus 0..5 (probe [RX] readback). */
#define SDR_PHY_PBUS_RB0_REG    FUN_REG(0x60006118u)
#define SDR_PHY_PBUS_RB1_REG    FUN_REG(0x6000611cu)
#define SDR_PHY_PBUS_RB2_REG    FUN_REG(0x60006120u)
#define SDR_PHY_PBUS_RB3_REG    FUN_REG(0x60006124u)

/* Chip-i2c master control (probe STEP 2): 0x6000E130 bit 17 pulsed during
 * PHY init; 0x6000E048 [16:4] = 0x1fe00 sets the i2c clock divider. */
#define SDR_PHY_CI2C_RST_REG     FUN_REG(0x6000e130u)
#define SDR_PHY_CI2C_CLK_DIV_REG FUN_REG(0x6000e048u)

/* SYSCON_WIFI_CLK_EN 0x60026014: the 0x78078F mask leaves the WDEV write
 * ignored; BIT(6) enables the Wi-Fi (WDEV) clock without pulling in BT. */
#define SDR_PHY_CLK_WDEV_BIT (1u << 6)

/* chip-i2c blocks (probe host map, libphy phy_debug.o:phy_i2c_check):
 * 0x62/0x63/0x64 -> host 1, everything else -> host 0. */
#define SDR_PHY_BBPLL_BLOCK 0x66u
#define SDR_PHY_BBPLL_HOST  0u
#define SDR_PHY_BBTOP_BLOCK 0x67u
#define SDR_PHY_BIAS_BLOCK  0x6au

/* DRAM word 0x3FCEF3D4 holds the pointer to the ROM g_phyFuns[] method
 * table (main.c's experiment section calls it the "PHY object"). It sits
 * INSIDE the stack region (0x3fcee700..0x3fcf0700), so it is read ONCE
 * right after ROM init at shallow depth and cached — never dereferenced
 * from a deep call path. funs[0x2C/4] = wr_rx_gain_mem (0x400381d8),
 * funs[0x1A8/4] = pbus_wr. */
#define SDR_PHY_G_FUNS_PTR_ADDR 0x3fcef3d4u

/* SRAM owner 0x600c101c bits[3:0]: bit 1 (=2) grants Bank 1 (0x3fcc0000)
 * to the dump engine. Bank 2 (bit 2) collides with the firmware .text. */
#define SDR_PHY_OWNER_BANK1 2u

/* Raw-word sentinel: the bank is pre-filled with this so "engine wrote
 * nothing" is distinguishable from "engine wrote zeros". */
#define SDR_PHY_SENTINEL 0xa5a0055au

/* rom_phy_param_addr(void *) — stores the 1024-byte phy_param struct
 * pointer that ROM PHY wakeup/reg-init dereferences. NOT in sdr_rom.h
 * yet: passing the 128-byte init file (or all zeros) makes the ROM print
 * "set_chan error! 0" and leave the RF chain dead (probe finding #3).
 * Defined locally to avoid clashing with main.c's experiment-section
 * macro of the same address. */
typedef void (*sdr_phy_rom_param_t)(void *param);
#define SDR_PHY_ROM_PARAM_ADDR ((sdr_phy_rom_param_t)0x40006324u)

/* The PHY init entries below are listed in sdr_rom.h as UNVERIFIED (plain
 * addresses); the probe called every one of them on real hardware with
 * these exact signatures, so they are typed locally here. main.c's
 * experiment section keeps its own local copies — nothing is shared. */
typedef void     (*sdr_phy_rom_void_t)(void);
typedef void     (*sdr_phy_rom_u32_t)(uint32_t);
typedef uint32_t (*sdr_phy_rom_bbpllcal_t)(uint32_t arg);
#define SDR_PHY_ROM_I2CMST_REG_INIT ((sdr_phy_rom_void_t)0x40006000u)
#define SDR_PHY_ROM_WARMUP_INIT     ((sdr_phy_rom_void_t)0x40006348u)
#define SDR_PHY_ROM_REG_INIT        ((sdr_phy_rom_void_t)0x40006330u)
#define SDR_PHY_ROM_BBPLL_CAL       ((sdr_phy_rom_bbpllcal_t)0x4000630cu)
#define SDR_PHY_ROM_FE_REG_INIT     ((sdr_phy_rom_void_t)0x40006018u)
#define SDR_PHY_ROM_AGC_REG_INIT    ((sdr_phy_rom_void_t)0x40006024u)
#define SDR_PHY_ROM_BB_REG_INIT     ((sdr_phy_rom_void_t)0x40006030u)
/* RX bring-up ROM helpers (probe v3, hardware-verified on both chips):
 * 0x40035b28 pbus readback, 0x40035d60 pbus DC-offset load,
 * 0x40035dc4 FE RXCLK cfg (0x60006100 bits 17 & 20). */
typedef void     (*sdr_phy_pbus_wr_t)(uint32_t, uint32_t, uint32_t);
typedef uint32_t (*sdr_phy_pbus_rd_t)(uint32_t, uint32_t);
typedef void     (*sdr_phy_pbus_dco_t)(const uint16_t *);
typedef void     (*sdr_phy_wr_gain_t)(uint32_t, uint32_t, uint32_t);
#define SDR_PHY_ROM_PBUS_RD       ((sdr_phy_pbus_rd_t)0x40035b28u)
#define SDR_PHY_ROM_PBUS_DCO      ((sdr_phy_pbus_dco_t)0x40035d60u)
#define SDR_PHY_ROM_FE_RXCLK_CFG  ((sdr_phy_rom_u32_t)0x40035dc4u)

/* ---- Module state ---------------------------------------------------------- */

static bool     sdr_phy_state_up;
static bool     sdr_phy_state_locked;
static uint32_t sdr_phy_state_mhz;
static uint8_t  sdr_phy_param[1024];
/* Cached g_phyFuns[] method table (see SDR_PHY_G_FUNS_PTR_ADDR). Set once
 * in STEP 2 right after ROM init; used by the RX gain LUT + PBUS bring-up. */
static const uint32_t *sdr_phy_g_funs;

/* ---- chip-i2c helpers (ROM bridge, firmware idiom from sdr_tune.c) ---------
 * The probe wrote the chip-i2c master registers (0x6000E000 + 4*host)
 * directly; the firmware's bench-verified form goes through the ROM
 * chip-i2c functions under the PHY critical section. Same bridge, same
 * host map (0x62/0x63/0x64 -> host 1, everything else -> host 0). */

static void sdr_phy_ci2c_w(uint32_t blk, uint32_t host, uint32_t reg, uint32_t val)
{
    ROM_ENTER_CRITICAL_PHY();
    ROM_CHIP_I2C_WRITEREG(blk, host, reg, val);
    ROM_EXIT_CRITICAL_PHY();
}

static uint32_t sdr_phy_ci2c_r(uint32_t blk, uint32_t host, uint32_t reg)
{
    return ROM_CHIP_I2C_READREG(blk, host, reg);
}

/* Read-modify-write of bit field [msd:shift] (vendor i2c_bbpll_set form). */
static uint32_t sdr_phy_ci2c_wmask(uint32_t blk, uint32_t host, uint32_t reg,
                                   uint32_t msd, uint32_t shift, uint32_t val)
{
    uint32_t old   = sdr_phy_ci2c_r(blk, host, reg);
    uint32_t field = ((1u << (msd - shift + 1u)) - 1u) << shift;
    uint32_t nw    = (old & ~field) | ((val << shift) & field);
    sdr_phy_ci2c_w(blk, host, reg, nw);
    return nw;
}

/* Auto-host wrappers (the probe's ci2c_w/r/wmask derive host from the
 * block): 0x62/0x63/0x64 (RFPLL/RFSDM) -> host 1, everything else -> 0. */
static uint32_t sdr_phy_ci2c_host(uint32_t blk)
{
    return (blk >= 0x62u && blk <= 0x64u) ? 1u : 0u;
}
static void sdr_phy_ci2c_wa(uint32_t blk, uint32_t reg, uint32_t val)
{ sdr_phy_ci2c_w(blk, sdr_phy_ci2c_host(blk), reg, val); }
static uint32_t sdr_phy_ci2c_ra(uint32_t blk, uint32_t reg)
{ return sdr_phy_ci2c_r(blk, sdr_phy_ci2c_host(blk), reg); }
static uint32_t sdr_phy_ci2c_wma(uint32_t blk, uint32_t reg,
                                 uint32_t msd, uint32_t shift, uint32_t val)
{ return sdr_phy_ci2c_wmask(blk, sdr_phy_ci2c_host(blk), reg, msd, shift, val); }

/* ---- phy_param (esp-idf Entry 0 translation) --------------------------------
 * Entry 0 of esp32s3/phy_multiple_init_data.bin (bytes 176..303), decoded
 * from libphy.a phy_init.o:register_chipv7_phy_init_param. 128 bytes
 * exactly (the probe's first paste carried a 129th padding byte). */
static const uint8_t sdr_phy_init_data_0[128] = {
    0x00, 0x00, 0x50, 0x50, 0x50, 0x4c, 0x4c, 0x48,
    0x4c, 0x48, 0x48, 0x44, 0x4a, 0x46, 0x46, 0x42,
    0x00, 0xff, 0x01, 0x46, 0x46, 0x46, 0x46, 0x46,
    0x46, 0x46, 0x46, 0x46, 0x46, 0x46, 0x46, 0x46,
    0xff, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40,
    0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0xff, 0x40,
    0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40,
    0x40, 0x40, 0x40, 0x40, 0xff, 0x40, 0x40, 0x40,
    0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x5d
};

/* phy_i2c.o:phy_get_i2c_data() i2c_init_data[20] -> phy_param[189..208],
 * consumed by ROM phy_i2c_init1 (0x40037600) during WAKEUP_INIT:
 *   [189..198] -> 0x6B regs {1,2,3,4,5,6,7,8,10,11}
 *   [199..204] -> 0x62 regs {3,8,10,9,4,0}  (RFPLL analog trim)
 *   [205]      -> 0x63 reg  {1}             (RFSDM)
 *   [206..207] -> 0x64 regs {8,4}
 *   [208]      -> 0x67 reg  {2}             (BBTOP)
 * Missing these leaves the RFPLL/BBTOP bias defaults unset — one of the
 * diffs=0 root causes (probe v3). */
static const uint8_t sdr_phy_i2c_init_data[20] = {
    0x1B, 0x77, 0x08, 0xA4, 0x0A, 0x08, 0x5F, 0x0A, 0x74, 0x05,
    0x7F, 0x00, 0xF0, 0x02, 0x3F, 0xA8, 0xF3, 0x91, 0x44, 0x26
};

static void sdr_phy_build_param(uint8_t *p, unsigned chan)
{
    for (unsigned i = 0; i < 1024u; i++) p[i] = 0u;
    p[242] = sdr_phy_init_data_0[0];
    p[243] = sdr_phy_init_data_0[1];
    for (unsigned i = 0; i < 14u; i++) p[244u + i] = sdr_phy_init_data_0[2u + i];
    p[260] = sdr_phy_init_data_0[18];
    for (unsigned i = 0; i < 9u; i++) p[0x105u + i] = sdr_phy_init_data_0[61u + i];
    p[0x118] = sdr_phy_init_data_0[71];
    p[0x119] = sdr_phy_init_data_0[70];
    p[0x11a] = sdr_phy_init_data_0[72];
    p[0x11c] = sdr_phy_init_data_0[74];
    p[0x11d] = sdr_phy_init_data_0[73] & 0x7fu;
    p[0x11e] = sdr_phy_init_data_0[75];
    p[0x11f] = sdr_phy_init_data_0[76];
    p[0x1f2] = (uint8_t)chan; /* initial channel for rom_set_chan_reg */
    for (unsigned i = 0; i < 20u; i++) p[189u + i] = sdr_phy_i2c_init_data[i];
    p[0x20d] = 0u; /* explicit: consumed by rom_set_chan_reg */
}

/* ---- RFPLL fractional-N SDM + VCO cap calibration (probe v3) --------------- */

/* RFPLL SDM divider for 40 MHz XTAL (libphy phy_rfpll.o:rfpll_set_freq).
 * CORRECTED formula (the old probe + sdr_tune.c used 500*mhz and produced a
 * wrong LO): x = 4000*mhz - 32*120000. For ch 1 (2412 MHz) -> {0x30,0x66,
 * 0x66}, verified on both bench chips. */
static void sdr_phy_sdm_digits(uint32_t mhz, uint8_t b[3])
{
    int d  = 40 * 3000;                                  /* 120000 */
    int x  = (int)(4000u * mhz) - 32 * d;
    int q0 = x / d;
    b[0] = (uint8_t)q0;
    int a8 = (int)((unsigned)(x - (q0 & 0xff) * d) << 8);
    int q1 = a8 / d;
    b[1] = (uint8_t)q1;
    int q2 = (int)((unsigned)(a8 - (q1 & 0xff) * d) << 8) / d;
    b[2] = (uint8_t)q2;
}

/* Read 9-bit RFPLL VCO cap code per phy_rfpll.o:read_pll_cap(). */
static uint16_t sdr_phy_rfpll_read_cap(void)
{
    uint32_t lo = sdr_phy_ci2c_ra(SDR_RFPLL_BLOCK, 5u) & 0xffu;
    uint32_t hi = (sdr_phy_ci2c_ra(SDR_RFPLL_BLOCK, 7u) >> 2) & 1u; /* reg7 BIT(2) */
    return (uint16_t)((hi << 8) | lo);
}

/* Write 9-bit RFPLL VCO cap code per phy_rfpll.o:ram_write_pll_cap(). */
static void sdr_phy_rfpll_write_cap(uint16_t cap)
{
    sdr_phy_ci2c_wa(SDR_RFPLL_BLOCK, 1u, cap & 0xffu);
    sdr_phy_ci2c_wma(SDR_RFPLL_BLOCK, 2u, 4u, 4u, (cap >> 8) & 1u);
}

/* Fine-center the RFPLL cap code around the auto-cal result, matching
 * phy_rfpll.o:rfpll_cap_init_cal(). Returns (cap0 << 16) | final_cap. */
static uint32_t sdr_phy_rfpll_cap_init_cal(void)
{
    uint16_t cap0 = sdr_phy_rfpll_read_cap();
    sdr_phy_ci2c_wma(SDR_RFPLL_BLOCK, 11u, 6u, 6u, 1u); /* override via reg1/reg2[4] */

    uint16_t sum = 0u;
    unsigned cnt = 0u;
    for (unsigned pass = 0u; pass < 2u; pass++) {
        for (uint16_t d = 1u; d <= 10u; d++) {
            /* pass 0 scans cap0, cap0-1, ..., cap0-9; pass 1 scans cap0+1..+10 */
            uint16_t c = (pass == 0u) ? (uint16_t)(cap0 + 1u - d) : (uint16_t)(cap0 + d);
            sdr_phy_rfpll_write_cap(c);
            sdr_busy_wait_us(5u);
            uint32_t st = (sdr_phy_ci2c_ra(SDR_RFPLL_BLOCK, 12u) >> 2) & 3u;
            if (st == 0u) {
                sum = (uint16_t)(sum + c);
                cnt++;
            } else if (cnt != 0u) {
                break;
            }
        }
    }
    uint16_t final_cap = (cnt != 0u) ? (uint16_t)(sum / cnt) : cap0;
    sdr_phy_rfpll_write_cap(final_cap);
    sdr_busy_wait_us(5u);
    return ((uint32_t)cap0 << 16) | final_cap;
}

/* Configure the RFPLL to `mhz` (probe v3 tune_rfpll_mhz). Combines
 * phy_i2c_init2 defaults + set_rfpll_freq (wmask-based, NOT raw writes —
 * those clobber adjacent control bits) + write_rfpll_sdm + restart_cal +
 * wait_rfpll_cal_end + rfpll_cap_init_cal. Returns the lock state (reg7
 * bit 1). sdm[3] receives the SDM word; cap_out the (cap0<<16)|final pair;
 * poll_out the cal-done poll iteration count. */
static bool sdr_phy_tune_rfpll(uint32_t mhz, uint8_t sdm[3],
                               uint32_t *cap_out, int *poll_out)
{
    sdr_phy_sdm_digits(mhz, sdm);

    /* Defaults from phy_i2c.o:phy_i2c_init2 */
    sdr_phy_ci2c_wa(SDR_RFPLL_BLOCK, 0u,  0xA8u);
    sdr_phy_ci2c_wa(SDR_RFPLL_BLOCK, 11u, 0x48u);
    sdr_phy_ci2c_wa(SDR_RFPLL_BLOCK, 2u,  0x88u);

    /* Clear calibration/override bits per phy_rfpll.o:set_rfpll_freq */
    sdr_phy_ci2c_wma(SDR_RFPLL_BLOCK, 11u, 6u, 6u, 0u);
    sdr_phy_ci2c_wma(SDR_RFPLL_BLOCK, 2u,  7u, 7u, 0u);

    /* Load fractional-N SDM word per phy_rfpll.o:write_rfpll_sdm */
    sdr_phy_ci2c_wa(SDR_RFSDM_BLOCK, 0u, 0x07u);
    sdr_phy_ci2c_wa(SDR_RFSDM_BLOCK, 3u, sdm[0]);
    sdr_phy_ci2c_wa(SDR_RFSDM_BLOCK, 4u, sdm[1]);
    sdr_phy_ci2c_wa(SDR_RFSDM_BLOCK, 5u, sdm[2]);
    sdr_phy_ci2c_wa(SDR_RFSDM_BLOCK, 0u, 0x17u);

    /* Trigger PLL cal via bitfield toggles per phy_rfpll.o:restart_cal */
    sdr_phy_ci2c_wma(SDR_RFPLL_BLOCK, 0u, 6u, 6u, 1u);
    sdr_phy_ci2c_wma(SDR_RFPLL_BLOCK, 0u, 5u, 5u, 0u);
    sdr_phy_ci2c_wma(SDR_RFPLL_BLOCK, 0u, 5u, 5u, 1u);
    sdr_phy_ci2c_wma(SDR_RFPLL_BLOCK, 0u, 6u, 6u, 0u);

    /* Delay before polling reg 7 bit 1 per phy_rfpll.o:wait_rfpll_cal_end */
    int i;
    for (i = 0; i < 100; i++) {
        sdr_busy_wait_us(20u);
        if ((sdr_phy_ci2c_ra(SDR_RFPLL_BLOCK, 7u) >> 1) & 1u)
            break;
    }
    if (poll_out) *poll_out = i;
    if (cap_out)  *cap_out = sdr_phy_rfpll_cap_init_cal();

    return ((sdr_phy_ci2c_ra(SDR_RFPLL_BLOCK, 7u) >> 1) & 1u) != 0u;
}

/* ---- Wi-Fi RX gain LUT (probe v3 load_wifi_rx_gain_table) -------------------
 * Build and load the 80-entry Wi-Fi RX gain LUT into hardware gain memory
 * via the cached g_phyFuns[0x2C/4] (wr_rx_gain_mem), matching libphy
 * phy_rx_gain.o:gen_rx_gain_table()/wr_rx_gain_mem() and the trailing AGC
 * limit writes in set_rx_gain_table(). Uses nominal mid-scale DCO values
 * (I=0x105, Q=0x0D5) so uncalibrated entries do not drive the RX DC DAC to
 * the rail. Returns false when the method table is unavailable. */
static bool sdr_phy_load_rx_gain_lut(void)
{
    static const uint16_t base_bb[5]   = { 0u, 1u, 5u, 13u, 29u };
    static const uint8_t  rfrx_wifi[9] = {
        0xA0u, 0x84u, 0x86u, 0xE2u, 0xE8u, 0xD0u, 0xF4u, 0xF8u, 0xFEu
    };
    static const uint8_t  cnt_wifi[9]  = { 7u, 9u, 8u, 5u, 8u, 12u, 11u, 7u, 0u };
    static const uint8_t  off_wifi[9]  = { 0u, 0u, 0u, 0u, 0u,  0u,  4u, 8u, 10u };

    const uint32_t *funs = sdr_phy_g_funs;
    if (!funs || !funs[0x2Cu / 4u]) {
        fun_printf("[5] RXG ERROR: g_phyFuns[0x2C] unavailable\n");
        return false;
    }
    sdr_phy_wr_gain_t wr_mem = (sdr_phy_wr_gain_t)(uintptr_t)funs[0x2Cu / 4u];

    /* gen_rx_gain_table() writes entry idx=80 right before breaking on
     * bb>22, so size the packed buffer at 44 words (88 halfwords). */
    uint32_t table[44];
    for (unsigned i = 0; i < 44u; i++)
        table[i] = 0u;

    uint8_t stage   = 0u;
    uint8_t cur_bb  = off_wifi[0];
    uint8_t idx     = 0u;
    uint8_t max_idx = 0u;
    for (;;) {
        while (stage < 8u &&
               cur_bb == (uint8_t)(cnt_wifi[stage] + off_wifi[stage])) {
            do {
                stage++;
                cur_bb = off_wifi[stage];
            } while (cnt_wifi[stage] == 0u && stage < 8u);
        }
        uint8_t  q       = (uint8_t)(cur_bb / 6u);
        uint8_t  r       = (uint8_t)(cur_bb % 6u);
        uint16_t bb_code = (uint16_t)((base_bb[q] << 3) + r);
        uint16_t entry   = (uint16_t)(((uint16_t)rfrx_wifi[stage] << 8) | bb_code);

        if ((idx & 1u) == 0u)
            table[idx >> 1] = entry;
        else
            table[idx >> 1] += ((uint32_t)entry << 16);

        if (cur_bb > 22u) {
            max_idx = (idx > 79u) ? 79u : idx;
            break;
        }
        cur_bb++;
        idx++;
        if (idx == 127u) {
            max_idx = 79u;
            break;
        }
    }

    /* wr_rx_gain_mem() for Wi-Fi (base_idx=80, count=max_idx+1=80) */
    const uint32_t dc_i = 0x105u;
    const uint32_t dc_q = 0x0D5u;
    unsigned rfrx_idx = 0u;
    unsigned count    = (unsigned)max_idx + 1u;
    for (unsigned i = 0u; i < count; i++) {
        uint16_t entry = (i & 1u)
            ? (uint16_t)(table[i >> 1] >> 16)
            : (uint16_t)(table[i >> 1] & 0xFFFFu);
        if (rfrx_idx < 8u &&
            (entry & 0xFF00u) != ((unsigned)rfrx_wifi[rfrx_idx] << 8)) {
            rfrx_idx++;
        }
        /* Bit packing verified against phy_rx_gain.o:wr_rx_gain_mem:
         *   w0: [31:25]=rfrx[6:0], [24:17]=bb_code, [16:8]=dc_q, [7:0]=0x80
         *   w1: [31]=0, [30:22]=dc_i, [21:13]=0x100, [12:2]=0 */
        uint32_t w0 = ((uint32_t)entry << 17) + (dc_q << 8) + 0x80u;
        uint32_t w1 = (dc_i << 22) + (0x100u << 13);
        wr_mem(w0, w1, 80u + i);
    }

    /* Max gain index limits per phy_rx_gain.o:set_rx_gain_table */
    SDR_AGC_FORCE_REG  = (SDR_AGC_FORCE_REG  & 0xFFFF80FFu) | ((max_idx & 0x7Fu) << 8);
    SDR_PHY_AGC_C13C_REG = (SDR_PHY_AGC_C13C_REG & 0xFE03FFFFu) | (76u << 18);
    SDR_PHY_AGC_C0A4_REG = (SDR_PHY_AGC_C0A4_REG & 0xFFC07FFFu) | ((max_idx & 0x7Fu) << 15);

    fun_printf("[5] RXG loaded %u entries (wr_mem=%08X lut0=%04X lut%u=%04X max=%u)\n",
               (unsigned)count, (unsigned)funs[0x2Cu / 4u],
               (unsigned)(table[0] & 0xFFFFu), (unsigned)max_idx,
               (unsigned)((max_idx & 1u) ? (table[max_idx >> 1] >> 16)
                                          : (table[max_idx >> 1] & 0xFFFFu)),
               (unsigned)max_idx);
    return true;
}

/* ---- PBUS force-mode switch + RX chain bring-up (probe v3) ------------------ */

/* Port of libphy phy_pbus.o:ram_pbus_force_mode().
 *
 * IMPORTANT SILICON/ROM WORKAROUND:
 *   The ROM implementation at 0x40035964 checks (SYS_WIFI_BB_CFG_REG & 2)
 *   and skips clearing BIT(27) of REG_PBUS_MODE (0x6000610C) when bit 1 is
 *   set, which silently blocks all pbus_wr() calls. Clearing BIT(27)
 *   unconditionally enables SW writes so RX power-up and DCO writes actually
 *   reach the RF/BB.
 *
 *   Closing (en=0) hands PBUS back to HW and resets REG_AGC_FORCE to gain 50
 *   (0x32) with BIT(23) cleared whenever (SYS_WIFI_BB_CFG_REG & 2) is set —
 *   the caller re-forces the gain AFTER closing. */
static void sdr_phy_pbus_force_mode(uint32_t en)
{
    /* Raw addresses (NOT FUN_REG lvalues) — casting a FUN_REG to a pointer
     * would dereference the register value and use it as an address. */
    volatile uint32_t *fe_10c = (volatile uint32_t *)(uintptr_t)0x6000610cu;  /* PBUS_MODE  */
    volatile uint32_t *fe_104 = (volatile uint32_t *)(uintptr_t)0x60006104u;  /* PBUS_CTRL  */
    if (en) {
        *fe_10c &= ~0x08000000u;  /* BIT(27)=0: unlock SW PBUS control */
        *fe_104 |= 1u;            /* BIT(0)=1 : enable SW force mode   */
    } else {
        *fe_104 &= ~1u;           /* BIT(0)=0 : disable SW force mode  */
        *fe_10c |= 0x08000000u;   /* BIT(27)=1: return PBUS to HW      */
        if ((SDR_PHY_WIFI_BB_CFG_REG & 2u) != 0u) {
            sdr_busy_wait_us(1u);
            volatile uint32_t *agc = (volatile uint32_t *)(uintptr_t)0x6001c02cu;  /* AGC_FORCE */
            *agc = (*agc & 0x00ffffffu) | 0x32000000u;  /* default gain = 50 */
            *agc |= 0x00800000u;
            sdr_busy_wait_us(2u);
            *agc &= ~0x00800000u;
        }
    }
}

/* Power up the analog RX chain via PBUS, enable both FE RX clock domains,
 * verify PBUS readback, then return PBUS to HW mode (probe v3
 * bring_up_rx_pbus). The caller MUST re-force RX gain AFTER this returns,
 * because closing PBUS resets REG_AGC_FORCE to gain 50 and clears BIT(23).
 * Returns false when the method table is unavailable. */
static bool sdr_phy_bring_up_rx(void)
{
    const uint32_t *funs = sdr_phy_g_funs;
    if (!funs || !funs[0x1A8u / 4u]) {
        fun_printf("[5] RX ERROR: g_phyFuns pbus_wr unavailable\n");
        return false;
    }
    sdr_phy_pbus_wr_t  pbus_wr  = (sdr_phy_pbus_wr_t)(uintptr_t)funs[0x1A8u / 4u];
    sdr_phy_pbus_rd_t  pbus_rd  = SDR_PHY_ROM_PBUS_RD;
    sdr_phy_pbus_dco_t pbus_dco = SDR_PHY_ROM_PBUS_DCO;

    /* Force PBUS open (unconditionally clears 0x6000610C bit 27) */
    sdr_phy_pbus_force_mode(1u);

    /* Turn TX off and power on the RX chain (ROM_PBUS_XPD_RX_ON + HW 1(2)) */
    pbus_wr(4u, 2u, 0u);       /* TX PA/DAC off        */
    pbus_wr(5u, 1u, 0u);       /* TX off               */
    pbus_wr(0u, 1u, 0x184u);   /* RX/shared analog on  */
    pbus_wr(1u, 1u, 0x189u);   /* RX front-end XPD on  */
    pbus_wr(1u, 2u, 0x068u);   /* Preserve HW 1(2) cfg */

    /* Load nominal mid-scale RX DC offset values (I/Q fine + coarse) */
    uint16_t dco[4] = { 0x105u, 0x0D5u, 0x100u, 0x100u };
    pbus_dco(dco);

    /* Enable both RX clock paths in FE registers 0x60006110 and 0x60006100 */
    ROM_SET_RXCLK_EN(1u);              /* 0x60006110 |= 0xC000     */
    SDR_PHY_ROM_FE_RXCLK_CFG(1u);      /* 0x60006100 bits 17 & 20  */
    sdr_busy_wait_us(4000u);

    fun_printf("[5] pbus open: 0(1)=%03X 1(1)=%03X 1(2)=%03X fe_0c0=%08X\n",
               (unsigned)pbus_rd(0u, 1u), (unsigned)pbus_rd(1u, 1u),
               (unsigned)pbus_rd(1u, 2u), (unsigned)SDR_PHY_FE_ADC_REG);

    /* Return PBUS to HW mode (resets AGC gain to 50; caller re-forces gain) */
    sdr_phy_pbus_force_mode(0u);
    sdr_busy_wait_us(4000u);
    return true;
}

/* ---- Bring-up steps --------------------------------------------------------- */

/* ROM RX gain force, double-forced: the single-force form does not stick
 * across the PBUS arm on S3 rev v0.2 (probe finding #5). */
static void sdr_phy_force_gain(uint32_t gain)
{
    ROM_RX_GAIN_FORCE(1u, gain);
    ROM_RX_GAIN_FORCE(1u, gain);
}

/* Public re-arm for the TX path (sdr_phy_tx_finish): bring the chain back to
 * the exact bring-up state — the verified PBUS force-mode RX power-up +
 * RXCLK sequence, then the gain force (closing PBUS resets AGC_FORCE; the
 * probe re-forces after every bring-up). The RFPLL is untouched: a locked LO
 * survives the RX-chain re-arm. Safe to call at any time — every write is
 * absolute. */
void sdr_phy_restore_rx(void)
{
    sdr_phy_bring_up_rx();
    sdr_phy_force_gain(SDR_PHY_INIT_GAIN);
}

/* Hand Bank 1 to the dump engine, run one snapshot, hand it back.
 * Verbatim probe run_capture() (Bank 1 + owner bit 1; the legacy Bank-2
 * recipe traps under esp32fun — probe finding #7). */
static int sdr_phy_run_capture(uint32_t words)
{
    volatile uint32_t *bank = (volatile uint32_t *)(uintptr_t)SDR_PHY_BANK;

    for (uint32_t i = 0; i < words; i++) bank[i] = SDR_PHY_SENTINEL;
    uint32_t saved = SDR_SRAM_OWNER_REG;
    SDR_SRAM_OWNER_REG = (saved & ~SDR_SRAM_OWNER_M) | SDR_PHY_OWNER_BANK1;
    SDR_DUMP_CTRL_REG = 0u;
    SDR_DUMP_LANE_REG = SDR_DUMP_LANE_IQ;              /* RX I/Q lanes 0..3 */
    uint32_t c = SDR_DUMP_CTRL_RUN | (words & SDR_DUMP_CTRL_COUNT_M);
    SDR_DUMP_CTRL_REG = c;
    SDR_DUMP_CTRL_REG = c | SDR_DUMP_CTRL_TRIGGER;     /* TRIGGER pulse */
    SDR_DUMP_CTRL_REG = c;

    int done = 0;
    for (uint32_t i = 0; i < 2000000u; i++) {
        if ((SDR_DUMP_CTRL_REG & SDR_DUMP_CTRL_DONE) != 0u) { done = 1; break; }
    }
    SDR_DUMP_CTRL_REG = 0u;
    SDR_SRAM_OWNER_REG = saved;
    return done;
}

/* Per-capture rounded DC mean; writes zero-mean packed int16_t pairs
 * ((uint16)Q_ac << 16 | (uint16)I_ac) into the AC half of the bank.
 * Verbatim probe remove_dc_offset() — hardware RX DC cal is skipped, so
 * raw captures carry a static DC offset (probe finding #8). */
static void sdr_phy_remove_dc(const volatile uint32_t *raw,
                              volatile uint32_t *ac, uint32_t words,
                              int32_t *dc_i_out, int32_t *dc_q_out)
{
    int32_t isum = 0, qsum = 0;
    for (uint32_t i = 0; i < words; i++) {
        uint32_t w = raw[i];
        int32_t ii = (int32_t)(w & 0x3ffu);        if (ii & 0x200) ii -= 1024;
        int32_t qq = (int32_t)((w >> 10) & 0x3ffu); if (qq & 0x200) qq -= 1024;
        isum += ii;
        qsum += qq;
    }
    int32_t half = (int32_t)(words >> 1);
    int32_t i_dc = (isum >= 0) ? ((isum + half) / (int32_t)words)
                               : ((isum - half) / (int32_t)words);
    int32_t q_dc = (qsum >= 0) ? ((qsum + half) / (int32_t)words)
                               : ((qsum - half) / (int32_t)words);
    for (uint32_t i = 0; i < words; i++) {
        uint32_t w = raw[i];
        int32_t ii = (int32_t)(w & 0x3ffu);        if (ii & 0x200) ii -= 1024;
        int32_t qq = (int32_t)((w >> 10) & 0x3ffu); if (qq & 0x200) qq -= 1024;
        int16_t iac = (int16_t)(ii - i_dc);
        int16_t qac = (int16_t)(qq - q_dc);
        ac[i] = ((uint32_t)(uint16_t)qac << 16) | (uint32_t)(uint16_t)iac;
    }
    *dc_i_out = i_dc;
    *dc_q_out = q_dc;
}

/* ---- Public API ------------------------------------------------------------- */

int sdr_phy_init(uint32_t mhz)
{
    if (mhz < SDR_FREQ_MIN_MHZ || mhz > SDR_FREQ_MAX_MHZ) return FUNSDR_EBAND;

    /* ---- STEP 1 — clocks, power domains & resets ------------------------
     * Probe v3 STEP 1, in order:
     * 1) RTC analog/clock config BEFORE the sysclk switch (0x60008034 bit
     *    18 cleared then 0xF8400000 set; 0x60008000 = 0x1C008080;
     *    0x60008074 = 0x30C8069C).
     * 2) SOC_CLK_SEL [11:10] <- 1 (PLL_CLK): 80 MHz CPU/APB, and the
     *    BB/AGC window 0x6001Cxxx comes out of its clock gate (reads
     *    0x00000000 while XTAL-gated — probe finding #1).
     * 3) WIFI clock mask + BIT(6) (WDEV without BT — probe finding #2).
     * 4) phy_wifi_enable_set bit + rx_11b_opt bit.
     * 5) Clear RTC Wi-Fi force power-down/isolation if asserted. */
    SDR_PHY_RTC_ANA_CONF_REG &= ~(1u << 18);
    SDR_PHY_RTC_ANA_CONF_REG |= 0xF8400000u;
    SDR_PHY_RTC_OPTIONS0_REG  = 0x1C008080u;
    SDR_PHY_RTC_CLK_CONF_REG  = 0x30C8069Cu;
    uint32_t sc = SDR_PHY_SYSCLK_CONF_REG;
    if (((sc >> 10) & 3u) != 1u) {
        SDR_PHY_SYSCLK_CONF_REG = (sc & ~0xfffU) | (1u << 10);
    }
    SDR_SYSCON_WIFI_CLK_EN_REG |= (SDR_WIFI_CLK_MASK | SDR_PHY_CLK_WDEV_BIT);
    SDR_PHY_WIFI_BB_CFG_REG |= 2u;
    SDR_PHY_WIFI_CFG2_REG   |= 0x20000u;
    uint32_t pwc = SDR_PHY_RTC_DIG_PWC_REG;
    uint32_t iso = SDR_PHY_RTC_DIG_ISO_REG;
    if (pwc & (1u << 17)) SDR_PHY_RTC_DIG_PWC_REG = pwc & ~(1u << 17);
    if (iso & (1u << 28)) SDR_PHY_RTC_DIG_ISO_REG = iso & ~(1u << 28);
    fun_printf("[1] sysclk=0x%08X wifi_clk=0x%08X bb_cfg=0x%08X rst=0x%08X\n",
               (unsigned)SDR_PHY_SYSCLK_CONF_REG,
               (unsigned)SDR_SYSCON_WIFI_CLK_EN_REG,
               (unsigned)SDR_PHY_WIFI_BB_CFG_REG,
               (unsigned)SDR_PHY_WIFI_RST_REG);

    /* ---- STEP 2 — phy_param, CI2C reset, BBPLL bias & ROM init -----------
     * Probe v3 STEP 2. The CI2C master is reset + clock-divided BEFORE the
     * BBPLL bias and ROM PHY init; the BBPLL bias (reg9/reg10) is applied
     * BEFORE ROM_PHY_BBPLL_CAL and its results saved into phy_param[209..210]
     * (the ROM consumes them). phy_param[189..208] carries phy_get_i2c_data()
     * so the RFPLL/BBTOP bias defaults are set. g_phyFuns (0x3fcef3d4, inside
     * the stack region) is read ONCE here at shallow depth and cached. */
    unsigned chan = sdr_is_wifi_channel(mhz)
                        ? ((mhz == 2484u) ? 14u : ((mhz - 2412u) / 5u + 1u))
                        : 1u;
    sdr_phy_build_param(sdr_phy_param, chan);
    SDR_PHY_ROM_I2CMST_REG_INIT();
    SDR_PHY_CI2C_RST_REG &= ~0x20000u;
    SDR_PHY_CI2C_RST_REG |= 0x20000u;
    SDR_PHY_CI2C_CLK_DIV_REG =
        (SDR_PHY_CI2C_CLK_DIV_REG & 0xFFFE000Fu) | 0x0001FE00u;
    /* BBPLL bias (chip-i2c 0x66, host 0) BEFORE cal; save reg9/10 into the
     * param struct. The reg5 trigger is intentionally skipped (same as libphy
     * i2c_bbpll_set with phy_bbpll_en_usb == 1). */
    sdr_phy_ci2c_wmask(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 9, 3, 2, 3);
    sdr_phy_ci2c_wmask(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 9, 5, 4, 2);
    sdr_phy_ci2c_wmask(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 10, 1, 0, 1);
    sdr_phy_param[209] = (uint8_t)(sdr_phy_ci2c_r(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 9) & 0xffu);
    sdr_phy_param[210] = (uint8_t)(sdr_phy_ci2c_r(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 10) & 0xffu);
    SDR_PHY_ROM_PARAM_ADDR(sdr_phy_param);
    SDR_PHY_ROM_WARMUP_INIT();
    SDR_PHY_ROM_REG_INIT();
    SDR_PHY_ROM_BBPLL_CAL(0u);
    SDR_PHY_ROM_FE_REG_INIT();
    SDR_PHY_ROM_AGC_REG_INIT();
    SDR_PHY_ROM_BB_REG_INIT();
    /* Cache the g_phyFuns method table now, while the stack is shallow. */
    sdr_phy_g_funs = *(const uint32_t * const *)(uintptr_t)SDR_PHY_G_FUNS_PTR_ADDR;
    fun_printf("[2] phy/rom/bbpll init done (bbpll r9=%02X r10=%02X chan=%u funs=%08X)\n",
               (unsigned)sdr_phy_param[209], (unsigned)sdr_phy_param[210],
               (unsigned)chan,
               (unsigned)(sdr_phy_g_funs ? (uintptr_t)sdr_phy_g_funs : 0u));

    /* ---- STEP 3 — RFPLL tuning -------------------------------------------
     * Probe v3 tune_rfpll_mhz: corrected SDM word, wmask-based control-bit
     * clears, cal trigger + reg7 bit-1 lock poll, then VCO cap fine-center.
     * Lock = reg7 bit 1 (NOT the old VCO-window heuristic). */
    uint8_t  sdm[3];
    uint32_t cap_pair = 0u;
    int      poll = 0;
    bool     locked = sdr_phy_tune_rfpll(mhz, sdm, &cap_pair, &poll);
    fun_printf("[3] rfpll %u MHz sdm=%02X,%02X,%02X cap=%03X->%03X poll=%d %s\n",
               (unsigned)mhz, (unsigned)sdm[0], (unsigned)sdm[1], (unsigned)sdm[2],
               (unsigned)((cap_pair >> 16) & 0x1ffu), (unsigned)(cap_pair & 0x1ffu),
               poll, locked ? "LOCKED" : "UNLOCKED");
    if (mhz < SDR_LO_DIVIDER_BELOW_MHZ) {
        fun_printf("    note: < %u MHz needs the 5/6 LO divider fold (sdr_tune.c);\n"
                   "    this path is direct-PLL only and will report UNLOCKED\n",
                   (unsigned)SDR_LO_DIVIDER_BELOW_MHZ);
    }

    /* ---- STEP 4 — BBTOP/BIAS + BB/AGC direct-APB writes ------------------
     * Probe v3 STEP 4: phy_i2c_init2 BBTOP filter/bias + bias_reg_set, then
     * the ram_bb_reg_init / phy_chan_dump_cfg direct-APB window. */
    SDR_PHY_WIFI_BB_CFG_REG |= 2u;
    SDR_PHY_WIFI_CFG2_REG   |= 0x20000u;
    SDR_PHY_BB_TOP_REG       = 0x117u;
    SDR_PHY_BB_CC48_REG      = 0x170433afu;
    SDR_PHY_BB_C400_REG     |= 0x6000u;
    /* BBTOP filter/bias (phy_i2c_init2; reg2 uses field [2:1]=3) */
    sdr_phy_ci2c_wma(SDR_PHY_BBTOP_BLOCK, 2u, 2u, 1u, 3u);
    sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 36u, 72u);  sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 40u, 72u);
    sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 37u,  8u);  sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 41u,  8u);
    sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 44u, 136u); sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 48u, 136u);
    sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 45u, 136u); sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 49u, 136u);
    sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 52u,  17u); sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 53u,  17u);
    sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 54u,   0u); sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 55u,   0u);
    sdr_phy_ci2c_wa(SDR_PHY_BBTOP_BLOCK, 56u, 255u);
    /* Bias reference (bias_reg_set(1)) */
    sdr_phy_ci2c_wma(SDR_PHY_BIAS_BLOCK, 0u, 3u, 0u, 12u);
    sdr_phy_ci2c_wma(SDR_PHY_BIAS_BLOCK, 1u, 3u, 0u, 12u);
    sdr_phy_ci2c_wma(SDR_PHY_BIAS_BLOCK, 7u, 7u, 4u, 15u);
    /* BB/AGC/FE direct-APB writes (ram_bb_reg_init / phy_chan_dump_cfg) */
    SDR_PHY_BB_C0D0_REG   = (SDR_PHY_BB_C0D0_REG   & 0xFE01FFFFu) | 0x00A00000u;
    SDR_PHY_BB_C11848_REG = (SDR_PHY_BB_C11848_REG & 0xFF00FFFFu) | 0x00500000u;
    SDR_PHY_FE_607C_REG  |= 0x18001800u;
    SDR_PHY_BB_C080_REG  &= ~1u;
    SDR_PHY_BB_C01C_REG   = (SDR_PHY_BB_C01C_REG   & 0xFF00FFFFu) | 0x00200000u;
    SDR_PHY_BB_C034_REG  |= 0x80u;
    SDR_PHY_FE_TXRX_REG  |= 0x01000000u;
    fun_printf("[4] bbtop/bias/agc set (bb_top=0x%08X c0d0=0x%08X agc=0x%08X)\n",
               (unsigned)SDR_PHY_BB_TOP_REG,
               (unsigned)SDR_PHY_BB_C0D0_REG,
               (unsigned)SDR_AGC_FORCE_REG);

    /* ---- STEP 5 — RX gain LUT, PBUS RX bring-up & gain force -------------
     * Probe v3 STEP 5: load the 80-entry Wi-Fi gain LUT, power up the RX
     * chain via PBUS force-mode + RXCLK, then force the gain LAST (closing
     * PBUS resets AGC_FORCE to gain 50). If the method table is unavailable
     * the chain cannot be armed — report ENODEV rather than a dead RX. */
    bool lut_ok = sdr_phy_load_rx_gain_lut();
    bool rx_ok  = sdr_phy_bring_up_rx();
    sdr_phy_force_gain(SDR_PHY_INIT_GAIN);
    sdr_busy_wait_us(4000u);
    fun_printf("[5] rxg=%u rx=%u gain=%u agc=0x%08X c0a4=0x%08X fe_0c0=0x%08X\n",
               (unsigned)lut_ok, (unsigned)rx_ok, (unsigned)SDR_PHY_INIT_GAIN,
               (unsigned)SDR_AGC_FORCE_REG, (unsigned)SDR_PHY_AGC_C0A4_REG,
               (unsigned)SDR_PHY_FE_ADC_REG);

    if (!lut_ok || !rx_ok) {
        sdr_phy_state_up = false;
        return FUNSDR_ENODEV;
    }

    sdr_phy_state_up     = true;
    sdr_phy_state_locked = locked;
    sdr_phy_state_mhz    = mhz;
    fun_printf("phy up: %u MHz, gain %u, RFPLL %s — 'capture [n] [gain]' snapshots\n",
               (unsigned)mhz, (unsigned)SDR_PHY_INIT_GAIN,
               locked ? "LOCKED" : "UNLOCKED");
    return FUNSDR_OK;
}

bool sdr_phy_up(void)     { return sdr_phy_state_up; }
bool sdr_phy_locked(void) { return sdr_phy_state_locked; }
uint32_t sdr_phy_freq(void) { return sdr_phy_state_mhz; }

int sdr_phy_capture(uint32_t words, uint32_t gain, sdr_phy_capture_t *out)
{
    if (out == NULL) return FUNSDR_EINVAL;
    if (!sdr_phy_state_up) return FUNSDR_ENODEV;
    if (words == 0u || words > SDR_PHY_BANK_WORDS) return FUNSDR_EINVAL;
    if (gain > SDR_PHY_GAIN_MAX) return FUNSDR_EINVAL;

    sdr_phy_capture_t z = {0};
    *out = z;

    /* Force the requested gain and let it settle (probe STEP 7 form). */
    sdr_phy_force_gain(gain);
    sdr_busy_wait_us(2000u);

    if (!sdr_phy_run_capture(words)) return FUNSDR_ETIMEOUT;
    out->done = 1u;

    /* Stats over the raw words + the DC-removed AC pair (probe
     * print_iq_stats): sentinel count, adjacency changes, DC means and
     * I/Q AC spans. */
    volatile uint32_t *bank = (volatile uint32_t *)(uintptr_t)SDR_PHY_BANK;
    volatile uint32_t *ac   = (volatile uint32_t *)(uintptr_t)SDR_PHY_BANK_AC;
    uint32_t captured = 0u, diffs = 0u;
    int32_t i_min = 511, i_max = -512, q_min = 511, q_max = -512;
    int32_t i_sum = 0, q_sum = 0;
    int32_t dc_i = 0, dc_q = 0;
    sdr_phy_remove_dc(bank, ac, words, &dc_i, &dc_q);
    for (uint32_t i = 0; i < words; i++) {
        uint32_t w = bank[i];
        if (w != SDR_PHY_SENTINEL) captured++;
        if (i > 0u && w != bank[i - 1u]) diffs++;
        uint32_t p = ac[i];
        int32_t iac = (int32_t)(int16_t)(p & 0xffffu);
        int32_t qac = (int32_t)(int16_t)(p >> 16);
        if (iac < i_min) i_min = iac;
        if (iac > i_max) i_max = iac;
        if (qac < q_min) q_min = qac;
        if (qac > q_max) q_max = qac;
        i_sum += iac;
        q_sum += qac;
    }
    out->captured = captured;
    out->diffs    = diffs;
    out->dc_i     = dc_i;
    out->dc_q     = dc_q;
    out->i_min    = i_min;
    out->i_max    = i_max;
    out->q_min    = q_min;
    out->q_max    = q_max;
    out->i_avg    = i_sum / (int32_t)words;
    out->q_avg    = q_sum / (int32_t)words;
    out->gain_echo = (bank[words - 1u] >> SDR_WORD_G_SHIFT) & 0xffu;
    return FUNSDR_OK;
}