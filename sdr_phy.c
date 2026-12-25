/*
 * FunSDR — hardware-verified PHY bring-up + Bank-1 snapshot capture.
 *
 * Direct port of tools/funsdr-phy-probe.c (probe v2, commit d51157a) into
 * the firmware: the sequence that produced done=1 / 4096-of-4096
 * non-sentinel words on the bench (architecture.md §14). Every register
 * write, ordering constraint and delay here is the probe's verified form;
 * the only substitution is the RFPLL step, which reuses the firmware's
 * bench-verified sdr_rfpll_program() (sdr_tune.c) instead of the probe's
 * inline chip-i2c writes — same vendor synthesis, same cal trigger.
 *
 * Provenance: ESP-IDF soc/syscon_reg.h + phy_init.c, esp32s3
 * phy_multiple_init_data.bin (Entry 0), Espressif libphy.a (php_init.o
 * register_chipv7_phy, phy_rfpll.o chip_v7_set_chan, phy_reg.o
 * ram_bb_reg_init, phy_feature.o phy_chan_dump_cfg, phy_i2c.o
 * i2c_bbpll_set), NoModem/esp-sdr + h0m3us3r/eSpDR WDEV dump recipe,
 * ESP32-S3 rev v0.2 boot ROM entry points. See the probe header for the
 * full list and the eight hardware findings this encodes.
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
/* ram_bb_reg_init / phy_chan_dump_cfg direct-APB writes (probe STEP 5). */
#define SDR_PHY_BB_C400_REG     FUN_REG(0x6001c400u) /* |= 0x6000 */
#define SDR_PHY_BB_CC48_REG     FUN_REG(0x6001cc48u) /* = 0x170433af */
#define SDR_PHY_BB_TOP_REG      FUN_REG(0x6001cd0cu) /* = 0x117 */
/* Live ADC/FE status window (probe STEP 5 readback). */
#define SDR_PHY_FE_ADC_REG      FUN_REG(0x600060c0u)
/* 0x6001c0a4: AGC-window readback the probe prints after reg_init. */
#define SDR_PHY_AGC_C0A4_REG    FUN_REG(0x6001c0a4u)
/* 0x60026018: SYS_WIFI_RST (probe [1] readback). sdr_regs.h's
 * SDR_SYSCON_WIFI_RST_EN_REG is a different bit; use the probe's window. */
#define SDR_PHY_WIFI_RST_REG    FUN_REG(0x60026018u)

/* SYSCON_WIFI_CLK_EN 0x60026014: the 0x78078F mask leaves the WDEV write
 * ignored; BIT(6) enables the Wi-Fi (WDEV) clock without pulling in BT. */
#define SDR_PHY_CLK_WDEV_BIT (1u << 6)

/* chip-i2c block 0x66 = BBPLL, on host 0 (probe host map, libphy
 * phy_debug.o:phy_i2c_check). */
#define SDR_PHY_BBPLL_BLOCK 0x66u
#define SDR_PHY_BBPLL_HOST  0u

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
typedef uint32_t (*sdr_phy_rom_bbpllcal_t)(uint32_t arg);
#define SDR_PHY_ROM_I2CMST_REG_INIT ((sdr_phy_rom_void_t)0x40006000u)
#define SDR_PHY_ROM_WARMUP_INIT     ((sdr_phy_rom_void_t)0x40006348u)
#define SDR_PHY_ROM_REG_INIT        ((sdr_phy_rom_void_t)0x40006330u)
#define SDR_PHY_ROM_BBPLL_CAL       ((sdr_phy_rom_bbpllcal_t)0x4000630cu)
#define SDR_PHY_ROM_FE_REG_INIT     ((sdr_phy_rom_void_t)0x40006018u)
#define SDR_PHY_ROM_AGC_REG_INIT    ((sdr_phy_rom_void_t)0x40006024u)
#define SDR_PHY_ROM_BB_REG_INIT     ((sdr_phy_rom_void_t)0x40006030u)

/* ---- Module state ---------------------------------------------------------- */

static bool     sdr_phy_state_up;
static bool     sdr_phy_state_locked;
static uint32_t sdr_phy_state_mhz;
static uint8_t  sdr_phy_param[1024];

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
}

/* ---- Bring-up steps --------------------------------------------------------- */

/* ROM RX gain force, double-forced: the single-force form does not stick
 * across the PBUS arm on S3 rev v0.2 (probe finding #5). */
static void sdr_phy_force_gain(uint32_t gain)
{
    ROM_RX_GAIN_FORCE(1u, gain);
    ROM_RX_GAIN_FORCE(1u, gain);
}

/* Arm PBUS RX mode and enable the RX sample clock (+ settle).
 * ROM_PBUS_WORKMODE resets AGC_FORCE (0x6001c02c), so the caller re-forces
 * the gain AFTER this. Delay values are the probe's verified ones: at the
 * probe's measured 80 MHz CPU clock Delay_Us(12000) ≈ 3 ms; sdr_busy_wait_us
 * reproduces the same cycle count through fun_cpu_mhz() (and can only ever
 * run longer, never shorter, if the reported clock is higher). */
static void sdr_phy_prepare_rx_chain(void)
{
    ROM_PBUS_WORKMODE();
    sdr_xpd_tx_off();
    sdr_xpd_rx_on(1u);
    sdr_set_rxclk(1u);
    sdr_busy_wait_us(12000u);
}

/* Public re-arm for the TX path (sdr_phy_tx_finish): bring the chain back to
 * the exact bring-up state — workmode + RX xpd/clock + 12 ms settle, then the
 * gain force (workmode resets AGC_FORCE; captures re-force anyway, but
 * leaving the chain at the bring-up gain keeps `capture` behaving identically
 * whether or not a TX happened in between). The RFPLL is untouched: probe
 * finding — workmode after PLL does not disturb a locked LO. */
void sdr_phy_restore_rx(void)
{
    sdr_phy_prepare_rx_chain();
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
     * 1) SOC_CLK_SEL [11:10] <- 1 (PLL_CLK): 80 MHz CPU/APB, and the
     *    BB/AGC window 0x6001Cxxx comes out of its clock gate (reads
     *    0x00000000 while XTAL-gated — probe finding #1).
     * 2) WIFI clock mask + BIT(6) (WDEV without BT — probe finding #2).
     * 3) phy_wifi_enable_set bit + rx_11b_opt bit.
     * 4) Clear RTC Wi-Fi force power-down/isolation if asserted. */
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

    /* ---- STEP 2 — phy_param & ROM analog/FE/AGC/BB init ------------------
     * ROM_PHY_PARAM_ADDR takes the 1024-byte phy_param struct translated
     * from esp-idf Entry 0 (probe finding #3); all-zeros/NULL makes the ROM
     * print "set_chan error! 0" and leave the RF chain dead. */
    unsigned chan = sdr_is_wifi_channel(mhz)
                        ? ((mhz == 2484u) ? 14u : ((mhz - 2412u) / 5u + 1u))
                        : 1u;
    sdr_phy_build_param(sdr_phy_param, chan);
    SDR_PHY_ROM_I2CMST_REG_INIT();
    SDR_PHY_ROM_PARAM_ADDR(sdr_phy_param);
    SDR_PHY_ROM_WARMUP_INIT();
    SDR_PHY_ROM_REG_INIT();
    SDR_PHY_ROM_BBPLL_CAL(0u);
    SDR_PHY_ROM_FE_REG_INIT();
    SDR_PHY_ROM_AGC_REG_INIT();
    SDR_PHY_ROM_BB_REG_INIT();
    fun_printf("[2] phy/fe/agc/bb reg_init done (agc=0x%08X c0a4=0x%08X chan=%u)\n",
               (unsigned)SDR_AGC_FORCE_REG,
               (unsigned)SDR_PHY_AGC_C0A4_REG,
               (unsigned)chan);

    /* ---- STEP 3 — BBPLL bias (chip-i2c 0x66, host 0) ---------------------
     * Bias regs 9/10 only; the reg5 trigger is intentionally skipped (same
     * as libphy i2c_bbpll_set with phy_bbpll_en_usb == 1) so the active
     * 480 MHz CPU/USB clock is not disturbed. Vendor result: reg9=0x2C,
     * reg10=0x01 (probe finding #4). */
    sdr_phy_ci2c_wmask(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 9, 3, 2, 3);
    sdr_phy_ci2c_wmask(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 9, 5, 4, 2);
    sdr_phy_ci2c_wmask(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 10, 1, 0, 1);
    fun_printf("[3] bbpll reg9=0x%02X reg10=0x%02X\n",
               (unsigned)(sdr_phy_ci2c_r(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 9) & 0xffu),
               (unsigned)(sdr_phy_ci2c_r(SDR_PHY_BBPLL_BLOCK, SDR_PHY_BBPLL_HOST, 10) & 0xffu));

    /* ---- STEP 4 — RFPLL tuning -------------------------------------------
     * The probe's direct chip-i2c sequence and sdr_tune.c's Option C are
     * the same vendor synthesis (SDM digits, latch pair, cal trigger 6,5,5,6,
     * cal-done poll); reuse the firmware's bench-verified version. Lock =
     * VCO window status 0x62:12 bits 3:2 == 0 (probe reported LOCKED there). */
    bool cal = sdr_rfpll_program(mhz);
    bool locked = sdr_pll_in_window();
    uint32_t stat = sdr_phy_ci2c_r(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_STATUS_REG);
    fun_printf("[4] rfpll %u MHz: cal=%d stat=0x%02X (%s)\n",
               (unsigned)mhz, (int)cal, (unsigned)stat,
               locked ? "LOCKED" : "UNLOCKED");
    if (mhz < SDR_LO_DIVIDER_BELOW_MHZ) {
        fun_printf("    note: < %u MHz needs the 5/6 LO divider fold (sdr_tune.c);\n"
                   "    this path is direct-PLL only and will report UNLOCKED\n",
                   (unsigned)SDR_LO_DIVIDER_BELOW_MHZ);
    }

    /* ---- STEP 5 — baseband init, PBUS RX arm & RX gain force -------------
     * Re-apply ram_bb_reg_init / phy_chan_dump_cfg writes, arm PBUS + RXCLK,
     * and force the gain LAST: ROM_PBUS_WORKMODE resets 0x6001c02c, and the
     * FE/ADC come up at the pre-force gain (probe finding #5 ordering). */
    SDR_PHY_WIFI_BB_CFG_REG |= 2u;
    SDR_PHY_WIFI_CFG2_REG   |= 0x20000u;
    SDR_PHY_BB_TOP_REG       = 0x117u;
    SDR_PHY_BB_CC48_REG      = 0x170433afu;
    SDR_PHY_BB_C400_REG     |= 0x6000u;
    sdr_phy_force_gain(SDR_PHY_INIT_GAIN);
    sdr_busy_wait_us(4000u); /* ~1 ms settle at the probe's measured rate */
    sdr_phy_prepare_rx_chain();
    sdr_phy_force_gain(SDR_PHY_INIT_GAIN);
    fun_printf("[5] bb_top=0x%08X cc48=0x%08X agc=0x%08X fe_0c0=0x%08X\n",
               (unsigned)SDR_PHY_BB_TOP_REG,
               (unsigned)SDR_PHY_BB_CC48_REG,
               (unsigned)SDR_AGC_FORCE_REG,
               (unsigned)SDR_PHY_FE_ADC_REG);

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