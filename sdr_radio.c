/*
 * FunSDR — radio core: PHY power-up, shared state, statistics.
 *
 * Ported from NoModem components/esp_sdr/src/esp_sdr.c (radio_up(),
 * esp_sdr_init(), the freq/corr setters and counters) — SPDX-License-
 * Identifier: GPL-3.0-or-later there, based on ESPARGOS esp-sdr
 * (github.com/ESPARGOS/esp-sdr) via the esp-sdr-zephyr port.
 * FunSDR as a whole is AGPL-3.0-or-later; attribution kept per PLAN.md.
 *
 * De-IDF'd: esp_timer_init() is dropped (nothing in FunSDR uses timers),
 * SDR_MUTEX becomes a no-op (cooperative single-threaded firmware, no
 * FreeRTOS), and the IDF helpers esp_wifi_bt_power_domain_on() /
 * wifi_module_enable() / esp_phy_enable() are replaced by the closest
 * ROM/register sequence the references justify — every such replacement is
 * marked TODO(hardware-validation) below.
 */

#include "sdr_regs.h"   /* registers, shared state, logging, timing */
#include "sdr_rom.h"    /* ROM PHY function table */
#include "sdr.h"        /* the implemented API (limits, sdr_stats_t) */

/* ---- Shared state --------------------------------------------------------- */

bool     sdr_ready      = false;
uint32_t sdr_freq_mhz   = SDR_CAL_CHANNEL_MHZ;
int32_t  sdr_corr_ppb   = 0;
uint32_t sdr_stat_captures  = 0;
uint32_t sdr_stat_tx_bursts = 0;
uint32_t sdr_stat_timeouts  = 0;

/* ---- ROM call helpers ------------------------------------------------------ */

/* The CONFIRMED pbus/clock wrappers (sdr_xpd_*, sdr_set_rx/txclk) live in
 * sdr_regs.h so rx/tx use the identical code paths. The UNVERIFIED-ROM
 * wrappers below are only meaningful at bring-up, so they stay here. */

/*
 * Best-effort wrappers over UNVERIFIED sdr_rom.h entries (signatures guessed
 * from the ROM linker names and their role in the vendor bring-up; the ROM
 * entries behind these addresses are the pieces of the closed libphy
 * phy_enable() that happen to live in ROM). These are the closest documented
 * equivalent of the IDF calls NoModem's radio_up() made:
 *   esp_wifi_bt_power_domain_on() + wifi_module_enable() + esp_phy_enable().
 *
 * FIRST BENCH CRASHES (2026-12-19, all four enabled): LoadProhibited inside
 * ROM PHY code touching phy_param_rom. With all four disabled: a second
 * crash in the tune/front-end path around chip-i2c. The four calls are
 * therefore split into independent bisection knobs — set them individually
 * (via the Makefile DEFINES line) to find which are safe and which the
 * analog bring-up actually needs:
 *   FUNSDR_ROM_I2CMST_INIT / FUNSDR_ROM_WAKEUP_INIT /
 *   FUNSDR_ROM_REG_INIT / FUNSDR_ROM_BBPLLCAL
 * Each defaults to the umbrella FUNSDR_SDR_UNVERIFIED_ROM (sdr_regs.h).
 * TODO(hardware-validation): resolve the real signatures/needs per call;
 * until then, enable only the ones the bisection proves safe.
 */
/* The four bisection knobs are defined in sdr.h (public; the boot banner
 * and `config` command print them). */

#if FUNSDR_ROM_I2CMST_INIT
static void sdr_rom_i2cmst_init(void)
{
    /* rom_i2cmst_reg_init(): writes the chip-i2c master config tables so the
     * ROM chip_i2c_* bridge reaches the RF/BB analog blocks. */
    void (*fn)(void) = (void (*)(void))(uintptr_t)ROM_I2C_MST_REG_INIT;
    fn();
}
#endif

#if FUNSDR_ROM_WAKEUP_INIT
static void sdr_rom_phy_wakeup_init(void)
{
    /* rom_phy_wakeup_init(): the PHY's wake path; runs before reg_init in the
     * vendor sequence. */
    void (*fn)(void) = (void (*)(void))(uintptr_t)ROM_PHY_WARMUP_INIT;
    fn();
}
#endif

#if FUNSDR_ROM_REG_INIT
static void sdr_rom_phy_reg_init(void)
{
    /* rom_phy_reg_init(): loads the PHY's register tables (the ROM-resident
     * part of phy_enable()). */
    void (*fn)(void) = (void (*)(void))(uintptr_t)ROM_PHY_REG_INIT;
    fn();
}
#endif

#if FUNSDR_ROM_BBPLLCAL
static void sdr_rom_bbpll_cal(void)
{
    /* rom_phy_bbpll_cal(): baseband PLL calibration; the vendor PHY runs it
     * at enable time, before any analog traffic. */
    void (*fn)(void) = (void (*)(void))(uintptr_t)ROM_PHY_BBPLL_CAL;
    fn();
}
#endif

static void sdr_phy_tables_init(void)
{
#if FUNSDR_ROM_I2CMST_INIT
    sdr_rom_i2cmst_init();
#endif
#if FUNSDR_ROM_WAKEUP_INIT
    sdr_rom_phy_wakeup_init();
#endif
#if FUNSDR_ROM_REG_INIT
    sdr_rom_phy_reg_init();
#endif
#if FUNSDR_ROM_BBPLLCAL
    sdr_rom_bbpll_cal();
#endif
#if !(FUNSDR_ROM_I2CMST_INIT || FUNSDR_ROM_WAKEUP_INIT || \
      FUNSDR_ROM_REG_INIT || FUNSDR_ROM_BBPLLCAL)
    /* All four disabled: the analog tables are whatever the ROM boot left
     * behind; chip-i2c may not reach the RF/BB blocks at all. */
    SDR_LOGW("all UNVERIFIED ROM PHY init calls disabled\n");
#endif
}

/* ---- Radio up / down -------------------------------------------------------- */

/* Enable the Wi-Fi module's digital clock — the IDF open-source recipe
 * (periph_ll_wifi_module_enable_clk_clear_rst(), IDF v5.3.1 clk_gate_ll.h;
 * see sdr_regs.h for the full provenance). zsdr's PHY_ONLY path runs this
 * before phy enable; without it the analog domain is unclocked and every
 * chip-i2c access returns garbage (first bench crashes). IDF's function
 * additionally clears mask 0 of the reset register (a no-op write) — we
 * likewise leave the module resets alone (power-on default: not in reset). */
static void sdr_wifi_module_enable(void)
{
    SDR_SYSCON_WIFI_CLK_EN_REG |= SDR_WIFI_CLK_MASK;
}

static int sdr_radio_up(void)
{
    /* NoModem radio_up(), step by step, IDF-less:
     *
     * 1. esp_timer_init(): dropped — only the vendor PLL tracking timer needs
     *    it and FunSDR runs no timers (documented de-IDF substitution).
     *
     * 2. esp_wifi_bt_power_domain_on() + wifi_module_enable(): the module
     *    clock-enable half is now implemented from IDF's OPEN-SOURCE HAL
     *    (sdr_wifi_module_enable() above — the recipe zsdr's PHY_ONLY path
     *    uses); the power-domain half has no S3 register recipe in our
     *    sources (on S3 the modem domain appears to be up out of ROM boot —
     *    the first bench run will say).
     *
     * 3. esp_phy_enable(PHY_MODEM_WIFI): replaced by the ROM-resident parts
     *    of the vendor bring-up (best-effort wrappers above), then the
     *    CONFIRMED analog sequence the ESPARGOS S3 receiver runs right after
     *    the Wi-Fi stack bring-up (receiver.c prepare_rx()).
     */
    sdr_wifi_module_enable();   /* syscon clock gate FIRST (IDF recipe) */
    sdr_phy_tables_init();

    /* 4. phy_wifi_enable_set(1) had no IDF-less equivalent; the pbus workmode
     *    + power/clock calls below are what the reference receiver does next
     *    and are all CONFIRMED entries. */
    ROM_PBUS_WORKMODE();
    sdr_xpd_tx_off();        /* TX stays off until a burst (esp_sdr_tx.c) */
    sdr_xpd_rx_on(1u);       /* release the RX front end power-down */
    sdr_set_rxclk(1u);       /* RX sample clock on */
    /* The TX sample clock is enabled when a burst starts (ROM_SET_TXCLK_EN in
     * sdr_tx_front_end()); NoModem never gates it here. */
    return FUNSDR_OK;
}

int sdr_init(void)
{
    /* esp_sdr_init() without the mutex, the bank-usage linker check (the bank
     * is a fixed address outside every ESP32fun window — funsdr.h) and the
     * heap reservation (SOC_RESERVE_MEMORY_REGION dropped: nothing in the
     * IDF-less image owns 0x3fcd0000..0x3fce0000). */
    if (sdr_ready) return FUNSDR_OK; /* idempotent */

    int ret = sdr_radio_up();
    if (ret != FUNSDR_OK) return ret;

#if FUNSDR_SKIP_TUNE || !FUNSDR_SDR_UNVERIFIED_ROM
    /* The legacy PLL seed/tune runs over chip-i2c, which only the unverified
     * ROM path (FUNSDR_SDR_UNVERIFIED_ROM, off by default) initializes. With
     * that path off the tune would fault, so it is skipped and the console comes
     * up; the hardware-verified bring-up is `phyinit` (sdr_phy.c). FUNSDR_SKIP_TUNE
     * forces the same skip with the legacy path on, as a bench diagnostic.
     * sdr_ready stays false either way: legacy radio commands report ENODEV. */
    sdr_ready = false;
    SDR_LOGW("boot: legacy PLL seed/tune skipped — run 'phyinit' (verified bring-up)\n");
    return FUNSDR_OK;
#else
    sdr_pll_seed();          /* anchor the direct-PLL model (sdr_tune.c) */
    sdr_fastlock_reset();
    sdr_rx_prepare();        /* tune the default channel + settle */
    sdr_ready = true;
#endif
    SDR_LOGI("receiver ready, bank 0x%08x, LO %u MHz\n",
             (unsigned)SDR_BANK_ADDR, (unsigned)sdr_freq_mhz);
    return FUNSDR_OK;
}

int sdr_probe_i2c(uint32_t block, uint32_t host, uint32_t reg, uint32_t *val)
{
    if (val == NULL) return FUNSDR_EINVAL;
    ROM_ENTER_CRITICAL_PHY();
    *val = ROM_CHIP_I2C_READREG(block, host, reg);
    ROM_EXIT_CRITICAL_PHY();
    return FUNSDR_OK;
}

int sdr_deinit(void)
{
    /* sdr.h: "return the radio to a quiet state (RX front ends off)". NoModem
     * has no counterpart; power the front ends down with the CONFIRMED calls
     * in reverse order of sdr_radio_up(). */
    sdr_set_rxclk(0u);
    sdr_xpd_rx_off();
    sdr_xpd_tx_off();
    sdr_ready = false;
    return FUNSDR_OK;
}

/* ---- Tuning ------------------------------------------------------------------ */

int sdr_set_freq_mhz(uint32_t mhz)
{
    if (mhz < (uint32_t)SDR_FREQ_MIN_MHZ || mhz > (uint32_t)SDR_FREQ_MAX_MHZ) {
        return FUNSDR_EBAND;
    }
    if (!sdr_ready) return FUNSDR_ENODEV;

    /* esp_sdr_set_freq(): store, retune, then verify the VCO window. */
    sdr_freq_mhz = mhz;
    sdr_rx_prepare();

    /* NoModem returns -ERANGE when the PLL tuned but the VCO sits outside its
     * window (it still locks ~12 MHz beyond); sdr.h has no separate code, so
     * FUNSDR_EBAND doubles as that warning. */
    return sdr_pll_in_window() ? FUNSDR_OK : FUNSDR_EBAND;
}

uint32_t sdr_get_freq_mhz(void)
{
    return sdr_freq_mhz;
}

int sdr_set_freq_corr_ppb(int32_t ppb)
{
    if (ppb < -SDR_FREQ_CORR_MAX_PPB || ppb > SDR_FREQ_CORR_MAX_PPB) {
        return FUNSDR_EINVAL;
    }
    sdr_corr_ppb = ppb;
    if (sdr_ready) {
        sdr_rx_prepare();
        return sdr_pll_in_window() ? FUNSDR_OK : FUNSDR_EBAND;
    }
    return FUNSDR_OK;
}

int32_t sdr_get_freq_corr_ppb(void)
{
    return sdr_corr_ppb;
}

int sdr_set_rx_gain_index(uint8_t index)
{
    /* Implemented in sdr_rx.c (it owns the gain state and the readback). */
    return sdr_rx_set_gain(index);
}

/* ---- Diagnostics ---------------------------------------------------------------- */

void sdr_get_stats(sdr_stats_t *out)
{
    if (out == NULL) return;
    out->freq_mhz      = sdr_freq_mhz;
    out->freq_corr_ppb = sdr_corr_ppb;
    out->captures      = sdr_stat_captures;
    out->tx_bursts     = sdr_stat_tx_bursts;
    out->timeouts      = sdr_stat_timeouts;
    out->rx_ready      = sdr_ready ? 1u : 0u;
}
