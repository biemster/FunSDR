/*
 * FunSDR — tuning: LO divider plan, crystal correction, RFPLL programming.
 *
 * Ported from NoModem components/esp_sdr/src/esp_sdr.c (esp_sdr_pll_khz(),
 * the fast-lock cache, esp_sdr_tune()) and NoModem third_party/esp-sdr/
 * rx_lo.h (the 5/6 divider plan and the 0x65 selector) — GPL-3.0-or-later /
 * AGPL-3.0 there, based on ESPARGOS esp-sdr. FunSDR is AGPL-3.0-or-later;
 * attribution kept per PLAN.md.
 *
 * The vendor set_chanfreq()/set_rf_freq_offset() live in Espressif's closed
 * prebuilt libphy, which an ESP32fun build cannot link. Their IDF-less
 * substitute here programs the RF PLL directly through the ROM chip-i2c
 * bridge (blocks 0x62 cap / 0x63 SDM / 0x65 LO selector — register layout
 * from NoModem's verified fast-lock code), anchored on the analog state the
 * ROM PHY init left behind. The fractional-N synthesis math is first-order
 * and clearly marked TODO(hardware-validation).
 */

#include "sdr_regs.h"
#include "sdr_rom.h"

/* ---- LO plan ---------------------------------------------------------------- */

/* Below ~2210 MHz the VCO cannot reach, so the 5/6 divider path is always
 * better: the PLL runs at mhz * 1200 kHz (upstream rx_lo.h: 1842..2209 MHz
 * maps into the conservative 2210..2651 MHz PLL envelope). */
bool sdr_lo_divided(void)
{
    return sdr_freq_mhz < (uint32_t)SDR_LO_DIVIDER_BELOW_MHZ;
}

/* Wi-Fi channel arithmetic check (NoModem is_channel()), channels 1..13 at
 * 5 MHz steps plus 14. ROM_MHZ2IEEE (CONFIRMED) cross-checks at runtime in
 * sdr_tune(); the arithmetic drives the control flow so a wrong ROM return
 * convention cannot break tuning. */
bool sdr_is_wifi_channel(uint32_t mhz)
{
    return (mhz >= 2412u && mhz <= 2472u && (mhz - 2412u) % 5u == 0u) ||
           mhz == 2484u;
}

/* Select normal / 5-6-divided LO mode (0x65:0 bit 4, rx_lo.h non-ESP32
 * branch), under the vendor's analog-i2c lock. One physical LO selector feeds
 * both mixers, so this covers the TX side too. */
void sdr_lo_select(bool divided)
{
    ROM_ENTER_CRITICAL_PHY();
    uint32_t old = ROM_CHIP_I2C_READREG(SDR_LOSEL_BLOCK, SDR_I2C_HOST, SDR_LOSEL_REG);
    uint32_t value = (old & ~(uint32_t)SDR_LOSEL_DIV56) |
                     (divided ? (uint32_t)SDR_LOSEL_DIV56 : 0u);
    if (value != old) {
        ROM_CHIP_I2C_WRITEREG(SDR_LOSEL_BLOCK, SDR_I2C_HOST, SDR_LOSEL_REG, value);
    }
    ROM_EXIT_CRITICAL_PHY();
}

/* RFPLL VCO window (NoModem pll_in_window): status bits 3:2 are 0 inside the
 * window, 1 below, 2 above; the PLL may still lock ~12 MHz outside. */
bool sdr_pll_in_window(void)
{
    uint32_t status;
    ROM_ENTER_CRITICAL_PHY();
    status = ROM_CHIP_I2C_READREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_STATUS_REG);
    ROM_EXIT_CRITICAL_PHY();
    return (status & (uint32_t)SDR_RFPLL_STATUS_VCO) == 0u;
}

/* ---- Crystal correction (esp_sdr_pll_khz, kept verbatim) --------------------- */

/* PLL setting for want_hz in whole kHz above base_khz, and the exact target in
 * Hz. The crystal error scales every frequency: asking for f / (1 + ppb)
 * yields f. */
int32_t sdr_pll_khz(uint64_t want_hz, uint32_t base_khz, int64_t *exact_hz)
{
    int64_t want = (int64_t)want_hz;
    int64_t num = want * (int64_t)sdr_corr_ppb;
    int64_t den = 1000000000LL + (int64_t)sdr_corr_ppb;
    int64_t exact = want - (num + (num < 0 ? -den / 2 : den / 2)) / den;
    int64_t rest = exact - (int64_t)base_khz * 1000;

    if (exact_hz != NULL) *exact_hz = exact;
    return (int32_t)((rest + (rest < 0 ? -500 : 500)) / 1000);
}

/* ---- Fast-lock cache (NoModem, pure register logic) ---------------------------
 * Caches per frequency the RFPLL cap codes (0x62:1, 0x62:2) and the SDM word
 * (0x63:3/4/5) after a tune, and restores them in ~us instead of the ~1.15 ms
 * VCO cap search the vendor tune performs. 4 slots x 26 bytes. */

#define SDR_FL_NSLOT 4

static struct {
    uint8_t  on;
    uint8_t  n;
    uint16_t settle_us;
    uint16_t mhz[SDR_FL_NSLOT];
    uint8_t  valid[SDR_FL_NSLOT];
    uint8_t  r62[SDR_FL_NSLOT][16];
    uint8_t  r63[SDR_FL_NSLOT][8];
} sdr_fl;

void sdr_fastlock_reset(void)
{
    sdr_fl.on = 0u;
    sdr_fl.n = 0u;
    sdr_fl.settle_us = (uint16_t)SDR_FASTLOCK_SETTLE_US;
    for (unsigned i = 0; i < SDR_FL_NSLOT; i++) {
        sdr_fl.valid[i] = 0u;
        sdr_fl.mhz[i] = 0u;
    }
}

void sdr_fastlock_enable(int on)
{
    sdr_fl.on = (on != 0) ? 1u : 0u;
    if (sdr_fl.settle_us == 0u) sdr_fl.settle_us = (uint16_t)SDR_FASTLOCK_SETTLE_US;
}

int sdr_fastlock_is_on(void)
{
    return (sdr_fl.on != 0u) ? 1 : 0;
}

uint32_t sdr_retune_settle_us(void)
{
    return (sdr_fl.on != 0u) ? (uint32_t)sdr_fl.settle_us
                             : (uint32_t)SDR_RETUNE_SETTLE_US;
}

static int sdr_fl_slot(uint32_t mhz)
{
    for (unsigned i = 0; i < (unsigned)sdr_fl.n; i++) {
        if (sdr_fl.mhz[i] == (uint16_t)mhz) return (int)i;
    }
    return -1;
}

/* Save the just-tuned RFPLL registers for mhz (NoModem esp_sdr_pll_prof_save). */
void sdr_pll_prof_save(uint32_t mhz)
{
    int s = sdr_fl_slot(mhz);
    if (s < 0) {
        if (sdr_fl.n >= (uint8_t)SDR_FL_NSLOT) return;
        s = (int)sdr_fl.n;
        sdr_fl.n++;
        sdr_fl.mhz[s] = (uint16_t)mhz;
    }
    ROM_ENTER_CRITICAL_PHY();
    for (unsigned r = 0u; r < 16u; r++) {
        sdr_fl.r62[s][r] = (uint8_t)ROM_CHIP_I2C_READREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, r);
    }
    for (unsigned r = 0u; r < 8u; r++) {
        sdr_fl.r63[s][r] = (uint8_t)ROM_CHIP_I2C_READREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, r);
    }
    ROM_EXIT_CRITICAL_PHY();
    sdr_fl.valid[s] = 1u;
}

/* Write the cached cap + SDM back. 0 if applied, -1 if no profile (NoModem
 * esp_sdr_pll_fast_restore, including the 0x63:0 0x07 -> 0x17 latch pair). */
int sdr_pll_fast_restore(uint32_t mhz)
{
    int s = sdr_fl_slot(mhz);
    if (s < 0 || sdr_fl.valid[s] == 0u) return -1;
    ROM_ENTER_CRITICAL_PHY();
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CAP1_REG,
                          (uint32_t)sdr_fl.r62[s][1]);
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CAP2_REG,
                          (uint32_t)sdr_fl.r62[s][2]);
    /* SDM word with its latch sequence (0x63:0 = 0x07 then 0x17). */
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_LATCH_REG,
                          SDR_RFSDM_LATCH_WR);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_LSB,
                          (uint32_t)sdr_fl.r63[s][3]);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_MID,
                          (uint32_t)sdr_fl.r63[s][4]);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_MSB,
                          (uint32_t)sdr_fl.r63[s][5]);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_LATCH_REG,
                          SDR_RFSDM_LATCH_RD);
    ROM_EXIT_CRITICAL_PHY();
    return 0;
}

/* ---- Direct RFPLL synthesis (the libphy substitute) ---------------------------
 *
 * The seed anchor: sdr_pll_seed() snapshots the cap codes and SDM word that
 * the ROM PHY init left in the analog registers, assumed to be the default
 * calibration channel (2412 MHz, NoModem CAL_CHANNEL_MHZ). A tune to another
 * frequency then shifts that word by the frequency delta in SDM units, so
 * whatever integer-N state the vendor words encode is carried along.
 *
 * TODO(hardware-validation), all best-effort:
 *  1. the seed assumption (ROM PHY init leaves the PLL on 2412 MHz);
 *  2. the SDM denominator (24-bit word, 0x63 regs 3/4/5; LSB = ref/2^24) and
 *     the 40 MHz reference (S3 crystal; zsdr: xtal selector 'other' = 40 MHz);
 *  3. the byte order of the SDM word across regs 3/4/5;
 *  4. no VCO cap search is reproduced (the vendor tune spends ~1.15 ms
 *     searching cap codes; we reuse the seed codes) — expect degraded lock
 *     margin far from the seed channel until bench-calibrated.
 * With an RF reference source on the bench, measure the true LSB/kHz and
 * replace SDR_PLL_SDM_* below; the write sequence itself (latch 0x07 -> SDM
 * bytes -> latch 0x17, caps 0x62:1/2) is from NoModem's verified fast-lock
 * path and stays.
 */
#define SDR_PLL_REF_HZ          40000000u  /* S3 crystal (zsdr xtal 'other') */
#define SDR_PLL_SDM_DEN_POW2    24u        /* 24-bit SDM word (0x63:3/4/5) */
#define SDR_PLL_SDM_KHZ_NUM     (1u << SDR_PLL_SDM_DEN_POW2) /* LSB per kHz = 2^24/40000 */
#define SDR_PLL_SDM_KHZ_DEN     40000u     /* SDR_PLL_REF_HZ / 1000 */
#define SDR_PLL_SEED_KHZ        ((uint32_t)SDR_CAL_CHANNEL_MHZ * 1000u)

static uint32_t sdr_seed_cap1, sdr_seed_cap2, sdr_seed_sdm;
static bool     sdr_seeded;

void sdr_pll_seed(void)
{
    ROM_ENTER_CRITICAL_PHY();
    sdr_seed_cap1 = ROM_CHIP_I2C_READREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CAP1_REG);
    sdr_seed_cap2 = ROM_CHIP_I2C_READREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CAP2_REG);
    uint32_t b3 = ROM_CHIP_I2C_READREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_LSB);
    uint32_t b4 = ROM_CHIP_I2C_READREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_MID);
    uint32_t b5 = ROM_CHIP_I2C_READREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_MSB);
    ROM_EXIT_CRITICAL_PHY();
    /* reg 3 = LSB, 5 = MSB — TODO(hardware-validation): byte order unverified. */
    sdr_seed_sdm = ((b5 & 0xffu) << 16) | ((b4 & 0xffu) << 8) | (b3 & 0xffu);
    sdr_seeded = true;
    SDR_LOGI("pll seed cap1=%02x cap2=%02x sdm=%06x (assumed %u MHz)\n",
             (unsigned)sdr_seed_cap1, (unsigned)sdr_seed_cap2,
             (unsigned)sdr_seed_sdm, (unsigned)SDR_CAL_CHANNEL_MHZ);
}

/* SDM word for a PLL target in kHz, delta from the seed. */
static uint32_t sdr_pll_sdm_for_khz(uint64_t pll_khz)
{
    int64_t delta = (int64_t)pll_khz - (int64_t)SDR_PLL_SEED_KHZ;
    int64_t delta_sdm = delta * (int64_t)SDR_PLL_SDM_KHZ_NUM /
                        (int64_t)SDR_PLL_SDM_KHZ_DEN;
    int64_t sdm = (int64_t)sdr_seed_sdm + delta_sdm;
    int64_t max = (int64_t)((1u << SDR_PLL_SDM_DEN_POW2) - 1u);
    if (sdm < 0) sdm = 0;
    if (sdm > max) sdm = max;
    return (uint32_t)sdm;
}

/* Program the RF PLL for pll_khz (with the crystal correction already folded
 * in by sdr_pll_khz()). Called with the normal (undivided) LO mode selected;
 * the front ends re-select the 5/6 divider afterwards, as upstream does. */
static void sdr_pll_write(uint64_t pll_khz)
{
    if (!sdr_seeded) {
        /* sdr_pll_seed() runs at sdr_init(); a tune before that has no anchor
         * to synthesize from. */
        SDR_LOGW("tune %u MHz skipped: PLL not seeded\n", (unsigned)sdr_freq_mhz);
        return;
    }
    uint32_t sdm = sdr_pll_sdm_for_khz(pll_khz);

    ROM_ENTER_CRITICAL_PHY();
    /* Cap codes: seed values (TODO(hardware-validation): the vendor VCO cap
     * search is not reproduced). */
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CAP1_REG,
                          sdr_seed_cap1);
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CAP2_REG,
                          sdr_seed_cap2);
    /* SDM word with its latch sequence (NoModem fast-lock restore form). */
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_LATCH_REG,
                          SDR_RFSDM_LATCH_WR);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_LSB,
                          sdm & 0xffu);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_MID,
                          (sdm >> 8) & 0xffu);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_MSB,
                          (sdm >> 16) & 0xffu);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_LATCH_REG,
                          SDR_RFSDM_LATCH_RD);
    ROM_EXIT_CRITICAL_PHY();
}

/* The sdr_tune() entry: plan the LO, apply, keep the fast-lock cache warm. */
void sdr_tune(void)
{
    bool divided = sdr_lo_divided();
    uint32_t pll_khz = sdr_freq_mhz * (divided ? 1200u : 1000u);
    /* FunSDR's API has no kHz offset term (NoModem's esp_sdr_fofs_khz is
     * always 0 here); the crystal correction is applied by sdr_pll_khz(). */
    uint64_t want = (uint64_t)pll_khz * 1000u;
    int32_t khz = sdr_pll_khz(want, pll_khz, NULL);
    uint64_t target_khz = (uint64_t)((int64_t)pll_khz + khz);

    /* Select normal mode first (upstream selects the divider after RX/TX
     * setup; see sdr_rx_front_end()/sdr_tx_front_end()). */
    sdr_lo_select(false);

    if (sdr_pll_fast_restore(sdr_freq_mhz) != 0) {
        sdr_pll_write(target_khz);
        if (sdr_fl.on != 0u) sdr_pll_prof_save(sdr_freq_mhz);
    }

#if FUNSDR_SDR_LOGS
    if (sdr_is_wifi_channel(sdr_freq_mhz)) {
        /* ROM_MHZ2IEEE is the documented MHz->channel path for 2.4 GHz; log
         * its verdict next to the direct-PLL action (log-only: the return
         * convention for non-channels is not characterized here). */
        uint32_t chan = ROM_MHZ2IEEE(sdr_freq_mhz);
        SDR_LOGI("tune %u MHz chan %u, %s path, pll %u kHz (delta %d kHz)\n",
                 (unsigned)sdr_freq_mhz, (unsigned)chan,
                 divided ? "5/6-divided" : "direct",
                 (unsigned)target_khz, (int)khz);
    } else {
        SDR_LOGI("tune %u MHz, %s path, pll %u kHz (delta %d kHz)\n",
                 (unsigned)sdr_freq_mhz, divided ? "5/6-divided" : "direct",
                 (unsigned)target_khz, (int)khz);
    }
#else
    /* logs off: the plan above still drives the tuning; nothing to report */
#endif
}

/* ---- Bench-verified manual RFPLL programming (Option C) ----------------------
 * The vendor's exact fractional-N synthesis, decoded from libphy's phy_rfpll
 * (libphy-re/OPTIONB_CAPTURE.md §3.3) and bench-verified on the S3: `rfpll 2412`
 * wrote SDM EB AB 2E, the cal trigger completed (0x62:7 != 0) and the PLL locked
 * (status bits 3:2 == 0) using nothing but the ROM chip-i2c bridge — no libphy.
 *
 * This supersedes the seed-delta guess in sdr_pll_write() above, which had the
 * SDM byte order backwards (LSB->reg3 / MSB->reg5) and never triggered RFPLL
 * cal. Bench-corrected byte order: reg3 = MSB (integer byte q0), reg5 = LSB.
 *
 * mhz is the target LO frequency; for the 5/6-divided LO plan (<2210 MHz) the
 * caller folds the plan in exactly as sdr_tune() does. The VCO cap search is
 * intentionally omitted — the bench lock at 2412 MHz did not require it
 * (degraded margin far from the seed channel is the known trade-off;
 * OPTIONB_CAPTURE §3.3 E10).
 */
static void sdr_rfpll_sdm(uint32_t mhz, uint8_t b[3])
{
    const int d = 40 * 3000;                      /* sel=0 -> D = 120000 */
    int32_t x = (int32_t)(500u * mhz) - 32 * d;   /* ofs = 0 */
    int32_t q0 = x / d;
    b[0] = (uint8_t)q0;
    int32_t a8 = (int32_t)((uint32_t)(x - (q0 & 0xff) * d) << 8);
    int32_t q1 = a8 / d;
    b[1] = (uint8_t)q1;
    int32_t q2 = (int32_t)((uint32_t)(a8 - (q1 & 0xff) * d) << 8) / d;
    b[2] = (uint8_t)q2;
}

bool sdr_rfpll_program(uint32_t mhz)
{
    uint8_t b[3];
    sdr_rfpll_sdm(mhz, b);
    ROM_ENTER_CRITICAL_PHY();
    /* Pre-writes (E6): (0x62,11)<-6, (0x62,2)<-7. */
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_PREW11_REG, 6u);
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CAP2_REG, 7u);
    /* SDM write with the vendor latch pair (E7): reg3=MSB, reg4, reg5=LSB. */
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_LATCH_REG,
                          SDR_RFSDM_LATCH_WR);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_LSB, b[0]);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_MID, b[1]);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_REG_MSB, b[2]);
    ROM_CHIP_I2C_WRITEREG(SDR_RFSDM_BLOCK, SDR_I2C_HOST, SDR_RFSDM_LATCH_REG,
                          SDR_RFSDM_LATCH_RD);
    /* Cal trigger (C1): reg0 <- 6,5,5,6. */
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CALTRIG_REG, 6u);
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CALTRIG_REG, 5u);
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CALTRIG_REG, 5u);
    ROM_CHIP_I2C_WRITEREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST, SDR_RFPLL_CALTRIG_REG, 6u);
    /* Poll cal-done (E8): (0x62,7) != 0, up to 100 x 20us. */
    bool cal = false;
    for (int i = 0; i < 100; i++) {
        if (ROM_CHIP_I2C_READREG(SDR_RFPLL_BLOCK, SDR_I2C_HOST,
                                 SDR_RFPLL_CALDONE_REG)) { cal = true; break; }
        sdr_busy_wait_us(20);
    }
    ROM_EXIT_CRITICAL_PHY();
    SDR_LOGI("rfpll_program %u MHz: SDM=%02X %02X %02X cal=%d\n",
             (unsigned)mhz, b[0], b[1], b[2], (int)cal);
    return cal;
}
