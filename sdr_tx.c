/*
 * FunSDR — transmit: DAC bank bursts through the dump engine's DAC-side
 * mirror register.
 *
 * Ported from NoModem components/esp_sdr/src/esp_sdr_tx.c (tx front end,
 * esp_sdr_dac_begin/feed/end semantics) — GPL-3.0-or-later there, based on
 * ESPARGOS esp-sdr. FunSDR is AGPL-3.0-or-later; attribution kept per
 * PLAN.md.
 *
 * Simplifications vs NoModem (documented in the final porting report):
 *  - one static buffer: the fixed SDR_BANK_ADDR bank doubles as the TX sample
 *    buffer (NoModem stages three banks at 0x3fcd0000/0x3fcc0000/0x3fcb0000;
 *    on stock ESP32fun the lower two held the .data/.bss window and stack;
 *    the FunSDR dram patch (README "Memory budget") moved those up, so the
 *    lower banks are free again — but the DAC bank-select bit mapping beyond
 *    bit 2 is unverified, so the single-bank design stands.
 *    TODO(hardware-validation): multi-bank staged TX if bursts outgrow one
 *    bank);
 *  - no timed staging (fire_frame_exact) — sdr_tx() is a blocking burst;
 *  - no TX power ladder: force_tx_gain() is a closed librftest call writing
 *    gain memory slot 0, and no reference gives its register recipe, so
 *    bursts radiate at the vendor default gain. TODO(hardware-validation).
 */

#include "sdr_regs.h"
#include "sdr_rom.h"
#include "sdr.h"

uint32_t sdr_dac_saved_owner = 0;

/* TX burst length cap: the bank holds 16384 words, the engine's characterized
 * maximum is 16380 (SDR_CAPTURE_COUNT_MAX); at the fixed 40 MS/s DAC rate that
 * is 409.5 us of RF per burst. Longer requests are capped (sdr.h documents
 * the cap), not rejected. */
#define SDR_TX_MAX_WORDS SDR_CAPTURE_COUNT_MAX

/* ---- TX front end ------------------------------------------------------------ */

void sdr_tx_front_end(bool retune)
{
    /* NoModem esp_sdr_tx_front_end(): workmode, RX off, TX on, TX gain,
     * lo_select(divided), force_txon_mode(1,0,0). The TX power ladder
     * (force_tx_gain) is librftest — unavailable, see file header. */
    if (retune) sdr_tune();
    ROM_PBUS_WORKMODE();
    sdr_xpd_rx_on(0u);
    sdr_xpd_tx_on(1u);
    sdr_set_txclk(1u); /* TX sample clock for the DAC pass */
    /* esp_sdr_tune() leaves the 5/6 LO divider off: select it after TX setup,
     * or the divider band goes out at 6/5 (NoModem). */
    sdr_lo_select(sdr_lo_divided());
    sdr_fe_txon(1u); /* without a frame in flight the MAC never enables TX */
}

int sdr_dac_begin(void)
{
    if (!sdr_ready) return FUNSDR_ENODEV;
    sdr_tx_front_end(true);
    sdr_busy_wait_us(sdr_retune_settle_us());
    sdr_dac_saved_owner = FUN_REG(SDR_SRAM_OWNER_REG);
    return FUNSDR_OK;
}

/* ---- DAC pass ------------------------------------------------------------------- */

/* Arm, trigger and wait for one DAC pass over the SDR_BANK_ADDR bank at the
 * fixed 40 MS/s rate. The bank must already hold the packed words and be
 * CPU-owned. Runs inside the PHY critical section: while the DAC engine owns
 * the bank the CPU must not touch it. */
int sdr_dac_fire(uint32_t words)
{
    uint32_t ctrl = SDR_DUMP_CTRL_RUN | (words & SDR_DUMP_CTRL_COUNT_M);

    ROM_ENTER_CRITICAL_PHY();
    /* The DAC engine reads the bank the owner register points at; the DAC
     * trigger register (0x60033d64) mirrors the dump control bit layout. */
    FUN_REG(SDR_DAC_TRIG_REG) = 0u;
    FUN_REG(SDR_SRAM_OWNER_REG) = (sdr_dac_saved_owner & ~SDR_SRAM_OWNER_M) |
                                  SDR_SRAM_OWNER_BANK;
    FUN_REG(SDR_DAC_TRIG_REG) = ctrl;                        /* arm */
    FUN_REG(SDR_DAC_TRIG_REG) = ctrl | SDR_DUMP_CTRL_TRIGGER; /* trigger... */
    FUN_REG(SDR_DAC_TRIG_REG) = ctrl;                         /* ...as a pulse */

    uint32_t start = fun_cycle_count();
    bool done;
    do {
        done = (FUN_REG(SDR_DAC_TRIG_REG) & SDR_DUMP_CTRL_DONE) != 0u;
    } while (!done &&
             (uint32_t)(fun_cycle_count() - start) <
                 SDR_DUMP_TIMEOUT_US * sdr_cycles_per_us());

    FUN_REG(SDR_DAC_TRIG_REG) = 0u;
    FUN_REG(SDR_DUMP_CTRL_REG) = 0u;
    FUN_REG(SDR_SRAM_OWNER_REG) = sdr_dac_saved_owner;
    ROM_EXIT_CRITICAL_PHY();

    return done ? FUNSDR_OK : FUNSDR_ETIMEOUT;
}

void sdr_dac_end(void)
{
    /* NoModem esp_sdr_dac_end(): halt, restore the owner, back to RX. The
     * owner and register clears already ran in sdr_dac_fire(); the front end
     * turn-back is the missing piece. */
    sdr_rx_resume();
}

/* ---- API -------------------------------------------------------------------------- */

/* Raw transmit word for the DAC bank: I in bits 9:0, Q in bits 19:10
 * (NoModem esp_sdr_tx_word — note this is the same layout funsdr.h defines
 * for receive words; see the unpack note in sdr_rx.c). */
static uint32_t sdr_tx_word(int16_t i, int16_t q)
{
    return ((uint32_t)(uint16_t)i & 0x3ffu) |
           (((uint32_t)(uint16_t)q & 0x3ffu) << 10u);
}

int sdr_tx(const int16_t *i, const int16_t *q, uint32_t n)
{
    if (!sdr_ready) return FUNSDR_ENODEV;
    if (i == NULL || q == NULL || n == 0u) return FUNSDR_EINVAL;
    if (n > (uint32_t)SDR_TX_MAX_WORDS) n = (uint32_t)SDR_TX_MAX_WORDS;

    if (sdr_dac_begin() != FUNSDR_OK) return FUNSDR_ENODEV;

    /* Feed: pack the caller's samples into the bank while the CPU owns it
     * (NoModem: "the engine only sees bank writes made while the CPU owns
     * it"). */
    volatile uint32_t *bank = (volatile uint32_t *)(uintptr_t)SDR_BANK_ADDR;
    for (uint32_t w = 0u; w < n; w++) {
        bank[w] = sdr_tx_word(i[w], q[w]);
    }

    int ret = sdr_dac_fire(n);
    sdr_dac_end();

    if (ret != FUNSDR_OK) {
        sdr_stat_timeouts++;
        SDR_LOGE("tx timeout (%u words)\n", (unsigned)n);
        return ret;
    }
    sdr_stat_tx_bursts++;
    return FUNSDR_OK;
}

int sdr_tx_tone(int enable, int32_t offset_hz, int atten_db)
{
    (void)enable;
    (void)offset_hz;
    (void)atten_db;
    /* The radio's internal tone generator lives in closed libphy/librftest:
     * NoModem's stop_tx_tone() and the librftest tone hooks are library calls
     * (zsdr_priv.h S3 catalog) and no reference gives their register recipe,
     * so FunSDR cannot enable a diagnostic tone. FUNSDR_ENODEV, not fake
     * success. TODO(hardware-validation): bench-derive the tone registers or
     * synthesize the tone in software as a chirped sdr_tx() burst instead. */
    return FUNSDR_ENODEV;
}
