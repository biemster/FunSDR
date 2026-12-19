/*
 * FunSDR — receive: gain handling and the dump-engine snapshot capture.
 *
 * Ported from NoModem components/esp_sdr/src/esp_sdr_rx.c (rx front end,
 * gain state, dump arm/disarm, capture_locked) — GPL-3.0-or-later there,
 * based on ESPARGOS esp-sdr; and from ESPARGOS main/targets/esp32s3/
 * receiver.c capture() for the exact S3 register recipe (owner 0x600c101c,
 * control 0x60033d5c, lanes 0x60033d90). FunSDR is AGPL-3.0-or-later;
 * attribution kept per PLAN.md.
 *
 * De-IDF'd: mutexes are no-ops (single thread), esp_timer waits are
 * fun_cycle_count() spins, and the bank is the fixed SDR_BANK_ADDR aperture
 * (SOC_RESERVE_MEMORY_REGION dropped — outside every ESP32fun window).
 */

#include "sdr_regs.h"
#include "sdr_rom.h"
#include "sdr.h"

/* ---- Gain state ------------------------------------------------------------ */

/* sdr.h API: index 0 = auto (hardware AGC), otherwise a manual gain-table
 * index. */
int32_t sdr_gain_index   = 0;  /* 0 = hardware AGC in charge */
int32_t sdr_gain_latched = -1; /* gain index of the last capture's last word */

/* Largest calibrated low-table index the vendor gain code pinned during
 * tuning (NoModem gain_max(); ESPARGOS burst_gain.h limits the S3 to 82).
 * Only consulted on the manual-gain path. */
#if FUNSDR_SDR_RX_GAIN_FORCE
static uint32_t sdr_gain_max(void)
{
    uint32_t max = (SDR_AGC_FORCE_REG & SDR_AGC_GAIN_MAX_M) >> 8u;
    return (max <= (uint32_t)SDR_AGC_GAIN_MAX_VALID) ? max : 0u;
}

/*
 * Manual gain, best effort. ROM_RX_GAIN_FORCE is UNVERIFIED in sdr_rom.h;
 * esp-sdr's rx_gain_verify.c uses the S3 ROM entry as
 *   rom_rx_gain_force(unsigned manual, unsigned index)
 * and verifies the forced-index field afterwards (0x6001c02c: flag bit 23,
 * index bits 31:24). TODO(hardware-validation): confirm the two-argument
 * signature against the ROM on a real S3 before trusting manual gains.
 * The PHY-table verification of rx_gain_verify.c (g_phyFuns hook + PBUS
 * readback 0x60006118/0x6000611c) needs the closed libphy gain tables and is
 * not reproduced; we only check the field latched.
 */
typedef void (*sdr_rom_gain_force_t)(uint32_t manual, uint32_t index);

static bool sdr_gain_force_apply(uint32_t index)
{
    sdr_rom_gain_force_t fn = (sdr_rom_gain_force_t)(uintptr_t)ROM_RX_GAIN_FORCE;
    if (index > sdr_gain_max()) return false;
    fn(1u, index);          /* manual force */
    fn(1u, index);          /* repeat: the force crosses clock domains; one
                             * back-to-back pair is not always a clean pulse
                             * (ESPARGOS rx_gain_force.h) */
    uint32_t reg = SDR_AGC_FORCE_REG;
    return ((reg & SDR_AGC_FORCE_FLAG) != 0u) &&
           (((reg & SDR_AGC_FORCE_INDEX_M) >> 24u) == index);
}

static void sdr_gain_release(void)
{
    sdr_rom_gain_force_t fn = (sdr_rom_gain_force_t)(uintptr_t)ROM_RX_GAIN_FORCE;
    fn(0u, 40u);            /* hand control back to the hardware AGC */
}

/* Forced gains are occasionally lost (NoModem GAIN_REFRESH_MS note); FunSDR
 * re-applies the manual index at every capture instead of tracking age. */
static void sdr_gain_apply(void)
{
    if (sdr_gain_index > 0) {
        (void)sdr_gain_force_apply((uint32_t)sdr_gain_index);
    }
    /* index 0: the hardware AGC is in charge, nothing to write */
}
#else
/* Default build: no verified gain-force path exists without librftest/IDF
 * (ROM_RX_GAIN_FORCE is UNVERIFIED), so manual gains are refused by
 * sdr_rx_set_gain() and the AGC always stays in charge. */
static void sdr_gain_apply(void)
{
    /* hardware AGC in charge — nothing to do */
}
#endif /* FUNSDR_SDR_RX_GAIN_FORCE */

int sdr_rx_set_gain(uint8_t index)
{
    if (!sdr_ready) return FUNSDR_ENODEV;
#if !FUNSDR_SDR_RX_GAIN_FORCE
    if (index != 0u) {
        /* sdr.h: "returns FUNSDR_ENODEV if the ROM hook is not usable". */
        return FUNSDR_ENODEV;
    }
#else
    if (index != 0u && (uint32_t)index > sdr_gain_max()) return FUNSDR_EINVAL;
#endif
    sdr_gain_index = (int32_t)index;
    if (index == 0u) {
#if FUNSDR_SDR_RX_GAIN_FORCE
        sdr_gain_release();
#endif
        /* As upstream: releasing the force hands control back to the AGC;
         * a fresh front-end setup refreshes the rest of the RX path. */
        sdr_rx_prepare();
    }
    return FUNSDR_OK;
}

/* ---- RX front end ------------------------------------------------------------ */

void sdr_rx_front_end(bool retune, uint32_t settle_us)
{
    /* NoModem rx_front_end():
     *   retune?, phy_stop_tx_tone(1), force_txon_mode(0,0,0),
     *   pbus_workmode, xpd_tx_off, xpd_rx_on(1), set_rxclk_en(1),
     *   gain_apply, lo_select(divided), busy wait.
     * phy_stop_tx_tone(1) is a closed libphy call with no IDF-less
     * equivalent; FunSDR never enables the tone generator (sdr_tx_tone is
     * FUNSDR_ENODEV), so there is nothing to stop — documented omission. */
    if (retune) sdr_tune();
#if FUNSDR_RX_FE_TXON
    sdr_fe_txon(0u); /* force_txon_mode(0,0,0): front end back from force-TX */
#else
    /* Bench round 2: the FE-block RMW at 0x60006000 faults while the radio
     * is only partially brought up (unclocked FE bus returns garbage;
     * LoadProhibited in sdr_fe_txon). Power-on default is already
     * not-force-TX, so the RX path skips the clear (sdr.h knob). The TX
     * path still sets the bit when bursts are needed — revisit both once
     * the PHY bring-up is complete. */
#endif
    ROM_PBUS_WORKMODE();
    sdr_xpd_tx_off();
    sdr_xpd_rx_on(1u);
    sdr_set_rxclk(1u);
    sdr_gain_apply();
    /* The 5/6 LO divider is selected after RX setup, as upstream. */
    sdr_lo_select(sdr_lo_divided());
    sdr_busy_wait_us(settle_us);
}

void sdr_rx_prepare(void)
{
    /* retune + the (short, with fast-lock) retune settle. */
    sdr_rx_front_end(true, sdr_retune_settle_us());
}

void sdr_rx_resume(void)
{
    /* Back to RX after a transmission; NoModem uses the turnaround settle
     * (3 ms) unless fast-lock is on, which shortens it. */
    uint32_t settle = sdr_fastlock_is_on() ? sdr_retune_settle_us()
                                           : (uint32_t)SDR_RETUNE_SETTLE_US;
    sdr_rx_front_end(true, settle);
}

/* ---- Dump engine -------------------------------------------------------------- */

/* Point the engine at the receive I/Q and at the capture bank; returns the
 * SRAM owner value to restore (NoModem esp_sdr_dump_arm + receiver.c). */
static uint32_t sdr_dump_arm(void)
{
    uint32_t saved = SDR_SRAM_OWNER_REG;
    SDR_DUMP_CTRL_REG = 0u;
    SDR_DUMP_LANE_REG = SDR_DUMP_LANE_IQ;
    SDR_SRAM_OWNER_REG = (saved & ~SDR_SRAM_OWNER_M) | SDR_SRAM_OWNER_BANK;
    return saved;
}

static void sdr_dump_disarm(uint32_t saved)
{
    SDR_DUMP_CTRL_REG = 0u;
    SDR_SRAM_OWNER_REG = saved;
}

/* ---- Snapshot capture ----------------------------------------------------------- */

int sdr_capture(int16_t *i, int16_t *q, uint32_t n)
{
    if (!sdr_ready) return FUNSDR_ENODEV;
    if (i == NULL || q == NULL || n == 0u) return FUNSDR_EINVAL;
    if (n > (uint32_t)SDR_CAPTURE_COUNT_MAX) {
        /* 16380, not SDR_CAPTURE_MAX: word 16384 would set control bit 14,
         * which NoModem identifies as the ring/wide flag. */
        return FUNSDR_EINVAL;
    }

    volatile uint32_t *bank = (volatile uint32_t *)(uintptr_t)SDR_BANK_ADDR;
    uint32_t w;

    /* Marker fill while the CPU owns the bank (ESPARGOS how-it-works step 2):
     * a word still holding the marker afterwards means the engine never wrote
     * it. */
    for (w = 0u; w < n; w++) bank[w] = 0xa5a0055au;

    /* Everything between the two critical calls keeps the engine in charge of
     * the bank; the CPU must not read it in there (returns garbage). */
    ROM_ENTER_CRITICAL_PHY();
    uint32_t saved = sdr_dump_arm();

    uint32_t ctrl = SDR_DUMP_CTRL_RUN | SDR_DUMP_CTRL_16MSPS |
                    (n & SDR_DUMP_CTRL_COUNT_M);
    SDR_DUMP_CTRL_REG = ctrl;
    SDR_DUMP_CTRL_REG = ctrl | SDR_DUMP_CTRL_TRIGGER; /* pulse */
    SDR_DUMP_CTRL_REG = ctrl;

    uint32_t start = fun_cycle_count();
    bool done;
    do {
        done = (SDR_DUMP_CTRL_REG & SDR_DUMP_CTRL_DONE) != 0u;
    } while (!done &&
             (uint32_t)(fun_cycle_count() - start) <
                 SDR_DUMP_TIMEOUT_US * sdr_cycles_per_us());

    sdr_dump_disarm(saved);
    ROM_EXIT_CRITICAL_PHY();

    if (!done) {
        sdr_stat_timeouts++;
        SDR_LOGE("capture timeout (%u words)\n", (unsigned)n);
        return FUNSDR_ETIMEOUT;
    }
    /* Short-capture check (NoModem capture_locked): the engine fills the bank
     * in order, so a surviving marker means a truncated run. */
    if (bank[0] == 0xa5a0055au || bank[n - 1u] == 0xa5a0055au) {
        sdr_stat_timeouts++;
        SDR_LOGE("capture short (%u words)\n", (unsigned)n);
        return FUNSDR_ETIMEOUT;
    }

    /* Unpack to signed 16-bit I/Q per the funsdr.h word layout (bits 9:0 I,
     * 19:10 Q) and record the gain index of the last word.
     * NOTE: NoModem observed the S3 receive words carrying Q in the LOW
     * field (checked against a known carrier; esp_sdr_rx.h unpacks I from
     * bits 19:10) — the opposite of the shared funsdr.h layout used here and
     * of the DAC word format. TODO(hardware-validation): if the captured
     * spectrum looks I/Q-swapped, exchange the two funsdr_signext10()
     * arguments below (and mirror the finding in funsdr.h). */
    uint32_t last = bank[n - 1u];
    sdr_gain_latched = (int32_t)((last >> SDR_WORD_G_SHIFT) & 0xffu);
    for (w = 0u; w < n; w++) {
        uint32_t word = bank[w];
        i[w] = funsdr_signext10(word);
        q[w] = funsdr_signext10(word >> SDR_WORD_Q_SHIFT);
    }

    sdr_stat_captures++;
    return FUNSDR_OK;
}

uint32_t sdr_capture_gain(uint32_t n)
{
    (void)n; /* the recorded index covers the whole last capture */
    return (sdr_gain_latched < 0) ? 0u : (uint32_t)sdr_gain_latched;
}
