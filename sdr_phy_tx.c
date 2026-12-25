/*
 * FunSDR — Bank-1 40 MS/s DAC transmit session. See sdr_phy_tx.h.
 *
 * Register recipe: zsdr 10-dump-and-dac-engine.md dactrig() (RUN+count,
 * TRIGGER pulse, poll DONE, clear DUMP_CTRL_REG) + the in-tree legacy
 * sdr_tx.c/sdr_ring.c idiom (owner dance inside ROM_ENTER_CRITICAL_PHY,
 * cycle-counted DONE timeout). The legacy path fires Bank 2 (0x3fcd0000,
 * which collides with .text under esp32fun and is gated behind
 * sdr_ready == false); this path fires Bank 1 — the bank the verified phy
 * probe already owns — at the DAC's real 40 MS/s rate.
 *
 * Attribution: NoModem components/esp_sdr (AGPL-3.0) / ESPARGOS (GPL-3.0)
 * via sdr_tx.c; the 40 MS/s rate, bank map and force-TX-on requirement per
 * zsdr's measured register docs.
 */
#include "sdr_phy_tx.h"

#include "funsdr.h"
#include "sdr_phy.h"
#include "sdr_regs.h"
#include "sdr_rom.h"

/* Owner bit 1 -> Bank 1 (0x3fcc0000): zsdr's bank table ("second bank, for
 * DAC and capture") and NoModem dac_bank_select_value() (BIT(1)). Not
 * SDR_SRAM_OWNER_BANK (bit 2 = 0x3fcd0000): that bank aliases .text under
 * esp32fun — see sdr_phy.h. */
#define SDR_PHY_TX_OWNER_BANK1 0x2u

static uint32_t sdr_phy_tx_saved_owner;
static bool     sdr_phy_tx_armed;

int sdr_phy_tx_prepare(void)
{
    /* The phy LO must be up and locked: TX rides it, there is no separate
     * tune here (retuning would move the verified LO). */
    if (!sdr_phy_up() || !sdr_phy_locked()) return FUNSDR_ENODEV;
    if (sdr_phy_tx_armed) return FUNSDR_EINVAL;

    /* NoModem esp_sdr_tx_front_end() minus the tune: workmode, RX xpd off,
     * TX xpd on, TXCLK on, force-TX-on. Workmode resets AGC_FORCE; every
     * capture re-forces gain and sdr_phy_tx_finish() restores the RX chain,
     * so the RX side is unaffected. Settle mirrors the legacy TX begin (the
     * retune settle is pure margin here — no retune happens). */
    ROM_PBUS_WORKMODE();
    sdr_xpd_rx_on(0u);
    sdr_xpd_tx_on(1u);
    sdr_set_txclk(1u);
    sdr_fe_txon(1u);
    sdr_busy_wait_us(SDR_RETUNE_SETTLE_US);

    sdr_phy_tx_saved_owner = SDR_SRAM_OWNER_REG;
    sdr_phy_tx_armed = true;
    return FUNSDR_OK;
}

int sdr_phy_tx_fire(uint32_t words)
{
    if (words < SDR_PHY_TX_MIN_WORDS || words > SDR_PHY_TX_MAX_WORDS) {
        return FUNSDR_EINVAL;
    }
    if (!sdr_phy_tx_armed) return FUNSDR_ENODEV;

    /* 40 MS/s: bit 15 CLEAR (zsdr measured: 1 = 80 MS/s, 0 = 40 MS/s; bit 16
     * has no effect on the DAC side). Legacy sdr_dac_fire() ran the same
     * rate — its comment always said "fixed 40 MS/s". */
    uint32_t ctrl = SDR_DUMP_CTRL_RUN | (words & SDR_DUMP_CTRL_COUNT_M);

    ROM_ENTER_CRITICAL_PHY();
    SDR_DAC_TRIG_REG = 0u;                            /* halt any prior pass */
    SDR_SRAM_OWNER_REG = (sdr_phy_tx_saved_owner & ~SDR_SRAM_OWNER_M)
                       | SDR_PHY_TX_OWNER_BANK1;      /* hand Bank 1 over */
    SDR_DAC_TRIG_REG = ctrl;                          /* arm */
    SDR_DAC_TRIG_REG = ctrl | SDR_DUMP_CTRL_TRIGGER;  /* trigger... */
    SDR_DAC_TRIG_REG = ctrl;                          /* ...as a pulse */

    uint32_t start = fun_cycle_count();
    bool done = false;
    do {
        done = (SDR_DAC_TRIG_REG & SDR_DUMP_CTRL_DONE) != 0u;
    } while (!done &&
             (uint32_t)(fun_cycle_count() - start) <
                 SDR_DUMP_TIMEOUT_US * sdr_cycles_per_us());

    SDR_DAC_TRIG_REG = 0u;
    SDR_DUMP_CTRL_REG = 0u;   /* vendor dactrig() clears DUMP_CTRL_REG after TX */
    SDR_SRAM_OWNER_REG = sdr_phy_tx_saved_owner;      /* bank back to the CPU */
    ROM_EXIT_CRITICAL_PHY();

    return done ? FUNSDR_OK : FUNSDR_ETIMEOUT;
}

void sdr_phy_tx_finish(void)
{
    SDR_DAC_TRIG_REG = 0u;
    SDR_DUMP_CTRL_REG = 0u;
    sdr_fe_txon(0u);
    sdr_phy_tx_armed = false;
    /* Back to the verified RX state (fire() already restored the owner). */
    sdr_phy_restore_rx();
}