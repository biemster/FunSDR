/*
 * FunSDR — hardware-verified PHY bring-up + Bank-1 snapshot capture.
 *
 * Port of tools/funsdr-phy-probe.c (probe v3), verified on two ESP32-S3
 * QFN56 rev v0.2 boards. Probe v3 repairs the RX-chain bring-up that left
 * the dump engine writing sentinels (diffs=0): exact clock gating, CI2C
 * reset + BBPLL bias-before-cal, the corrected RFPLL SDM word
 * (x = 4000*mhz - 32*d), exact BBTOP/BIAS values, the 80-entry Wi-Fi RX
 * gain LUT reached through g_phyFuns[0x2C/4], and a PBUS force-mode
 * workaround for a ROM pbus_dbg bug. Like probe v2 it hardcodes the proven
 * Bank-1 (0x3fcc0000, SRAM owner bit 1) recipe, but it now carries its own
 * RFPLL tuning (sdr_phy_tune_rfpll) instead of sdr_tune.c's. Deliberately
 * independent of the legacy sdr_radio.c/sdr_rx.c path; opt-in and bench-safe
 * — the boot path is untouched.
 *
 * Usage: sdr_phy_init(mhz) once (console: `phyinit [mhz]`), then
 * sdr_phy_capture() any number of times (console: `capture [words] [gain]`).
 * Re-running sdr_phy_init() is safe (every write is absolute).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Bank 1: 64 KiB at 0x3fcc0000 (maps to IRAM 0x403B0000, which esp32fun
 * leaves free — Bank 2 at 0x3fcd0000 collides with the firmware .text).
 * The lower half holds the raw dump words; the upper half (+0x4000) holds
 * the DC-removed AC samples. 4096 words keeps both halves disjoint. */
#define SDR_PHY_BANK        0x3fcc0000u
#define SDR_PHY_BANK_AC     (SDR_PHY_BANK + 0x4000u)
#define SDR_PHY_BANK_WORDS  4096u

/* RX gain index the verified bring-up forces, and the largest index of the
 * 80-entry Wi-Fi RX gain LUT (probe v3, loaded through g_phyFuns[0x2C/4];
 * max_idx caps at 79, matching phy_rx_gain.o). */
#define SDR_PHY_INIT_GAIN   65u
#define SDR_PHY_GAIN_MAX    79u

/* Default bring-up channel: Wi-Fi ch 1, the probe's verified frequency. */
#define SDR_PHY_DEFAULT_MHZ 2412u

typedef struct {
    uint32_t done;             /* 1 when the dump engine set DONE */
    uint32_t captured;         /* words different from the sentinel */
    uint32_t diffs;            /* adjacent-word changes (engine writing) */
    int32_t  dc_i, dc_q;       /* removed DC means (rounded) */
    int32_t  i_min, i_max;     /* AC I span */
    int32_t  q_min, q_max;     /* AC Q span */
    int32_t  i_avg, q_avg;     /* AC means */
    uint32_t gain_echo;        /* bits[27:20] of the last word: active gain */
} sdr_phy_capture_t;

/* Full verified bring-up at mhz (SDR_FREQ_MIN_MHZ..SDR_FREQ_MAX_MHZ).
 * Prints the per-step readbacks ([1]..[5]) like the probe did. Returns
 * FUNSDR_OK when the sequence completed (the ROM calls cannot fail) or
 * FUNSDR_EBAND outside the tuning window. RFPLL lock state is reported by
 * sdr_phy_locked(): the sequence completes either way — with the LO off the
 * engine still dumps (noise) samples. Sub-2210 MHz frequencies need the
 * 5/6 LO divider fold (sdr_tune.c) and are NOT covered by the probe; the
 * PLL will simply report UNLOCKED there. */
int  sdr_phy_init(uint32_t mhz);

bool     sdr_phy_up(void);     /* sdr_phy_init() completed at least once */
bool     sdr_phy_locked(void); /* RFPLL VCO inside its window after last init */
uint32_t sdr_phy_freq(void);   /* LO frequency of the last init, MHz */

/* One snapshot: force gain (double-force + settle, probe STEP 7 form), run
 * the dump engine for `words` (1..SDR_PHY_BANK_WORDS), remove the DC offset
 * into the bank's upper half and fill *out with the stats. Requires
 * sdr_phy_init() first (else FUNSDR_ENODEV); FUNSDR_ETIMEOUT when the
 * engine never sets DONE (out->done == 0, remaining fields zero). Phy
 * captures are NOT counted in sdr_get_stats() (legacy-path counters). */
int  sdr_phy_capture(uint32_t words, uint32_t gain, sdr_phy_capture_t *out);

/* Re-arm the verified RX chain after a transmit session: the probe STEP-5
 * form (PBUS workmode, TX xpd off, RX xpd on, RXCLK on, 12 ms settle) plus
 * the bring-up gain force (workmode resets AGC_FORCE). Called by
 * sdr_phy_tx_finish(); safe to call at any time — every write is absolute. */
void sdr_phy_restore_rx(void);