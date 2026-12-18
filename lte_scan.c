/*
 * FunSDR — LTE downlink cell scanner: scan engine over SDR captures.
 *
 *                        ***  DOWNLINK ONLY  ***
 *
 *   This module only LISTENS. It decodes the LTE broadcast channels
 *   (PSS/SSS cell search, NoModem's cell_scan "receive only" flow).
 *   Transmitting on LTE frequencies requires a license, a lab setup with
 *   attenuation and a full UE stack (RRC/NAS/SIM) — out of scope per
 *   PLAN.md section 4.3; FunSDR's only transmit path is the experimental
 *   PRACH-style burst documented in the README, never used by this file.
 *
 * Ported from NoModem apps/cell_scan/main/scan.c (AGPL-3.0-or-later):
 *
 *   scan.c:126-147 pss_round()   -> lte_scan_at() burst loop (capture,
 *                                   PSS search, SSS confirm, keep best)
 *   scan.c:71-122  burst_cells() -> the per-root candidate processing and
 *                                   the same-PCI / smaller-|offset| dedup
 *   scan.c:270-312 scan_run()    -> lte_scan_band() raster loop
 *   scan.c:108-113 signal/snr    -> rssi/snr estimates (see below)
 *
 * Differences (all documented): no timed capture (sdr.h has no
 * capture-at-time), so bursts are unaligned snapshots — more of them are
 * needed (LTE_SCAN_BURSTS); no MIB/SIB1 stage (PLAN.md 4.3 defers the
 * PDSCH chain), so a weak SSS is dropped (NoModem keeps it only with a
 * confirming MIB, scan.c:293); no band table (lte_cell_t has no band
 * field); results are relative dB like NoModem's "signal (dB, relative)".
 *
 * Channel model: sdr_snapshot_bank() takes 16000 raw words at the dump
 * engine's native 16 MS/s; rateconv_lte_resample_words() (x3/25, see
 * rateconv.h) delivers exactly 1920 samples of 1.92 MS/s baseband — the
 * exact-integer LTE grid of lte_internal.h (128-sample symbols, 9-sample
 * CP). Buffers are normalized in place to the 10-bit (+-511) domain, so
 * NoModem's thresholds and its 2^18 dBFS reference apply unchanged.
 *
 * FunSDR as a whole is AGPL-3.0-or-later.
 */

#include <string.h>

#include "lte_internal.h"
#include "lte_scan.h"
#include "sdr.h"
#include "rateconv.h"

/* Snapshot length at the native 16 MS/s dump rate: 16000 words = 1.0 ms of
 * RF (bank limit 16380), which the rateconv resampler turns into exactly
 * 16000*3/25 = 1920 samples at 1.92 MS/s — NoModem's 1.02 ms burst length
 * (its ESP_SDR_SAMPLES_MAX = 16380 at 16 MS/s). */
#define LTE_SCAN_SNAPSHOT_WORDS 16000u

/* Resampled capture size: multiple of 12 (the lte_scan.h contract) and
 * exactly the rateconv output count for the snapshot above. 2 * 2 * 1920
 * = 7680 B of .bss. DRAM note: ESP32fun's esp32s3 profile gives ~20 KB of
 * .data+.bss shared with main.c's FUNSDR_POOL_SAMPLES (currently 4096
 * samples = 16 KB) — the pool must drop to <= 2048 samples (or dram_length
 * rise) for both to fit; the console modes are mutually exclusive.
 * The search itself is rate-agnostic (all constants derive from
 * LTE_SDR_RATE_HZ), so a different snapshot/resample split only changes
 * these two defines and the buffer size. */
#ifndef LTE_SCAN_CAP_SAMPLES
#define LTE_SCAN_CAP_SAMPLES 1920u
#endif

/* Snapshots per raster point: NoModem's pss_round takes 6 (scan.c:126-135),
 * timed to land whole PSS+SSS symbols; a 1.0 ms unaligned snapshot covers a
 * full PSS+SSS pair with ~16% probability ((1024-210)/5000 us), so 6 give a
 * comparable catch rate, and the loop stops early once a cell confirms. */
#ifndef LTE_SCAN_BURSTS
#define LTE_SCAN_BURSTS 6
#endif

/* Capture failures tolerated per point (pss_round: three, then -EIO). */
#define LTE_SCAN_MAX_FAILS 3

static int16_t cap_i[LTE_SCAN_CAP_SAMPLES];
static int16_t cap_q[LTE_SCAN_CAP_SAMPLES];

/* ---- relative dB estimates (fixed-point log2; no libm) -------------------- */

/* log2(1 + j/32) in Q14, j = 0..32. */
static const int16_t log2_q14[33] = {
        0,   727,  1433,  2118,  2784,  3432,  4062,  4676,
     5274,  5858,  6428,  6984,  7527,  8059,  8578,  9086,
     9584, 10071, 10549, 11017, 11476, 11926, 12368, 12802,
    13228, 13646, 14057, 14461, 14858, 15249, 15634, 16012,
    16384,
};

/* 10*log10(v) x 10 (= 30.103 * log2(v)) as an integer, clamped to
 * +-3200 (+-320 dB). v <= 0 (or denormal) maps to the floor. */
static int16_t lte_db_x10(float v)
{
    int32_t e = 0;
    float l2, db;
    int32_t idx;
    int32_t r;

    if (!(v > 1e-30f)) return -3200;
    while (v >= 2.0f) { v *= 0.5f; e++; }
    while (v < 1.0f)  { v *= 2.0f; e--; }
    /* v in [1, 2): LUT + linear interpolation (error < 1e-3 dB). */
    {
        const float g = (v - 1.0f) * 32.0f;
        idx = (int32_t)g;                       /* 0..31 since v < 2 */
        if (idx > 31) idx = 31;
        l2 = (float)e + ((float)log2_q14[idx] +
             (float)(log2_q14[idx + 1] - log2_q14[idx]) * (g - (float)idx)) /
             16384.0f;
    }
    db = 30.103f * l2;
    if (db > 3200.0f) db = 3200.0f;
    if (db < -3200.0f) db = -3200.0f;
    r = (int32_t)(db >= 0.0f ? db + 0.5f : db - 0.5f);
    return (int16_t)r;
}

static int32_t iabs32(int32_t v)
{
    return v < 0 ? -v : v;
}

/* SNR from the normalized PSS metric: NoModem reports snr = m/(1-m) in dB
 * (scan.c:112: 10*log10(m / (1 - m)), m = min(metric, 0.999)). */
static int16_t snr_from_metric(int32_t metric_q30)
{
    float m = (float)metric_q30 / 1073741824.0f;
    float ratio;

    if (m > 0.999f) m = 0.999f;
    if (m <= 0.0f) return -3200;
    ratio = m / (1.0f - m);
    return lte_db_x10(ratio);
}

/* Relative received power at the PSS peak: metric * E_window / PSS_LEN,
 * referenced to 2^18 = full scale squared of the 10-bit domain, exactly
 * scan.c:106-111 (pss_power / 262144). Returns dB x 10. */
static int16_t rssi_from_peak(const int16_t *xi, const int16_t *xq,
                              int32_t pos, int32_t metric_q30)
{
    uint64_t e = 0;
    float pss_power;
    uint32_t m;

    for (m = 0; m < LTE_PSS_LEN; m++) {
        const int32_t a = xi[pos + m], b = xq[pos + m];
        e += (uint64_t)((int64_t)a * a + (int64_t)b * b);
    }
    pss_power = (float)metric_q30 / 1073741824.0f * (float)e / (float)LTE_PSS_LEN;
    return lte_db_x10(pss_power / 262144.0f + 1e-12f);
}

/* ---- one frequency (port of pss_round + burst_cells) ----------------------- */

int lte_scan_at(uint32_t freq_mhz, lte_cell_t *cell)
{
    lte_cell_t best;
    lte_cell_t pss_only;
    int32_t pss_only_metric = 0;
    int32_t best_metric = 0;
    int have_best = 0;
    int have_pss = 0;
    int fails = 0;
    int burst, r, rc;

    if (cell == NULL) return FUNSDR_EINVAL;
    memset(cell, 0, sizeof(*cell));
    memset(&best, 0, sizeof(best));
    memset(&pss_only, 0, sizeof(pss_only));
    cell->freq_mhz = freq_mhz;
    cell->pci = LTE_PCI_UNKNOWN;
    best.freq_mhz = freq_mhz;
    best.pci = LTE_PCI_UNKNOWN;
    pss_only.freq_mhz = freq_mhz;
    pss_only.pci = LTE_PCI_UNKNOWN;

    rc = sdr_set_freq_mhz(freq_mhz);
    if (rc != FUNSDR_OK) return rc;

    for (burst = 0; burst < LTE_SCAN_BURSTS; burst++) {
        lte_pss_hit_t hit;

        if (have_best) break;          /* confirmed cell in hand */
        /* 1.0 ms snapshot at the native 16 MS/s, then rational x3/25
         * resample onto the 1.92 MS/s grid the PSS/SSS DSP expects
         * (rateconv.h + lte_internal.h signal model). The resampler reads
         * the capture bank in place — no full-rate staging buffer. */
        rc = sdr_snapshot_bank(LTE_SCAN_SNAPSHOT_WORDS);
        if (rc == FUNSDR_OK) {
            uint32_t nout = rateconv_lte_resample_words(
                sdr_bank_words(), LTE_SCAN_SNAPSHOT_WORDS,
                cap_i, cap_q, LTE_SCAN_CAP_SAMPLES);
            rc = (nout == LTE_SCAN_CAP_SAMPLES) ? FUNSDR_OK : FUNSDR_ERR;
        }
        if (rc != FUNSDR_OK) {
            if (++fails > LTE_SCAN_MAX_FAILS) return FUNSDR_ERR;
            continue;
        }
        rc = lte_pss_search(cap_i, cap_q, LTE_SCAN_CAP_SAMPLES, &hit);
        if (rc != FUNSDR_OK) return rc;

        for (r = 0; r < 3; r++) {
            int c;
            for (c = 0; c < LTE_PSS_CANDS; c++) {
                const lte_pss_cand_t *cand = &hit.cand[r][c];
                lte_sss_hit_t sss;

                if (cand->metric <= 0) break;          /* sorted, empty tail */
                if (cand->metric < LTE_PSS_MIN_Q30) break;

                /* PSS-only bookkeeping (strongest root/candidate so far):
                 * reported when no SSS confirms, PCI unresolved. */
                if (cand->metric > pss_only_metric) {
                    pss_only_metric = cand->metric;
                    pss_only.found_pss = 1;
                    pss_only.found_sss = 0;
                    pss_only.snr_db_x10 = snr_from_metric(cand->metric);
                    pss_only.rssi_db_x10 = rssi_from_peak(cap_i, cap_q, cand->pos,
                                                          cand->metric);
                    pss_only.freq_offset_hz = cand->cfo_hz;
                    have_pss = 1;
                }

                lte_sss_detect_cand(cap_i, cap_q, LTE_SCAN_CAP_SAMPLES, cand, &sss);
                if (sss.verdict < 2) continue;   /* weak: needs a MIB here */

                {
                    lte_cell_t c2;
                    memset(&c2, 0, sizeof(c2));
                    c2.freq_mhz = freq_mhz;
                    /* PCI = 3*nid1 + nid2, up to 503 — keep the full range
                     * (uint8_t truncated 256..503; found by the real build's
                     * -Wtype-limits on the old pci > LTE_PCI_MAX check). */
                    c2.pci = (uint16_t)(3 * sss.nid1 + r);
                    c2.found_pss = 1;
                    c2.found_sss = 1;
                    c2.snr_db_x10 = snr_from_metric(cand->metric);
                    c2.rssi_db_x10 = rssi_from_peak(cap_i, cap_q, cand->pos,
                                                    cand->metric);
                    c2.freq_offset_hz = cand->cfo_hz;
                    /* Same PCI seen again on this frequency: keep the hit
                     * with the smaller |offset| (scan.c:285-288). Different
                     * PCIs: keep the stronger PSS (burst_cells keeps the
                     * best per PCI; one cell slot here). */
                    if (have_best) {
                        if (best.pci == c2.pci) {
                            if (iabs32(best.freq_offset_hz) <=
                                iabs32(c2.freq_offset_hz)) continue;
                        } else if (cand->metric <= best_metric) {
                            continue;
                        }
                    }
                    best = c2;
                    best_metric = cand->metric;
                    have_best = 1;
                }
            }
        }
    }

    if (have_best) *cell = best;
    else if (have_pss) *cell = pss_only;
    return FUNSDR_OK;
}

/* ---- band raster (port of scan_run, simplified to the FunSDR API) ---------- */

int lte_scan_band(uint32_t start_mhz, uint32_t stop_mhz, uint32_t step_mhz,
                  lte_cell_t *cells, uint32_t max_cells, uint32_t *found)
{
    uint32_t f, n = 0;

    if (cells == NULL || found == NULL || max_cells == 0) return FUNSDR_EINVAL;
    *found = 0;
    if (step_mhz == 0) step_mhz = 1;
    if (stop_mhz < start_mhz) stop_mhz = start_mhz;

    for (f = start_mhz; f <= stop_mhz; f += step_mhz) {
        lte_cell_t c;
        uint32_t j;
        int rc;

        rc = lte_scan_at(f, &c);
        if (rc != FUNSDR_OK) { *found = n; return rc; }
        if (!c.found_sss) continue;    /* report confirmed cells only */

        for (j = 0; j < n; j++)
            if (cells[j].pci == c.pci) break;
        if (j < n) {                   /* seen nearby: keep smaller |offset| */
            if (iabs32(cells[j].freq_offset_hz) <= iabs32(c.freq_offset_hz))
                continue;
            cells[j] = c;
            continue;
        }
        if (n == max_cells) { *found = n; return FUNSDR_OK; }  /* full: stop */
        cells[n++] = c;
    }
    *found = n;
    return FUNSDR_OK;
}
