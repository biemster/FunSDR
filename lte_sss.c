/*
 * FunSDR — LTE SSS detection (pure DSP, no hardware, no libm, no malloc).
 *
 * Direct port of NoModem apps/cell_scan/main/sss.c (AGPL-3.0-or-later,
 * 36.211 6.11.2), with the acceptance rule of cs_identify() (sss.c:120-121):
 *
 *   sss.c:14-23  msequences()        -> lte_zc.c lte_sss_seq() (shared)
 *   sss.c:25-38  cs_sss_values()     -> lte_zc.c lte_sss_seq()
 *   sss.c:41-58  tones()             -> sss_tones()   (62-tone DFT against
 *                                     the PSS symbol as the channel)
 *   sss.c:60-100 sss_detect()        -> lte_sss_detect_cand()
 *   sss.c:120-121 cs_identify rule   -> the verdict computation
 *
 * Method (unchanged): the 62 tones of the PSS symbol give the channel
 * reference H = Y_pss * conj(d_pss); the symbol before it (per layout:
 * FDD/TDD x normal/extended CP, sss_lead[4]) gives Y_sss; Z = Y_sss conj(H)
 * is correlated against all 168 PCI groups x both frame halves. The winner
 * must beat the second-best hypothesis by the documented ratios (see
 * LTE_SSS_* in lte_internal.h). Fixed-point DFTs with the hardware FPU for
 * the normalized metrics; trig from the Q15 LUT in lte_zc.c.
 *
 * FunSDR as a whole is AGPL-3.0-or-later.
 */

#include <string.h>

#include "lte_internal.h"
#include "lte_scan.h"

#define LTE_Q30_ONE 1073741824.0f   /* 2^30 */

/* SSS useful-part start before the PSS useful-part start per layout
 * (sss.c:11 sss_lead[] in us; samples at 1.92 MS/s: 137/160/412/480). */
static const uint16_t sss_lead[4] = {
    LTE_SSS_LEAD_FDD_N, LTE_SSS_LEAD_FDD_X,
    LTE_SSS_LEAD_TDD_N, LTE_SSS_LEAD_TDD_X,
};

static int32_t q30_of(float v)
{
    if (v <= 0.0f) return 0;
    if (v > 0.999f) v = 0.999f;
    return (int32_t)(v * LTE_Q30_ONE + 0.5f);
}

/* Subcarrier n (0..61) offset from the carrier in Hz (pss.c:22). */
static int32_t tone_hz(int n)
{
    return (n < 31 ? n - 31 : n - 30) * 15000;
}

/* The 62 tones of the symbol whose useful part starts at sample t: a
 * 62-point DFT of the 128-sample window with the CFO removed
 * (sss.c:41-58). Each term carries the Q15 trig scale, so terms are >>4
 * before accumulating (worst term 2*511*32767 >> 4 ~ 2.1e6, x128 safe in
 * int32, carried scale 2^11); the final >>13 leaves |y| <= ~2.3e4 in the
 * +-511 domain (Cauchy-Schwarz: |y| <= sqrt(128 * E_win) ~ 9.3e4 at the
 * 2^15 scale) inside int16 with ~11 bits of realistic resolution.
 * Bounds-checked like the source (0 = window out of the burst). */
static int sss_tones(const int16_t *xi, const int16_t *xq, uint32_t n,
                     int32_t t, int32_t cfo, int16_t y[62][2])
{
    const int32_t i0 = t;
    int k;

    if (i0 < 0 || i0 + (int32_t)LTE_PSS_LEN > (int32_t)n) return 0;
    if (cfo > 60000) cfo = 60000;          /* defensive: keep q26 phases */
    if (cfo < -60000) cfo = -60000;        /* and int32 accumulators sane */
    for (k = 0; k < 62; k++) {
        /* Phase per sample for f_k + cfo (sss.c:46-49, minus the source's
         * fractional-t term: FunSDR lag positions are integers). */
        const float f = (float)tone_hz(k) + (float)cfo;
        const int32_t inc = (int32_t)(-f * 67108864.0f / (float)LTE_SDR_RATE_HZ);
        uint32_t phase = 0;
        int32_t re = 0, im = 0;
        uint32_t m;
        for (m = 0; m < LTE_PSS_LEN; m++) {
            const uint16_t ph = (uint16_t)(phase >> 10);   /* q26 -> q16 */
            const int16_t c = lte_cos_q15(ph);
            const int16_t s = lte_sin_q15(ph);
            const int32_t xr = xi[i0 + (int32_t)m], xim = xq[i0 + (int32_t)m];
            re += (xr * c - xim * s) >> 4;
            im += (xr * s + xim * c) >> 4;
            phase = (phase + (uint32_t)inc) & 0x3ffffffu;
        }
        y[k][0] = (int16_t)(re >> 13);
        y[k][1] = (int16_t)(im >> 13);
    }
    return 1;
}

/* SSS detection with the PSS candidate already refined (port of sss.c
 * sss_detect(), plus the cs_identify acceptance rule). Always fills hit
 * (verdict 0 when nothing passes). timing = the PSS useful-part start. */
void lte_sss_detect_cand(const int16_t *i, const int16_t *q, uint32_t n,
                         const lte_pss_cand_t *pss, lte_sss_hit_t *hit)
{
    int16_t h[62][2];          /* channel reference from the PSS tones */
    int16_t y[62][2];
    int32_t zr[62], zi[62];    /* Z = Y conj(H), |Z| <= ~5.3e8, int32 */
    int16_t dre[62], dim[62];
    float best_m = 0.0f, best_2nd = 0.0f;
    int best_nid1 = 0, best_sf = 0, best_layout = 0;
    int layout;

    memset(hit, 0, sizeof(*hit));
    if (i == NULL || q == NULL || pss == NULL) return;
    if (!sss_tones(i, q, n, pss->pos, pss->cfo_hz, h)) return;

    lte_zc_pss(pss->nid2, dre, dim, 62);
    {
        int k;
        for (k = 0; k < 62; k++) {             /* H = Y_pss conj(d) (sss.c:65-71) */
            const int32_t yr = h[k][0], yi = h[k][1];
            h[k][0] = (int16_t)((yr * dre[k] + yi * dim[k]) >> 15);
            h[k][1] = (int16_t)((yi * dre[k] - yr * dim[k]) >> 15);
        }
    }

    for (layout = 0; layout < 4; layout++) {
        float energy = 0.0f;
        int nid1, sf, k;

        if (!sss_tones(i, q, n, pss->pos - (int32_t)sss_lead[layout],
                       pss->cfo_hz, y)) continue;
        for (k = 0; k < 62; k++) {             /* Z = Y conj(H) (sss.c:75-79) */
            const int32_t a = y[k][0], b = y[k][1];
            const int32_t c = h[k][0], d = h[k][1];
            zr[k] = a * c + b * d;
            zi[k] = b * c - a * d;
            energy += (float)zr[k] * (float)zr[k] + (float)zi[k] * (float)zi[k];
        }
        if (energy <= 0.0f) continue;

        for (nid1 = 0; nid1 < 168; nid1++) {
            for (sf = 0; sf < 2; sf++) {
                int8_t d[62];
                int64_t re = 0, im = 0;
                float v;
                lte_sss_seq(nid1, pss->nid2, sf, d);
                for (k = 0; k < 62; k++) {     /* sum d[k] * Z[k] */
                    re += (int64_t)d[k] * zr[k];
                    im += (int64_t)d[k] * zi[k];
                }
                v = ((float)re * (float)re + (float)im * (float)im) /
                    (62.0f * energy);
                if (v > best_m) {
                    best_2nd = best_m;
                    best_m = v;
                    best_nid1 = nid1;
                    best_sf = 5 * sf;
                    best_layout = layout;
                } else if (v > best_2nd) {
                    best_2nd = v;
                }
            }
        }
    }

    hit->metric = q30_of(best_m);
    hit->second = q30_of(best_2nd);
    hit->nid1 = (int16_t)best_nid1;
    hit->sf = (uint8_t)best_sf;
    hit->layout = (uint8_t)best_layout;
    hit->timing = pss->pos;
    /* Acceptance rule (sss.c cs_identify:120-121): confirmed when the
     * winner clears CS_SSS_MIN and leads the next hypothesis by 1.8x;
     * weak when it clears CS_SSS_WEAK and leads by 2.0x. NoModem keeps a
     * weak hit only with a confirming MIB (scan.c:293); FunSDR decodes no
     * MIB, so only verdict 2 reports a cell. */
    if (best_m >= (float)LTE_SSS_MIN_Q30 / LTE_Q30_ONE &&
        best_m >= LTE_SSS_RATIO_CONFIRM * best_2nd)
        hit->verdict = 2;
    else if (best_m >= (float)LTE_SSS_WEAK_Q30 / LTE_Q30_ONE &&
             best_m >= LTE_SSS_RATIO_WEAK * best_2nd)
        hit->verdict = 1;
    else
        hit->verdict = 0;
}

/* ---- public entry (lte_scan.h) --------------------------------------------- */

int lte_sss_detect(uint16_t pci, int16_t *i, int16_t *q,
                   uint32_t n, int32_t *timing)
{
    lte_pss_cand_t pss;
    lte_sss_hit_t hit;
    int16_t *mi = (int16_t *)(uintptr_t)i;
    int16_t *mq = (int16_t *)(uintptr_t)q;
    int rc;

    if (i == NULL || q == NULL || timing == NULL) return FUNSDR_EINVAL;
    if (pci > LTE_PCI_MAX) return FUNSDR_EINVAL;
    /* Room for the PSS plus an FDD-normal SSS before it; other layouts are
     * bounds-checked per hypothesis in sss_tones(). */
    if (n < (uint32_t)LTE_PSS_LEN + (uint32_t)LTE_SSS_LEAD_FDD_N)
        return FUNSDR_EINVAL;
    /* Normalize in place (documented in lte_internal.h), then re-time the
     * cell's PSS root — sss_detect() needs the exact useful-part start and
     * the residual CFO. */
    lte_scale_inplace(mi, mq, n);
    rc = lte_pss_find_root(mi, mq, n, (uint8_t)(pci % 3u), &pss);
    if (rc != FUNSDR_OK) return FUNSDR_EEMPTY;
    if (pss.metric < LTE_PSS_MIN_Q30) return FUNSDR_EEMPTY;
    lte_sss_detect_cand(mi, mq, n, &pss, &hit);
    /* Confirm: the winning group must be the given PCI's group and clear
     * the confirmed-cell rule (verdict 2, thresholds above). */
    if (hit.verdict < 2 || (int)hit.nid1 != (int)(pci / 3u))
        return FUNSDR_EEMPTY;
    *timing = hit.timing;
    return FUNSDR_OK;
}
