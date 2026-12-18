/*
 * FunSDR — LTE PSS detection (pure DSP, no hardware, no libm, no malloc).
 *
 * Ported from NoModem apps/cell_scan/main/pss.c (AGPL-3.0-or-later), with
 * the algorithm preserved and the implementation reshaped for the FunSDR
 * memory budget:
 *
 *   pss.c:24-30    cs_pss_value()                  -> lte_zc.c lte_zc_pss()
 *   pss.c:50-75    pss_init() reference synthesis  -> pss_synth_ref()
 *   pss.c:116-184  pss_search()                    -> pss_scan() + cand list
 *   pss.c:187-239  block_sums()/block_metric()/pss_refine()
 *                                                  -> pss_block_sums() etc.
 *
 * The source correlates in the FFT domain: the burst is FFT'd (nfft = 1024)
 * and the reference spectrum is moved by 5 bins per offset step of 4.88 kHz
 * (pss.c:13-14), using |IFFT(X conj(Q))| = |FFT(conj(X) Q)| (pss.c:143).
 * FunSDR cannot afford the ~24 KB of FFT work buffers inside the 20 KB DRAM
 * budget, so the identical offset search runs directly in the time domain:
 * each offset hypothesis is a phase rotation of the synthesized 128-sample
 * reference — a spectral shift by delta is exactly the time-domain rotation
 * exp(+j*2*pi*delta*m/FS). Everything else follows the source: per-lag
 * sliding-window energy normalization, the per-root candidate list of local
 * maxima over the offset axis, the noise floor, and the 4-block phase
 * refinement that turns the offset estimate into tens of Hz.
 *
 * Fixed point (int16/int32) with the hardware FPU only where the source
 * uses float (metric normalization, CFO arithmetic). Trig is the Q15 LUT in
 * lte_zc.c; the refinement's atan2 is a 15-step CORDIC. Inputs are
 * normalized in place to the 10-bit (+-511) domain — NoModem's raw
 * dump-word scale — so its thresholds transfer unchanged.
 *
 * FunSDR as a whole is AGPL-3.0-or-later.
 */

#include <string.h>

#include "lte_internal.h"
#include "lte_scan.h"

#define LTE_Q30_ONE     1073741824.0f   /* 2^30 */
#define LTE_MASK_Q26    0x3ffffffu      /* one turn in q26 phase units */

/* CORDIC atan(2^-i) in q16 turns (65536 = 2*pi), i = 0..14. */
static const int16_t atan_tab[15] = {8192, 4836, 2555, 1297, 651, 326, 163,
                                     81, 41, 20, 10, 5, 3, 1, 1};

/* float metric (normalized |corr|^2) -> Q31.30, clamped like scan.c:108
 * (fminf(metric, 0.999)). */
static int32_t q30_of(float v)
{
    if (v <= 0.0f) return 0;
    if (v > 0.999f) v = 0.999f;
    return (int32_t)(v * LTE_Q30_ONE + 0.5f);
}

/* atan2(y, x) -> phase, q16 turns, wrapped to (-32768..32768]. Vectoring
 * CORDIC, 15 iterations (residual <= ~5e-5 turn = ~20 Hz of CFO error at
 * the refine block spacing). The left half-plane is pre-rotated by 180
 * degrees to stay inside the convergence range; the vector is scaled
 * (angle-invariant) into [2^27, 2^29) so the shifts always make progress
 * and the CORDIC gain of x1.65 cannot overflow int32. z accumulates the
 * applied rotation = -atan2(y, x), hence the final negation. y == 0 means
 * the integer recurrence has converged exactly: stop, or z would keep
 * drifting by the remaining step angles. */
static int32_t lte_atan2_turns(int32_t x, int32_t y)
{
    int32_t z = 0;
    int half = 0;
    int i;

    if ((x | y) == 0) return 0;
    if (x < 0) { x = -x; y = -y; half = 1; }
    for (;;) {
        const int32_t ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
        const int32_t mx = ax > ay ? ax : ay;
        if (mx >= (1 << 27) && mx < (1 << 29)) break;
        if (mx < (1 << 27)) { x <<= 1; y <<= 1; }
        else                { x >>= 1; y >>= 1; }
    }
    for (i = 0; i < 15; i++) {
        const int32_t tx = x >> i, ty = y >> i;
        if (y > 0)      { x += ty; y -= tx; z -= atan_tab[i]; }
        else if (y < 0) { x -= ty; y += tx; z += atan_tab[i]; }
        else break;                      /* y == 0: converged */
    }
    z = -z;                              /* applied rotation = -angle */
    if (half) z += 32768;
    if (z > 32767) z -= 65536;
    if (z < -32768) z += 65536;
    return z;
}

/* ---- input normalization -------------------------------------------------- */

void lte_scale_inplace(int16_t *i, int16_t *q, uint32_t n)
{
    int32_t peak = 1;
    int32_t mult;
    uint32_t k;

    if (i == NULL || q == NULL) return;
    for (k = 0; k < n; k++) {
        int32_t a = i[k], b = q[k];
        if (a < 0) a = -a;
        if (b < 0) b = -b;
        if (a > peak) peak = a;
        if (b > peak) peak = b;
    }
    /* Scale the burst so its peak lands near 400 (inside +-511), one
     * multiplier for I and Q so the phase is preserved. v*mult <=
     * peak*mult = 400<<15, so the int32 product cannot overflow. */
    mult = (int32_t)(((int32_t)400 << 15) / peak);
    if (mult == 32768) return;                     /* already at target */
    for (k = 0; k < n; k++) {
        i[k] = (int16_t)((i[k] * mult) >> 15);
        q[k] = (int16_t)((q[k] * mult) >> 15);
    }
}

/* ---- reference synthesis (port of pss_init, pss.c:50-75) ------------------- */

/* Subcarrier n (0..61) offset from the carrier in Hz (pss.c:22 cs_tone_hz:
 * the DC subcarrier stays empty, tones run -31..-1, +1..+31 x 15 kHz). */
static int32_t tone_hz(int n)
{
    return (n < 31 ? n - 31 : n - 30) * 15000;
}

/* Time-domain PSS reference for root nid2: LTE_PSS_LEN samples, Q8.
 * ref[m] = sum_k d(k) * exp(+j*2*pi*f_k*m/FS), phases accumulated in q26.
 * The source's decimator response h(f) (pss.c:33-38) is dropped: FunSDR's
 * sdr_capture() is assumed to deliver the 1.92 MS/s grid directly
 * (lte_internal.h "signal model"). Output scale: unit-energy tones give
 * |ref| ~ sqrt(62) in Q0, i.e. ~2015 in Q8 — well inside int16. */
static void pss_synth_ref(uint8_t nid2, int16_t *ref)
{
    int16_t dre[62], dim[62];
    int32_t inc[62];
    uint32_t m;
    int k;

    lte_zc_pss(nid2, dre, dim, 62);
    for (k = 0; k < 62; k++)
        inc[k] = (int32_t)(((int64_t)tone_hz(k) << 26) / (int32_t)LTE_SDR_RATE_HZ);
    for (m = 0; m < LTE_PSS_LEN; m++) { ref[2 * m] = 0; ref[2 * m + 1] = 0; }
    for (k = 0; k < 62; k++) {
        uint32_t phase = 0;                        /* q26, one turn = 2^26 */
        for (m = 0; m < LTE_PSS_LEN; m++) {
            const uint16_t ph = (uint16_t)(phase >> 10);
            const int16_t c = lte_cos_q15(ph);
            const int16_t s = lte_sin_q15(ph);
            ref[2 * m]     = (int16_t)(ref[2 * m] +
                (((int32_t)dre[k] * c - (int32_t)dim[k] * s) >> 22));
            ref[2 * m + 1] = (int16_t)(ref[2 * m + 1] +
                (((int32_t)dre[k] * s + (int32_t)dim[k] * c) >> 22));
            phase = (phase + (uint32_t)inc[k]) & LTE_MASK_Q26;
        }
    }
}

/* Rotate a Q8 reference in place by inc_q26 per sample. This is the offset
 * search of pss.c:142-149 (reference spectrum moved by `shift` bins)
 * written in the time domain: multiplication by exp(+j*2*pi*delta*m/FS). */
static void ref_rotate(int16_t *ref, int32_t inc_q26, uint32_t len)
{
    uint32_t phase = 0;
    uint32_t m;

    for (m = 0; m < len; m++) {
        const uint16_t ph = (uint16_t)(phase >> 10);
        const int16_t c = lte_cos_q15(ph);
        const int16_t s = lte_sin_q15(ph);
        const int32_t re = ref[2 * m], im = ref[2 * m + 1];
        ref[2 * m]     = (int16_t)((re * c - im * s) >> 15);
        ref[2 * m + 1] = (int16_t)((re * s + im * c) >> 15);
        phase = (phase + (uint32_t)inc_q26) & LTE_MASK_Q26;
    }
}

/* ---- the search (port of pss_search, pss.c:116-184) ------------------------ */

/* |sum_m x[lag+m] conj(T[m])|^2 for one lag and one (rotated) reference.
 * int32 accumulators are safe by Cauchy-Schwarz: |corr| <=
 * sqrt(E_window*E_ref) ~ 1.9e8 in the +-511 domain with Q8 references. */
static float lag_corr2(const int16_t *xi, const int16_t *xq, int32_t lag,
                       const int16_t *ref)
{
    int32_t cr = 0, ci = 0;
    uint32_t m;

    for (m = 0; m < LTE_PSS_LEN; m++) {
        const int32_t xr = xi[lag + m], xim = xq[lag + m];
        const int32_t pr = ref[2 * m], pi = ref[2 * m + 1];
        cr += xr * pr + xim * pi;      /* Re(x * conj(T)) */
        ci += xim * pr - xr * pi;      /* Im(x * conj(T)) */
    }
    return (float)cr * (float)cr + (float)ci * (float)ci;
}

/* Full burst scan. root_only < 0: all three roots; else only that root.
 * Candidates are refined by the caller (lte_pss_search/lte_pss_find_root),
 * which re-synthesizes the unrotated reference per root. */
static int pss_scan(int16_t *xi, int16_t *xq, uint32_t n, int root_only,
                    lte_pss_hit_t *hit)
{
    int16_t ref[3][2 * LTE_PSS_LEN];                 /* Q8, 1.5 KB stack */
    float best[3][2 * LTE_PSS_SHIFTS + 1];
    int32_t at[3][2 * LTE_PSS_SHIFTS + 1];
    float inv_eref[3];
    float floor_acc = 0.0f;
    int32_t lags;
    int r, s, br = 0, bs = 0;
    uint32_t m;

    if (hit == NULL || xi == NULL || xq == NULL) return FUNSDR_EINVAL;
    if (n < LTE_PSS_LEN) return FUNSDR_EINVAL;
    memset(hit, 0, sizeof(*hit));
    lags = (int32_t)n - (int32_t)LTE_PSS_LEN + 1;
    if (lags <= 0) return FUNSDR_EINVAL;

    for (r = 0; r < 3; r++) {
        uint64_t e = 0;
        if (root_only >= 0 && r != root_only) { inv_eref[r] = 0.0f; continue; }
        pss_synth_ref((uint8_t)r, ref[r]);
        for (m = 0; m < LTE_PSS_LEN; m++) {
            const int32_t re = ref[r][2 * m], im = ref[r][2 * m + 1];
            e += (uint64_t)((int64_t)re * re + (int64_t)im * im);
        }
        inv_eref[r] = (e > 0) ? 1.0f / (float)e : 0.0f;
    }
    for (r = 0; r < 3; r++)
        for (s = 0; s <= 2 * LTE_PSS_SHIFTS; s++) {
            best[r][s] = 0.0f;
            at[r][s] = 0;
        }

    /* Offset hypotheses s = -shifts..+shifts x LTE_PSS_SHIFT_HZ; references
     * rotate cumulatively in place, one step per s (pss.c:142-150). */
    {
        const int32_t step_q26 = (int32_t)(((int64_t)LTE_PSS_SHIFT_HZ << 26) /
                                           (int32_t)LTE_SDR_RATE_HZ);
        for (s = -LTE_PSS_SHIFTS; s <= LTE_PSS_SHIFTS; s++) {
            const int si = s + LTE_PSS_SHIFTS;
            float energy = 0.0f;
            int32_t l;

            for (r = 0; r < 3; r++) {
                if (root_only >= 0 && r != root_only) continue;
                if (s == -LTE_PSS_SHIFTS)
                    ref_rotate(ref[r], (int32_t)((int64_t)s * step_q26), LTE_PSS_LEN);
                else
                    ref_rotate(ref[r], step_q26, LTE_PSS_LEN);
            }
            /* Sliding window energy (pss.c:128-136, float as in the source). */
            for (m = 0; m + 1u < LTE_PSS_LEN; m++)
                energy += (float)((int32_t)xi[m] * xi[m] + (int32_t)xq[m] * xq[m]);
            for (l = 0; l < lags; l++) {
                const int32_t ei = xi[l + (int32_t)LTE_PSS_LEN - 1];
                const int32_t eq = xq[l + (int32_t)LTE_PSS_LEN - 1];
                const float inv_e = energy > 1e-3f ? 1.0f / energy : 0.0f;
                float lagbest = 0.0f;

                energy += (float)(ei * ei + eq * eq);
                for (r = 0; r < 3; r++) {
                    float v;
                    if (root_only >= 0 && r != root_only) continue;
                    v = lag_corr2(xi, xq, l, ref[r]) * inv_e * inv_eref[r];
                    if (v > best[r][si]) { best[r][si] = v; at[r][si] = l; }
                    if (v > lagbest) lagbest = v;
                }
                if (s == 0) floor_acc += lagbest;
                energy -= (float)((int32_t)xi[l] * xi[l] + (int32_t)xq[l] * xq[l]);
            }
        }
    }
    /* floor: mean over lags of the best per-lag metric (pss.c:162-164; the
     * source takes the max over all shifts per lag, here the 0-shift pass
     * stands in — statistically the same floor, no per-lag array needed). */
    hit->floor = q30_of(floor_acc / (float)lags);
    for (r = 0; r < 3; r++)
        for (s = 0; s <= 2 * LTE_PSS_SHIFTS; s++)
            if (best[r][s] > best[br][bs]) { br = r; bs = s; }
    hit->best = (uint8_t)br;

    /* Per root, the strongest local maxima over the offset axis, best first
     * (pss.c:171-182): the true offset and its Zadoff-Chu aliases. */
    for (r = 0; r < 3; r++) {
        int si;
        if (root_only >= 0 && r != root_only) continue;
        for (si = 0; si <= 2 * LTE_PSS_SHIFTS; si++) {
            const float v = best[r][si];
            const int32_t mq = q30_of(v);
            int i;
            if ((si > 0 && best[r][si - 1] > v) ||
                (si < 2 * LTE_PSS_SHIFTS && best[r][si + 1] >= v)) continue;
            i = LTE_PSS_CANDS;
            while (i > 0 && hit->cand[r][i - 1].metric < mq) i--;
            if (i == LTE_PSS_CANDS) continue;
            {
                int j;
                for (j = LTE_PSS_CANDS - 1; j > i; j--)
                    hit->cand[r][j] = hit->cand[r][j - 1];
            }
            hit->cand[r][i].metric = mq;
            hit->cand[r][i].cfo_hz = (int32_t)(si - LTE_PSS_SHIFTS) * (int32_t)LTE_PSS_SHIFT_HZ;
            hit->cand[r][i].pos    = at[r][si];
            hit->cand[r][i].nid2   = (uint8_t)r;
        }
    }
    return FUNSDR_OK;
}

/* ---- block-phase CFO refinement (port of pss.c:187-239) -------------------- */

/* The 4 block sums of x[lag..lag+PSS_LEN) against ref turned by cfo_hz,
 * plus the window energy (pss.c:187-205). Blocks are LTE_PSS_LEN/4 long. */
static float pss_block_sums(const int16_t *xi, const int16_t *xq, int32_t lag,
                            const int16_t *ref, int32_t cfo_hz, int32_t s[4][2])
{
    const int32_t blk = (int32_t)LTE_PSS_LEN / 4;
    const int32_t inc = (int32_t)(((int64_t)cfo_hz << 26) / (int32_t)LTE_SDR_RATE_HZ);
    uint32_t phase = 0;
    float energy = 0.0f;
    int32_t b = 0, bend = blk;
    uint32_t m;

    for (m = 0; m < 4u; m++) { s[m][0] = 0; s[m][1] = 0; }
    for (m = 0; m < LTE_PSS_LEN; m++) {
        const int32_t xr = xi[lag + (int32_t)m], xim = xq[lag + (int32_t)m];
        const int32_t rr = ref[2 * m], ri = ref[2 * m + 1];
        const uint16_t ph = (uint16_t)(phase >> 10);
        const int16_t c = lte_cos_q15(ph);
        const int16_t sn = lte_sin_q15(ph);
        const int32_t pr = (rr * c - ri * sn) >> 15;   /* ref rotated by +cfo */
        const int32_t pi = (rr * sn + ri * c) >> 15;
        s[b][0] += xr * pr + xim * pi;
        s[b][1] += xim * pr - xr * pi;
        energy += (float)(xr * xr + xim * xim);
        phase = (phase + (uint32_t)inc) & LTE_MASK_Q26;
        if ((int32_t)m + 1 >= bend && b < 3) { b++; bend += blk; }
    }
    return energy;
}

/* Normalized like the search metric: |sum S|^2 / (E_window * E_ref). The
 * source's g_ref is unit-energy (pss.c:65) so it divides by E_window only;
 * our Q8 references are not normalized, hence the extra E_ref factor. */
static float pss_block_metric(const int32_t s[4][2], float energy, uint64_t eref)
{
    int32_t re = 0, im = 0;
    int b;

    for (b = 0; b < 4; b++) { re += s[b][0]; im += s[b][1]; }
    return (energy > 1e-3f && eref > 0)
        ? ((float)re * (float)re + (float)im * (float)im) /
          (energy * (float)eref)
        : 0.0f;
}

/* Refine one candidate: best lag within +-2, then two iterations of the
 * block-phase CFO update (pss.c:214-239). cfo resolution after this:
 * CORDIC q16 phase over a block of blk samples => FS/(65536*blk) Hz ~ 0.9 Hz
 * at 1.92 MS/s. */
static void pss_refine(const int16_t *xi, const int16_t *xq, uint32_t n,
                       const int16_t *ref, lte_pss_cand_t *c)
{
    const int32_t blk = (int32_t)LTE_PSS_LEN / 4;
    const float hz_per_turn = (float)LTE_SDR_RATE_HZ / (65536.0f * (float)blk);
    uint64_t eref = 0;
    int32_t best_l = -1;
    float bm = 0.0f;
    int32_t l;
    uint32_t m;
    int it;

    if (blk <= 0) return;
    for (m = 0; m < LTE_PSS_LEN; m++) {
        const int32_t re = ref[2 * m], im = ref[2 * m + 1];
        eref += (uint64_t)((int64_t)re * re + (int64_t)im * im);
    }
    for (l = c->pos - 2; l <= c->pos + 2; l++) {
        int32_t s[4][2];
        float e, mt;
        if (l < 0 || l + (int32_t)LTE_PSS_LEN > (int32_t)n) continue;
        e = pss_block_sums(xi, xq, l, ref, c->cfo_hz, s);
        mt = pss_block_metric(s, e, eref);
        if (mt > bm) { bm = mt; best_l = l; }
    }
    if (best_l < 0) { c->metric = 0; return; }
    for (it = 0; it < 2; it++) {
        int32_t s[4][2];
        int64_t re = 0, im = 0;
        float e;
        int b;
        (void)pss_block_sums(xi, xq, best_l, ref, c->cfo_hz, s);
        for (b = 0; b + 1 < 4; b++) {          /* s[b+1] * conj(s[b]) */
            re += (int64_t)s[b + 1][0] * s[b][0] + (int64_t)s[b + 1][1] * s[b][1];
            im += (int64_t)s[b + 1][1] * s[b][0] - (int64_t)s[b + 1][0] * s[b][1];
        }
        while (re > 1000000000 || re < -1000000000 ||
               im > 1000000000 || im < -1000000000) {
            re >>= 1; im >>= 1;
        }
        c->cfo_hz += (int32_t)((float)lte_atan2_turns((int32_t)re, (int32_t)im) *
                               hz_per_turn);
        e = pss_block_sums(xi, xq, best_l, ref, c->cfo_hz, s);
        bm = pss_block_metric(s, e, eref);
    }
    c->pos = best_l;
    c->metric = q30_of(bm);
}

/* ---- public / cross-module entries ----------------------------------------- */

int lte_pss_search(int16_t *ci, int16_t *cq, uint32_t n, lte_pss_hit_t *hit)
{
    int16_t refbase[2 * LTE_PSS_LEN];
    int r, c, rc;

    rc = pss_scan(ci, cq, n, -1, hit);
    if (rc != FUNSDR_OK) return rc;
    for (r = 0; r < 3; r++) {
        int any = 0;
        for (c = 0; c < LTE_PSS_CANDS; c++)
            if (hit->cand[r][c].metric > 0) { any = 1; break; }
        if (!any) continue;
        pss_synth_ref((uint8_t)r, refbase);    /* scan rotated ref[] away */
        for (c = 0; c < LTE_PSS_CANDS; c++)
            if (hit->cand[r][c].metric > 0)
                pss_refine(ci, cq, n, refbase, &hit->cand[r][c]);
    }
    return FUNSDR_OK;
}

int lte_pss_find_root(int16_t *ci, int16_t *cq, uint32_t n, uint8_t nid2,
                      lte_pss_cand_t *out)
{
    lte_pss_hit_t hit;
    int16_t refbase[2 * LTE_PSS_LEN];
    int c, rc;

    if (out == NULL) return FUNSDR_EINVAL;
    memset(out, 0, sizeof(*out));
    if (nid2 > 2) return FUNSDR_EINVAL;
    rc = pss_scan(ci, cq, n, (int)nid2, &hit);
    if (rc != FUNSDR_OK) return rc;
    if (hit.cand[nid2][0].metric <= 0) return FUNSDR_EEMPTY;
    pss_synth_ref(nid2, refbase);
    for (c = 0; c < LTE_PSS_CANDS; c++)
        if (hit.cand[nid2][c].metric > 0)
            pss_refine(ci, cq, n, refbase, &hit.cand[nid2][c]);
    *out = hit.cand[nid2][0];
    return FUNSDR_OK;
}

int lte_pss_correlate(int16_t *i, int16_t *q, uint32_t n,
                      uint8_t *best_pci, int32_t *best_metric)
{
    lte_pss_hit_t hit;
    int rc;

    /* lte_scan.h documents n as a multiple of 12 (one resource block); the
     * minimum is one PSS symbol plus one correlation lag. */
    if (i == NULL || q == NULL || best_pci == NULL || best_metric == NULL)
        return FUNSDR_EINVAL;
    if ((n % 12u) != 0u || n < ((LTE_PSS_LEN + 11u) / 12u) * 12u)
        return FUNSDR_EINVAL;
    /* The buffers are normalized in place to the +-511 domain (documented
     * in lte_internal.h); the const is the header's, the mutation is ours. */
    lte_scale_inplace((int16_t *)(uintptr_t)i, (int16_t *)(uintptr_t)q, n);
    rc = lte_pss_search((int16_t *)(uintptr_t)i, (int16_t *)(uintptr_t)q, n, &hit);
    if (rc != FUNSDR_OK) return rc;
    /* PSS alone identifies only PCI mod 3 (the root); the full PCI needs
     * lte_sss_detect(). *best_pci is the nid2 hypothesis 0..2. */
    *best_pci = hit.cand[hit.best][0].nid2;
    *best_metric = hit.cand[hit.best][0].metric;
    return FUNSDR_OK;
}
