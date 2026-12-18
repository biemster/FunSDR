/*
 * FunSDR — LTE synchronization sequence generation (pure DSP, no hardware).
 *
 * Ported from NoModem (AGPL-3.0-or-later):
 *   - apps/cell_scan/main/pss.c:24-30  cs_pss_value(): the three length-62
 *     Zadoff-Chu PSS roots u = {25, 29, 34} (36.211 6.11.1.1), PCI mod 3.
 *   - apps/cell_scan/main/sss.c:14-38  msequences()/cs_sss_values(): the
 *     SSS m-sequence pair s~/c~/z~ carrying the PCI group (36.211 6.11.2).
 * srsRAN's generic ZC generator (components/lte_phy/zc_sequence.c, phi
 * tables for 1/2 PRB and the q = floor((N_zc(u+1)+v)/|N_zc(u+1)-...| rule)
 * is not needed here: PSS has a fixed length of 62 with v = 0 and no cyclic
 * shift, which reduces exactly to cs_pss_value()'s closed form. To extend
 * to other ZC lengths (PRACH, DMRS), port zc_sequence.c's
 * zc_sequence_r_uv_arg_mprb() (zc_sequence.c:92-105) on top of lte_sin_q15().
 *
 * All trigonometry is a 256-entry quarter-wave Q15 table — no libm, no
 * dynamic allocation, deterministic across builds.
 *
 * FunSDR as a whole is AGPL-3.0-or-later.
 */

#include "lte_internal.h"
#include "lte_scan.h"

/* sin(pi/2 * j/256) * 32767, j = 0..255 (quarter wave). */
static const int16_t lte_sin_tab[256] = {
        0,   201,   402,   603,   804,  1005,  1206,  1407,
     1608,  1809,  2009,  2210,  2410,  2611,  2811,  3012,
     3212,  3412,  3612,  3811,  4011,  4210,  4410,  4609,
     4808,  5007,  5205,  5404,  5602,  5800,  5998,  6195,
     6393,  6590,  6786,  6983,  7179,  7375,  7571,  7767,
     7962,  8157,  8351,  8545,  8739,  8933,  9126,  9319,
     9512,  9704,  9896, 10087, 10278, 10469, 10659, 10849,
    11039, 11228, 11417, 11605, 11793, 11980, 12167, 12353,
    12539, 12725, 12910, 13094, 13279, 13462, 13645, 13828,
    14010, 14191, 14372, 14553, 14732, 14912, 15090, 15269,
    15446, 15623, 15800, 15976, 16151, 16325, 16499, 16673,
    16846, 17018, 17189, 17360, 17530, 17700, 17869, 18037,
    18204, 18371, 18537, 18703, 18868, 19032, 19195, 19357,
    19519, 19680, 19841, 20000, 20159, 20317, 20475, 20631,
    20787, 20942, 21096, 21250, 21403, 21554, 21705, 21856,
    22005, 22154, 22301, 22448, 22594, 22739, 22884, 23027,
    23170, 23311, 23452, 23592, 23731, 23870, 24007, 24143,
    24279, 24413, 24547, 24680, 24811, 24942, 25072, 25201,
    25329, 25456, 25582, 25708, 25832, 25955, 26077, 26198,
    26319, 26438, 26556, 26674, 26790, 26905, 27019, 27133,
    27245, 27356, 27466, 27575, 27683, 27790, 27896, 28001,
    28105, 28208, 28310, 28411, 28510, 28609, 28706, 28803,
    28898, 28992, 29085, 29177, 29268, 29358, 29447, 29534,
    29621, 29706, 29791, 29874, 29956, 30037, 30117, 30195,
    30273, 30349, 30424, 30498, 30571, 30643, 30714, 30783,
    30852, 30919, 30985, 31050, 31113, 31176, 31237, 31297,
    31356, 31414, 31470, 31526, 31580, 31633, 31685, 31736,
    31785, 31833, 31880, 31926, 31971, 32014, 32057, 32098,
    32137, 32176, 32213, 32250, 32285, 32318, 32351, 32382,
    32412, 32441, 32469, 32495, 32521, 32545, 32567, 32589,
    32609, 32628, 32646, 32663, 32678, 32692, 32705, 32717,
    32728, 32737, 32745, 32752, 32757, 32761, 32765, 32766,
};

int16_t lte_sin_q15(uint16_t phase)
{
    const unsigned quad = (phase >> 14) & 3u;
    const unsigned off  = (phase >> 6) & 0xffu;
    const int16_t mag = (quad & 1u) ? lte_sin_tab[255 - off]
                                    : lte_sin_tab[off];
    return (quad & 2u) ? (int16_t)-mag : mag;
}

int16_t lte_cos_q15(uint16_t phase)
{
    return lte_sin_q15((uint16_t)(phase + 0x4000u));
}

/* ---- PSS: three length-62 Zadoff-Chu roots, u = {25, 29, 34} ------------ */

/* d(n) = exp(-j*pi*u*e(n)/63) with e(n) = n(n+1) for n < 31, (n+1)(n+2) for
 * n >= 31 (pss.c:26). The exponent only matters mod 126 (2*pi period), so
 * the phase fits small integers: phase16 = (u*e mod 126) * 65536 / 126. */
void lte_zc_pss(uint8_t pci, int16_t *re, int16_t *im, uint32_t len)
{
    static const uint8_t roots[3] = {25, 29, 34};   /* pss.c:15 */
    const unsigned u = roots[pci % 3u];
    uint32_t n;

    if (re == NULL || im == NULL) return;
    if (len > 62u) len = 62u;   /* the PSS is exactly 62 tones */
    for (n = 0; n < len; n++) {
        const unsigned e = (n < 31u) ? (unsigned)n * (n + 1u)
                                     : (unsigned)(n + 1u) * (n + 2u);
        const unsigned a = ((u * e) % 126u);
        /* phase16 = a/126 of a turn, rounded; cos = sin(phase + 1/4 turn),
         * and the LTE convention is exp(-j...) so the imaginary part negates. */
        const uint16_t phase = (uint16_t)((a * 65536u + 63u) / 126u);
        re[n] = lte_cos_q15(phase);
        im[n] = (int16_t)-lte_sin_q15(phase);
    }
}

/* ---- SSS: the s~/c~/z~ m-sequence trio and the 62-tone sequence ---------- */

/* x(0..4) = 0 0 0 0 1; s~: x(i+5) = x(i+2)+x(i), c~: x(i+3)+x(i),
 * z~: x(i+4)+x(i+2)+x(i+1)+x(i) (sss.c:14-23), mapped to +-1. */
void lte_sss_seq(int nid1, int nid2, int half, int8_t d[62])
{
    uint8_t xs[31], xc[31], xz[31];
    int8_t s[31], c[31], z[31];
    int q1, q, m, m0, m1;
    int i, n;

    if (d == NULL) return;
    nid1 = ((nid1 % 168) + 168) % 168;   /* 168 PCI groups, negatives too */
    nid2 = ((nid2 % 3) + 3) % 3;         /* 3 roots per group */

    for (i = 0; i < 5; i++) xs[i] = xc[i] = xz[i] = (i == 4) ? 1u : 0u;
    for (i = 0; i < 26; i++) {
        xs[i + 5] = (uint8_t)((xs[i + 2] + xs[i]) & 1u);
        xc[i + 5] = (uint8_t)((xc[i + 3] + xc[i]) & 1u);
        xz[i + 5] = (uint8_t)((xz[i + 4] + xz[i + 2] + xz[i + 1] + xz[i]) & 1u);
    }
    for (i = 0; i < 31; i++) {
        s[i] = (int8_t)(1 - 2 * (int)xs[i]);
        c[i] = (int8_t)(1 - 2 * (int)xc[i]);
        z[i] = (int8_t)(1 - 2 * (int)xz[i]);
    }

    /* Group-dependent cyclic shifts (36.211 6.11.2.1.1; sss.c:29-30). */
    q1 = nid1 / 30;
    q  = (nid1 + q1 * (q1 + 1) / 2) / 30;
    m  = nid1 + q * (q + 1) / 2;
    m0 = m % 31;
    m1 = (m0 + m / 31 + 1) % 31;

    for (n = 0; n < 31; n++) {
        const int s0 = s[(n + m0) % 31];
        const int s1 = s[(n + m1) % 31];
        const int c0 = c[(n + nid2) % 31];
        const int c1 = c[(n + nid2 + 3) % 31];
        const int z0 = z[(n + m0 % 8) % 31];
        const int z1 = z[(n + m1 % 8) % 31];
        d[2 * n]     = (int8_t)((half ? s1 : s0) * c0);
        d[2 * n + 1] = (int8_t)(half ? s0 * c1 * z1 : s1 * c1 * z0);
    }
}

/* SSS sequence for a PCI split as pci_low = PCI mod 3 (nid2, 0..2) and
 * pci_high = PCI / 3 (nid1, 0..167), even half of the frame (subframe 0),
 * as Q15 I/Q with the m-sequence on the real axis (im = 0). The odd half
 * (subframe 5) differs by the s~/z~ swap of lte_sss_seq(…, half = 1, …);
 * lte_sss.c generates both halves internally for detection. */
void lte_zc_sss(uint8_t pci_low, uint8_t pci_high, int16_t *re, int16_t *im,
                uint32_t len)
{
    int8_t d[62];
    uint32_t k;

    if (re == NULL || im == NULL) return;
    lte_sss_seq((int)pci_high, (int)pci_low, 0, d);
    if (len > 62u) len = 62u;
    for (k = 0; k < len; k++) {
        re[k] = (int16_t)(d[k] * 32767);
        im[k] = 0;
    }
}
