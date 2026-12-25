/*
 * FunSDR — rate conversion implementation. See rateconv.h.
 * Q14 fixed-point; products are int32 (Q14 tap x Q15/IQ10 sample <= 2^29)
 * with per-tap rounding, accumulated after >>14 so every accumulator stays
 * comfortably inside int32.
 */
#include "rateconv.h"
#include "resample_taps.h"
#include "lora_tx_taps.h"

#include <string.h>

/* ---- LTE: 16 MS/s -> 1.92 MS/s, rational x3/25 --------------------------
 * Output n sits at input position n*25/3; the fractional part (n*25)%3
 * selects one of three phase filters. Taps are symmetric around the center
 * (RESAMPLE_TAPS odd), so the window is [base-half, base+half]. */
uint32_t rateconv_lte_resample_words(const uint32_t *words, uint32_t n,
                                     int16_t *out_i, int16_t *out_q,
                                     uint32_t out_max)
{
    if (!words || !out_i || !out_q || n == 0) return 0;
    const int32_t half = (RESAMPLE_TAPS - 1) / 2;
    uint32_t written = 0;

    for (uint32_t o = 0; o < out_max; o++) {
        const uint32_t pos = o * RESAMPLE_DEN;      /* o*25 */
        const uint32_t base = pos / RESAMPLE_NUM;   /* o*25/3 */
        const uint32_t phase = pos % RESAMPLE_NUM;  /* 0..2 */
        const int32_t start = (int32_t)base - half;
        int32_t acc_i = 0, acc_q = 0;
        for (int32_t k = 0; k < (int32_t)RESAMPLE_TAPS; k++) {
            const int32_t m = start + k;
            if (m < 0 || (uint32_t)m >= n) continue; /* edge zero-fill */
            const uint32_t w = words[m];
            const int32_t si = funsdr_signext10(w);
            const int32_t sq = funsdr_signext10(w >> SDR_WORD_Q_SHIFT);
            const int32_t t = funsdr_resample_taps[phase][k];
            acc_i += (int32_t)(((int32_t)t * si + (1 << 13)) >> 14);
            acc_q += (int32_t)(((int32_t)t * sq + (1 << 13)) >> 14);
        }
        out_i[o] = (int16_t)funsdr_clamp_int(acc_i, -32768, 32767);
        out_q[o] = (int16_t)funsdr_clamp_int(acc_q, -32768, 32767);
        written++;
    }
    return written;
}

/* ---- LoRa RX: 16 MS/s -> 4 MS/s, ÷4 boxcar -------------------------------
 * INFO19 modem_decoder_native's decimation stage (4 mixed samples summed,
 * >>2); FunSDR omits the NCO mix (zero-IF tuning lives in sdr_tune()). */
uint32_t rateconv_lora_decimate4(const int16_t *in_i, const int16_t *in_q,
                                 uint32_t n, int16_t *out_iq,
                                 uint32_t out_max)
{
    if (!in_i || !in_q || !out_iq || n == 0) return 0;
    uint32_t written = 0;

    for (uint32_t j = 0; j < out_max; j++) {
        const uint32_t b = 4 * j;
        if (b + 4 > n) break; /* only complete groups; partials drop */
        int32_t si = 0, sq = 0;
        for (uint32_t k = 0; k < 4; k++) {
            si += in_i[b + k];
            sq += in_q[b + k];
        }
        out_iq[2 * written]     = (int16_t)(si >> 2);
        out_iq[2 * written + 1] = (int16_t)(sq >> 2);
        written++;
    }
    return written;
}

/* ---- LoRa TX: 4 MS/s -> 40 MS/s packed DAC words, x10 ----------------------
 * Zero-stuff x10, then 64-tap FIR (cutoff 2.1 MHz at 40 MS/s) to remove the
 * source-rate images. The DAC has no 16 MS/s rate (zsdr measured: trigger
 * bit 15 = 80 MS/s, clear = 40 MS/s), so 40 MS/s is the LoRa TX rate and
 * x10 the interpolation factor. Input Q15 is scaled to IQ10 (>>6) per the
 * sdr_tx word contract (NoModem esp_sdr_tx_word packs the low 10 bits; here
 * the scaling happens before filtering so the FIR sees IQ10 range and the
 * packed output stays in range). */
uint32_t rateconv_lora_tx40(const int16_t *in_i, const int16_t *in_q,
                            uint32_t n, uint32_t *out_words,
                            uint32_t out_max)
{
    if (!in_i || !in_q || !out_words || n == 0) return 0;
    const int32_t half = LORA_TX_TAPS / 2;
    uint32_t written = 0;

    for (uint32_t w = 0; w < out_max && w < LORA_TX_INTERP * n; w++) {
        /* Output word w covers zero-stuffed position w; the FIR window is
         * [w-half+1, w+half]; early/late edges see zero-padding. */
        const int32_t center = (int32_t)w;
        int32_t acc_i = 0, acc_q = 0;
        for (int32_t k = 0; k < (int32_t)LORA_TX_TAPS; k++) {
            const int32_t m = center - half + 1 + k; /* zero-stuffed index */
            if (m < 0) continue;
            const uint32_t src = (uint32_t)m / LORA_TX_INTERP;
            if ((uint32_t)m % LORA_TX_INTERP != 0) continue; /* zero-stuffed */
            if (src >= n) break;
            const int32_t t = funsdr_lora_tx_taps[k];
            acc_i += (int32_t)(((int32_t)t * (in_i[src] >> 6) + (1 << 13)) >> 14);
            acc_q += (int32_t)(((int32_t)t * (in_q[src] >> 6) + (1 << 13)) >> 14);
        }
        const int32_t ii = funsdr_clamp_int(acc_i, -512, 511);
        const int32_t qq = funsdr_clamp_int(acc_q, -512, 511);
        out_words[written] = ((uint32_t)(uint16_t)ii & 0x3ffu) |
                             (((uint32_t)(uint16_t)qq & 0x3ffu) << 10u);
        written++;
    }
    return written;
}