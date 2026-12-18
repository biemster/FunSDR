/* Aligned CSS symbol DSP only: Fs=BW, no packet sync, coding, or RF assumed.
 *
 * FunSDR port of LORA32 "INFO19" main/common/css_symbol.h (GPL-3.0-or-later;
 * FunSDR overall is AGPL-3.0-or-later). Keep attribution.
 *
 * Changes vs INFO19: the cosf/sinf/lrintf calls were replaced with the
 * shared Q15 fixed-point sine from lora_internal.h so this header needs no
 * libm (the firmware is freestanding). The float FFT core itself is
 * unchanged. This is a diagnostic single-symbol modulate/demodulate helper
 * (the "CSSMOD"/"CSSDEMOD" building block); the packet modem lives in
 * lora_codec.c / lora_rx.c. Include from ONE translation unit only: the
 * work buffer is a file-scope static, as in INFO19.
 */
#pragma once
#include <stdint.h>
#include "lora_internal.h"

#define CSS_MAX_N 512u
typedef struct { float re, im; } css_complex_t;
static css_complex_t css_work[CSS_MAX_N];

/* css_phase(k,n) = PI*(k*k/n - k) = 2*PI*(k*k - k*n)/(2*n), as a 16-bit
 * turn phase (65536 = 2*PI). n = 2^sf, so 65536/(2n) = 2^(15-sf). */
static uint16_t css_phase16(unsigned k, unsigned n)
{
    unsigned two_n = n << 1;
    unsigned m = (k * k + two_n * n - k * n) & (two_n - 1u);
    unsigned sf1 = 0;                    /* sf1 = log2(n) */
    for (unsigned t = n; t > 1u; t >>= 1) sf1++;
    return (uint16_t)(sf1 <= 15u ? (m << (15u - sf1)) : (m >> (sf1 - 15u)));
}

static void css_modulate(int8_t *out, unsigned sf, unsigned symbol)
{
    unsigned n = 1u << sf;
    for (unsigned k = 0; k < n; k++) {
        unsigned shifted = (k + symbol) & (n - 1u);
        uint16_t phase = css_phase16(shifted, n);
        int32_t c = lora_q15_cos(phase), s = lora_q15_sin(phase);
        /* lrintf(100*cos(phase)) -> Q15*100 scaled, rounded to nearest */
        out[2 * k] = (int8_t)((c * 100 + 16384) >> 15);
        out[2 * k + 1] = (int8_t)((s * 100 + 16384) >> 15);
    }
}

static unsigned css_demodulate(const int8_t *iq, unsigned sf, float *peak_fraction)
{
    unsigned n = 1u << sf;
    for (unsigned k = 0; k < n; k++) {
        uint16_t phase = css_phase16(k, n);
        float c = (float)lora_q15_cos(phase) / 32768.0f;
        float s = (float)lora_q15_sin(phase) / 32768.0f;
        float re = (float)iq[2 * k], im = (float)iq[2 * k + 1];
        css_work[k] = (css_complex_t){re * c + im * s, im * c - re * s};
    }
    for (unsigned i = 1, j = 0; i < n; i++) {
        unsigned bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { css_complex_t tmp = css_work[i]; css_work[i] = css_work[j]; css_work[j] = tmp; }
    }
    /* Twiddle angles are -2*pi*j/len; taken from the Q15 table via the
     * stage exponent so no division or libm is involved. */
    unsigned stage = 1;
    for (unsigned len = 2; len <= n; len <<= 1, stage++) {
        for (unsigned i = 0; i < n; i += len) {
            unsigned half = len >> 1;
            for (unsigned j = 0; j < half; j++) {
                uint16_t phase = (uint16_t)(j << (16u - stage));
                css_complex_t w = {(float)lora_q15_cos(phase) / 32768.0f,
                                   -(float)lora_q15_sin(phase) / 32768.0f};
                css_complex_t a = css_work[i + j], b = css_work[i + j + half];
                css_complex_t v = {b.re * w.re - b.im * w.im, b.re * w.im + b.im * w.re};
                css_work[i + j] = (css_complex_t){a.re + v.re, a.im + v.im};
                css_work[i + j + half] = (css_complex_t){a.re - v.re, a.im - v.im};
            }
        }
    }
    unsigned best = 0;
    float peak = 0.0f, total = 0.0f;
    for (unsigned i = 0; i < n; i++) {
        float p = css_work[i].re * css_work[i].re + css_work[i].im * css_work[i].im;
        total += p;
        if (p > peak) { peak = p; best = i; }
    }
    *peak_fraction = total > 0.0f ? peak / total : 0.0f;
    return best;
}
