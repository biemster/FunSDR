/* FunSDR - shared CSS demodulator glue: chirp/twiddle tables, dechirp+FFT
 * detector, and the FFT kernel bindings.
 *
 * Ported from LORA32 "INFO19" main/common/modem_dsp.c (GPL-3.0-or-later;
 * FunSDR overall is AGPL-3.0-or-later). Keep attribution.
 *
 * Scope vs INFO19: INFO19's modem_dsp.c contained two modems - the shared
 * detector kernels and the "CSS1" diagnostic SF5 protocol (modem_frame_*,
 * modem_decoder_*, modem_waveform_*). FunSDR's public modem API
 * (lora_modem.h) is the SF7 modem, so this file keeps the shared kernels
 * (tables, dechirp+FFT detect, CRC16) and drops the CSS1 protocol state
 * machine (replaced by lora_encode/lora_decode/lora_rx.c). The Xtensa
 * kernels themselves (modem_fft.S / modem_vector.S) are unchanged apart
 * from their linker sections.
 *
 * Changes vs INFO19:
 *  - esp_attr.h/esp_cpu.h removed: no IRAM_ATTR, no cycle counters
 *    (ESP32fun places all .text in IRAM; timing stats are dropped).
 *  - cos/sin/lrint table generation replaced with the shared Q15
 *    fixed-point sine (no libm; firmware is freestanding).
 *  - The FFT scratch is a union so the detector can read the int16 IQ
 *    pairs as packed uint32 lanes without type-punning casts.
 *
 * The detector reproduces INFO19 lora_rx.c detect(): dechirp the 128-sample
 * window against the up- or downchirp reference, run the in-place 128-point
 * int16 FFT, then report the peak bin (de-bit-reversed) and quality =
 * peak/total of the FFT power spectrum, in ppm of the total.
 */
#include "lora_internal.h"
#include <string.h>

#define N LORA_RX_FFT_N

static lora_iq_t dsp_up[N] __attribute__((aligned(16)));
static lora_iq_t dsp_down[N] __attribute__((aligned(16)));
/* Pre-bit-reversed twiddle table consumed by modem_fft_sc16. */
static union {
    lora_iq_t iq[N / 2];
    int16_t   s16[N];
} dsp_fft_table __attribute__((aligned(16)));
static unsigned dsp_reverse[N];
static bool dsp_initialized;

/* FFT scratch, shared by every detector call (cooperative single-threaded
 * polling; no reentrancy). The three members are views on the same 512-byte
 * buffer: the dechirp kernel writes complex int16 pairs, the FFT kernel
 * transforms them in place as int16 lanes, and the detector reads the
 * packed uint32 lanes. */
static union {
    lora_iq_t iq[N];
    int16_t   s16[2 * N];
    uint32_t  u32[N];
} dsp_fft_vector __attribute__((aligned(16)));

static uint32_t dsp_last_peak;

/* ------------------------------------------------------------------ */
/* Fixed-point Q15 sine (no libm; freestanding firmware)               */
/* ------------------------------------------------------------------ */

/* Quarter-wave table: lora_sin_tab[q] = round(32767*sin(q*PI/128)),
 * q = 0..64 (tab[64] = sin(PI/2) clamped to Q15 max). Built once with an
 * integer Taylor series in Q20; the x^11 residual of the series is < 0.2
 * LSB at Q15. */
static int16_t lora_sin_tab[65];
static bool lora_sin_ready;

void lora_trig_init(void)
{
    if (lora_sin_ready) return;
    for (unsigned q = 0; q <= 64u; q++) {
        /* angle a = q*PI/128 in Q20 (PI/128 ~ 25735.9 -> 25736). */
        int32_t x = (int32_t)((uint32_t)q * 25736u);          /* |x| <= 1.647e6 */
        int64_t wide = (int64_t)x * x;
        int32_t x2 = (int32_t)(wide >> 20);
        wide = (int64_t)x2 * x;
        int32_t x3 = (int32_t)(wide >> 20);
        wide = (int64_t)x3 * x2;
        int32_t x5 = (int32_t)(wide >> 20);
        wide = (int64_t)x5 * x2;
        int32_t x7 = (int32_t)(wide >> 20);
        wide = (int64_t)x7 * x2;
        int32_t x9 = (int32_t)(wide >> 20);
        /* sin(x) = x - x^3/6 + x^5/120 - x^7/5040 + x^9/362880 (Q20),
         * each term positive, each division rounded to nearest. */
        int32_t s = x - (x3 + 3) / 6 + (x5 + 60) / 120 - (x7 + 2520) / 5040
                  + (x9 + 181440) / 362880;
        int32_t v = (s + 16) >> 5;              /* Q20 -> Q15, rounded */
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        lora_sin_tab[q] = (int16_t)v;
    }
    lora_sin_tab[64] = 32767;                   /* sin(PI/2), exact */
    lora_sin_ready = true;
}

int16_t lora_q15_sin(uint16_t phase)
{
    unsigned quad = (unsigned)phase >> 14;      /* quadrant 0..3 */
    unsigned off = (unsigned)phase & 0x3fffu;   /* within-quadrant angle */
    if (quad & 1u) off = 0x4000u - off;         /* mirror odd quadrants */
    unsigned idx = off >> 8;
    unsigned frac = off & 0xffu;
    if (idx >= 64u) { idx = 63u; frac = 255u; } /* off == 0x4000: next quarter */
    int32_t v = lora_sin_tab[idx]
              + (((int32_t)(lora_sin_tab[idx + 1] - lora_sin_tab[idx]) * (int32_t)frac) >> 8);
    if (quad & 2u) v = -v;
    return (int16_t)v;
}

void modem_dsp_init(void)
{
    if (dsp_initialized) return;
    lora_trig_init();
    for (unsigned k = 0; k < N; k++) {
        /* Base upchirp at Fs=BW: p = PI*(k*k/N - k)
         *   = 2*PI*(k*k - k*N)/256 for N=128 -> 16-bit turn phase. */
        uint16_t phase = (uint16_t)((((unsigned)k * k - (unsigned)k * N) & 255u) << 8);
        dsp_up[k].i = lora_q15_cos(phase);
        dsp_up[k].q = lora_q15_sin(phase);
        dsp_down[k].i = dsp_up[k].i;
        dsp_down[k].q = (int16_t)-dsp_up[k].q;
        unsigned r = 0;
        for (unsigned j = 0; j < 7; j++) r = (r << 1) | ((k >> j) & 1u);
        dsp_reverse[k] = r;
    }
    for (unsigned k = 0; k < N / 2; k++) {
        uint16_t phase = (uint16_t)((unsigned)k << 9);   /* +2*PI*k/N */
        /* Values match INFO19 lora_rx.c init() exactly: it stores
         * {cos(2*PI*k/N), sin(2*PI*k/N)} at index reverse[k]>>1 (which is
         * the conjugate of modem_dsp.c's -2*PI*k/N twiddle, applied
         * conjugated by the kernel). */
        dsp_fft_table.iq[dsp_reverse[k] >> 1].i = lora_q15_cos(phase);
        dsp_fft_table.iq[dsp_reverse[k] >> 1].q = lora_q15_sin(phase);
    }
    dsp_initialized = true;
}

const lora_iq_t *modem_dsp_up_chirp(void)
{
    if (!dsp_initialized) modem_dsp_init();
    return dsp_up;
}

uint32_t modem_dsp_last_peak(void)
{
    return dsp_last_peak;
}

/* INFO19 modem_crc16: CRC16-CCITT-FALSE (poly 0x1021, init 0xffff, MSB
 * first). Used by the INFO19 CSS1 transport framing; kept for the glue
 * layer (the radio-packet CRC is lora_codec.c's payload_crc). */
uint16_t modem_crc16(const uint8_t *p, size_t n)
{
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= (uint16_t)((uint16_t)*p++ << 8);
        for (unsigned k = 0; k < 8; k++) crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}

unsigned modem_dsp_detect(const lora_iq_t *window, int is_down, uint16_t *quality)
{
    if (!dsp_initialized) modem_dsp_init();
    const lora_iq_t *chirp = is_down ? dsp_down : dsp_up;
#if defined(LORA_HOST_TEST)
    /* Portable reference path (INFO19's LORA_HOST_TEST branch). */
    int32_t vi[N], vq[N];
    for (unsigned k = 0; k < N; k++) {
        int32_t i = window[k].i, q = window[k].q;
        int32_t c = chirp[k].i, s = chirp[k].q;
        vi[dsp_reverse[k]] = (i * c + q * s) >> 15;
        vq[dsp_reverse[k]] = (q * c - i * s) >> 15;
    }
    for (unsigned length = 2; length <= N; length *= 2) {
        unsigned half = length / 2, step = N / length;
        for (unsigned at = 0; at < N; at += length) {
            for (unsigned j = 0; j < half; j++) {
                /* INFO19 reference twiddle: p = -2*PI*j*step/N, so
                 * c = cos(p), s = sin(p) with p negative. */
                uint16_t phase = (uint16_t)((j * step) << 9);
                int32_t c = (int32_t)lora_q15_cos(phase);
                int32_t s = -(int32_t)lora_q15_sin(phase);
                unsigned a = at + j, b = a + half;
                int32_t i = (vi[b] * c - vq[b] * s) >> 15;
                int32_t q = (vi[b] * s + vq[b] * c) >> 15;
                int32_t ai = vi[a], aq = vq[a];
                vi[a] = (ai + i) >> 1;
                vq[a] = (aq + q) >> 1;
                vi[b] = (ai - i) >> 1;
                vq[b] = (aq - q) >> 1;
            }
        }
    }
    unsigned best = 0;
    uint32_t total = 0, peak = 0;
    for (unsigned k = 0; k < N; k++) {
        int32_t i = vi[k], q = vq[k];
        uint32_t p = (uint32_t)(i * i + q * q);
        total += p;
        if (p > peak) { peak = p; best = k; }
    }
    *quality = total ? (uint16_t)(((uint64_t)peak * 1000u) / total) : 0;
    dsp_last_peak = peak;
    return best;
#else
    modem_dechirp_sc16(window, dsp_fft_vector.iq, chirp, N / 4u);
    modem_fft_sc16(dsp_fft_vector.s16, (int)N, dsp_fft_table.s16);
    /* Input comes from modest-amplitude int16 IQ (10-bit-class captures).
     * Stage scaling keeps |components| below ~1024, so the 128-bin total
     * power fits uint32. Avoid software int64 multiplies in the detector. */
    unsigned best = 0;
    uint32_t total = 0, peak = 0;
    for (unsigned k = 0; k < N; k++) {
        uint32_t packed = dsp_fft_vector.u32[k];
        int32_t i = (int32_t)(packed << 16) >> 16, q = (int32_t)packed >> 16;
        uint32_t p = (uint32_t)(i * i + q * q);
        total += p;
        if (p > peak) { peak = p; best = k; }
    }
    *quality = total ? (uint16_t)((float)peak * modem_dsp_reciprocal((float)total) * 1000.0f) : 0;
    dsp_last_peak = peak;
    /* FFT output is in bit-reversed order (see modem_fft.S); map to the
     * natural bin. */
    return dsp_reverse[best];
#endif
}
