/*
 * FunSDR - LoRa-style (CSS chirp) modem, internal shared definitions.
 *
 * INTERNAL header - not part of the public modem API (see lora_modem.h).
 * It folds the parts of the LORA32 "INFO19" internal headers
 * (lora_codec.h, lora_rx.h, modem_dsp.h) that the FunSDR port still needs,
 * plus IDF-free replacements for everything the originals pulled from
 * esp_attr.h / esp_cpu.h / sdkconfig.h.
 *
 * License / attribution:
 *   FunSDR is AGPL-3.0-or-later. The ported DSP originates from LORA32
 *   "INFO19" (GPL-3.0-or-later, main/common/). INFO19's SF7 codec follows
 *   gr-lora_sdr algorithms (GPL-3.0-or-later); its FFT kernel derives from
 *   esp-dsp dsps_fft2r_sc16_aes3_ (Apache-2.0, Espressif); its PIE vector
 *   kernels adapt eSpDR/ESPARGOS s3_unpack.S (GPL-3.0-or-later).
 *   Keep these notices.
 *
 * Experimental prototype semantics inherited from INFO19: custom framing,
 * SF7 / 1.25 MHz bandwidth, NOT Semtech-LoRa interoperable.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ------------------------------------------------------------------------
 * Build switches and section macros
 *
 * - LORA_HOST_TEST: build the portable C reference paths (C dechirp + FFT,
 *   plain float reciprocal) instead of the Xtensa PIE/ee.* kernels. The
 *   ESP32fun build never defines it; the INFO19 host self-tests did.
 * - IRAM_ATTR / DRAM_ATTR annotations are dropped: ESP32fun places all
 *   .text in IRAM (generated linker script collects .text*).
 * ------------------------------------------------------------------------ */
#define LORA_HOT /* all code is IRAM-resident under ESP32fun; nothing to mark */

/* ------------------------------------------------------------------------
 * Fixed protocol constants (replacements for INFO19 build-time values)
 *
 * INFO19 fixed these through its Kconfig/sdkconfig and hardcoded literals.
 * Each one is documented where it is used; they are collected here so the
 * framing is auditable in one place. There were no CONFIG_* macros in the
 * INFO19 DSP sources themselves (only esp_attr/esp_cpu includes, which are
 * removed); the values below reproduce the literals receiver.c/lora_tx.h/
 * lora_rx.c were validated against.
 * ------------------------------------------------------------------------ */
#define LORA7_MAX_SYMBOLS       600u  /* lora_codec.h: worst-case codeword symbols */
#define LORA_RX_FFT_N           128u  /* lora_rx.c N: SF7 -> 128-point FFT, Fs = BW */
#define LORA_RX_FFT_N_MASK      127u
#define LORA_QUALITY_PREAMBLE   300u  /* detect() preamble quality threshold */
#define LORA_QUALITY_SYNC       250u  /* detect() sync/payload quality threshold */
#define LORA_SYNC1_SHIFT        8u    /* INFO19 sync word 1 (chip shift) */
#define LORA_SYNC2_SHIFT        16u   /* INFO19 sync word 2 (chip shift) */
#define LORA_DOWNCHIRP_SAMPLES  288u  /* 2.25 downchirp symbols at Fs=BW (2.25*128) */
#define LORA_PAYLOAD_START_OFFSET 416u /* lora_rx.c: sync2_start - delta + 416 */
/* Note: LORA_PAYLOAD_MAX (255) comes from the public lora_modem.h; files
 * that do not include it use the literal 255. Do not redefine it here. */

/* TX shaping (new for FunSDR; chosen to match INFO19's validated levels) */
#define LORA_TX_PRE_DEFAULT     8u    /* INFO19 preamble: 8 upchirps */
#define LORA_TX_PRE_MIN         4u    /* RX needs 3 hits + margin */
#define LORA_TX_PRE_MAX         32u
/* Preamble cap for the single-burst TX prefix (lora_tx_prefix_sample_count):
 * one 40 MS/s bank burst is 16380 words = 1638 baseband samples at x10;
 * sync (2 symbols) + 2.25 downchirps (288 samples) leave 1350 samples for
 * preamble+sync, i.e. (pre + 2) * 128 <= 1350 -> pre <= 8. The default 8
 * therefore fits exactly (1568 samples = 15680 words). */
#define LORA_TX_PREFIX_MAX_PRE  8u
#ifndef LORA_TX_AMPLITUDE
/* Q15 amplitude of emitted TX samples. INFO19 drove the DAC with IQ10
 * amplitude 180 of 511 (35.2% full scale); 11500/32767 = 35.1% of int16. */
#define LORA_TX_AMPLITUDE       11500
#endif

/* LORA_RING_POOL_SAMPLES (the ring's fixed static pool size) moved to
 * lora_modem.h — it configures the public ring API, and modem_ring.c is
 * standalone (includes only lora_modem.h). */

/* ------------------------------------------------------------------------
 * Shared types (from LORA32 modem_dsp.h / lora_codec.h / lora_rx.h)
 * ------------------------------------------------------------------------ */
typedef struct { int16_t i, q; } lora_iq_t;

typedef struct {
    uint8_t length, cr;
    bool crc;
    unsigned corrected;
} lora7_header_t;

typedef void (*lora_packet_fn)(const uint8_t *payload, const lora7_header_t *header);

typedef struct {
    uint32_t input, samples, ffts, syncs, headers, packets;
    uint32_t header_fail, crc_fail, discontinuities;
    uint16_t quality;
    int16_t timing, cfo;
} lora_rx_stats_t;

/* ------------------------------------------------------------------------
 * SF7 codec (LORA32 lora_codec.c; follows gr-lora_sdr)
 * ------------------------------------------------------------------------ */
void   lora7_init(void);
size_t lora7_encode(const uint8_t *payload, size_t n, unsigned cr, bool crc,
                    uint8_t *symbols, size_t capacity);
bool   lora7_header(const uint8_t *symbols, size_t count, lora7_header_t *h);
bool   lora7_decode(const uint8_t *symbols, size_t count, uint8_t *out,
                    size_t capacity, lora7_header_t *h);

/* ------------------------------------------------------------------------
 * Shared DSP glue (FunSDR modem_dsp.c)
 *
 * Owns the chirp/twiddle tables and the FFT scratch, and wraps the two
 * Xtensa kernels (symbols exported by modem_fft.S / modem_vector.S):
 * ------------------------------------------------------------------------ */
#if !defined(LORA_HOST_TEST)
/* Radix-2 complex int16 FFT, in place, bit-reversed twiddle table.
 * N must be a power of two, >= 8. Returns 0. */
extern int  modem_fft_sc16(int16_t *data, int n, int16_t *w);
/* Dechirp: dst = src (x) chirp table (complex multiply), 4 complex samples
 * per group. All pointers 16-byte aligned; groups = FFT size / 4. */
extern void modem_dechirp_sc16(const lora_iq_t *src, lora_iq_t *dst,
                               const lora_iq_t *chirp, unsigned groups);
#endif

void            modem_dsp_init(void);
unsigned        modem_dsp_detect(const lora_iq_t *window, int is_down, uint16_t *quality);
const lora_iq_t *modem_dsp_up_chirp(void);
uint32_t        modem_dsp_last_peak(void);
uint16_t        modem_crc16(const uint8_t *p, size_t n);

/* Positive finite denominator only. On Xtensa this is the hardware
 * reciprocal seed with two Newton corrections (canonical RECIP0.S sequence,
 * Cadence Xtensa ISA Summary); elsewhere plain division. */
static inline float modem_dsp_reciprocal(float x)
{
#if defined(__XTENSA__) && !defined(LORA_HOST_TEST)
    float r, t;
    __asm__("recip0.s %0,%2\nconst.s %1,1\nmsub.s %1,%2,%0\n"
            "madd.s %0,%0,%1\nconst.s %1,1\nmsub.s %1,%2,%0\nmaddn.s %0,%0,%1"
            : "=&f"(r), "=&f"(t) : "f"(x));
    return r;
#else
    return 1.0f / x;
#endif
}

/* ------------------------------------------------------------------------
 * Streaming RX core (FunSDR lora_rx.c) - usable by the main.c glue for a
 * polled, sample-by-sample receive path. lora_decode() drives the same core
 * over one captured burst.
 *
 * Input contract: planar/interleaved int16 I/Q sampled at exactly
 * Fs = bw_khz * 1000 Hz, zero-IF (at the LO). One chirp symbol spans
 * 2^SF = 128 samples. Residual CFO up to ~+/-16 bins is estimated and
 * removed internally, so no external carrier offset is required.
 * ------------------------------------------------------------------------ */
void lora_rx_start(lora_packet_fn emit);
void lora_rx_block(const lora_iq_t *input, unsigned count);
void lora_rx_sample(int16_t i, int16_t q);
void lora_rx_discontinuity(void);
lora_rx_stats_t lora_rx_stats(void);

/* ------------------------------------------------------------------------
 * Small IDF-free helpers
 * ------------------------------------------------------------------------ */
static inline int lora_abs_int(int x) { return x < 0 ? -x : x; }

/* Quarter-wave sine table in Q15, built once with an integer Taylor series
 * (no libm: the firmware is freestanding and must not link -lm).
 * lora_q15_sin(phase): phase 0..65535 maps to 0..2*pi. */
void    lora_trig_init(void);
int16_t lora_q15_sin(uint16_t phase);

static inline int16_t lora_q15_cos(uint16_t phase)
{
    return lora_q15_sin((uint16_t)(phase + 0x4000u));
}

/* log2(v) in Q8 for v != 0 (0 returns INT32_MIN-ish sentinel; callers
 * pre-clamp). Used only for the optional rssi/snr estimates. */
static inline int32_t lora_log2_q8(uint32_t v)
{
    int32_t r = 0;
    if (v == 0u) return -0x40000000;
    while (v < 0x8000000u) { v <<= 1; r -= 0x100; }
    r += 27 << 8;                          /* v is now in [2^27, 2^28) */
    v -= 0x8000000u;                       /* fraction of a power of two */
    r += (int32_t)(v >> 19);               /* frac*256 = (v-2^27)/2^19 */
    return r;
}

/* round(10 * log10(power)) via log2: 10*log10(x) = log2(x) * 3.0103,
 * 3.0103 * 256 = 770.6 -> Q8 arithmetic with 770. Error < 0.1 dB. */
static inline int lora_db10(uint32_t power)
{
    int32_t db_q8 = (lora_log2_q8(power) * 770) >> 8;
    return (int)((db_q8 + 128) >> 8);
}
