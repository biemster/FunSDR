/*
 * FunSDR — LTE downlink scanner, internal shared definitions.
 * NOT a public interface: included only by lte_scan.c, lte_pss.c, lte_sss.c
 * and lte_zc.c. The public API lives in lte_scan.h (do not edit from here).
 *
 * Ported from NoModem (AGPL-3.0-or-later): apps/cell_scan/main/{pss,sss,scan}.c
 * and components/lte_phy sequence code (srsRAN-derived). srsRAN types, dynamic
 * allocation and libm are replaced by fixed/float-hardware math; see the
 * per-file comments for the mapping.
 *
 * FunSDR as a whole is AGPL-3.0-or-later.
 */
#ifndef LTE_INTERNAL_H_
#define LTE_INTERNAL_H_

#include <stdint.h>

#include "funsdr.h"

/* =========================================================================
 * SIGNAL MODEL (capture chain — READ THIS BEFORE CHANGING sdr_rx.c)
 * =========================================================================
 * The DSP below works at LTE_SDR_RATE_HZ = 1.92 MS/s, the natural LTE low
 * rate (30.72 MS/s / 16), where every timing is an exact integer:
 *
 *   - one OFDM symbol useful part = 66.667 us  -> 128 samples exactly
 *   - normal CP                   =  4.6875 us ->   9 samples exactly
 *   - subcarrier spacing 15 kHz   -> one subcarrier = 1/128 turn per sample
 *   - SSS->PSS useful-part leads (NoModem sss.c: sss_lead[4], in us):
 *       FDD normal 71.354 -> 137, FDD ext 83.333 -> 160,
 *       TDD normal 214.583 -> 412, TDD ext 250.0 -> 480 samples (all exact)
 *
 * The capture chain (see rateconv.h): sdr_snapshot_bank() records 16000 raw
 * words at the dump engine's native 16 MS/s; rateconv_lte_resample_words()
 * applies the x3/25 rational resampler and writes n*3/25 = 1920 samples of
 * 1.92 MS/s baseband (lte_scan.c's LTE_SCAN_CAP_SAMPLES). PSS + SSS occupy
 * the central 62 subcarriers (~1.08 MHz), well inside the 1.92 MS/s Nyquist
 * window, so a 10 MHz LTE channel is scanned by tuning the LO to the cell
 * center; the rest of the channel is irrelevant here.
 *
 * To retarget the DSP rate, override LTE_SDR_RATE_HZ and adjust the
 * snapshot/resample split in lte_scan.c — every timing constant here is
 * derived from LTE_SDR_RATE_HZ (and must stay integral: see the #error).
 * ========================================================================= */
#ifndef LTE_SDR_RATE_HZ
#define LTE_SDR_RATE_HZ 1920000u
#endif

/* Useful part of one OFDM symbol (66.667 us) and the normal CP (4.6875 us). */
#define LTE_SYM_SAMPLES   (((LTE_SDR_RATE_HZ) + 7500u) / 15000u) /* rate/15 kHz, rounded */
#define LTE_CP_SAMPLES    (LTE_SYM_SAMPLES / 14u)                /* 9 at 1.92 MS/s */

/* PSS/SSS useful-part length in samples (66.667 us = 62 subcarriers). */
#define LTE_PSS_LEN       LTE_SYM_SAMPLES

/* SSS useful-part start before the PSS useful-part start, per layout
 * (order matches NoModem cell_search.h enum cs_layout). */
#define LTE_SSS_LEAD_FDD_N  (LTE_SYM_SAMPLES + LTE_CP_SAMPLES)          /* 137 */
#define LTE_SSS_LEAD_FDD_X  (LTE_SYM_SAMPLES + LTE_SYM_SAMPLES / 4u)    /* 160 */
#define LTE_SSS_LEAD_TDD_N  (3u * LTE_SYM_SAMPLES + (7u * LTE_SYM_SAMPLES) / 32u) /* 412 */
#define LTE_SSS_LEAD_TDD_X  (15u * LTE_SYM_SAMPLES / 4u)                /* 480 */

#if LTE_PSS_LEN < 62 || LTE_SSS_LEAD_TDD_X < LTE_SSS_LEAD_FDD_N
#error "LTE_SDR_RATE_HZ too low: OFDM symbol does not span 62 subcarriers"
#endif

/* Amplitude domain: inputs are normalized in place to the 10-bit ADC range
 * (+-511), the same convention as NoModem's raw dump words — this is why
 * NoModem's thresholds and its dBFS reference (2^18) transfer unchanged. */
#define LTE_FULL_SCALE   511

/* =========================================================================
 * THRESHOLDS — kept from NoModem apps/cell_scan/main/cell_search.h
 * (metrics are normalized |correlation|^2 in Q31.30: 2^30 == 1.0)
 * =========================================================================
 * LTE_PSS_MIN   (CS_PSS_MIN  0.3): PSS metric worth an SSS check
 *   ("noise <= 0.26 in the probe flight", cell_search.h:60).
 * LTE_SSS_MIN   (CS_SSS_MIN  0.4): SSS metric for a confirmed cell
 *   ("noise and off-raster PSS peaks <= 0.24 on the PC", cell_search.h:61).
 * LTE_SSS_WEAK  (CS_SSS_WEAK 0.2): weak SSS. NoModem keeps a weak hit only
 *   when a MIB confirms it (scan.c:293); FunSDR has no MIB decoder, so weak
 *   hits are dropped (verdict 2 required, see lte_sss_detect).
 * Acceptance rule (sss.c cs_identify:121): confirmed if
 *   metric >= CS_SSS_MIN && metric >= 1.8 * second-best hypothesis;
 *   weak     if metric >= CS_SSS_WEAK && metric >= 2.0 * second.
 * ========================================================================= */
#define LTE_PSS_MIN_Q30       322122547L   /* 0.3  * (1<<30) */
#define LTE_SSS_MIN_Q30       429496729L   /* 0.4  * (1<<30) */
#define LTE_SSS_WEAK_Q30      214748365L   /* 0.2  * (1<<30) */
#define LTE_SSS_RATIO_CONFIRM 1.8f
#define LTE_SSS_RATIO_WEAK    2.0f

/* PSS frequency-offset search: NoModem pss.c tests the reference spectrum
 * moved by 5 bins of a 1024-point FFT at 1 MS/s = 4.88 kHz per step over
 * +-11 steps (CS_SHIFTS_WIDE, cell_search.h:41) = +-53.7 kHz, "an unknown
 * crystal" (S3 boards are ~10 ppm off => +-26 kHz at 2.6 GHz). FunSDR uses
 * the same count with a 5 kHz step (direct time-domain reference rotation;
 * mathematically identical to the source's spectral shift, pss.c:143).
 * After sdr_set_freq_corr_ppb() calibration NoModem narrows to 3 steps
 * (scan.c:298-301); reduce LTE_PSS_SHIFTS to 3 to match. */
#define LTE_PSS_SHIFTS   11
#define LTE_PSS_SHIFT_HZ 5000    /* Hz, integer; NoModem steps 4.88 kHz */

/* Candidates kept per PSS root (local maxima over the offset grid; NoModem
 * keeps 8, cell_search.h:21 — 4 is enough here because every candidate is
 * SSS-tested; raise if cells are missed near strong aliases). */
#define LTE_PSS_CANDS    4

/* =========================================================================
 * Internal types and cross-module entry points.
 * ========================================================================= */

/* lte_cell_t.pci marker when no SSS confirmed (PSS-only or nothing found;
 * the struct has no explicit "valid" flag, callers check found_sss). */
#define LTE_PCI_UNKNOWN 0xffffu /* uint16_t sentinel: PCIs run 0..503 */

/* One PSS peak (port of cell_search.h struct pss_cand). metric is the
 * normalized |correlation|^2 in Q31.30 (0..~2^30); pos is the useful-part
 * start in samples; cfo_hz is the cell-minus-LO offset. */
typedef struct {
    int32_t metric;    /* Q31.30 */
    int32_t cfo_hz;    /* cell offset from the LO, Hz */
    int32_t pos;       /* PSS useful-part start, samples */
    uint8_t nid2;
} lte_pss_cand_t;

/* Result of one burst search (port of cell_search.h struct pss_hit).
 * floor: mean over lags of the best per-lag metric (0-shift pass). */
typedef struct {
    lte_pss_cand_t cand[3][LTE_PSS_CANDS];
    int32_t        floor;   /* Q31.30 */
    uint8_t        best;    /* strongest root 0..2 */
} lte_pss_hit_t;

/* SSS verdict (port of cell_search.h struct sss_hit + cs_identify return):
 * 2 = confirmed cell, 1 = weak (dropped without a MIB — none here), 0 = none. */
typedef struct {
    int32_t metric;    /* Q31.30, winning hypothesis */
    int32_t second;    /* Q31.30, best other hypothesis */
    int32_t timing;    /* PSS useful-part start, samples into the capture */
    int16_t nid1;      /* winning group 0..167 (PCI = 3*nid1 + nid2) */
    uint8_t sf;        /* 0: PSS in subframe 0 (TDD 1), 5: subframe 5 (TDD 6) */
    uint8_t layout;    /* 0 FDD normal, 1 FDD ext CP, 2 TDD normal, 3 TDD ext */
    uint8_t verdict;   /* 0 / 1 / 2, see the thresholds above */
} lte_sss_hit_t;

/* ---- lte_zc.c ------------------------------------------------------------ */

/* Q15 sine of a 16-bit phase (65536 == one turn), 256-entry quarter-wave
 * LUT, no libm. lte_cos_q15(phase) == lte_sin_q15(phase + 0x4000). */
int16_t lte_sin_q15(uint16_t phase);
int16_t lte_cos_q15(uint16_t phase);

/* The SSS domain sequence d[0..61] (36.211 6.11.2.1) as +-1 values, port of
 * NoModem sss.c cs_sss_values(): nid1 0..167, nid2 0..2, half 0 (subframe 0)
 * or 1 (subframe 5). Shared by lte_zc_sss() (half 0) and lte_sss.c. */
void lte_sss_seq(int nid1, int nid2, int half, int8_t d[62]);

/* ---- lte_pss.c ----------------------------------------------------------- */

/* Normalize a burst in place to the +-511 (10-bit) domain so every fixed
 * point accumulator below is overflow-safe for any int16 input. Idempotent.
 * NOTE: public lte_pss_correlate()/lte_sss_detect() documented in lte_scan.h
 * therefore modify their input buffers; pass a scratch capture. */
void lte_scale_inplace(int16_t *i, int16_t *q, uint32_t n);

/* Full port of pss.c pss_search()+pss_refine() for one burst: all 3 roots,
 * LTE_PSS_SHIFTS offsets, per-lag energy normalization, candidate list per
 * root, then the block-phase CFO refinement of the leading candidates.
 * ci/cq must hold n >= LTE_PSS_LEN samples (already +-511-normalized is not
 * required — this call normalizes in place itself). Returns FUNSDR_OK or
 * FUNSDR_EINVAL. */
int lte_pss_search(int16_t *ci, int16_t *cq, uint32_t n, lte_pss_hit_t *hit);

/* SSS detection with the PSS candidate already known (the fast path used by
 * lte_scan.c; port of sss.c sss_detect()+cs_identify()). Verdict per the
 * thresholds above; timing = PSS useful-part start in samples. */
void lte_sss_detect_cand(const int16_t *i, const int16_t *q, uint32_t n,
                         const lte_pss_cand_t *pss, lte_sss_hit_t *hit);

/* Single-root PSS search for a known nid2 (used by lte_sss_detect() to
 * re-time the cell; returns FUNSDR_OK / FUNSDR_EEMPTY / FUNSDR_EINVAL). */
int lte_pss_find_root(int16_t *ci, int16_t *cq, uint32_t n, uint8_t nid2,
                      lte_pss_cand_t *out);

#endif /* LTE_INTERNAL_H_ */
