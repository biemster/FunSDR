/*
 * FunSDR — rate conversion between the dump-engine capture rates and the
 * air-interface DSP rates. Integration layer (FunSDR-specific, not a port).
 *
 * FunSDR LoRa air interface: 4 MHz band (bw_khz = 4000), SF7, symbol time
 * 32 us = 128 samples at the 4 MS/s critical rate. Both directions ride the
 * dump engine's 16 MS/s clock (the rate INFO19's hardware-validated modem
 * ring ran at), with integer conversion factors:
 *
 *   LoRa RX:  ring @16 MS/s -> ÷4 boxcar -> 4 MS/s -> lora_rx_block()
 *             (the ÷4 boxcar is INFO19 modem_decoder_native's own decimator;
 *             its 8-phase NCO mix is omitted — FunSDR tunes zero-IF via
 *             sdr_tune()/fast-lock instead).
 *   LoRa TX:  lora_encode @4 MS/s -> x10 zero-stuff + 64-tap FIR -> packed
 *             IQ10 DAC words @40 MS/s -> sdr_phy_tx_fire() Bank-1 burst.
 *             The DAC has no 16 MS/s rate (zsdr measured: bit 15 = 80 MS/s,
 *             clear = 40 MS/s), so a full 16380-word burst is 409.5 us =
 *             12.8 chirp symbols — less than any full INFO19 frame (>= 26.25
 *             symbols). One pass emits the preamble+sync+downchirp prefix
 *             (lora_tx_prefix_sample_count()); full packets need staged
 *             multi-bank fire (TODO(hardware-validation), sdr_phy_tx.h).
 *   LTE:      snapshot @16 MS/s (16000 words = 1.0 ms) -> rational x3/25
 *             resampler -> 1.92 MS/s (lte_internal.h's exact-integer grid:
 *             128-sample OFDM symbols, 9-sample CP) -> lte_pss/lte_sss.
 *             Reads raw dump words straight from the capture bank, so no
 *             full-rate staging buffer is needed.
 *
 * Coefficients: tools/gen_taps.py (Q14 windowed sincs). Anti-alias notes in
 * the generated headers and README "Rate conversion".
 */
#pragma once

#include "funsdr.h"

/* LTE resampler: convert n raw 32-bit dump words (I/Q packed per funsdr.h:
 * bits 9:0 I, 19:10 Q, 16 MS/s) into out_max samples at 1.92 MS/s.
 * Output count = n*3/25 (floor). Returns the number of samples written. */
uint32_t rateconv_lte_resample_words(const uint32_t *words, uint32_t n,
                                     int16_t *out_i, int16_t *out_q,
                                     uint32_t out_max);

/* LoRa RX decimator: ÷4 boxcar from 16 MS/s planar int16 I/Q to 4 MS/s.
 * Writes interleaved (i,q) pairs into out_iq (the memory layout of
 * lora_iq_t, for lora_rx_block); out_max counts pairs. Returns the number
 * of output samples written. */
uint32_t rateconv_lora_decimate4(const int16_t *in_i, const int16_t *in_q,
                                 uint32_t n, int16_t *out_iq,
                                 uint32_t out_max);

/* LoRa TX interpolator: x10 from 4 MS/s planar int16 Q15 content to 40 MS/s
 * packed DAC words (I bits 9:0, Q bits 19:10 — the sdr_tx word contract;
 * samples are scaled Q15->IQ10 by >>6 here). Zero-stuff + 64-tap FIR
 * (cutoff 2.1 MHz at 40 MS/s). out_words receives up to out_max words
 * (>= 10*n expected); returns the number of words written. */
uint32_t rateconv_lora_tx40(const int16_t *in_i, const int16_t *in_q,
                            uint32_t n, uint32_t *out_words,
                            uint32_t out_max);