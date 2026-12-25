/*
 * FunSDR — LoRa-style (CSS chirp) modem API.
 * Implementation: lora_codec.c, lora_rx.c, modem_dsp.c, modem_ring.c,
 * css_symbol.h, modem_fft.S, modem_vector.S + lora_glue in main.c.
 * Ported from LORA32 "INFO19" (GPL-3.0): main/common/ DSP and
 * main/targets/esp32s3/ kernels. De-IDF'd: no FreeRTOS, no esp_timer,
 * no UART driver — the modem is polled cooperatively.
 *
 * Experimental prototype semantics inherited from INFO19: custom framing,
 * SF7 / 1.25 MHz bandwidth, NOT Semtech-LoRa interoperable.
 */
#pragma once

#include "funsdr.h"

/* Default air parameters. SF7 as in INFO19; the critical rate is FunSDR's
 * own choice: bw_khz = 4000 (Fs = 4 MS/s, symbol 32 us, 4 MHz band) matches
 * the dump engine's 16 MS/s clock with an integer ÷4 boxcar on RX and a x4
 * interpolation on TX (rateconv.h, README "Rate conversion"). The DSP is
 * rate-independent (128 samples per chirp symbol at any Fs), so both
 * directions stay self-consistent at this rate. */
#define LORA_SF_DEFAULT        7
#define LORA_BW_KHZ_DEFAULT    4000   /* 4 MHz critical rate (Fs = 4 MS/s) */
#define LORA_PAYLOAD_MAX       255

typedef struct {
    uint8_t  sf;            /* spreading factor (INFO19: 7) */
    uint32_t bw_khz;        /* chirp bandwidth, kHz */
    uint16_t cr;            /* coding rate numerator (INFO19: 1) */
    uint16_t preamble_sym;  /* preamble length in symbols */
} lora_params_t;

/* Encode text into a chirp burst. Writes n_samples interleaved-free planar
 * I/Q (I then Q, each n_samples long) into out_i/out_q. Returns the number
 * of samples written, or negative FUNSDR_ERR*. Caller sizes buffers from
 * lora_tx_sample_count(). */
int  lora_encode(const lora_params_t *p, const uint8_t *payload, uint32_t len,
                 int16_t *out_i, int16_t *out_q, uint32_t max_samples,
                 uint32_t *n_samples);

/* Upper bound on samples lora_encode() can emit for a payload length. */
uint32_t lora_tx_sample_count(const lora_params_t *p, uint32_t len);

/* Samples in the largest clean TX prefix that fits one 40 MS/s bank burst
 * (preamble capped at 8 symbols + 2 sync + 2.25 downchirp = 1568). Interpolate
 * that many leading samples of lora_encode()'s output; a full frame needs
 * staged multi-bank fire (see sdr_phy_tx.h). */
uint32_t lora_tx_prefix_sample_count(const lora_params_t *p);

/* Demodulate one captured burst. i/q are the samples captured at the LO
 * (n samples, n <= SDR_CAPTURE_MAX). On success fills payload/len and
 * returns FUNSDR_OK with rssi/snr estimates in *rssi_db / *snr_db (may be
 * NULL). Returns FUNSDR_EEMPTY when no packet is present. */
int  lora_decode(const lora_params_t *p, const int16_t *i, const int16_t *q,
                 uint32_t n, uint8_t *payload, uint32_t *len,
                 int16_t *rssi_db, int16_t *snr_db);

/* Ring-buffer plumbing used by the poll-based receive path (ported from
 * LORA32 modem_ring, FreeRTOS-free). No malloc: the ring draws from a fixed
 * build-time pool — 1024 I/Q pairs = 4 KiB of DRAM by default. (This knob
 * lives here, with the API it configures; modem_ring.c is standalone and
 * sees no internal headers.) */
#ifndef LORA_RING_POOL_SAMPLES
#define LORA_RING_POOL_SAMPLES  1024u
#endif

typedef struct lora_ring lora_ring_t;
lora_ring_t *lora_ring_create(uint32_t sample_capacity);
void         lora_ring_destroy(lora_ring_t *r);
int          lora_ring_push(lora_ring_t *r, const int16_t *i, const int16_t *q,
                            uint32_t n);          /* 0 = ok, FUNSDR_EFULL if full */
uint32_t     lora_ring_available(const lora_ring_t *r);
int          lora_ring_pop(lora_ring_t *r, int16_t *i, int16_t *q, uint32_t want,
                           uint32_t *got);         /* FUNSDR_EEMPTY if none */