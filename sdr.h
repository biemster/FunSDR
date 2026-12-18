/*
 * FunSDR — SDR radio API (ESP32-S3 Wi-Fi radio as raw I/Q transceiver).
 * Implementation: sdr_radio.c / sdr_rx.c / sdr_tx.c / sdr_tune.c (sdr_ prefix).
 * Ported from NoModem components/esp_sdr (AGPL-3.0) + ESPARGOS esp-sdr (GPL-3.0),
 * de-IDF'd onto ESP32fun register access and S3 ROM PHY functions.
 */
#pragma once

#include "funsdr.h"

/* Supported tuning range. LoRa-style work lives on the 2.4 GHz band
 * (2400-2500 MHz covers Wi-Fi channels 1-13 + 14 region); LTE cell centers
 * for the downlink scanner span the low/mid bands the S3 front end reaches.
 * The exact reachable window depends on the LO divider plan (see sdr_tune.c). */
#define SDR_FREQ_MIN_MHZ 700u
#define SDR_FREQ_MAX_MHZ 2600u

/* Frequency-correction limits (crystal calibration, ppb). */
#define SDR_FREQ_CORR_MAX_PPB 200

int  sdr_init(void);
/* Power up the radio (pbus workmode, RX/TX power-down release, RX clock,
 * BBPLL calibration) and leave the receiver ready. Idempotent. */

int  sdr_deinit(void);
/* Return the radio to a quiet state (RX front ends off). Optional; the
 * application may also simply stop capturing. */

int  sdr_set_freq_mhz(uint32_t mhz);
/* Retune the LO. Returns FUNSDR_EBAND outside the supported window. */

uint32_t sdr_get_freq_mhz(void);

int  sdr_set_freq_corr_ppb(int32_t ppb);
int32_t sdr_get_freq_corr_ppb(void);

int  sdr_set_rx_gain_index(uint8_t index);
/* Force a receiver gain index (0 = auto/AGC). Implemented via rom_rx_gain_force
 * when available; returns FUNSDR_ENODEV if the ROM hook is not usable. */

/* ---- Capture (RX) -------------------------------------------------------- */

int  sdr_capture(int16_t *i, int16_t *q, uint32_t n);
/* One snapshot: hand the SRAM bank to the dump engine, record n samples of
 * baseband I/Q at the current LO, unpack to signed 16-bit I and Q.
 * n must be <= SDR_CAPTURE_MAX. Returns FUNSDR_ETIMEOUT if the engine
 * does not finish. The bank is outside all ESP32fun memory regions; the
 * caller's buffers receive the unpacked samples. */

uint32_t sdr_capture_gain(uint32_t n);
/* Gain index recorded with the last capture (for AGC reporting); valid
 * after a successful sdr_capture(). */

int  sdr_snapshot_bank(uint32_t n);
/* Snapshot capture that STOPS with the raw 32-bit words left in the capture
 * bank (no unpack). n <= SDR_CAPTURE_MAX. Use with sdr_bank_words() for
 * zero-copy rate conversion (the LTE resampler reads the bank directly,
 * avoiding a full-rate staging buffer). */

const uint32_t *sdr_bank_words(void);
/* Raw capture bank (SDR_BANK_ADDR). Valid content after sdr_capture() or
 * sdr_snapshot_bank() completed; the engine must not own it (it does not
 * after either returns). */

/* ---- Continuous (ring) capture -------------------------------------------
 * Full-burst LoRa-style reception: the dump engine wraps around a 16384-word
 * ring inside the capture bank (ESPARGOS circular mode) instead of stopping,
 * and the CPU pulls completed regions with sdr_ring_read(). LoRa streaming
 * runs the ring at 40 MS/s and decimates ÷32 to the 1.25 MHz critical rate
 * (rateconv). The ring holds SDR_RING_WORDS/rate seconds of history (409.6 us
 * at 40 MS/s): if the consumer stops reading for longer than that, samples
 * are lost silently (no sentinels in single-bank mode), and the caller must
 * resync the modem (lora_rx_discontinuity()) — main.c guards this by timing. */
#define SDR_RING_WORDS 16384u

int  sdr_ring_start(uint32_t rate_hz);
/* Start continuous capture at 16000000 or 40000000 Hz. Idempotent-ish:
 * restarting stops the previous ring. Returns FUNSDR_OK/FUNSDR_EINVAL/
 * FUNSDR_ENODEV. */

int  sdr_ring_read(int16_t *i, int16_t *q, uint32_t max, uint32_t *got);
/* Copy the newest available samples (never behind the write index) into
 * caller buffers, unpacked per the funsdr.h word layout. *got = samples
 * copied; FUNSDR_EEMPTY when nothing new arrived. */

int  sdr_ring_stop(void);
/* Stop the engine and hand the bank back to the CPU. */

/* ---- Transmit (TX) ------------------------------------------------------- */

int  sdr_tx(const int16_t *i, const int16_t *q, uint32_t n);
/* Play n I/Q samples out of the radio DAC at the current LO (40 MS/s), then
 * return the front end to RX. Blocking for the duration of the burst.
 * SAMPLE RANGE: IQ10 — |v| <= 512 (the DAC word packs the low 10 bits;
 * NoModem convention, callers pre-scale: Q15 -> IQ10 is v >> 6). n is capped
 * by the bank (16380 words). For the LoRa 16 MS/s path use the session
 * wrappers below with rateconv_lora_tx16()-packed bank words instead. */

/* TX session at 16 MS/s (the LoRa rate; NoModem's enum also lists it).
 * Sequence: sdr_tx_prepare() -> write packed words into the capture bank
 * (SDR_BANK_ADDR, CPU-owned between prepare and fire) -> sdr_tx_fire16(n)
 * -> sdr_tx_finish(). sdr_tx_fire16 expects IQ10-packed words (I bits 9:0,
 * Q bits 19:10) — rateconv_lora_tx16() produces exactly that.
 * TODO(hardware-validation): bit 16 on the DAC trigger mirror selecting
 * 16 MS/s is inferred from the RX-side layout; NoModem proves 80/40 only. */
int  sdr_tx_prepare(void);
int  sdr_tx_fire16(uint32_t words);
void sdr_tx_finish(void);

/* ---- PLL fast-lock (optional, off by default) ------------------------------
 * Caches the RFPLL cap codes + SDM word per frequency after a full tune and
 * restores them in ~300 us instead of the ~3 ms settle on retune (port of
 * NoModem's fast-lock). Big win for band scans (many retunes); the cached
 * values degrade if the crystal/temperature drifts a lot, so re-seed with
 * sdr_fastlock_reset() after big changes. Implementations in sdr_tune.c;
 * exposed publicly per the sdr-port final report (concern 3). */
void sdr_fastlock_enable(int on);
int  sdr_fastlock_is_on(void);
void sdr_fastlock_reset(void);

/* ---- Receive LPF ---------------------------------------------------------- */
#define SDR_LPF_AUTO (-1)  /* restore the power-on filter codes */
#define SDR_LPF_MAX  63
int sdr_set_rx_lpf(int code);
/* BBTOP analog capacitor codes (NoModem port): 0 = widest, larger =
 * narrower; hardware range roughly 13-69 MHz (LORA32 calibration), so this
 * trims folding noise but cannot isolate the LoRa band by itself. */

int  sdr_tx_tone(int enable, int32_t offset_hz, int atten_db);
/* Diagnostic: enable/disable the radio's internal TX tone generator at
 * offset_hz from the LO (used for bench alignment; see NoModem/esp-sdr). */

/* ---- Diagnostics --------------------------------------------------------- */

typedef struct {
    uint32_t freq_mhz;
    int32_t  freq_corr_ppb;
    uint32_t captures;        /* successful snapshots since init */
    uint32_t tx_bursts;       /* completed TX bursts since init */
    uint32_t timeouts;        /* dump-engine timeouts */
    uint8_t  rx_ready;
} sdr_stats_t;

void sdr_get_stats(sdr_stats_t *out);