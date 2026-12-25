/*
 * FunSDR — SDR radio API (ESP32-S3 Wi-Fi radio as raw I/Q transceiver).
 * Implementation: sdr_radio.c / sdr_rx.c / sdr_tx.c / sdr_tune.c (sdr_ prefix).
 * Ported from NoModem components/esp_sdr (AGPL-3.0) + ESPARGOS esp-sdr (GPL-3.0),
 * de-IDF'd onto ESP32fun register access and S3 ROM PHY functions.
 */
#pragma once

#include "funsdr.h"

/* ---- Build-time knobs (public: the boot banner and `config` command print
 * them, so every image self-reports its configuration — bench iteration
 * without guesswork) -------------------------------------------------------
 *   FUNSDR_SDR_LOGS            1 = fun_printf("[sdr] ...") diagnostics on.
 *   FUNSDR_SDR_UNVERIFIED_ROM  0 (default) = sdr_radio.c calls NONE of the
 *                              UNVERIFIED ROM PHY init entries; 1 = it may call
 *                              them via the best-effort wrappers. Umbrella for
 *                              the four bisection knobs below. Default 0: the
 *                              hardware-verified bring-up is phyinit (sdr_phy.c);
 *                              the legacy ROM-init path first-bench crashed (see
 *                              sdr_radio.c) and is opt-in for bisection only.
 *   FUNSDR_ROM_I2CMST_INIT     chip-i2c master config tables (rom_i2cmst_reg_init)
 *   FUNSDR_ROM_WAKEUP_INIT     PHY wake path (rom_phy_wakeup_init)
 *   FUNSDR_ROM_REG_INIT        PHY register tables (rom_phy_reg_init)
 *   FUNSDR_ROM_BBPLLCAL        BBPLL calibration (rom_phy_bbpll_cal)
 *                              each defaults to FUNSDR_SDR_UNVERIFIED_ROM;
 *                              set individually (1/0) to bisect which ROM
 *                              calls are safe/needed on real hardware.
 *   FUNSDR_SDR_RX_GAIN_FORCE   1 = sdr_set_rx_gain_index() may call the
 *                              UNVERIFIED rom_rx_gain_force; 0 (default) =
 *                              the setter reports FUNSDR_ENODEV. */
#ifndef FUNSDR_SDR_LOGS
#define FUNSDR_SDR_LOGS 0
#endif
#ifndef FUNSDR_SDR_UNVERIFIED_ROM
#define FUNSDR_SDR_UNVERIFIED_ROM 0
#endif
#ifndef FUNSDR_SDR_RX_GAIN_FORCE
#define FUNSDR_SDR_RX_GAIN_FORCE 0
#endif
#ifndef FUNSDR_ROM_I2CMST_INIT
#define FUNSDR_ROM_I2CMST_INIT FUNSDR_SDR_UNVERIFIED_ROM
#endif
#ifndef FUNSDR_ROM_WAKEUP_INIT
#define FUNSDR_ROM_WAKEUP_INIT FUNSDR_SDR_UNVERIFIED_ROM
#endif
#ifndef FUNSDR_ROM_REG_INIT
#define FUNSDR_ROM_REG_INIT FUNSDR_SDR_UNVERIFIED_ROM
#endif
#ifndef FUNSDR_ROM_BBPLLCAL
#define FUNSDR_ROM_BBPLLCAL FUNSDR_SDR_UNVERIFIED_ROM
#endif
/* FUNSDR_SKIP_TUNE 1 = sdr_init() stops after the analog bring-up
 * (radio_up): no PLL seed, no first tune. Bench-diagnostic mode — the
 * console comes up even when the tune path faults, so `probe`/`peek` can
 * inspect the radio live. 0 (default) = full init. */
#ifndef FUNSDR_SKIP_TUNE
#define FUNSDR_SKIP_TUNE 0
#endif
/* FUNSDR_RX_FE_TXON 1 = sdr_rx_front_end() clears the front end's force-TX
 * bit (0x60006000 bit 1) like NoModem's rx_front_end does. Bench finding:
 * with the radio only partially brought up (no full phy_enable), that RMW
 * faults — the FE block returns garbage on the bus (LoadProhibited, bench
 * round 2). Default 0 = skip: power-on state is already not-force-TX, so
 * the RX path needs no clear. Revisit once the PHY bring-up is complete. */
#ifndef FUNSDR_RX_FE_TXON
#define FUNSDR_RX_FE_TXON 0
#endif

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
 * by the bank (16380 words). LoRa TX now goes through the verified phy path
 * (sdr_phy_tx.h: 40 MS/s, Bank 1); this legacy path fires Bank 2
 * (0x3fcd0000), which collides with .text under esp32fun. */

/* Legacy TX session (gated behind sdr_ready, off by default; the LoRa path is
 * sdr_phy_tx_*()). Sequence: sdr_tx_prepare() -> write packed words into the
 * capture bank (SDR_BANK_ADDR, CPU-owned between prepare and fire) ->
 * sdr_tx_fire16(n) -> sdr_tx_finish(). sdr_tx_fire16 expects IQ10-packed
 * words (I bits 9:0, Q bits 19:10).
 * RESOLVED (zsdr measured, 10-dump-and-dac-engine.md): the DAC has no 16 MS/s
 * rate — trigger bit 15 = 80 MS/s, clear = 40 MS/s; bit 16 is inert on the
 * DAC side. sdr_tx_fire16() sets bit 16 but ran at 40 MS/s all along; the
 * name is a historical artifact. */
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

int sdr_probe_i2c(uint32_t block, uint32_t host, uint32_t reg, uint32_t *val);
/* Raw chip-i2c read (ROM_CHIP_I2C_READREG) for bench diagnosis: tests
 * whether an analog block responds on a given i2c host WITHOUT any tune
 * path involvement. Returns FUNSDR_OK with *val, or FUNSDR_EINVAL/
 * FUNSDR_ETIMEOUT if the ROM read faults... (it cannot be caught; a bad
 * block/host combination may hang or return garbage — that IS the data). */

typedef struct {
    uint32_t freq_mhz;
    int32_t  freq_corr_ppb;
    uint32_t captures;        /* successful snapshots since init */
    uint32_t tx_bursts;       /* completed TX bursts since init */
    uint32_t timeouts;        /* dump-engine timeouts */
    uint8_t  rx_ready;
} sdr_stats_t;

void sdr_get_stats(sdr_stats_t *out);