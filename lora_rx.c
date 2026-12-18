/* FunSDR - streaming experimental SF7 receiver: burst sync, CFO estimate,
 * symbol demodulation and packet assembly.
 *
 * Ported from LORA32 "INFO19" main/common/lora_rx.c (GPL-3.0-or-later;
 * FunSDR overall is AGPL-3.0-or-later). INFO19 header note, kept:
 *
 *   Streaming experimental SF7 receiver, validated against saved RF
 *   captures. Modem bandwidth differs from SX1280; this is not an interop
 *   claim.
 *
 * Changes vs INFO19 (de-IDF'ing and the FunSDR capture contract):
 *  - Input is planar int16 I/Q sampled at exactly Fs = BW, zero-IF (at the
 *    LO). INFO19 instead consumed 4 MS/s baseband "with remaining +500 kHz
 *    carrier" from its native mixer and performed a -500 kHz mix, decimate-
 *    by-2 and 5/8 linear interpolation in front of the detector. FunSDR's
 *    dump engine captures at the LO, so those stages are removed; the CFO
 *    estimator in the state-3 downchirp step absorbs the residual offset.
 *    The sync state machine, thresholds, timing constants (notably
 *    payload_start = sync2_start - delta + 416), symbol demod and codec
 *    coupling are byte-for-byte the INFO19 semantics.
 *  - esp_cpu cycle counters and the IRAM_ATTR annotations are dropped.
 *  - lora_decode() (public API) drives this core over one captured burst
 *    and returns the packet; the streaming entry points stay available for
 *    the polled glue (see lora_internal.h).
 */
#include "lora_modem.h"
#include "lora_internal.h"
#include <string.h>

#define N LORA_RX_FFT_N

static lora_iq_t rx_window[N] __attribute__((aligned(16)));
static struct {
    lora_iq_t ring[N];
    uint32_t end, next_fft, sync2_start, payload_start;
    unsigned state, hits, last, up_bin, symbol_count, expected, filled;
    int cfo;
    uint8_t symbols[LORA7_MAX_SYMBOLS], payload[255];
    lora7_header_t header;
    lora_rx_stats_t stats;
} rx;

static lora_packet_fn rx_user_emit;

/* One-shot capture context used by lora_decode(): the last packet emitted
 * during the burst is copied here (a burst contains one packet; if the
 * caller hands in a longer capture with several, the last wins). */
typedef struct {
    bool got;
    lora7_header_t header;
    uint8_t payload[255];
} lora_rx_capture_t;
static lora_rx_capture_t *rx_capture;

static void rx_deliver(const uint8_t *p, const lora7_header_t *h)
{
    /* No `h->length <= LORA_PAYLOAD_MAX` bound here: h->length is uint8_t,
     * so it can never exceed LORA_PAYLOAD_MAX (255) — the check is
     * tautological and -Wtype-limits rejects it. The memcpy below is safe
     * by construction (payload[] is exactly LORA_PAYLOAD_MAX bytes). */
    if (rx_capture) {
        memcpy(rx_capture->payload, p, h->length);
        rx_capture->header = *h;
        rx_capture->got = true;
    }
    if (rx_user_emit) rx_user_emit(p, h);
}

LORA_HOT static int signed_bin(unsigned b) { return (int)((b + 64u) & 127u) - 64; }
LORA_HOT static bool near_bin(unsigned a, unsigned b)
{
    int d = signed_bin(a - b);
    return d >= -1 && d <= 1;
}

LORA_HOT static unsigned detect(bool is_down, uint16_t *quality)
{
    /* Copy the last N samples out of the 128-deep sample ring, oldest
     * first, exactly as INFO19's detect() does. */
    unsigned first = rx.end & 127u;
    for (unsigned k = 0; k < N; k++) rx_window[k] = rx.ring[(first + k) & 127u];
    return modem_dsp_detect(rx_window, is_down ? 1 : 0, quality);
}

LORA_HOT static void search(void)
{
    rx.state = 0;
    rx.hits = 0;
    rx.symbol_count = 0;
    rx.expected = 0;
    rx.next_fft = rx.end + N;
}

LORA_HOT static void tick(void)
{
    uint16_t quality;
    unsigned bin = detect(rx.state == 3, &quality), start = rx.end - N;
    if (rx.state == 0) {
        unsigned normalized = (bin - start) & 127u;
        if (quality >= LORA_QUALITY_PREAMBLE) {
            if (rx.hits && near_bin(normalized, rx.last)) rx.hits++;
            else rx.hits = 1;
            rx.last = normalized;
        } else rx.hits = 0;
        rx.next_fft = rx.end + N;
        if (rx.hits >= 3) { rx.state = 1; rx.up_bin = bin; }
        return;
    }
    rx.next_fft = rx.end + N;
    if (rx.state == 1) {
        if (quality >= LORA_QUALITY_SYNC && near_bin(bin, rx.up_bin)) return;
        if (quality >= LORA_QUALITY_SYNC && near_bin(bin, (rx.up_bin + LORA_SYNC1_SHIFT) & 127u)) { rx.state = 2; return; }
        search();
        return;
    }
    if (rx.state == 2) {
        if (quality >= LORA_QUALITY_SYNC && near_bin(bin, (rx.up_bin + LORA_SYNC2_SHIFT) & 127u)) {
            rx.state = 3;
            rx.sync2_start = start;
            return;
        }
        search();
        return;
    }
    if (rx.state == 3) {
        if (quality < LORA_QUALITY_SYNC) { search(); return; }
        int best = 100000, delta = 0, cfo = 0;
        for (int d = -64; d < 64; d++) {
            int u = signed_bin(rx.up_bin - (unsigned)d);
            int v = signed_bin(bin + (unsigned)d);
            int difference = lora_abs_int(u - v), sum = lora_abs_int(u + v);
            if (difference > 1 || sum > 32) continue;
            int score = difference * 64 + sum;
            if (score < best) { best = score; delta = d; cfo = (u + v) / 2; }
        }
        if (best == 100000) { search(); return; }
        rx.stats.timing = (int16_t)delta;
        rx.stats.cfo = (int16_t)cfo;
        rx.stats.syncs++;
        rx.cfo = cfo;
        rx.payload_start = rx.sync2_start - (unsigned)delta + LORA_PAYLOAD_START_OFFSET;
        rx.next_fft = rx.payload_start + N;
        rx.state = 4;
        return;
    }
    if (rx.symbol_count >= LORA7_MAX_SYMBOLS) { search(); return; }
    rx.symbols[rx.symbol_count++] = (uint8_t)((bin - (unsigned)rx.cfo) & 127u);
    if (rx.symbol_count == 8) {
        bool valid = false;
        uint8_t adjusted[8];
        for (int correction = -1; correction <= 1 && !valid; correction++) {
            bool reduced = true;
            for (unsigned j = 0; j < 8; j++) {
                adjusted[j] = (uint8_t)((rx.symbols[j] - (unsigned)correction) & 127u);
                if ((adjusted[j] & 3u) != 1u) reduced = false;
            }
            if (reduced && lora7_header(adjusted, 8, &rx.header) && rx.header.crc) {
                memcpy(rx.symbols, adjusted, 8);
                rx.cfo += correction;
                rx.stats.cfo = (int16_t)rx.cfo;
                valid = true;
            }
        }
        if (!valid) { rx.stats.header_fail++; search(); return; }
        rx.stats.headers++;
        rx.expected = 8u + ((2u * rx.header.length + 4u + 6u) / 7u) * (4u + rx.header.cr);
    }
    if (rx.expected && rx.symbol_count == rx.expected) {
        if (lora7_decode(rx.symbols, rx.symbol_count, rx.payload, sizeof(rx.payload), &rx.header)) {
            rx.stats.packets++;
            rx_deliver(rx.payload, &rx.header);
        } else rx.stats.crc_fail++;
        rx.expected = 0;
        search();
    }
}

LORA_HOT static void sample(lora_iq_t v)
{
    rx.ring[rx.end & 127u] = v;
    rx.end++;
    rx.stats.samples++;
    if (rx.filled < N) rx.filled++;
    if (rx.filled == N && rx.end == rx.next_fft) tick();
}

void lora_rx_start(lora_packet_fn emit)
{
    modem_dsp_init();
    lora7_init();
    memset(&rx, 0, sizeof(rx));
    rx_user_emit = emit;
    rx.next_fft = N;
}

LORA_HOT void lora_rx_discontinuity(void)
{
    lora_packet_fn emit = rx_user_emit;
    lora_rx_stats_t stats = rx.stats;
    memset(&rx, 0, sizeof(rx));
    rx_user_emit = emit;
    rx.stats = stats;
    rx.stats.discontinuities++;
    rx.next_fft = N;
}

LORA_HOT void lora_rx_block(const lora_iq_t *input, unsigned count)
{
    rx.stats.input += count;
    for (unsigned k = 0; k < count; k++) sample(input[k]);
}

LORA_HOT void lora_rx_sample(int16_t i, int16_t q)
{
    lora_iq_t v = { i, q };
    sample(v);
}

lora_rx_stats_t lora_rx_stats(void)
{
    return rx.stats;
}

/* ------------------------------------------------------------------ */
/* Public one-shot decode (lora_modem.h)                               */
/* ------------------------------------------------------------------ */

int lora_decode(const lora_params_t *p, const int16_t *i, const int16_t *q,
                uint32_t n, uint8_t *payload, uint32_t *len,
                int16_t *rssi_db, int16_t *snr_db)
{
    if (!p || !i || !q || !payload || !len) return FUNSDR_EINVAL;
    if (p->sf != LORA_SF_DEFAULT) return FUNSDR_EINVAL;  /* demod is SF7-only */
    if (p->bw_khz == 0u) return FUNSDR_EINVAL;

    lora_rx_start(NULL);   /* fresh burst: reset sync state, keep it private */
    lora_rx_capture_t cap;
    memset(&cap, 0, sizeof(cap));
    rx_capture = &cap;
    for (uint32_t k = 0; k < n; k++) lora_rx_sample(i[k], q[k]);
    rx_capture = NULL;

    if (!cap.got) return FUNSDR_EEMPTY;

    memcpy(payload, cap.payload, cap.header.length);
    *len = cap.header.length;

    /* Optional quality estimates. quality is peak/total of the last FFT
     * power spectrum (ppm); SNR is derived from the peak-vs-remaining-bins
     * ratio for N=128 bins, RSSI is the peak-bin power in relative dB
     * (uncalibrated offset, chosen so a strong nearby burst reads around
     * -40..-20 dB). Both are heuristic estimates, not calibrated metering. */
    if (snr_db) {
        unsigned q = rx.stats.quality;
        if (q < 8u) q = 8u;
        if (q > 999u) q = 999u;
        /* peak bin carries signal+noise, the other 127 bins noise:
         * SNR ~= (rho*N - 1) / (1 - rho) with rho = q/1000. */
        int num = (int)(128u * q) - 1000;
        int den = 1000 - (int)q;
        int snr = num > 0 ? num / den : 0;
        int db = snr > 0 ? lora_db10((uint32_t)snr) : -30;
        if (db > 60) db = 60;
        if (db < -30) db = -30;
        *snr_db = (int16_t)db;
    }
    if (rssi_db) {
        uint32_t peak = modem_dsp_last_peak();
        int db = peak ? lora_db10(peak) - 90 : -120;
        if (db > 0) db = 0;
        if (db < -120) db = -120;
        *rssi_db = (int16_t)db;
    }
    return FUNSDR_OK;
}
