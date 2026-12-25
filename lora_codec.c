/* FunSDR - SF7 LoRa-style codec + chirp burst generation.
 *
 * Ported from LORA32 "INFO19" main/common/lora_codec.c (GPL-3.0-or-later;
 * FunSDR overall is AGPL-3.0-or-later). INFO19 credits:
 *
 *   SF7 LoRa coding port, following gr-lora_sdr algorithms
 *   (GPL-3.0-or-later). The reduced first interleaver block includes
 *   parity AND trailing zero.
 *
 * Keep attribution. The coding section (lora7_*) is a verbatim port; the
 * only change is that lora7_init() is idempotent C11 with no IDF headers.
 *
 * The TX section (lora_encode / lora_tx_sample_count) is the FunSDR
 * replacement for INFO19's lora_tx.h render path: instead of 40 MS/s
 * IQ10 DAC words with a +2.5 MHz carrier mix, it emits planar int16 I/Q at
 * the critical rate Fs = bw_khz * 1000 (one symbol = 2^SF = 128 samples),
 * carrier-free at the LO. One symbol is the base upchirp cyclically shifted
 * by `symbol` chips, exactly as INFO19's validated TX renders it
 * (lora_tx.h: index=(k+s*32)&4095 at 32x oversampling).
 *
 * Experimental prototype semantics inherited from INFO19: custom framing,
 * SF7 / 1.25 MHz bandwidth, NOT Semtech-LoRa interoperable. The CRC flag is
 * always set on TX (INFO19 receiver.c requires header.crc to accept a
 * packet), so one-byte payloads are not encodable (the codec CRC reads two
 * trailing bytes).
 */
#include "lora_modem.h"
#include "lora_internal.h"
#include <string.h>

/* ------------------------------------------------------------------ */
/* Coding (verbatim INFO19 port)                                       */
/* ------------------------------------------------------------------ */

static unsigned bit(unsigned x, unsigned k) { return (x >> k) & 1u; }
static uint8_t white_next(uint8_t x) { return (uint8_t)((x << 1) | ((x >> 7 ^ x >> 5 ^ x >> 4 ^ x >> 3) & 1)); }

/* Packet CRC: CRC16-CCITT (poly 0x1021, init 0, MSB first) over the first
 * n-2 payload bytes, then the last two bytes folded into the register.
 * This is INFO19's own framing CRC (not esp_rom_crc32_le, which INFO19 only
 * used for the UART transport of raw captures, not on the radio packet). */
static uint16_t payload_crc(const uint8_t *p, unsigned n)
{
    uint16_t crc = 0;
    for (unsigned j = 0; j + 2 < n; j++) {
        crc ^= (uint16_t)p[j] << 8;
        for (unsigned b = 0; b < 8; b++) crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return (uint16_t)(crc ^ p[n - 1] ^ ((uint16_t)p[n - 2] << 8));
}

static void header_nibbles(unsigned n, unsigned cr, bool crc, uint8_t h[5])
{
    unsigned a = n >> 4, b = n & 15, c = cr * 2 + crc;
    h[0] = (uint8_t)a; h[1] = (uint8_t)b; h[2] = (uint8_t)c;
    h[3] = (uint8_t)(bit(a, 3) ^ bit(a, 2) ^ bit(a, 1) ^ bit(a, 0));
    unsigned c3 = bit(a, 3) ^ bit(b, 3) ^ bit(b, 2) ^ bit(b, 1) ^ bit(c, 0);
    unsigned c2 = bit(a, 2) ^ bit(b, 3) ^ bit(b, 0) ^ bit(c, 3) ^ bit(c, 1);
    unsigned c1 = bit(a, 1) ^ bit(b, 2) ^ bit(b, 0) ^ bit(c, 2) ^ bit(c, 1) ^ bit(c, 0);
    unsigned c0 = bit(a, 0) ^ bit(b, 1) ^ bit(c, 3) ^ bit(c, 2) ^ bit(c, 1) ^ bit(c, 0);
    h[4] = (uint8_t)(c3 * 8 + c2 * 4 + c1 * 2 + c0);
}

static uint8_t hamming(unsigned n, unsigned cr)
{
    unsigned a = bit(n, 0), b = bit(n, 1), c = bit(n, 2), d = bit(n, 3);
    if (cr == 1) return (uint8_t)(a * 16 + b * 8 + c * 4 + d * 2 + (a ^ b ^ c ^ d));
    return (uint8_t)((a * 128 + b * 64 + c * 32 + d * 16 + (a ^ b ^ c) * 8 + (b ^ c ^ d) * 4 + (a ^ b ^ d) * 2 + (a ^ c ^ d)) >> (4 - cr));
}

static uint8_t decode_lut[4][256];
static bool decode_ready;

static uint8_t build_hamming_entry(unsigned cw, unsigned cr)
{
    unsigned best = 99, count = 0, value = 0;
    for (unsigned j = 0; j < 16; j++) {
        unsigned distance = (unsigned)__builtin_popcount(cw ^ hamming(j, cr));
        if (distance < best) { best = distance; count = 1; value = j; }
        else if (distance == best) count++;
    }
    if (count != 1 || best > (cr >= 3 ? 1u : 0u)) return 255;
    return (uint8_t)(value | (best << 4));
}

void lora7_init(void)
{
    if (decode_ready) return;
    memset(decode_lut, 255, sizeof(decode_lut));
    for (unsigned cr = 1; cr <= 4; cr++)
        for (unsigned cw = 0; cw < (1u << (4 + cr)); cw++)
            decode_lut[cr - 1][cw] = build_hamming_entry(cw, cr);
    decode_ready = true;
}

static bool unhamming(unsigned cw, unsigned cr, uint8_t *n, unsigned *corrected)
{
    if (!decode_ready) lora7_init();
    unsigned value = decode_lut[cr - 1][cw];
    if (value == 255) return false;
    *n = (uint8_t)(value & 15);
    *corrected += value >> 4;
    return true;
}

static uint8_t gray_out(unsigned x)
{
    unsigned b = x;
    for (unsigned k = 1; k < 7; k++) b ^= x >> k;
    return (uint8_t)((b + 1) & 127);
}

static unsigned gray_in(unsigned s)
{
    unsigned x = (s + 127) & 127;
    return x ^ (x >> 1);
}

static void encode_block(const uint8_t *n, unsigned rows, unsigned cr, bool first, uint8_t *out)
{
    uint8_t c[7];
    for (unsigned j = 0; j < rows; j++) c[j] = hamming(n[j], cr);
    for (unsigned i = 0; i < 4 + cr; i++) {
        unsigned s = 0, parity = 0;
        for (unsigned j = 0; j < rows; j++) {
            unsigned k = (i + rows * 2 - j - 1) % rows, b = bit(c[k], 3 + cr - i);
            s = s * 2 + b;
            parity ^= b;
        }
        if (first) s = (s * 2 + parity) * 2;
        out[i] = gray_out(s);
    }
}

static bool decode_block(const uint8_t *s, unsigned rows, unsigned cr, uint8_t *n, unsigned *corrected)
{
    unsigned mapped[8];
    for (unsigned i = 0; i < 4 + cr; i++) {
        if (s[i] > 127) return false;
        mapped[i] = gray_in(s[i]);
    }
    for (unsigned k = 0; k < rows; k++) {
        unsigned cw = 0;
        for (unsigned i = 0; i < 4 + cr; i++) {
            unsigned j = (i + 2 * rows - k - 1) % rows;
            cw = cw * 2 + bit(mapped[i], 6 - j);
        }
        if (!unhamming(cw, cr, n + k, corrected)) return false;
    }
    return true;
}

size_t lora7_encode(const uint8_t *p, size_t n, unsigned cr, bool crc, uint8_t *s, size_t capacity)
{
    if (!p || !s || !n || n > 255 || cr < 1 || cr > 4 || (crc && n < 2)) return 0;
    uint8_t nibs[5 + 510 + 4 + 6] = {0};
    header_nibbles(n, cr, crc, nibs);
    unsigned used = 5;
    uint8_t white = 255;
    for (unsigned j = 0; j < n; j++) {
        uint8_t x = (uint8_t)(p[j] ^ white);
        white = white_next(white);
        nibs[used++] = (uint8_t)(x & 15);
        nibs[used++] = (uint8_t)(x >> 4);
    }
    if (crc) {
        unsigned check = payload_crc(p, (unsigned)n);
        for (unsigned j = 0; j < 4; j++) nibs[used++] = (uint8_t)((check >> (j * 4)) & 15);
    }
    unsigned blocks = (used - 5 + 6) / 7, count = 8 + blocks * (4 + cr);
    if (count > capacity) return 0;
    encode_block(nibs, 5, 4, true, s);
    for (unsigned j = 0; j < blocks; j++) encode_block(nibs + 5 + j * 7, 7, cr, false, s + 8 + j * (4 + cr));
    return count;
}

bool lora7_header(const uint8_t *s, size_t count, lora7_header_t *h)
{
    if (!s || !h || count < 8) return false;
    uint8_t n[5], expected[5];
    unsigned corrected = 0;
    if (!decode_block(s, 5, 4, n, &corrected)) return false;
    unsigned length = (unsigned)n[0] * 16 + n[1], cr = n[2] >> 1;
    bool crc = (n[2] & 1) != 0;
    if (!length || cr < 1 || cr > 4 || (crc && length < 2)) return false;
    header_nibbles(length, cr, crc, expected);
    if (memcmp(n, expected, 5)) return false;
    h->length = (uint8_t)length;
    h->cr = (uint8_t)cr;
    h->crc = crc;
    h->corrected = corrected;
    return true;
}

bool lora7_decode(const uint8_t *s, size_t count, uint8_t *out, size_t capacity, lora7_header_t *h)
{
    lora7_header_t header;
    if (!out || !lora7_header(s, count, &header) || capacity < header.length) return false;
    unsigned need = header.length * 2 + (header.crc ? 4u : 0u), blocks = (need + 6) / 7;
    if (count != 8 + blocks * (4 + header.cr)) return false;
    uint8_t n[510 + 4 + 6];
    for (unsigned j = 0; j < blocks; j++)
        if (!decode_block(s + 8 + j * (4 + header.cr), 7, header.cr, n + j * 7, &header.corrected)) return false;
    uint8_t white = 255;
    for (unsigned j = 0; j < header.length; j++) {
        out[j] = (uint8_t)((n[j * 2] + n[j * 2 + 1] * 16) ^ white);
        white = white_next(white);
    }
    if (header.crc) {
        unsigned check = 0;
        for (unsigned j = 0; j < 4; j++) check |= (unsigned)n[header.length * 2 + j] << (4 * j);
        if (check != payload_crc(out, header.length)) return false;
    }
    if (h) *h = header;
    return true;
}

/* ------------------------------------------------------------------ */
/* TX burst generation (FunSDR replacement for lora_tx.h rendering)    */
/* ------------------------------------------------------------------ */

/* Effective preamble length after applying lora_params_t rules: 0 selects
 * the INFO19 default (8), otherwise clamped to [4, 32]. Both the encoder
 * and lora_tx_sample_count() must agree, so this is shared. */
static unsigned tx_preamble(const lora_params_t *p)
{
    unsigned pre = p->preamble_sym;
    if (pre == 0u) pre = LORA_TX_PRE_DEFAULT;
    if (pre < LORA_TX_PRE_MIN) pre = LORA_TX_PRE_MIN;
    if (pre > LORA_TX_PRE_MAX) pre = LORA_TX_PRE_MAX;
    return pre;
}

/* Coded symbol count: 8 header symbols plus blocks * (4+cr) payload
 * symbols, blocks = (2*len + 4 CRC + 6)/7. This is exactly the count
 * lora7_encode() returns (header included). */
static unsigned tx_symbol_count(unsigned len, unsigned cr)
{
    unsigned blocks = (2u * len + 4u + 6u) / 7u;
    return 8u + blocks * (4u + cr);
}

uint32_t lora_tx_sample_count(const lora_params_t *p, uint32_t len)
{
    if (!p) return 0;
    if (p->sf != LORA_SF_DEFAULT) return 0;
    if (p->cr < 1u || p->cr > 4u) return 0;
    if (len > LORA_PAYLOAD_MAX) len = LORA_PAYLOAD_MAX;
    unsigned pre = tx_preamble(p);
    /* Full symbols: preamble + 2 sync words + the coded packet (header
     * included, as returned by lora7_encode). Each spans 2^SF samples at
     * Fs = BW; the 2.25 downchirps add the extra quarter. */
    uint32_t full = (uint32_t)pre + 2u + tx_symbol_count(len, p->cr);
    return full * (1u << p->sf) + LORA_DOWNCHIRP_SAMPLES;
}

/* Largest clean TX prefix that fits one 40 MS/s bank burst: 1638 baseband
 * samples (16380 words at x10). Sync (2 symbols) + 2.25 downchirps take
 * 5.25 symbols, so the preamble is capped at LORA_TX_PREFIX_MAX_PRE (8) —
 * at the default the prefix is 1568 samples = 15680 words. A full INFO19
 * frame needs at least 26.25 symbols (pre 4 + sync 2 + header 8 + two
 * 5-symbol blocks + downchirp) = 3360 samples and can never fit a single
 * pass; full-packet TX needs staged multi-bank fire (TODO(hardware-
 * validation), sdr_phy_tx.h). The caller interpolates this many leading
 * samples of lora_encode()'s output — a frame starts with its preamble, so
 * truncation is structurally clean (the FIR taper ends the burst). */
uint32_t lora_tx_prefix_sample_count(const lora_params_t *p)
{
    if (!p) return 0;
    if (p->sf != LORA_SF_DEFAULT) return 0;  /* SF7-only codec */
    unsigned pre = tx_preamble(p);
    if (pre > LORA_TX_PREFIX_MAX_PRE) pre = LORA_TX_PREFIX_MAX_PRE;
    return ((uint32_t)pre + 2u) * (1u << p->sf) + LORA_DOWNCHIRP_SAMPLES;
}

int lora_encode(const lora_params_t *p, const uint8_t *payload, uint32_t len,
                int16_t *out_i, int16_t *out_q, uint32_t max_samples, uint32_t *n_samples)
{
    if (!p || !payload || !out_i || !out_q || !n_samples) return FUNSDR_EINVAL;
    *n_samples = 0;
    if (p->sf != LORA_SF_DEFAULT) return FUNSDR_EINVAL;  /* INFO19 codec is SF7-only */
    if (p->bw_khz == 0u) return FUNSDR_EINVAL;
    if (p->cr < 1u || p->cr > 4u) return FUNSDR_EINVAL;
    /* CRC is always transmitted (INFO19 receiver.c requires header.crc),
     * and the codec CRC consumes two bytes: len must be 2..255. */
    if (len < 2u || len > LORA_PAYLOAD_MAX) return FUNSDR_EINVAL;

    uint8_t symbols[LORA7_MAX_SYMBOLS];
    size_t count = lora7_encode(payload, (size_t)len, p->cr, true, symbols, sizeof(symbols));
    if (count == 0) return FUNSDR_EINVAL;

    uint32_t need = lora_tx_sample_count(p, len);
    if (max_samples < need) {
        *n_samples = need;   /* report the required size to the caller */
        return FUNSDR_EFULL;
    }

    modem_dsp_init();   /* tables are shared with the RX detector */
    const lora_iq_t *up = modem_dsp_up_chirp();
    const uint32_t span = 1u << p->sf;   /* 128 samples per symbol at Fs = BW */
    uint32_t w = 0;
    unsigned pre = tx_preamble(p);
    const unsigned sync_shifts[2] = { LORA_SYNC1_SHIFT, LORA_SYNC2_SHIFT };

    /* Emit one symbol: base upchirp cyclically shifted by s chips,
     * scaled from Q15 to LORA_TX_AMPLITUDE. */
#define LORA_TX_EMIT(symb) do { \
        for (uint32_t k = 0; k < span; k++) { \
            const lora_iq_t *z = &up[(k + (uint32_t)(symb)) & (span - 1u)]; \
            out_i[w] = (int16_t)((z->i * LORA_TX_AMPLITUDE) >> 15); \
            out_q[w] = (int16_t)((z->q * LORA_TX_AMPLITUDE) >> 15); \
            w++; \
        } \
    } while (0)

    for (unsigned a = 0; a < pre; a++) LORA_TX_EMIT(0u);          /* preamble */
    for (unsigned a = 0; a < 2u; a++) LORA_TX_EMIT(sync_shifts[a]); /* sync words */
    for (uint32_t k = 0; k < LORA_DOWNCHIRP_SAMPLES; k++) {       /* 2.25 downchirps */
        const lora_iq_t *z = &up[k & (span - 1u)];
        out_i[w] = (int16_t)((z->i * LORA_TX_AMPLITUDE) >> 15);
        out_q[w] = (int16_t)((-(int32_t)z->q * LORA_TX_AMPLITUDE) >> 15);
        w++;
    }
    for (size_t j = 0; j < count; j++) LORA_TX_EMIT(symbols[j]);  /* header + payload */

#undef LORA_TX_EMIT
    *n_samples = w;
    return FUNSDR_OK;
}
