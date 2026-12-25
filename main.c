/*
 * FunSDR — application: console shell + mode dispatch.
 *
 * ESP32-S3 firmware, no ESP-IDF, ESP32fun SDK. The S3 Wi-Fi radio is used
 * as an SDR (raw I/Q) to send/receive LoRa-style chirp packets (ported from
 * LORA32 INFO19, GPL-3.0) and to scan LTE downlink cells (ported from
 * NoModem cell_scan, AGPL-3.0). See README.md and PLAN.md.
 *
 * Cooperative single-threaded design: no FreeRTOS. The console polls
 * fun_getchar(); radio work happens in the commands below.
 */

#include "esp32fun.h"

#if FUN_CONSOLE_USB
/* USB-Serial-JTAG console: esp32fun's fun_putchar buffers until a '\n'
 * (flush point), so per-character echo and the prompt would otherwise only
 * appear batched at the next newline. fun_usb_flush is a ROM entry point
 * (ESP32fun profiles.json rom_symbols; esp32fun.c already links it). */
extern void fun_usb_flush(void);
#define CONSOLE_FLUSH() fun_usb_flush()
#else
#define CONSOLE_FLUSH() ((void)0)
#endif

#include "funsdr.h"
#include "sdr.h"
#include "sdr_phy.h"
#include "sdr_phy_tx.h"
#include "rateconv.h"
#include "lora_modem.h"
#include "lora_internal.h" /* streaming RX API: lora_rx_start/block/... */
#include "lte_scan.h"

/* LoRa RX streaming chain constants (README "Rate conversion"):
 * ring @16 MS/s -> ÷4 boxcar -> 4 MS/s decoder. Ring period = 16384/16 MHz
 * = 1.024 ms; if no data arrives for longer, the engine overwrote samples
 * and the modem must resync (lora_rx_discontinuity). */
#define LORA_RING_RATE_HZ   16000000u
#define LORA_RING_STAGE     2048u   /* samples per sdr_ring_read() */
#define LORA_DECIM_OUT      (LORA_RING_STAGE / 4)
#define LORA_RING_PERIOD_CYCLES() (fun_cpu_mhz() * 1024u) /* ~1.024 ms */

/* ---- Freestanding helpers -------------------------------------------------
 * ESP32fun links -nostdlib -nostartfiles: there is NO libc (the first real
 * build's link failure listed strtoul/strtol/strcpy/strcmp/strlen/strstr —
 * all replaced here). No allocation, no locale, base-10 parsing only; the
 * console is the only thing this firmware parses. */
static uint32_t fu_strlen(const char *s)
{
    uint32_t n = 0;
    while (s[n]) n++;
    return n;
}

static int fu_strcmp(const char *a, const char *b)
{
    while (*a && *a == *b) { a++; b++; }
    return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

static char *fu_strstr(const char *haystack, const char *needle)
{
    if (!*needle) return (char *)haystack;
    for (; *haystack; haystack++) {
        const char *h = haystack, *n = needle;
        while (*n && *h == *n) { h++; n++; }
        if (!*n) return (char *)haystack;
    }
    return NULL;
}

static void fu_strcpy(char *dst, const char *src)
{
    while ((*dst = *src) != '\0') { dst++; src++; }
}

/* Base-10 or 0x-prefixed base-16 parse, saturating on overflow; returns 1
 * when at least one digit was consumed. (Bench finding: the first version
 * only accepted decimal — "0x40006000" parsed the leading '0', stopped at
 * 'x' and reported success with value 0, so `peek 0x...` dereferenced NULL.)
 * fu_parse_i32 adds an optional leading sign. */
static int fu_parse_u32(const char *s, uint32_t *out)
{
    const char *p = s;
    uint32_t v = 0;
    unsigned base = 10u;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) { base = 16u; p += 2; }
    {
        char c = *p;
        int ok = (c >= '0' && c <= '9') ||
                 (base == 16u && ((c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')));
        if (!ok) return 0;
    }
    for (; *p; p++) {
        char c = *p;
        unsigned d;
        if (c >= '0' && c <= '9') d = (unsigned)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (unsigned)(c - 'a') + 10u;
        else if (c >= 'A' && c <= 'F') d = (unsigned)(c - 'A') + 10u;
        else break;
        if (d >= base) break;
        if (v > (0xFFFFFFFFu - d) / base) v = 0xFFFFFFFFu; /* saturate */
        else v = v * base + d;
    }
    *out = v;
    return 1;
}

static int fu_parse_i32(const char *s, int32_t *out)
{
    const char *p = s;
    int neg = 0;
    uint32_t v = 0;
    if (*p == '-') { neg = 1; p++; }
    else if (*p == '+') { p++; }
    if (!fu_parse_u32(p, &v)) return 0;
    *out = neg ? -(int32_t)v : (int32_t)v;
    return 1;
}

/* ---- Tunable memory layout ----------------------------------------------
 * ESP32fun's esp32s3 profile gives 20 KB of DRAM (.data+.bss). One shared
 * sample pool serves every mode (LoRa TX, LoRa RX, LTE scan are mutually
 * exclusive commands), sized here to fit alongside the small radio/modem
 * state. Raise FUNSDR_POOL_SAMPLES only if you also raise ESP32fun's
 * dram_length for esp32s3 (see README "Memory budget"). */
#ifndef FUNSDR_POOL_SAMPLES
#define FUNSDR_POOL_SAMPLES 4096
#endif

static int16_t pool_i[FUNSDR_POOL_SAMPLES];
static int16_t pool_q[FUNSDR_POOL_SAMPLES];

/* LoRa RX streaming buffers: ring-read staging + ÷4 decimated output
 * (interleaved (i,q), the layout of lora_iq_t for lora_rx_block). */
static int16_t stage_i[LORA_RING_STAGE];
static int16_t stage_q[LORA_RING_STAGE];
static int16_t rx_iq[2 * LORA_DECIM_OUT];

/* LoRa packet callback for the streaming decoder (lora_rx_start). */
static void lora_packet_cb(const uint8_t *payload, const lora7_header_t *h)
{
    fun_printf("RX %u bytes", (unsigned)h->length);
    for (uint32_t k = 0; k < (uint32_t)h->length &&
         k < (uint32_t)LORA_PAYLOAD_MAX; k++)
        fun_putchar(payload[k]);
    fun_printf("\n");
}

/* ---- Console line discipline -------------------------------------------- */

#define CMD_MAX 160
static char cmd_line[CMD_MAX];
static uint32_t cmd_len;

static void shell_print_banner(void)
{
    fun_printf("\n--- FunSDR: LoRa + LTE on the S3 Wi-Fi radio (no IDF) ---\n");
    fun_printf("type 'help' for commands\n");
}

static void shell_prompt(void)
{
    fun_printf("fun> ");
    CONSOLE_FLUSH();
}

/* Self-reporting build configuration: bench iteration without guesswork —
 * every boot prints exactly which ROM-init wrappers (and other knobs) are
 * compiled in. A stale image can no longer masquerade as a new config. */
static void print_config(void)
{
    fun_printf("cfg: rom-init i2cmst=%d wakeup=%d reginit=%d bbpllcal=%d | "
               "logs=%d gainforce=%d skiptune=%d fe=%d | pool=%d lte-cap=%d bank=%08x\n",
               (int)FUNSDR_ROM_I2CMST_INIT, (int)FUNSDR_ROM_WAKEUP_INIT,
               (int)FUNSDR_ROM_REG_INIT, (int)FUNSDR_ROM_BBPLLCAL,
               (int)FUNSDR_SDR_LOGS, (int)FUNSDR_SDR_RX_GAIN_FORCE,
               (int)FUNSDR_SKIP_TUNE, (int)FUNSDR_RX_FE_TXON,
               (int)FUNSDR_POOL_SAMPLES, (int)LTE_SCAN_CAP_SAMPLES,
               (unsigned)SDR_BANK_ADDR);
}

static void shell_print_help(void)
{
    fun_printf(
        "config                show this build's compiled-in configuration\n"
        "probe <blk> <reg> [h] raw chip-i2c read (bench diagnostic)\n"
        "probeall              chip-i2c survey of the RF PLL/LO blocks\n"
        "peek <addr> <len>     hex-dump memory (ROM/RAM) for disassembly\n"
        "phyparam              register zero PHY-param table (experiment)\n"
        "phywakeup             run ROM PHY wakeup method (experiment)\n"
        "phyreginit            run ROM PHY register-init method (experiment)\n"
        "phybbpll [0|1]        run ROM BBPLL calibration (experiment)\n"
        "phyinit [mhz]         hardware-verified PHY bring-up (default 2412)\n"
        "capture [n] [gain]    Bank-1 snapshot + IQ stats (needs phyinit)\n"
        "ringtest              step-wise ring-start crash isolation (debug)\n"
        "snaptest [n]          step-wise snapshot capture, NoModem sequence\n"
        "modemreset            pulse modem reset (IDF power-domain step)\n"
        "freq <mhz>            set LO frequency (700..2600)\n"
        "xtal <ppb>            crystal correction, ppb (-200..200)\n"
        "lpf <code|-1>         RX analog LPF code (0 widest..63 narrowest)\n"
        "fastlock [0|1]        PLL fast-lock (faster retunes; see sdr.h)\n"
        "lora info             show PHY parameters\n"
        "lora tx <text>        encode + transmit one LoRa-style burst\n"
        "lora rx [n]           capture n samples (default pool), decode\n"
        "lora monitor          continuous decode until 'q'\n"
        "lte scan <m1> [m2] [step_khz]   scan LTE downlink (PSS/SSS)\n"
        "lte cells             list last scan results\n"
        "sdr stats             radio counters\n"
        "reboot                reset the chip\n");
}

/* ---- Tokenizing helpers -------------------------------------------------- */

static uint32_t parse_u32(const char *s, uint32_t *out)
{
    return fu_parse_u32(s, out);
}

static int32_t parse_i32(const char *s, int32_t *out)
{
    return fu_parse_i32(s, out);
}

/* Split a COPY of the line on whitespace; returns argc, argv points into
 * work[] (NUL-separated). cmd_line itself stays raw so commands that need
 * the untouched tail (lora tx) can still find it. */
static char work[CMD_MAX];

static int split_argv(char **argv, int max, const char *src)
{
    int argc = 0;
    fu_strcpy(work, src);
    char *p = work;
    while (*p && argc < max) {
        while (*p == ' ') *p++ = 0;
        if (!*p) break;
        argv[argc++] = p;
        while (*p && *p != ' ') p++;
    }
    return argc;
}

/* Locate the text argument of "lora tx ...": the first "tx" token in the
 * raw line, everything after its trailing spaces. Returns NULL if absent. */
static const char *lora_tx_text(const char *line)
{
    const char *p = line;
    while ((p = fu_strstr(p, "tx")) != NULL) {
        int left_ok = (p == line || p[-1] == ' ');
        char after = p[2];
        int right_ok = (after == 0 || after == ' ');
        if (left_ok && right_ok) {
            p += 2;
            while (*p == ' ') p++;
            return (*p == 0) ? NULL : p;
        }
        p += 2;
    }
    return NULL;
}

/* ---- Commands ------------------------------------------------------------ */

static lora_params_t lora_params = {
    .sf = LORA_SF_DEFAULT,
    .bw_khz = LORA_BW_KHZ_DEFAULT,
    .cr = 1,
    .preamble_sym = 8,
};

static void cmd_freq(char **argv, int argc)
{
    uint32_t mhz;
    if (argc < 2 || !parse_u32(argv[1], &mhz)) {
        fun_printf("usage: freq <mhz>\n");
        return;
    }
    int r = sdr_set_freq_mhz(mhz);
    if (r == FUNSDR_OK) fun_printf("LO set to %u MHz\n", (unsigned)mhz);
    else fun_printf("freq: error %d\n", r);
}

static void cmd_xtal(char **argv, int argc)
{
    int32_t ppb;
    if (argc < 2 || !parse_i32(argv[1], &ppb)) {
        fun_printf("usage: xtal <ppb>\n");
        return;
    }
    int r = sdr_set_freq_corr_ppb(ppb);
    if (r == FUNSDR_OK) fun_printf("crystal correction set to %d ppb\n", (int)ppb);
    else fun_printf("xtal: error %d\n", r);
}

static void cmd_lora(char **argv, int argc)
{
    if (argc < 2) {
        fun_printf("usage: lora info|tx|rx|monitor\n");
        return;
    }
    if (argv[1][0] == 'i' && argv[1][1] == 0) {
        fun_printf("INFO19-style PHY: SF%u BW%u kHz CR%u preamble%u sym\n",
                   (unsigned)lora_params.sf, (unsigned)lora_params.bw_khz,
                   (unsigned)lora_params.cr, (unsigned)lora_params.preamble_sym);
        if (sdr_phy_up()) {
            fun_printf("LO: %u MHz (phy, %s — experimental, not Semtech-interoperable)\n",
                       (unsigned)sdr_phy_freq(),
                       sdr_phy_locked() ? "locked" : "UNLOCKED");
        } else {
            fun_printf("LO: %u MHz (legacy path — experimental, not Semtech-interoperable)\n",
                       (unsigned)sdr_get_freq_mhz());
        }
        return;
    }
    if (argv[1][0] == 't' && argv[1][1] == 'x' && argv[1][2] == 0) {
        if (argc < 3) {
            fun_printf("usage: lora tx <text>\n");
            return;
        }
        /* Payload = everything after the "tx" token (inner spaces kept). */
        const char *p = lora_tx_text(cmd_line);
        if (!p) {
            fun_printf("lora tx: cannot locate text\n");
            return;
        }
        uint32_t len = (uint32_t)fu_strlen(p);
        if (len == 0 || len > LORA_PAYLOAD_MAX) {
            fun_printf("payload must be 1..%u bytes\n", (unsigned)LORA_PAYLOAD_MAX);
            return;
        }
        /* The DAC has no 16 MS/s rate (zsdr measured: trigger bit 15 = 80
         * MS/s, clear = 40 MS/s), so one 16380-word Bank-1 burst is 409.5 us
         * = 12.8 chirp symbols — less than any full INFO19 frame (>= 26.25
         * symbols = 3360 baseband samples = 33600 words at x10). One pass
         * emits the largest clean prefix that fits (preamble + sync +
         * downchirp); full-packet TX needs staged multi-bank fire
         * (TODO(hardware-validation), sdr_phy_tx.h). */
        uint32_t need = lora_tx_sample_count(&lora_params, len);
        if (need == 0 || need > FUNSDR_POOL_SAMPLES) {
            fun_printf("payload too long to encode (frame %u samples > pool %u); send shorter text\n",
                       (unsigned)need, (unsigned)FUNSDR_POOL_SAMPLES);
            return;
        }
        uint32_t n = 0;
        int r = lora_encode(&lora_params, (const uint8_t *)p, len,
                            pool_i, pool_q, FUNSDR_POOL_SAMPLES, &n);
        if (r != FUNSDR_OK) {
            fun_printf("lora encode: error %d\n", r);
            return;
        }
        uint32_t pre_n = lora_tx_prefix_sample_count(&lora_params);
        if (pre_n == 0 || pre_n > n) {
            fun_printf("lora tx: prefix logic error (%u > %u)\n",
                       (unsigned)pre_n, (unsigned)n);
            return;
        }
        /* x10 interpolate the prefix into Bank 1 as IQ10-packed DAC words.
         * Pack while the CPU owns the bank (the engine cannot see bank
         * writes made while it owns it), then one 40 MS/s pass (rateconv.h,
         * sdr_phy_tx.h). */
        volatile uint32_t *bank =
            (volatile uint32_t *)(uintptr_t)SDR_PHY_BANK;
        uint32_t nw = rateconv_lora_tx40(pool_i, pool_q, pre_n,
                                         (uint32_t *)bank,
                                         SDR_PHY_TX_MAX_WORDS);
        if (nw == 0) {
            fun_printf("lora tx: interpolation produced no words\n");
            return;
        }
        r = sdr_phy_tx_prepare();
        if (r != FUNSDR_OK) {
            fun_printf("tx prepare: error %d (%s)\n", r,
                       r == FUNSDR_ENODEV
                           ? "run 'phyinit <mhz>' first; RFPLL must be locked"
                           : "TX session already open");
            return;
        }
        r = sdr_phy_tx_fire(nw);
        sdr_phy_tx_finish();
        if (r != FUNSDR_OK) {
            fun_printf("tx fire: error %d\n", r);
            return;
        }
        fun_printf("TX %u bytes @ %u MHz: full frame %u samples = %u words @40 MS/s "
                   "exceeds the %u-word burst; emitted prefix %u samples -> %u words "
                   "(%u us): preamble+sync+downchirp\n",
                   (unsigned)len, (unsigned)sdr_phy_freq(),
                   (unsigned)need, (unsigned)(need * 10u), /* x10 interp */
                   (unsigned)SDR_PHY_TX_MAX_WORDS,
                   (unsigned)pre_n, (unsigned)nw, (unsigned)(nw / 40u));
        fun_printf("note: full-packet TX needs staged multi-bank fire (architecture.md §12b)\n");
        return;
    }
    if ((argv[1][0] == 'r' && argv[1][1] == 'x' && argv[1][2] == 0) ||
        !fu_strcmp(argv[1], "monitor")) {
        /* Streaming RX: continuous 16 MS/s ring -> ÷4 boxcar -> the
         * persistent lora_rx state machine (packets arrive via callback).
         * "lora rx" runs ~3 s and reports; "lora monitor" runs until 'q'. */
        int monitor = (argv[1][0] == 'm');
        uint32_t budget_ms = monitor ? 0u : 3000u;

        int r = sdr_ring_start(LORA_RING_RATE_HZ);
        if (r != FUNSDR_OK) {
            fun_printf("ring start: error %d\n", r);
            return;
        }
        lora_rx_start(lora_packet_cb);

        uint32_t last_data = fun_cycle_count();
        uint32_t t0 = last_data;
        for (;;) {
            uint32_t got = 0;
            r = sdr_ring_read(stage_i, stage_q, LORA_RING_STAGE, &got);
            if (r == FUNSDR_OK && got) {
                last_data = fun_cycle_count();
                uint32_t nout = rateconv_lora_decimate4(stage_i, stage_q, got,
                                                        rx_iq, LORA_DECIM_OUT);
                if (nout)
                    lora_rx_block((const lora_iq_t *)rx_iq, nout);
            } else {
                /* No new data: if longer than one ring period has passed,
                 * the engine overwrote unread samples — resync. */
                if ((uint32_t)(fun_cycle_count() - last_data) >
                    LORA_RING_PERIOD_CYCLES()) {
                    lora_rx_discontinuity();
                    last_data = fun_cycle_count();
                }
                if (!monitor &&
                    (uint32_t)(fun_cycle_count() - t0) >
                        budget_ms * (fun_cpu_mhz() * 1000u))
                    break;
                if (monitor) {
                    uint8_t c;
                    while (fun_getchar(&c)) {
                        if (c == 'q' || c == 'Q') {
                            fun_printf("monitor off\n");
                            r = FUNSDR_OK;
                            goto ring_out;
                        }
                    }
                }
                Delay_Ms(1);
            }
        }
ring_out:
        sdr_ring_stop();
        lora_rx_stats_t st = lora_rx_stats();
        fun_printf("rx done: %u samples, %u syncs, %u packets, %u crc_fail, "
                   "%u discontinuities\n",
                   (unsigned)st.samples, (unsigned)st.syncs,
                   (unsigned)st.packets, (unsigned)st.crc_fail,
                   (unsigned)st.discontinuities);
        return;
    }
    fun_printf("usage: lora info|tx|rx|monitor\n");
}

static lte_cell_t last_cells[LTE_CELLS_MAX];
static uint32_t last_cell_count;

static void cmd_lte(char **argv, int argc)
{
    if (argc < 2) {
        fun_printf("usage: lte scan <m1> [m2 [step_khz]] | lte cells\n");
        return;
    }
    if (argv[1][0] == 'c' && argv[1][1] == 0) {
        if (last_cell_count == 0) {
            fun_printf("no cells yet; run 'lte scan'\n");
            return;
        }
        for (uint32_t i = 0; i < last_cell_count; i++) {
            const lte_cell_t *c = &last_cells[i];
            fun_printf("%5u MHz  PCI %3u  pss%s sss%s  snr %d.%d dB  off %d Hz\n",
                       (unsigned)c->freq_mhz, (unsigned)c->pci,
                       c->found_pss ? "+" : "-", c->found_sss ? "+" : "-",
                       (int)(c->snr_db_x10 / 10), (int)((c->snr_db_x10 % 10) < 0 ?
                           -(c->snr_db_x10 % 10) : (c->snr_db_x10 % 10)),
                       (int)c->freq_offset_hz);
        }
        return;
    }
    if (argv[1][0] == 's' && argv[1][1] == 0) {
        uint32_t m1, m2 = 0, step_khz = 1000;
        if (argc < 3 || !parse_u32(argv[2], &m1)) {
            fun_printf("usage: lte scan <m1> [m2 [step_khz]]\n");
            return;
        }
        if (argc >= 4) parse_u32(argv[3], &m2);
        if (argc >= 5) parse_u32(argv[4], &step_khz);
        if (m2 == 0) m2 = m1;
        if (m2 < m1) { uint32_t t = m1; m1 = m2; m2 = t; }
        if (step_khz == 0) step_khz = 1000;
        /* The console takes the step in kHz (LTE raster convention); the
         * lte_scan_band API steps in whole MHz — round up, minimum 1 MHz.
         * Sub-MHz rasters need per-point lte_scan_at() calls (or an API
         * change); flagged in the help text. */
        uint32_t step_mhz = (step_khz + 999u) / 1000u;
        if (step_mhz == 0u) step_mhz = 1u;
        if (step_mhz != step_khz / 1000u || step_khz % 1000u != 0u)
            fun_printf("note: step %u kHz rounds to %u MHz\n",
                       (unsigned)step_khz, (unsigned)step_mhz);
        fun_printf("scanning %u..%u MHz step %u kHz (downlink only)...\n",
                   (unsigned)m1, (unsigned)m2, (unsigned)step_khz);
        uint32_t found = 0;
        int r = lte_scan_band(m1, m2, step_mhz, last_cells, LTE_CELLS_MAX, &found);
        last_cell_count = found;
        if (r != FUNSDR_OK) {
            fun_printf("scan: error %d\n", r);
            return;
        }
        fun_printf("scan done: %u cell(s)\n", (unsigned)found);
        return;
    }
    fun_printf("usage: lte scan <m1> [m2 [step_khz]] | lte cells\n");
}

static void cmd_fastlock(char **argv, int argc)
{
    if (argc >= 2) {
        int32_t on;
        if (parse_i32(argv[1], &on)) sdr_fastlock_enable(on ? 1 : 0);
    }
    fun_printf("fastlock %s (retune settle %s)\n",
               sdr_fastlock_is_on() ? "on" : "off",
               sdr_fastlock_is_on() ? "~300 us" : "~3 ms");
}

/* ---- Bench diagnostics (see PLAN addendum 3 / sdr.h knobs) ---------------- */

static void cmd_probe(char **argv, int argc)
{
    uint32_t block, reg, host = 1, val = 0;
    if (argc < 3 || !parse_u32(argv[1], &block) || !parse_u32(argv[2], &reg)) {
        fun_printf("usage: probe <block> <reg> [host]   (host default 1)\n");
        return;
    }
    if (argc >= 4) parse_u32(argv[3], &host);
    int r = sdr_probe_i2c(block, host, reg, &val);
    if (r == FUNSDR_OK)
        fun_printf("i2c[%u:%u h%u] = %08x\n", (unsigned)block, (unsigned)reg,
                   (unsigned)host, (unsigned)val);
    else
        fun_printf("probe: error %d\n", r);
}

static void cmd_probeall(char **argv, int argc)
{
    (void)argv; (void)argc;
    static const struct { uint32_t block, reg; const char *name; } regs[] = {
        {0x62, 1,  "RFPLL cap1"},
        {0x62, 2,  "RFPLL cap2"},
        {0x62, 12, "RFPLL stat"},
        {0x63, 3,  "SDM lsb"},
        {0x65, 0,  "LOSEL"},
    };
    fun_printf("%-11s %8s %8s %8s %8s %8s\n", "reg", "h0", "h1", "h2", "h3", "h4");
    for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        fun_printf("%-11s", regs[i].name);
        for (unsigned h = 0; h < 5; h++) {
            uint32_t v = 0;
            (void)sdr_probe_i2c(regs[i].block, h, regs[i].reg, &v);
            fun_printf(" %08x", (unsigned)v);
        }
        fun_printf("\n");
    }
}

static void cmd_peek(char **argv, int argc)
{
    uint32_t addr, len;
    if (argc < 3 || !parse_u32(argv[1], &addr) || !parse_u32(argv[2], &len)) {
        fun_printf("usage: peek <addr> <len>   (hex dump, max 4096)\n");
        return;
    }
    if (len == 0 || len > 4096) len = 4096;
    /* Bench finding: byte loads from the 0x4000xxxx ROM region bus-error
     * (LoadStoreError) while DRAM byte loads work — the ROM region appears
     * to tolerate only 32-bit aligned accesses. Read aligned words, emit
     * bytes little-endian. An unaligned start simply skips leading bytes of
     * the first word (the whole word is read; harmless within the region). */
    const uint32_t base = addr & ~3u;
    const uint32_t skip = addr & 3u;
    const volatile uint32_t *w = (const volatile uint32_t *)(uintptr_t)base;
    uint32_t emitted = 0, printed = 0;
    for (uint32_t wi = 0; emitted < len; wi++) {
        const uint32_t word = w[wi];
        const uint32_t bstart = (wi == 0u) ? skip : 0u;
        for (uint32_t b = bstart; b < 4u && emitted < len; b++) {
            if (printed == 0u)
                fun_printf("%08x: ", (unsigned)(base + 4u * wi));
            fun_printf("%02x ", (unsigned)((word >> (8u * b)) & 0xffu));
            printed++;
            emitted++;
            if (printed == 16u) { fun_printf("\n"); printed = 0u; }
        }
    }
    if (printed) fun_printf("\n");
}

/* ---- PHY bring-up experiment (bench round: ROM reverse engineering) -------
 * Decoded from the S3 ROM (see bench/ analysis): the ROM creates a PHY object
 * at 0x3fcef3d4 with a populated method table, but leaves phy_param_rom
 * (0x3fcef81c) NULL. The wakeup/reginit methods dereference it (crash #1:
 * l8ui a13, [phy_param_rom], 0xd1 with NULL). rom_phy_param_addr(arg) stores
 * arg into phy_param_rom — IDF's libphy uses it to register its calibrated
 * parameter table. These commands register a zero-filled stand-in table and
 * run the init methods step by step, so the bench can watch where (if) the
 * analog domain comes alive. Zero calibration => radio stays dead but should
 * not fault; every step is a separate command to isolate crashes.
 * TRAMPOLINE ADDRESSES from esp32s3.rom.ld (verified against live ROM dumps).
 */
typedef void (*rom_phy_param_fn)(void *);
typedef void (*rom_phy_void_fn)(void);
typedef void (*rom_phy_u32_fn)(uint32_t);
#define ROM_PHY_PARAM_ADDR ((rom_phy_param_fn) 0x40006324u)
#define ROM_PHY_WAKEUP     ((rom_phy_void_fn)   0x40006348u)
#define ROM_PHY_REGINIT    ((rom_phy_void_fn)   0x40006330u)
#define ROM_PHY_BBPLLCAL   ((rom_phy_u32_fn)    0x4000630cu)

static uint8_t phy_zero_table[1024]; /* stand-in for libphy's cal table */

static void cmd_phyparam(char **argv, int argc)
{
    (void)argv; (void)argc;
    ROM_PHY_PARAM_ADDR(phy_zero_table);
    fun_printf("phy_param_rom registered (zero table %p)\n", (void *)phy_zero_table);
}

static void cmd_phywakeup(char **argv, int argc)
{
    (void)argv; (void)argc;
    fun_printf("wakeup: calling...\n");
    ROM_PHY_WAKEUP();
    fun_printf("wakeup: returned\n");
}

static void cmd_phyreginit(char **argv, int argc)
{
    (void)argv; (void)argc;
    fun_printf("reginit: calling...\n");
    ROM_PHY_REGINIT();
    fun_printf("reginit: returned\n");
}

static void cmd_phybbpll(char **argv, int argc)
{
    uint32_t arg = 0;
    if (argc >= 2) parse_u32(argv[1], &arg);
    fun_printf("bbpllcal(%u): calling...\n", (unsigned)arg);
    ROM_PHY_BBPLLCAL(arg);
    fun_printf("bbpllcal: returned\n");
}

/* ---- Hardware-verified PHY bring-up + Bank-1 capture (probe v2 port) -------
 * `phyinit` runs the sequence that produced done=1 / 4096-of-4096 words on
 * real silicon (tools/funsdr-phy-probe.c, commit d51157a; sdr_phy.c), then
 * `capture` snapshots with IQ stats. Opt-in and bench-safe: the boot path
 * and the legacy bank-2 commands above/below are untouched. */
static void cmd_phyinit(char **argv, int argc)
{
    uint32_t mhz = SDR_PHY_DEFAULT_MHZ;
    if (argc >= 2 && !parse_u32(argv[1], &mhz)) {
        fun_printf("usage: phyinit [mhz]\n");
        return;
    }
    if (mhz < SDR_FREQ_MIN_MHZ || mhz > SDR_FREQ_MAX_MHZ) {
        fun_printf("phyinit: %u MHz outside %u..%u\n", (unsigned)mhz,
                   (unsigned)SDR_FREQ_MIN_MHZ, (unsigned)SDR_FREQ_MAX_MHZ);
        return;
    }
    sdr_phy_init(mhz); /* prints [1]..[5] + up/locked status itself */
}

static void cmd_capture(char **argv, int argc)
{
    uint32_t words = SDR_PHY_BANK_WORDS;
    uint32_t gain  = SDR_PHY_INIT_GAIN;
    if ((argc >= 2 && !parse_u32(argv[1], &words)) ||
        (argc >= 3 && !parse_u32(argv[2], &gain))) {
        fun_printf("usage: capture [words [gain]]\n");
        return;
    }
    if (words == 0u || words > SDR_PHY_BANK_WORDS) {
        fun_printf("capture: words must be 1..%u (Bank 1 half)\n",
                   (unsigned)SDR_PHY_BANK_WORDS);
        return;
    }
    if (gain > SDR_PHY_GAIN_MAX) {
        fun_printf("capture: gain %u above calibrated max %u\n",
                   (unsigned)gain, (unsigned)SDR_PHY_GAIN_MAX);
        return;
    }
    sdr_phy_capture_t cap;
    int r = sdr_phy_capture(words, gain, &cap);
    if (r == FUNSDR_ENODEV) {
        fun_printf("capture: PHY not up — run 'phyinit' first\n");
        return;
    }
    if (r == FUNSDR_ETIMEOUT) {
        fun_printf("capture: engine timeout (done=0) after %u words\n",
                   (unsigned)words);
        return;
    }
    if (r != FUNSDR_OK) {
        fun_printf("capture: error %d\n", r);
        return;
    }
    fun_printf("capture(gain=%u): done=%u %u/%u words diffs=%u dc=(%d,%d) echo=%u\n",
               (unsigned)gain, (unsigned)cap.done, (unsigned)cap.captured,
               (unsigned)words, (unsigned)cap.diffs,
               (int)cap.dc_i, (int)cap.dc_q, (unsigned)cap.gain_echo);
    fun_printf("I_ac: min=%d max=%d span=%d avg=%d\n",
               (int)cap.i_min, (int)cap.i_max,
               (int)(cap.i_max - cap.i_min), (int)cap.i_avg);
    fun_printf("Q_ac: min=%d max=%d span=%d avg=%d\n",
               (int)cap.q_min, (int)cap.q_max,
               (int)(cap.q_max - cap.q_min), (int)cap.q_avg);
}

/* ---- Bench debug: isolate the ring-start crash ----------------------------
 * Steps the exact sdr_ring_start sequence with a flushed print after every
 * stage (and .bss touches between), so the console shows precisely which
 * stage faults: owner handoff vs engine start vs index read. */
static void cmd_ringtest(char **argv, int argc)
{
    (void)argv; (void)argc;
    volatile uint32_t *ctrl  = (volatile uint32_t *)0x60033d5cu;
    volatile uint32_t *lane  = (volatile uint32_t *)0x60033d90u;
    volatile uint32_t *owner = (volatile uint32_t *)0x600c101cu;
    volatile uint32_t *widx  = (volatile uint32_t *)0x60033d60u;
    static uint32_t touch; /* .bss sentinel — tests CPU SRAM access */
    const uint32_t saved = *owner;
    fun_printf("1 owner=0x%08x\n", (unsigned)saved);
    *owner = (saved & ~0xfu) | 4u;                 /* hand bank block to engine */
    fun_printf("2 handed off owner=0x%08x\n", (unsigned)*owner);
    touch = 0x12345678u;
    fun_printf("3 sram touch ok %08x\n", (unsigned)touch);
    *lane = 0x000c2040u;
    *ctrl = 0u;
    *ctrl = 0x80000000u | 0x00024000u | (1u << 16); /* run|circular|16MS/s */
    fun_printf("4 engine started\n");
    const uint32_t i1 = *widx;
    fun_printf("5 idx1=0x%08x\n", (unsigned)i1);
    touch = 0x9abcdef0u;
    fun_printf("6 sram touch2 ok %08x\n", (unsigned)touch);
    for (volatile uint32_t d = 0; d < 200000u; d++) { /* ~ms: let engine run */ }
    const uint32_t i2 = *widx;
    fun_printf("7 idx2=0x%08x\n", (unsigned)i2);
    *ctrl = 0u;
    *owner = saved;
    fun_printf("8 stopped+restored owner=0x%08x\n", (unsigned)*owner);
}

/* ---- Bench debug: step-wise snapshot capture (NoModem sequence) ------------
 * Mirrors NoModem capture_locked() exactly — ctrl=0, config, usage handoff,
 * ctrl=RUN|rate|count, trigger pulse, DONE wait — but WITHOUT
 * ROM_ENTER_CRITICAL_PHY (NoModem does not use it; if it masks interrupts and
 * the engine misbehaves, the whole chip including USB dies). Prints after
 * every stage so a hang points at the exact register write. */
static void cmd_snaptest(char **argv, int argc)
{
    uint32_t n = 4096;
    if (argc >= 2) parse_u32(argv[1], &n);
    if (n == 0 || n > SDR_CAPTURE_MAX) n = SDR_CAPTURE_MAX;

    volatile uint32_t *ctrl  = (volatile uint32_t *)0x60033d5cu;
    volatile uint32_t *cfg   = (volatile uint32_t *)0x60033d90u;
    volatile uint32_t *usage = (volatile uint32_t *)0x600c101cu;
    volatile uint32_t *bank  = (volatile uint32_t *)(uintptr_t)SDR_BANK_ADDR;

    fun_printf("1 sentinel fill %u...\n", (unsigned)n);
    for (uint32_t w = 0; w < n; w++) bank[w] = 0xa5a0055au;
    fun_printf("2 fill done\n");

    const uint32_t saved = *usage;
    fun_printf("3 usage=0x%08x\n", (unsigned)saved);
    *usage = (saved & ~0xfu) | 4u;             /* bank 2 = 0x3fcd0000 */
    fun_printf("4 handed off usage=0x%08x\n", (unsigned)*usage);

    *ctrl = 0u;
    fun_printf("5 ctrl=0\n");
    *cfg = 0x000c2040u;
    fun_printf("6 config=IQ\n");

    const uint32_t c = 0x80000000u /*RUN*/ | (1u << 16) /*16MS/s*/ |
                         (n & 0x3fffu);
    *ctrl = c;
    fun_printf("7 ctrl=arm 0x%08x\n", (unsigned)c);
    *ctrl = c | 0x00080000u;                   /* TRIGGER bit 19 */
    fun_printf("8 trigger\n");
    *ctrl = c;
    fun_printf("9 re-armed\n");

    uint32_t start = fun_cycle_count();
    bool done = false;
    do {
        done = (*ctrl & 0x00040000u) != 0u;    /* DONE bit 18 */
    } while (!done &&
             (uint32_t)(fun_cycle_count() - start) < 50000u * 240u);
    fun_printf("10 done=%d ctrl=0x%08x\n", (int)done, (unsigned)*ctrl);

    *ctrl = 0u;
    *usage = saved;
    fun_printf("11 disarmed\n");
    uint32_t sum = 0;
    for (uint32_t w = 0; w < n; w++) sum += bank[w];
    fun_printf("12 bank w0=%08x wLast=%08x sum=%08x\n",
               (unsigned)bank[0], (unsigned)bank[n - 1], (unsigned)sum);
}

/* ---- Bench: modem reset pulse (from IDF esp_wifi_bt_power_domain_on) -------
 * phy_init.c pulses the modem reset on power-up:
 *   SET_PERI_REG_MASK(SYSCON_WIFI_RST_EN_REG, MODEM_RESET_FIELD_WHEN_PU);
 *   CLEAR_PERI_REG_MASK(SYSCON_WIFI_RST_EN_REG, MODEM_RESET_FIELD_WHEN_PU);
 * SYSCON_WIFI_RST_EN_REG = 0x60026018; WIFIBB=bit0, FE=bit1, WIFIMAC=bit2.
 * If the MAC/modem is held in reset, the dump engine (a MAC feature) cannot
 * start — this tests whether pulsing it unsticks the RUN write. */
static void cmd_modemreset(char **argv, int argc)
{
    (void)argv; (void)argc;
    volatile uint32_t *rst = (volatile uint32_t *)0x60026018u;
    const uint32_t saved = *rst;
    fun_printf("modemreset: rst=0x%08x -> assert WIFIBB|FE|WIFIMAC\n", (unsigned)saved);
    *rst = saved | 0x7u;
    for (volatile uint32_t d = 0; d < 2000u; d++) { /* hold reset briefly */ }
    *rst = saved & ~0x7u;
    fun_printf("modemreset: released, rst=0x%08x\n", (unsigned)*rst);
}

static void cmd_lpf(char **argv, int argc)
{
    int32_t code;
    if (argc < 2 || !parse_i32(argv[1], &code)) {
        fun_printf("usage: lpf <code|-1>  (0 widest .. 63 narrowest, -1 auto)\n");
        return;
    }
    int r = sdr_set_rx_lpf((int)code);
    if (r == FUNSDR_OK) fun_printf("RX LPF code %d\n", (int)code);
    else fun_printf("lpf: error %d\n", r);
}

static void cmd_stats(char **argv, int argc)
{
    (void)argv; (void)argc;
    sdr_stats_t st;
    sdr_get_stats(&st);
    fun_printf("LO %u MHz  corr %d ppb  rx %s\n", (unsigned)st.freq_mhz,
               (int)st.freq_corr_ppb, st.rx_ready ? "ready" : "down");
    fun_printf("captures %u  tx %u  timeouts %u\n", (unsigned)st.captures,
               (unsigned)st.tx_bursts, (unsigned)st.timeouts);
}

static void run_command(char *line)
{
    char *argv[8];
    int argc = split_argv(argv, 8, line);
    if (argc == 0) return;

    if (!fu_strcmp(argv[0], "help")) shell_print_help();
    else if (!fu_strcmp(argv[0], "config")) print_config();
    else if (!fu_strcmp(argv[0], "probe")) cmd_probe(argv, argc);
    else if (!fu_strcmp(argv[0], "probeall")) cmd_probeall(argv, argc);
    else if (!fu_strcmp(argv[0], "peek")) cmd_peek(argv, argc);
    else if (!fu_strcmp(argv[0], "phyparam")) cmd_phyparam(argv, argc);
    else if (!fu_strcmp(argv[0], "phywakeup")) cmd_phywakeup(argv, argc);
    else if (!fu_strcmp(argv[0], "phyreginit")) cmd_phyreginit(argv, argc);
    else if (!fu_strcmp(argv[0], "phybbpll")) cmd_phybbpll(argv, argc);
    else if (!fu_strcmp(argv[0], "phyinit")) cmd_phyinit(argv, argc);
    else if (!fu_strcmp(argv[0], "capture")) cmd_capture(argv, argc);
    else if (!fu_strcmp(argv[0], "ringtest")) cmd_ringtest(argv, argc);
    else if (!fu_strcmp(argv[0], "snaptest")) cmd_snaptest(argv, argc);
    else if (!fu_strcmp(argv[0], "modemreset")) cmd_modemreset(argv, argc);
    else if (!fu_strcmp(argv[0], "freq")) cmd_freq(argv, argc);
    else if (!fu_strcmp(argv[0], "xtal")) cmd_xtal(argv, argc);
    else if (!fu_strcmp(argv[0], "lpf")) cmd_lpf(argv, argc);
    else if (!fu_strcmp(argv[0], "fastlock")) cmd_fastlock(argv, argc);
    else if (!fu_strcmp(argv[0], "lora")) cmd_lora(argv, argc);
    else if (!fu_strcmp(argv[0], "lte")) cmd_lte(argv, argc);
    else if (!fu_strcmp(argv[0], "stats") || !fu_strcmp(argv[0], "sdr")) cmd_stats(argv, argc);
    else if (!fu_strcmp(argv[0], "reboot")) {
        fun_printf("rebooting...\n");
        Delay_Ms(10);
        fun_reset();
    } else {
        fun_printf("unknown command '%s'; try 'help'\n", argv[0]);
    }
}

/* ---- Entry --------------------------------------------------------------- */

int main(void)
{
    /* ESP32fun startup already ran SystemInit(); set up our own state. */
    cmd_len = 0;
    cmd_line[0] = 0;

    shell_print_banner();
    print_config();
    shell_prompt();

    int r = sdr_init();
    if (r != FUNSDR_OK) {
        fun_printf("sdr_init: error %d — radio commands will fail\n", r);
    } else {
        /* Default LO: Wi-Fi channel 6, a sane starting point for LoRa-style
         * work on the 2.4 GHz band. */
        sdr_set_freq_mhz(2437);
    }

    int saw_cr = 0;
    for (;;) {
        uint8_t c;
        if (fun_getchar(&c)) {
            Delay_Ms(1);
            continue;
        }
        /* Terminals like ESP32fun's miniterm send CRLF on Enter: the \n that
         * follows a \r must not run the line a second time (that double-
         * prompted: \r executed + prompted, \n re-prompted on its own). */
        if (c == '\n' && saw_cr) {
            saw_cr = 0;
            continue;
        }
        saw_cr = (c == '\r');
        if (c == '\r' || c == '\n') {
            fun_printf("\n");
            cmd_line[cmd_len] = 0;
            if (cmd_len) run_command(cmd_line);
            cmd_len = 0;
            cmd_line[0] = 0;
            shell_prompt();
            continue;
        }
        if (c == 127 || c == 8) { /* backspace */
            if (cmd_len) {
                cmd_len--;
                fun_printf("\b \b");
                CONSOLE_FLUSH();
            }
            continue;
        }
        if (c >= 32 && c < 127 && cmd_len < CMD_MAX - 1) {
            cmd_line[cmd_len++] = (char)c;
            fun_putchar(c);
            CONSOLE_FLUSH();   /* live echo (USB console buffers per char) */
        }
    }
    /* not reached */
}