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

#include "funsdr.h"
#include "sdr.h"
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

/* Base-10 parse, saturating on overflow; returns 1 when at least one digit
 * was consumed. fu_parse_i32 adds an optional leading sign. */
static int fu_parse_u32(const char *s, uint32_t *out)
{
    const char *p = s;
    uint32_t v = 0;
    if (*p < '0' || *p > '9') return 0;
    while (*p >= '0' && *p <= '9') {
        const uint32_t d = (uint32_t)(*p - '0');
        v = (v > (0xFFFFFFFFu - d) / 10u) ? 0xFFFFFFFFu : v * 10u + d;
        p++;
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
    if (*p < '0' || *p > '9') return 0;
    while (*p >= '0' && *p <= '9') {
        const uint32_t d = (uint32_t)(*p - '0');
        v = (v > (0xFFFFFFFFu - d) / 10u) ? 0xFFFFFFFFu : v * 10u + d;
        p++;
    }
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

static void shell_print_help(void)
{
    fun_printf(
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
        fun_printf("LO: %u MHz (experimental, not Semtech-interoperable)\n",
                   (unsigned)sdr_get_freq_mhz());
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
        /* Burst budget: x4 interpolation -> 4n packed DAC words must fit the
         * 16380-word bank (1.024 ms of RF at 16 MS/s ~= 32 chirp symbols:
         * preamble + header + ~8 payload bytes, INFO19-style short message). */
        uint32_t need = lora_tx_sample_count(&lora_params, len);
        if (need == 0 || 4 * need > SDR_CAPTURE_MAX) {
            fun_printf("payload too long for one burst (needs %u samples, "
                       "bank holds %u words / 4); send shorter text\n",
                       (unsigned)need, (unsigned)SDR_CAPTURE_MAX);
            return;
        }
        uint32_t n = 0;
        int r = lora_encode(&lora_params, (const uint8_t *)p, len,
                            pool_i, pool_q, FUNSDR_POOL_SAMPLES, &n);
        if (r != FUNSDR_OK) {
            fun_printf("lora encode: error %d\n", r);
            return;
        }
        /* x4 interpolate into the capture bank as IQ10-packed DAC words,
         * then one 16 MS/s burst (rateconv.h, sdr.h TX session). */
        volatile uint32_t *bank =
            (volatile uint32_t *)(uintptr_t)SDR_BANK_ADDR;
        uint32_t nw = rateconv_lora_tx16(pool_i, pool_q, n,
                                         (uint32_t *)bank,
                                         SDR_CAPTURE_MAX);
        if (nw == 0) {
            fun_printf("lora tx: interpolation produced no words\n");
            return;
        }
        r = sdr_tx_prepare();
        if (r != FUNSDR_OK) {
            fun_printf("tx prepare: error %d\n", r);
            return;
        }
        r = sdr_tx_fire16(nw);
        sdr_tx_finish();
        if (r != FUNSDR_OK) {
            fun_printf("tx fire: error %d\n", r);
            return;
        }
        fun_printf("TX %u bytes as %u samples -> %u DAC words @16 MS/s, "
                   "%u MHz\n", (unsigned)len, (unsigned)n, (unsigned)nw,
                   (unsigned)sdr_get_freq_mhz());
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

    int r = sdr_init();
    if (r != FUNSDR_OK) {
        fun_printf("sdr_init: error %d — radio commands will fail\n", r);
    } else {
        /* Default LO: Wi-Fi channel 6, a sane starting point for LoRa-style
         * work on the 2.4 GHz band. */
        sdr_set_freq_mhz(2437);
    }

    for (;;) {
        uint8_t c;
        if (fun_getchar(&c)) {
            Delay_Ms(1);
            continue;
        }
        if (c == '\r' || c == '\n') {
            fun_printf("\n");
            cmd_line[cmd_len] = 0;
            if (cmd_len) run_command(cmd_line);
            cmd_len = 0;
            cmd_line[0] = 0;
            continue;
        }
        if (c == 127 || c == 8) { /* backspace */
            if (cmd_len) {
                cmd_len--;
                fun_printf("\b \b");
            }
            continue;
        }
        if (c >= 32 && c < 127 && cmd_len < CMD_MAX - 1) {
            cmd_line[cmd_len++] = (char)c;
            fun_putchar(c);
        }
    }
    /* not reached */
}