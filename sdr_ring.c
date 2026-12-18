/*
 * FunSDR — continuous (ring) capture + raw bank access for the S3 dump
 * engine. Integration layer (FunSDR-specific, not a direct port).
 *
 * Ring mode recipe from ESPARGOS esp-sdr main/common/ring_capture.c (S3
 * path, GPL-3.0): circular control 0x00024000 (bits 17+18), ring lane set
 * 24|25<<6|26<<12|27<<18|1<<24, write-index register 0x60033d60 wrapping
 * modulo the 16384-word bank, no count field. Single-bank simplification:
 * no bank rotation, no sentinels — the consumer must keep up within one
 * ring duration (documented in sdr.h).
 *
 * TODO(hardware-validation): the ring lane value and the circular bit pair
 * are taken from ESPARGOS's shared (non-C6) path; verify on real S3 silicon
 * that circular mode records the same I/Q as snapshot mode.
 */
#include "sdr.h"
#include "sdr_regs.h"
#include "sdr_rom.h"

#include <string.h>

/* Ring-only registers/definitions. Lane value and circular ctrl from INFO19
 * (LORA32 main/common/modem_ring.c:156-157, hardware-validated on two S3
 * boards): lane set 0x000c2040 — the same I/Q sources as snapshot mode —
 * and ctrl 0x00024000 | rate bits | RUN, no count field, no trigger pulse.
 * (ESPARGOS ring_capture.c uses lane sources 24-27 + bit 24 for its ring on
 * non-C6 chips; INFO19's value is the closer reference for this S3 modem
 * use — TODO(hardware-validation): confirm both lane sets deliver I/Q.) */
#define SDR_RING_WRITE_INDEX_REG FUN_REG(0x60033d60u)
#define SDR_RING_LANE_IQ   0x000c2040u /* 0 | 1<<6 | 2<<12 | 3<<18 (INFO19) */
#define SDR_RING_CTRL_MODE 0x00024000u /* circular 16384-word ring */
#define SDR_RING_IDX_MASK  (SDR_RING_WORDS - 1u)

static bool   ring_active;
static uint32_t ring_last_wi;
static uint32_t ring_owner_saved;

#ifndef SDR_DUMP_TIMEOUT_US
#define SDR_DUMP_TIMEOUT_US 20000u
#endif

static uint32_t sdr_ring_rate_bits(uint32_t rate_hz)
{
    if (rate_hz == 40000000u) return SDR_DUMP_CTRL_40MSPS;
    if (rate_hz == 16000000u) return SDR_DUMP_CTRL_16MSPS;
    return 0u;
}

int sdr_ring_start(uint32_t rate_hz)
{
    if (!sdr_ready) return FUNSDR_ENODEV;
    const uint32_t rb = sdr_ring_rate_bits(rate_hz);
    if (rb == 0u) return FUNSDR_EINVAL;
    if (ring_active) sdr_ring_stop();

    /* Hand the bank to the dump engine (same recipe as snapshots: sdr_rx.c
     * sdr_dump_arm, with the ring lane set instead of the snapshot one). */
    FUN_REG(SDR_DUMP_CTRL_REG) = 0u;
    FUN_REG(SDR_DUMP_LANE_REG) = SDR_RING_LANE_IQ;
    ring_owner_saved = FUN_REG(SDR_SRAM_OWNER_REG);
    FUN_REG(SDR_SRAM_OWNER_REG) =
        (ring_owner_saved & ~SDR_SRAM_OWNER_M) | SDR_SRAM_OWNER_BANK;

    /* ESPARGOS ring start: ctrl (circular | rate | run), no trigger pulse,
     * no count field — the ring size is implicit (16384 words). */
    FUN_REG(SDR_DUMP_CTRL_REG) =
        SDR_RING_CTRL_MODE | rb | SDR_DUMP_CTRL_RUN;

    ring_last_wi = FUN_REG(SDR_RING_WRITE_INDEX_REG) & SDR_RING_IDX_MASK;
    ring_active = true;
    SDR_LOGI("ring started at %u Hz\n", (unsigned)rate_hz);
    return FUNSDR_OK;
}

int sdr_ring_read(int16_t *i, int16_t *q, uint32_t max, uint32_t *got)
{
    if (!ring_active) return FUNSDR_ENODEV;
    if (i == NULL || q == NULL || got == NULL || max == 0u)
        return FUNSDR_EINVAL;

    const uint32_t wi = FUN_REG(SDR_RING_WRITE_INDEX_REG) & SDR_RING_IDX_MASK;
    uint32_t avail = (wi - ring_last_wi) & SDR_RING_IDX_MASK;
    if (avail > max) avail = max;

    volatile const uint32_t *bank =
        (volatile const uint32_t *)(uintptr_t)SDR_BANK_ADDR;
    for (uint32_t k = 0u; k < avail; k++) {
        const uint32_t w = bank[(ring_last_wi + k) & SDR_RING_IDX_MASK];
        i[k] = funsdr_signext10(w);
        q[k] = funsdr_signext10(w >> SDR_WORD_Q_SHIFT);
    }
    ring_last_wi = (ring_last_wi + avail) & SDR_RING_IDX_MASK;
    *got = avail;
    return avail ? FUNSDR_OK : FUNSDR_EEMPTY;
}

int sdr_ring_stop(void)
{
    if (!ring_active) return FUNSDR_ENODEV;
    FUN_REG(SDR_DUMP_CTRL_REG) = 0u;
    FUN_REG(SDR_SRAM_OWNER_REG) = ring_owner_saved;
    ring_active = false;
    SDR_LOGI("ring stopped\n");
    return FUNSDR_OK;
}

/* ---- Raw bank snapshot (zero-copy rate conversion) ------------------------ */

int sdr_snapshot_bank(uint32_t n)
{
    if (!sdr_ready) return FUNSDR_ENODEV;
    if (n == 0u || n > (uint32_t)SDR_CAPTURE_COUNT_MAX) return FUNSDR_EINVAL;

    volatile uint32_t *bank = (volatile uint32_t *)(uintptr_t)SDR_BANK_ADDR;
    for (uint32_t w = 0u; w < n; w++) bank[w] = 0xa5a0055au;

    /* Same sequence as sdr_capture() in sdr_rx.c, minus the unpack. */
    ROM_ENTER_CRITICAL_PHY();
    uint32_t saved = FUN_REG(SDR_SRAM_OWNER_REG);
    FUN_REG(SDR_DUMP_CTRL_REG) = 0u;
    FUN_REG(SDR_DUMP_LANE_REG) = SDR_DUMP_LANE_IQ;
    FUN_REG(SDR_SRAM_OWNER_REG) =
        (saved & ~SDR_SRAM_OWNER_M) | SDR_SRAM_OWNER_BANK;

    uint32_t ctrl = SDR_DUMP_CTRL_RUN | SDR_DUMP_CTRL_16MSPS |
                    (n & SDR_DUMP_CTRL_COUNT_M);
    FUN_REG(SDR_DUMP_CTRL_REG) = ctrl;
    FUN_REG(SDR_DUMP_CTRL_REG) = ctrl | SDR_DUMP_CTRL_TRIGGER;
    FUN_REG(SDR_DUMP_CTRL_REG) = ctrl;

    uint32_t start = fun_cycle_count();
    bool done;
    do {
        done = (FUN_REG(SDR_DUMP_CTRL_REG) & SDR_DUMP_CTRL_DONE) != 0u;
    } while (!done &&
             (uint32_t)(fun_cycle_count() - start) <
                 SDR_DUMP_TIMEOUT_US * sdr_cycles_per_us());

    FUN_REG(SDR_DUMP_CTRL_REG) = 0u;
    FUN_REG(SDR_SRAM_OWNER_REG) = saved;
    ROM_EXIT_CRITICAL_PHY();

    if (!done) {
        sdr_stat_timeouts++;
        SDR_LOGE("bank snapshot timeout (%u words)\n", (unsigned)n);
        return FUNSDR_ETIMEOUT;
    }
    if (bank[0] == 0xa5a0055au || bank[n - 1u] == 0xa5a0055au) {
        sdr_stat_timeouts++;
        SDR_LOGE("bank snapshot short (%u words)\n", (unsigned)n);
        return FUNSDR_ETIMEOUT;
    }
    sdr_stat_captures++;
    return FUNSDR_OK;
}

const uint32_t *sdr_bank_words(void)
{
    return (const uint32_t *)(uintptr_t)SDR_BANK_ADDR;
}

/* ---- Receive LPF (BBTOP analog capacitor codes) ---------------------------
 * Port of NoModem esp_sdr_rx.c lpf_apply_locked (AGPL-3.0): BBTOP block 0x67,
 * host 0, registers 4/5, 6-bit codes; 0 = widest, larger = narrower. The
 * original values are saved on first force and restored by SDR_LPF_AUTO.
 * LORA32's rx_bandwidth.h calibration maps these codes to roughly 13-69 MHz
 * of receive bandwidth, so the hardware filter cannot isolate the 4 MHz LoRa
 * band by itself — it only trims folding noise; the ÷4 boxcar and chirp
 * processing gain do the rest (README "Rate conversion"). */
#define SDR_LPF_BLOCK 0x67u
#define SDR_LPF_HOST  0u
#define SDR_LPF_REG   4u
#define SDR_LPF_DCAP  0x3fu

static int   lpf_code = SDR_LPF_AUTO;
static bool  lpf_forced;
static uint32_t lpf_saved[2];

int sdr_set_rx_lpf(int code)
{
    if (code < SDR_LPF_AUTO || code > SDR_LPF_MAX) return FUNSDR_EINVAL;
    if (!sdr_ready) return FUNSDR_ENODEV;

    ROM_ENTER_CRITICAL_PHY();
    if (code < 0) {
        if (lpf_forced) {
            for (unsigned j = 0; j < 2; j++)
                ROM_CHIP_I2C_WRITEREG(SDR_LPF_BLOCK, SDR_LPF_HOST,
                                      SDR_LPF_REG + j, lpf_saved[j]);
            lpf_forced = false;
        }
    } else {
        for (unsigned j = 0; j < 2; j++) {
            unsigned reg = SDR_LPF_REG + j;
            uint32_t old = ROM_CHIP_I2C_READREG(SDR_LPF_BLOCK, SDR_LPF_HOST, reg);
            if (!lpf_forced) lpf_saved[j] = old;
            ROM_CHIP_I2C_WRITEREG(SDR_LPF_BLOCK, SDR_LPF_HOST, reg,
                                  (lpf_saved[j] & ~SDR_LPF_DCAP) | (uint32_t)code);
            (void)old;
        }
        lpf_forced = true;
    }
    ROM_EXIT_CRITICAL_PHY();
    lpf_code = code;
    return FUNSDR_OK;
}

/* ---- TX session wrappers (16 MS/s DAC path) --------------------------------
 * sdr_tx.c owns the DAC front end and bank mechanics; these wrappers add the
 * 16 MS/s rate option NoModem's enum also lists (ESP_SDR_RATE_16MSPS). The
 * DAC trigger register mirrors the dump control layout, where bit 16 selects
 * the 16 MS/s path — but NoModem's S3 DAC code only proves bit 15 = 80 MS/s
 * and bit-clear = 40 MS/s.
 * TODO(hardware-validation): confirm bit 16 on 0x60033d64 selects 16 MS/s;
 * if the DAC refuses, fall back to 40 MS/s chunks (see README). */
int sdr_tx_prepare(void)
{
    return sdr_dac_begin();
}

int sdr_tx_fire16(uint32_t words)
{
    if (!sdr_ready) return FUNSDR_ENODEV;
    /* Bank capacity, same bound sdr_tx.c uses for its TX cap. */
    if (words == 0u || words > (uint32_t)SDR_CAPTURE_COUNT_MAX)
        return FUNSDR_EINVAL;

    uint32_t ctrl = SDR_DUMP_CTRL_RUN | SDR_DUMP_CTRL_16MSPS |
                    (words & SDR_DUMP_CTRL_COUNT_M);

    ROM_ENTER_CRITICAL_PHY();
    FUN_REG(SDR_DAC_TRIG_REG) = 0u;
    FUN_REG(SDR_SRAM_OWNER_REG) = (sdr_dac_saved_owner & ~SDR_SRAM_OWNER_M) |
                                  SDR_SRAM_OWNER_BANK;
    FUN_REG(SDR_DAC_TRIG_REG) = ctrl;                        /* arm */
    FUN_REG(SDR_DAC_TRIG_REG) = ctrl | SDR_DUMP_CTRL_TRIGGER; /* trigger... */
    FUN_REG(SDR_DAC_TRIG_REG) = ctrl;                          /* ...pulse */

    uint32_t start = fun_cycle_count();
    bool done;
    do {
        done = (FUN_REG(SDR_DAC_TRIG_REG) & SDR_DUMP_CTRL_DONE) != 0u;
    } while (!done &&
             (uint32_t)(fun_cycle_count() - start) <
                 SDR_DUMP_TIMEOUT_US * sdr_cycles_per_us());

    FUN_REG(SDR_DAC_TRIG_REG) = 0u;
    FUN_REG(SDR_DUMP_CTRL_REG) = 0u;
    FUN_REG(SDR_SRAM_OWNER_REG) = sdr_dac_saved_owner;
    ROM_EXIT_CRITICAL_PHY();

    if (done) sdr_stat_tx_bursts++;
    else sdr_stat_timeouts++;
    return done ? FUNSDR_OK : FUNSDR_ETIMEOUT;
}

void sdr_tx_finish(void)
{
    sdr_dac_end();
}