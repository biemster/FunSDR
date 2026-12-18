/*
 * FunSDR — LoRa + LTE on the ESP32-S3 Wi-Fi radio as an SDR, without ESP-IDF.
 * Built on ESP32fun (MIT). Contains ported code from LORA32 (GPL-3.0),
 * NoModem (AGPL-3.0) and ESPARGOS esp-sdr (GPL-3.0).
 * FunSDR as a whole: AGPL-3.0-or-later. See LICENSE and README.md.
 *
 * Project-wide configuration and shared types. No ESP-IDF, no FreeRTOS.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ---- Target facts (ESP32-S3) ------------------------------------------- */

/* Capture bank address. The S3 dump engine writes raw 32-bit sample words
 * here (ESPARGOS esp-sdr "how-it-works" table: ESP32-S3 snapshot memory).
 * It lies outside ESP32fun's DRAM (0x3FCB0000..0x3FCB5000) and stack
 * (0x3FCCC000..0x3FCCE000) windows, so nothing else claims it. */
#ifndef SDR_BANK_ADDR
#define SDR_BANK_ADDR 0x3fcd0000u
#endif

/* Dump-engine word layout (ESPARGOS):
 *   bits 9..0   I  (10-bit signed, two's complement)
 *   bits 19..10 Q  (10-bit signed)
 *   bits 27..20 gain index active for the sample */
#define SDR_WORD_I_MASK  0x3ffu
#define SDR_WORD_Q_SHIFT 10u
#define SDR_WORD_G_SHIFT 20u

/* Maximum samples per snapshot capture. The S3 dump-engine count field is
 * bits 13:0 (SDR_DUMP_CTRL_COUNT_M) and bit 14 is a ring/wide flag, so the
 * characterized maximum is ESPARGOS's IQ_WORDS = 16380 (receiver.c:35),
 * not a full 16384. */
#define SDR_CAPTURE_MAX 16380u

/* ---- Shared error codes (negative, 0 = ok) ------------------------------ */
#define FUNSDR_OK        0
#define FUNSDR_ERR      (-1)   /* generic failure */
#define FUNSDR_EINVAL   (-2)   /* bad argument */
#define FUNSDR_ENODEV   (-3)   /* radio not initialized / not ready */
#define FUNSDR_ETIMEOUT (-4)   /* hardware did not complete in time */
#define FUNSDR_EBAND    (-5)   /* frequency outside supported range */
#define FUNSDR_EFULL    (-6)   /* buffer/ring full */
#define FUNSDR_EEMPTY   (-7)   /* ring/stream empty */

/* ---- Small shared helpers (header-only, no hardware) --------------------- */

static inline int funsdr_clamp_int(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Sign-extend a 10-bit two's-complement field to int16_t. */
static inline int16_t funsdr_signext10(uint32_t field)
{
    field &= 0x3ffu;
    return (int16_t)((field ^ 0x200u) - 0x200u);
}