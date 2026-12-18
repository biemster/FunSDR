/*
 * FunSDR — ESP32-S3 ROM PHY function table.
 *
 * The ESP32-S3 ROM contains Espressif's PHY support routines at fixed
 * addresses (linker fragment esp32s3.rom.ld, group "rom_phy", ESP-IDF
 * v5.3.1 — kept in ../idf-refs/esp32s3.rom.ld for reference). ESP32fun's
 * idiom is direct access with no SDK, so we bind the functions we need as
 * typed function pointers at literal addresses. No linker support required.
 *
 * CONFIRMED entries are used with the signatures observed in the reference
 * projects (NoModem esp_sdr, ESPARGOS esp-sdr, zsdr). UNVERIFIED entries are
 * listed for reference only — do not call them without checking the signature
 * against a disassembly of the ROM on real hardware.
 */
#pragma once

#include <stdint.h>

/* ---- CONFIRMED: signatures match reference-project usage ---------------- */

/* chip-i2c register bridge (block, host, reg [, value]) — the access path to
 * every RF/BB analog register (RFPLL 0x62/0x63, LO selector 0x65, BBTOP ...). */
typedef uint32_t (*sdr_rom_i2c_read_t)(uint32_t block, uint32_t host, uint32_t reg);
typedef void     (*sdr_rom_i2c_write_t)(uint32_t block, uint32_t host, uint32_t reg,
                                        uint32_t value);
#define ROM_CHIP_I2C_READREG  ((sdr_rom_i2c_read_t) 0x40005cd0u)
#define ROM_CHIP_I2C_WRITEREG ((sdr_rom_i2c_write_t) 0x40005cdcu)

/* Critical section around analog i2c traffic (the vendor PHY serializes with
 * the same lock; every chip-i2c sequence in the references takes it). */
typedef void (*sdr_rom_void_void_t)(void);
#define ROM_ENTER_CRITICAL_PHY ((sdr_rom_void_void_t) 0x4000615cu)
#define ROM_EXIT_CRITICAL_PHY  ((sdr_rom_void_void_t) 0x40006168u)

/* PHY bus (pbus) power states. */
#define ROM_PBUS_WORKMODE   ((sdr_rom_void_void_t) 0x40005e2cu)
#define ROM_PBUS_XPD_RX_ON  ((sdr_rom_void_void_t) 0x40005e44u) /* arg: unsigned en, per zsdr */
#define ROM_PBUS_XPD_RX_OFF ((sdr_rom_void_void_t) 0x40005e38u)
#define ROM_PBUS_XPD_TX_ON  ((sdr_rom_void_void_t) 0x40005e5cu)
#define ROM_PBUS_XPD_TX_OFF ((sdr_rom_void_void_t) 0x40005e50u)
/* NOTE: the xpd_* ROM entries take one unsigned argument (zsdr catalog);
 * typed above as void(void) only because the argument is passed in a1 and
 * ignored when 0 — sdr_radio.c passes arguments through a1-cast wrappers. */

/* RX/TX sample clocks. */
typedef void (*sdr_rom_u32_t)(uint32_t en);
#define ROM_SET_RXCLK_EN ((sdr_rom_u32_t) 0x40005f10u)
#define ROM_SET_TXCLK_EN ((sdr_rom_u32_t) 0x40005f34u)

/* MHz -> Wi-Fi channel number ("ieee"). */
typedef uint32_t (*sdr_rom_u32_u32_t)(uint32_t mhz);
#define ROM_MHZ2IEEE ((sdr_rom_u32_u32_t) 0x40005db4u)

/* Force a receiver gain index: (manual flag, index). Confirmed 2-argument
 * signature in ESPARGOS esp-sdr main/common/rx_gain_verify.c:16
 * (extern void rom_rx_gain_force(unsigned, unsigned);). Note: zsdr's 3-arg
 * variant belongs to a different chip/library generation. */
typedef void (*sdr_rom_rx_gain_force_t)(unsigned manual, unsigned index);
#define ROM_RX_GAIN_FORCE ((sdr_rom_rx_gain_force_t) 0x4000642cu)

/* ---- UNVERIFIED signatures (reference only — see header top) ------------- */
#define ROM_WRITE_CHAN_FREQ   0x40006084u /* rom_write_chan_freq: signature unverified */
#define ROM_CHAN_TO_FREQ      0x400061d4u /* rom_chan_to_freq */
#define ROM_FORCE_TXON        0x40006054u /* rom_force_txon(en, mode, ofs) per zsdr/librftest notes */
/* rom_rx_gain_force moved to CONFIRMED above (2-arg signature verified). */
#define ROM_DISABLE_AGC       0x40005cf4u
#define ROM_ENABLE_AGC        0x40005d0cu
#define ROM_PHY_BBPLL_CAL     0x4000630cu
#define ROM_I2C_READREG       0x40005d48u /* system regi2c (non-chip) */
#define ROM_I2C_WRITEREG      0x40005d60u
#define ROM_GET_I2C_HOSTID    0x40006150u
#define ROM_PBUS_DEBUGMODE    0x40005dccu
#define ROM_DAC_RATE_SET      0x400061ecu
#define ROM_SET_TX_DIG_GAIN   0x40005f1cu
#define ROM_WIFI_SET_TX_GAIN  0x40006384u
#define ROM_GET_I2C_MST0_MASK 0x40006144u
#define ROM_I2C_MASTER_RESET  0x400062f4u
#define ROM_OPEN_I2C_XPD      0x400061e0u
#define ROM_FE_REG_INIT       0x40006018u
#define ROM_AGC_REG_INIT      0x40006024u
#define ROM_BB_REG_INIT       0x40006030u
#define ROM_MAC_ENABLE_BB     0x4000603cu
#define ROM_PHY_WARMUP_INIT   0x40006348u /* rom_phy_wakeup_init */
#define ROM_PHY_REG_INIT      0x40006330u
#define ROM_I2C_MST_REG_INIT  0x40006000u /* rom_i2cmst_reg_init */
#define ROM_SET_CHAN_REG      0x4000633cu
#define ROM_PHY_CLOSE_RF      0x400063c0u
#define ROM_PHY_XPD_RF        0x40006090u
#define ROM_PHY_XPD_TSENS     0x400063ccu
#define ROM_PHY_ANT_INIT      0x400063e4u