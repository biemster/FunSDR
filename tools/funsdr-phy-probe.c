/* ============================================================================
 * funsdr-phy-probe.c
 * ----------------------------------------------------------------------------
 * Standalone bare-metal ESP32-S3 Wi-Fi radio raw I/Q capture guide & bring-up.
 * Bare metal (ESP32fun, NO ESP-IDF, NO libphy). Single file (`int main(void)`).
 *
 * OVERVIEW
 * --------
 * Captures 4096 words (4096 raw I/Q sample pairs) from the ESP32-S3 built-in
 * 2.4 GHz Wi-Fi radio via the WDEV hardware dump engine into internal SRAM Bank 1
 * (0x3FCC0000), completely bypassing Espressif's closed libphy.a and Wi-Fi stack.
 * Verified live on silicon with RFPLL locked (reg 7 bit 1 = 1), 80-entry Wi-Fi
 * RX gain LUT loaded, and live 10-bit ADC samples (done=1, ~3506-3568/4096
 * adjacent diffs, ~14-20 LSB idle noise span).
 *
 * BRING-UP PIPELINE & CRITICAL SILICON REQUIREMENTS
 * -------------------------------------------------
 *   1. SoC PLL clock switch (0x600C0060):
 *      ESP-ROM and esp32fun leave SYSTEM_SYSCLK_CONF_REG in XTAL mode
 *      (SOC_CLK_SEL=0, PRE_DIV_CNT=1 -> 20 MHz CPU / 20 MHz APB).
 *      USB-Serial/JTAG keeps the 480 MHz BBPLL running (for 48 MHz USB),
 *      but the Wi-Fi Baseband/AGC APB slave (0x6001C000..0x6001CD0C) receives no
 *      clock and reads back 0x00000000 until SOC_CLK_SEL is switched to PLL_CLK
 *      (1 -> 80 MHz CPU / 80 MHz APB).
 *
 *   2. Modem digital clock gates (0x60026014, 0x6002600C, 0x60026010):
 *      - SYSCON_WIFI_CLK_EN_REG (0x60026014) resets to 0xFFFCE030.
 *      - 0x0078078F (SYSTEM_WIFI_CLK_WIFI_BT_COMMON_M) clocks FE/SYSCON/MAC
 *        common blocks, but leaves the WDEV dump engine (0x60033d5c/0x60033d90)
 *        write-ignored.
 *      - BIT(6) (0x00000040) specifically clocks the WDEV dump registers.
 *      - 0x6002600C |= BIT(1) (phy_reg.o:phy_wifi_enable_set(1)) gates
 *        baseband/AGC access and selects the BB-controlled path checked by
 *        phy_pbus.o:ram_pbus_force_mode.
 *      - 0x60026010 |= 0x20000 (phy_reg.o:rx_11b_opt).
 *      - Ensure Wi-Fi power-down (RTC_DIG_PWC bit 17) and isolation
 *        (RTC_DIG_ISO bit 28) are cleared.
 *
 *   3. phy_param translation, BBPLL bias, & ROM init (phy_init.o / phy_i2c.o):
 *      - ROM_PHY_PARAM_ADDR takes the 1024-byte internal `phy_param` struct, NOT
 *        the raw 128-byte init file. We translate Entry 0 from esp-idf's
 *        phy_multiple_init_data.bin (bytes 176..303) using the exact offsets
 *        from phy_init.o:register_chipv7_phy_init_param, plus set
 *        phy_param[0x1f2] = 1 (channel 1).
 *      - Populate phy_param[189..208] per phy_i2c.o:phy_get_i2c_data() (with
 *        phy_param[0x20d]=0). ROM phy_i2c_init1 (0x40037600, called during
 *        ROM_PHY_WAKEUP_INIT) consumes these 20 bytes to program:
 *          [189..198] -> 0x6B regs {1,2,3,4,5,6,7,8,10,11}
 *          [199..204] -> 0x62 regs {3,8,10,9,4,0}  (RFPLL analog trim)
 *          [205]      -> 0x63 reg  {1}             (RFSDM)
 *          [206..207] -> 0x64 regs {8,4}
 *          [208]      -> 0x67 reg  {2}             (= 0x26, BBTOP)
 *      - BBPLL bias (block 0x66): set regs 9 and 10 per phy_i2c.o:i2c_bbpll_set
 *        and save them into phy_param[209..210] BEFORE calling
 *        ROM_PHY_BBPLL_CAL(0); otherwise zeroed phy_param[209..210] overwrite
 *        regs 9 and 10 with 0x00.
 *      - CRITICAL USB CAVEAT: Do NOT clear BLK_BBPLL reg 5 bit 7 (what
 *        i2c_bbpll_set does when phy_param[0x2a6] == 0). That kills the active
 *        USB-Serial/JTAG clock immediately after boot. Leave reg 5 untouched
 *        (matching phy_api.o:phy_bbpll_en_usb(1); observed reg 5 = 0x80).
 *      - Run ROM_PHY_PARAM_ADDR -> ROM_PHY_WAKEUP_INIT -> ROM_PHY_REG_INIT ->
 *        ROM_PHY_BBPLL_CAL(0) -> ROM_FE_REG_INIT -> ROM_AGC_REG_INIT ->
 *        ROM_BB_REG_INIT.
 *
 *   4. RFPLL tuning & cap calibration (blocks 0x62/0x63, phy_i2c.o / phy_rfpll.o):
 *      - Initialize RFPLL defaults from phy_i2c.o:phy_i2c_init2:
 *        reg 0 = 0xA8, reg 11 = 0x48, reg 2 = 0x88.
 *      - Clear reg 11 bit 6 and reg 2 bit 7 via ci2c_wmask (NOT raw writes of 6 and 7, which clobber the rest of the register).
 *      - Fractional-N SDM formula from phy_rfpll.o:rfpll_set_freq:
 *          d = xtal_mhz * 3000           (40 * 3000 = 120000)
 *          x = 4000 * freq_mhz - 32 * d  (NOT 500 * freq_mhz!)
 *        For 2412 MHz (ch 1) @ 40 MHz XTAL: sdm = { 0x30, 0x66, 0x66 }.
 *      - Write SDM with reg 0 = 0x07 -> regs 3,4,5 -> reg 0 = 0x17
 *        (phy_rfpll.o:write_rfpll_sdm).
 *      - Trigger PLL cal with bitfield toggles on RFPLL reg 0 bits 6 and 5
 *        (phy_rfpll.o:restart_cal), NOT raw byte writes of 6 and 5.
 *      - Delay 20 us before polling RFPLL reg 7 bit 1
 *        (phy_rfpll.o:wait_rfpll_cal_end). Verified lock: poll=8/100 (~160 us),
 *        rfpll(7)=0x03 (b1=1).
 *      - Center the 9-bit VCO cap code via phy_rfpll.o:read_pll_cap()
 *        ((reg7[2] << 8) | reg5), ram_write_pll_cap() (reg1 + reg2[4]), and
 *        rfpll_cap_init_cal() (sets reg11[6]=1, sweeps cap0..cap0-9 then
 *        cap0+1..cap0+10 checking reg12[3:2]==0, writes mean cap).
 *        Verified: cap=0x0DC->0x0D9, r0..11=A8 D9 08 7F 3F D9 08 02 00 02 F0 48.
 *        (Note: the probe log reads reg 12 twice in one PR() call, showing
 *        00 then st=2; cache reg 12 into a local variable if monitoring it.)
 *
 *   5. Analog front-end & BB/AGC registers:
 *      - BBTOP (0x67) & BIAS (0x6A) settings matching phy_i2c.o:phy_i2c_init2
 *        and bias_reg_set(1) (0x67[0..3]=C0,00,26,F4).
 *      - 0x6001cd0c = 0x117 (phy_feature.o:phy_chan_dump_cfg),
 *        0x6001cc48 = 0x170433af, 0x6001c400 |= 0x6000 (phy_reg.o:ram_bb_reg_init).
 *
 *   6. 80-entry Wi-Fi RX gain LUT (phy_rx_gain.o):
 *      - gen_rx_gain_table() builds 80 entries (0..79) across 9 RFRX stages
 *        ({0xA0,0x84,0x86,0xE2,0xE8,0xD0,0xF4,0xF8,0xFE}), stage counts
 *        {7,9,8,5,8,12,11,7,0}, offsets {0,0,0,0,0,0,4,8,10}, and
 *        base_bb[5]={0,1,5,13,29} with bb_code=(base_bb[bb/6]<<3)+(bb%6) up to
 *        bb=22 (lut[0]=0xA000, lut[79]=0xFE6C; allocate >=41 uint32s because
 *        gen_rx_gain_table writes idx=80 before breaking on bb>22).
 *      - wr_rx_gain_mem() writes indices 80..159 via g_phyFuns[0x2C/4]
 *        (0x400381D8) with nominal mid-scale DCO (dc_i=0x105, dc_q=0x0D5):
 *          w0 = (entry << 17) + (dc_q << 8) + 0x80
 *          w1 = (dc_i  << 22) + (0x100 << 13)
 *      - Trailing AGC limits from set_rx_gain_table():
 *          0x6001C02C[14:8]  = 79  (max_idx; observed agc=xxC04F00)
 *          0x6001C13C[24:18] = 76
 *          0x6001C0A4[21:15] = 79
 *      - Impact vs unloaded LUT: adjacent_diffs rose from ~2310-2343 to
 *        ~3506-3568/4096, AC noise span widened from ~5-8 to ~14-20 LSB, and
 *        Q_dc stepped monotonically with gain (-47 @ g=0 to +39 @ g=79).
 *
 *   7. PBUS force-mode ROM bug & RX chain bring-up (CRITICAL!):
 *      - ROM pbus_dbg (0x40035964, called by ROM pbus_op 0x40035b6c) checks
 *        SYS_WIFI_BB_CFG_REG (0x6002600C) bit 1 and SKIPS clearing bit 27 of
 *        0x6000610C when bit 1 is set. Under bbcfg=0x10000002, ROM pbus_op()
 *        leaves 0x6000610C bit 27 = 1, silently blocking every pbus_wr() so
 *        pbus(1,1) stays 0x000 (RX powered off, fe_0c0=0x30000013, static data).
 *      - Espressif fixed this in RAM via phy_pbus.o:ram_pbus_force_mode(1),
 *        which UNCONDITIONALLY clears 0x6000610C bit 27 and sets 0x60006104
 *        bit 0. Once cleared, PBUS writes update readback registers
 *        0x60006118..0x60006124 immediately.
 *      - With PBUS forced open, write RX enable & nominal DCO words:
 *          pbus(4,2)=0, pbus(5,1)=0, pbus(0,1)=0x184, pbus(1,1)=0x189,
 *          pbus(1,2)=0x068, DCO={0x105, 0x0d5, 0x100, 0x100}.
 *      - Enable BOTH RX clock paths:
 *          ROM_SET_RXCLK_EN(1) (0x40005f10 -> sets 0x60006110 bits [15:14])
 *          ROM_FE_RXCLK_CFG(1) (0x40035dc4 -> sets 0x60006100 bits 17 & 20)
 *        (0x600060c0 enters live ADC mode: 0xF1E70C13.)
 *      - Closing PBUS with ram_pbus_force_mode(0) sets 0x6000610C bit 27,
 *        clears 0x60006104 bit 0, and (when bbcfg & 2) resets 0x6001c02c gain
 *        to 50 (0x32) and clears bit 23. Always re-apply ROM_RX_GAIN_FORCE()
 *        AFTER closing PBUS.
 *
 *   8. SRAM bank ownership & esp32fun IRAM collision (0x600C101C):
 *      On ESP32-S3, IRAM = DRAM + 0x006F0000:
 *      - Bank 2 (own=4) maps 0x3FCD0000..0x3FCDFFFF <-> IRAM 0x403C0000..0x403CFFFF.
 *        Under esp32fun, firmware `.text` is linked at 0x403C8700, so granting
 *        own=4 + RUN=1 locks the CPU's own code bank (trap / IllegalInstruction).
 *      - Bank 1 (own=2) maps 0x3FCC0000..0x3FCCFFFF <-> IRAM 0x403B0000..0x403BFFFF,
 *        which is free under esp32fun and captures cleanly (done=1, 4096/4096).
 *
 *   9. Sample word format (DUMP_LANE_REG = 0x000C2040) & DC offset removal:
 *      Each 32-bit word packs two 10-bit two's-complement samples:
 *        I = bits [9:0]    (sign-extend from bit 9)
 *        Q = bits [19:10]  (sign-extend from bit 19)
 *      Bits [27:20] echo the active RX gain index (e.g. 0x41=65, 0x4F=79, 0x00=0).
 *      Verified idle live output with 80-entry LUT:
 *        g=65: adj_diffs=3506 dc=(-308,   9) I_span=18 Q_span=17
 *        g=79: adj_diffs=3563 dc=(-258,  39) I_span=14 Q_span=20
 *        g=20: adj_diffs=3526 dc=(-280, -33) I_span=20 Q_span=17
 *        g=0 : adj_diffs=3568 dc=(-260, -47) I_span=17 Q_span=19
 *
 * NEXT STEPS FOR FULL SDR RECEIVER (BEYOND THIS BRING-UP PROBE)
 * ------------------------------------------------------------
 *   1. RF sensitivity & multi-channel verification:
 *      Transmit a known 2412 MHz (ch 1) packet or CW tone from a second board
 *      and confirm amplitude rises well above the ~14-20 LSB idle floor, then
 *      verify tune_rfpll_mhz() across channels 1-13 (2412..2472 MHz) and
 *      sample reg 12 once per read (or call rfpll_cap_correct() for tracking).
 *
 *   2. Hardware RX DC offset calibration (center I_dc near 0):
 *      Nominal uncalibrated DCO (0x105, 0x0D5) leaves I_dc around -258..-308
 *      (~200 LSB headroom to -512). Port phy_rx_cal.o:pbus_rx_dco_cal_1step()
 *      (or calibrate per RFRX stage before wr_rx_gain_mem) to maximize full
 *      10-bit dynamic range and avoid clipping on strong signals.
 *
 *   3. Optional modem/PBUS completion & sample rate tuning:
 *      Port phy_pbus.o:set_pbus_mem() + phy_reg.o:ram_set_pbus_reg(),
 *      phy_reg.o:rx_11b_opt(1), optional ram_enable_wifi_agc(), and adjust
 *      WDEV rate divider bits [16:15] in DUMP_CTRL_REG (0x60033d5c) for your
 *      downstream DSP sample rate.
 *
 * BUILD (ESP32fun)
 * ----------------
 *   python <esp32fun>/tools/esp32fun.py build --chip esp32s3 --project <dir>
 *   esptool --chip esp32s3 -p PORT -b 460800 write_flash 0x0 build/firmware.bin
 *   # open USB Serial/JTAG at 115200 8N1
 *
 * PROVENANCE SUMMARY
 * ------------------
 * - ESP-IDF soc/syscon_reg.h, soc/system_reg.h, soc/rtc_cntl_reg.h, phy_init.c
 * - ESP-IDF esp32s3/phy_multiple_init_data.bin (Entry 0 at bytes 176..303)
 * - Espressif libphy.a (ESP32-S3):
 *     phy_api.o     : phy_bbpll_en_usb, phy_force_rx_gain
 *     phy_basic.o   : rom_set_chan_reg, set_adc_rand
 *     phy_debug.o   : pbus_print, phy_reg_check
 *     phy_feature.o : phy_chan_dump_cfg (0x6001cd0c = 0x117)
 *     phy_hw_freq.o : set_chan_freq_hw_init, set_chan_freq_sw_start, wr_rf_freq_mem
 *     phy_i2c.o     : i2c_bbpll_set, phy_get_i2c_data, ram_phy_i2c_init1,
 *                     phy_i2c_init2, bias_reg_set
 *     phy_init.o    : register_chipv7_phy, register_chipv7_phy_init_param,
 *                     rf_init, bb_init, ram_phy_wakeup_init, rom_phy_xpd_rf
 *     phy_pbus.o    : ram_pbus_force_mode, set_pbus_mem
 *     phy_reg.o     : phy_wifi_enable_set, ram_agc_reg_init, ram_bb_reg_init,
 *                     ram_set_pbus_reg, rx_11b_opt
 *     phy_rfpll.o   : rfpll_set_freq, write_rfpll_sdm, set_rfpll_freq,
 *                     restart_cal, wait_rfpll_cal_end, read_pll_cap,
 *                     ram_write_pll_cap, rfpll_cap_init_cal, rfpll_cap_correct
 *     phy_rx_gain.o : gen_rx_gain_table, wr_rx_gain_mem, set_rx_gain_table
 * - NoModem/esp-sdr, h0m3us3r/eSpDR, LORA32 INFO19 receiver.c (WDEV dump regs)
 * - ESP32-S3 rev v0.2 Boot ROM entry points (0x40005e2c..0x4000642c, 0x40035xxx)
 * ============================================================================
 */
#include <esp32fun.h>
#include <stdint.h>

extern void fun_usb_flush(void);
#define PR(...)  do { fun_printf(__VA_ARGS__); fun_usb_flush(); } while (0)

/* ----------------------------------------------------------------------------
 * System, clock, power & RTC registers
 * -------------------------------------------------------------------------- */
#define SYS_SYSCLK_CONF_REG  0x600C0060u  /* [11:10] SOC_CLK_SEL (1 = PLL_CLK) */
#define SYS_WIFI_BB_CFG_REG  0x6002600Cu  /* BIT(1): Wi-Fi BB/AGC enable       */
#define SYS_WIFI_CFG2_REG    0x60026010u  /* BIT(17): rx_11b_opt modem cfg     */
#define SYS_WIFI_CLK_REG     0x60026014u  /* SYSCON_WIFI_CLK_EN_REG            */
#define SYS_WIFI_RST_REG     0x60026018u  /* SYSCON_WIFI_RST_EN_REG            */
#define RTC_OPTIONS0_REG     0x60008000u
#define RTC_ANA_CONF_REG     0x60008034u
#define RTC_CLK_CONF_REG     0x60008074u
#define RTC_DIG_PWC_REG      0x60008090u  /* BIT(17): Wi-Fi domain power-down  */
#define RTC_DIG_ISO_REG      0x60008094u  /* BIT(28): Wi-Fi domain isolation   */

#define CLK_WIFI_BT_COMMON   0x0078078Fu  /* Common FE/SYSCON/MAC clocks       */
#define CLK_WDEV_EN_BIT      (1u << 6)    /* Clocks WDEV dump regs 0x60033dxx  */

/* ----------------------------------------------------------------------------
 * Internal analog I2C master (CI2C) & analog register blocks
 * -------------------------------------------------------------------------- */
#define CI2C_BASE            0x6000E000u  /* +0 = host 0, +4 = host 1          */
#define CI2C_BUSY            (1u << 25)
#define CI2C_RST_REG         0x6000E130u  /* BIT(17): pulsed during PHY init   */
#define CI2C_CLK_DIV_REG     0x6000E048u  /* [16:4] = 0x1fe00                  */
#define ROM_I2C_READREG      0x40005CD0u

#define BLK_RFPLL            0x62u        /* Host 1                            */
#define BLK_RFSDM            0x63u        /* Host 1                            */
#define BLK_BBPLL            0x66u        /* Host 0                            */
#define BLK_BBTOP            0x67u        /* Host 0                            */
#define BLK_BIAS             0x6Au        /* Host 0                            */

/* ----------------------------------------------------------------------------
 * Analog front-end (FE), PBUS, baseband & AGC registers
 * -------------------------------------------------------------------------- */
#define REG_FE_ADC_STATUS    0x600060C0u  /* 0x30000013 idle, 0xF1E0F013/FE1F0C13 live */
#define REG_FE_RXCLK_CTRL    0x60006100u  /* Bits 17 & 20 set by 0x40035dc4(1) */
#define REG_PBUS_CTRL        0x60006104u  /* BIT(0): SW force enable; [16:2] cmd */
#define REG_PBUS_MODE        0x6000610Cu  /* BIT(27): 0 = SW force, 1 = HW     */
#define REG_FE_TXRX_CTRL     0x60006110u  /* [15:14] RXCLK; [11:8] force off   */
#define REG_PBUS_RB0         0x60006118u  /* PBUS readback bus 0..1            */
#define REG_PBUS_RB1         0x6000611Cu  /* PBUS readback bus 1..2            */
#define REG_PBUS_RB2         0x60006120u  /* PBUS readback bus 3..4            */
#define REG_PBUS_RB3         0x60006124u  /* PBUS readback bus 4..5            */

#define REG_AGC_FORCE        0x6001C02Cu  /* [31:24] gain, BIT(23) force en    */
#define REG_BB_C400          0x6001C400u  /* |= 0x6000 per ram_bb_reg_init     */
#define REG_BB_CC48          0x6001CC48u  /* = 0x170433af per ram_bb_reg_init  */
#define REG_BB_TOP           0x6001CD0Cu  /* = 0x117 per phy_chan_dump_cfg     */

/* ----------------------------------------------------------------------------
 * WDEV hardware dump engine & internal SRAM Bank 1 capture buffer
 * -------------------------------------------------------------------------- */
#define DUMP_CTRL_REG        0x60033D5Cu  /* BIT(31) en, BIT(19) trig, BIT(18) done */
#define DUMP_LANE_REG        0x60033D90u  /* 0x000c2040: packed 10-bit I/Q + gain   */
#define SRAM_OWNER_REG       0x600C101Cu  /* Low nibble grants bank ownership       */
#define IQ_BANK              0x3FCC0000u  /* Bank 1 (IRAM 0x403B0000, free)         */
#define IQ_AC_BANK           0x3FCC4000u  /* Scratch bank for DC-removed int16 I/Q  */
#define IQ_BANK_OWNER_MASK   2u           /* Own Bank 1 (NOT 4 = CPU `.text` bank!) */
#define BANK_WORDS           4096u
#define SENTINEL             0xA5A0055Au

/* ----------------------------------------------------------------------------
 * ESP32-S3 rev v0.2 Boot ROM entry points & g_phyFuns pointer
 * -------------------------------------------------------------------------- */
#define ROM_I2CMST_REG_INIT  0x40006000u
#define ROM_FE_REG_INIT      0x40006018u
#define ROM_AGC_REG_INIT     0x40006024u
#define ROM_BB_REG_INIT      0x40006030u
#define ROM_SET_RXCLK_EN     0x40005F10u  /* Sets 0x60006110 bits [15:14]      */
#define ROM_FE_RXCLK_CFG     0x40035DC4u  /* Sets 0x60006100 bits 17 & 20      */
#define ROM_PHY_BBPLL_CAL    0x4000630Cu
#define ROM_PHY_PARAM_ADDR   0x40006324u
#define ROM_PHY_REG_INIT     0x40006330u
#define ROM_PHY_WAKEUP_INIT  0x40006348u
#define ROM_RX_GAIN_FORCE    0x4000642Cu
#define ROM_PBUS_RD_IMPL     0x40035B28u
#define ROM_PBUS_DCO_IMPL    0x40035D60u
#define G_PHY_FUNS_PTR_ADDR  0x3FCEF3D4u  /* Holds pointer to ROM g_phyFuns[]  */

typedef void     (*rom_void_t)(void);
typedef void     (*rom_u32_t)(unsigned);
typedef void     (*rom_param_t)(void *);
typedef void     (*rom_gain_t)(unsigned, unsigned);
typedef unsigned (*rom_i2c_rd_t)(unsigned, unsigned, unsigned);
typedef void     (*pbus_wr_t)(unsigned, unsigned, unsigned);
typedef unsigned (*pbus_rd_t)(unsigned, unsigned);
typedef void     (*pbus_dco_t)(const uint16_t *);

/* ----------------------------------------------------------------------------
 * CI2C helpers: blocks 0x62..0x64 sit on host 1 (RF); all others on host 0.
 * -------------------------------------------------------------------------- */
static unsigned ci2c_host(unsigned blk)
{
    return (blk >= 0x62u && blk <= 0x64u) ? 1u : 0u;
}

static void ci2c_w(unsigned blk, unsigned reg, unsigned data)
{
    volatile unsigned *p =
        (volatile unsigned *)(uintptr_t)(CI2C_BASE + 4u * ci2c_host(blk));
    /* CMD=0x05 (write), bits[23:16]=data, bits[15:8]=reg, bits[7:0]=block */
    *p = 0x05000000u | ((data & 0xffu) << 16) | ((reg & 0xffu) << 8) | (blk & 0xffu);
    for (unsigned i = 0; i < 1000000u; i++) {
        if (!(*p & CI2C_BUSY))
            break;
    }
}

static unsigned ci2c_r(unsigned blk, unsigned reg)
{
    return ((rom_i2c_rd_t)ROM_I2C_READREG)(blk, ci2c_host(blk), reg);
}

static unsigned ci2c_wmask(unsigned blk, unsigned reg, unsigned msb,
                           unsigned shift, unsigned val)
{
    unsigned old   = ci2c_r(blk, reg);
    unsigned field = ((1u << (msb - shift + 1u)) - 1u) << shift;
    unsigned nw    = (old & ~field) | ((val << shift) & field);
    ci2c_w(blk, reg, nw);
    return nw;
}

/* ----------------------------------------------------------------------------
 * RFPLL fractional-N SDM divider calculation for 40 MHz XTAL.
 * Matches libphy phy_rfpll.o:rfpll_set_freq(freq_mhz, xtal_type=0, offset=0):
 *   d  = 40 * 3000 = 120000
 *   x  = (4000 * mhz) - 32 * d   (4000 * 2412 = 9648000 -> x = 5808000)
 *   b[0] = 48 (0x30), b[1] = 102 (0x66), b[2] = 102 (0x66) for ch 1 (2412 MHz).
 * -------------------------------------------------------------------------- */
static void sdm_digits(unsigned mhz, unsigned char b[3])
{
    int d  = 40 * 3000;
    int x  = (int)(4000u * mhz) - 32 * d;
    int q0 = x / d;
    b[0] = (unsigned char)q0;
    int a8 = (int)((unsigned)(x - (q0 & 0xff) * d) << 8);
    int q1 = a8 / d;
    b[1] = (unsigned char)q1;
    int q2 = (int)((unsigned)(a8 - (q1 & 0xff) * d) << 8) / d;
    b[2] = (unsigned char)q2;
}

/* ----------------------------------------------------------------------------
 * Translate esp-idf Entry 0 PHY init data (128 bytes) into the 1024-byte
 * internal `phy_param` layout expected by ROM_PHY_PARAM_ADDR / ROM_PHY_REG_INIT
 * (exact field mapping from libphy phy_init.o:register_chipv7_phy_init_param).
 * -------------------------------------------------------------------------- */
static void build_phy_param(unsigned char phy_param[1024], unsigned chan)
{
    static const unsigned char init_data_0[128] = {
        0x00, 0x00, 0x50, 0x50, 0x50, 0x4c, 0x4c, 0x48,
        0x4c, 0x48, 0x48, 0x44, 0x4a, 0x46, 0x46, 0x42,
        0x00, 0xff, 0x01, 0x46, 0x46, 0x46, 0x46, 0x46,
        0x46, 0x46, 0x46, 0x46, 0x46, 0x46, 0x46, 0x46,
        0xff, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40,
        0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0xff, 0x40,
        0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40,
        0x40, 0x40, 0x40, 0x40, 0xff, 0x40, 0x40, 0x40,
        0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01, 0x5d
    };
    for (unsigned i = 0; i < 1024u; i++)
        phy_param[i] = 0u;
    phy_param[242] = init_data_0[0];
    phy_param[243] = init_data_0[1];
    for (unsigned i = 0; i < 14u; i++)
        phy_param[244u + i] = init_data_0[2u + i];
    phy_param[260] = init_data_0[18];
    for (unsigned i = 0; i < 9u; i++)
        phy_param[0x105u + i] = init_data_0[61u + i];
    phy_param[0x118] = init_data_0[71];
    phy_param[0x119] = init_data_0[70];
    phy_param[0x11a] = init_data_0[72];
    phy_param[0x11c] = init_data_0[74];
    phy_param[0x11d] = init_data_0[73] & 0x7fu;
    phy_param[0x11e] = init_data_0[75];
    phy_param[0x11f] = init_data_0[76];
    phy_param[0x1f2] = (unsigned char)chan;

    /* Populate phy_param[189..208] per phy_i2c.o:phy_get_i2c_data() (phy_param[0x20d]=0).
     * Consumed by ROM phy_i2c_init1 (0x40037600) during ROM_PHY_WAKEUP_INIT():
     *   [189..198] -> 0x6B regs {1,2,3,4,5,6,7,8,10,11}
     *   [199..204] -> 0x62 regs {3,8,10,9,4,0}  (RFPLL analog trim)
     *   [205]      -> 0x63 reg  {1}             (RFSDM)
     *   [206..207] -> 0x64 regs {8,4}
     *   [208]      -> 0x67 reg  {2}             (BBTOP) */
    static const unsigned char i2c_init_data[20] = {
        0x1Bu, 0x77u, 0x08u, 0xA4u, 0x0Au, 0x08u, 0x5Fu, 0x0Au, 0x74u, 0x05u,
        0x7Fu, 0x00u, 0xF0u, 0x02u, 0x3Fu, 0xA8u, 0xF3u, 0x91u, 0x44u, 0x26u
    };
    for (unsigned i = 0; i < 20u; i++)
        phy_param[189u + i] = i2c_init_data[i];
}

/* ----------------------------------------------------------------------------
 * PBUS force-mode switch matching libphy phy_pbus.o:ram_pbus_force_mode().
 *
 * IMPORTANT SILICON/ROM WORKAROUND:
 *   The ROM implementation at 0x40035964 checks (SYS_WIFI_BB_CFG_REG & 2) and
 *   skips clearing BIT(27) of REG_PBUS_MODE (0x6000610C) when bit 1 is set,
 *   which silently blocks all pbus_wr() calls. Clearing BIT(27) unconditionally
 *   enables SW writes so RX power-up and DCO writes actually reach the RF/BB.
 *
 *   Closing (en=0) hands PBUS back to HW and resets REG_AGC_FORCE to gain 50
 *   (0x32) with BIT(23) cleared whenever (SYS_WIFI_BB_CFG_REG & 2) is set.
 * -------------------------------------------------------------------------- */
static void ram_pbus_force_mode(unsigned en)
{
    volatile unsigned *fe_10c = (volatile unsigned *)REG_PBUS_MODE;
    volatile unsigned *fe_104 = (volatile unsigned *)REG_PBUS_CTRL;
    if (en) {
        *fe_10c &= ~0x08000000u;  /* BIT(27)=0: unlock SW PBUS control */
        *fe_104 |= 1u;            /* BIT(0)=1 : enable SW force mode   */
    } else {
        *fe_104 &= ~1u;           /* BIT(0)=0 : disable SW force mode  */
        *fe_10c |= 0x08000000u;   /* BIT(27)=1: return PBUS to HW      */
        if (*(volatile unsigned *)SYS_WIFI_BB_CFG_REG & 2u) {
            Delay_Us(1u);
            volatile unsigned *agc = (volatile unsigned *)REG_AGC_FORCE;
            *agc = (*agc & 0x00ffffffu) | 0x32000000u;  /* default gain = 50 */
            *agc |= 0x00800000u;
            Delay_Us(2u);
            *agc &= ~0x00800000u;
        }
    }
}

/* ----------------------------------------------------------------------------
 * Configure RFPLL to `mhz` (tested at 2412 MHz = Wi-Fi channel 1).
 * Sequence combines phy_i2c.o:phy_i2c_init2 + phy_rfpll.o:set_rfpll_freq,
 * write_rfpll_sdm, restart_cal, and wait_rfpll_cal_end.
 * -------------------------------------------------------------------------- */
/* Read 9-bit RFPLL VCO cap code per phy_rfpll.o:read_pll_cap(). */
static uint16_t read_pll_cap(void)
{
    unsigned lo = ci2c_r(BLK_RFPLL, 5u) & 0xffu;
    unsigned hi = (ci2c_r(BLK_RFPLL, 7u) >> 2) & 1u;  /* BIT(2) of reg 7 */
    return (uint16_t)((hi << 8) | lo);
}

/* Write 9-bit RFPLL VCO cap code per phy_rfpll.o:ram_write_pll_cap(). */
static void write_pll_cap(uint16_t cap)
{
    ci2c_w(BLK_RFPLL, 1u, cap & 0xffu);
    ci2c_wmask(BLK_RFPLL, 2u, 4u, 4u, (cap >> 8) & 1u);
}

/* Fine-center the RFPLL cap code around the auto-cal result, matching
 * phy_rfpll.o:rfpll_cap_init_cal(). Returns (cap0 << 16) | final_cap. */
static unsigned rfpll_cap_init_cal(void)
{
    uint16_t cap0 = read_pll_cap();
    ci2c_wmask(BLK_RFPLL, 11u, 6u, 6u, 1u);  /* override cap via reg1 / reg2[4] */

    uint16_t sum = 0u;
    unsigned cnt = 0u;
    for (unsigned pass = 0u; pass < 2u; pass++) {
        for (uint16_t d = 1u; d <= 10u; d++) {
            /* pass 0 scans cap0, cap0-1, ..., cap0-9; pass 1 scans cap0+1..cap0+10 */
            uint16_t c = (pass == 0u) ? (uint16_t)(cap0 + 1u - d) : (uint16_t)(cap0 + d);
            write_pll_cap(c);
            Delay_Us(5u);
            unsigned st = (ci2c_r(BLK_RFPLL, 12u) >> 2) & 3u;
            if (st == 0u) {
                sum = (uint16_t)(sum + c);
                cnt++;
            } else if (cnt != 0u) {
                break;
            }
        }
    }
    uint16_t final_cap = (cnt != 0u) ? (uint16_t)(sum / cnt) : cap0;
    write_pll_cap(final_cap);
    Delay_Us(5u);
    return ((unsigned)cap0 << 16) | final_cap;
}

static void tune_rfpll_mhz(unsigned mhz, unsigned char sdm[3],
                           int *poll_iters_out, unsigned *cap_out)
{
    sdm_digits(mhz, sdm);

    /* Defaults from phy_i2c.o:phy_i2c_init2 */
    ci2c_w(BLK_RFPLL, 0u,  0xA8u);
    ci2c_w(BLK_RFPLL, 11u, 0x48u);
    ci2c_w(BLK_RFPLL, 2u,  0x88u);

    /* Clear calibration/override bits per phy_rfpll.o:set_rfpll_freq */
    ci2c_wmask(BLK_RFPLL, 11u, 6u, 6u, 0u);
    ci2c_wmask(BLK_RFPLL, 2u,  7u, 7u, 0u);

    /* Load fractional-N SDM word per phy_rfpll.o:write_rfpll_sdm */
    ci2c_w(BLK_RFSDM, 0u, 0x07u);
    ci2c_w(BLK_RFSDM, 3u, sdm[0]);
    ci2c_w(BLK_RFSDM, 4u, sdm[1]);
    ci2c_w(BLK_RFSDM, 5u, sdm[2]);
    ci2c_w(BLK_RFSDM, 0u, 0x17u);

    /* Trigger PLL cal via bitfield toggles per phy_rfpll.o:restart_cal */
    ci2c_wmask(BLK_RFPLL, 0u, 6u, 6u, 1u);
    ci2c_wmask(BLK_RFPLL, 0u, 5u, 5u, 0u);
    ci2c_wmask(BLK_RFPLL, 0u, 5u, 5u, 1u);
    ci2c_wmask(BLK_RFPLL, 0u, 6u, 6u, 0u);

    /* Delay before polling reg 7 bit 1 per phy_rfpll.o:wait_rfpll_cal_end */
    int i;
    for (i = 0; i < 100; i++) {
        Delay_Us(20u);
        if ((ci2c_r(BLK_RFPLL, 7u) >> 1) & 1u)
            break;
    }
    *poll_iters_out = i;
    *cap_out = rfpll_cap_init_cal();
}

/* ----------------------------------------------------------------------------
 * Power up the analog RX chain via PBUS, enable both FE RX clock domains,
 * verify PBUS readback, then return PBUS to HW mode.
 * Caller must re-force RX gain AFTER this returns because closing PBUS
 * resets REG_AGC_FORCE to gain 50 and clears BIT(23).
 * -------------------------------------------------------------------------- */
/* ----------------------------------------------------------------------------
 * Build and load the 80-entry Wi-Fi RX gain LUT into hardware gain memory via
 * g_phyFuns[0x2C/4], matching libphy phy_rx_gain.o:gen_rx_gain_table(),
 * wr_rx_gain_mem(), and the trailing AGC limit writes in set_rx_gain_table().
 *
 * Uses nominal mid-scale DCO values (I=0x105, Q=0x0D5) instead of 0x000 so
 * uncalibrated entries do not drive the analog RX DC DAC to the rail.
 * -------------------------------------------------------------------------- */
typedef void (*wr_gain_mem_t)(unsigned, unsigned, unsigned);

static void load_wifi_rx_gain_table(void)
{
    static const uint16_t base_bb[5]   = { 0u, 1u, 5u, 13u, 29u };
    static const uint8_t  rfrx_wifi[9] = {
        0xA0u, 0x84u, 0x86u, 0xE2u, 0xE8u, 0xD0u, 0xF4u, 0xF8u, 0xFEu
    };
    static const uint8_t  cnt_wifi[9]  = { 7u, 9u, 8u, 5u, 8u, 12u, 11u, 7u, 0u };
    static const uint8_t  off_wifi[9]  = { 0u, 0u, 0u, 0u, 0u,  0u,  4u, 8u, 10u };

    const unsigned *funs = *(const unsigned * const *)G_PHY_FUNS_PTR_ADDR;
    if (!funs || !funs[0x2Cu / 4u]) {
        PR("[RXG] ERROR: g_phyFuns[0x2C] unavailable\n");
        return;
    }
    wr_gain_mem_t wr_mem = (wr_gain_mem_t)(uintptr_t)funs[0x2Cu / 4u];

    /* gen_rx_gain_table() writes entry idx=80 right before breaking on bb>22,
     * so size the packed buffer at 44 words (88 halfwords) for headroom. */
    uint32_t table[44];
    for (unsigned i = 0; i < 44u; i++)
        table[i] = 0u;

    uint8_t stage  = 0u;
    uint8_t cur_bb = off_wifi[0];
    uint8_t idx    = 0u;
    uint8_t max_idx = 0u;
    for (;;) {
        while (stage < 8u &&
               cur_bb == (uint8_t)(cnt_wifi[stage] + off_wifi[stage])) {
            do {
                stage++;
                cur_bb = off_wifi[stage];
            } while (cnt_wifi[stage] == 0u && stage < 8u);
        }
        uint8_t  q       = (uint8_t)(cur_bb / 6u);
        uint8_t  r       = (uint8_t)(cur_bb % 6u);
        uint16_t bb_code = (uint16_t)((base_bb[q] << 3) + r);
        uint16_t entry   = (uint16_t)(((uint16_t)rfrx_wifi[stage] << 8) | bb_code);

        if ((idx & 1u) == 0u)
            table[idx >> 1] = entry;
        else
            table[idx >> 1] += ((uint32_t)entry << 16);

        if (cur_bb > 22u) {
            max_idx = (idx > 79u) ? 79u : idx;
            break;
        }
        cur_bb++;
        idx++;
        if (idx == 127u) {
            max_idx = 79u;
            break;
        }
    }

    /* wr_rx_gain_mem() for Wi-Fi (base_idx=80, count=max_idx+1=80) */
    const unsigned dc_i = 0x105u;
    const unsigned dc_q = 0x0D5u;
    unsigned rfrx_idx = 0u;
    unsigned count = (unsigned)max_idx + 1u;
    for (unsigned i = 0u; i < count; i++) {
        uint16_t entry = (i & 1u)
            ? (uint16_t)(table[i >> 1] >> 16)
            : (uint16_t)(table[i >> 1] & 0xFFFFu);
        if (rfrx_idx < 8u &&
            (entry & 0xFF00u) != ((unsigned)rfrx_wifi[rfrx_idx] << 8)) {
            rfrx_idx++;
        }
        /* Bit packing verified against phy_rx_gain.o:wr_rx_gain_mem:
         *   w0: [31:25]=rfrx[6:0], [24:17]=bb_code, [16:8]=dc_q, [7:0]=0x80
         *   w1: [31]=0, [30:22]=dc_i, [21:13]=0x100, [12:2]=0 */
        unsigned w0 = ((unsigned)entry << 17) + (dc_q << 8) + 0x80u;
        unsigned w1 = (dc_i << 22) + (0x100u << 13);
        wr_mem(w0, w1, 80u + i);
    }

    /* Max gain index limits per phy_rx_gain.o:set_rx_gain_table */
    volatile unsigned *agc_c02c = (volatile unsigned *)REG_AGC_FORCE;
    volatile unsigned *agc_c13c = (volatile unsigned *)0x6001C13Cu;
    volatile unsigned *agc_c0a4 = (volatile unsigned *)0x6001C0A4u;
    *agc_c02c = (*agc_c02c & 0xFFFF80FFu) | ((max_idx & 0x7Fu) << 8);
    *agc_c13c = (*agc_c13c & 0xFE03FFFFu) | (76u << 18);
    *agc_c0a4 = (*agc_c0a4 & 0xFFC07FFFu) | ((max_idx & 0x7Fu) << 15);

    PR("[RXG] loaded %u Wi-Fi gain entries (wr_mem=%08X lut[0]=%04lX lut[%u]=%04lX max=%u)\n",
       count, (unsigned)funs[0x2Cu / 4u],
       table[0] & 0xFFFFu, max_idx,
       (max_idx & 1u) ? (table[max_idx >> 1] >> 16) : (table[max_idx >> 1] & 0xFFFFu),
       max_idx);
}

static void bring_up_rx_pbus(void)
{
    const unsigned *funs = *(const unsigned * const *)G_PHY_FUNS_PTR_ADDR;
    if (!funs) {
        PR("[RX] ERROR: g_phyFuns is NULL\n");
        return;
    }
    pbus_wr_t  pbus_wr  = (pbus_wr_t)(uintptr_t)funs[0x1A8u / 4u];
    pbus_rd_t  pbus_rd  = (pbus_rd_t)ROM_PBUS_RD_IMPL;
    pbus_dco_t pbus_dco = (pbus_dco_t)ROM_PBUS_DCO_IMPL;

    /* Force PBUS open (unconditionally clears 0x6000610C bit 27) */
    ram_pbus_force_mode(1u);

    /* Turn TX off and power on RX chain (matches ROM_PBUS_XPD_RX_ON + HW 1(2)) */
    pbus_wr(4u, 2u, 0u);       /* TX PA/DAC off        */
    pbus_wr(5u, 1u, 0u);       /* TX off               */
    pbus_wr(0u, 1u, 0x184u);   /* RX/shared analog on  */
    pbus_wr(1u, 1u, 0x189u);   /* RX front-end XPD on  */
    pbus_wr(1u, 2u, 0x068u);   /* Preserve HW 1(2) cfg */

    /* Load nominal mid-scale RX DC offset values (I/Q fine + coarse) */
    uint16_t dco[4] = { 0x105u, 0x0D5u, 0x100u, 0x100u };
    pbus_dco(dco);

    /* Enable both RX clock paths in FE registers 0x60006110 and 0x60006100 */
    ((rom_u32_t)ROM_SET_RXCLK_EN)(1u);   /* 0x60006110 |= 0xC000     */
    ((rom_u32_t)ROM_FE_RXCLK_CFG)(1u);   /* 0x60006100 bits 17 & 20  */
    Delay_Us(4000u);

    PR("[RX] pbus open: 0(1)=%03X 1(1)=%03X 1(2)=%03X 2(1)=%03X 3(1)=%03X fe_0c0=%08X\n",
       pbus_rd(0u, 1u), pbus_rd(1u, 1u), pbus_rd(1u, 2u),
       pbus_rd(2u, 1u), pbus_rd(3u, 1u),
       *(volatile unsigned *)REG_FE_ADC_STATUS);

    /* Return PBUS to HW mode (resets AGC gain to 50; caller re-forces gain) */
    ram_pbus_force_mode(0u);
    Delay_Us(4000u);
}

/* ----------------------------------------------------------------------------
 * Trigger one WDEV hardware dump of `words` 32-bit samples into SRAM Bank 1.
 * -------------------------------------------------------------------------- */
static int run_capture(unsigned words, volatile unsigned *bank)
{
    volatile unsigned *ctrl = (volatile unsigned *)DUMP_CTRL_REG;
    volatile unsigned *lane = (volatile unsigned *)DUMP_LANE_REG;
    volatile unsigned *own  = (volatile unsigned *)SRAM_OWNER_REG;

    for (unsigned i = 0; i < words; i++)
        bank[i] = SENTINEL;

    /* Grant SRAM Bank 1 (0x3FCC0000) to the dump engine (never Bank 2!) */
    unsigned saved = *own;
    *own  = (saved & ~0xfu) | IQ_BANK_OWNER_MASK;
    *ctrl = 0u;
    *lane = 0x000C2040u;  /* Packed 10-bit I [9:0], Q [19:10], gain [27:20] */

    /* Arm (BIT 31 + length), pulse start trigger (BIT 19), then wait BIT 18 */
    unsigned c = 0x80000000u | (words & 0x3fffu);
    *ctrl = c;
    *ctrl = c | (1u << 19);
    *ctrl = c;

    int done = 0;
    for (unsigned i = 0; i < 2000000u; i++) {
        if ((*ctrl & (1u << 18)) != 0u) {
            done = 1;
            break;
        }
    }
    *ctrl = 0u;
    *own  = saved;
    return done;
}

/* ----------------------------------------------------------------------------
 * Subtract per-capture integer DC offset from packed 10-bit signed I/Q words.
 * Output packs int16_t I in [15:0] and int16_t Q in [31:16].
 * -------------------------------------------------------------------------- */
static void remove_dc_offset(const volatile unsigned *raw_bank,
                             volatile unsigned *iq_ac_out,
                             unsigned words, int *i_dc_out, int *q_dc_out)
{
    int isum = 0, qsum = 0;
    for (unsigned i = 0; i < words; i++) {
        unsigned w = raw_bank[i];
        int ii = (int)(w & 0x3ffu);
        if (ii & 0x200)
            ii -= 1024;
        int qq = (int)((w >> 10) & 0x3ffu);
        if (qq & 0x200)
            qq -= 1024;
        isum += ii;
        qsum += qq;
    }
    int half = (int)(words >> 1);
    int i_dc = (isum >= 0) ? ((isum + half) / (int)words) : ((isum - half) / (int)words);
    int q_dc = (qsum >= 0) ? ((qsum + half) / (int)words) : ((qsum - half) / (int)words);
    for (unsigned i = 0; i < words; i++) {
        unsigned w = raw_bank[i];
        int ii = (int)(w & 0x3ffu);
        if (ii & 0x200)
            ii -= 1024;
        int qq = (int)((w >> 10) & 0x3ffu);
        if (qq & 0x200)
            qq -= 1024;
        int16_t iac = (int16_t)(ii - i_dc);
        int16_t qac = (int16_t)(qq - q_dc);
        iq_ac_out[i] = ((unsigned)(uint16_t)qac << 16) | (unsigned)(uint16_t)iac;
    }
    *i_dc_out = i_dc;
    *q_dc_out = q_dc;
}

static void print_iq_stats(const char *tag, volatile unsigned *bank,
                           volatile unsigned *iq_ac, unsigned words)
{
    unsigned changed = 0, diffs = 0;
    int i_dc = 0, q_dc = 0;
    remove_dc_offset(bank, iq_ac, words, &i_dc, &q_dc);
    int imin = 511, imax = -512, qmin = 511, qmax = -512;
    int isum = 0, qsum = 0;
    for (unsigned i = 0; i < words; i++) {
        unsigned w = bank[i];
        if (w != SENTINEL)
            changed++;
        if (i > 0u && w != bank[i - 1u])
            diffs++;
        unsigned p = iq_ac[i];
        int iac = (int)(int16_t)(p & 0xffffu);
        int qac = (int)(int16_t)(p >> 16);
        if (iac < imin) imin = iac;
        if (iac > imax) imax = iac;
        if (qac < qmin) qmin = qac;
        if (qac > qmax) qmax = qac;
        isum += iac;
        qsum += qac;
    }
    PR("[%s] non-sentinel=%u/%u adjacent_diffs=%u dc=(%d,%d)\n",
       tag, changed, words, diffs, i_dc, q_dc);
    PR("[%s] I_ac: min=%d max=%d span=%d avg=%d | Q_ac: min=%d max=%d span=%d avg=%d\n",
       tag, imin, imax, imax - imin, isum / (int)words,
       qmin, qmax, qmax - qmin, qsum / (int)words);
}

static void dump_status(const char *tag)
{
    PR("[%s] 0x67(0..3)=%02X,%02X,%02X,%02X fe_0c0=%08X fe_100=%08X 104=%08X 10c=%08X 110=%08X agc=%08X\n",
       tag,
       ci2c_r(BLK_BBTOP, 0u) & 0xffu, ci2c_r(BLK_BBTOP, 1u) & 0xffu,
       ci2c_r(BLK_BBTOP, 2u) & 0xffu, ci2c_r(BLK_BBTOP, 3u) & 0xffu,
       *(volatile unsigned *)REG_FE_ADC_STATUS,
       *(volatile unsigned *)REG_FE_RXCLK_CTRL,
       *(volatile unsigned *)REG_PBUS_CTRL,
       *(volatile unsigned *)REG_PBUS_MODE,
       *(volatile unsigned *)REG_FE_TXRX_CTRL,
       *(volatile unsigned *)REG_AGC_FORCE);
}

int main(void)
{
    static unsigned char phy_param[1024];
    volatile unsigned *bank  = (volatile unsigned *)IQ_BANK;
    volatile unsigned *iq_ac = (volatile unsigned *)IQ_AC_BANK;

    for (;;) {
        PR("\n=== funsdr-phy-probe: ESP32-S3 bare-metal Wi-Fi I/Q capture ===\n");

        /* STEP 1: Switch SoC clock to PLL (80 MHz APB) and enable Wi-Fi/WDEV clocks */
        *(volatile unsigned *)RTC_ANA_CONF_REG &= ~(1u << 18);
        *(volatile unsigned *)RTC_ANA_CONF_REG |= 0xF8400000u;
        *(volatile unsigned *)RTC_OPTIONS0_REG  = 0x1C008080u;
        *(volatile unsigned *)RTC_CLK_CONF_REG  = 0x30C8069Cu;

        unsigned sc_old = *(volatile unsigned *)SYS_SYSCLK_CONF_REG;
        if (((sc_old >> 10) & 3u) != 1u) {
            *(volatile unsigned *)SYS_SYSCLK_CONF_REG = (sc_old & ~0xFFFu) | (1u << 10);
        }
        *(volatile unsigned *)SYS_WIFI_CLK_REG    |= (CLK_WIFI_BT_COMMON | CLK_WDEV_EN_BIT);
        *(volatile unsigned *)SYS_WIFI_BB_CFG_REG |= 2u;       /* phy_wifi_enable_set(1) */
        *(volatile unsigned *)SYS_WIFI_CFG2_REG   |= 0x20000u; /* rx_11b_opt             */

        unsigned pwc = *(volatile unsigned *)RTC_DIG_PWC_REG;
        unsigned iso = *(volatile unsigned *)RTC_DIG_ISO_REG;
        if (pwc & (1u << 17))
            *(volatile unsigned *)RTC_DIG_PWC_REG = pwc & ~(1u << 17);
        if (iso & (1u << 28))
            *(volatile unsigned *)RTC_DIG_ISO_REG = iso & ~(1u << 28);

        /* STEP 2: CI2C init, BBPLL bias (keep reg 5 intact for USB!), & ROM PHY init */
        build_phy_param(phy_param, 1u);
        ((rom_void_t)ROM_I2CMST_REG_INIT)();
        *(volatile unsigned *)CI2C_RST_REG &= ~0x20000u;
        *(volatile unsigned *)CI2C_RST_REG |=  0x20000u;
        *(volatile unsigned *)CI2C_CLK_DIV_REG =
            (*(volatile unsigned *)CI2C_CLK_DIV_REG & 0xFFFE000Fu) | 0x0001FE00u;

        /* Save BBPLL regs 9/10 into phy_param[209..210] BEFORE ROM_PHY_BBPLL_CAL(0).
         * Do NOT clear BLK_BBPLL reg 5 bit 7 here or USB-Serial/JTAG dies! */
        ci2c_wmask(BLK_BBPLL, 9u,  3u, 2u, 3u);
        ci2c_wmask(BLK_BBPLL, 9u,  5u, 4u, 2u);
        ci2c_wmask(BLK_BBPLL, 10u, 1u, 0u, 1u);
        phy_param[209] = (unsigned char)(ci2c_r(BLK_BBPLL, 9u) & 0xffu);
        phy_param[210] = (unsigned char)(ci2c_r(BLK_BBPLL, 10u) & 0xffu);

        ((rom_param_t)ROM_PHY_PARAM_ADDR)(phy_param);
        ((rom_void_t)ROM_PHY_WAKEUP_INIT)();
        ((rom_void_t)ROM_PHY_REG_INIT)();
        ((rom_u32_t)ROM_PHY_BBPLL_CAL)(0u);
        ((rom_void_t)ROM_FE_REG_INIT)();
        ((rom_void_t)ROM_AGC_REG_INIT)();
        ((rom_void_t)ROM_BB_REG_INIT)();

        /* STEP 3: Tune RFPLL to 2412 MHz (Wi-Fi channel 1) */
        unsigned char sdm[3];
        int poll_iters = 0;
        unsigned cap_pair = 0u;
        tune_rfpll_mhz(2412u, sdm, &poll_iters, &cap_pair);
        PR("[RFPLL] sdm=%02X,%02X,%02X poll=%d/100 cap=%03X->%03X rfpll(7)=%02X(b1=%u) rfpll(12)=%02X(st=%u)\n",
           sdm[0], sdm[1], sdm[2], poll_iters,
           cap_pair >> 16, cap_pair & 0xFFFFu,
           ci2c_r(BLK_RFPLL, 7u) & 0xffu, (ci2c_r(BLK_RFPLL, 7u) >> 1) & 1u,
           ci2c_r(BLK_RFPLL, 12u) & 0xffu, (ci2c_r(BLK_RFPLL, 12u) >> 2) & 3u);
        PR("[RFPLL] r0..11=%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X bbpll(5,9,10)=%02X,%02X,%02X\n",
           ci2c_r(BLK_RFPLL, 0u) & 0xffu, ci2c_r(BLK_RFPLL, 1u) & 0xffu,
           ci2c_r(BLK_RFPLL, 2u) & 0xffu, ci2c_r(BLK_RFPLL, 3u) & 0xffu,
           ci2c_r(BLK_RFPLL, 4u) & 0xffu, ci2c_r(BLK_RFPLL, 5u) & 0xffu,
           ci2c_r(BLK_RFPLL, 6u) & 0xffu, ci2c_r(BLK_RFPLL, 7u) & 0xffu,
           ci2c_r(BLK_RFPLL, 8u) & 0xffu, ci2c_r(BLK_RFPLL, 9u) & 0xffu,
           ci2c_r(BLK_RFPLL, 10u) & 0xffu, ci2c_r(BLK_RFPLL, 11u) & 0xffu,
           ci2c_r(BLK_BBPLL, 5u) & 0xffu, ci2c_r(BLK_BBPLL, 9u) & 0xffu,
           ci2c_r(BLK_BBPLL, 10u) & 0xffu);

        /* STEP 4: Analog BBTOP (0x67), BIAS (0x6A), and BB/AGC register setup */
        *(volatile unsigned *)SYS_WIFI_BB_CFG_REG |= 2u;
        *(volatile unsigned *)SYS_WIFI_CFG2_REG   |= 0x20000u;
        *(volatile unsigned *)REG_BB_TOP           = 0x117u;
        *(volatile unsigned *)REG_BB_CC48          = 0x170433AFu;
        *(volatile unsigned *)REG_BB_C400         |= 0x6000u;

        /* BBTOP filter/bias settings (per phy_i2c.o:phy_i2c_init2; reg2 uses [2:1]=3) */
        ci2c_wmask(BLK_BBTOP, 2u, 2u, 1u, 3u);
        ci2c_w(BLK_BBTOP, 36u, 72u);  ci2c_w(BLK_BBTOP, 40u, 72u);
        ci2c_w(BLK_BBTOP, 37u,  8u);  ci2c_w(BLK_BBTOP, 41u,  8u);
        ci2c_w(BLK_BBTOP, 44u, 136u); ci2c_w(BLK_BBTOP, 48u, 136u);
        ci2c_w(BLK_BBTOP, 45u, 136u); ci2c_w(BLK_BBTOP, 49u, 136u);
        ci2c_w(BLK_BBTOP, 52u, 17u);  ci2c_w(BLK_BBTOP, 53u, 17u);
        ci2c_w(BLK_BBTOP, 54u,  0u);  ci2c_w(BLK_BBTOP, 55u,  0u);
        ci2c_w(BLK_BBTOP, 56u, 255u);

        /* Bias reference settings (per phy_i2c.o:bias_reg_set(1)) */
        ci2c_wmask(BLK_BIAS, 0u, 3u, 0u, 12u);
        ci2c_wmask(BLK_BIAS, 1u, 3u, 0u, 12u);
        ci2c_wmask(BLK_BIAS, 7u, 7u, 4u, 15u);

        *(volatile unsigned *)0x6001C0D0u =
            (*(volatile unsigned *)0x6001C0D0u & 0xFE01FFFFu) | 0x00A00000u;
        *(volatile unsigned *)0x60011848u =
            (*(volatile unsigned *)0x60011848u & 0xFF00FFFFu) | 0x00500000u;
        *(volatile unsigned *)0x6000607Cu |= 0x18001800u;
        *(volatile unsigned *)0x6001C080u &= ~1u;
        *(volatile unsigned *)0x6001C01Cu =
            (*(volatile unsigned *)0x6001C01Cu & 0xFF00FFFFu) | 0x00200000u;
        *(volatile unsigned *)0x6001C034u |= 0x80u;
        *(volatile unsigned *)REG_FE_TXRX_CTRL |= 0x01000000u;

        /* STEP 5: Load 80-entry RX gain LUT, force-open PBUS, enable RX + clocks, force gain */
        load_wifi_rx_gain_table();
        bring_up_rx_pbus();
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
        Delay_Us(4000u);
        dump_status("READY");

        int done = run_capture(BANK_WORDS, bank);
        PR("[CAP] g=65 done=%d words[0..3]: %08X %08X %08X %08X\n",
           done, bank[0], bank[1], bank[2], bank[3]);
        print_iq_stats("g65", bank, iq_ac, BANK_WORDS);

        /* STEP 6: Gain sweep sanity check (g=79, 20, 0), then restore 65 */
        static const unsigned gains[3] = { 79u, 20u, 0u };
        for (unsigned gi = 0; gi < 3u; gi++) {
            unsigned g = gains[gi];
            ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, g);
            ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, g);
            Delay_Us(2000u);
            int dg = run_capture(BANK_WORDS, bank);
            PR("[SWEEP] g=%u agc=%08X done=%d words[0..3]: %08X %08X %08X %08X\n",
               g, *(volatile unsigned *)REG_AGC_FORCE, dg,
               bank[0], bank[1], bank[2], bank[3]);
            print_iq_stats("sweep", bank, iq_ac, BANK_WORDS);
        }
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);

        Delay_Us(8000000u);
    }
    return 0;
}