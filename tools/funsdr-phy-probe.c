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
 *
 * BRING-UP PIPELINE & CRITICAL SILICON REQUIREMENTS
 * -------------------------------------------------
 *   1. SoC PLL clock switch (0x600C0060):
 *      ESP-ROM and esp32fun leave SYSTEM_SYSCLK_CONF_REG in XTAL mode
 *      (0x000A8001: SOC_CLK_SEL=0, PRE_DIV_CNT=1 -> 20 MHz CPU / 20 MHz APB).
 *      USB-Serial/JTAG already keeps the 480 MHz BBPLL running (for 48 MHz USB),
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
 *        0x007807CF enables WDEV while leaving BT clocks (bits 11,12,16,17 in
 *        the full 0x00FB9FCF mask) disabled.
 *      - 0x6002600C |= BIT(1) (from libphy phy_reg.o:phy_wifi_enable_set(1))
 *        gates baseband/AGC access (checked by phy_pbus.o:ram_pbus_force_mode).
 *      - 0x60026010 |= 0x20000 (from libphy phy_reg.o:rx_11b_opt).
 *
 *   3. phy_param translation & ROM init (phy_init.o / Boot ROM rev v0.2):
 *      - ROM_PHY_PARAM_ADDR takes the 1024-byte internal `phy_param` struct, NOT
 *        the raw 128-byte init file. Passing all-zeros makes rom_set_chan_reg
 *        (phy_basic.o) print `set_chan error! 0`. Below we translate Entry 0
 *        from esp-idf's phy_multiple_init_data.bin (bytes 176..303) using the
 *        exact offsets from phy_init.o:register_chipv7_phy_init_param, plus set
 *        phy_param[0x1f2] = 1 (channel 1).
 *      - Running PBUS/RXCLK before ROM_FE/AGC/BB_REG_INIT lets FE init see the
 *        active RX clocks; re-running PBUS/RXCLK after tuning keeps RX active.
 *
 *   4. BBPLL bias (block 0x66) & why reg5 is skipped:
 *      Per libphy phy_api.o:phy_bbpll_en_usb and phy_i2c.o:i2c_bbpll_set, when
 *      USB is active (phy_param[0x2a6] != 0), libphy skips writing BBPLL reg5
 *      because re-triggering BBPLL kills the active CPU/USB clock.
 *
 *   5. RFPLL tuning (blocks 0x62/0x63):
 *      Programs fractional-N SDM digits and triggers calibration (2412 MHz = ch1).
 *
 *   6. BB/AGC registers & PBUS gain-clobber ordering:
 *      - Call ROM_AGC_REG_INIT() immediately after ROM_FE_REG_INIT() without
 *        clobbering its arg1 register (sets 0x6001c0a4 = 0x00602346).
 *      - Apply 0x6001cd0c = 0x117 (phy_feature.o:phy_chan_dump_cfg), plus
 *        0x6001cc48 = 0x170433af and 0x6001c400 |= 0x6000 (ram_bb_reg_init).
 *      - CRITICAL ORDERING: Force gain + 1ms settle BEFORE prepare_rx_chain()
 *        so FE register 0x600060c0 enters live ADC mode (0xF1E0F013/0xFE1F0C13),
 *        then re-force gain AFTER prepare_rx_chain() because ROM_PBUS_WORKMODE()
 *        (phy_pbus.o:ram_pbus_force_mode) resets 0x6001c02c back to gain 50.
 *
 *   7. SRAM bank ownership & esp32fun IRAM collision (0x600C101C):
 *      On ESP32-S3, IRAM = DRAM + 0x006F0000:
 *      - Bank 2 (own=4) maps 0x3FCD0000..0x3FCDFFFF <-> IRAM 0x403C0000..0x403CFFFF.
 *        Under esp32fun, firmware `.text` is linked at 0x403C8700, so granting
 *        own=4 + RUN=1 locks the CPU's own code bank (IllegalInstruction / trap).
 *      - Bank 1 (own=2) maps 0x3FCC0000..0x3FCCFFFF <-> IRAM 0x403B0000..0x403BFFFF,
 *        which is free under esp32fun and captures cleanly (done=1, 4096/4096).
 *
 *   8. Sample word format (DUMP_LANE_REG = 0x000C2040) & DC offset removal:
 *      Each 32-bit word packs two 10-bit two's-complement samples:
 *        I = bits [9:0]    (sign-extend from bit 9)
 *        Q = bits [19:10]  (sign-extend from bit 19)
 *      Bits [27:20] echo the active RX gain index (e.g. 0x41=65, 0x14=20).
 *      Because libphy's hardware RX DC calibration (set_rx_gain_cal_dc /
 *      pbus_rx_dco_cal in phy_rx_cal.o) is skipped, raw captures carry a
 *      static DC offset that remove_dc_offset() subtracts per capture.
 *
 * NEXT STEPS FOR FULL SDR RECEIVER (BEYOND THIS BRING-UP PROBE)
 * ------------------------------------------------------------
 *   1. RF sensitivity & 80-entry RX gain LUT check:
 *      Transmit a known 2412 MHz (ch 1) packet or carrier from a second
 *      board and verify sample amplitude exceeds the ~8-10 LSB idle floor.
 *      Notice span stays ~8-10 LSB across gain=0..75 while DC mean shifts;
 *      if RF sensitivity is low, port the 80-entry RX gain table loader
 *      (phy_rx_gain.o:gen_rx_gain_table + wr_rx_gain_mem) or
 *      phy_reg.o:ram_enable_wifi_agc() from libphy.a (and optionally
 *      phy_rx_cal.o:pbus_rx_dco_cal_1step if large DC risks ADC clipping).
 *
 *   2. Channel tuning & baseband sample rate:
 *      Verify sdm_digits(freq_mhz) across channels 1-13 (2412..2472 MHz)
 *      and tune WDEV rate divider bits [16:15] in DUMP_CTRL_REG (0x60033d5c)
 *      to match your downstream DSP sample rate.
 *
 * BUILD (ESP32fun)
 * ---------------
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
 *     phy_basic.o   : rom_set_chan_reg
 *     phy_debug.o   : phy_reg_check (peripheral register windows)
 *     phy_feature.o : phy_chan_dump_cfg (0x6001cd0c = 0x117)
 *     phy_i2c.o     : i2c_bbpll_set
 *     phy_init.o    : register_chipv7_phy, register_chipv7_phy_init_param,
 *                     ram_phy_wakeup_init, rom_phy_xpd_rf
 *     phy_pbus.o    : ram_pbus_force_mode
 *     phy_reg.o     : phy_wifi_enable_set, ram_bb_reg_init, rx_11b_opt
 *     phy_rfpll.o   : chip_v7_set_chan / SDM tuning
 * - NoModem/esp-sdr, h0m3us3r/eSpDR, LORA32 INFO19 receiver.c (WDEV dump regs)
 * - ESP32-S3 rev v0.2 Boot ROM entry points (0x40005e2c..0x4000642c)
 * ============================================================================
 */

#include <esp32fun.h>
#include <stdint.h>

extern void fun_usb_flush(void);
#define PR(...)  do { fun_printf(__VA_ARGS__); fun_usb_flush(); } while (0)

/* ============================================================================
 * REGISTER / MEMORY MAP  (ESP32-S3)
 * ============================================================================ */

/* --- System & RTC Clocks / Power / Resets ------------------------------- */
#define SYS_CPU_PER_CONF_REG 0x600C0010u /* CPUPERIOD_SEL=0, PLL_FREQ_SEL=1  */
#define SYS_SYSCLK_CONF_REG  0x600C0060u /* SOC_CLK_SEL [11:10]: 0=XTAL 1=PLL*/
#define SYS_WIFI_BB_CFG_REG  0x6002600Cu /* BIT(1) from phy_wifi_enable_set  */
#define SYS_WIFI_CFG2_REG    0x60026010u /* BIT(17) from phy_reg.o:rx_11b_opt*/
#define SYS_WIFI_CLK_REG     0x60026014u /* SYSCON_WIFI_CLK_EN_REG (rst FFFCE030) */
#define SYS_WIFI_RST_REG     0x60026018u /* SYSCON_WIFI_RST_EN_REG (bit0 BB_RST)  */
#define RTC_DIG_PWC_REG      0x60008090u /* BIT(17) = RTC_CNTL_WIFI_FORCE_PD */
#define RTC_DIG_ISO_REG      0x60008094u /* BIT(28) = RTC_CNTL_WIFI_FORCE_ISO*/

/* WIFI_BT_COMMON (0x78078F) + BIT(6) (0x40) clocks WDEV without enabling BT */
#define CLK_WIFI_BT_COMMON   0x0078078Fu
#define CLK_WDEV_EN_BIT      (1u << 6)

/* --- chip-i2c master (analog register bridge) --------------------------- */
#define CI2C_BASE            0x6000E000u
#define CI2C_BUSY            (1u << 25)
#define ROM_I2C_READREG      0x40005cd0u /* u32 (blk, host, reg)             */

/* --- Analog / RF blocks (via chip-i2c) ---------------------------------- */
#define BLK_RFPLL            0x62u       /* RFPLL control / cap / cal-trigger*/
#define BLK_RFSDM            0x63u       /* RFPLL sigma-delta modulation word*/
#define BLK_LOSEL            0x65u       /* LO divider / RX frontend         */
#define BLK_BBPLL            0x66u       /* Baseband PLL (480 MHz)           */

/* --- Baseband / Front-End / AGC (direct APB) ---------------------------- */
#define REG_FE_BASE          0x60006000u /* Front-end base                   */
#define REG_AGC_FORCE        0x6001c02cu /* [31:24]=gain idx, bit23=force    */
#define REG_BB_C400          0x6001c400u /* |=0x6000 in ram_bb_reg_init      */
#define REG_BB_CC48          0x6001cc48u /* =0x170433af in ram_bb_reg_init   */
#define REG_BB_TOP           0x6001cd0cu /* =0x117 in phy_chan_dump_cfg      */

/* --- WDEV Dump Engine & SRAM Bank Ownership ----------------------------- */
#define DUMP_CTRL_REG        0x60033d5cu /* bit31 RUN, bit19 TRIG, bit18 DONE*/
#define DUMP_LANE_REG        0x60033d90u /* 0x000c2040 = lanes 0,1,2,3 (I/Q) */
#define SRAM_OWNER_REG       0x600c101cu /* [3:0]: bit1 (2)=Bank1 0x3FCC0000 */
#define IQ_BANK              0x3fcc0000u /* Bank 1 (0x3FCD0000 holds .text!) */
#define IQ_BANK_AC           0x3fcc4000u /* Bank 1 upper part to hold AC smp */
#define IQ_BANK_OWNER_MASK   2u          /* Grant Bank 1 (0x3FCC0000) to WDEV*/
#define BANK_WORDS           4096u
#define SENTINEL             0xa5a0055au

/* --- ESP32-S3 rev v0.2 Boot ROM entry points ---------------------------- */
#define ROM_I2CMST_REG_INIT  0x40006000u /* void  — init chip-i2c master     */
#define ROM_FE_REG_INIT      0x40006018u /* void  — front-end register init  */
#define ROM_AGC_REG_INIT     0x40006024u /* void  — AGC register init        */
#define ROM_BB_REG_INIT      0x40006030u /* void  — baseband register init   */
#define ROM_PBUS_WORKMODE    0x40005e2cu /* void  — PBUS work mode (clobbers AGC_FORCE!) */
#define ROM_PBUS_XPD_RX_ON   0x40005e44u /* u32   — power up RX path (1)     */
#define ROM_PBUS_XPD_TX_OFF  0x40005e50u /* void  — power down TX path       */
#define ROM_SET_RXCLK_EN     0x40005f10u /* u32   — RX sample clock enable(1)*/
#define ROM_PHY_BBPLL_CAL    0x4000630cu /* u32   — BBPLL calibration (0)    */
#define ROM_PHY_PARAM_ADDR   0x40006324u /* void* — register phy_param struct*/
#define ROM_PHY_REG_INIT     0x40006330u /* void  — ROM PHY register init    */
#define ROM_PHY_WAKEUP_INIT  0x40006348u /* void  — ROM PHY wakeup init      */
#define ROM_RX_GAIN_FORCE    0x4000642cu /* void  (manual, index)            */

typedef void     (*rom_void_t)(void);
typedef void     (*rom_u32_t)(unsigned);
typedef void     (*rom_param_t)(void *);
typedef void     (*rom_gain_t)(unsigned, unsigned);
typedef unsigned (*rom_i2c_rd_t)(unsigned, unsigned, unsigned);

/* ============================================================================
 * HELPERS
 * ============================================================================ */

/* ESP32-S3 chip-i2c host map (verified from libphy.a phy_debug.o:phy_i2c_check):
 * host 1: 0x62 (rfpll), 0x63 (rfpll_sdm), 0x64 (rfrx)
 * host 0: 0x61 (ulp), 0x65 (ckgen), 0x66 (bbpll), 0x67 (bbtop), 0x69 (sar),
 *         0x6A (bias), 0x6B (txrf), 0x6D (dig_reg) */
static unsigned ci2c_host(unsigned blk)
{
    return (blk >= 0x62u && blk <= 0x64u) ? 1u : 0u;
}

static void ci2c_w(unsigned blk, unsigned reg, unsigned data)
{
    volatile unsigned *p =
        (volatile unsigned *)(uintptr_t)(CI2C_BASE + 4u * ci2c_host(blk));
    *p = 0x05000000u | ((data & 0xffu) << 16) | ((reg & 0xffu) << 8) | (blk & 0xffu);
    for (unsigned i = 0; i < 1000000u; i++)
        if (!(*p & CI2C_BUSY)) break;
}

static unsigned ci2c_r(unsigned blk, unsigned reg)
{
    return ((rom_i2c_rd_t)ROM_I2C_READREG)(blk, ci2c_host(blk), reg);
}

static unsigned ci2c_wmask(unsigned blk, unsigned reg, unsigned msd,
                           unsigned shift, unsigned val)
{
    unsigned old   = ci2c_r(blk, reg);
    unsigned field = ((1u << (msd - shift + 1u)) - 1u) << shift;
    unsigned nw    = (old & ~field) | ((val << shift) & field);
    ci2c_w(blk, reg, nw);
    return nw;
}

/* Vendor RFPLL fractional-N SDM synthesis (from libphy phy_rfpll.o). */
static void sdm_digits(unsigned mhz, unsigned char b[3])
{
    int d  = 40 * 3000;
    int x  = (int)(500u * mhz) - 32 * d;
    int q0 = x / d;
    b[0] = (unsigned char)q0;
    int a8 = (int)((unsigned)(x - (q0 & 0xff) * d) << 8);
    int q1 = a8 / d;
    b[1] = (unsigned char)q1;
    int q2 = (int)((unsigned)(a8 - (q1 & 0xff) * d) << 8) / d;
    b[2] = (unsigned char)q2;
}

/* Populate phy_param[1024] from esp-idf esp32s3 phy_multiple_init_data.bin Entry 0
 * (offsets decoded from libphy.a phy_init.o:register_chipv7_phy_init_param). */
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
    for (unsigned i = 0; i < 1024u; i++) phy_param[i] = 0u;
    phy_param[242] = init_data_0[0];
    phy_param[243] = init_data_0[1];
    for (unsigned i = 0; i < 14u; i++) phy_param[244u + i] = init_data_0[2u + i];
    phy_param[260] = init_data_0[18];
    for (unsigned i = 0; i < 9u; i++) phy_param[0x105u + i] = init_data_0[61u + i];
    phy_param[0x118] = init_data_0[71];
    phy_param[0x119] = init_data_0[70];
    phy_param[0x11a] = init_data_0[72];
    phy_param[0x11c] = init_data_0[74];
    phy_param[0x11d] = init_data_0[73] & 0x7fu;
    phy_param[0x11e] = init_data_0[75];
    phy_param[0x11f] = init_data_0[76];
    phy_param[0x1f2] = (unsigned char)chan; /* initial channel for rom_set_chan_reg */
}

/* Arm PBUS RX mode and enable RX sample clock (+ 3ms settle).
 * NOTE: ROM_PBUS_WORKMODE() resets AGC_FORCE (0x6001c02c), so force gain AFTER this! */
static void prepare_rx_chain(void)
{
    ((rom_void_t)ROM_PBUS_WORKMODE)();
    ((rom_void_t)ROM_PBUS_XPD_TX_OFF)();
    ((rom_u32_t)ROM_PBUS_XPD_RX_ON)(1u);
    ((rom_u32_t)ROM_SET_RXCLK_EN)(1u);
    Delay_Us(12000u); /* ~3ms when CPU runs at 80 MHz vs esp32fun's 20 MHz assumption */
}

static int run_capture(unsigned words, volatile unsigned *bank)
{
    volatile unsigned *ctrl = (volatile unsigned *)DUMP_CTRL_REG;
    volatile unsigned *lane = (volatile unsigned *)DUMP_LANE_REG;
    volatile unsigned *own  = (volatile unsigned *)SRAM_OWNER_REG;

    for (unsigned i = 0; i < words; i++) bank[i] = SENTINEL;
    unsigned saved = *own;
    *own  = (saved & ~0xfu) | IQ_BANK_OWNER_MASK; /* grant Bank 1 (0x3FCC0000) */
    *ctrl = 0u;
    *lane = 0x000c2040u;                          /* RX I/Q lanes 0..3        */
    unsigned c = 0x80000000u | (words & 0x3fffu); /* RUN | word count         */
    *ctrl = c;
    *ctrl = c | (1u << 19);                       /* TRIGGER pulse            */
    *ctrl = c;

    int done = 0;
    for (unsigned i = 0; i < 2000000u; i++) {
        if ((*ctrl & (1u << 18)) != 0u) { done = 1; break; }
    }
    *ctrl = 0u;
    *own  = saved;
    return done;
}

/* Compute per-capture rounded DC mean and write zero-mean packed int16_t pairs
 * ((uint16_t)Q_ac << 16 | (uint16_t)I_ac) into iq_ac_out. */
static void remove_dc_offset(const volatile unsigned *raw_bank,
                             volatile unsigned *iq_ac_out,
                             unsigned words, int *i_dc_out, int *q_dc_out)
{
    int isum = 0, qsum = 0;
    for (unsigned i = 0; i < words; i++) {
        unsigned w = raw_bank[i];
        int ii = (int)(w & 0x3ffu);         if (ii & 0x200) ii -= 1024;
        int qq = (int)((w >> 10) & 0x3ffu); if (qq & 0x200) qq -= 1024;
        isum += ii;
        qsum += qq;
    }
    int half = (int)(words >> 1);
    int i_dc = (isum >= 0) ? ((isum + half) / (int)words) : ((isum - half) / (int)words);
    int q_dc = (qsum >= 0) ? ((qsum + half) / (int)words) : ((qsum - half) / (int)words);
    for (unsigned i = 0; i < words; i++) {
        unsigned w = raw_bank[i];
        int ii = (int)(w & 0x3ffu);         if (ii & 0x200) ii -= 1024;
        int qq = (int)((w >> 10) & 0x3ffu); if (qq & 0x200) qq -= 1024;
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
        if (w != SENTINEL) changed++;
        if (i > 0u && w != bank[i - 1u]) diffs++;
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

/* ============================================================================
 * MAIN
 * ============================================================================ */
int main(void)
{
    static unsigned char phy_param[1024];

    for (;;) {
        build_phy_param(phy_param, 1u);
        PR("\n=== funsdr-phy-probe: ESP32-S3 bare-metal Wi-Fi I/Q bring-up ===\n");

        /* --------------------------------------------------------------
         * STEP 1 — CLOCKS, POWER DOMAINS & RESETS
         * 1) Switch SOC_CLK_SEL (0x600C0060) to PLL_CLK (1) so APB runs
         *    at 80 MHz and 0x6001Cxxx (BB/AGC) comes out of clock-gate.
         * 2) Enable WIFI_BT_COMMON + BIT(6) (WDEV) in 0x60026014.
         * 3) Set phy_wifi_enable_set(1) bit (0x6002600C |= 2) and
         *    rx_11b_opt bit (0x60026010 |= 0x20000).
         * 4) Clear RTC Wi-Fi force power-down/isolation if asserted.
         * -------------------------------------------------------------- */
        unsigned sc_old = *(volatile unsigned *)SYS_SYSCLK_CONF_REG;
        if (((sc_old >> 10) & 3u) != 1u) {
            *(volatile unsigned *)SYS_SYSCLK_CONF_REG = (sc_old & ~0xFFFu) | (1u << 10);
        }
        *(volatile unsigned *)SYS_WIFI_CLK_REG   |= (CLK_WIFI_BT_COMMON | CLK_WDEV_EN_BIT);
        *(volatile unsigned *)SYS_WIFI_BB_CFG_REG |= 2u;
        *(volatile unsigned *)SYS_WIFI_CFG2_REG   |= 0x20000u;

        unsigned pwc = *(volatile unsigned *)RTC_DIG_PWC_REG;
        unsigned iso = *(volatile unsigned *)RTC_DIG_ISO_REG;
        if (pwc & (1u << 17)) *(volatile unsigned *)RTC_DIG_PWC_REG = pwc & ~(1u << 17);
        if (iso & (1u << 28)) *(volatile unsigned *)RTC_DIG_ISO_REG = iso & ~(1u << 28);

        PR("[1] sysclk=0x%08X wifi_clk=0x%08X bb_cfg=0x%08X rst=0x%08X\n",
           *(volatile unsigned *)SYS_SYSCLK_CONF_REG,
           *(volatile unsigned *)SYS_WIFI_CLK_REG,
           *(volatile unsigned *)SYS_WIFI_BB_CFG_REG,
           *(volatile unsigned *)SYS_WIFI_RST_REG);

        /* --------------------------------------------------------------
         * STEP 2 — PHY_PARAM & ROM ANALOG / FE / AGC / BB INIT
         * Load translated phy_param (ch1), initialize chip-i2c + ROM PHY,
         * enable PBUS/RXCLK before FE/AGC/BB_REG_INIT so FE registers see
         * active RX clocks on the very first boot pass.
         * -------------------------------------------------------------- */
        ((rom_void_t)ROM_I2CMST_REG_INIT)();
        ((rom_param_t)ROM_PHY_PARAM_ADDR)(phy_param);
        ((rom_void_t)ROM_PHY_WAKEUP_INIT)();
        ((rom_void_t)ROM_PHY_REG_INIT)();
        ((rom_u32_t)ROM_PHY_BBPLL_CAL)(0u);
        ((rom_void_t)ROM_FE_REG_INIT)();
        ((rom_void_t)ROM_AGC_REG_INIT)();
        ((rom_void_t)ROM_BB_REG_INIT)();
        PR("[2] phy/fe/agc/bb reg_init done (agc=0x%08X c0a4=0x%08X)\n",
           *(volatile unsigned *)REG_AGC_FORCE, *(volatile unsigned *)0x6001c0a4u);

        /* --------------------------------------------------------------
         * STEP 3 — BBPLL BIAS (chip-i2c block 0x66)
         * Apply bias regs 9/10. Reg5 trigger is intentionally skipped
         * (same as libphy i2c_bbpll_set when phy_bbpll_en_usb == 1) so
         * the active 480 MHz CPU/USB clock is not disturbed.
         * -------------------------------------------------------------- */
        ci2c_wmask(BLK_BBPLL, 9, 3, 2, 3);
        ci2c_wmask(BLK_BBPLL, 9, 5, 4, 2);
        ci2c_wmask(BLK_BBPLL, 10, 1, 0, 1);
        PR("[3] bbpll reg9=0x%02X reg10=0x%02X\n",
           ci2c_r(BLK_BBPLL, 9) & 0xffu, ci2c_r(BLK_BBPLL, 10) & 0xffu);

        /* --------------------------------------------------------------
         * STEP 4 — RFPLL TUNING (chip-i2c blocks 0x62/0x63)
         * -------------------------------------------------------------- */
        unsigned mhz = 2412u;
        unsigned char sdm[3];
        sdm_digits(mhz, sdm);
        ci2c_w(BLK_RFPLL, 11, 6);
        ci2c_w(BLK_RFPLL, 2, 7);
        ci2c_w(BLK_RFSDM, 0, 0x07);
        ci2c_w(BLK_RFSDM, 3, sdm[0]);
        ci2c_w(BLK_RFSDM, 4, sdm[1]);
        ci2c_w(BLK_RFSDM, 5, sdm[2]);
        ci2c_w(BLK_RFSDM, 0, 0x17);
        ci2c_w(BLK_RFPLL, 0, 6);
        ci2c_w(BLK_RFPLL, 0, 5);
        ci2c_w(BLK_RFPLL, 0, 5);
        ci2c_w(BLK_RFPLL, 0, 6);
        int cal = 0;
        for (int i = 0; i < 100; i++) {
            if (ci2c_r(BLK_RFPLL, 7)) { cal = 1; break; }
            Delay_Us(20u);
        }
        unsigned st = ci2c_r(BLK_RFPLL, 12);
        PR("[4] rfpll %u MHz: SDM=%02X %02X %02X cal=%d stat=%u (%s)\n",
           mhz, sdm[0], sdm[1], sdm[2], cal, st,
           (((st >> 2) & 3u) == 0u) ? "LOCKED" : "UNLOCKED");

        /* --------------------------------------------------------------
         * STEP 5 — BASEBAND INIT, PBUS RX ARM & RX GAIN FORCE
         * Re-apply ram_bb_reg_init / phy_chan_dump_cfg, arm PBUS+RXCLK,
         * and force RX gain LAST (since ROM_PBUS_WORKMODE resets 0x6001c02c).
         * -------------------------------------------------------------- */
        *(volatile unsigned *)SYS_WIFI_BB_CFG_REG |= 2u;
        *(volatile unsigned *)SYS_WIFI_CFG2_REG   |= 0x20000u;
        *(volatile unsigned *)REG_BB_TOP           = 0x117u;
        *(volatile unsigned *)REG_BB_CC48          = 0x170433afu;
        *(volatile unsigned *)REG_BB_C400         |= 0x6000u;
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
        Delay_Us(4000u); /* ~1 ms settle before prepare_rx_chain */
        prepare_rx_chain();
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
        PR("[5] bb_top=0x%08X cc48=0x%08X agc=0x%08X fe_0c0=0x%08X\n",
           *(volatile unsigned *)REG_BB_TOP,
           *(volatile unsigned *)REG_BB_CC48,
           *(volatile unsigned *)REG_AGC_FORCE,
           *(volatile unsigned *)0x600060c0u);

        /* --------------------------------------------------------------
         * STEP 6 — WDEV DUMP ENGINE CAPTURE (Bank 1 @ 0x3FCC0000, gain=65)
         * -------------------------------------------------------------- */
        volatile unsigned *bank = (volatile unsigned *)IQ_BANK;
        volatile unsigned *bank_ac = (volatile unsigned *)IQ_BANK_AC;
        int done65 = run_capture(BANK_WORDS, bank);
        PR("[6] capture(gain=65): done=%d words[0..7]:", done65);
        for (unsigned i = 0; i < 8u; i++) PR(" %08X", bank[i]);
        PR("\n");
        print_iq_stats("gain=65", bank, bank_ac, BANK_WORDS);
        /* --------------------------------------------------------------
         * STEP 7 — GAIN SWAP CHECK (gain=20, then restore gain=65)
         * -------------------------------------------------------------- */
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 20u);
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 20u);
        Delay_Us(2000u);
        int done20 = run_capture(BANK_WORDS, bank);
        PR("[7] capture(gain=20, agc=0x%08X): done=%d words[0..3]: %08X %08X %08X %08X\n",
           *(volatile unsigned *)REG_AGC_FORCE, done20,
           bank[0], bank[1], bank[2], bank[3]);
        print_iq_stats("gain=20", bank, bank_ac, BANK_WORDS);
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
        ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);

        Delay_Us(3000000u);
    }
    return 0;
}