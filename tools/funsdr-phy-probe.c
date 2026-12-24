/* ============================================================================
 * funsdr-phy-probe.c
 * ----------------------------------------------------------------------------
 * Minimal, STANDALONE ESP32-S3 Wi-Fi-radio raw I/Q capture bring-up.
 * Bare metal (ESP32fun, NO ESP-IDF, NO libphy). One file. `int main(void)`.
 *
 * WHAT THIS IS
 * ------------
 * A "question to the community". This file runs the shortest bare-metal sequence
 * we believe is needed to capture raw I/Q from the ESP32-S3's built-in 2.4 GHz
 * Wi-Fi radio via the WDEV "dump engine" (an SRAM bank at 0x3fcd0000):
 *
 *   clocks -> ROM analog bring-up -> BBPLL bias -> RFPLL tuning -> (RX gain,
 *   MISSING) -> dump-engine arm/trigger -> report whether samples landed.
 *
 * THE PROBLEM
 * -----------
 * On our board the dump engine RUNs but captures ZERO samples: DONE never sets
 * and the bank stays 100% sentinel (0xa5a0055a). The hardware is PROVEN healthy:
 * the same board, flashed with the tested ESP-IDF LORA32/INFO19 firmware, captures
 * 701,436,178 BB samples with adc_overruns=0 / bb_overruns=0 and exchanges messages
 * with a second board. So this is a SOFTWARE / PHY-BRING-UP gap, not a fault.
 *
 * Every place we suspect a missing step is marked:
 *
 *     *** MISSING-BIT (MB-n): <what> ***
 *
 * and collected in the MISSING-BIT INDEX below, ordered by our current suspicion.
 * MB-1 (clocks) is the one we are most unsure about and would like help with.
 *
 * BUILD (ESP32fun)
 * ---------------
 *   mkdir probe && cp funsdr-phy-probe.c probe/main.c
 *   python <esp32fun>/tools/esp32fun.py build --chip esp32s3 --project probe
 *   esptool --chip esp32s3 -p PORT -b 460800 write_flash 0x0 probe/build/firmware.bin
 *   # open the USB Serial/JTAG port at 115200 8N1
 *
 * PROVENANCE
 * ----------
 * Sequences are derived from: NoModem/esp-sdr (original-ESP32 dump engine), the
 * LORA32 INFO19 receiver.c (a WORKING ESP32-S3 capture under IDF), and disassembly
 * of Espressif's closed libphy (register_chipv7_phy, rf_init, bb_init,
 * i2c_bbpll_set, set_rx_gain_table). ROM entry points are ESP32-S3 rev v0.2
 * boot-ROM addresses. All register offsets verified on real silicon.
 * ============================================================================
 */

#include <esp32fun.h>
#include <stdint.h>

/* ESP32fun console helpers (USB Serial/JTAG). */
extern void fun_usb_flush(void);
#define PR(...)  do { fun_printf(__VA_ARGS__); fun_usb_flush(); } while (0)

/* ============================================================================
 * REGISTER / MEMORY MAP  (ESP32-S3)
 * ============================================================================ */

/* --- Clocks ------------------------------------------------------------- */
/* SYSTEM_WIFI_CLK_WIFI_BT_COMMON_M. Bits 0-3,7-10,15-17,19-22 clock the Wi-Fi
 * MAC / BB / FE / WDEV digital blocks. CLEAR AT RESET — must be set or any write
 * to a Wi-Fi block bus-stalls. This single mask (0x78078F) is enough to make the
 * dump-engine RUN write "survive" (no bus stall). */
#define SYS_WIFI_CLK_REG     0x60026014u
#define CLK_WIFI_BT_COMMON   0x0078078Fu
/* "clkfull" = SYSTEM_WIFI_CLK_EN full mask 0x00FB9FCF (adds bits 6,11,12,15,16,
 * 17,23). SEE MB-1 — this is a REGRESSION, do not just OR it in. */
#define CLK_WIFI_FULL        0x00FB9FCFu

/* --- chip-i2c master (analog register bridge) --------------------------- */
/* Analog/RF blocks are programmed over a small on-chip I2C master. Two host
 * ports; the host is selected by the block id: host = ((1<<((blk-0x62)&31)) &
 * 0x227) ? 1 : 0. A write is a 32-bit command word; bit25 is "busy". */
#define CI2C_BASE            0x6000E000u
#define CI2C_BUSY            (1u<<25)
#define ROM_I2C_READREG      0x40005cd0u   /* trampoline: u32 (blk, host, reg) */

/* --- RF synthesizer (via chip-i2c) -------------------------------------- */
#define BLK_RFPLL            0x62u   /* RFPLL control / cap / cal-trigger     */
#define BLK_RFSDM            0x63u   /* RFPLL sigma-delta modulation word     */
#define BLK_BBPLL            0x66u   /* BB (baseband) PLL bias / divider cal  */
#define BLK_LOSEL            0x65u   /* LO divider selector (5/6 path)        */

/* --- Baseband / front-end / AGC (direct APB, not chip-i2c) -------------- */
#define REG_FE_BASE          0x60006000u
#define REG_AGC_FORCE        0x6001c02cu /* gain force: idx 31:24, force bit23 */
#define REG_BB_TOP           0x6001cd0cu /* =0x117 in register_chipv7_phy tail */

/* --- Dump engine (WDEV debug block) ------------------------------------- */
#define DUMP_CTRL_REG        0x60033d5cu /* bit31 RUN, bit19 TRIGGER, bit18 DONE */
#define DUMP_LANE_REG        0x60033d90u /* RX I/Q lane config; 0x000c2040 = IQ  */
#define SRAM_OWNER_REG       0x600c101cu /* bank ownership handoff              */
#define IQ_BANK              0x3fcd0000u /* SRAM bank used as the capture buffer */
#define BANK_WORDS           4096u
#define SENTINEL             0xa5a0055au

/* --- ROM entry points (ESP32-S3 rev v0.2 boot ROM) ---------------------- */
#define ROM_I2CMST_REG_INIT  0x40006000u  /* void  — init chip-i2c master       */
#define ROM_PBUS_WORKMODE    0x40005e2cu  /* void  — pbus work mode             */
#define ROM_PBUS_XPD_TX_OFF  0x40005e50u  /* void  — power down TX path         */
#define ROM_PBUS_XPD_RX_ON   0x40005e44u  /* u32   — power up RX path (1)       */
#define ROM_SET_RXCLK_EN     0x40005f10u  /* u32   — RX sample clock enable (1) */
#define ROM_PHY_PARAM_ADDR   0x40006324u  /* void* — register phy_param buffer  */
#define ROM_PHY_WAKEUP_INIT  0x40006348u  /* void                               */
#define ROM_PHY_REG_INIT     0x40006330u  /* void                               */
#define ROM_PHY_BBPLL_CAL    0x4000630cu  /* u32   — BBPLL calibration (0)      */
#define ROM_FE_REG_INIT      0x40006018u  /* void  — front-end register init    */
#define ROM_AGC_REG_INIT     0x40006024u  /* void  — AGC register init          */
#define ROM_BB_REG_INIT      0x40006030u  /* void  — baseband register init     */
#define ROM_RX_GAIN_FORCE    0x4000642cu  /* void (manual, index) — UNVERIFIED  */

typedef void    (*rom_void_t)(void);
typedef void    (*rom_u32_t)(unsigned);
typedef void    (*rom_param_t)(void *);
typedef unsigned (*rom_i2c_rd_t)(unsigned, unsigned, unsigned);

/* ============================================================================
 * MISSING-BIT INDEX  (ordered by suspicion — MB-1 is the one we want help on)
 * ============================================================================
 * MB-1  CLOCKS. We only enable CLK_WIFI_BT_COMMON (0x78078F). The "full" mask
 *       (0xFB9FCF) adds bits 6,11,12,15,16,17,23 (BB/NRX region). Enabling the
 *       full mask makes SYS_WIFI_CLK_REG read back 0xFFFFFFFF and the dump-engine
 *       RUN write bus-STALL — so it is NOT simply "OR in more clock". Hypothesis:
 *       a BB/NRX clock bit gates the BB/ADC sample path, while another bit in the
 *       full mask destabilises the clock controller / register bus. We have NOT
 *       been able to isolate which bit does what. *** This is our top question. ***
 *
 * MB-2  PHY CALIBRATION (register_chipv7_phy). The vendor's full calibration lives
 *       in Espressif's closed libphy.a. It HANGS bare-metal at several points
 *       (mapped by disassembly): rf_init method-slot 0x13c, bb_init's
 *       set_rx_gain_table, and i2c_bbpll_set's BBPLL "reg5" trigger write. We skip
 *       all of them here. Under IDF the same code completes — so something the
 *       bare-metal path is missing lets those hang. Suspect a calibration-done /
 *       ready poll that never clears.
 *
 * MB-3  RX GAIN. LORA32 (working, under IDF) runs "manual gain code 65". The ROM
 *       rx_gain_force (0x4000642c) does NOT stick bare-metal: AGC_FORCE reg reads
 *       back 0x00000000 after forcing. set_rx_gain_table hangs (see MB-2). We have
 *       NO working RX-gain path here. (Gain sets amplitude, so this alone may not
 *       explain zero samples — but the RX analog chain may be gated on it.)
 *
 * MB-4  IQ / DC CALIBRATION. set_rx_gain_param calls set_rx_gain_cal_iq and
 *       set_rx_gain_cal_dc (inside the hanging set_rx_gain_table). These are
 *       poll-until-done calibration routines. Not done here.
 *
 * MB-5  ENGINE SAMPLE SOURCE / BB-ADC ENABLE. We configure the dump engine's lane
 *       (0xC2040) and rate, but we have NOT found an explicit "start BB ADC /
 *       enable sample path" bit. LORA32 under IDF relies on the full PHY init for
 *       this. Possibly a BB register (0x6001Cxxx) or a WDEV capture-enable we have
 *       not identified. *** Second-biggest question. ***
 *
 * MB-6  BBPLL reg5 TRIGGER. i2c_bbpll_set's conditional write to BBPLL block 0x66
 *       reg5 hangs (block goes unresponsive mid-transaction). Skipped. Might be a
 *       required BBPLL start/trigger.
 *
 * MB-7  RFPLL LOCK STATE after channel set. chip_v7_set_chan / LO-plan handling
 *       leaves the RFPLL "above window" (status bits 3:2 == 2) in our flow, whereas
 *       a clean rfpll alone locks (status 0). Capture failed in BOTH states, so this
 *       is probably not THE gate, but a usable SDR needs it fixed.
 * ============================================================================ */

/* ============================================================================
 * HELPERS
 * ============================================================================ */

/* chip-i2c host for a block id (ROM convention). */
static unsigned ci2c_host(unsigned blk)
{
    return ((1u << ((blk - 0x62u) & 31u)) & 0x227u) ? 1u : 0u;
}

/* Raw chip-i2c write: cmd = 0x05000000 | data<<16 | reg<<8 | blk; poll busy. */
static void ci2c_w(unsigned blk, unsigned reg, unsigned data)
{
    volatile unsigned *p =
        (volatile unsigned *)(uintptr_t)(CI2C_BASE + 4u * ci2c_host(blk));
    *p = 0x05000000u | ((data & 0xffu) << 16) | ((reg & 0xffu) << 8) | (blk & 0xffu);
    for (unsigned i = 0; i < 1000000u; i++)
        if (!(*p & CI2C_BUSY)) break;   /* bounded — never hang the probe */
}

/* chip-i2c read via the ROM trampoline. */
static unsigned ci2c_r(unsigned blk, unsigned reg)
{
    return ((rom_i2c_rd_t)ROM_I2C_READREG)(blk, ci2c_host(blk), reg);
}

/* rom_i2c_writeReg_Mask equivalent (read-modify-write a bit field).
 * Arg order matches libphy's rom_i2c_writeReg_Mask(blk, port, reg, msd, shift,
 * val): field = bits [shift .. msd], width = msd-shift+1. */
static unsigned ci2c_wmask(unsigned blk, unsigned reg, unsigned msd,
                           unsigned shift, unsigned val)
{
    unsigned old   = ci2c_r(blk, reg);
    unsigned field = ((1u << (msd - shift + 1u)) - 1u) << shift;
    unsigned nw    = (old & ~field) | ((val << shift) & field);
    ci2c_w(blk, reg, nw);
    return nw;
}

/* Vendor RFPLL fractional-N SDM synthesis (decoded from libphy phy_rfpll).
 * X = 500*mhz + 32*ofs - 32*D, D = sel*3000 (sel=0 -> 120000); base-256 digits
 * with 32-bit wraparound. 2412 MHz -> {0xEB,0xAB,0x2E}. Bench-verified lock. */
static void sdm_digits(unsigned mhz, unsigned char b[3])
{
    int d  = 40 * 3000;                          /* sel = 0 */
    int x  = (int)(500u * mhz) - 32 * d;         /* ofs = 0 */
    int q0 = x / d;
    b[0] = (unsigned char)q0;                    /* MSB / integer byte        */
    int a8 = (int)((unsigned)(x - (q0 & 0xff) * d) << 8);
    int q1 = a8 / d;
    b[1] = (unsigned char)q1;
    int q2 = (int)((unsigned)(a8 - (q1 & 0xff) * d) << 8) / d;
    b[2] = (unsigned char)q2;                    /* LSB                       */
}

/* ============================================================================
 * MAIN
 * ============================================================================ */
int main(void)
{
    /* ESP32fun's startup has already run SystemInit() (console + clocks) — do
     * NOT call it again. Loop so a connected terminal observes each run: the
     * one-shot output at boot is otherwise easy to miss. */
    for (;;) {

    PR("\n=== funsdr-phy-probe: minimal S3 Wi-Fi I/Q capture bring-up ===\n");

    /* ------------------------------------------------------------------
     * STEP 1 — CLOCKS                                    *** MB-1 ***
     * Enable the Wi-Fi/BT common modem clock. Without this, every write to a
     * Wi-Fi block (including the dump engine) bus-stalls. 0x78078F is enough
     * to make the engine RUN write survive.
     *
     * MB-1 (OUR TOP QUESTION): the FULL mask 0xFB9FCF adds bits 6,11,12,15,16,
     * 17,23 (BB/NRX region). On our board enabling it makes this register read
     * back 0xFFFFFFFF and the engine RUN write stall. So "more clock" is not the
     * fix as-is. We suspect a BB/NRX bit here gates the BB/ADC sample path, but
     * another bit in the full mask destabilises the clock controller. WHICH BIT
     * DOES WHAT is unresolved — if you know the ESP32-S3 SYSTEM_WIFI_CLK_* bit
     * layout (esp32s3 tech ref / soc/clk_tree.h), the answer may be here.
     * ------------------------------------------------------------------ */
    *(volatile unsigned *)SYS_WIFI_CLK_REG |= CLK_WIFI_BT_COMMON;
    PR("[1] clk: 0x%08x |= 0x%08X -> readback 0x%08X\n",
       SYS_WIFI_CLK_REG, CLK_WIFI_BT_COMMON, *(volatile unsigned *)SYS_WIFI_CLK_REG);
    /* --- MB-1 experiment (UNCOMMENT to test; currently a known regression) ---
    *(volatile unsigned *)SYS_WIFI_CLK_REG |= CLK_WIFI_FULL;
    PR("[1] clkfull readback 0x%08X (expect 0xFFFFFFFF + engine stall)\n",
       *(volatile unsigned *)SYS_WIFI_CLK_REG);
    */

    /* ------------------------------------------------------------------
     * STEP 2 — ROM ANALOG / MAC BRING-UP
     * chip-i2c master, pbus work mode, TX power down, RX power up, RX sample
     * clock, then the ROM PHY/analog register inits. All proven on silicon.
     * ------------------------------------------------------------------ */
    static unsigned char zero_table[1024];        /* empty phy_param target */
    ((rom_void_t)ROM_I2CMST_REG_INIT)();          PR("[2] i2cmst_reg_init\n");
    ((rom_void_t)ROM_PBUS_WORKMODE)();
    ((rom_void_t)ROM_PBUS_XPD_TX_OFF)();
    ((rom_u32_t)ROM_PBUS_XPD_RX_ON)(1u);
    ((rom_u32_t)ROM_SET_RXCLK_EN)(1u);            PR("[2] pbus/xpd/rxclk done\n");
    ((rom_param_t)ROM_PHY_PARAM_ADDR)(zero_table);
    ((rom_void_t)ROM_PHY_WAKEUP_INIT)();
    ((rom_void_t)ROM_PHY_REG_INIT)();
    ((rom_u32_t)ROM_PHY_BBPLL_CAL)(0u);           PR("[2] phy_param/wakeup/reginit/bbpllcal\n");
    ((rom_void_t)ROM_FE_REG_INIT)();
    ((rom_void_t)ROM_AGC_REG_INIT)();
    ((rom_void_t)ROM_BB_REG_INIT)();              PR("[2] fe/agc/bb reg_init done\n");

    /* ------------------------------------------------------------------
     * STEP 3 — BBPLL BIAS  (chip-i2c block 0x66)
     * Mirrors libphy i2c_bbpll_set: program BBPLL bias regs 9/10, read them
     * back. The conditional "reg5" trigger write HANGS bare-metal (MB-6) so we
     * skip it. These masked writes are bench-verified to complete.
     * ------------------------------------------------------------------ */
    ci2c_wmask(BLK_BBPLL, 9, 3, 2, 3);
    ci2c_wmask(BLK_BBPLL, 9, 5, 4, 2);
    ci2c_wmask(BLK_BBPLL, 10, 1, 0, 1);
    unsigned bb9  = ci2c_r(BLK_BBPLL, 9);
    unsigned bb10 = ci2c_r(BLK_BBPLL, 10);
    PR("[3] bbpll bias: reg9=0x%02X reg10=0x%02X (reg5 trigger SKIPPED, MB-6)\n",
       bb9 & 0xff, bb10 & 0xff);

    /* ------------------------------------------------------------------
     * STEP 4 — RFPLL TUNING  (chip-i2c blocks 0x62/0x63)
     * Program the SDM word for the target frequency, trigger calibration, poll
     * for cal-done. Bench-verified: 2412 MHz -> SDM EB AB 2E, cal_done=1, PLL
     * locks (status bits 3:2 == 0) when this runs on a clean bring-up.
     * ------------------------------------------------------------------ */
    unsigned mhz = 2412u;
    unsigned char sdm[3];
    sdm_digits(mhz, sdm);
    ci2c_w(BLK_RFPLL, 11, 6);                     /* pre-writes (libphy E6)   */
    ci2c_w(BLK_RFPLL, 2, 7);
    ci2c_w(BLK_RFSDM, 0, 0x07);                   /* SDM latch write (E7)     */
    ci2c_w(BLK_RFSDM, 3, sdm[0]);                 /* reg3 = MSB               */
    ci2c_w(BLK_RFSDM, 4, sdm[1]);
    ci2c_w(BLK_RFSDM, 5, sdm[2]);                 /* reg5 = LSB               */
    ci2c_w(BLK_RFSDM, 0, 0x17);
    ci2c_w(BLK_RFPLL, 0, 6);                      /* cal trigger (C1: 6,5,5,6)*/
    ci2c_w(BLK_RFPLL, 0, 5);
    ci2c_w(BLK_RFPLL, 0, 5);
    ci2c_w(BLK_RFPLL, 0, 6);
    int cal = 0;
    for (int i = 0; i < 100; i++) {
        if (ci2c_r(BLK_RFPLL, 7)) { cal = 1; break; }   /* cal-done (E8)      */
        Delay_Us(20);
    }
    unsigned st = ci2c_r(BLK_RFPLL, 12);
    PR("[4] rfpll %u: SDM=%02X %02X %02X cal=%d stat=%u (bits3:2=%u)%s\n",
       mhz, sdm[0], sdm[1], sdm[2], cal, st, (st >> 2) & 3u,
       (((st >> 2) & 3u) == 0u) ? " LOCKED" : " NOT-in-window (MB-7)");

    /* ------------------------------------------------------------------
     * STEP 5 — RX GAIN                            *** MISSING-BIT MB-3/MB-4 ***
     * LORA32 (working, under IDF) forces manual gain code 65. The ROM
     * rx_gain_force does NOT stick bare-metal (AGC_FORCE reads back 0), and
     * libphy's set_rx_gain_table (which also runs IQ/DC cal) hangs. So there is
     * NO working RX-gain path here. We attempt the ROM force anyway for the
     * record; expect agc=0.
     * ------------------------------------------------------------------ */
    typedef void (*rom_gain_t)(unsigned, unsigned);
    ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
    ((rom_gain_t)ROM_RX_GAIN_FORCE)(1u, 65u);
    unsigned agc = *(volatile unsigned *)REG_AGC_FORCE;
    PR("[5] rx gain force 65: AGC_FORCE=0x%08X forced=%u %s\n",
       agc, (agc >> 23) & 1u,
       ((agc >> 23) & 1u) ? "" : "<-- NO-STICK (MB-3); IQ/DC cal not run (MB-4)");

    /* ------------------------------------------------------------------
     * STEP 6 — DUMP ENGINE CAPTURE
     * Fill the bank with sentinel, hand the bank to the engine, configure the
     * RX I/Q lane, arm RUN, pulse TRIGGER (bit19), wait for DONE (bit18).
     * This exact sequence matches LORA32's working capture() (CONFIG 0xC2040,
     * DONE=bit18, TRIGGER=bit19); rate bits make no difference (tested 0/15/16).
     * ------------------------------------------------------------------ */
    volatile unsigned *bank = (volatile unsigned *)IQ_BANK;
    volatile unsigned *ctrl = (volatile unsigned *)DUMP_CTRL_REG;
    volatile unsigned *lane = (volatile unsigned *)DUMP_LANE_REG;
    volatile unsigned *own  = (volatile unsigned *)SRAM_OWNER_REG;

    for (unsigned i = 0; i < BANK_WORDS; i++) bank[i] = SENTINEL;
    unsigned saved = *own;
    *own = (saved & ~0xfu) | 4u;                  /* grant bank to engine     */
    *ctrl = 0u;
    *lane = 0x000c2040u;                          /* RX I/Q lane              */
    unsigned c = 0x80000000u | (BANK_WORDS & 0x3fffu);   /* RUN | count       */
    *ctrl = c;
    PR("[6] engine armed ctrl=0x%08X; triggering...\n", c);
    *ctrl = c | (1u << 19);                       /* TRIGGER pulse            */
    *ctrl = c;
    int done = 0;
    for (unsigned i = 0; i < 2000000u; i++) {     /* bounded poll (~seconds)  */
        if ((*ctrl & (1u << 18)) != 0u) { done = 1; break; }
    }
    *ctrl = 0u;
    *own = saved;

    /* ------------------------------------------------------------------
     * STEP 7 — REPORT
     * ------------------------------------------------------------------ */
    unsigned first = bank[0], last = bank[BANK_WORDS - 1u];
    unsigned changed = 0;
    for (unsigned i = 0; i < BANK_WORDS; i++)
        if (bank[i] != SENTINEL) { changed++; }
    PR("\n=== RESULT ===\n");
    PR("done=%d  ctrl=0x%08X\n", done, *ctrl);
    PR("first=0x%08X last=0x%08X  non-sentinel words=%u/%u\n",
       first, last, changed, BANK_WORDS);
    if (done && changed)
        PR(">>> CAPTURE WORKS — samples landed.\n");
    else
        PR(">>> NO SAMPLES (done=0 / bank all sentinel). This is the bug this\n"
           ">>> file reproduces. Hardware is healthy (proven under IDF). See the\n"
           ">>> MISSING-BIT index — MB-1 (clocks) and MB-5 (BB/ADC sample enable)\n"
           ">>> are where we most want help.\n");

    Delay_Us(3000000u);   /* pause 3 s, then repeat the whole bring-up */
    }
    return 0;
}