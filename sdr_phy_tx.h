/*
 * FunSDR — Bank-1 40 MS/s DAC transmit session on top of the verified PHY
 * bring-up.
 *
 * Hardware truth (zsdr doc/dev/_registers-esp32s3/10-dump-and-dac-engine.md,
 * measured; NoModem components/esp_sdr agrees): the DAC trigger register
 * (0x60033d64) runs at 80 MS/s with bit 15 set and 40 MS/s with it clear —
 * there is NO 16 MS/s DAC rate (bit 16 is inert on the DAC side; the old
 * "bit 16 = 16 MS/s" premise was inferred from the RX layout and is wrong).
 * The count field is 256..16380 words; one TRIGGER pulse plays exactly one
 * pass over the first COUNT words of the SRAM bank the owner register
 * (0x600c101c) points at — bit 1 = Bank 1 (0x3fcc0000), the bank zsdr
 * designates "for DAC and capture" and the one the verified phy probe
 * already uses. Bank 2 (0x3fcd0000, owner bit 2) aliases the firmware .text
 * under esp32fun — never hand it to the engine here.
 *
 * While the engine owns a bank the CPU cannot write it, so the caller packs
 * the IQ10 words first (CPU-owned; rateconv_lora_tx40 output), then
 * prepare() flips the front end to TX, fire() runs one pass, finish() hands
 * everything back and re-arms the RX chain.
 *
 * This module rides the LO programmed by sdr_phy_init(): TX requires the
 * PHY up and the RFPLL locked (else FUNSDR_ENODEV) — no separate tune, the
 * phy LO stays put. No TX power ladder (force_tx_gain is a closed librftest
 * call): bursts radiate at the vendor default gain.
 *
 * Frame budget: one 16380-word burst = 409.5 us = 12.8 chirp symbols at
 * SF7 — less than any full INFO19 frame (>= 26.25 symbols = 3360 baseband
 * samples = 33600 words). A single pass therefore emits the
 * preamble+sync+downchirp prefix (lora_tx_prefix_sample_count() = 1568
 * samples = 15680 words); full-packet TX needs staged multi-bank fire
 * (TODO(hardware-validation) — see architecture.md; NoModem's staged fire
 * has an 84-cycle seam hole per bank switch, tolerable for LTE preambles,
 * fatal mid-LoRa-header).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

#pragma once

#include <stdint.h>

/* DAC count field limits (zsdr measured; NoModem ESP_SDR_SAMPLES_MIN/MAX). */
#define SDR_PHY_TX_MIN_WORDS 256u
#define SDR_PHY_TX_MAX_WORDS 16380u

/* Bring the front end to TX on the phy LO: PBUS workmode, RX xpd off, TX xpd
 * on, TXCLK on, force-TX-on (without it the MAC never enables TX and only a
 * -6 MHz spur leaks — zsdr), settle; saves the SRAM owner. Requires
 * sdr_phy_init() completed and the RFPLL locked, else FUNSDR_ENODEV.
 * Pairs with sdr_phy_tx_finish(). */
int  sdr_phy_tx_prepare(void);

/* One gapless 40 MS/s pass over the first `words` words of Bank 1
 * (SDR_PHY_TX_MIN_WORDS..SDR_PHY_TX_MAX_WORDS, else FUNSDR_EINVAL). The bank
 * must already hold the packed IQ10 words and prepare() must have run
 * (else FUNSDR_ENODEV). fire() takes SRAM ownership for the pass and restores
 * it before returning. Returns FUNSDR_OK when the engine set DONE,
 * FUNSDR_ETIMEOUT when it did not (registers cleared either way). */
int  sdr_phy_tx_fire(uint32_t words);

/* Halt the DAC, clear DUMP_CTRL_REG (the vendor dactrig() form), turn the
 * front end back to RX and re-arm the verified RX chain
 * (sdr_phy_restore_rx()). Safe to call even when prepare() failed. */
void sdr_phy_tx_finish(void);