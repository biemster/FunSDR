/*
 * FunSDR — LTE downlink cell scanner API.
 * Implementation: lte_scan.c, lte_pss.c, lte_sss.c, lte_zc.c.
 * Ported from NoModem (AGPL-3.0): apps/cell_scan/main/{scan,pss,sss}.c and
 * components/lte_phy Zadoff-Chu sequence code. Downlink-only: listening to
 * the broadcast part of LTE. Transmitting on LTE frequencies requires a lab
 * setup and is the operator's responsibility (see README).
 */
#pragma once

#include "funsdr.h"

#define LTE_PCI_MAX      503     /* physical cell identity 0..503 */
#define LTE_CELLS_MAX    16      /* results buffer capacity */

typedef struct {
    uint32_t freq_mhz;   /* center frequency scanned */
    uint16_t pci;        /* physical cell identity 0..503 (uint8_t would
                          * truncate 256..503); LTE_PCI_UNKNOWN if unset */
    uint8_t  found_pss;  /* PSS correlated above threshold */
    uint8_t  found_sss;  /* SSS correlated above threshold */
    int16_t  snr_db_x10; /* SNR estimate, dB x 10 */
    int16_t  rssi_db_x10;/* received power estimate, dBm x 10 (relative) */
    int32_t  freq_offset_hz; /* residual frequency error estimate */
} lte_cell_t;

/* One-shot scan of a single center frequency: capture, correlate the three
 * PSS Zadoff-Chu sequences, refine with SSS when PSS hits. Returns
 * FUNSDR_OK (check cell->pci / found flags) or negative error. */
int lte_scan_at(uint32_t freq_mhz, lte_cell_t *cell);

/* Sequential band scan: start_mhz..stop_mhz inclusive, step_mhz per step.
 * Fills up to max_cells results, sets *found. Stops early (FUNSDR_OK) when
 * the results buffer is full. Caller must have called sdr_init(). */
int lte_scan_band(uint32_t start_mhz, uint32_t stop_mhz, uint32_t step_mhz,
                  lte_cell_t *cells, uint32_t max_cells, uint32_t *found);

/* Pure-DSP entry points (exposed for tests/host tools): correlate one
 * captured burst against all 3 PSS sequences. n must be a multiple of 12
 * (one LTE resource block = 12 subcarriers); best PCI + metric returned.
 * Buffers are NORMALIZED IN PLACE to the 10-bit domain — pass scratch
 * captures, not shared data (lte-port report, concern 3). best_pci is the
 * PCI root (mod 3) only; the full PCI needs lte_sss_detect. */
int lte_pss_correlate(int16_t *i, int16_t *q, uint32_t n,
                      uint8_t *best_pci, int32_t *best_metric);

/* SSS: given PCI and captured samples, confirm and extract the cell's
 * frame-boundary hypothesis. Buffers normalized in place, as above.
 * Returns FUNSDR_OK/FUNSDR_EEMPTY. */
int lte_sss_detect(uint16_t pci, int16_t *i, int16_t *q,
                   uint32_t n, int32_t *timing);

/* Zadoff-Chu sequence generation used by PSS/SSS (ported from NoModem
 * lte_phy zc_sequence.c/sequence.c; srsRAN types stripped). */
void lte_zc_pss(uint8_t pci, int16_t *re, int16_t *im, uint32_t len);
void lte_zc_sss(uint8_t pci_low, uint8_t pci_high, int16_t *re, int16_t *im,
                uint32_t len);