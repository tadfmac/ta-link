/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link in IEEE 802.15.4 frames (spec 0.1.12). A build uses one of two PHYs, which do not hear each other:
 *   - 2.4 GHz O-QPSK, 250 kbit/s (Section 13): ESP32-C6 (esp_ieee802154) and EFR32MG24 (RAIL);
 *   - GMSK, 2 Mbit/s (Section 14), when TL_154_2M is defined for all files: nRF52840 (always) and EFR32MG24.
 * Uses published APIs only.
 *
 * Usage: fill in a tl_config_t, call tl_154_start(), then use the API in ta_link.h (tl_send etc.).
 *
 * Notes:
 *   - The core exists once in a program: use either this HAL or the Wi-Fi HAL, not both.
 *   - The HAL owns the 802.15.4 radio. Zigbee, Thread, or Bluetooth cannot run beside it.
 *   - Core callbacks (on_recv etc.) are called from the HAL's own task, or from the task that called the API,
 *     while the core lock is held. Keep the work in them short.
 */
#ifndef TA_LINK_154_H
#define TA_LINK_154_H

#include <stdbool.h>
#include <stdint.h>

#include "ta_link.h"

#if defined(NRF52840_XXAA) && !defined(TL_154_2M)
#define TL_154_2M 1 /* this HAL has no 250 kbit/s for the nRF52840 */
#endif
#if defined(ESP_PLATFORM) && defined(TL_154_2M)
#error "TL_154_2M: the radio of the ESP32 has no 2 Mbit/s mode"
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t channel;       /* 11..26. With TL_154_2M: 58, 60, ... 72 (2410, 2420, ... 2480 MHz) */
    int16_t tx_power_ddbm; /* output power in 0.1 dBm. 0 selects the default: 0 dBm on ESP32-C6, -2 dBm on EFR32MG24.
                            * nRF52840: only 0. The limits of the local regulations and of the module's certification are the
                            * responsibility of the application */
    int8_t cca_dbm;        /* the channel is busy from this level (0: -75) */
    const uint8_t *mac;    /* own 48-bit link address. NULL takes the address assigned to the chip */
} tl_154_opt_t;

/* Starts the radio and the core. Zero values of cfg that depend on the PHY (T_ack, ACK_DELAY, E2E_WAIT, T_BACKSTOP) are
 * replaced with those of spec 13.7 or 14.5, and wait_backoff and tack_from_tx_end are set (spec 13.6). With TL_154_2M there
 * is no L-ACK, so hw_ack is cleared (immediate mode); do not set it later with tl_set_hw_ack.
 * TL_ERR_ARG: wrong option. TL_ERR_STATE: started before, or the radio did not start (see tl_154_error). */
tl_err_t tl_154_start(const tl_154_opt_t *opt, const tl_config_t *cfg);

/* What failed in tl_154_start ("" if nothing) */
const char *tl_154_error(void);

void tl_154_get_mac(uint8_t mac[6]);

/* The output power in 0.1 dBm, as the radio reports it */
int16_t tl_154_tx_power_ddbm(void);

typedef struct {
    uint32_t rx_frames;    /* frames passed to the core */
    uint32_t rx_drop_form; /* discarded: not a ta-link frame (spec 13.3) */
    uint32_t rx_ring_full; /* lost: the task did not keep up */
    uint32_t tx;           /* transmissions tried, each after one check of the channel */
    uint32_t tx_ok;        /* transmitted, and the L-ACK arrived if one was requested */
    uint32_t tx_no_ack;    /* transmitted, but no L-ACK arrived */
    uint32_t tx_abort;     /* the radio did not transmit for another reason */
    uint32_t cca_busy;     /* the channel was busy */
    uint32_t tx_giveup;    /* frames given up: the channel stayed busy (spec 13.5) */
    uint32_t tx_stale;     /* frames given up: they had waited too long in the queue */
    uint32_t q_full;       /* frames refused: the queue was full */
    uint32_t q_max;        /* most frames waiting at once */
    uint32_t tx_time_max;  /* longest time from the request to the end of the transmission (us) */
} tl_154_stats_t;
void tl_154_get_stats(tl_154_stats_t *out);
void tl_154_clear_stats(void);

/* For testing: discards this share of the received frames (percent). The radio has returned the L-ACK already */
void tl_154_test_drop(uint8_t percent);

#ifdef __cplusplus
}
#endif
#endif /* TA_LINK_154_H */
