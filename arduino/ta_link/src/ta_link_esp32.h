/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ESP32 HAL for ta-link (working name). Only the receive hook (exp bit5) uses non-public functions of the
 * Wi-Fi driver (pinned to ESP-IDF 5.5.4 and ESP32-C6/S3; see "Pinned versions and chips" in README.md).
 *
 * Usage:
 *   1. The application starts Wi-Fi (esp_wifi_init -> set_mode(STA) -> esp_wifi_start; WIFI_PS_NONE is recommended
 *      for power saving).
 *   2. Call tl_esp32_start(). The HAL sets up promiscuous receive, the TX-done callback, the channel and
 *      the TX rate, and initializes the core.
 *   3. Then use the API in ta_link.h (tl_send etc.).
 *
 * Notes:
 *   - There is only one promiscuous receive callback in the system. The HAL uses it, so the application must
 *     not set it (frames of other protocols are passed to other_rx).
 *   - Core callbacks (on_recv etc.) are called from the Wi-Fi task or the esp_timer task while holding the
 *     core lock. Keep the work in them short.
 */
#ifndef TA_LINK_ESP32_H
#define TA_LINK_ESP32_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_wifi_types.h"
#include "ta_link.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t channel;              /* 1..13 */
    wifi_phy_mode_t phymode;      /* e.g. WIFI_PHY_MODE_11G */
    wifi_phy_rate_t rate;         /* e.g. WIFI_PHY_RATE_6M */
    uint32_t stall_ms;            /* TL_EV_STALL_SUSPECTED if no TX-done arrives within this time. 0 = 200 */
    uint32_t refuse_ms;           /* TL_EV_TX_REFUSED if the driver keeps refusing to send for this time. 0 = 1000 */
    bool sys_seq;                 /* For comparison: let the driver assign the 802.11 sequence number (by default the HAL assigns a random one) */
    uint8_t exp;                  /* Switches for the receive path etc. (the frame format does not change; all of them send/receive in the
                                   * wire version 4 format, spec 0.1.4 and later).
                                   * bit1: receive with the ROC receive function. bit2: send with action_tx_req (experimental; does not work).
                                   * bit4: do not enable promiscuous mode (combine with bit1).
                                   * bit5: receive through the normal STA receive path (a non-public net80211 function) (mimuz-link default).
                                   * bit0, bit3 and bit6 are unused since they became always on in 0.1.4 (previously bit0: Address 3 = FF
                                   * for HA, bit3: Address 1 for individually addressed frames, bit6: short form omitting the 6-byte
                                   * destination). The v0.2 format (legacy_a3) was removed */
    /* Receives management frames of other protocols (optional; called from the Wi-Fi task) */
    void (*other_rx)(const wifi_promiscuous_pkt_t *pkt);
    /* Notified of TX completion (optional; for measurement; called from the Wi-Fi task) */
    void (*tx_done)(bool ok, uint64_t t_us);
} tl_esp32_opt_t;

esp_err_t tl_esp32_start(const tl_esp32_opt_t *opt, const tl_config_t *cfg);

/* After Wi-Fi was stopped and restarted (esp_wifi_stop/start, deinit/init), set up the receive method and rate again.
 * Core state (peers, frames waiting for an ACK) is kept */
esp_err_t tl_esp32_rearm(void);

/* Pause/resume TX and RX (use before and after the application stops and rebuilds Wi-Fi). While paused, core
 * transmissions result in TX_FAIL and received frames are dropped. tl_esp32_rearm also resumes */
void tl_esp32_pause(bool pause);

/* Recovery mechanism (spec 8.5). full = false: esp_wifi_stop -> start. full = true: stop -> deinit -> init -> start.
 * Either way, the receive method, rate and channel are set up again afterwards. Free heap before and after is
 * recorded in the statistics. Whether and when to call it (stages, minimum interval, heap lower bound) is decided
 * by the upper layer. full resets the Wi-Fi configuration to defaults (STA, RAM, no power saving).
 * Core state (peers, frames waiting for an ACK) is kept */
esp_err_t tl_esp32_restart_wifi(bool full);

/* Pass all received frames, including ta-link frames, to cb (for channel surveys etc.).
 * filter_mask is WIFI_PROMIS_FILTER_MASK_*. cb = NULL stops it. cb is called from the Wi-Fi task */
typedef void (*tl_esp32_sniffer_t)(void *buf, wifi_promiscuous_pkt_type_t type);
esp_err_t tl_esp32_set_sniffer(tl_esp32_sniffer_t cb, uint32_t filter_mask);

/* For testing: deliberately drop pm per mille of received frames (no ACK is sent either) */
void tl_esp32_test_drop(uint32_t pm);
/* For testing: filters that modify ta-link frames (from the header on) just before sending and just after receiving,
 * e.g. to measure with an authentication tag added.
 * tx: write the new content to out and return its length (-1 = unchanged). Used only for frames of length 250 or less.
 * rx: return the new length to accept (e.g. after removing a tag), or -1 to drop. Called from the Wi-Fi task. NULL removes */
typedef int (*tl_esp32_txf_t)(const uint8_t dst[6], const uint8_t *body, size_t len, uint8_t *out, size_t cap);
typedef int (*tl_esp32_rxf_t)(const uint8_t src[6], const uint8_t *body, size_t len);
void tl_esp32_set_test_filter(tl_esp32_txf_t tx, tl_esp32_rxf_t rx);

typedef struct {
    uint32_t rx_frames;    /* Number received as ta-link frames */
    uint32_t rx_11b;       /* Of those, number received as 802.11b (DSSS/CCK) (to check the sender's TX rate) */
    uint32_t prof_tx_sum, prof_api_sum, prof_tx_n;   /* Time in h_tx, of which time in esp_wifi_80211_tx (sum in µs), and count (for profiling) */
    uint32_t prof_rx_sum, prof_input_sum, prof_rx_n; /* Receive time for ta-link frames, of which time in tl_input, and count */
    uint32_t prof_timer_n, prof_timer_sum;           /* Number of timer re-arms and time spent */
    uint32_t prof_other_rx_n, prof_other_rx_sum;     /* Number of receive-function calls for other frames, and time spent */
    uint8_t rate_api_err;  /* API that failed when setting the rate (1 = config_80211_tx_rate, 2 = config_80211_tx) */
    uint8_t rx_rate_last;  /* rate field of the last received frame (0..7 for 11b; the L-SIG value for OFDM, 6M = 0x0B) */
    uint32_t rx_test_drop; /* Number dropped for testing */
    uint32_t roc_rx, roc_rx_all, roc_done, roc_err, roc_seen_promisc; /* Experimental (exp bit1): number received via ROC, etc. */
    uint32_t atx_ok, atx_fail, atx_err; /* Experimental (exp bit2): results of esp_wifi_action_tx_req */
    uint32_t txq_over;     /* Experimental: overflows of the TX order record */
    uint32_t hw_status_n, hw_status_bad; /* Experimental (TL_F_HA): individually addressed TX completions passed to the core; frames that could not be parsed */
    uint32_t tx_ok, tx_fail, tx_api_err;
    uint32_t stall_events;
    uint32_t refuse_events;          /* Number of TL_EV_TX_REFUSED notifications */
    uint32_t tx_down;                /* Transmissions refused while paused */
    uint32_t restarts, restart_fail; /* tl_esp32_restart_wifi calls and failures */
    uint32_t heap_before, heap_after;/* Free heap (internal RAM) before and after the last rebuild */
    /* esp_timer time went backwards (the watchdog checks every 50 ms) */
    uint32_t clock_back;
    uint64_t clock_back_max_us;
    uint64_t clock_before_us, clock_after_us; /* Values before and after the last backward step */
} tl_esp32_stats_t;
void tl_esp32_get_stats(tl_esp32_stats_t *out);

#ifdef __cplusplus
}
#endif
#endif /* TA_LINK_ESP32_H */
