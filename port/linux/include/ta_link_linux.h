/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link: Linux HAL (mac80211 monitor mode + radiotap injection).
 *
 * How it works:
 *   - Send: write radiotap + an 802.11 action frame (category 127, OI 32:22:E5, Protocol Number 1) to a monitor-mode
 *     interface with AF_PACKET (injection).
 *   - Receive: receive all frames on the same interface and pass only ta-link frames to tl_input()
 *     (pre-filtered with BPF).
 *   - Time is CLOCK_MONOTONIC. Timers use timerfd. Receive and timers run in one thread (epoll).
 *   - The lock is a recursive pthread mutex.
 *
 * Differences between dongles (how to set up monitor mode, default TX rate, etc.) are kept in a table
 * looked up by driver name (tl_linux_dongle_t). A new dongle should work by adding one row to the table
 * (ta_link_linux_dongle.c).
 *
 * Mapping to spec section 3 (requirements on the lower layer):
 *   1 transmit, 3 receive, 4 channel, 5 time, 7 operation without association: met by this HAL.
 *   2 L-ACK (send an 802.11 Ack for a received unicast frame): sent by the dongle hardware. Whether it is
 *     sent depends on the dongle, so it is recorded in ack_rx in the table (confirmed for MT7612U on 2026-12-22).
 *   6 transmit status (optional): not reported for now. The core's hw_ack cannot be used (send with T-ACK only).
 */
#ifndef TA_LINK_LINUX_H
#define TA_LINK_LINUX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ta_link.h"

#ifdef __cplusplus
extern "C" {
#endif

/* How to set up monitor mode */
typedef enum {
    TL_MON_PLAIN = 0,  /* Plain monitor mode (iw ... set monitor none) */
    TL_MON_ACTIVE,     /* Active monitor (Acks received unicast frames). Only if the driver supports it */
    TL_MON_IBSS,       /* Put the interface in IBSS mode and join the channel (the hardware then Acks frames addressed to
                          its own MAC); send and receive on an added monitor interface (<if>m). For drivers that
                          do not send Acks in monitor mode */
    TL_MON_AP,         /* Same as TL_MON_IBSS, but starts an AP instead of IBSS (for drivers without IBSS).
                          Beacons with SSID "ta-link" are sent. hostapd, which answers authentication, is not
                          run, so no one can connect) */
} tl_linux_mon_t;

/* Verification level */
typedef enum {
    TL_DONGLE_UNTESTED = 0, /* In the table, but not yet tested on real hardware */
    TL_DONGLE_TESTED,       /* Confirmed on real hardware to talk ta-link with an ESP32 */
    TL_DONGLE_NG,           /* Found unusable on real hardware */
} tl_linux_dongle_state_t;

/* Per-dongle (per-driver) settings */
typedef struct {
    const char *driver;          /* Name in /sys/class/net/<if>/device/driver */
    const char *chips;           /* Human-readable name */
    tl_linux_mon_t mon;          /* How to set up monitor mode */
    uint8_t tx_rate_500k;        /* Default TX rate (in units of 500 kbps; 0 = leave it to the driver) */
    int8_t ack_rx;               /* Whether the hardware Acks received unicast frames (1 = yes, 0 = no, -1 = unknown) */
    tl_linux_dongle_state_t state;
    const char *note;            /* Date of testing and findings */
} tl_linux_dongle_t;

typedef struct {
    const char *ifname;      /* e.g. "wlan1" */
    uint8_t channel;         /* 1-14 */
    bool setup_if;           /* If true, put the interface in monitor mode and set the channel at init (needs root) */
    uint8_t tx_rate_500k;    /* 0 = table default */
    int rt_prio;             /* 0 = normal. 1-99 = run the receive/timer thread as SCHED_FIFO */
    int hw_retries;          /* Driver (hardware) retransmissions for individually addressed frames. 0 = leave it to the driver (as before),
                              * -1 = do not request an 802.11 ACK (NOACK; no retransmission), 1-15 = up to that many via radiotap DATA_RETRIES.
                              * ta-link does its own retransmission, so hardware retransmission may only add delay: on MT7612U,
                              * retransmissions to a hard-to-reach peer queued more than 200 frames in the driver and delayed
                              * transmission by about 1 second (2026-12-23) */
    void (*log)(const char *msg); /* NULL = stderr */
} tl_linux_opt_t;

typedef struct {
    uint32_t rx_frames;      /* Frames that passed BPF */
    uint32_t rx_tl;          /* Number passed to tl_input */
    uint32_t rx_not_me;      /* Destination is neither us nor broadcast */
    uint32_t rx_own;         /* Frames we sent ourselves */
    uint32_t rx_bad;         /* Malformed, or FCS error */
    uint32_t tx_ok;          /* Successful writes */
    uint32_t tx_err;         /* Failed writes */
    int tx_last_errno;
    uint32_t timer_fires;
    uint32_t ch_set_err;
} tl_linux_stats_t;

/* Look up the dongle table by driver name. If not found, return the default row, which uses plain monitor mode (never returns NULL) */
const tl_linux_dongle_t *tl_linux_dongle_find(const char *driver);
/* The whole table (terminated by a row whose driver is NULL) */
const tl_linux_dongle_t *tl_linux_dongle_table(void);
/* Read the driver name of the interface. 0 = success */
int tl_linux_if_driver(const char *ifname, char *out, size_t n);

/* Put the interface in monitor mode and set the channel (removes it from NetworkManager control). Needs root. 0 = success */
int tl_linux_if_setup(const char *ifname, uint8_t channel, const tl_linux_dongle_t *d);
/* Change the interface channel (uses iw; with TL_MON_IBSS rejoins the IBSS, with TL_MON_AP restarts the AP). 0 = success */
int tl_linux_if_set_channel(const char *ifname, uint8_t ch);
/* Return the interface to managed mode and to NetworkManager control (also deletes the monitor interface added for TL_MON_IBSS/TL_MON_AP). 0 = success */
int tl_linux_if_restore(const char *ifname);
/* Name of the interface used for TX/RX ("<if>m" for TL_MON_IBSS and TL_MON_AP, otherwise ifname itself) */
void tl_linux_data_ifname(const char *ifname, const tl_linux_dongle_t *d, char *out, size_t n);

/* Open the HAL, call tl_init(), and start the receive thread. 0 = success, negative = failure (-errno etc.) */
int tl_linux_init(const tl_linux_opt_t *opt, const tl_config_t *cfg);
/* Stop the receive thread and close */
void tl_linux_deinit(void);
void tl_linux_get_stats(tl_linux_stats_t *out);
/* Row of the dongle in use (after init) */
const tl_linux_dongle_t *tl_linux_current_dongle(void);

#ifdef __cplusplus
}
#endif
#endif /* TA_LINK_LINUX_H */
