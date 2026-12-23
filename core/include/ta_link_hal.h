/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link (working name): the boundary between the core and the radio (HAL). Independent of the PHY.
 *
 * Duties of the HAL:
 *   - Send: take the destination MAC address and the body (the ta-link header and data), add the PHY framing
 *     (for 802.11: the MAC header, the category, and the identifier), and send it
 *   - Receive: check and remove the PHY framing, and pass the source and destination MAC addresses, the body,
 *     the RSSI, and the reception time to tl_input()
 *   - Time, and one timer (calls tl_timer_fire() at the time the core sets)
 *   - A recursive lock
 */
#ifndef TA_LINK_HAL_H
#define TA_LINK_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ta_link.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct tl_hal {
    void *ctx;
    /* 0 = accepted. dst is FF:FF:FF:FF:FF:FF for group addressed frames */
    int (*tx)(void *ctx, const uint8_t dst[6], const uint8_t *body, size_t len);
    /* Microseconds. Must not go backwards. If it does, the core treats the step as time that stood still */
    uint64_t (*now_us)(void *ctx);
    /* Call tl_timer_fire() when now_us reaches at_us. 0 cancels. Replaces the previous setting */
    void (*timer_set)(void *ctx, uint64_t at_us);
    void (*lock)(void *ctx);
    void (*unlock)(void *ctx);
    int (*set_channel)(void *ctx, uint8_t ch);
    uint8_t (*get_channel)(void *ctx);
    void (*get_mac)(void *ctx, uint8_t mac[6]);
    size_t max_body; /* longest body the HAL can send */
    /* Random values. Used for the epoch, the T-ACK wait jitter, and SEC (spec 10). Optional without SEC: if NULL,
     * the core derives a weak seed from the time and the MAC address. Required for SEC: the values must be
     * suitable for cryptographic use (e.g. esp_random() with the radio on, getrandom()); tl_peer_set_sec()
     * refuses to enable protection without it. */
    uint32_t (*rand32)(void *ctx);
} tl_hal_t;

/* From the HAL to the core */
void tl_input(const uint8_t src[6], const uint8_t dst[6], const uint8_t *body, size_t len, int8_t rssi, uint64_t t_rx_us);
void tl_timer_fire(void);
void tl_hal_event(tl_event_t ev, const void *arg);
/* Link-assisted mode (TL_F_HA): reports the link-layer result of a frame sent with a link-layer ACK request.
 * body is the body that was sent (from the ta-link header). ok: the link layer received an Ack; the core then
 * waits for the deferred T-ACK (and may report an early DELIVERED). Not ok: the core retransmits at once. */
void tl_hal_tx_status(const uint8_t dst[6], const uint8_t *body, size_t len, bool ok);

#ifdef __cplusplus
}
#endif
#endif /* TA_LINK_HAL_H */
