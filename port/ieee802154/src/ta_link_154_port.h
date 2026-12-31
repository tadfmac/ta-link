/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Boundary between the common part of the 802.15.4 HAL (ta_link_154.c) and the code for each chip.
 * The common part has no OS or chip dependence, so that it can be tested on a PC.
 */
#ifndef TA_LINK_154_PORT_H
#define TA_LINK_154_PORT_H

#include "ta_link_154.h"

/* Which chip code is built. TL_154_FAKE: the unit tests */
#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#if defined(CONFIG_IDF_TARGET_ESP32C6)
#define TL_154_ESP32 1
#endif
#elif defined(TL_154_2M) && defined(NRF52840_XXAA)
#define TL_154_NRF52_2M 1
#elif defined(ARDUINO_ARCH_SILABS) || defined(TL_154_USE_EFR32)
#if defined(TL_154_2M)
#define TL_154_EFR32_2M 1
#else
#define TL_154_EFR32 1
#endif
#endif
#if defined(TL_154_ESP32) || defined(TL_154_EFR32) || defined(TL_154_EFR32_2M) || defined(TL_154_NRF52_2M) || defined(TL_154_FAKE)
#define TL_154_BUILD 1
#endif

#if defined(TL_154_ESP32) && !defined(TL_NO_IRAM)
#include "esp_attr.h"
#define TL_154_ISR IRAM_ATTR
#elif defined(TL_FAST)
#define TL_154_ISR TL_FAST
#else
#define TL_154_ISR
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TL_154_TX_NONE,
    TL_154_TX_OK,    /* transmitted; the L-ACK arrived if one was requested */
    TL_154_TX_NOACK, /* transmitted; the requested L-ACK did not arrive */
    TL_154_TX_BUSY,  /* not transmitted: the channel was busy */
    TL_154_TX_ABORT, /* not transmitted for another reason */
} tl_154_txev_t;

/* ---- Provided for each chip ---- */
uint64_t tl_154_p_now(void); /* microseconds */
uint32_t tl_154_p_rand(void);
/* Checks the channel once and transmits the frame if it is clear. f[0]: length of the PSDU with the FCS; then the PSDU
 * without the FCS. f stays valid until tl_154_isr_tx is called. lack: an L-ACK is expected. false: refused */
#if defined(TL_154_2M)
/* now: an answer to a frame just received; transmitted without a check of the channel. There are no L-ACKs */
bool tl_154_p_tx(const uint8_t *f, bool now);
#else
bool tl_154_p_tx(const uint8_t *f, bool lack);
#endif
bool tl_154_p_channel(uint8_t ch); /* changes the channel and receives */
void tl_154_p_lock(void);          /* recursive */
void tl_154_p_unlock(void);
void tl_154_p_enter(void); /* short critical section against other tasks and interrupts */
void tl_154_p_exit(void);
void tl_154_p_wake(void); /* makes the task call tl_154_poll soon (called from tasks) */

/* ---- Provided by the common part ---- */
/* Checks the options and fills in the values of spec 13.7 or 14.5. Call before the radio starts */
tl_err_t tl_154_prepare(const tl_154_opt_t *opt, tl_config_t *cfg);
/* Sets the own link address and writes its extended form in the order of transmission (spec 13.2) */
void tl_154_set_mac(const uint8_t mac[6], uint8_t ext[8]);
/* Starts the core. Call when the radio receives */
tl_err_t tl_154_core_start(const tl_config_t *cfg, uint8_t channel);
/* One pass of the task. Returns the time of the next call that is needed: 0 if none, the current time or
 * earlier for "at once" */
uint64_t tl_154_poll(void);
/* Called from interrupts, which then wake the task. f: length octet, then the frame without the FCS; n octets in all */
void tl_154_isr_rx(const uint8_t *f, uint8_t n, int8_t rssi, uint64_t t);
void tl_154_isr_tx(tl_154_txev_t e, uint64_t t);
/* The radio returns an L-ACK until then: do not start a transmission (only radios that report this) */
void tl_154_isr_hold(uint64_t until);

/* Frame format (spec 13.1 to 13.3) */
#define TL_154_MAX_BODY (127 - 2 - 21 - 4)
#define TL_154_FRAME_MAX 128
/* Writes the length octet and the frame without the FCS to f. Returns the number of octets, or 0 if it is too long */
size_t tl_154_build(uint8_t f[TL_154_FRAME_MAX], const uint8_t src[6], const uint8_t dst[6], uint8_t mac_seq, const uint8_t *body,
                    size_t len);
/* Checks a received frame of n octets (with the length octet). Returns the offset of the body, or 0 to discard it.
 * The destination is not compared with the own address when me is NULL */
size_t tl_154_parse(const uint8_t *f, size_t n, const uint8_t me[6], uint8_t src[6], uint8_t dst[6]);

#ifdef __cplusplus
}
#endif
#endif /* TA_LINK_154_PORT_H */
