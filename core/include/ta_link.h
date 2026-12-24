/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link (working name): core API of a thin transport over IEEE 802.11 vendor-specific action frames.
 * Implements specification 0.1.8 (wire version 1), draft-kodama-talink-00, https://tadfmac.github.io/ta-link-spec-draft/.
 * Identifiers use the prefix tl_ / TL_.
 *
 * - C99. No operating system dependency. No dynamic memory allocation; table sizes are fixed at build time
 *   (TL_MAX_* below).
 * - Event driven: the HAL (ta_link_hal.h) calls in on reception and on timer expiry.
 * - Locking: core functions are protected by the HAL's lock/unlock. Callbacks may be called with the lock held,
 *   except on_recv (received DATA), which is called outside the lock so that a task that replies does not wait
 *   for the lock (2026-12-21). The HAL lock must be recursive (tl_send may be called from a callback).
 */
#ifndef TA_LINK_H
#define TA_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Timing instrumentation for investigation (prof_*, dbg_* times). 0 removes clock reads and additions from the
 * hot path (added 2026-12-21 to reduce latency); default 0. Build with -DTL_PROF=1 to investigate.
 * Effect of the default 0 (mimuz-link, ch13, 5 min, three nearby clients): p50 1.625-1.639 -> 1.620-1.636 ms,
 * p95 2.73-3.24 -> 2.35-2.83 ms, p99 4.17-4.74 -> 3.58-4.52 ms, bridge retries 226 -> 130. */
#ifndef TL_PROF
#define TL_PROF 0
#endif

/* SEC (spec 10, authenticated encryption with Ascon-AEAD128). 0 removes it from the build. */
#ifndef TL_SEC
#define TL_SEC 1
#endif

/* ---- Build-time sizes (the upper layer can change them with -D) ---- */
#ifndef TL_MAX_NODES
#define TL_MAX_NODES 16 /* remembered peers (added peers and senders remembered for duplicate detection) */
#endif
#ifndef TL_MAX_INFLIGHT
#define TL_MAX_INFLIGHT 8 /* outstanding acknowledged sends (all peers) */
#endif
#ifndef TL_WINDOW
#define TL_WINDOW 4 /* outstanding sends per peer (W in the spec) */
#endif
#ifndef TL_SLOT_RESERVE
#define TL_SLOT_RESERVE 2 /* slots reserved for peers without an outstanding send (R in the spec, 6.8); see tl_set_slot_reserve */
#endif
#ifndef TL_MAX_PAYLOAD
#define TL_MAX_PAYLOAD 250 /* maximum upper-layer data length */
#endif
#ifndef TL_SEC_MAX_PEERS
#define TL_SEC_MAX_PEERS 8 /* peers that can use SEC at the same time (about 0.5 KB each) */
#endif

/* ---- Versions ---- */
/* Version of this implementation (+0.0.1 with each release; independent of the specification version and the wire
 * version). TL_SPEC_VERSION is the specification version it implements. */
#define TL_LIB_VERSION "0.1.1"
#define TL_LIB_VERSION_MAJOR 0
#define TL_LIB_VERSION_MINOR 1
#define TL_LIB_VERSION_PATCH 1
#define TL_SPEC_VERSION "0.1.8"

/* ---- Protocol values ---- */
#define TL_VERSION 0x01 /* wire version 1 (spec 1.4, 4.5). Defined by the spec, independently of the specification
                         * version (TL_SPEC_VERSION). Receivers require an exact match. Not interoperable with the
                         * frame format of specification 0.1.7 and earlier. */
#define TL_HDR_LEN 7
/* Offsets of the header fields (spec 4.5) */
#define TL_OFF_VERSION 0
#define TL_OFF_TYPE 1
#define TL_OFF_FLAGS 2
#define TL_OFF_NET 3 /* 2 octets */
#define TL_OFF_SEQ 5 /* 2 octets. Unprotected ACK frames: the first acknowledged sequence number (spec 4.8.2) */
#define TL_NET_ANY 0xFFFF
#define TL_BUSY_MAX_MS 1000 /* longest Busy duration (spec 8.4) */

typedef enum { TL_T_DATA = 1, TL_T_ACK = 2, TL_T_CTRL = 3 } tl_type_t;
#define TL_F_AR 0x01
#define TL_F_TS 0x02
#define TL_F_PA 0x04
#define TL_F_RT 0x08
#define TL_F_SEC 0x10 /* protected frame (spec 10) */
#define TL_F_HA 0x40  /* link-assisted mode (spec 6.2): fast decision from the link-layer ACK; the receiver returns deferred, aggregated T-ACKs */
#define TL_CTRL_CH_MOVE 0x01
#define TL_CTRL_BUSY 0x02     /* "I cannot return acknowledgements for X ms" (spec 8.4) */
#define TL_CTRL_SEC_INIT 0x03 /* spec 10.6 */
#define TL_CTRL_SEC_RESP 0x04
#define TL_CTRL_SEC_FIN 0x05

/* SEC (spec 10) */
#define TL_SEC_SUITE_ASCON_T64 0x01  /* Ascon-AEAD128, 8-octet tag (mandatory to implement) */
#define TL_SEC_SUITE_ASCON_T128 0x02 /* Ascon-AEAD128, 16-octet tag */
#define TL_SEC_FIELD_LEN 3           /* Session ID (1), Counter High (2) */
#define TL_SEC_TAG_MAX 16
#define TL_SEC_OVH_MAX (TL_SEC_FIELD_LEN + TL_SEC_TAG_MAX)
#define TL_SEC_HS_WAIT_US 10000u      /* HS_WAIT */
#define TL_SEC_HS_TRIES 4             /* HS_TRIES */
#define TL_SEC_FIN_REP 2              /* FIN_REP */
#define TL_SEC_HS_PENDING_US 1000000u /* HS_PENDING */
#define TL_SEC_PREV_HOLD_US 1000000u  /* PREV_HOLD: the previous session is kept for receiving */

#ifndef TL_HIST_N
#define TL_HIST_N 8 /* bins of the "attempt on which the T-ACK arrived" distribution (the last bin is "or later") */
#endif
#ifndef TL_LOG_N
#define TL_LOG_N 16 /* entries in the event log */
#endif

typedef enum {
    TL_OK = 0,
    TL_ERR_ARG = -1,
    TL_ERR_STATE = -2,
    TL_ERR_FULL = -3, /* no free slot for an acknowledged send */
    TL_ERR_SIZE = -4,
    TL_ERR_TX = -5, /* the HAL did not accept the frame */
    TL_ERR_NOPEER = -6,
    TL_ERR_NOSESSION = -7, /* the peer requires protection and no SEC session is in effect yet (spec 10.3) */
} tl_err_t;

typedef enum {
    TL_R_DELIVERED = 0, /* a T-ACK was received (or, with early result, the link-layer ACK) */
    TL_R_SENT,          /* not acknowledged; handed to the radio */
    TL_R_NO_ACK,        /* retry limit reached without a T-ACK (delivery unknown) */
    TL_R_EXPIRED,       /* lifetime passed */
    TL_R_TX_FAIL,       /* the radio refused the frame */
} tl_result_t;

typedef enum {
    TL_EV_CH_MOVE_ANNOUNCED = 1, /* arg: const tl_ch_move_t * */
    TL_EV_CH_CHANGED,            /* arg: const uint8_t * (new channel) */
    TL_EV_STALL_SUSPECTED,       /* arg: NULL. Signalled by the HAL */
    TL_EV_CLOCK_BACK,            /* arg: const uint64_t * (microseconds). The HAL clock went back; core time does not */
    TL_EV_PEER_UNRESPONSIVE,     /* arg: const tl_peer_ev_t *. unresp_after consecutive NO_ACK results */
    TL_EV_PEER_RESPONSIVE,       /* arg: const tl_peer_ev_t *. A T-ACK arrived again from an unresponsive peer */
    TL_EV_TX_REFUSED,            /* arg: const uint32_t * (ms refused). Signalled by the HAL: the driver keeps refusing */
    TL_EV_PEER_RESTARTED,        /* arg: const tl_peer_ev_t *. The peer's epoch changed (the peer restarted) */
    TL_EV_PEER_BUSY,             /* arg: const tl_peer_busy_t *. The peer cannot return acknowledgements for X ms */
    TL_EV_SEC_ESTABLISHED,       /* arg: const tl_sec_ev_t *. A SEC session took effect; protected sends are possible */
    TL_EV_SEC_FAILED,            /* arg: const tl_sec_ev_t *. A handshake ended without a session */
} tl_event_t;

typedef struct {
    uint8_t ch;
    uint16_t after_ms;
    uint8_t from[6];
} tl_ch_move_t;

typedef struct {
    uint8_t mac[6];
    uint16_t noack_run; /* consecutive NO_ACK results (for RESPONSIVE, the count before it was reset) */
} tl_peer_ev_t;

typedef struct {
    uint8_t mac[6];
    uint16_t ms; /* 0 means "available again" */
} tl_peer_busy_t;

typedef struct {
    uint8_t mac[6];
    uint8_t session_id; /* the new session (ESTABLISHED), or 0 */
    bool initiator;     /* this TLE was the initiator of the handshake */
} tl_sec_ev_t;

/* Per-peer statistics (spec 12): two sets, "since start" and "since connection". */
typedef struct {
    uint32_t sent; /* acknowledged sends started */
    uint32_t deliv, noack, expired, txfail;
    uint32_t first_ok;        /* delivered on the first attempt */
    uint32_t hist[TL_HIST_N]; /* hist[k]: T-ACK arrived on attempt k+1 (the last bin: attempt TL_HIST_N or later) */
    uint32_t rx_data, rx_dup;
    int8_t rssi_min, rssi_max, rssi_avg; /* RSSI of received frames (the mean is a moving average, weight 1/8). Invalid if rssi_n is 0 */
    uint32_t rssi_n;
    uint16_t unresp_count;     /* number of PEER_UNRESPONSIVE events */
    uint16_t restarts;         /* restarts of the peer detected */
    uint64_t t_last_unresp_us; /* time of the last PEER_UNRESPONSIVE (0 = never) */
} tl_peer_stats_t;

/* Event log (spec 12). New entries overwrite the oldest. */
typedef struct {
    uint64_t t_us;
    uint8_t ev;     /* tl_event_t */
    uint8_t mac[6]; /* the peer, for peer events; otherwise zero */
    uint32_t val;   /* event-specific value (channel, microseconds, NO_ACK count, ms, session ID, ...) */
} tl_log_entry_t;

typedef enum { TL_SEC_OFF = 0, TL_SEC_HANDSHAKE, TL_SEC_ESTABLISHED } tl_sec_state_t;

typedef struct {
    uint8_t inflight;      /* outstanding sends */
    uint16_t noack_run;    /* consecutive NO_ACK results (reset by a T-ACK) */
    bool unresponsive;     /* PEER_UNRESPONSIVE was signalled and no T-ACK has arrived since */
    uint32_t tack_us;
    uint64_t last_seen_us; /* last time anything was received from the peer (0 = never) */
    uint8_t sec_state;     /* tl_sec_state_t */
    uint8_t sec_session;   /* current session ID (0 = none) */
} tl_peer_info_t;

typedef struct {
    int8_t rssi;
    uint64_t t_rx_us; /* HAL clock */
    uint16_t seq;
    uint8_t flags;  /* flags of the received frame */
    bool has_ts;
    uint32_t ts_us; /* sender time (if TS) */
    bool to_me;     /* individually addressed to this TLE (false: group addressed) */
    bool sec;       /* the frame was protected (spec 10) */
} tl_rx_info_t;

typedef struct {
    uint8_t tries;
    uint64_t t_first_us;  /* time of the first transmission */
    uint64_t t_result_us; /* time the result was decided */
    uint16_t seq;
} tl_tx_info_t;

typedef struct {
    bool ack;             /* request acknowledgement (individually addressed only) */
    uint8_t retries;      /* retry limit */
    uint32_t deadline_us; /* 0 = no lifetime; otherwise relative to tl_now() (microseconds) */
    uint32_t tag;         /* returned unchanged in the result */
    bool ts;              /* include the Timestamp field */
} tl_send_opt_t;

/* Per-peer SEC settings (spec 10.2, 10.3). */
typedef struct {
    bool required;   /* false: protection off (the default) */
    uint8_t suite;   /* TL_SEC_SUITE_*; 0 means TL_SEC_SUITE_ASCON_T64 */
    uint8_t key_id;  /* Key ID of the long-term key */
    uint8_t key[16]; /* long-term key; the core keeps a copy in RAM only */
} tl_sec_opt_t;

typedef struct {
    void (*on_recv)(const uint8_t src[6], const uint8_t *data, size_t len, const tl_rx_info_t *info, void *user);
    void (*on_result)(uint32_t tag, tl_result_t result, const tl_tx_info_t *info, void *user);
    void (*on_event)(tl_event_t ev, const void *arg, void *user);
    void *user;
} tl_callbacks_t;

typedef struct {
    uint16_t net_id;       /* own Network ID */
    uint32_t tack_us;      /* default T_ack (0: 800) */
    bool tack_adaptive;    /* adapt T_ack per peer (optional) */
    uint32_t tack_min_us;  /* lower bound when adaptive (0: 500) */
    uint32_t tack_max_us;  /* upper bound when adaptive (0: 5000) */
    bool ch_auto_follow;   /* move automatically when a Channel move is announced */
    uint8_t unresp_after;  /* signal PEER_UNRESPONSIVE after this many consecutive NO_ACK results (0: never) */
    bool hw_ack;           /* link-assisted mode for acknowledged sends (spec 6.2; needs HAL support) */
    uint32_t ack_delay_us; /* ACK_DELAY for deferred T-ACKs (0: 2000; 1: almost immediate) */
    bool hw_result_late;   /* link-assisted mode: report DELIVERED only on the T-ACK. false (the default) reports
                            * on the link-layer success like ESP-NOW (early result, spec 6.4.3) */
    uint32_t e2e_wait_us;  /* link-assisted mode: E2E_WAIT. 0 means measured per peer (spec 8.3) */
    bool ack_after_recv;   /* send the T-ACK after delivering the data (the default is before; for comparison) */
    bool no_jitter;        /* do not add jitter (0..T_ack/4) to T-ACK waits (spec 8.2; for tests) */
    tl_callbacks_t cb;
} tl_config_t;

typedef struct {
    size_t max_payload;     /* without protection */
    size_t max_payload_sec; /* with protection, suite 0x01 (0 if SEC is not built in) */
    uint8_t window;
    uint8_t max_inflight;
    uint8_t max_nodes;
} tl_limits_t;

typedef struct {
    uint32_t tx_data, tx_ack, tx_ctrl, tx_retry, tx_err;
    uint32_t rx_data, rx_ack, rx_ctrl, rx_dup, rx_drop_hdr, rx_drop_net, rx_drop_dst;
    uint32_t res_delivered, res_sent, res_no_ack, res_expired, res_tx_fail;
    uint32_t node_evict;
    uint32_t rx_ack_nonode;  /* ACK from an unknown peer */
    uint32_t rx_drop_ver;    /* discarded for a different wire version (spec 5; distinguishes it from no response) */
    uint32_t tx_win_stop;    /* retransmissions stopped by the window rule (spec 7) */
    uint32_t rx_ack_nomatch; /* ACK that matched no outstanding send (late ACKs, etc.) */
    uint32_t dbg_noack_dt;   /* last NO_ACK: time from the first transmission to the result (us, for investigation) */
    uint32_t dbg_retry_early; /* retransmissions less than 500 us after the previous attempt (for investigation) */
    uint32_t dbg_lag_max;    /* largest delay from reception to core processing (us, for investigation) */
    uint32_t dbg_late_age;   /* unmatched ACK: time since the first transmission of the same sequence number that ended in NO_ACK (last value) */
    uint32_t dbg_send_sum, dbg_send_n;   /* time spent in tl_send (sum in us) and calls (for investigation) */
    uint32_t dbg_lock_sum, dbg_pre_sum, dbg_post_sum; /* tl_send breakdown: until the lock, until the HAL call, after the HAL call (us sums) */
    uint32_t dbg_in_head_sum, dbg_in_lock_sum, dbg_in_proc_sum; /* tl_input breakdown: entry to lock, lock, after lock to on_recv (us sums) */
    uint32_t dbg_deliv_sum, dbg_deliv_n; /* reception to on_recv (sum in us) and count (for investigation) */
    uint16_t dbg_ack_seq, dbg_slot_seq;  /* last unmatched ACK sequence number and the outstanding one for that peer */
    uint32_t hw_ack_ok, hw_ack_fail; /* link-assisted mode: link-layer ACK results */
    uint32_t hw_false_ok;   /* link-layer success not confirmed by a T-ACK (retransmitted; e.g. an Ack meant for another station) */
    uint32_t ack_agg_tx, ack_agg_seqs; /* aggregated ACK frames sent and the sequence numbers in them */
    uint32_t ack_pa;        /* deferred T-ACKs piggybacked on DATA */
    uint32_t hw_late_loss;  /* reported DELIVERED by early result, but the T-ACK never arrived (late loss) */
    uint32_t clock_back;    /* times the HAL clock went back */
    uint32_t full_window;   /* refused: W sends outstanding to the peer */
    uint32_t full_pool;     /* refused: no free slot (including the reserved ones) */
    uint32_t busy_defer;    /* attempts deferred because the peer announced Busy */
    uint32_t peer_restart;  /* peer restarts (epoch changes) detected */
    /* SEC (spec 10) */
    uint32_t sec_tx, sec_rx;          /* protected frames sent and accepted */
    uint32_t sec_hs_start, sec_hs_ok, sec_hs_fail; /* handshakes started, completed, failed (as initiator) */
    uint32_t sec_resp_ok;             /* SEC Resp sent (as responder) */
    uint32_t sec_auth_fail;           /* protected frames that failed verification */
    uint32_t sec_no_session;          /* protected frames for which no session matched */
    uint32_t sec_unprot_drop;         /* unprotected frames discarded from peers that require protection */
    uint32_t sec_replay;              /* protected frames discarded as replays */
    uint32_t sec_hs_ignored;          /* SEC Init/Resp ignored (unknown key, suite, or state) */
    uint32_t sec_resp_bad;            /* SEC Resp whose confirmation did not match */
    uint32_t sec_pre_hit, sec_pre_miss; /* protected frames processed with/without a precomputed initialization */
} tl_stats_t;

struct tl_hal;

/* ---- API (spec 11) ---- */
tl_err_t tl_init(const tl_config_t *cfg, const struct tl_hal *hal);
tl_err_t tl_peer_add(const uint8_t mac[6]);
/* Removes a peer: outstanding sends end with NO_ACK, SEC state is erased, statistics are kept. */
tl_err_t tl_peer_del(const uint8_t mac[6]);
/* dst NULL means group addressed (opt->ack is not allowed). opt NULL means no acknowledgement. */
tl_err_t tl_send(const uint8_t *dst, const void *data, size_t len, const tl_send_opt_t *opt);
tl_err_t tl_set_channel(uint8_t ch);
uint8_t tl_get_channel(void);
tl_err_t tl_channel_move(uint8_t ch, uint16_t after_ms, uint8_t repeat);
uint64_t tl_now(void);
void tl_get_limits(tl_limits_t *out);
void tl_get_stats(tl_stats_t *out);
void tl_clear_stats(void);
/* Changes cfg.ack_after_recv at run time (for comparison). */
void tl_set_ack_after_recv(bool on);
/* Changes cfg.hw_ack at run time. */
void tl_set_hw_ack(bool on);
/* Changes cfg.hw_result_late at run time. */
void tl_set_hw_result_late(bool on);
/* Changes the default T_ack and adaptation (outstanding sends use it from their next attempt). */
tl_err_t tl_set_tack(uint32_t tack_us, bool adaptive);
/* Current T_ack for a peer (to observe the adaptation). */
uint32_t tl_peer_tack(const uint8_t mac[6]);
/* Peer state. TL_ERR_NOPEER if the peer is not known. */
tl_err_t tl_peer_info(const uint8_t mac[6], tl_peer_info_t *out);
/* Slots reserved for peers without an outstanding send (less than TL_MAX_INFLIGHT). */
tl_err_t tl_set_slot_reserve(uint8_t n);
/* Per-peer statistics. life: since the core first remembered the peer (kept by tl_peer_del). conn: reset by
 * tl_peer_add, tl_peer_stats_reset, and a restart of the peer. Either pointer may be NULL. */
tl_err_t tl_peer_stats(const uint8_t mac[6], tl_peer_stats_t *life, tl_peer_stats_t *conn);
tl_err_t tl_peer_stats_reset(const uint8_t mac[6]);
/* Copies up to max event log entries, oldest first, and returns the number copied. *total receives the number
 * of events since start (may be NULL). */
size_t tl_event_log(tl_log_entry_t *out, size_t max, uint32_t *total);
/* Announces "I cannot return acknowledgements for ms" (before a flash write, etc.; spec 8.4). Announce ms = 0
 * when done so that peers resume at once. repeat: number of transmissions (0: 2). Peers that require protection
 * receive an individually addressed, protected copy. */
tl_err_t tl_announce_busy(uint16_t ms, uint8_t repeat);

/* ---- SEC (spec 10) ---- */
/* Sets protection for an added peer. opt NULL or opt->required false turns it off. When required, the core
 * starts a handshake; TL_EV_SEC_ESTABLISHED tells when protected sends are possible. Requires a HAL with rand32.
 * Returns TL_ERR_FULL if TL_SEC_MAX_PEERS peers already use SEC. */
tl_err_t tl_peer_set_sec(const uint8_t mac[6], const tl_sec_opt_t *opt);
/* Starts a new session with the peer (spec 10.6, "when the upper layer requests it"). */
tl_err_t tl_sec_rekey(const uint8_t mac[6]);
/* Precomputes Ascon initializations for frames whose nonce is predictable (spec 10.7, not normative).
 * Call it from an idle, low-priority context. Returns the number of initializations computed (0: nothing to do). */
int tl_sec_idle(void);

#ifdef __cplusplus
}
#endif
#endif /* TA_LINK_H */
