/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link (working name) core. Implements specification 0.1.8 (draft-kodama-talink-00):
 * frame format (4), reception (5), transmission and acknowledgement (6), duplicate detection and epoch (7),
 * timing (8), channel management (9), and SEC (10).
 * C99. No dynamic memory. All state is in static variables in this file (one radio per process).
 */
#include "ta_link.h"

#include <string.h>

#include "ta_link_hal.h"
#if TL_SEC
#include "tl_ascon.h"
#endif

/* Place the frequently used paths (reception, acknowledgement, retransmission) where the flash cache does not
 * affect them. In mimuz-link on ESP32-S3 this shortened the round trip by about 0.1 ms. TL_NO_IRAM disables it. */
#ifndef TL_FAST
#if defined(ESP_PLATFORM) && !defined(TL_NO_IRAM)
#include "esp_attr.h"
#define TL_FAST IRAM_ATTR
#else
#define TL_FAST
#endif
#endif

#define TACK_DEFAULT_US 800u
#define TACK_MIN_DEFAULT_US 500u
#define TACK_MAX_DEFAULT_US 5000u
#define DEDUP_BITS 32
/* Room for the optional fields: Timestamp (4), Piggybacked ACK (2), Epoch (1). */
#define OPT_MAX 7
#define FRAME_MAX (TL_HDR_LEN + TL_SEC_OVH_MAX + OPT_MAX + TL_MAX_PAYLOAD)

static const uint8_t BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

/* ---- Duplicate record (spec 7) ---- */
typedef struct {
    bool valid;
    uint32_t last; /* newest sequence number (16-bit) or counter (32-bit, protected frames) */
    uint32_t bits; /* bit k: last - k was received */
} dup_t;

typedef enum { DUP_NEW = 0, DUP_DUP, DUP_REPLAY } dup_r;

#if TL_SEC
/* ---- SEC state (spec 10) ---- */
typedef struct {
    bool valid;
    uint8_t sid;
    uint8_t ktx[16], krx[16]; /* keys of the sending and the receiving direction */
    uint32_t ack_tx;          /* next ACK counter */
    bool ack_rx_valid;
    uint32_t ack_rx_last;     /* highest ACK counter accepted */
    uint32_t fails;           /* authentication failures with krx */
    uint32_t ctr_start;       /* own DATA/CTRL counter when the session took effect */
} sess_t;

typedef struct {
    bool valid;
    uint8_t sid;
    uint8_t nonce[16];
    tl_ascon_pre_t st;
} pre_t;

enum { HS_NONE = 0, HS_INIT };
enum { SS_NONE = 0, SS_CUR, SS_PREV, SS_PEND };

typedef struct {
    bool used;
    uint8_t node;
    uint8_t suite, key_id, taglen;
    uint8_t K[16];
    sess_t cur;
    /* Previous session, kept for receiving only for PREV_HOLD after a new session takes effect (on both sides), so
     * that retransmissions of frames sent before the change are still accepted. It has its own duplicate record, so
     * that its frames cannot be replayed during that time. */
    sess_t prev;
    dup_t prev_dup;
    uint64_t prev_exp; /* the previous session is discarded at this time (PREV_HOLD after the change) */
    /* Handshake as initiator */
    uint8_t hs;
    uint8_t ri[16];
    uint16_t init_seq;
    uint8_t init_tries;
    uint64_t hs_next, hs_last, hs_hold;
    uint8_t fin_left;
    uint64_t fin_next;
    uint8_t fin_buf[TL_HDR_LEN + TL_SEC_FIELD_LEN + 2 + TL_SEC_TAG_MAX];
    uint8_t fin_len;
    /* Pending session as responder */
    bool pend;
    sess_t pnew;
    uint8_t pri[16], prr[16], pc[16];
    uint16_t resp_seq;
    uint64_t pend_exp;
    /* Precomputed initializations (spec 10.7) */
    pre_t pre_tx, pre_rx, pre_atx, pre_arx;
    uint8_t last_tx_flags, last_rx_flags;
} sec_t;
#endif

/* ---- Peers (added peers and senders remembered for duplicate detection) ---- */
typedef struct {
    bool used;
    bool pinned;       /* added by tl_peer_add (never evicted) */
    uint8_t mac[6];
    dup_t dup;
    uint64_t last_seen_us;
    uint8_t inflight;  /* outstanding sends to this peer */
    uint16_t noack_run;/* consecutive NO_ACK results */
    bool unresp;       /* PEER_UNRESPONSIVE was signalled */
    bool ep_valid;     /* the peer's epoch is known */
    uint8_t ep;
    uint64_t busy_until; /* the peer cannot acknowledge until this core time (0 = not busy) */
    int16_t rssi_avg8[2];/* RSSI moving average (times 8), life and conn */
    tl_peer_stats_t life, conn;
    /* T_ack adaptation (Jacobson and Karels; microseconds times 8 and times 4) */
    bool rtt_valid;
    uint32_t srtt8, rttvar4;
    /* Deferred, aggregated T-ACKs (for HA frames) */
    uint16_t ackq[8];
    uint8_t ackq_n;
    bool ackq_rt;
    uint64_t ack_due;  /* 0 = nothing queued */
    /* Link-assisted mode: time from link-layer success to the T-ACK (same estimator; times 8 and times 4) */
    bool e2e_valid;
    uint32_t e2e_srtt8, e2e_var4;
    uint8_t sec1;      /* SEC entry index + 1 (0 = protection off) */
} node_t;

/* ---- Outstanding acknowledged sends ---- */
typedef struct {
    bool used;
    uint8_t node;       /* index into nodes[] */
    uint16_t seq;
    uint32_t tag;
    uint8_t tries;      /* attempts made (0 while deferred because the peer is busy) */
    uint8_t max_tries;  /* 1 + retry limit */
    bool deferred;      /* deferred because the peer announced Busy */
    bool hw_ok;         /* link-assisted mode: link-layer success; waiting for the T-ACK */
    uint64_t t_hw;      /* time of the link-layer success */
    bool reported;      /* on_result was already called (early result) */
    uint64_t t_first;
    uint64_t t_tx1;     /* time of the first actual transmission (for round-trip samples) */
    uint64_t t_last;
    uint64_t t_timeout; /* next time to give up waiting for the T-ACK */
    uint64_t t_deadline;/* 0 = none */
    uint16_t len;       /* frame length (protected frames include the SEC field and the tag) */
    uint8_t body[FRAME_MAX];
} slot_t;

static struct {
    bool inited;
    tl_config_t cfg;
    const tl_hal_t *hal;
    uint8_t mac[6];
    uint32_t ctr;       /* own DATA/CTRL counter; the Sequence field carries its low 16 bits (spec 10.4) */
    node_t nodes[TL_MAX_NODES];
    slot_t slots[TL_MAX_INFLIGHT];
    tl_stats_t st;
    /* Scheduled channel move */
    uint8_t move_ch;
    uint64_t move_at;   /* 0 = none */
    uint64_t timer_at;  /* time set in the HAL timer (core time) */
    uint8_t slot_reserve; /* slots reserved for peers without an outstanding send */
    /* Clock guard: core time never goes back even if the HAL clock does (spec 8.1) */
    bool clk_init;
    uint64_t clk_last_raw; /* last HAL time read */
    uint64_t clk_off;      /* core time = HAL time + clk_off */
    uint8_t ep;            /* own epoch (random; never stored in non-volatile memory) */
    uint32_t rnd;          /* jitter random state (xorshift32) */
    tl_log_entry_t log[TL_LOG_N];
    uint32_t log_total;
#if TL_SEC
    sec_t sec[TL_SEC_MAX_PEERS];
    volatile uint8_t n_sec; /* peers that require protection (read without the lock as a hint) */
#endif
} S;

/* Records an event, then tells the upper layer (spec 12). t is core time. */
static void emit(tl_event_t ev, const void *arg, const uint8_t *mac, uint32_t val, uint64_t t)
{
    tl_log_entry_t *e = &S.log[S.log_total % TL_LOG_N];
    S.log_total++;
    e->t_us = t;
    e->ev = (uint8_t)ev;
    if (mac) memcpy(e->mac, mac, 6);
    else memset(e->mac, 0, 6);
    e->val = val;
    if (S.cfg.cb.on_event) S.cfg.cb.on_event(ev, arg, S.cfg.cb.user);
}

/* ---- Small helpers ---- */
static TL_FAST void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static TL_FAST uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static TL_FAST void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }
static TL_FAST uint32_t get32(const uint8_t *p) { return (uint32_t)get16(p) | ((uint32_t)get16(p + 2) << 16); }
static TL_FAST bool is_bcast(const uint8_t m[6]) { return memcmp(m, BCAST, 6) == 0; }

/* Core time. If the HAL time goes back, the step is added to clk_off, so core time only stops.
 * Outstanding times stay valid (delayed only by the stopped time). The HAL timer runs on HAL time, so it is
 * set again (timer_at = 0, then timer_update). */
static TL_FAST uint64_t now(void)
{
    uint64_t r = S.hal->now_us(S.hal->ctx);
    if (S.clk_init && r < S.clk_last_raw) {
        uint64_t back = S.clk_last_raw - r;
        S.clk_off += back;
        S.st.clock_back++;
        S.timer_at = 0;
        emit(TL_EV_CLOCK_BACK, &back, NULL, back > 0xffffffffu ? 0xffffffffu : (uint32_t)back, r + S.clk_off);
    }
    S.clk_last_raw = r;
    S.clk_init = true;
    return r + S.clk_off;
}
static TL_FAST void lock(void) { S.hal->lock(S.hal->ctx); }
static TL_FAST void unlock(void) { S.hal->unlock(S.hal->ctx); }

static TL_FAST uint32_t rnd32(void)
{
    uint32_t x = S.rnd ? S.rnd : 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    S.rnd = x;
    return x;
}

static TL_FAST size_t hdr_build(uint8_t *b, uint8_t type, uint8_t flags, uint16_t seq)
{
    b[TL_OFF_VERSION] = TL_VERSION;
    b[TL_OFF_TYPE] = type;
    b[TL_OFF_FLAGS] = flags;
    put16(b + TL_OFF_NET, S.cfg.net_id);
    put16(b + TL_OFF_SEQ, seq);
    return TL_HDR_LEN;
}

static TL_FAST int node_find(const uint8_t mac[6])
{
    for (int i = 0; i < TL_MAX_NODES; i++)
        if (S.nodes[i].used && memcmp(S.nodes[i].mac, mac, 6) == 0) return i;
    return -1;
}

static void stats_clear(tl_peer_stats_t *p, int16_t *avg8)
{
    memset(p, 0, sizeof(*p));
    *avg8 = 0;
}

/* Finds or creates a node. When full, evicts the oldest sender that was not added and has no outstanding send. */
static TL_FAST int node_get(const uint8_t mac[6], bool pin)
{
    int i = node_find(mac);
    if (i >= 0) {
        /* Added again: start new "since connection" statistics */
        if (pin && !S.nodes[i].pinned) stats_clear(&S.nodes[i].conn, &S.nodes[i].rssi_avg8[1]);
        if (pin) S.nodes[i].pinned = true;
        return i;
    }
    int free_i = -1, old_i = -1;
    for (int k = 0; k < TL_MAX_NODES; k++) {
        node_t *n = &S.nodes[k];
        if (!n->used) {
            if (free_i < 0) free_i = k;
        } else if (!n->pinned && n->inflight == 0 && n->sec1 == 0) {
            if (old_i < 0 || n->last_seen_us < S.nodes[old_i].last_seen_us) old_i = k;
        }
    }
    if (free_i < 0) {
        if (old_i < 0) return -1;
        free_i = old_i;
        S.st.node_evict++;
    }
    node_t *n = &S.nodes[free_i];
    memset(n, 0, sizeof(*n));
    n->used = true;
    n->pinned = pin;
    memcpy(n->mac, mac, 6);
    return free_i;
}

static TL_FAST uint32_t node_tack(const node_t *n)
{
    uint32_t t = S.cfg.tack_us;
    if (S.cfg.tack_adaptive && n->rtt_valid) {
        t = n->srtt8 / 8 + n->rttvar4; /* srtt + 4 * rttvar */
        if (t < S.cfg.tack_min_us) t = S.cfg.tack_min_us;
        if (t > S.cfg.tack_max_us) t = S.cfg.tack_max_us;
    }
    return t;
}

/* Link-assisted mode: the HAL reports the transmit status, so the core does not retransmit on T_ack. Resending
 * while the frame waits in the driver queue would congest it further. Only a long backstop remains (T_BACKSTOP). */
#define TL_HW_BACKSTOP_US 30000u

/* T-ACK wait. Jitter of 0..T_ack/4 keeps senders that failed together from retransmitting together (spec 8.2). */
static TL_FAST uint32_t wait_us(const node_t *n)
{
    uint32_t t = node_tack(n);
    if (!S.cfg.no_jitter) t += rnd32() % (t / 4 + 1);
    return t;
}

/* The peer can acknowledge again: send the deferred attempts now. */
static TL_FAST void busy_clear(int ni, uint64_t t)
{
    S.nodes[ni].busy_until = 0;
    for (int i = 0; i < TL_MAX_INFLIGHT; i++) {
        slot_t *s = &S.slots[i];
        if (s->used && s->node == ni && s->deferred) s->t_timeout = t;
    }
}

#define PS_INC(n, f) do { (n)->life.f++; (n)->conn.f++; } while (0)

static TL_FAST void rssi_note(node_t *n, int8_t rssi)
{
    tl_peer_stats_t *ps[2] = {&n->life, &n->conn};
    for (int k = 0; k < 2; k++) {
        tl_peer_stats_t *p = ps[k];
        if (p->rssi_n == 0) {
            p->rssi_min = p->rssi_max = p->rssi_avg = rssi;
            n->rssi_avg8[k] = (int16_t)(rssi * 8);
        } else {
            if (rssi < p->rssi_min) p->rssi_min = rssi;
            if (rssi > p->rssi_max) p->rssi_max = rssi;
            n->rssi_avg8[k] = (int16_t)(n->rssi_avg8[k] + rssi - n->rssi_avg8[k] / 8);
            p->rssi_avg = (int8_t)(n->rssi_avg8[k] / 8);
        }
        p->rssi_n++;
    }
}

/* Checks the peer's epoch. If it changed, the peer restarted: reset its duplicate record (spec 7). */
static TL_FAST void epoch_note(node_t *n, uint8_t ep, uint64_t t)
{
    if (n->ep_valid && n->ep == ep) return;
    bool restarted = n->ep_valid;
    n->ep_valid = true;
    n->ep = ep;
    if (!restarted) return;
    n->dup.valid = false;
    n->busy_until = 0;
    S.st.peer_restart++;
    n->life.restarts++;
    stats_clear(&n->conn, &n->rssi_avg8[1]);
    n->conn.restarts = 1;
    tl_peer_ev_t ev;
    memcpy(ev.mac, n->mac, 6);
    ev.noack_run = n->noack_run;
    emit(TL_EV_PEER_RESTARTED, &ev, n->mac, ep, t);
}

static TL_FAST void rtt_sample(node_t *n, uint32_t r)
{
    if (!n->rtt_valid) {
        n->srtt8 = r * 8;
        n->rttvar4 = r * 2; /* rttvar = r/2 */
        n->rtt_valid = true;
        return;
    }
    int32_t err = (int32_t)r - (int32_t)(n->srtt8 / 8);
    n->srtt8 = (uint32_t)((int32_t)n->srtt8 + err); /* srtt += err/8 */
    if (err < 0) err = -err;
    n->rttvar4 = (uint32_t)((int32_t)n->rttvar4 + (err - (int32_t)(n->rttvar4 / 4))); /* rttvar += (|err| - rttvar)/4 */
}

/* Duplicate record (spec 7). wide: protected frames, compared with the 32-bit counter; a frame more than the
 * window behind is a replay and is discarded. Otherwise 16-bit sequence numbers; a frame far behind starts a
 * new exchange. */
static TL_FAST dup_r dedup(dup_t *r, uint32_t v, bool wide)
{
    if (!wide) v &= 0xffffu;
    if (!r->valid) {
        r->valid = true;
        r->last = v;
        r->bits = 1;
        return DUP_NEW;
    }
    int32_t d = wide ? (int32_t)(v - r->last) : (int32_t)(int16_t)(uint16_t)(v - r->last);
    if (d > 0) {
        r->bits = (d < DEDUP_BITS) ? ((r->bits << d) | 1u) : 1u;
        r->last = v;
        return DUP_NEW;
    }
    if (d == 0) return DUP_DUP;
    uint32_t back = (uint32_t)(-(int64_t)d);
    if (back < DEDUP_BITS) {
        uint32_t bit = 1u << back;
        if (r->bits & bit) return DUP_DUP;
        r->bits |= bit;
        return DUP_NEW;
    }
    if (wide) return DUP_REPLAY;
    /* More than the window behind: the start of a new exchange */
    r->last = v;
    r->bits = 1;
    return DUP_NEW;
}

/* Sets the HAL timer to the next time the core must run. */
static TL_FAST void timer_update(void)
{
    uint64_t at = 0;
#define AT_MIN(x) do { uint64_t x_ = (x); if (x_ && (at == 0 || x_ < at)) at = x_; } while (0)
    for (int i = 0; i < TL_MAX_INFLIGHT; i++) {
        slot_t *s = &S.slots[i];
        if (!s->used) continue;
        uint64_t t = s->t_timeout;
        if (s->t_deadline && s->t_deadline < t) t = s->t_deadline;
        AT_MIN(t);
    }
    AT_MIN(S.move_at);
    for (int i = 0; i < TL_MAX_NODES; i++)
        if (S.nodes[i].used) AT_MIN(S.nodes[i].ack_due);
#if TL_SEC
    for (int i = 0; i < TL_SEC_MAX_PEERS; i++) {
        sec_t *e = &S.sec[i];
        if (!e->used) continue;
        if (e->hs == HS_INIT) AT_MIN(e->hs_next);
        if (e->fin_left) AT_MIN(e->fin_next);
        if (e->pend) AT_MIN(e->pend_exp);
        if (e->prev.valid) AT_MIN(e->prev_exp);
    }
#endif
#undef AT_MIN
    /* Set the timer again only when it has to fire earlier. If it may fire later, or nothing is waiting, leave
     * it (an early wake-up only makes tl_timer_fire decide again). Setting the timer takes about 8 us on ESP32-C6,
     * which added latency when done on every send and receive (measured 2026-12-21). */
    if (!at) return;
    if (S.timer_at && S.timer_at <= at) return;
    S.timer_at = at;
    /* The HAL takes HAL time. at is not earlier than the current core time, so it is at least clk_off. */
    S.hal->timer_set(S.hal->ctx, at - S.clk_off);
}

/* Counts responses (spec 6.9; what to do is decided by the upper layer). */
static TL_FAST void peer_note(node_t *n, bool delivered, uint64_t t)
{
    tl_peer_ev_t ev;
    memcpy(ev.mac, n->mac, 6);
    if (delivered) {
        ev.noack_run = n->noack_run;
        bool was = n->unresp;
        n->noack_run = 0;
        n->unresp = false;
        if (was) emit(TL_EV_PEER_RESPONSIVE, &ev, n->mac, ev.noack_run, t);
        return;
    }
    if (n->noack_run < 0xffff) n->noack_run++;
    if (S.cfg.unresp_after && !n->unresp && n->noack_run >= S.cfg.unresp_after) {
        n->unresp = true;
        ev.noack_run = n->noack_run;
        PS_INC(n, unresp_count);
        n->life.t_last_unresp_us = n->conn.t_last_unresp_us = t;
        emit(TL_EV_PEER_UNRESPONSIVE, &ev, n->mac, ev.noack_run, t);
    }
}

/* For investigation: the last sends that ended in NO_ACK, to measure how late an unmatched ACK arrived. */
static uint16_t dbg_na_seq[8];
static uint64_t dbg_na_t[8];
static unsigned dbg_na_i;

static TL_FAST void slot_finish(slot_t *s, tl_result_t r, uint64_t t)
{
    node_t *n = &S.nodes[s->node];
    if (n->inflight) n->inflight--;
    s->used = false;
    if (s->reported) {
        /* The upper layer was already told DELIVERED (early result); only count the outcome */
        if (r != TL_R_DELIVERED) S.st.hw_late_loss++;
        return;
    }
    switch (r) {
    case TL_R_DELIVERED: {
        S.st.res_delivered++;
        PS_INC(n, deliv);
        if (s->tries == 1) PS_INC(n, first_ok);
        unsigned k = s->tries ? (unsigned)s->tries - 1u : 0u;
        if (k >= TL_HIST_N) k = TL_HIST_N - 1;
        n->life.hist[k]++;
        n->conn.hist[k]++;
        break;
    }
    case TL_R_NO_ACK:
        S.st.res_no_ack++;
        PS_INC(n, noack);
        S.st.dbg_noack_dt = (uint32_t)(t - s->t_first);
        dbg_na_seq[dbg_na_i & 7] = s->seq;
        dbg_na_t[dbg_na_i++ & 7] = s->t_first;
        break;
    case TL_R_EXPIRED: S.st.res_expired++; PS_INC(n, expired); break;
    case TL_R_TX_FAIL: S.st.res_tx_fail++; break;
    default: break;
    }
    if (S.cfg.cb.on_result) {
        tl_tx_info_t info = {s->tries, s->t_first, t, s->seq};
        S.cfg.cb.on_result(s->tag, r, &info, S.cfg.cb.user);
    }
}

static TL_FAST int hal_tx(const uint8_t dst[6], const uint8_t *b, size_t len)
{
    return S.hal->tx(S.hal->ctx, dst, b, len);
}

/* ================================================================
 * SEC (spec 10)
 * ================================================================ */
#if TL_SEC
static const uint8_t KDF_Z[] = "ta-link session"; /* customization string (15 octets, without the NUL) */

static TL_FAST sec_t *node_sec(const node_t *n) { return n->sec1 ? &S.sec[n->sec1 - 1] : NULL; }

static void wipe(void *p, size_t n)
{
    volatile uint8_t *v = (volatile uint8_t *)p;
    while (n--) *v++ = 0;
}

static void rand_fill(uint8_t *p, size_t n)
{
    while (n) {
        uint32_t r = S.hal->rand32(S.hal->ctx);
        for (int k = 0; k < 4 && n; k++, n--) *p++ = (uint8_t)(r >> (8 * k));
    }
}

static bool ct_eq(const uint8_t *a, const uint8_t *b, size_t n)
{
    uint8_t d = 0;
    for (size_t i = 0; i < n; i++) d |= (uint8_t)(a[i] ^ b[i]);
    return d == 0;
}

/* Key derivation (spec 10.6): K_IR || K_RI || C = Ascon-CXOF128(X, 384, "ta-link session"). */
static void sec_derive(const sec_t *e, uint8_t sid, const uint8_t mac_i[6], const uint8_t mac_r[6],
                       const uint8_t ri[16], const uint8_t rr[16], uint8_t out[48])
{
    uint8_t x[16 + 3 + 2 + 6 + 6 + 16 + 16];
    size_t o = 0;
    memcpy(x + o, e->K, 16); o += 16;
    x[o++] = e->suite;
    x[o++] = e->key_id;
    x[o++] = sid;
    put16(x + o, S.cfg.net_id); o += 2;
    memcpy(x + o, mac_i, 6); o += 6;
    memcpy(x + o, mac_r, 6); o += 6;
    memcpy(x + o, ri, 16); o += 16;
    memcpy(x + o, rr, 16); o += 16;
    tl_ascon_cxof128(out, 48, x, o, KDF_Z, sizeof KDF_Z - 1);
    wipe(x, sizeof x);
}

/* Nonce (spec 10.4): the header and the SEC field as sent (10 octets) with RT cleared, then 6 zero octets. */
static TL_FAST void sec_nonce(uint8_t n[16], const uint8_t *f)
{
    memcpy(n, f, TL_HDR_LEN + TL_SEC_FIELD_LEN);
    n[TL_OFF_FLAGS] &= (uint8_t)~TL_F_RT;
    memset(n + TL_HDR_LEN + TL_SEC_FIELD_LEN, 0, 16 - TL_HDR_LEN - TL_SEC_FIELD_LEN);
}

static TL_FAST const tl_ascon_pre_t *pre_use(pre_t *p, uint8_t sid, const uint8_t n[16])
{
    if (p && p->valid && p->sid == sid && memcmp(p->nonce, n, 16) == 0) {
        p->valid = false;
        S.st.sec_pre_hit++;
        return &p->st;
    }
    if (p) p->valid = false;
    S.st.sec_pre_miss++;
    return NULL;
}

/* Writes the header and the SEC field of a protected frame. Returns the offset of the plaintext. */
static TL_FAST size_t sec_hdr(uint8_t *b, uint8_t type, uint8_t flags, uint32_t ctr, const sess_t *ss)
{
    hdr_build(b, type, (uint8_t)(flags | TL_F_SEC), (uint16_t)ctr);
    b[TL_HDR_LEN] = ss->sid;
    put16(b + TL_HDR_LEN + 1, (uint16_t)(ctr >> 16));
    return TL_HDR_LEN + TL_SEC_FIELD_LEN;
}

/* Protects a frame in place: f holds the header, the SEC field, and plen octets of plaintext. Appends the tag
 * and returns the frame length. */
static TL_FAST size_t sec_seal(sec_t *e, const sess_t *ss, pre_t *pre, uint8_t *f, size_t plen)
{
    uint8_t n[16];
    sec_nonce(n, f);
    const tl_ascon_pre_t *p = pre_use(pre, ss->sid, n);
    uint8_t *pt = f + TL_HDR_LEN + TL_SEC_FIELD_LEN;
    tl_ascon_aead_seal(pt, pt + plen, e->taglen, pt, plen, n, ss->ktx, p);
    S.st.sec_tx++;
    return TL_HDR_LEN + TL_SEC_FIELD_LEN + plen + e->taglen;
}

static void sec_pre_clear(sec_t *e)
{
    e->pre_tx.valid = e->pre_rx.valid = e->pre_atx.valid = e->pre_arx.valid = false;
}

static void sec_hs_send_init(sec_t *e)
{
    uint8_t b[TL_HDR_LEN + 1 + 1 + 2 + 16];
    size_t o = hdr_build(b, TL_T_CTRL, 0, e->init_seq);
    b[o++] = S.ep;
    b[o++] = TL_CTRL_SEC_INIT;
    b[o++] = e->suite;
    b[o++] = e->key_id;
    memcpy(b + o, e->ri, 16); o += 16;
    if (hal_tx(S.nodes[e->node].mac, b, o) == 0) S.st.tx_ctrl++;
    else S.st.tx_err++;
}

static void sec_send_resp(sec_t *e)
{
    uint8_t b[TL_HDR_LEN + 1 + 1 + 3 + 16 + 16];
    size_t o = hdr_build(b, TL_T_CTRL, 0, e->resp_seq);
    b[o++] = S.ep;
    b[o++] = TL_CTRL_SEC_RESP;
    b[o++] = e->suite;
    b[o++] = e->key_id;
    b[o++] = e->pnew.sid;
    memcpy(b + o, e->prr, 16); o += 16;
    memcpy(b + o, e->pc, 16); o += 16;
    if (hal_tx(S.nodes[e->node].mac, b, o) == 0) S.st.tx_ctrl++;
    else S.st.tx_err++;
}

/* Starts a handshake as initiator (spec 10.6). forced: requested by the upper layer (ignores the hold-off). */
static void sec_hs_start(sec_t *e, uint64_t t, bool forced)
{
    if (e->hs == HS_INIT) return;
    if (!forced) {
        if (t < e->hs_hold) return;
        if (e->hs_last && t - e->hs_last < TL_SEC_HS_WAIT_US) return;
    }
    rand_fill(e->ri, 16);
    e->init_seq = (uint16_t)S.ctr++;
    e->init_tries = 1;
    e->hs = HS_INIT;
    e->hs_last = t;
    e->hs_next = t + TL_SEC_HS_WAIT_US;
    S.st.sec_hs_start++;
    sec_hs_send_init(e);
    timer_update();
}

static void sec_emit(tl_event_t ev, const sec_t *e, uint8_t sid, bool initiator, uint64_t t)
{
    tl_sec_ev_t a;
    memcpy(a.mac, S.nodes[e->node].mac, 6);
    a.session_id = sid;
    a.initiator = initiator;
    emit(ev, &a, a.mac, sid, t);
}

/* Erases all session state of an entry (keys included). The long-term key and settings stay. */
static void sec_reset(sec_t *e)
{
    wipe(&e->cur, sizeof e->cur);
    wipe(&e->prev, sizeof e->prev);
    wipe(&e->pnew, sizeof e->pnew);
    wipe(e->ri, 16);
    wipe(e->pri, 16);
    wipe(e->prr, 16);
    wipe(e->pc, 16);
    wipe(e->fin_buf, sizeof e->fin_buf);
    memset(&e->prev_dup, 0, sizeof e->prev_dup);
    e->hs = HS_NONE;
    e->pend = false;
    e->fin_left = 0;
    e->hs_hold = 0;
    sec_pre_clear(e);
}

/* SEC Resp received by the initiator (spec 10.6, initiator steps 2 and 3). */
static void sec_on_resp(sec_t *e, const uint8_t *p, size_t n, uint64_t t)
{
    if (n < 3 + 16 + 16 || e->hs != HS_INIT || p[0] != e->suite || p[1] != e->key_id || p[2] == 0) {
        S.st.sec_hs_ignored++;
        return;
    }
    node_t *nd = &S.nodes[e->node];
    uint8_t sid = p[2], out[48];
    sec_derive(e, sid, S.mac, nd->mac, e->ri, p + 3, out);
    if (!ct_eq(out + 32, p + 19, 16)) {
        S.st.sec_resp_bad++;
        wipe(out, sizeof out);
        return;
    }
    /* The new session takes effect for sending; the current one is kept for receiving only, for PREV_HOLD. */
    if (e->cur.valid) {
        e->prev = e->cur;
        e->prev_dup = nd->dup;
        e->prev_exp = t + TL_SEC_PREV_HOLD_US;
    } else {
        wipe(&e->prev, sizeof e->prev);
    }
    memset(&e->cur, 0, sizeof e->cur);
    e->cur.valid = true;
    e->cur.sid = sid;
    memcpy(e->cur.ktx, out, 16);
    memcpy(e->cur.krx, out + 16, 16);
    e->cur.ctr_start = S.ctr;
    wipe(out, sizeof out);
    nd->dup.valid = false;
    e->hs = HS_NONE;
    e->hs_hold = 0;
    e->pend = false; /* a crossing responder state is no longer needed */
    sec_pre_clear(e);
    /* SEC Fin, protected with the new session; repetitions are the same octets */
    uint32_t ctr = S.ctr++;
    size_t o = sec_hdr(e->fin_buf, TL_T_CTRL, 0, ctr, &e->cur);
    e->fin_buf[o++] = S.ep;
    e->fin_buf[o++] = TL_CTRL_SEC_FIN;
    e->fin_len = (uint8_t)sec_seal(e, &e->cur, NULL, e->fin_buf, 2);
    if (hal_tx(nd->mac, e->fin_buf, e->fin_len) == 0) S.st.tx_ctrl++;
    else S.st.tx_err++;
    e->fin_left = TL_SEC_FIN_REP - 1;
    e->fin_next = t + 1000u;
    S.st.sec_hs_ok++;
    sec_emit(TL_EV_SEC_ESTABLISHED, e, sid, true, t);
    timer_update();
}

/* SEC Init received by the responder (spec 10.6, responder steps 1 to 3). */
static void sec_on_init(sec_t *e, const uint8_t src[6], const uint8_t *p, size_t n, uint64_t t)
{
    if (n < 2 + 16 || p[0] != e->suite || p[1] != e->key_id) {
        S.st.sec_hs_ignored++;
        return;
    }
    const uint8_t *ri = p + 2;
    if (e->hs == HS_INIT) {
        /* Crossing SEC Init: the TLE with the lower MAC address stays the initiator */
        if (memcmp(S.mac, src, 6) < 0) {
            S.st.sec_hs_ignored++;
            return;
        }
        e->hs = HS_NONE;
    }
    if (e->pend && memcmp(e->pri, ri, 16) == 0) {
        sec_send_resp(e); /* a repeated SEC Init: the same SEC Resp again */
        return;
    }
    uint8_t sid;
    do {
        sid = (uint8_t)S.hal->rand32(S.hal->ctx);
    } while (sid == 0 || (e->cur.valid && sid == e->cur.sid) || (e->prev.valid && sid == e->prev.sid));
    uint8_t out[48];
    memcpy(e->pri, ri, 16);
    rand_fill(e->prr, 16);
    sec_derive(e, sid, src, S.mac, e->pri, e->prr, out);
    memset(&e->pnew, 0, sizeof e->pnew);
    e->pnew.valid = true;
    e->pnew.sid = sid;
    memcpy(e->pnew.ktx, out + 16, 16); /* responder sends with K_RI */
    memcpy(e->pnew.krx, out, 16);      /* and receives with K_IR */
    memcpy(e->pc, out + 32, 16);
    wipe(out, sizeof out);
    e->pend = true;
    e->pend_exp = t + TL_SEC_HS_PENDING_US;
    e->resp_seq = (uint16_t)S.ctr++;
    S.st.sec_resp_ok++;
    sec_send_resp(e);
    timer_update();
}

/* Numbers of the current session used so far: the own DATA/CTRL counter (shared by all destinations) or the ACK
 * counter, whichever is larger. The receiver compares counters as signed 32-bit values, so a session can be used
 * for less than 2^31 numbers (spec 10.4). */
#define SEC_CTR_REKEY 0x70000000u /* start a new session */
#define SEC_CTR_LIMIT 0x7FFFFF00u /* do not send with the session any more */
static TL_FAST uint32_t sec_used(const sec_t *e)
{
    uint32_t d = S.ctr - e->cur.ctr_start;
    return d > e->cur.ack_tx ? d : e->cur.ack_tx;
}

/* Sends a protected ACK for the given sequence numbers with the current session. */
static TL_FAST void sec_send_ack(sec_t *e, const uint16_t *seqs, uint8_t cnt, bool rt)
{
    if (!e->cur.valid || sec_used(e) >= SEC_CTR_LIMIT) return;
    uint8_t b[TL_HDR_LEN + TL_SEC_FIELD_LEN + 2 * 8 + TL_SEC_TAG_MAX];
    uint32_t ctr = e->cur.ack_tx++;
    size_t o = sec_hdr(b, TL_T_ACK, rt ? TL_F_RT : 0, ctr, &e->cur);
    for (uint8_t k = 0; k < cnt; k++, o += 2) put16(b + o, seqs[k]);
    size_t len = sec_seal(e, &e->cur, &e->pre_atx, b, o - TL_HDR_LEN - TL_SEC_FIELD_LEN);
    if (hal_tx(S.nodes[e->node].mac, b, len) == 0) S.st.tx_ack++;
    else S.st.tx_err++;
}

/* Checks whether a send to node ni may go out. Returns the SEC entry to use (NULL: unprotected), or sets *err. */
static TL_FAST sec_t *sec_for_send(int ni, uint64_t t, tl_err_t *err)
{
    *err = TL_OK;
    if (ni < 0) return NULL;
    sec_t *e = node_sec(&S.nodes[ni]);
    if (!e) return NULL;
    uint32_t used = sec_used(e);
    if (!e->cur.valid || used >= SEC_CTR_LIMIT) {
        sec_hs_start(e, t, false);
        *err = TL_ERR_NOSESSION;
        return NULL;
    }
    if (used >= SEC_CTR_REKEY) sec_hs_start(e, t, false);
    return e;
}

/* Protected Busy or Channel move to every peer that requires protection (spec 8.4, 9.1). */
static void sec_ctrl_all(uint32_t ctr, const uint8_t *body, size_t blen, uint8_t repeat)
{
    for (int i = 0; i < TL_SEC_MAX_PEERS; i++) {
        sec_t *e = &S.sec[i];
        if (!e->used || !e->cur.valid || sec_used(e) >= SEC_CTR_LIMIT) continue;
        uint8_t b[TL_HDR_LEN + TL_SEC_FIELD_LEN + 1 + 4 + TL_SEC_TAG_MAX];
        size_t o = sec_hdr(b, TL_T_CTRL, 0, ctr, &e->cur);
        b[o++] = S.ep;
        memcpy(b + o, body, blen);
        o += blen;
        size_t len = sec_seal(e, &e->cur, NULL, b, o - TL_HDR_LEN - TL_SEC_FIELD_LEN);
        for (uint8_t r = 0; r < repeat; r++) {
            if (hal_tx(S.nodes[e->node].mac, b, len) == 0) S.st.tx_ctrl++;
            else S.st.tx_err++;
        }
    }
}

/* Timer work for SEC: SEC Init retries, SEC Fin repetitions, pending sessions that expire. */
static void sec_timer(uint64_t t)
{
    for (int i = 0; i < TL_SEC_MAX_PEERS; i++) {
        sec_t *e = &S.sec[i];
        if (!e->used) continue;
        if (e->hs == HS_INIT && t >= e->hs_next) {
            if (e->init_tries >= TL_SEC_HS_TRIES) {
                e->hs = HS_NONE;
                e->hs_hold = t + TL_SEC_HS_PENDING_US; /* no automatic retry for a while after a failure */
                S.st.sec_hs_fail++;
                sec_emit(TL_EV_SEC_FAILED, e, 0, true, t);
            } else {
                e->init_tries++;
                e->hs_next = t + TL_SEC_HS_WAIT_US;
                sec_hs_send_init(e);
            }
        }
        if (e->fin_left && t >= e->fin_next) {
            if (hal_tx(S.nodes[e->node].mac, e->fin_buf, e->fin_len) == 0) S.st.tx_ctrl++;
            else S.st.tx_err++;
            e->fin_left--;
            e->fin_next = t + 1000u;
        }
        if (e->pend && t >= e->pend_exp) {
            e->pend = false;
            wipe(&e->pnew, sizeof e->pnew);
        }
        if (e->prev.valid && t >= e->prev_exp) wipe(&e->prev, sizeof e->prev);
        /* Also for a peer that is not being sent to, and for ACKs */
        if (e->cur.valid && sec_used(e) >= SEC_CTR_REKEY) sec_hs_start(e, t, false);
    }
}
#endif /* TL_SEC */

/* Sends an ACK frame for the given sequence numbers (protected if the peer requires it). */
static TL_FAST void ack_tx(int ni, const uint8_t dst[6], const uint16_t *seqs, uint8_t cnt, bool rt)
{
#if TL_SEC
    if (ni >= 0) {
        sec_t *e = node_sec(&S.nodes[ni]);
        if (e) {
            sec_send_ack(e, seqs, cnt, rt);
            return;
        }
    }
#else
    (void)ni;
#endif
    /* The Sequence field carries the first acknowledged sequence number; the others follow the header. The number
     * of sequence numbers is known from the frame length (spec 4.8.2). */
    uint8_t b[TL_HDR_LEN + 2 * 7];
    size_t o = hdr_build(b, TL_T_ACK, rt ? TL_F_RT : 0, seqs[0]);
    for (uint8_t k = 1; k < cnt; k++, o += 2) put16(b + o, seqs[k]);
    if (hal_tx(dst, b, o) == 0) S.st.tx_ack++;
    else S.st.tx_err++;
}

/* Sends the deferred T-ACKs as one ACK frame (an ACK frame carries several sequence numbers, spec 4.8.2).
 * RT is set if any acknowledged DATA frame had RT, so that the sender takes correct round-trip samples. */
static TL_FAST void ack_flush(int ni)
{
    node_t *n = &S.nodes[ni];
    if (!n->ackq_n) { n->ack_due = 0; return; }
    S.st.ack_agg_tx++;
    S.st.ack_agg_seqs += n->ackq_n;
    uint16_t q[8];
    uint8_t cnt = n->ackq_n;
    bool rt = n->ackq_rt;
    memcpy(q, n->ackq, sizeof q);
    n->ackq_n = 0;
    n->ackq_rt = false;
    n->ack_due = 0;
    ack_tx(ni, n->mac, q, cnt, rt);
}

/* If exactly one deferred T-ACK is pending, takes it to piggyback it on a DATA frame being sent (PA). Only
 * done when sending anyway, so it never waits to piggyback (spec 6.7). Returns the sequence number, or -1. */
static TL_FAST int pa_take(int ni, uint64_t t)
{
    if (ni < 0) return -1;
    node_t *q = &S.nodes[ni];
    if (q->ackq_n != 1 || q->ackq_rt || q->busy_until > t) return -1;
    int v = q->ackq[0];
    q->ackq_n = 0;
    q->ack_due = 0;
    S.st.ack_pa++;
    return v;
}

static TL_FAST uint32_t ack_delay(void) { return S.cfg.ack_delay_us ? S.cfg.ack_delay_us : 2000u; }

/* E2E_WAIT (spec 8.3): fixed if configured; otherwise from per-peer samples. Too short a wait retransmits
 * frames that were delivered, which adds congestion (measured 2026-12-21). */
static TL_FAST uint32_t e2e_wait(const node_t *n)
{
    if (S.cfg.e2e_wait_us) return S.cfg.e2e_wait_us;
    if (!n->e2e_valid) return ack_delay() + 4000u;
    uint32_t w = n->e2e_srtt8 / 8 + n->e2e_var4 + 500u; /* srtt + 4 * rttvar + margin */
    uint32_t lo = ack_delay() + 500u;
    if (w < lo) w = lo;
    if (w > 30000u) w = 30000u;
    return w;
}

static TL_FAST void e2e_sample(node_t *n, uint32_t r)
{
    if (!n->e2e_valid) {
        n->e2e_srtt8 = r * 8;
        n->e2e_var4 = r * 2;
        n->e2e_valid = true;
        return;
    }
    int32_t err = (int32_t)r - (int32_t)(n->e2e_srtt8 / 8);
    n->e2e_srtt8 = (uint32_t)((int32_t)n->e2e_srtt8 + err);
    if (err < 0) err = -err;
    n->e2e_var4 = (uint32_t)((int32_t)n->e2e_var4 + (err - (int32_t)(n->e2e_var4 / 4)));
}

/* ack_rt: the ACK had RT (it acknowledges a retransmitted DATA frame). Without RT it acknowledges a first
 * attempt, which gives an unambiguous round-trip sample (Karn). */
static TL_FAST void ack_received(int ni, uint16_t seq, uint64_t t, bool ack_rt)
{
    for (int i = 0; i < TL_MAX_INFLIGHT; i++) {
        slot_t *s = &S.slots[i];
        if (!s->used || s->node != ni || s->seq != seq) continue;
        if (!ack_rt && s->tries && !(s->body[TL_OFF_FLAGS] & TL_F_HA)) rtt_sample(&S.nodes[ni], (uint32_t)(t - s->t_tx1));
        if (s->hw_ok && s->tries == 1 && !ack_rt) e2e_sample(&S.nodes[ni], (uint32_t)(t - s->t_hw));
        slot_finish(s, TL_R_DELIVERED, t);
        peer_note(&S.nodes[ni], true, t);
        return;
    }
    S.st.rx_ack_nomatch++;
    S.st.dbg_ack_seq = seq;
    for (int i = 0; i < 8; i++)
        if (dbg_na_seq[i] == seq && dbg_na_t[i]) S.st.dbg_late_age = (uint32_t)(t - dbg_na_t[i]);
    for (int i = 0; i < TL_MAX_INFLIGHT; i++)
        if (S.slots[i].used && S.slots[i].node == ni) { S.st.dbg_slot_seq = S.slots[i].seq; break; }
}

/* ---- API ---- */
tl_err_t tl_init(const tl_config_t *cfg, const tl_hal_t *hal)
{
    if (!cfg || !hal || !hal->tx || !hal->now_us || !hal->timer_set || !hal->lock || !hal->unlock || !hal->get_mac)
        return TL_ERR_ARG;
    memset(&S, 0, sizeof(S));
    S.cfg = *cfg;
    if (!S.cfg.tack_us) S.cfg.tack_us = TACK_DEFAULT_US;
    if (!S.cfg.tack_min_us) S.cfg.tack_min_us = TACK_MIN_DEFAULT_US;
    if (!S.cfg.tack_max_us) S.cfg.tack_max_us = TACK_MAX_DEFAULT_US;
    S.hal = hal;
    S.slot_reserve = TL_SLOT_RESERVE < TL_MAX_INFLIGHT ? TL_SLOT_RESERVE : TL_MAX_INFLIGHT - 1;
    hal->get_mac(hal->ctx, S.mac);
    {
        uint32_t r = hal->rand32 ? hal->rand32(hal->ctx) : 0;
        uint64_t t = now();
        /* Without a HAL random source, derive the seed from the time since boot and the MAC address
         * (weak, but never 0). SEC requires a real random source (tl_peer_set_sec). */
        r ^= (uint32_t)t ^ (uint32_t)(t >> 32) ^ ((uint32_t)S.mac[5] << 24) ^ ((uint32_t)S.mac[4] << 16);
        S.rnd = r ? r : 1u;
        S.ep = (uint8_t)(rnd32() >> 24);
        S.ctr = rnd32(); /* start from a different sequence number at each start (spec 4.5) */
    }
    S.inited = true;
    return TL_OK;
}

tl_err_t tl_peer_add(const uint8_t mac[6])
{
    if (!S.inited || !mac || is_bcast(mac)) return TL_ERR_ARG;
    lock();
    int i = node_get(mac, true);
    unlock();
    return i < 0 ? TL_ERR_FULL : TL_OK;
}

tl_err_t tl_peer_del(const uint8_t mac[6])
{
    if (!S.inited || !mac) return TL_ERR_ARG;
    lock();
    int i = node_find(mac);
    if (i >= 0) {
        /* Outstanding sends end with NO_ACK */
        for (int k = 0; k < TL_MAX_INFLIGHT; k++)
            if (S.slots[k].used && S.slots[k].node == i) slot_finish(&S.slots[k], TL_R_NO_ACK, now());
#if TL_SEC
        sec_t *e = node_sec(&S.nodes[i]);
        if (e) {
            sec_reset(e);
            wipe(e, sizeof *e);
            S.nodes[i].sec1 = 0;
            S.nodes[i].dup.valid = false;
            S.n_sec--;
        }
#endif
        /* Statistics and duplicate detection are kept; the node may be evicted again */
        S.nodes[i].pinned = false;
        timer_update();
    }
    unlock();
    return i < 0 ? TL_ERR_NOPEER : TL_OK;
}

static TL_FAST tl_err_t tl_send_in(const uint8_t *dst, const void *data, size_t len, const tl_send_opt_t *opt);

TL_FAST tl_err_t tl_send(const uint8_t *dst, const void *data, size_t len, const tl_send_opt_t *opt)
{
    if (!S.inited) return TL_ERR_STATE;
#if TL_PROF
    uint64_t t0 = S.hal->now_us(S.hal->ctx);
    tl_err_t e = tl_send_in(dst, data, len, opt);
    S.st.dbg_send_sum += (uint32_t)(S.hal->now_us(S.hal->ctx) - t0);
    S.st.dbg_send_n++;
    return e;
#else
    return tl_send_in(dst, data, len, opt);
#endif
}

/* Writes the header, the SEC field (protected frames), the optional fields, the epoch, and the data.
 * Returns the frame length (protected frames include the tag). */
static TL_FAST size_t data_build(uint8_t *b, void *e_, uint8_t flags, uint32_t ctr, uint64_t t, bool want_ts, int pa,
                                 const void *data, size_t len)
{
    size_t o;
#if TL_SEC
    sec_t *e = (sec_t *)e_;
    if (e) o = sec_hdr(b, TL_T_DATA, flags, ctr, &e->cur);
    else
#else
    (void)e_;
#endif
        o = hdr_build(b, TL_T_DATA, flags, (uint16_t)ctr);
    if (want_ts) { put32(b + o, (uint32_t)t); o += 4; }
    if (pa >= 0) { put16(b + o, (uint16_t)pa); o += 2; }
    b[o++] = S.ep;
    if (len) memcpy(b + o, data, len);
    o += len;
#if TL_SEC
    if (e) {
        e->last_tx_flags = (uint8_t)(flags | TL_F_SEC);
        return sec_seal(e, &e->cur, &e->pre_tx, b, o - TL_HDR_LEN - TL_SEC_FIELD_LEN);
    }
#endif
    return o;
}

static TL_FAST tl_err_t tl_send_in(const uint8_t *dst, const void *data, size_t len, const tl_send_opt_t *opt)
{
    if (!S.inited) return TL_ERR_STATE;
    if (len > TL_MAX_PAYLOAD || (!data && len)) return TL_ERR_SIZE;
    bool want_ack = opt && opt->ack;
    bool want_ts = opt && opt->ts;
    bool group = !dst || is_bcast(dst);
    if (want_ack && group) return TL_ERR_ARG; /* no acknowledgement for group addressed sends */
    if (want_ack && S.cfg.net_id == TL_NET_ANY) return TL_ERR_ARG; /* DATA with 0xFFFF requests no ACK (spec 4.5) */
    size_t blen = TL_HDR_LEN + (want_ts ? 4 : 0) + 1 + len;
    if (blen > S.hal->max_body) return TL_ERR_SIZE;
    const uint8_t *to = dst ? dst : BCAST;

#if TL_PROF
    uint64_t tp0 = S.hal->now_us(S.hal->ctx);
#endif
    lock();
    uint64_t t = now();
#if TL_PROF
    S.st.dbg_lock_sum += (uint32_t)(t - S.clk_off - tp0);
#endif
    void *sec = NULL; /* sec_t * of the destination, if the frame is protected */
#if TL_SEC
    if (!group && S.n_sec) {
        tl_err_t err;
        sec = sec_for_send(node_find(to), t, &err);
        if (err != TL_OK) { unlock(); return err; }
        if (sec && blen + TL_SEC_FIELD_LEN + ((sec_t *)sec)->taglen > S.hal->max_body) { unlock(); return TL_ERR_SIZE; }
        if (sec) blen += TL_SEC_FIELD_LEN + ((sec_t *)sec)->taglen;
    }
#endif
    uint32_t ctr = S.ctr++;
    uint16_t seq = (uint16_t)ctr;
    uint8_t flags = (uint8_t)((want_ack ? TL_F_AR : 0) | (want_ts ? TL_F_TS : 0));
    int pa = -1;
    if (!want_ack) {
        if (!group && blen + 2 <= S.hal->max_body) pa = pa_take(node_find(to), t);
        if (pa >= 0) flags |= TL_F_PA;
        uint8_t b[FRAME_MAX];
        size_t flen = data_build(b, sec, flags, ctr, t, want_ts, pa, data, len);
#if TL_PROF
        uint64_t tp1 = S.hal->now_us(S.hal->ctx);
        S.st.dbg_pre_sum += (uint32_t)(tp1 - S.clk_off - t);
#endif
        /* Hand the frame to the HAL outside the lock: holding it would make the Wi-Fi task that receives frames
         * wait. Count it as sent first and correct only on failure (so the lock is not taken again). The result
         * is also reported outside the lock. */
        S.st.tx_data++;
        S.st.res_sent++;
        void (*cb)(uint32_t, tl_result_t, const tl_tx_info_t *, void *) = S.cfg.cb.on_result;
        void *user = S.cfg.cb.user;
        unlock();
        int r = hal_tx(to, b, flen);
#if TL_PROF
        uint64_t tp2 = S.hal->now_us(S.hal->ctx);
#endif
        if (r != 0) {
            lock();
            S.st.tx_data--;
            S.st.res_sent--;
            S.st.tx_err++;
            S.st.res_tx_fail++;
            unlock();
        }
        if (opt && cb) {
            tl_tx_info_t info = {1, t, t, seq};
            cb(opt->tag, r == 0 ? TL_R_SENT : TL_R_TX_FAIL, &info, user);
        }
#if TL_PROF
        S.st.dbg_post_sum += (uint32_t)(S.hal->now_us(S.hal->ctx) - tp2);
#endif
        return r == 0 ? TL_OK : TL_ERR_TX;
    }

    int ni = node_get(to, false);
    if (ni < 0) { S.ctr--; unlock(); return TL_ERR_FULL; }
    node_t *n = &S.nodes[ni];
    if (n->inflight >= TL_WINDOW) { S.ctr--; S.st.full_window++; unlock(); return TL_ERR_FULL; }
    slot_t *s = NULL;
    int nfree = 0;
    for (int i = 0; i < TL_MAX_INFLIGHT; i++)
        if (!S.slots[i].used) { if (!s) s = &S.slots[i]; nfree++; }
    /* The last slot_reserve slots go only to peers without an outstanding send, so that an unresponsive peer
     * cannot block all others (spec 6.8). */
    if (!s || (n->inflight > 0 && nfree <= S.slot_reserve)) { S.ctr--; S.st.full_pool++; unlock(); return TL_ERR_FULL; }

    if (S.cfg.hw_ack) flags |= TL_F_HA; /* only individually addressed, acknowledged sends get here */
    if (blen + 2 <= S.hal->max_body) pa = pa_take(ni, t);
    if (pa >= 0) flags |= TL_F_PA;
    s->len = (uint16_t)data_build(s->body, sec, flags, ctr, t, want_ts, pa, data, len);
    s->node = (uint8_t)ni;
    s->seq = seq;
    s->tag = opt->tag;
    s->max_tries = (uint8_t)(1 + opt->retries);
    s->t_first = s->t_last = s->t_tx1 = t;
    s->t_deadline = opt->deadline_us ? t + opt->deadline_us : 0;
    s->hw_ok = false;
    s->reported = false;
    if (n->busy_until > t) {
        /* The peer cannot acknowledge now: keep the frame and send it when it can (spec 8.4) */
        s->tries = 0;
        s->deferred = true;
        s->t_timeout = n->busy_until;
        S.st.busy_defer++;
        PS_INC(n, sent);
        s->used = true;
        n->inflight++;
        timer_update();
        unlock();
        return TL_OK;
    }
    s->tries = 1;
    s->deferred = false;
    s->t_timeout = t + ((s->body[TL_OFF_FLAGS] & TL_F_HA) ? TL_HW_BACKSTOP_US : wait_us(n));
    /* Register the outstanding send before handing the frame to the HAL outside the lock, so that an early
     * T-ACK still matches. */
    s->used = true;
    n->inflight++;
    /* Set the timer after the frame is handed to the driver (so as not to delay the transmission), and only if
     * the current timer fires later than this timeout. */
    bool arm = !S.timer_at || s->t_timeout < S.timer_at;
    uint8_t fb[FRAME_MAX];
    uint16_t flen = s->len;
    memcpy(fb, s->body, flen);
    uint8_t mac[6];
    memcpy(mac, n->mac, 6);
    /* Count it as sent first; take the lock again only to correct a failure */
    S.st.tx_data++;
    PS_INC(n, sent);
    unlock();
#if TL_PROF
    uint64_t tq1 = S.hal->now_us(S.hal->ctx);
    S.st.dbg_pre_sum += (uint32_t)(tq1 - S.clk_off - t); /* from after the lock to after the unlock */
#endif
    int r = hal_tx(mac, fb, flen);
#if TL_PROF
    S.st.dbg_post_sum += (uint32_t)(S.hal->now_us(S.hal->ctx) - tq1);
#endif
    if (r == 0) {
        if (arm) {
            lock();
            timer_update();
            unlock();
        }
        return TL_OK;
    }
    lock();
    {
        S.st.tx_data--;
        n->life.sent--;
        n->conn.sent--;
        S.st.tx_err++;
        S.st.res_tx_fail++;
        PS_INC(n, txfail);
        /* If the slot still holds this frame, cancel it (it was not sent, so no T-ACK will come) */
        if (s->used && s->node == ni && s->seq == seq && s->tries == 1) {
            s->used = false;
            if (n->inflight) n->inflight--;
            timer_update();
        }
        if (S.cfg.cb.on_result) {
            tl_tx_info_t info = {1, t, t, seq};
            S.cfg.cb.on_result(opt->tag, TL_R_TX_FAIL, &info, S.cfg.cb.user);
        }
        unlock();
        return TL_ERR_TX;
    }
}

TL_FAST void tl_timer_fire(void)
{
    if (!S.inited) return;
    lock();
    uint64_t t = now();
    S.timer_at = 0;
    for (int i = 0; i < TL_MAX_INFLIGHT; i++) {
        slot_t *s = &S.slots[i];
        if (!s->used) continue;
        if (s->t_deadline && t >= s->t_deadline) {
            slot_finish(s, TL_R_EXPIRED, t);
            continue;
        }
        if (t < s->t_timeout) continue;
        node_t *n = &S.nodes[s->node];
        if (s->hw_ok) { S.st.hw_false_ok++; s->hw_ok = false; }
        if (n->busy_until > t) {
            /* The peer cannot acknowledge: wait without counting an attempt */
            if (!s->deferred) S.st.busy_defer++;
            s->deferred = true;
            s->t_timeout = n->busy_until;
            continue;
        }
        if (s->tries >= s->max_tries) {
            slot_finish(s, TL_R_NO_ACK, t);
            peer_note(n, false, t);
            continue;
        }
        /* After more than 32 newer sequence numbers, a retransmission would fall outside the receiver's
         * duplicate window and could be delivered twice. End the send instead (spec 7). */
        if (s->tries > 0 && (uint16_t)((uint16_t)S.ctr - s->seq) > DEDUP_BITS) {
            S.st.tx_win_stop++;
            slot_finish(s, TL_R_NO_ACK, t);
            peer_note(n, false, t);
            continue;
        }
        bool first = s->tries == 0;
        if (!first && t - s->t_last < 500) S.st.dbg_retry_early++;
        /* RT is outside the protection of protected frames, so the same octets are sent again (spec 10.4) */
        if (!first) s->body[TL_OFF_FLAGS] |= TL_F_RT;
        s->tries++;
        s->deferred = false;
        s->t_last = t;
        if (first) s->t_tx1 = t;
        s->t_timeout = t + ((s->body[TL_OFF_FLAGS] & TL_F_HA) ? TL_HW_BACKSTOP_US : wait_us(n));
        if (hal_tx(n->mac, s->body, s->len) == 0) {
            if (first) S.st.tx_data++;
            else S.st.tx_retry++;
        } else S.st.tx_err++; /* on failure, try again at the next timeout */
    }
    for (int i = 0; i < TL_MAX_NODES; i++)
        if (S.nodes[i].used && S.nodes[i].ack_due && t >= S.nodes[i].ack_due) ack_flush(i);
    if (S.move_at && t >= S.move_at) {
        uint8_t ch = S.move_ch;
        S.move_at = 0;
        if (S.hal->set_channel && S.hal->set_channel(S.hal->ctx, ch) == 0) emit(TL_EV_CH_CHANGED, &ch, NULL, ch, t);
    }
#if TL_SEC
    sec_timer(t);
#endif
    timer_update();
    unlock();
}

/* Processing after the reception checks, shared by unprotected and (decrypted) protected frames. Called with
 * the lock held. b holds the header followed by the optional fields and the body, in the clear. */
typedef struct {
    bool deliver;
    size_t off;
    tl_rx_info_t info;
    bool ack_after; /* send the immediate T-ACK after delivery (cfg.ack_after_recv) */
} rx_out_t;

typedef struct {
    bool sec;
    uint32_t ctr;
    dup_t *dup; /* duplicate record to use (the node's, or the previous session's) */
} rx_sec_t;

static TL_FAST void rx_frame(const uint8_t src[6], const uint8_t *b, size_t len, uint8_t flags, int8_t rssi,
                             uint64_t t_rx, bool to_me, const rx_sec_t *sx, rx_out_t *out)
{
    uint8_t type = b[TL_OFF_TYPE];
    uint16_t seq = get16(b + TL_OFF_SEQ);
    size_t o = TL_HDR_LEN;
    bool wide = sx && sx->sec;
    uint32_t dv = wide ? sx->ctr : seq;
    switch (type) {
    case TL_T_DATA: {
        S.st.rx_data++;
        tl_rx_info_t info;
        memset(&info, 0, sizeof(info));
        info.rssi = rssi;
        info.t_rx_us = t_rx;
        info.seq = seq;
        info.flags = flags;
        info.to_me = to_me;
        info.sec = wide;
        if (flags & TL_F_TS) {
            if (len < o + 4) { S.st.rx_drop_hdr++; break; }
            info.has_ts = true;
            info.ts_us = get32(b + o);
            o += 4;
        }
        int ni = node_get(src, false);
        if ((flags & TL_F_AR) && (flags & TL_F_HA) && to_me) {
            /* Link-assisted mode: the link layer has acknowledged; the T-ACK is deferred and aggregated */
            if (ni < 0) {
                uint16_t one = seq;
                ack_tx(-1, src, &one, 1, (flags & TL_F_RT) != 0);
            } else {
                node_t *an = &S.nodes[ni];
                bool have = false;
                for (uint8_t k = 0; k < an->ackq_n; k++) if (an->ackq[k] == seq) have = true;
                if (!have) an->ackq[an->ackq_n++] = seq;
                if (flags & TL_F_RT) an->ackq_rt = true;
                if (an->ackq_n >= 8) ack_flush(ni);
                else if (!an->ack_due) an->ack_due = t_rx + ack_delay();
            }
        }
        if (flags & TL_F_PA) {
            if (len < o + 2) { S.st.rx_drop_hdr++; break; }
            if (ni >= 0) ack_received(ni, get16(b + o), t_rx, (flags & TL_F_RT) != 0);
            o += 2;
        }
        if (len < o + 1) { S.st.rx_drop_hdr++; break; }
        if (ni >= 0) epoch_note(&S.nodes[ni], b[o], t_rx);
        o += 1;
        if (ni >= 0) {
            node_t *n = &S.nodes[ni];
            n->last_seen_us = t_rx;
            if (n->busy_until) busy_clear(ni, t_rx); /* it sends, so it can acknowledge again */
            rssi_note(n, rssi);
            PS_INC(n, rx_data);
            dup_r d = dedup(wide ? sx->dup : &n->dup, dv, wide);
            if (d == DUP_REPLAY) { S.st.sec_replay++; break; }
            if (d == DUP_DUP) { S.st.rx_dup++; PS_INC(n, rx_dup); break; }
        }
#if TL_PROF
        {
            uint64_t td = now();
            S.st.dbg_deliv_sum += (uint32_t)(td > t_rx ? td - t_rx : 0);
            S.st.dbg_deliv_n++;
        }
#endif
        if (S.cfg.cb.on_recv) {
            out->deliver = true;
            out->off = o;
            out->info = info;
        }
        break;
    }
    case TL_T_ACK: {
        S.st.rx_ack++;
        if (!to_me) break;
        /* The list is the rest of the frame: 2 octets each, at least one in a protected frame (spec 4.8.2) */
        if (((len - o) & 1u) || (wide && len == o)) { S.st.rx_drop_hdr++; break; }
        int ni = node_find(src);
        if (ni < 0) { S.st.rx_ack_nonode++; break; }
        S.nodes[ni].last_seen_us = t_rx;
        rssi_note(&S.nodes[ni], rssi);
        if (!wide) ack_received(ni, seq, t_rx, (flags & TL_F_RT) != 0); /* the first one is in the Sequence field */
        for (; o < len; o += 2) ack_received(ni, get16(b + o), t_rx, (flags & TL_F_RT) != 0);
        timer_update();
        break;
    }
    case TL_T_CTRL: {
        S.st.rx_ctrl++;
        int ni = node_get(src, false);
        if (len < o + 1) { S.st.rx_drop_hdr++; break; }
        if (ni >= 0) epoch_note(&S.nodes[ni], b[o], t_rx);
        o += 1;
        if (len < o + 1) break;
        if (ni >= 0) rssi_note(&S.nodes[ni], rssi);
        if (b[o] == TL_CTRL_BUSY && len >= o + 3) {
            if (ni < 0 || dedup(wide ? sx->dup : &S.nodes[ni].dup, dv, wide) != DUP_NEW) break; /* repetitions are processed once */
            node_t *n = &S.nodes[ni];
            tl_peer_busy_t bz;
            memcpy(bz.mac, src, 6);
            bz.ms = get16(b + o + 1);
            if (bz.ms > TL_BUSY_MAX_MS) bz.ms = TL_BUSY_MAX_MS; /* limit (spec 8.4) */
            if (bz.ms) n->busy_until = t_rx + (uint64_t)bz.ms * 1000u;
            else busy_clear(ni, t_rx);
            emit(TL_EV_PEER_BUSY, &bz, src, bz.ms, t_rx);
        } else if (b[o] == TL_CTRL_CH_MOVE && len >= o + 4) {
            tl_ch_move_t mv;
            mv.ch = b[o + 1];
            mv.after_ms = get16(b + o + 2);
            memcpy(mv.from, src, 6);
            if (ni >= 0 && dedup(wide ? sx->dup : &S.nodes[ni].dup, dv, wide) != DUP_NEW) break; /* repetitions are processed once */
            emit(TL_EV_CH_MOVE_ANNOUNCED, &mv, src, mv.ch, t_rx);
            if (S.cfg.ch_auto_follow) {
                S.move_ch = mv.ch;
                S.move_at = t_rx + (uint64_t)mv.after_ms * 1000u;
                timer_update();
            }
        } else if (ni >= 0 && wide) {
            dedup(sx->dup, dv, wide); /* SEC Fin and others: only advance the record */
        }
        break;
    }
    default:
        S.st.rx_drop_hdr++;
        break;
    }
}

#if TL_SEC
/* Reception of a protected frame (spec 10.5). b is the frame as received (not modified). */
static TL_FAST void sec_input(const uint8_t src[6], const uint8_t *b, size_t len, int8_t rssi, uint64_t t_rx)
{
    uint8_t type = b[TL_OFF_TYPE], flags = b[TL_OFF_FLAGS];
    uint8_t pf[FRAME_MAX];
    rx_out_t out;
    memset(&out, 0, sizeof out);
    lock();
    uint64_t tn = now();
    t_rx += S.clk_off;
    if (t_rx > tn) t_rx = tn;
    int ni = node_find(src);
    sec_t *e = ni >= 0 ? node_sec(&S.nodes[ni]) : NULL;
    if (!e || len < (size_t)TL_HDR_LEN + TL_SEC_FIELD_LEN + e->taglen) {
        if (!e) S.st.sec_no_session++;
        else S.st.rx_drop_hdr++;
        unlock();
        return;
    }
    /* 1. Find the session by Session ID */
    uint8_t sid = b[TL_HDR_LEN];
    uint32_t ctr = (uint32_t)get16(b + TL_OFF_SEQ) | ((uint32_t)get16(b + TL_HDR_LEN + 1) << 16);
    sess_t *ss = NULL;
    int which = SS_NONE;
    if (e->cur.valid && e->cur.sid == sid) { ss = &e->cur; which = SS_CUR; }
    else if (e->prev.valid && e->prev.sid == sid) { ss = &e->prev; which = SS_PREV; }
    else if (e->pend && e->pnew.sid == sid) { ss = &e->pnew; which = SS_PEND; }
    if (!ss) {
        S.st.sec_no_session++;
        sec_hs_start(e, tn, false); /* this TLE may have restarted: set up a session again */
        unlock();
        return;
    }
    size_t clen = len - TL_HDR_LEN - TL_SEC_FIELD_LEN - e->taglen;
    if (TL_HDR_LEN + clen > sizeof pf) { S.st.rx_drop_hdr++; unlock(); return; }
    /* 2. Verify and decrypt into pf, which then holds the header followed by the plaintext */
    uint8_t n[16];
    sec_nonce(n, b);
    pre_t *pre = which == SS_CUR ? (type == TL_T_ACK ? &e->pre_arx : &e->pre_rx) : NULL;
    const tl_ascon_pre_t *p = pre_use(pre, sid, n);
    memcpy(pf, b, TL_HDR_LEN);
    const uint8_t *c = b + TL_HDR_LEN + TL_SEC_FIELD_LEN;
    if (tl_ascon_aead_open(pf + TL_HDR_LEN, c, clen, c + clen, e->taglen, n, ss->krx, p) != 0) {
        S.st.sec_auth_fail++;
        ss->fails++;
        /* Failure limit of SP 800-232 (2^32 for an 8-octet tag): stop using the key */
        if (e->taglen < 16 && ss->fails >= 0xFFFFFFFFu) {
            ss->valid = false;
            sec_hs_start(e, tn, false);
        }
        unlock();
        return;
    }
    size_t plen = TL_HDR_LEN + clen;
    /* 3. Replay check for ACK frames (DATA and CTRL use the duplicate record in rx_frame) */
    if (type == TL_T_ACK) {
        if (ss->ack_rx_valid && (int32_t)(ctr - ss->ack_rx_last) <= 0) { S.st.sec_replay++; unlock(); return; }
        ss->ack_rx_valid = true;
        ss->ack_rx_last = ctr;
    }
    /* 4. A pending session takes effect (responder); the session that was current is kept for receiving only, for
     * PREV_HOLD. A frame of the new session from the responder ends the SEC Fin repetitions (initiator). */
    node_t *nd = &S.nodes[ni];
    if (which == SS_PEND) {
        if (e->cur.valid) {
            e->prev = e->cur;
            e->prev_dup = nd->dup;
            e->prev_exp = tn + TL_SEC_PREV_HOLD_US;
        } else {
            wipe(&e->prev, sizeof e->prev);
        }
        e->cur = e->pnew;
        e->cur.ctr_start = S.ctr;
        wipe(&e->pnew, sizeof e->pnew);
        e->pend = false;
        e->hs = HS_NONE;
        nd->dup.valid = false;
        sec_pre_clear(e);
        ss = &e->cur;
        which = SS_CUR;
        sec_emit(TL_EV_SEC_ESTABLISHED, e, sid, false, tn);
    } else if (which == SS_CUR && e->fin_left) {
        e->fin_left = 0;
    }
    S.st.sec_rx++;
    if (which == SS_CUR) e->last_rx_flags = (uint8_t)(flags & ~TL_F_RT);
    /* 5. Continue with the decrypted content. The immediate T-ACK goes out as soon as the frame is verified. */
    bool to_me = true;
    if (type == TL_T_DATA && (flags & TL_F_AR) && !(flags & TL_F_HA)) {
        if (S.cfg.ack_after_recv) out.ack_after = true;
        else {
            uint16_t one = get16(b + TL_OFF_SEQ);
            ack_tx(ni, src, &one, 1, (flags & TL_F_RT) != 0);
        }
    }
    rx_sec_t sx = {true, ctr, which == SS_PREV ? &e->prev_dup : &nd->dup};
    rx_frame(src, pf, plen, flags, rssi, t_rx, to_me, &sx, &out);
    void (*d_cb)(const uint8_t *, const uint8_t *, size_t, const tl_rx_info_t *, void *) = S.cfg.cb.on_recv;
    void *d_user = S.cfg.cb.user;
    timer_update();
    unlock();
    if (out.deliver && d_cb) d_cb(src, pf + out.off, plen - out.off, &out.info, d_user);
    if (out.ack_after) {
        lock();
        uint16_t one = get16(b + TL_OFF_SEQ);
        int nj = node_find(src);
        if (nj >= 0) ack_tx(nj, src, &one, 1, (flags & TL_F_RT) != 0);
        unlock();
    }
}

/* Unprotected frame from a peer that requires protection (spec 5, check 9). Called with the lock held.
 * Returns true if the frame was handled here (and must not be processed further). */
static bool sec_unprotected(int ni, const uint8_t src[6], const uint8_t *b, size_t len, uint8_t flags, bool to_me,
                            int8_t rssi, uint64_t t_rx, rx_out_t *out)
{
    sec_t *e = node_sec(&S.nodes[ni]);
    if (!e) return false;
    uint8_t type = b[TL_OFF_TYPE];
    if (type == TL_T_DATA && !to_me) {
        /* Group addressed DATA: delivered without duplicate detection, marked as not protected */
        size_t o = TL_HDR_LEN + ((flags & TL_F_TS) ? 4 : 0) + ((flags & TL_F_PA) ? 2 : 0) + 1;
        if (len < o) { S.st.rx_drop_hdr++; return true; }
        S.st.rx_data++;
        if (S.cfg.cb.on_recv) {
            memset(&out->info, 0, sizeof out->info);
            out->info.rssi = rssi;
            out->info.t_rx_us = t_rx;
            out->info.seq = get16(b + TL_OFF_SEQ);
            out->info.flags = flags;
            if (flags & TL_F_TS) { out->info.has_ts = true; out->info.ts_us = get32(b + TL_HDR_LEN); }
            out->deliver = true;
            out->off = o;
        }
        return true;
    }
    if (type == TL_T_CTRL && to_me && len >= TL_HDR_LEN + 2) {
        uint8_t sub = b[TL_HDR_LEN + 1];
        const uint8_t *p = b + TL_HDR_LEN + 2;
        size_t pn = len - TL_HDR_LEN - 2;
        /* The Epoch field and duplicate detection are not processed for SEC Init and SEC Resp (spec 10.6) */
        if (sub == TL_CTRL_SEC_INIT) { sec_on_init(e, src, p, pn, t_rx); return true; }
        if (sub == TL_CTRL_SEC_RESP) { sec_on_resp(e, p, pn, t_rx); return true; }
    }
    S.st.sec_unprot_drop++;
    return true;
}
#endif /* TL_SEC */

TL_FAST void tl_input(const uint8_t src[6], const uint8_t dst[6], const uint8_t *b, size_t len, int8_t rssi, uint64_t t_rx)
{
    if (!S.inited) return;
#if TL_PROF
    uint64_t pa = S.hal->now_us(S.hal->ctx);
#endif
    /* Reception checks (spec 5). The wire version must match exactly; other versions are counted separately. */
    if (len < TL_HDR_LEN) { S.st.rx_drop_hdr++; return; }
    if (b[TL_OFF_VERSION] != TL_VERSION) { S.st.rx_drop_ver++; return; }
    uint8_t type = b[TL_OFF_TYPE], flags = b[TL_OFF_FLAGS];
    if (type < TL_T_DATA || type > TL_T_CTRL) { S.st.rx_drop_hdr++; return; }
    /* ACK frames carry no optional fields (spec 4.7) */
    if (type == TL_T_ACK && (flags & (TL_F_TS | TL_F_PA)) != 0) { S.st.rx_drop_hdr++; return; }
    uint16_t net = get16(b + TL_OFF_NET);
    /* 0xFFFF ("any network") only for DATA; ACK and CTRL never cross networks (spec 4.5) */
    if (net != S.cfg.net_id && !(net == TL_NET_ANY && type == TL_T_DATA)) { S.st.rx_drop_net++; return; }
    bool to_me = memcmp(dst, S.mac, 6) == 0;
    if (!to_me && !is_bcast(dst)) { S.st.rx_drop_dst++; return; }
    if (flags & TL_F_SEC) {
#if TL_SEC
        /* Protected frames are individually addressed only (spec 5, checks 3 and 6) */
        if (!to_me || net == TL_NET_ANY) { S.st.rx_drop_hdr++; return; }
        sec_input(src, b, len, rssi, t_rx);
#else
        S.st.rx_drop_hdr++;
#endif
        return;
    }
    /* No acknowledgement for DATA with 0xFFFF (the ACK would carry the receiver's Network ID and not reach the sender) */
    if (net == TL_NET_ANY) flags = (uint8_t)(flags & ~(TL_F_AR | TL_F_HA));
    uint16_t seq = get16(b + TL_OFF_SEQ);

    rx_out_t out;
    memset(&out, 0, sizeof out);
#if TL_SEC
    /* If any peer requires protection, first check whether this sender is one of them (spec 5, check 9). */
    if (S.n_sec) {
        lock();
        int ni = node_find(src);
        bool handled = false;
        if (ni >= 0 && S.nodes[ni].sec1) {
            uint64_t tn = now();
            uint64_t tr = t_rx + S.clk_off;
            if (tr > tn) tr = tn;
            handled = sec_unprotected(ni, src, b, len, flags, to_me, rssi, tr, &out);
        }
        void (*d_cb)(const uint8_t *, const uint8_t *, size_t, const tl_rx_info_t *, void *) = S.cfg.cb.on_recv;
        void *d_user = S.cfg.cb.user;
        if (handled) timer_update();
        unlock();
        if (handled) {
            if (out.deliver && d_cb) d_cb(src, b + out.off, len - out.off, &out.info, d_user);
            return;
        }
    }
#endif

    /* Send the immediate T-ACK before taking the lock, even for a duplicate, as early as possible (spec 6.6).
     * With ack_after_recv, send it after delivery (after the unlock). */
    if (type == TL_T_DATA && (flags & TL_F_AR) && !(flags & TL_F_HA) && to_me) {
        if (S.cfg.ack_after_recv) out.ack_after = true;
        else ack_tx(-1, src, &seq, 1, (flags & TL_F_RT) != 0);
    }

    /* Delivery to the upper layer happens outside the lock (after the unlock below), so that a task that uses
     * the data to reply does not wait for the lock. */
#if TL_PROF
    uint64_t pb = S.hal->now_us(S.hal->ctx);
#endif
    lock();
#if TL_PROF
    uint64_t pc = S.hal->now_us(S.hal->ctx);
    S.st.dbg_in_head_sum += (uint32_t)(pb - pa);
    S.st.dbg_in_lock_sum += (uint32_t)(pc - pb);
#endif
    /* Convert the reception time to core time; a value from before a clock step is limited to now */
    {
        uint64_t tn = now();
        t_rx += S.clk_off;
        if (t_rx > tn) t_rx = tn;
#if TL_PROF
        if (tn - t_rx > S.st.dbg_lag_max) S.st.dbg_lag_max = (uint32_t)(tn - t_rx);
#endif
    }
    rx_frame(src, b, len, flags, rssi, t_rx, to_me, NULL, &out);
#if TL_PROF
    S.st.dbg_in_proc_sum += (uint32_t)(S.hal->now_us(S.hal->ctx) - pc);
#endif
    void (*d_cb)(const uint8_t *, const uint8_t *, size_t, const tl_rx_info_t *, void *) = S.cfg.cb.on_recv;
    void *d_user = S.cfg.cb.user;
    timer_update(); /* if the clock went back, set the HAL timer again */
    unlock();
    if (out.deliver && d_cb) d_cb(src, b + out.off, len - out.off, &out.info, d_user);
    if (out.ack_after) ack_tx(-1, src, &seq, 1, (flags & TL_F_RT) != 0);
}

void tl_hal_event(tl_event_t ev, const void *arg)
{
    if (!S.inited) return;
    lock();
    uint32_t v = (ev == TL_EV_TX_REFUSED && arg) ? *(const uint32_t *)arg : 0;
    emit(ev, arg, NULL, v, now());
    unlock();
}

tl_err_t tl_set_channel(uint8_t ch)
{
    if (!S.inited || !S.hal->set_channel) return TL_ERR_STATE;
    lock();
    int r = S.hal->set_channel(S.hal->ctx, ch);
    unlock();
    return r == 0 ? TL_OK : TL_ERR_ARG;
}

uint8_t tl_get_channel(void)
{
    if (!S.inited || !S.hal->get_channel) return 0;
    return S.hal->get_channel(S.hal->ctx);
}

tl_err_t tl_channel_move(uint8_t ch, uint16_t after_ms, uint8_t repeat)
{
    if (!S.inited || !S.hal->set_channel) return TL_ERR_STATE;
    if (repeat == 0) repeat = 3;
    lock();
    uint8_t b[TL_HDR_LEN + 1 + 4];
    /* Repetitions use the same sequence number; receivers process them once */
    uint32_t ctr = S.ctr++;
    hdr_build(b, TL_T_CTRL, 0, (uint16_t)ctr);
    b[TL_HDR_LEN] = S.ep;
    b[TL_HDR_LEN + 1] = TL_CTRL_CH_MOVE;
    b[TL_HDR_LEN + 2] = ch;
    put16(b + TL_HDR_LEN + 3, after_ms);
    for (uint8_t i = 0; i < repeat; i++) {
        if (hal_tx(BCAST, b, sizeof(b)) == 0) S.st.tx_ctrl++;
        else S.st.tx_err++;
    }
#if TL_SEC
    sec_ctrl_all(ctr, b + TL_HDR_LEN + 1, 4, repeat);
#endif
    S.move_ch = ch;
    S.move_at = now() + (uint64_t)after_ms * 1000u;
    timer_update();
    unlock();
    return TL_OK;
}

uint64_t tl_now(void)
{
    if (!S.inited) return 0;
    lock();
    uint64_t t = now();
    timer_update(); /* if the clock went back, set the HAL timer again */
    unlock();
    return t;
}

void tl_get_limits(tl_limits_t *out)
{
    if (!out) return;
    size_t m = TL_MAX_PAYLOAD;
    if (S.inited && S.hal->max_body > TL_HDR_LEN + 5 && S.hal->max_body - TL_HDR_LEN - 5 < m) m = S.hal->max_body - TL_HDR_LEN - 5;
    out->max_payload = m;
#if TL_SEC
    size_t ms = TL_MAX_PAYLOAD;
    if (S.inited && S.hal->max_body > TL_HDR_LEN + 5 + TL_SEC_FIELD_LEN + 8 &&
        S.hal->max_body - TL_HDR_LEN - 5 - TL_SEC_FIELD_LEN - 8 < ms)
        ms = S.hal->max_body - TL_HDR_LEN - 5 - TL_SEC_FIELD_LEN - 8;
    out->max_payload_sec = ms;
#else
    out->max_payload_sec = 0;
#endif
    out->window = TL_WINDOW;
    out->max_inflight = TL_MAX_INFLIGHT;
    out->max_nodes = TL_MAX_NODES;
}

void tl_get_stats(tl_stats_t *out)
{
    if (!out || !S.inited) return;
    lock();
    *out = S.st;
    unlock();
}

void tl_clear_stats(void)
{
    if (!S.inited) return;
    lock();
    memset(&S.st, 0, sizeof(S.st));
    unlock();
}

void tl_set_hw_result_late(bool on)
{
    lock();
    S.cfg.hw_result_late = on;
    unlock();
}

void tl_set_hw_ack(bool on)
{
    lock();
    S.cfg.hw_ack = on;
    unlock();
}

TL_FAST void tl_hal_tx_status(const uint8_t dst[6], const uint8_t *b, size_t len, bool ok)
{
    if (!S.inited || len < TL_HDR_LEN || b[TL_OFF_VERSION] != TL_VERSION || b[TL_OFF_TYPE] != TL_T_DATA || !(b[TL_OFF_FLAGS] & TL_F_HA)) return;
    uint16_t seq = get16(b + TL_OFF_SEQ);
    lock();
    uint64_t t = now();
    int ni = node_find(dst);
    if (ni >= 0) {
        if (ok) {
            S.st.hw_ack_ok++;
            /* A link-layer success may be another station's Ack taken by mistake (measured 2026-12-21). Do not
             * treat it as delivery; wait for the aggregated T-ACK and retransmit if it does not come. */
            for (int i = 0; i < TL_MAX_INFLIGHT; i++) {
                slot_t *s = &S.slots[i];
                if (s->used && s->node == ni && s->seq == seq && !s->deferred && !s->hw_ok) {
                    s->hw_ok = true;
                    s->t_hw = t;
                    s->t_timeout = t + e2e_wait(&S.nodes[ni]);
                    if (!S.cfg.hw_result_late && !s->reported) {
                        /* Early result: report on the link-layer success, like ESP-NOW, and count it as delivered */
                        node_t *n = &S.nodes[ni];
                        S.st.res_delivered++;
                        PS_INC(n, deliv);
                        if (s->tries == 1) PS_INC(n, first_ok);
                        unsigned k = s->tries ? (unsigned)s->tries - 1u : 0u;
                        if (k >= TL_HIST_N) k = TL_HIST_N - 1;
                        n->life.hist[k]++;
                        n->conn.hist[k]++;
                        s->reported = true;
                        if (S.cfg.cb.on_result) {
                            tl_tx_info_t info = {s->tries, s->t_first, t, s->seq};
                            S.cfg.cb.on_result(s->tag, TL_R_DELIVERED, &info, S.cfg.cb.user);
                        }
                    }
                    break;
                }
            }
            timer_update();
        } else {
            S.st.hw_ack_fail++;
            /* The link layer gave up after its retries: retransmit at once without waiting for T_ack */
            for (int i = 0; i < TL_MAX_INFLIGHT; i++) {
                slot_t *s = &S.slots[i];
                if (s->used && s->node == ni && s->seq == seq && !s->deferred) { s->t_timeout = t; break; }
            }
            timer_update();
        }
    }
    unlock();
}

void tl_set_ack_after_recv(bool on)
{
    if (!S.inited) return;
    lock();
    S.cfg.ack_after_recv = on;
    unlock();
}

tl_err_t tl_set_tack(uint32_t tack_us, bool adaptive)
{
    if (!S.inited) return TL_ERR_STATE;
    lock();
    S.cfg.tack_us = tack_us ? tack_us : TACK_DEFAULT_US;
    S.cfg.tack_adaptive = adaptive;
    unlock();
    return TL_OK;
}

tl_err_t tl_peer_info(const uint8_t mac[6], tl_peer_info_t *out)
{
    if (!S.inited || !mac || !out) return TL_ERR_ARG;
    lock();
    int i = node_find(mac);
    if (i < 0) { unlock(); return TL_ERR_NOPEER; }
    node_t *n = &S.nodes[i];
    out->inflight = n->inflight;
    out->noack_run = n->noack_run;
    out->unresponsive = n->unresp;
    out->tack_us = node_tack(n);
    out->last_seen_us = n->last_seen_us;
    out->sec_state = TL_SEC_OFF;
    out->sec_session = 0;
#if TL_SEC
    sec_t *e = node_sec(n);
    if (e) {
        out->sec_state = e->cur.valid ? TL_SEC_ESTABLISHED : TL_SEC_HANDSHAKE;
        out->sec_session = e->cur.valid ? e->cur.sid : 0;
    }
#endif
    unlock();
    return TL_OK;
}

tl_err_t tl_set_slot_reserve(uint8_t n)
{
    if (!S.inited) return TL_ERR_STATE;
    if (n >= TL_MAX_INFLIGHT) return TL_ERR_ARG;
    lock();
    S.slot_reserve = n;
    unlock();
    return TL_OK;
}

uint32_t tl_peer_tack(const uint8_t mac[6])
{
    if (!S.inited) return 0;
    lock();
    int i = node_find(mac);
    uint32_t t = i >= 0 ? node_tack(&S.nodes[i]) : S.cfg.tack_us;
    unlock();
    return t;
}

tl_err_t tl_peer_stats(const uint8_t mac[6], tl_peer_stats_t *life, tl_peer_stats_t *conn)
{
    if (!S.inited || !mac) return TL_ERR_ARG;
    lock();
    int i = node_find(mac);
    if (i < 0) { unlock(); return TL_ERR_NOPEER; }
    if (life) *life = S.nodes[i].life;
    if (conn) *conn = S.nodes[i].conn;
    unlock();
    return TL_OK;
}

tl_err_t tl_peer_stats_reset(const uint8_t mac[6])
{
    if (!S.inited || !mac) return TL_ERR_ARG;
    lock();
    int i = node_find(mac);
    if (i >= 0) stats_clear(&S.nodes[i].conn, &S.nodes[i].rssi_avg8[1]);
    unlock();
    return i < 0 ? TL_ERR_NOPEER : TL_OK;
}

size_t tl_event_log(tl_log_entry_t *out, size_t max, uint32_t *total)
{
    if (!S.inited) return 0;
    lock();
    uint32_t n = S.log_total < TL_LOG_N ? S.log_total : TL_LOG_N;
    if (n > max) n = (uint32_t)max;
    uint32_t start = S.log_total - n; /* the newest n, oldest first */
    for (uint32_t k = 0; k < n && out; k++) out[k] = S.log[(start + k) % TL_LOG_N];
    if (total) *total = S.log_total;
    unlock();
    return out ? n : 0;
}

tl_err_t tl_announce_busy(uint16_t ms, uint8_t repeat)
{
    if (!S.inited) return TL_ERR_STATE;
    if (ms > TL_BUSY_MAX_MS) return TL_ERR_ARG; /* spec 8.4 */
    if (repeat == 0) repeat = 2;
    lock();
    uint8_t b[TL_HDR_LEN + 1 + 3];
    /* Repetitions use the same sequence number; receivers process them once */
    uint32_t ctr = S.ctr++;
    hdr_build(b, TL_T_CTRL, 0, (uint16_t)ctr);
    b[TL_HDR_LEN] = S.ep;
    b[TL_HDR_LEN + 1] = TL_CTRL_BUSY;
    put16(b + TL_HDR_LEN + 2, ms);
    int ok = 0;
    for (uint8_t i = 0; i < repeat; i++) {
        if (hal_tx(BCAST, b, sizeof(b)) == 0) { S.st.tx_ctrl++; ok++; }
        else S.st.tx_err++;
    }
#if TL_SEC
    sec_ctrl_all(ctr, b + TL_HDR_LEN + 1, 3, repeat);
#endif
    unlock();
    return ok ? TL_OK : TL_ERR_TX;
}

/* ---- SEC API ---- */
tl_err_t tl_peer_set_sec(const uint8_t mac[6], const tl_sec_opt_t *opt)
{
#if TL_SEC
    if (!S.inited || !mac) return TL_ERR_ARG;
    bool on = opt && opt->required;
    uint8_t suite = on && opt->suite ? opt->suite : TL_SEC_SUITE_ASCON_T64;
    if (on && suite != TL_SEC_SUITE_ASCON_T64 && suite != TL_SEC_SUITE_ASCON_T128) return TL_ERR_ARG;
    if (on && !S.hal->rand32) return TL_ERR_STATE; /* SEC needs random values suitable for cryptographic use (spec 3) */
    lock();
    int ni = node_find(mac);
    if (ni < 0 || !S.nodes[ni].pinned) { unlock(); return TL_ERR_NOPEER; }
    node_t *n = &S.nodes[ni];
    sec_t *e = node_sec(n);
    if (!on) {
        if (e) {
            sec_reset(e);
            wipe(e, sizeof *e);
            n->sec1 = 0;
            n->dup.valid = false;
            S.n_sec--;
        }
        unlock();
        return TL_OK;
    }
    if (e && e->suite == suite && e->key_id == opt->key_id && ct_eq(e->K, opt->key, 16)) {
        if (!e->cur.valid) sec_hs_start(e, now(), true);
        unlock();
        return TL_OK;
    }
    if (!e) {
        for (int i = 0; i < TL_SEC_MAX_PEERS; i++)
            if (!S.sec[i].used) { e = &S.sec[i]; break; }
        if (!e) { unlock(); return TL_ERR_FULL; }
        memset(e, 0, sizeof *e);
        e->used = true;
        e->node = (uint8_t)ni;
        n->sec1 = (uint8_t)(e - S.sec + 1);
        S.n_sec++;
    } else {
        sec_reset(e);
    }
    e->suite = suite;
    e->taglen = suite == TL_SEC_SUITE_ASCON_T128 ? 16 : 8;
    e->key_id = opt->key_id;
    memcpy(e->K, opt->key, 16);
    n->dup.valid = false; /* the record now holds 32-bit counters */
    sec_hs_start(e, now(), true);
    unlock();
    return TL_OK;
#else
    (void)mac;
    (void)opt;
    return TL_ERR_STATE;
#endif
}

tl_err_t tl_sec_rekey(const uint8_t mac[6])
{
#if TL_SEC
    if (!S.inited || !mac) return TL_ERR_ARG;
    lock();
    int ni = node_find(mac);
    sec_t *e = ni >= 0 ? node_sec(&S.nodes[ni]) : NULL;
    if (!e) { unlock(); return TL_ERR_NOPEER; }
    sec_hs_start(e, now(), true);
    unlock();
    return TL_OK;
#else
    (void)mac;
    return TL_ERR_STATE;
#endif
}

#if TL_SEC
/* Builds the nonce of a frame that is likely to come next. */
static void guess_nonce(uint8_t n[16], uint8_t type, uint8_t flags, uint32_t ctr, uint8_t sid)
{
    uint8_t f[TL_HDR_LEN + TL_SEC_FIELD_LEN];
    hdr_build(f, type, (uint8_t)(flags | TL_F_SEC), (uint16_t)ctr);
    f[TL_HDR_LEN] = sid;
    put16(f + TL_HDR_LEN + 1, (uint16_t)(ctr >> 16));
    sec_nonce(n, f);
}
#endif

int tl_sec_idle(void)
{
#if TL_SEC
    if (!S.inited || !S.n_sec) return 0;
    int done = 0;
    for (int i = 0; i < TL_SEC_MAX_PEERS; i++) {
        for (int k = 0; k < 4; k++) {
            uint8_t n[16], key[16], sid;
            lock();
            sec_t *e = &S.sec[i];
            pre_t *p = NULL;
            if (e->used && e->cur.valid) {
                sess_t *ss = &e->cur;
                node_t *nd = &S.nodes[e->node];
                sid = ss->sid;
                if (k == 0 && !e->pre_tx.valid && e->last_tx_flags) {
                    p = &e->pre_tx;
                    guess_nonce(n, TL_T_DATA, e->last_tx_flags, S.ctr, sid);
                    memcpy(key, ss->ktx, 16);
                } else if (k == 1 && !e->pre_rx.valid && e->last_rx_flags && nd->dup.valid) {
                    p = &e->pre_rx;
                    guess_nonce(n, TL_T_DATA, e->last_rx_flags, nd->dup.last + 1, sid);
                    memcpy(key, ss->krx, 16);
                } else if (k == 2 && !e->pre_atx.valid) {
                    p = &e->pre_atx;
                    guess_nonce(n, TL_T_ACK, 0, ss->ack_tx, sid);
                    memcpy(key, ss->ktx, 16);
                } else if (k == 3 && !e->pre_arx.valid) {
                    p = &e->pre_arx;
                    guess_nonce(n, TL_T_ACK, 0, ss->ack_rx_valid ? ss->ack_rx_last + 1 : 0, sid);
                    memcpy(key, ss->krx, 16);
                }
            }
            unlock();
            if (!p) continue;
            /* The permutation runs outside the lock; the result is stored only if the session did not change */
            tl_ascon_pre_t st;
            tl_ascon_aead_pre(&st, n, key);
            wipe(key, 16);
            lock();
            if (e->used && e->cur.valid && e->cur.sid == sid && !p->valid) {
                memcpy(p->nonce, n, 16);
                p->st = st;
                p->sid = sid;
                p->valid = true;
                done++;
            }
            unlock();
        }
    }
    return done;
#else
    return 0;
#endif
}

#if defined(TL_TEST) && TL_SEC
/* Test only: installs a session with fixed keys and sets the own counter and epoch, so that tests can
 * reproduce the example frames of the specification (Appendix A). */
void tl_test_sec_force(const uint8_t mac[6], uint8_t sid, const uint8_t ktx[16], const uint8_t krx[16], uint32_t ctr,
                       uint8_t ep)
{
    lock();
    int ni = node_find(mac);
    sec_t *e = ni >= 0 ? node_sec(&S.nodes[ni]) : NULL;
    if (e) {
        sec_reset(e);
        e->cur.valid = true;
        e->cur.sid = sid;
        memcpy(e->cur.ktx, ktx, 16);
        memcpy(e->cur.krx, krx, 16);
        e->cur.ctr_start = ctr;
        S.nodes[ni].dup.valid = false;
        S.ctr = ctr;
        S.ep = ep;
        S.timer_at = 0;
    }
    unlock();
}

/* Test only: advances the own DATA/CTRL counter, as sends to other destinations do. */
void tl_test_ctr_add(uint32_t n)
{
    lock();
    S.ctr += n;
    unlock();
}
#endif
