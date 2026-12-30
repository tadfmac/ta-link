/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link over IEEE 802.15.4: the part common to all chips (spec 0.1.11, Section 13).
 * Frame format, queue, and channel access. No OS or chip dependence (see ta_link_154_port.h).
 *
 * Interrupts only store received frames and transmit results. One task calls tl_154_poll, which runs the core and the
 * channel access.
 */
#include "ta_link_154_port.h"

#if defined(TL_154_BUILD)

#include <string.h>

#include "ta_link_hal.h"

#define FC_DATA 0x0001u
#define FC_FP 0x0010u /* frame pending */
#define FC_AR 0x0020u /* L-ACK requested */
#define FC_PANC 0x0040u
#define FC_DST_SHORT 0x0800u
#define FC_DST_EXT 0x0C00u
#define FC_DST_MASK 0x0C00u
#define FC_VER1 0x1000u
#define FC_SRC_EXT 0xC000u

#define MHR_UNI 21
#define MHR_GROUP 15
#define ID_LEN 4 /* Protocol Number (1) and OI (3) */
#define FCS_LEN 2
#define PSDU_MAX 127

#define BACKOFF_US 320u /* one backoff period */
#define BE_FIRST 2
#define BE_MAX 4
#define CHECKS 5       /* busy checks after which a frame is given up */
#define LIFS_US 640u   /* interframe space */
#define SPIN_US 80u    /* shorter waits are spent in the task */
#define REPORT_US 8000u /* the radio reports the end of a transmission within this time */
/* A frame whose transmission has not started in this time is given up. One transmission takes at most about
 * 23 ms, so every frame ends within T_BACKSTOP, 60 ms (spec 13.5) */
#define QUEUE_US 35000u

#define QN 16 /* a power of 2 */
#define NEXT(i) ((uint8_t)(((i) + 1u) & (QN - 1u)))
#define PREV(i) ((uint8_t)(((i) - 1u) & (QN - 1u)))

typedef struct { uint8_t n; int8_t rssi; uint64_t t; uint8_t f[TL_154_FRAME_MAX]; } rxf_t;
typedef struct {
    uint8_t dst[6];
    uint8_t body, blen; /* offset and length of the body */
    bool lack;          /* a DATA frame with an L-ACK: the core gets its result */
    bool ack;           /* a T-ACK: sent before waiting DATA frames */
    bool again;         /* a further attempt: starts with a random delay */
    uint64_t t_req;
    uint8_t f[TL_154_FRAME_MAX];
} txf_t;

static rxf_t g_rx[QN];
static volatile uint8_t g_rx_w, g_rx_r;
static txf_t g_q[QN];
static volatile uint8_t g_q_w, g_q_r;
static volatile uint8_t g_tx_ev;
static volatile uint64_t g_tx_end;
static volatile uint32_t g_hold; /* no transmission before this time (low 32 bits; 0: none) */
static volatile uint64_t g_core_at;
static volatile uint8_t g_ch, g_ch_new;
static uint8_t g_mac[6], g_seq, g_drop;
static tl_154_stats_t g_st;
static tl_hal_t g_hal;

/* Channel access (spec 13.5), used only by the task */
enum { X_IDLE, X_WAIT, X_AIR };
static uint8_t x_state, x_busy, x_be;
static uint64_t x_at, x_ifs, x_limit;

/* ---- Frame format ---- */
static void put_ext(uint8_t *p, const uint8_t m[6])
{
    p[0] = m[5]; p[1] = m[4]; p[2] = m[3]; p[3] = 0xFE;
    p[4] = 0xFF; p[5] = m[2]; p[6] = m[1]; p[7] = m[0];
}
static bool get_ext(const uint8_t *p, uint8_t m[6])
{
    m[0] = p[7]; m[1] = p[6]; m[2] = p[5];
    m[3] = p[2]; m[4] = p[1]; m[5] = p[0];
    return p[3] == 0xFE && p[4] == 0xFF;
}

size_t tl_154_build(uint8_t f[TL_154_FRAME_MAX], const uint8_t src[6], const uint8_t dst[6], uint8_t mac_seq, const uint8_t *body,
                    size_t len)
{
    bool group = (dst[0] & 1) != 0;
    size_t pre = (group ? MHR_GROUP : MHR_UNI) + ID_LEN;
    if (len < TL_HDR_LEN || len > PSDU_MAX - FCS_LEN - pre) return 0;
    uint16_t fc = FC_DATA | FC_PANC | FC_VER1 | FC_SRC_EXT | (group ? FC_DST_SHORT : FC_DST_EXT);
    if (!group && body[TL_OFF_TYPE] == TL_T_DATA) fc |= FC_AR;
    uint8_t *p = f;
    *p++ = (uint8_t)(pre + len + FCS_LEN);
    *p++ = (uint8_t)fc;
    *p++ = (uint8_t)(fc >> 8);
    *p++ = mac_seq;
    *p++ = body[TL_OFF_NET]; /* the PAN ID is the Network ID of the frame, also when it is 0xFFFF */
    *p++ = body[TL_OFF_NET + 1];
    if (group) {
        *p++ = 0xFF;
        *p++ = 0xFF;
    } else {
        put_ext(p, dst);
        p += 8;
    }
    put_ext(p, src);
    p += 8;
    *p++ = TL_PROTOCOL;
    *p++ = TL_OI_0;
    *p++ = TL_OI_1;
    *p++ = TL_OI_2;
    memcpy(p, body, len);
    return 1 + pre + len;
}

size_t tl_154_parse(const uint8_t *f, size_t n, const uint8_t me[6], uint8_t src[6], uint8_t dst[6])
{
    if (n < 1 + MHR_GROUP + ID_LEN + TL_HDR_LEN || n > PSDU_MAX - FCS_LEN + 1) return 0;
    uint16_t fc = (uint16_t)(f[1] | (f[2] << 8));
    bool group = (fc & FC_DST_MASK) == FC_DST_SHORT;
    if ((fc & (uint16_t)~(FC_AR | FC_FP)) != (FC_DATA | FC_PANC | FC_VER1 | FC_SRC_EXT | (group ? FC_DST_SHORT : FC_DST_EXT))) return 0;
    size_t o = 6; /* length, Frame Control, sequence number, PAN ID */
    if (group) {
        if (f[o] != 0xFF || f[o + 1] != 0xFF) return 0;
        memset(dst, 0xFF, 6);
        o += 2;
    } else {
        if (n < 1 + MHR_UNI + ID_LEN + TL_HDR_LEN) return 0;
        if (!get_ext(f + o, dst) || (me && memcmp(dst, me, 6))) return 0;
        o += 8;
    }
    if (!get_ext(f + o, src)) return 0;
    o += 8;
    if (f[o] != TL_PROTOCOL || f[o + 1] != TL_OI_0 || f[o + 2] != TL_OI_1 || f[o + 3] != TL_OI_2) return 0;
    return o + ID_LEN;
}

/* ---- From interrupts ---- */
TL_154_ISR void tl_154_isr_rx(const uint8_t *f, uint8_t n, int8_t rssi, uint64_t t)
{
    uint8_t w = g_rx_w, nx = NEXT(w);
    if (nx == g_rx_r) { g_st.rx_ring_full++; return; }
    if (n > TL_154_FRAME_MAX) return;
    g_rx[w].n = n;
    g_rx[w].rssi = rssi;
    g_rx[w].t = t;
    memcpy(g_rx[w].f, f, n);
    g_rx_w = nx;
}
TL_154_ISR void tl_154_isr_tx(tl_154_txev_t e, uint64_t t)
{
    g_tx_end = t;
    g_tx_ev = (uint8_t)e;
}
TL_154_ISR void tl_154_isr_hold(uint64_t until)
{
    uint32_t u = (uint32_t)until;
    g_hold = u ? u : 1;
}

/* ---- HAL functions for the core ---- */
static int h_tx(void *c, const uint8_t dst[6], const uint8_t *b, size_t len)
{
    (void)c;
    int r = 0;
    uint64_t t = tl_154_p_now();
    tl_154_p_enter();
    uint8_t w = g_q_w, nx = NEXT(w);
    txf_t *q = &g_q[w];
    size_t n = 0;
    if (nx == g_q_r) {
        g_st.q_full++;
        r = -2;
    } else if (!(n = tl_154_build(q->f, g_mac, dst, 0, b, len))) { /* the MAC sequence number is set when it is sent */
        r = -1;
    } else {
        memcpy(q->dst, dst, 6);
        q->body = (uint8_t)(n - len);
        q->blen = (uint8_t)len;
        q->lack = (q->f[1] & FC_AR) != 0;
        q->ack = b[TL_OFF_TYPE] == TL_T_ACK;
        q->again = b[TL_OFF_TYPE] == TL_T_DATA && (b[TL_OFF_FLAGS] & TL_F_RT);
        q->t_req = t;
        g_q_w = nx;
        uint32_t depth = (uint32_t)((nx - g_q_r) & (QN - 1));
        if (depth > g_st.q_max) g_st.q_max = depth;
    }
    tl_154_p_exit();
    if (!r) tl_154_p_wake();
    return r;
}
static uint64_t h_now(void *c) { (void)c; return tl_154_p_now(); }
static void h_timer(void *c, uint64_t at)
{
    (void)c;
    tl_154_p_enter();
    g_core_at = at;
    tl_154_p_exit();
    tl_154_p_wake();
}
static void h_lock(void *c) { (void)c; tl_154_p_lock(); }
static void h_unlock(void *c) { (void)c; tl_154_p_unlock(); }
/* The radio changes its channel between two transmissions, in the task */
static int h_setch(void *c, uint8_t ch)
{
    (void)c;
    if (ch < 11 || ch > 26) return -1;
    g_ch_new = ch;
    tl_154_p_wake();
    return 0;
}
static uint8_t h_getch(void *c) { (void)c; return g_ch_new; }
static void h_mac(void *c, uint8_t m[6]) { (void)c; memcpy(m, g_mac, 6); }
static uint32_t h_rand(void *c) { (void)c; return tl_154_p_rand(); }

/* ---- Channel access ---- */
static uint32_t backoff(void)
{
    uint32_t d = (tl_154_p_rand() & ((1u << x_be) - 1u)) * BACKOFF_US;
    if (x_be < BE_MAX) x_be++;
    return d;
}

/* Ends the frame at the head of the queue. Its place is freed first: the core may send at once */
static void x_finish(bool transmitted, bool acked)
{
    static txf_t q; /* only the task gets here */
    q = g_q[g_q_r];
    x_state = X_IDLE;
    g_q_r = NEXT(g_q_r);
    uint32_t d = (uint32_t)(tl_154_p_now() - q.t_req);
    if (d > g_st.tx_time_max) g_st.tx_time_max = d;
    if (!q.lack) return;
    const uint8_t *b = q.f + q.body;
    tl_hal_tx_status(q.dst, b, q.blen, (b[TL_OFF_FLAGS] & TL_F_HA) ? acked : transmitted);
}

static void x_result(void)
{
    if (x_state != X_AIR) return;
    uint8_t e = g_tx_ev;
    if (e == TL_154_TX_NONE) {
        if (tl_154_p_now() < x_limit) return;
        e = TL_154_TX_ABORT; /* the radio reported nothing */
    }
    g_tx_ev = TL_154_TX_NONE;
    if (e == TL_154_TX_OK || e == TL_154_TX_NOACK) {
        x_ifs = g_tx_end + LIFS_US;
        if (e == TL_154_TX_OK) g_st.tx_ok++; else g_st.tx_no_ack++;
        x_finish(true, e == TL_154_TX_OK);
        return;
    }
    if (e == TL_154_TX_BUSY) g_st.cca_busy++; else g_st.tx_abort++;
    if (++x_busy >= CHECKS) {
        g_st.tx_giveup++;
        x_finish(false, false);
        return;
    }
    x_at = tl_154_p_now() + backoff();
    x_state = X_WAIT;
}

/* Moves frame i to the head of the queue; the order of the others stays */
static void to_head(uint8_t i)
{
    static txf_t tmp;
    if (i == g_q_r) return;
    tmp = g_q[i];
    for (uint8_t k = i; k != g_q_r; k = PREV(k)) g_q[k] = g_q[PREV(k)];
    g_q[g_q_r] = tmp;
}

/* Chooses the next frame: gives up those that waited too long, then takes the first T-ACK, if any (spec 13.5) */
static void x_choose(void)
{
    bool stale;
    do {
        uint64_t t = tl_154_p_now();
        stale = false;
        tl_154_p_enter();
        for (uint8_t i = g_q_r; i != g_q_w && !stale; i = NEXT(i)) {
            if (t <= g_q[i].t_req + QUEUE_US) continue;
            to_head(i);
            stale = true;
        }
        if (!stale) {
            for (uint8_t i = g_q_r; i != g_q_w; i = NEXT(i)) {
                if (!g_q[i].ack) continue;
                to_head(i);
                break;
            }
        }
        tl_154_p_exit();
        if (stale) {
            g_st.tx_stale++;
            x_finish(false, false);
        }
    } while (stale);
}

static void x_run(void)
{
    if (x_state != X_AIR && g_ch_new != g_ch) {
        uint8_t ch = g_ch_new;
        if (tl_154_p_channel(ch)) g_ch = ch;
    }
    if (x_state == X_IDLE) {
        x_choose();
        if (g_q_r == g_q_w) return;
        const txf_t *q = &g_q[g_q_r];
        uint64_t t = tl_154_p_now();
        x_busy = 0;
        x_be = BE_FIRST;
        x_at = q->again ? t + backoff() : t;
        if (x_at < x_ifs) x_at = x_ifs;
        x_state = X_WAIT;
    }
    if (x_state != X_WAIT) return;
    for (;;) {
        uint64_t t = tl_154_p_now();
        if (t >= x_at) break;
        if (x_at - t > SPIN_US) return;
    }
    uint32_t h = g_hold;
    if (h) {
        uint64_t t = tl_154_p_now();
        if ((int32_t)(h - (uint32_t)t) > 0) {
            x_at = t + 50;
            return;
        }
        g_hold = 0;
    }
    txf_t *q = &g_q[g_q_r];
    if (x_busy == 0) q->f[3] = g_seq++;
    g_st.tx++;
    g_tx_ev = TL_154_TX_NONE;
    x_limit = tl_154_p_now() + REPORT_US;
    x_state = X_AIR;
    if (!tl_154_p_tx(q->f, q->lack)) g_tx_ev = TL_154_TX_ABORT;
}

/* ---- Task ---- */
static void rx_one(void)
{
    if (g_rx_r == g_rx_w) return;
    const rxf_t *r = &g_rx[g_rx_r];
    uint8_t src[6], dst[6];
    size_t o;
    if (g_drop && tl_154_p_rand() % 100 < g_drop) {
        /* discarded on purpose */
    } else if (!(o = tl_154_parse(r->f, r->n, g_mac, src, dst))) {
        g_st.rx_drop_form++;
    } else {
        g_st.rx_frames++;
        tl_input(src, dst, r->f + o, r->n - o, r->rssi, r->t);
    }
    g_rx_r = NEXT(g_rx_r);
}

static uint64_t core_at(void)
{
    tl_154_p_enter();
    uint64_t at = g_core_at;
    tl_154_p_exit();
    return at;
}

uint64_t tl_154_poll(void)
{
    x_result(); /* before the frames: a T-ACK must find the end of its transmission */
    rx_one();
    uint64_t at = core_at();
    if (at && tl_154_p_now() >= at) {
        tl_154_p_enter();
        if (g_core_at == at) g_core_at = 0;
        tl_154_p_exit();
        tl_timer_fire();
    }
    x_run();
    at = core_at();
    if (x_state == X_WAIT && (!at || x_at < at)) at = x_at;
    if (x_state == X_AIR && (!at || x_limit < at)) at = x_limit;
    if (g_rx_r != g_rx_w || g_tx_ev != TL_154_TX_NONE || (x_state == X_IDLE && g_q_r != g_q_w)) at = 1; /* at once */
    return at;
}

/* ---- Start ---- */
void tl_154_set_mac(const uint8_t mac[6], uint8_t ext[8])
{
    memcpy(g_mac, mac, 6);
    put_ext(ext, mac);
}
void tl_154_get_mac(uint8_t mac[6]) { memcpy(mac, g_mac, 6); }

tl_err_t tl_154_prepare(const tl_154_opt_t *opt, tl_config_t *cfg)
{
    if (!opt || !cfg || opt->channel < 11 || opt->channel > 26 || opt->cca_dbm > 0) return TL_ERR_ARG;
    if (opt->mac && (opt->mac[0] & 1)) return TL_ERR_ARG;
    /* Spec 13.7 */
    if (!cfg->tack_us) cfg->tack_us = 3500;
    if (!cfg->tack_min_us) cfg->tack_min_us = 2500;
    if (!cfg->tack_max_us) cfg->tack_max_us = 20000;
    if (!cfg->ack_delay_us) cfg->ack_delay_us = 8000;
    if (!cfg->backstop_us) cfg->backstop_us = 60000;
    if (!cfg->e2e_init_us) cfg->e2e_init_us = 22000;
    if (!cfg->e2e_margin_us) cfg->e2e_margin_us = 15000;
    if (!cfg->e2e_max_us) cfg->e2e_max_us = 90000;
    /* Spec 13.6 */
    cfg->wait_backoff = true;
    cfg->tack_from_tx_end = true;
    return TL_OK;
}

tl_err_t tl_154_core_start(const tl_config_t *cfg, uint8_t channel)
{
    g_ch = g_ch_new = channel;
    g_seq = (uint8_t)tl_154_p_rand();
    memset(&g_hal, 0, sizeof(g_hal));
    g_hal.tx = h_tx;
    g_hal.now_us = h_now;
    g_hal.timer_set = h_timer;
    g_hal.lock = h_lock;
    g_hal.unlock = h_unlock;
    g_hal.set_channel = h_setch;
    g_hal.get_channel = h_getch;
    g_hal.get_mac = h_mac;
    g_hal.rand32 = h_rand;
    g_hal.max_body = TL_154_MAX_BODY;
    return tl_init(cfg, &g_hal);
}

void tl_154_get_stats(tl_154_stats_t *out) { if (out) *out = g_st; }
void tl_154_clear_stats(void) { memset(&g_st, 0, sizeof(g_st)); }
void tl_154_test_drop(uint8_t percent) { g_drop = percent; }

#endif /* TL_154_BUILD */
