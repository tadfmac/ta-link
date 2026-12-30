/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Unit tests of the ta-link core. Runs on a PC with a fake HAL.
 *   cc -std=c99 -Wall -Wextra -pedantic -Werror -I../include ../src/ta_link.c test_core.c -o test_core && ./test_core
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ta_link.h"
#include "ta_link_hal.h"

static int fails, checks;
#define CHECK(c)                                                              \
    do {                                                                      \
        checks++;                                                             \
        if (!(c)) {                                                           \
            fails++;                                                          \
            printf("  NG %s:%d: %s\n", __FILE__, __LINE__, #c);               \
        }                                                                     \
    } while (0)

/* ---- Fake HAL ---- */
static uint64_t t_now = 1000000;
static uint64_t t_timer;
static int lock_depth;
static uint8_t cur_ch = 6;
static const uint8_t ME[6] = {0x02, 0, 0, 0, 0, 0x01};
static const uint8_t PEER[6] = {0x02, 0, 0, 0, 0, 0x02};
static const uint8_t OTHER[6] = {0x02, 0, 0, 0, 0, 0x03};
static const uint8_t BC[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

typedef struct { uint8_t dst[6]; uint8_t b[300]; size_t len; } txf_t;
static txf_t txq[64];
static int ntx;
static int tx_fail_next;

static int h_tx(void *c, const uint8_t dst[6], const uint8_t *b, size_t len)
{
    (void)c;
    if (tx_fail_next) { tx_fail_next--; return -1; }
    if (ntx < 64) { memcpy(txq[ntx].dst, dst, 6); memcpy(txq[ntx].b, b, len); txq[ntx].len = len; ntx++; }
    return 0;
}
static uint64_t h_now(void *c) { (void)c; return t_now; }
static void h_timer(void *c, uint64_t at) { (void)c; t_timer = at; }
static void h_lock(void *c) { (void)c; lock_depth++; }
static void h_unlock(void *c) { (void)c; lock_depth--; }
static int h_setch(void *c, uint8_t ch) { (void)c; cur_ch = ch; return 0; }
static uint8_t h_getch(void *c) { (void)c; return cur_ch; }
static void h_mac(void *c, uint8_t m[6]) { (void)c; memcpy(m, ME, 6); }
static const tl_hal_t HAL = {NULL, h_tx, h_now, h_timer, h_lock, h_unlock, h_setch, h_getch, h_mac, 1400, NULL};

/* ---- Fake upper layer ---- */
static int n_recv, n_result, n_event;
static uint32_t last_tag;
static tl_result_t last_res;
static tl_tx_info_t last_info;
static uint8_t last_data[300];
static size_t last_len;
static tl_rx_info_t last_rx;
static tl_event_t last_ev;
static void cb_recv(const uint8_t src[6], const uint8_t *d, size_t len, const tl_rx_info_t *info, void *u)
{
    (void)src; (void)u;
    n_recv++;
    memcpy(last_data, d, len);
    last_len = len;
    last_rx = *info;
}
static void cb_result(uint32_t tag, tl_result_t r, const tl_tx_info_t *info, void *u)
{
    (void)u;
    n_result++;
    last_tag = tag;
    last_res = r;
    last_info = *info;
}
static void cb_event(tl_event_t ev, const void *arg, void *u)
{
    (void)arg; (void)u;
    n_event++;
    last_ev = ev;
}

static void setup(bool adaptive, bool follow)
{
    tl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.net_id = 0x1234;
    cfg.tack_us = 800; /* the steps below are written for this value; the default is checked in t_default_tack */
    cfg.tack_adaptive = adaptive;
    cfg.ch_auto_follow = follow;
    cfg.no_jitter = true;
    cfg.cb.on_recv = cb_recv;
    cfg.cb.on_result = cb_result;
    cfg.cb.on_event = cb_event;
    ntx = 0; n_recv = n_result = n_event = 0; t_timer = 0; tx_fail_next = 0;
    tl_init(&cfg, &HAL);
    tl_peer_add(PEER);
}

/* Builds a frame from the peer to this TLE. DATA and CTRL carry the epoch (spec 4.7): with noep, a fixed epoch is
 * inserted after TS and PA; otherwise pl includes it. */
static size_t mk_(uint8_t *b, uint8_t type, uint8_t flags, uint16_t net, uint16_t seq, const void *pl, size_t n, bool noep)
{
    b[0] = TL_VERSION; b[1] = type; b[2] = flags;
    b[3] = (uint8_t)net; b[4] = (uint8_t)(net >> 8); b[5] = (uint8_t)seq; b[6] = (uint8_t)(seq >> 8);
    if (n) memcpy(b + 7, pl, n);
    if (type != TL_T_ACK && noep) {
        size_t at = 7 + ((flags & TL_F_TS) ? 4 : 0) + ((flags & TL_F_PA) ? 2 : 0);
        if (at > 7 + n) at = 7 + n;
        memmove(b + at + 1, b + at, 7 + n - at);
        b[at] = 0xE0;
        n++;
    }
    return 7 + n;
}
#define mk(b, type, flags, net, seq, pl, n) mk_(b, type, flags, net, seq, pl, n, true)
#define mk_ep(b, type, flags, net, seq, pl, n) mk_(b, type, flags, net, seq, pl, n, false)
static void ack_from_peer(uint16_t seq)
{
    uint8_t b[16];
    size_t n = mk(b, TL_T_ACK, 0, 0x1234, seq, NULL, 0);
    tl_input(PEER, ME, b, n, -40, t_now);
}
static uint16_t seq_of(const txf_t *f) { return (uint16_t)(f->b[5] | (f->b[6] << 8)); }
static void advance(uint64_t us) { t_now += us; if (t_timer && t_now >= t_timer) tl_timer_fire(); }

static void t_bcast(void)
{
    printf("Group addressed (no ACK)\n");
    setup(false, false);
    tl_send_opt_t o = {false, 0, 0, 7, false};
    CHECK(tl_send(NULL, "abc", 3, &o) == TL_OK);
    CHECK(ntx == 1 && memcmp(txq[0].dst, BC, 6) == 0);
    CHECK(txq[0].len == 11 && txq[0].b[0] == TL_VERSION && txq[0].b[1] == TL_T_DATA && txq[0].b[2] == 0);
    CHECK(txq[0].b[3] == 0x34 && txq[0].b[4] == 0x12 && memcmp(txq[0].b + 8, "abc", 3) == 0);
    CHECK(n_result == 1 && last_res == TL_R_SENT && last_tag == 7);
    o.ack = true;
    CHECK(tl_send(NULL, "abc", 3, &o) == TL_ERR_ARG);
    CHECK(lock_depth == 0);
}

static void t_default_tack(void)
{
    printf("Default T_ack\n");
    tl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.net_id = 0x1234;
    cfg.no_jitter = true;
    tl_init(&cfg, &HAL);
    tl_peer_add(PEER);
    tl_send_opt_t o = {true, 0, 0, 1, false};
    CHECK(tl_send(PEER, "x", 1, &o) == TL_OK);
    CHECK(t_timer == t_now + 2000);
}

static void t_ack_ok(void)
{
    printf("Individually addressed, ACK on the first attempt\n");
    setup(false, false);
    tl_send_opt_t o = {true, 3, 0, 42, true};
    CHECK(tl_send(PEER, "xy", 2, &o) == TL_OK);
    CHECK(ntx == 1 && memcmp(txq[0].dst, PEER, 6) == 0 && (txq[0].b[2] & TL_F_AR) && (txq[0].b[2] & TL_F_TS));
    CHECK(txq[0].len == 7 + 4 + 1 + 2);
    CHECK(t_timer == t_now + 800);
    CHECK(n_result == 0);
    advance(470);
    ack_from_peer(seq_of(&txq[0]));
    CHECK(n_result == 1 && last_res == TL_R_DELIVERED && last_tag == 42 && last_info.tries == 1);
    CHECK(last_info.t_result_us - last_info.t_first_us == 470);
    /* The timer is not stopped (it is set again only to fire earlier). An empty wake-up does nothing */
    advance(330);
    CHECK(ntx == 1 && n_result == 1);
    /* A second, late ACK is ignored */
    ack_from_peer(seq_of(&txq[0]));
    CHECK(n_result == 1);
}

static void t_retry(void)
{
    printf("Retransmission then ACK; NO_ACK at the limit\n");
    setup(false, false);
    tl_send_opt_t o = {true, 2, 0, 1, false};
    tl_send(PEER, "z", 1, &o);
    uint16_t s0 = seq_of(&txq[0]);
    advance(800);
    CHECK(ntx == 2 && seq_of(&txq[1]) == s0 && (txq[1].b[2] & TL_F_RT));
    advance(300);
    ack_from_peer(s0);
    CHECK(last_res == TL_R_DELIVERED && last_info.tries == 2);
    /* Second send: no ACK comes */
    tl_send(PEER, "z", 1, &o);
    advance(800); advance(800);
    CHECK(ntx == 5);
    CHECK(n_result == 1);
    advance(800);
    CHECK(n_result == 2 && last_res == TL_R_NO_ACK && last_info.tries == 3);
    CHECK(ntx == 5);
}

static void t_deadline(void)
{
    printf("EXPIRED at the deadline\n");
    setup(false, false);
    tl_send_opt_t o = {true, 10, 1200, 9, false};
    tl_send(PEER, "d", 1, &o);
    advance(800);
    CHECK(ntx == 2);
    advance(400);
    CHECK(n_result == 1 && last_res == TL_R_EXPIRED && last_tag == 9);
}

static void t_window(void)
{
    printf("Limit of outstanding sends to one peer\n");
    setup(false, false);
    tl_send_opt_t o = {true, 1, 0, 0, false};
    for (int i = 0; i < TL_WINDOW; i++) CHECK(tl_send(PEER, "w", 1, &o) == TL_OK);
    CHECK(tl_send(PEER, "w", 1, &o) == TL_ERR_FULL);
    ack_from_peer(seq_of(&txq[0]));
    CHECK(tl_send(PEER, "w", 1, &o) == TL_OK);
    /* Transmission failure */
    tx_fail_next = 1;
    CHECK(tl_send(OTHER, "w", 1, &o) == TL_ERR_TX && last_res == TL_R_TX_FAIL);
}

static void t_rx(void)
{
    printf("Reception: how ACKs are returned, and duplicate detection\n");
    setup(false, false);
    uint8_t b[32];
    size_t n = mk(b, TL_T_DATA, TL_F_AR, 0x1234, 100, "hi", 2);
    tl_input(PEER, ME, b, n, -50, t_now);
    CHECK(n_recv == 1 && last_len == 2 && memcmp(last_data, "hi", 2) == 0 && last_rx.seq == 100 && last_rx.to_me);
    CHECK(ntx == 1 && txq[0].b[1] == TL_T_ACK && memcmp(txq[0].dst, PEER, 6) == 0 && !(txq[0].b[2] & TL_F_RT));
    CHECK(txq[0].len == 7 && seq_of(&txq[0]) == 100);
    /* Duplicate (retransmission): the ACK is returned with RT, but the data is not delivered */
    b[2] |= TL_F_RT;
    tl_input(PEER, ME, b, n, -50, t_now);
    CHECK(n_recv == 1 && ntx == 2 && (txq[1].b[2] & TL_F_RT));
    /* Out of order */
    n = mk(b, TL_T_DATA, 0, 0x1234, 102, "a", 1); tl_input(PEER, BC, b, n, -50, t_now);
    n = mk(b, TL_T_DATA, 0, 0x1234, 101, "a", 1); tl_input(PEER, BC, b, n, -50, t_now);
    n = mk(b, TL_T_DATA, 0, 0x1234, 101, "a", 1); tl_input(PEER, BC, b, n, -50, t_now);
    CHECK(n_recv == 3 && !last_rx.to_me);
    /* Sequence number wrap-around */
    n = mk(b, TL_T_DATA, 0, 0x1234, 0xffff, "a", 1); tl_input(OTHER, BC, b, n, -50, t_now);
    n = mk(b, TL_T_DATA, 0, 0x1234, 0x0000, "a", 1); tl_input(OTHER, BC, b, n, -50, t_now);
    n = mk(b, TL_T_DATA, 0, 0x1234, 0xffff, "a", 1); tl_input(OTHER, BC, b, n, -50, t_now);
    CHECK(n_recv == 5);
    /* Far behind (a sender that restarted): accepted */
    n = mk(b, TL_T_DATA, 0, 0x1234, 0x8000, "a", 1); tl_input(OTHER, BC, b, n, -50, t_now);
    CHECK(n_recv == 6);
    /* Network ID and destination */
    n = mk(b, TL_T_DATA, 0, 0x9999, 5, "a", 1); tl_input(PEER, BC, b, n, -50, t_now);
    CHECK(n_recv == 6);
    n = mk(b, TL_T_DATA, 0, TL_NET_ANY, 6, "a", 1); tl_input(PEER, BC, b, n, -50, t_now);
    CHECK(n_recv == 7);
    n = mk(b, TL_T_DATA, 0, 0x1234, 7, "a", 1); tl_input(PEER, OTHER, b, n, -50, t_now);
    CHECK(n_recv == 7);
    /* Version */
    n = mk(b, TL_T_DATA, 0, 0x1234, 8, "a", 1); b[0] = 0x21; tl_input(PEER, BC, b, n, -50, t_now);
    CHECK(n_recv == 7);
    n = mk(b, TL_T_DATA, 0, 0x1234, 9, "a", 1); b[0] = 0x03; tl_input(PEER, BC, b, n, -50, t_now);
    CHECK(n_recv == 7); /* every other version is discarded */
    n = mk(b, TL_T_DATA, 0, 0x1234, 9, "a", 1); b[0] = 0x05; tl_input(PEER, BC, b, n, -50, t_now);
    CHECK(n_recv == 7);
    {
        /* The frame format of specification 0.1.7 and earlier starts with 0x7A: discarded as another version */
        static const uint8_t old[] = {0x7A, 0x04, 0x01, 0x20, 0x34, 0x12, 0x09, 0x00, 0xE0, 'a'};
        tl_input(PEER, BC, old, sizeof old, -50, t_now);
        CHECK(n_recv == 7);
    }
    /* A frame with the reserved flag 0x10 is discarded (spec 5, check 3) */
    n = mk(b, TL_T_DATA, TL_F_DISCARD, 0x1234, 9, "a", 1); tl_input(PEER, BC, b, n, -50, t_now);
    CHECK(n_recv == 7);
    n = mk(b, TL_T_DATA, 0, 0x1234, 9, "a", 1); tl_input(PEER, BC, b, n, -50, t_now);
    CHECK(n_recv == 8);
    /* TS */
    uint8_t pl[6] = {0x78, 0x56, 0x34, 0x12, 'q', 'r'};
    n = mk(b, TL_T_DATA, TL_F_TS, 0x1234, 10, pl, 6); tl_input(PEER, BC, b, n, -50, t_now);
    CHECK(n_recv == 9 && last_rx.has_ts && last_rx.ts_us == 0x12345678 && last_len == 2);
    CHECK(lock_depth == 0);
}

static void t_pa(void)
{
    printf("ACK piggybacked on data (PA)\n");
    setup(false, false);
    tl_send_opt_t o = {true, 3, 0, 5, false};
    tl_send(PEER, "p", 1, &o);
    uint16_t s0 = seq_of(&txq[0]);
    uint8_t b[32], pl[3] = {(uint8_t)s0, (uint8_t)(s0 >> 8), 'k'};
    size_t n = mk(b, TL_T_DATA, TL_F_PA, 0x1234, 1, pl, 3);
    tl_input(PEER, ME, b, n, -50, t_now);
    CHECK(last_res == TL_R_DELIVERED && n_recv == 1 && last_len == 1 && last_data[0] == 'k');
}

static void t_chmove(void)
{
    printf("Channel move\n");
    setup(false, true);
    uint8_t b[32], pl[4] = {TL_CTRL_CH_MOVE, 11, 50, 0};
    size_t n = mk(b, TL_T_CTRL, 0, 0x1234, 3, pl, 4);
    tl_input(PEER, BC, b, n, -50, t_now);
    tl_input(PEER, BC, b, n, -50, t_now); /* repeated announcement */
    CHECK(n_event == 1 && last_ev == TL_EV_CH_MOVE_ANNOUNCED);
    CHECK(t_timer == t_now + 50000);
    advance(50000);
    CHECK(cur_ch == 11 && last_ev == TL_EV_CH_CHANGED);
    /* Moving on our own */
    ntx = 0;
    CHECK(tl_channel_move(1, 20, 3) == TL_OK);
    CHECK(ntx == 3 && txq[0].b[1] == TL_T_CTRL && txq[0].b[8] == TL_CTRL_CH_MOVE && txq[0].b[9] == 1);
    CHECK(seq_of(&txq[0]) == seq_of(&txq[2]));
    advance(20000);
    CHECK(cur_ch == 1);
}

static void t_adaptive(void)
{
    printf("Automatic adjustment of T_ack\n");
    setup(true, false);
    tl_send_opt_t o = {true, 3, 0, 0, false};
    for (int i = 0; i < 20; i++) {
        tl_send(PEER, "a", 1, &o);
        advance(450);
        ack_from_peer(seq_of(&txq[ntx - 1]));
    }
    uint32_t t = tl_peer_tack(PEER);
    printf("  after a constant 450 us: T_ack = %u us\n", (unsigned)t);
    CHECK(t >= 500 && t <= 700);
    for (int i = 0; i < 20; i++) {
        tl_send(PEER, "a", 1, &o);
        uint32_t d = (i % 2) ? 400 : 1400;
        advance(d); /* at 1400 us the retransmission comes first, but the ACK answers the first transmission (no RT), so it is measured */
        ack_from_peer(seq_of(&txq[ntx - 1]));
    }
    uint32_t t2 = tl_peer_tack(PEER);
    printf("  after alternating 400 us and 1400 us: T_ack = %u us\n", (unsigned)t2);
    CHECK(t2 > t);
}

static void t_evict(void)
{
    printf("Eviction of remembered senders\n");
    setup(false, false);
    uint8_t b[32], m[6] = {0x02, 1, 0, 0, 0, 0};
    for (int i = 0; i < TL_MAX_NODES + 5; i++) {
        m[5] = (uint8_t)i;
        t_now += 10;
        size_t n = mk(b, TL_T_DATA, 0, 0x1234, 1, "a", 1);
        tl_input(m, BC, b, n, -50, t_now);
    }
    tl_stats_t st;
    tl_get_stats(&st);
    CHECK(st.node_evict == 6); /* all but the one added PEER */
    tl_send_opt_t o = {true, 1, 0, 0, false};
    CHECK(tl_send(PEER, "a", 1, &o) == TL_OK); /* an added peer is never evicted */
}

static void t_clock(void)
{
    printf("Sending does not stop when the HAL clock goes back\n");
    t_now += 2000000000ull; /* move forward far enough to go back */
    setup(false, false);
    tl_send_opt_t o = {true, 3, 0, 5, false};
    tl_send(PEER, "c", 1, &o);
    uint16_t s0 = seq_of(&txq[0]);
    advance(300);
    t_now -= 1000000000ull; /* back by 1000 s. The HAL timer runs on HAL time, so it would not fire as is */
    advance(500);
    CHECK(ntx == 1);
    /* When anything calls the core (port watchdog, reception, sending), it notices the step and sets the timer again */
    uint64_t c0 = tl_now();
    tl_stats_t st;
    tl_get_stats(&st);
    CHECK(st.clock_back == 1 && n_event == 1 && last_ev == TL_EV_CLOCK_BACK);
    CHECK(t_timer > t_now && t_timer - t_now <= 800);
    advance(800);
    CHECK(ntx == 2 && seq_of(&txq[1]) == s0);
    ack_from_peer(s0);
    CHECK(n_result == 1 && last_res == TL_R_DELIVERED && last_info.tries == 2);
    /* Core time does not go back. The result time is short, without the time that stood still */
    CHECK(last_info.t_result_us >= c0 && last_info.t_result_us - last_info.t_first_us < 3000);
    /* Noticed on reception */
    tl_send(PEER, "c", 1, &o);
    uint16_t s1 = seq_of(&txq[2]);
    t_now -= 5000000;
    ack_from_peer(s1);
    tl_get_stats(&st);
    CHECK(st.clock_back == 2 && n_result == 2 && last_res == TL_R_DELIVERED);
    CHECK(last_info.t_result_us >= last_info.t_first_us);
    CHECK(tl_now() >= last_info.t_result_us);
}

static const uint8_t DEAD1[6] = {0x02, 0, 0, 0, 0xde, 0x01};
static const uint8_t DEAD2[6] = {0x02, 0, 0, 0, 0xde, 0x02};
static int n_unresp, n_resp;
static tl_peer_ev_t last_pev;
static void cb_event2(tl_event_t ev, const void *arg, void *u)
{
    (void)u;
    if (ev == TL_EV_PEER_UNRESPONSIVE) { n_unresp++; last_pev = *(const tl_peer_ev_t *)arg; }
    if (ev == TL_EV_PEER_RESPONSIVE) { n_resp++; last_pev = *(const tl_peer_ev_t *)arg; }
}

static void t_unresp(void)
{
    printf("Signalled after consecutive NO_ACKs, cleared when an ACK comes\n");
    tl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.net_id = 0x1234;
    cfg.tack_us = 800; /* the steps below are written for this value; the default is checked in t_default_tack */
    cfg.unresp_after = 3;
    cfg.no_jitter = true;
    cfg.cb.on_result = cb_result;
    cfg.cb.on_event = cb_event2;
    ntx = 0; n_result = 0; t_timer = 0; n_unresp = n_resp = 0;
    tl_init(&cfg, &HAL);
    tl_peer_add(PEER);
    tl_send_opt_t o = {true, 1, 0, 0, false};
    for (int i = 0; i < 3; i++) {
        tl_send(PEER, "u", 1, &o);
        advance(800); advance(800);
    }
    CHECK(n_result == 3 && last_res == TL_R_NO_ACK);
    CHECK(n_unresp == 1 && last_pev.noack_run == 3 && memcmp(last_pev.mac, PEER, 6) == 0);
    tl_peer_info_t pi;
    CHECK(tl_peer_info(PEER, &pi) == TL_OK && pi.unresponsive && pi.noack_run == 3);
    tl_send(PEER, "u", 1, &o); advance(800); advance(800);
    CHECK(n_unresp == 1); /* signalled only once */
    tl_send(PEER, "u", 1, &o);
    ack_from_peer(seq_of(&txq[ntx - 1]));
    CHECK(n_resp == 1 && last_pev.noack_run == 4);
    CHECK(tl_peer_info(PEER, &pi) == TL_OK && !pi.unresponsive && pi.noack_run == 0);
    CHECK(tl_peer_info(OTHER, &pi) == TL_ERR_NOPEER);
}

static void t_reserve(void)
{
    printf("Two unresponsive peers do not block other peers (reserved slots)\n");
    setup(false, false);
    tl_send_opt_t o = {true, 10, 0, 0, false};
    int ok1 = 0, ok2 = 0;
    for (int i = 0; i < 4; i++) { ok1 += tl_send(DEAD1, "d", 1, &o) == TL_OK; ok2 += tl_send(DEAD2, "d", 1, &o) == TL_OK; }
    CHECK(ok1 + ok2 == TL_MAX_INFLIGHT - TL_SLOT_RESERVE);
    tl_stats_t st;
    tl_get_stats(&st);
    CHECK(st.full_pool == 2 && st.full_window == 0);
    CHECK(tl_send(PEER, "p", 1, &o) == TL_OK);   /* a peer without an outstanding send can send */
    CHECK(tl_send(OTHER, "p", 1, &o) == TL_OK);  /* and another one */
    CHECK(tl_send(PEER, "p", 1, &o) == TL_ERR_FULL); /* no slot left */
    /* With a reserve of 0, the old behaviour: unresponsive peers can take all slots */
    setup(false, false);
    CHECK(tl_set_slot_reserve(0) == TL_OK);
    CHECK(tl_set_slot_reserve(TL_MAX_INFLIGHT) == TL_ERR_ARG);
    for (int i = 0; i < 4; i++) { tl_send(DEAD1, "d", 1, &o); tl_send(DEAD2, "d", 1, &o); }
    CHECK(tl_send(PEER, "p", 1, &o) == TL_ERR_FULL);
}

/* ---- Added in 0.2 ---- */
static void setup_cfg(bool jitter)
{
    tl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.net_id = 0x1234;
    cfg.tack_us = 800; /* the steps below are written for this value; the default is checked in t_default_tack */
    cfg.no_jitter = !jitter;
    cfg.cb.on_recv = cb_recv;
    cfg.cb.on_result = cb_result;
    cfg.cb.on_event = cb_event;
    ntx = 0; n_recv = n_result = n_event = 0; t_timer = 0; tx_fail_next = 0;
    tl_init(&cfg, &HAL);
    tl_peer_add(PEER);
}

/* Frame from the peer with epoch ep */
static void data_ep(uint16_t seq, uint8_t ep, uint8_t flags)
{
    uint8_t b[32], pl[2] = {ep, 'q'};
    size_t n = mk_ep(b, TL_T_DATA, flags, 0x1234, seq, pl, 2);
    tl_input(PEER, ME, b, n, -50, t_now);
}
static void busy_from_peer(uint16_t seq, uint16_t ms)
{
    uint8_t b[32], pl[4] = {7, TL_CTRL_BUSY, (uint8_t)ms, (uint8_t)(ms >> 8)};
    size_t n = mk_ep(b, TL_T_CTRL, 0, 0x1234, seq, pl, 4);
    tl_input(PEER, ME, b, n, -45, t_now);
}

static void t_jitter(void)
{
    printf("Jitter of the ACK wait (0 to T_ack/4)\n");
    setup_cfg(true);
    tl_send_opt_t o = {true, 0, 0, 0, false};
    uint64_t lo = 1000000, hi = 0;
    for (int i = 0; i < 200; i++) {
        uint64_t t0 = t_now;
        CHECK(tl_send(PEER, "j", 1, &o) == TL_OK);
        uint64_t w = t_timer - t0;
        if (w < lo) lo = w;
        if (w > hi) hi = w;
        advance(t_timer - t_now); /* NO_ACK frees the slot */
    }
    printf("  wait: %llu to %llu us\n", (unsigned long long)lo, (unsigned long long)hi);
    CHECK(lo >= 800 && hi <= 1000 && hi > lo + 100);
    /* The epoch and the first sequence number change at each start (from the time if the HAL has no random source) */
    uint8_t ep0 = txq[0].b[7];
    t_now += 12345;
    setup_cfg(false);
    tl_send(NULL, "x", 1, NULL);
    printf("  epoch: %u -> %u\n", ep0, txq[0].b[7]);
}

static void t_epoch(void)
{
    printf("A peer restart (epoch change) resets duplicate detection\n");
    setup_cfg(false);
    data_ep(100, 5, 0);
    data_ep(101, 5, 0);
    CHECK(n_recv == 2 && last_len == 1 && last_data[0] == 'q');
    data_ep(101, 5, 0);
    CHECK(n_recv == 2); /* duplicate */
    /* Restarted and happened to start from a nearby number: previously discarded as a duplicate */
    data_ep(99, 9, 0);
    CHECK(n_recv == 3 && last_ev == TL_EV_PEER_RESTARTED);
    data_ep(99, 9, 0);
    CHECK(n_recv == 3);
    tl_stats_t st;
    tl_get_stats(&st);
    CHECK(st.peer_restart == 1);
    tl_peer_stats_t life, conn;
    CHECK(tl_peer_stats(PEER, &life, &conn) == TL_OK && life.restarts == 1 && conn.restarts == 1);
    CHECK(life.rx_data == 5 && life.rx_dup == 2 && conn.rx_data == 2 && conn.rx_dup == 1);
}

static void t_busy(void)
{
    printf("When the peer announces it cannot acknowledge, sends are deferred\n");
    setup_cfg(false);
    tl_send_opt_t o = {true, 2, 0, 5, false};
    /* 1. Announced while waiting: the retransmission waits without counting an attempt */
    tl_send(PEER, "a", 1, &o);
    uint16_t s0 = seq_of(&txq[0]);
    busy_from_peer(500, 10);
    CHECK(last_ev == TL_EV_PEER_BUSY);
    busy_from_peer(500, 10); /* the repetition is processed once */
    CHECK(n_event == 1);
    advance(800);
    CHECK(ntx == 1);
    /* 2. A new send after the announcement is held, not sent */
    CHECK(tl_send(PEER, "b", 1, &o) == TL_OK && ntx == 1);
    advance(5000);
    CHECK(ntx == 1 && n_result == 0);
    advance(10000 - 5800);
    CHECK(ntx == 3); /* both are sent when the time comes */
    CHECK((txq[1].b[2] & TL_F_RT) || (txq[2].b[2] & TL_F_RT)); /* one retransmission, one first transmission */
    CHECK(!((txq[1].b[2] & TL_F_RT) && (txq[2].b[2] & TL_F_RT)));
    ack_from_peer(s0);
    CHECK(last_res == TL_R_DELIVERED && last_info.tries == 2);
    ack_from_peer(seq_of(&txq[ntx - 1]) == s0 ? seq_of(&txq[ntx - 2]) : seq_of(&txq[ntx - 1]));
    CHECK(last_res == TL_R_DELIVERED && last_info.tries == 1);
    /* 3. "Can acknowledge again" (0 ms): the held frames are sent at once */
    busy_from_peer(501, 50);
    tl_send(PEER, "c", 1, &o);
    int n0 = ntx;
    advance(1000);
    CHECK(ntx == n0);
    busy_from_peer(502, 0);
    advance(0);
    CHECK(ntx == n0 + 1);
    /* 4. The deadline still applies while held */
    busy_from_peer(503, 50);
    tl_send_opt_t od = {true, 2, 3000, 6, false};
    tl_send(PEER, "d", 1, &od);
    advance(3000);
    CHECK(last_res == TL_R_EXPIRED && last_tag == 6 && last_info.tries == 0);
    tl_stats_t st;
    tl_get_stats(&st);
    CHECK(st.busy_defer >= 3);
    /* 5. Announcing on our own */
    int k = ntx;
    CHECK(tl_announce_busy(20, 0) == TL_OK && ntx == k + 2);
    CHECK(txq[k].b[1] == TL_T_CTRL && memcmp(txq[k].dst, BC, 6) == 0 && txq[k].b[8] == TL_CTRL_BUSY && txq[k].b[9] == 20);
    CHECK(seq_of(&txq[k]) == seq_of(&txq[k + 1]));
}

static void t_pstats(void)
{
    printf("Per-peer statistics (since start / since connection) and the event log\n");
    setup_cfg(false);
    tl_send_opt_t o = {true, 1, 0, 0, false};
    tl_send(PEER, "1", 1, &o);
    ack_from_peer(seq_of(&txq[ntx - 1]));
    tl_send(PEER, "2", 1, &o);
    advance(800);
    ack_from_peer(seq_of(&txq[ntx - 1]));
    tl_send(PEER, "3", 1, &o);
    advance(800); advance(800);
    tl_peer_stats_t life, conn;
    CHECK(tl_peer_stats(PEER, &life, &conn) == TL_OK);
    CHECK(life.sent == 3 && life.deliv == 2 && life.first_ok == 1 && life.noack == 1);
    CHECK(life.hist[0] == 1 && life.hist[1] == 1 && life.rssi_n == 2 && life.rssi_min == -40 && life.rssi_avg == -40);
    CHECK(memcmp(&life, &conn, sizeof(life)) == 0);
    CHECK(tl_peer_stats_reset(PEER) == TL_OK);
    tl_peer_stats(PEER, &life, &conn);
    CHECK(life.sent == 3 && conn.sent == 0);
    /* After deletion "since start" stays; after adding again "since connection" starts from 0 */
    tl_send(PEER, "4", 1, &o);
    CHECK(tl_peer_del(PEER) == TL_OK);
    CHECK(tl_peer_stats(PEER, &life, &conn) == TL_OK && life.sent == 4 && life.noack == 2 && conn.sent == 1);
    tl_peer_add(PEER);
    tl_peer_stats(PEER, &life, &conn);
    CHECK(life.sent == 4 && conn.sent == 0);
    CHECK(tl_peer_stats(OTHER, &life, NULL) == TL_ERR_NOPEER);
    /* Event log */
    busy_from_peer(600, 5);
    tl_hal_event(TL_EV_STALL_SUSPECTED, NULL);
    uint32_t ms = 1200;
    tl_hal_event(TL_EV_TX_REFUSED, &ms);
    tl_log_entry_t lg[TL_LOG_N];
    uint32_t total = 0;
    size_t n = tl_event_log(lg, TL_LOG_N, &total);
    CHECK(n == 3 && total == 3);
    CHECK(lg[0].ev == TL_EV_PEER_BUSY && memcmp(lg[0].mac, PEER, 6) == 0 && lg[0].val == 5);
    CHECK(lg[1].ev == TL_EV_STALL_SUSPECTED && lg[2].ev == TL_EV_TX_REFUSED && lg[2].val == 1200);
    for (int i = 0; i < 20; i++) tl_hal_event(TL_EV_STALL_SUSPECTED, NULL);
    n = tl_event_log(lg, 4, &total);
    CHECK(n == 4 && total == 23 && lg[3].ev == TL_EV_STALL_SUSPECTED);
    n = tl_event_log(lg, TL_LOG_N, NULL);
    CHECK(n == TL_LOG_N);
}

/* Trial (TL_F_HA): fast confirmation by the link-layer ACK; the ta-link ACK is aggregated and comes later */
static void t_hwack(void)
{
    printf("Link-layer ACK + aggregated ACK\n");
    tl_stats_t st;
    /* Sender */
    setup(false, false);
    tl_set_hw_ack(true);
    tl_set_hw_result_late(true); /* first check the form that reports on the ta-link ACK */
    tl_send_opt_t o = {true, 3, 0, 1, false};
    CHECK(tl_send(PEER, "a", 1, &o) == TL_OK);
    CHECK(ntx == 1 && (txq[0].b[2] & TL_F_HA) && (txq[0].b[2] & TL_F_AR));
    uint16_t sq = seq_of(&txq[0]);
    tl_hal_tx_status(PEER, txq[0].b, TL_HDR_LEN, true);
    CHECK(n_result == 0); /* a link-layer success alone does not mean delivered */
    advance(1000);
    CHECK(ntx == 1); /* no retransmission before the wait (2000 + 4000 until measured) */
    ack_from_peer(sq); /* 1000 us after the link-layer success -> the next waits are 1000 + 4 x 500 + 500 = 3500 us */
    CHECK(n_result == 1 && last_res == TL_R_DELIVERED && last_info.tries == 1);
    /* The link layer reported success, but no ACK comes (a mistaken Ack) -> retransmit */
    o.tag = 2;
    CHECK(tl_send(PEER, "b", 1, &o) == TL_OK);
    CHECK(ntx == 2);
    sq = seq_of(&txq[1]);
    tl_hal_tx_status(PEER, txq[1].b, 8, true);
    advance(3499);
    CHECK(ntx == 2);
    advance(1);
    CHECK(ntx == 3 && seq_of(&txq[2]) == sq && (txq[2].b[2] & TL_F_RT));
    tl_get_stats(&st);
    CHECK(st.hw_false_ok == 1 && st.hw_ack_ok == 2);
    ack_from_peer(sq);
    CHECK(n_result == 2 && last_res == TL_R_DELIVERED && last_info.tries == 2);
    /* Link-layer failure -> retransmit at once */
    o.tag = 3;
    CHECK(tl_send(PEER, "c", 1, &o) == TL_OK);
    CHECK(ntx == 4);
    tl_hal_tx_status(PEER, txq[3].b, 8, false);
    advance(1);
    CHECK(ntx == 5 && seq_of(&txq[4]) == seq_of(&txq[3]));
    CHECK(lock_depth == 0);

    /* Default: DELIVERED is reported on the link-layer success (like ESP-NOW). Later retransmissions are internal */
    setup(false, false);
    tl_set_hw_ack(true);
    o.tag = 9;
    o.retries = 1;
    CHECK(tl_send(PEER, "d", 1, &o) == TL_OK);
    tl_hal_tx_status(PEER, txq[0].b, TL_HDR_LEN, true);
    CHECK(n_result == 1 && last_res == TL_R_DELIVERED && last_tag == 9);
    advance(6000);
    CHECK(ntx == 2); /* no ACK came, so it was retransmitted internally */
    tl_hal_tx_status(PEER, txq[1].b, 8, true);
    CHECK(n_result == 1); /* not reported twice */
    advance(30000);
    tl_get_stats(&st);
    CHECK(n_result == 1 && st.hw_late_loss == 1 && st.res_delivered == 1);
    CHECK(lock_depth == 0);

    /* Receiver: the ACK is not returned at once but aggregated */
    setup(false, false);
    uint8_t b[32];
    size_t n = mk(b, TL_T_DATA, TL_F_AR | TL_F_HA, 0x1234, 5, "\x00x", 2);
    tl_input(PEER, ME, b, n, -40, t_now);
    CHECK(n_recv == 1 && ntx == 0);
    n = mk(b, TL_T_DATA, TL_F_AR | TL_F_HA, 0x1234, 6, "\x00y", 2);
    tl_input(PEER, ME, b, n, -40, t_now);
    tl_input(PEER, ME, b, n, -40, t_now); /* duplicate: not delivered, and the sequence number appears once in the ACK */
    CHECK(n_recv == 2 && ntx == 0);
    advance(1999);
    CHECK(ntx == 0);
    advance(1);
    CHECK(ntx == 1 && txq[0].b[1] == TL_T_ACK && txq[0].len == 7 + 2);
    CHECK(seq_of(&txq[0]) == 5 && txq[0].b[7] == 6 && txq[0].b[8] == 0 && memcmp(txq[0].dst, PEER, 6) == 0);
    /* returned at once when 8 are queued */
    for (uint16_t k = 0; k < 8; k++) {
        n = mk(b, TL_T_DATA, TL_F_AR | TL_F_HA, 0x1234, (uint16_t)(10 + k), "\x00z", 2);
        tl_input(PEER, ME, b, n, -40, t_now);
    }
    CHECK(ntx == 2 && txq[1].len == 7 + 14 && seq_of(&txq[1]) == 10 && txq[1].b[7 + 12] == 17);
    tl_get_stats(&st);
    CHECK(st.ack_agg_tx == 2 && st.ack_agg_seqs == 10);
    /* DATA without HA is acknowledged at once, as before */
    n = mk(b, TL_T_DATA, TL_F_AR, 0x1234, 30, "\x00w", 2);
    tl_input(PEER, ME, b, n, -40, t_now);
    CHECK(ntx == 3 && txq[2].b[1] == TL_T_ACK && txq[2].len == 7 && seq_of(&txq[2]) == 30);
    CHECK(lock_depth == 0);

    /* Piggybacked on a reply: if one ACK is queued, it rides on the DATA sent now and no aggregated ACK is sent */
    setup(false, false);
    tl_set_hw_ack(true);
    n = mk(b, TL_T_DATA, TL_F_AR | TL_F_HA, 0x1234, 40, "\x00x", 2);
    tl_input(PEER, ME, b, n, -40, t_now);
    tl_send_opt_t o2 = {true, 3, 0, 2, false};
    CHECK(tl_send(PEER, "r", 1, &o2) == TL_OK);
    CHECK(ntx == 1 && (txq[0].b[2] & TL_F_PA) && txq[0].b[7] == 40 && txq[0].b[8] == 0);
    CHECK(txq[0].len == TL_HDR_LEN + 2 + 1 + 1 && txq[0].b[10] == 'r');
    advance(3000);
    CHECK(ntx == 1); /* no aggregated ACK (and no DATA retransmission yet) */
    tl_get_stats(&st);
    CHECK(st.ack_pa == 1 && st.ack_agg_tx == 0);
    /* With two queued, nothing is piggybacked; they go in an aggregated ACK */
    n = mk(b, TL_T_DATA, TL_F_AR | TL_F_HA, 0x1234, 41, "\x00x", 2);
    tl_input(PEER, ME, b, n, -40, t_now);
    n = mk(b, TL_T_DATA, TL_F_AR | TL_F_HA, 0x1234, 42, "\x00x", 2);
    tl_input(PEER, ME, b, n, -40, t_now);
    o2.ack = false;
    CHECK(tl_send(PEER, "s", 1, &o2) == TL_OK);
    CHECK(ntx == 2 && !(txq[1].b[2] & TL_F_PA));
    advance(2000);
    CHECK(ntx == 3 && txq[2].b[1] == TL_T_ACK && txq[2].len == 7 + 2 && seq_of(&txq[2]) == 41 && txq[2].b[7] == 42);
    /* When the peer receives the piggybacked ACK, the sender's send becomes delivered */
    setup(false, false);
    tl_set_hw_ack(true);
    tl_set_hw_result_late(true);
    o2.ack = true;
    CHECK(tl_send(PEER, "a", 1, &o2) == TL_OK);
    uint16_t s2 = seq_of(&txq[0]);
    tl_hal_tx_status(PEER, txq[0].b, TL_HDR_LEN, true);
    uint8_t pb[2] = {(uint8_t)(s2 & 0xff), (uint8_t)(s2 >> 8)};
    uint8_t d[4] = {pb[0], pb[1], 0, 'e'};
    n = mk(b, TL_T_DATA, TL_F_PA, 0x1234, 77, d, 4);
    tl_input(PEER, ME, b, n, -40, t_now);
    CHECK(n_result == 1 && last_res == TL_R_DELIVERED && n_recv == 1);
    CHECK(lock_depth == 0);
}

/* ---- Added in the specification review (2026-12-21) ---- */
static void t_review(void)
{
    printf("Reception checks, 0xFFFF, Busy limit, retransmission outside the window\n");
    setup_cfg(false);
    uint8_t b[64];
    tl_stats_t st;
    /* Other versions are counted separately */
    size_t n = mk(b, TL_T_DATA, 0, 0x1234, 1, "a", 1); b[0] = 0x03; tl_input(PEER, ME, b, n, -50, t_now);
    tl_get_stats(&st);
    CHECK(n_recv == 0 && st.rx_drop_ver == 1);
    /* Unknown Type, DATA without the epoch, ACK with TS, and ACK with an odd length are discarded */
    n = mk_ep(b, 9, 0, 0x1234, 2, "ea", 2); tl_input(PEER, ME, b, n, -50, t_now);
    n = mk_ep(b, TL_T_DATA, 0, 0x1234, 3, NULL, 0); tl_input(PEER, ME, b, n, -50, t_now);
    {
        uint8_t pl[4] = {0, 0, 0, 0};
        n = mk(b, TL_T_ACK, TL_F_TS, 0x1234, 0, pl, 4); tl_input(PEER, ME, b, n, -50, t_now);
        n = mk(b, TL_T_ACK, 0, 0x1234, 0, pl, 1); tl_input(PEER, ME, b, n, -50, t_now);
    }
    tl_get_stats(&st);
    CHECK(n_recv == 0 && st.rx_drop_hdr == 4);
    /* Reserved flags are ignored */
    n = mk(b, TL_T_DATA, 0x20 | 0x80, 0x1234, 3, "a", 1); tl_input(PEER, ME, b, n, -50, t_now);
    CHECK(n_recv == 1);
    n_recv = 0;
    /* One ACK frame with several sequence numbers: the first in the Sequence field, the others after the header */
    {
        tl_send_opt_t oa = {true, 3, 0, 9, false};
        uint16_t q[3];
        ntx = 0;
        n_result = 0;
        for (int i = 0; i < 3; i++) { CHECK(tl_send(PEER, "m", 1, &oa) == TL_OK); q[i] = seq_of(&txq[i]); }
        uint8_t pl[4] = {(uint8_t)q[1], (uint8_t)(q[1] >> 8), (uint8_t)q[2], (uint8_t)(q[2] >> 8)};
        n = mk(b, TL_T_ACK, 0, 0x1234, q[0], pl, 4); tl_input(PEER, ME, b, n, -50, t_now);
        CHECK(n == 11 && n_result == 3 && last_res == TL_R_DELIVERED);
        n_result = 0;
    }
    /* 0xFFFF: DATA is accepted but not acknowledged. CTRL is discarded */
    ntx = 0;
    n = mk(b, TL_T_DATA, TL_F_AR, TL_NET_ANY, 4, "a", 1); tl_input(PEER, ME, b, n, -50, t_now);
    CHECK(n_recv == 1 && ntx == 0);
    {
        uint8_t pl[4] = {TL_CTRL_CH_MOVE, 11, 50, 0};
        n = mk(b, TL_T_CTRL, 0, TL_NET_ANY, 5, pl, 4); tl_input(PEER, BC, b, n, -50, t_now);
    }
    tl_get_stats(&st);
    CHECK(n_event == 0 && st.rx_drop_net == 1);
    /* Busy limit: a received length is limited to 1000 ms; the sender refuses more than 1000 ms */
    busy_from_peer(6, 60000);
    tl_send_opt_t o = {true, 3, 0, 5, false};
    ntx = 0;
    tl_send(PEER, "x", 1, &o);
    CHECK(t_timer != 0 && t_timer <= t_now + 1000000u);
    CHECK(tl_announce_busy(1001, 1) == TL_ERR_ARG && tl_announce_busy(1000, 1) == TL_OK);
    CHECK(lock_depth == 0);

    /* After more than 32 later sequence numbers are used, no retransmission; NO_ACK instead */
    setup_cfg(false);
    n_result = 0;
    tl_send(PEER, "y", 1, &o);
    for (int i = 0; i < 33; i++) tl_send(NULL, "z", 1, NULL);
    advance(5000);
    tl_get_stats(&st);
    CHECK(n_result == 1 && last_res == TL_R_NO_ACK && st.tx_win_stop == 1 && st.tx_retry == 0);
    /* Up to 32, retransmit */
    setup_cfg(false);
    n_result = 0;
    tl_send(PEER, "y", 1, &o);
    for (int i = 0; i < 31; i++) tl_send(NULL, "z", 1, NULL);
    advance(1000);
    tl_get_stats(&st);
    CHECK(st.tx_win_stop == 0 && st.tx_retry == 1);
    CHECK(lock_depth == 0);
}

/* The example frames of the specification (Appendix A), including the octets that the HAL puts before the header */
static void t_examples(void)
{
    printf("Example frames of the specification (Appendix A)\n");
    static const uint8_t PFX[5] = {127, TL_OI_0, TL_OI_1, TL_OI_2, TL_PROTOCOL};
    static const uint8_t DATA[] = {0x7F, 0xEA, 0x2D, 0x31, 0x01, 0x01, 0x01, 0x41, 0x4C, 0x4D, 0x34, 0x12, 0x5A, 0x90, 0x3C, 0x64};
    static const uint8_t ACK[] = {0x7F, 0xEA, 0x2D, 0x31, 0x01, 0x01, 0x02, 0x00, 0x4C, 0x4D, 0x34, 0x12, 0x35, 0x12};
    static const uint8_t BUSY[] = {0x7F, 0xEA, 0x2D, 0x31, 0x01, 0x01, 0x03, 0x00, 0x4C, 0x4D, 0x36, 0x12, 0x5A, 0x02, 0x0E, 0x00};
    CHECK(memcmp(PFX, DATA, 5) == 0 && memcmp(PFX, ACK, 5) == 0 && memcmp(PFX, BUSY, 5) == 0);
    tl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.net_id = 0x4D4C;
    cfg.hw_ack = true;
    cfg.no_jitter = true;
    cfg.cb.on_recv = cb_recv;
    cfg.cb.on_event = cb_event;
    ntx = n_recv = n_event = 0;
    tl_init(&cfg, &HAL);
    tl_peer_add(PEER);
    /* Receive: the DATA example and the next one; the aggregated T-ACK must equal the ACK example */
    uint8_t b[sizeof DATA];
    memcpy(b, DATA, sizeof b);
    tl_input(PEER, ME, b + 5, sizeof b - 5, -50, t_now);
    CHECK(n_recv == 1 && last_len == 3 && memcmp(last_data, DATA + 13, 3) == 0);
    b[10]++; /* sequence 0x1235 */
    tl_input(PEER, ME, b + 5, sizeof b - 5, -50, t_now);
    CHECK(n_recv == 2 && ntx == 0);
    t_now += 3000;
    tl_timer_fire();
    CHECK(ntx == 1 && txq[0].len == sizeof ACK - 5 && memcmp(txq[0].b, ACK + 5, sizeof ACK - 5) == 0);
    /* The Busy example is understood */
    tl_input(PEER, BC, BUSY + 5, sizeof BUSY - 5, -50, t_now);
    CHECK(n_event == 1 && last_ev == TL_EV_PEER_BUSY);
    /* Send: equal to the examples except for the sequence number and the epoch, which are random at each start */
    tl_input(PEER, ME, b + 5, sizeof b - 5, -50, t_now); /* clears Busy (a duplicate; queues a T-ACK) */
    t_now += 3000;
    tl_timer_fire();
    ntx = 0;
    tl_send_opt_t o = {.ack = true, .retries = 3, .tag = 1};
    CHECK(tl_send(PEER, DATA + 13, 3, &o) == TL_OK);
    CHECK(ntx == 1 && txq[0].len == sizeof DATA - 5);
    CHECK(memcmp(txq[0].b, DATA + 5, 5) == 0 && memcmp(txq[0].b + 8, DATA + 13, 3) == 0);
    ntx = 0;
    CHECK(tl_announce_busy(14, 1) == TL_OK);
    CHECK(ntx == 1 && txq[0].len == sizeof BUSY - 5);
    CHECK(memcmp(txq[0].b, BUSY + 5, 5) == 0 && memcmp(txq[0].b + 8, BUSY + 13, 3) == 0);
}

int main(void)
{
    t_bcast();
    t_default_tack();
    t_ack_ok();
    t_retry();
    t_deadline();
    t_window();
    t_rx();
    t_pa();
    t_chmove();
    t_adaptive();
    t_evict();
    t_clock();
    t_unresp();
    t_reserve();
    t_jitter();
    t_epoch();
    t_busy();
    t_pstats();
    t_hwack();
    t_review();
    t_examples();
    printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
