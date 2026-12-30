/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Unit tests of the common part of the 802.15.4 HAL (ta_link_154.c) with the real core and a simulated radio.
 */
#include <stdio.h>
#include <string.h>

#include "ta_link_154_port.h"
#include "ta_link_hal.h"

static int fails, checks;
#define CHECK(c)                                                \
    do {                                                        \
        checks++;                                               \
        if (!(c)) {                                             \
            fails++;                                            \
            printf("  NG %s:%d: %s\n", __FILE__, __LINE__, #c); \
        }                                                       \
    } while (0)

static const uint8_t ME[6] = {0x02, 0, 0, 0, 0, 0x01};
static const uint8_t PEER[6] = {0x02, 0, 0, 0, 0, 0x02};
static const uint8_t BC[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

/* ---- Simulated radio and OS ---- */
static uint64_t t_now = 1000000;
static uint32_t rnd = 1, rnd_fixed;
static bool rnd_fix;
static int crit, locks, ch_calls;
static uint8_t radio_ch;
typedef struct { uint64_t t; uint8_t n; bool lack; uint8_t f[TL_154_FRAME_MAX]; } air_t;
static air_t air[256];
static int nair;
static int ev_next = TL_154_TX_OK; /* outcome of the next transmissions; TL_154_TX_NONE: the radio stays silent */
static bool pending;
static uint64_t t_done;

uint64_t tl_154_p_now(void) { return t_now++; } /* waiting loops must end */
uint32_t tl_154_p_rand(void)
{
    if (rnd_fix) return rnd_fixed;
    rnd ^= rnd << 13; rnd ^= rnd >> 17; rnd ^= rnd << 5;
    return rnd;
}
bool tl_154_p_tx(const uint8_t *f, bool lack)
{
    CHECK(!pending || ev_next == TL_154_TX_NONE); /* a silent radio is given up after 8 ms */
    if (nair < 256) {
        air[nair].t = t_now; air[nair].n = (uint8_t)(f[0] - 1); air[nair].lack = lack;
        memcpy(air[nair].f, f, f[0] - 1u);
        nair++;
    }
    pending = true;
    t_done = t_now + (ev_next == TL_154_TX_BUSY ? 320 : 192 + (f[0] + 5u) * 32u + (lack ? 544u : 0));
    return true;
}
bool tl_154_p_channel(uint8_t ch) { CHECK(!pending); radio_ch = ch; ch_calls++; return true; }
void tl_154_p_lock(void) { locks++; }
void tl_154_p_unlock(void) { locks--; }
void tl_154_p_enter(void) { crit++; }
void tl_154_p_exit(void) { crit--; }
void tl_154_p_wake(void) {}

/* Runs the task for us microseconds of simulated time */
static void run(uint32_t us)
{
    uint64_t end = t_now + us;
    while (t_now < end) {
        if (pending && t_now >= t_done && ev_next != TL_154_TX_NONE) { pending = false; tl_154_isr_tx((tl_154_txev_t)ev_next, t_now); }
        uint64_t at = tl_154_poll();
        if (at && at <= t_now) continue;
        uint64_t nx = end;
        if (at && at < nx) nx = at;
        if (pending && t_done > t_now && t_done < nx) nx = t_done;
        if (nx > t_now) t_now = nx;
    }
}

static int n_recv, n_result;
static tl_result_t last_res;
static uint8_t last_data[128], last_tries;
static size_t last_len;
static void on_recv(const uint8_t s[6], const uint8_t *d, size_t n, const tl_rx_info_t *i, void *u)
{
    (void)s; (void)i; (void)u;
    n_recv++; last_len = n; memcpy(last_data, d, n);
}
static void on_result(uint32_t tag, tl_result_t r, const tl_tx_info_t *i, void *u)
{
    (void)tag; (void)u;
    n_result++; last_res = r; last_tries = i->tries;
}
static void setup(bool ha)
{
    uint8_t ext[8];
    tl_154_opt_t o = {0};
    tl_config_t c;
    memset(&c, 0, sizeof(c));
    o.channel = 20;
    run(100000); /* lets the previous test end */
    if (pending) { pending = false; ev_next = TL_154_TX_OK; tl_154_isr_tx(TL_154_TX_OK, t_now); run(100000); }
    c.net_id = 0x4D4C;
    c.hw_ack = ha;
    c.no_jitter = true;
    c.ch_auto_follow = true;
    c.cb.on_recv = on_recv;
    c.cb.on_result = on_result;
    CHECK(tl_154_prepare(&o, &c) == TL_OK);
    tl_154_set_mac(ME, ext);
    CHECK(tl_154_core_start(&c, 20) == TL_OK);
    tl_154_clear_stats();
    tl_peer_add(PEER);
    ev_next = TL_154_TX_OK;
    rnd_fix = false;
    nair = n_recv = n_result = ch_calls = 0;
}
/* A frame from the peer, as the radio delivers it */
static void from_peer(const uint8_t dst[6], const uint8_t *body, size_t n)
{
    uint8_t f[TL_154_FRAME_MAX];
    size_t k = tl_154_build(f, PEER, dst, 0, body, n);
    CHECK(k > 0);
    tl_154_isr_rx(f, (uint8_t)k, -50, t_now);
}
static const uint8_t *body_of(const air_t *a) { return a->f + ((a->f[2] & 0x0C) == 0x0C ? 26 : 20); }
static void tack_for(const air_t *a)
{
    const uint8_t *b = body_of(a);
    uint8_t k[7] = {TL_VERSION, TL_T_ACK, 0, 0x4C, 0x4D, b[TL_OFF_SEQ], b[TL_OFF_SEQ + 1]};
    from_peer(ME, k, sizeof(k));
}
static tl_err_t send_ack(size_t n)
{
    static uint8_t d[100];
    tl_send_opt_t o = {0};
    o.ack = true; o.retries = 3; o.tag = 1;
    return tl_send(PEER, d, n, &o);
}

/* ---- Tests ---- */
/* The example frames of the specification (appendix), without the FCS */
static const uint8_t EX_DATA[] = {38, 0x61, 0xDC, 0x10, 0x4C, 0x4D, 0x02, 0, 0, 0xFE, 0xFF, 0, 0, 0x02, 0x01, 0, 0, 0xFE, 0xFF, 0, 0, 0x02,
                                  0x01, 0xEA, 0x2D, 0x31, 0x01, 0x01, 0x41, 0x4C, 0x4D, 0x34, 0x12, 0x5A, 0x90, 0x3C, 0x64};
static const uint8_t EX_BUSY[] = {32, 0x41, 0xD8, 0x11, 0x4C, 0x4D, 0xFF, 0xFF, 0x01, 0, 0, 0xFE, 0xFF, 0, 0, 0x02,
                                  0x01, 0xEA, 0x2D, 0x31, 0x01, 0x03, 0x00, 0x4C, 0x4D, 0x36, 0x12, 0x5A, 0x02, 0x0E, 0x00};
static void t_format(void)
{
    uint8_t f[TL_154_FRAME_MAX], s[6], d[6], g[TL_154_FRAME_MAX];
    CHECK(tl_154_build(f, ME, PEER, 0x10, EX_DATA + 26, 11) == sizeof(EX_DATA) && !memcmp(f, EX_DATA, sizeof(EX_DATA)));
    CHECK(tl_154_build(f, ME, BC, 0x11, EX_BUSY + 20, 11) == sizeof(EX_BUSY) && !memcmp(f, EX_BUSY, sizeof(EX_BUSY)));
    CHECK(tl_154_parse(EX_DATA, sizeof(EX_DATA), PEER, s, d) == 26 && !memcmp(s, ME, 6) && !memcmp(d, PEER, 6));
    CHECK(tl_154_parse(EX_BUSY, sizeof(EX_BUSY), PEER, s, d) == 20 && !memcmp(s, ME, 6) && !memcmp(d, BC, 6));
    CHECK(tl_154_parse(EX_DATA, sizeof(EX_DATA), ME, s, d) == 0); /* for another device */
    CHECK(tl_154_parse(EX_DATA, sizeof(EX_DATA), NULL, s, d) == 26);
    /* No L-ACK for a T-ACK */
    uint8_t ack[7] = {1, TL_T_ACK, 0, 0x4C, 0x4D, 0, 0};
    CHECK(tl_154_build(f, ME, PEER, 0, ack, 7) == 33 && !(f[1] & 0x20));
    /* Every changed octet of the frame up to the ta-link header matters, except the length (checked by the radio), the
     * MAC sequence number, the PAN ID (checked by the core with the Network ID), and the sender's address octets */
    for (int i = 1; i < 26; i++) {
        memcpy(g, EX_DATA, sizeof(EX_DATA));
        g[i] ^= 0x80;
        bool free_field = i == 3 || i == 4 || i == 5 || (i >= 14 && i < 22 && i != 17 && i != 18);
        CHECK((tl_154_parse(g, sizeof(EX_DATA), PEER, s, d) != 0) == free_field);
    }
    memcpy(g, EX_DATA, sizeof(EX_DATA));
    g[1] |= 0x08; CHECK(!tl_154_parse(g, sizeof(EX_DATA), PEER, s, d)); /* MAC security */
    for (size_t n = 0; n < 33; n++) CHECK(!tl_154_parse(EX_DATA, n, PEER, s, d));
    for (size_t n = 0; n < 27; n++) CHECK(!tl_154_parse(EX_BUSY, n, PEER, s, d));
    /* Length limits */
    uint8_t b[120] = {1, TL_T_DATA};
    CHECK(tl_154_build(f, ME, PEER, 0, b, 100) == 126 && f[0] == 127);
    CHECK(tl_154_build(f, ME, PEER, 0, b, 101) == 0);
    CHECK(tl_154_build(f, ME, PEER, 0, b, 6) == 0);
}
static void t_options(void)
{
    tl_154_opt_t o = {0};
    tl_config_t c;
    memset(&c, 0, sizeof(c));
    CHECK(tl_154_prepare(&o, &c) == TL_ERR_ARG);
    o.channel = 27; CHECK(tl_154_prepare(&o, &c) == TL_ERR_ARG);
    o.channel = 26; o.mac = BC; CHECK(tl_154_prepare(&o, &c) == TL_ERR_ARG);
    o.mac = NULL; c.ack_delay_us = 5000;
    CHECK(tl_154_prepare(&o, &c) == TL_OK);
    CHECK(c.ack_delay_us == 5000 && c.tack_us == 3500 && c.backstop_us == 60000 && c.e2e_init_us == 22000 && c.e2e_margin_us == 15000 &&
          c.e2e_max_us == 90000 && c.wait_backoff && c.tack_from_tx_end);
}
static void t_send(void)
{
    for (int ha = 0; ha < 2; ha++) {
        setup(ha);
        tl_limits_t l;
        tl_get_limits(&l);
        CHECK(l.max_payload == 92 || l.max_payload == 88);
        uint64_t t = t_now;
        CHECK(send_ack(92) == TL_OK);
        run(6000);
        CHECK(nair == 1 && air[0].lack && air[0].f[0] == 127);
        CHECK(air[0].t - t < 100); /* no random delay before the first attempt */
        if (!ha) CHECK(n_result == 0);
        tack_for(&air[0]);
        run(1000);
        CHECK(n_result == 1 && last_res == TL_R_DELIVERED && last_tries == 1);
        run(200000);
        CHECK(nair == 1); /* no needless retransmission */
    }
    setup(true);
    CHECK(send_ack(93) == TL_ERR_SIZE);
}
static void t_no_ack(void)
{
    for (int ha = 0; ha < 2; ha++) {
        setup(ha);
        ev_next = ha ? TL_154_TX_NOACK : TL_154_TX_OK;
        send_ack(10);
        run(400000);
        CHECK(nair == 4 && n_result == 1 && last_tries == 4);
        CHECK(last_res == TL_R_NO_ACK);
        for (int i = 1; i < nair; i++) {
            CHECK((body_of(&air[i])[TL_OFF_FLAGS] & TL_F_RT) && air[i].f[3] == (uint8_t)(air[i - 1].f[3] + 1));
        }
    }
}
static void t_busy(void)
{
    setup(true);
    ev_next = TL_154_TX_BUSY;
    rnd_fix = true; rnd_fixed = 0xFFFFFFFF; /* the longest delays */
    tl_send(PEER, "x", 1, NULL); /* not acknowledged: one transmission only */
    run(50000);
    CHECK(nair == 5);
    static const uint32_t want[4] = {3, 7, 15, 15};
    for (int i = 0; i < 4 && i + 1 < nair; i++) {
        uint32_t gap = (uint32_t)(air[i + 1].t - air[i].t) - 320;
        CHECK(gap >= want[i] * 320 && gap < want[i] * 320 + 100);
    }
    for (int i = 1; i < nair; i++) CHECK(air[i].f[3] == air[0].f[3]); /* the same frame */
    tl_154_stats_t s;
    tl_154_get_stats(&s);
    CHECK(s.cca_busy == 5 && s.tx_giveup == 1 && s.tx_time_max < 20000);
    /* An attempt that found the channel busy counts, and the next one follows; the result is not TX_FAIL */
    setup(false);
    ev_next = TL_154_TX_BUSY;
    send_ack(10);
    run(300000);
    CHECK(nair == 20 && n_result == 1 && last_res == TL_R_NO_ACK && last_tries == 4);
}
static void t_queue(void)
{
    /* A T-ACK overtakes waiting DATA frames; frames are 640 us apart */
    setup(false);
    for (int i = 0; i < 3; i++) CHECK(tl_send(PEER, "abcdefghij", 10, NULL) == TL_OK);
    run(300);
    CHECK(nair == 1);
    uint8_t b[] = {TL_VERSION, TL_T_DATA, TL_F_AR, 0x4C, 0x4D, 1, 0, 0x5A, 'h', 'i'};
    from_peer(ME, b, sizeof(b));
    run(30000);
    CHECK(n_recv == 1 && last_len == 2 && !memcmp(last_data, "hi", 2));
    CHECK(nair == 4 && body_of(&air[1])[TL_OFF_TYPE] == TL_T_ACK && !air[1].lack);
    for (int i = 1; i < nair; i++) {
        uint32_t end = 192 + (air[i - 1].n + 6u) * 32u + (air[i - 1].lack ? 544u : 0);
        CHECK(air[i].t - air[i - 1].t >= end + 640);
    }
    /* A full queue refuses, and keeps what it has */
    setup(false);
    ev_next = TL_154_TX_NONE;
    int okn = 0;
    for (int i = 0; i < 20; i++) okn += tl_send(PEER, "a", 1, NULL) == TL_OK;
    tl_154_stats_t s;
    tl_154_get_stats(&s);
    CHECK(okn == 15 && s.q_full == 5 && s.q_max == 15);
    /* A silent radio does not block the queue, and old frames are given up within T_BACKSTOP */
    run(65000);
    tl_154_get_stats(&s);
    CHECK(s.tx_stale > 0 && s.tx_time_max < 60000);
    pending = false;
}
/* Many frames on a busy channel: every one ends within T_BACKSTOP, also those deep in the queue */
static void t_stale(void)
{
    setup(true);
    ev_next = TL_154_TX_BUSY;
    rnd_fix = true; rnd_fixed = 0xFFFFFFFF;
    for (int i = 0; i < 15; i++) CHECK(tl_send(PEER, "a", 1, NULL) == TL_OK);
    run(200000);
    tl_154_stats_t s;
    tl_154_get_stats(&s);
    CHECK(s.tx_stale + s.tx_giveup == 15 && s.tx_stale >= 10 && s.tx_time_max < 60000);
}
static void t_radio_silent(void)
{
    setup(true);
    ev_next = TL_154_TX_NONE;
    CHECK(send_ack(10) == TL_OK);
    run(400000);
    CHECK(n_result == 1 && last_res == TL_R_NO_ACK);
    CHECK(nair > 4);
}
static void t_channel(void)
{
    setup(true);
    CHECK(tl_set_channel(10) != TL_OK && tl_set_channel(27) != TL_OK && tl_get_channel() == 20);
    CHECK(tl_set_channel(25) == TL_OK && tl_get_channel() == 25);
    run(10);
    CHECK(radio_ch == 25);
    /* Not while a frame is on the air */
    CHECK(send_ack(90) == TL_OK);
    run(1000);
    CHECK(pending && tl_set_channel(15) == TL_OK && tl_get_channel() == 15);
    run(500);
    CHECK(pending && radio_ch == 25);
    run(6000);
    CHECK(!pending && radio_ch == 15);
    /* The radio is not touched when nothing changes */
    int n = ch_calls;
    run(100000);
    CHECK(ch_calls == n);
}
static void t_hold(void)
{
    /* No transmission while the radio returns an L-ACK */
    setup(true);
    uint64_t until = t_now + 700;
    tl_154_isr_hold(until);
    tl_send(PEER, "a", 1, NULL);
    run(3000);
    CHECK(nair == 1 && air[0].t >= until && air[0].t < until + 200);
}
static void t_rx(void)
{
    setup(true);
    tl_154_stats_t s;
    /* Other networks and other protocols */
    uint8_t b[] = {TL_VERSION, TL_T_DATA, 0, 0x4D, 0x4D, 1, 0, 0x5A, 'n'};
    from_peer(ME, b, sizeof(b));
    run(100);
    CHECK(n_recv == 0);
    uint8_t f[TL_154_FRAME_MAX];
    memset(f, 0xAA, sizeof(f));
    tl_154_isr_rx(f, 60, -50, t_now);
    run(100);
    tl_154_get_stats(&s);
    CHECK(s.rx_drop_form == 1 && s.rx_frames == 1);
    /* The Network ID 0xFFFF is received by all */
    b[3] = b[4] = 0xFF;
    from_peer(BC, b, sizeof(b));
    run(100);
    CHECK(n_recv == 1);
    /* More frames than the ring holds */
    b[3] = 0x4C; b[4] = 0x4D;
    for (int i = 0; i < 20; i++) { b[5] = (uint8_t)(10 + i); from_peer(ME, b, sizeof(b)); }
    run(1000);
    tl_154_get_stats(&s);
    CHECK(n_recv == 16 && s.rx_ring_full == 5);
    tl_154_test_drop(100);
    b[5] = 60; from_peer(ME, b, sizeof(b));
    run(100);
    CHECK(n_recv == 16);
    tl_154_test_drop(0);
}

int main(void)
{
    t_format(); t_options(); t_send(); t_no_ack(); t_busy(); t_queue(); t_stale(); t_radio_silent(); t_channel(); t_hold(); t_rx();
    CHECK(crit == 0 && locks == 0);
    printf("%s: %d checks, %d failed\n", fails ? "NG" : "OK", checks, fails);
    return fails != 0;
}
