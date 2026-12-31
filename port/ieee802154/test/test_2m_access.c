/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Unit tests of the channel access at 2 Mbps (ta_link_154.c with TL_154_2M), with the real core and a simulated radio.
 */
#include <stdio.h>
#include <string.h>

#include "ta_link_154_port.h"
#include "ta_link_2m_codec.h"
#include "ta_link_hal.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("  NG %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static const uint8_t ME[6] = {0x02, 0, 0, 0, 0, 0x01}, PEER[6] = {0x02, 0, 0, 0, 0, 0x02};
static uint64_t t_now = 1000000, t_done;
static uint32_t rnd;
static bool pending;
typedef struct { uint64_t t, end; uint8_t type, seq[2]; } air_t;
static air_t air[64];
static int nair;

uint64_t tl_154_p_now(void) { return t_now++; }
uint32_t tl_154_p_rand(void) { return rnd; }
bool tl_154_p_tx(const uint8_t *f, bool now)
{
    (void)now;
    const uint8_t *b = f + ((f[2] & 0x0C) == 0x0C ? 26 : 20);
    t_done = t_now + 40 + (f[0] + 7u) * 4u;
    if (nair < 64) {
        air[nair].t = t_now; air[nair].end = t_done; air[nair].type = b[TL_OFF_TYPE];
        memcpy(air[nair].seq, b + TL_OFF_SEQ, 2);
        nair++;
    }
    pending = true;
    return true;
}
bool tl_154_p_channel(uint8_t ch) { (void)ch; return true; }
void tl_154_p_lock(void) {}
void tl_154_p_unlock(void) {}
void tl_154_p_enter(void) {}
void tl_154_p_exit(void) {}
void tl_154_p_wake(void) {}

static void run(uint32_t us)
{
    uint64_t end = t_now + us;
    while (t_now < end) {
        if (pending && t_now >= t_done) { pending = false; tl_154_isr_tx(TL_154_TX_OK, t_done); }
        uint64_t at = tl_154_poll(), nx = end;
        if (at && at <= t_now) continue;
        if (at && at < nx) nx = at;
        if (pending && t_done < nx) nx = t_done;
        if (nx > t_now) t_now = nx;
    }
}
static void from_peer(const uint8_t *body, size_t n)
{
    uint8_t f[TL_154_FRAME_MAX];
    size_t k = tl_154_build(f, PEER, ME, 0, body, n);
    CHECK(k > 0);
    tl_154_isr_rx(f, (uint8_t)k, -50, t_now);
}
static void data_from_peer(uint16_t seq)
{
    uint8_t b[10] = {TL_VERSION, TL_T_DATA, TL_F_AR, 0x4C, 0x4D, (uint8_t)seq, (uint8_t)(seq >> 8), 0x33, 1, 2};
    from_peer(b, sizeof(b));
}
static uint64_t tack(int i) /* the T-ACK to air[i] arrives now; returns its time */
{
    uint8_t k[7] = {TL_VERSION, TL_T_ACK, 0, 0x4C, 0x4D, air[i].seq[0], air[i].seq[1]};
    uint64_t t = t_now;
    from_peer(k, sizeof(k));
    return t;
}
static void send_n(int n)
{
    static const uint8_t d[10];
    tl_send_opt_t o = {0};
    o.ack = true; o.retries = 3;
    while (n--) CHECK(tl_send(PEER, d, sizeof(d), &o) == TL_OK);
}
static void setup(uint32_t r)
{
    uint8_t ext[8];
    tl_154_opt_t o = {0};
    tl_config_t c;
    memset(&c, 0, sizeof(c));
    rnd = 0;
    run(200000);
    o.channel = 62;
    c.net_id = 0x4D4C;
    c.no_jitter = true;
    CHECK(tl_154_prepare(&o, &c) == TL_OK);
    tl_154_set_mac(ME, ext);
    CHECK(tl_154_core_start(&c, 62) == TL_OK);
    tl_peer_add(PEER);
    run(10000);
    rnd = r;
    nair = 0;
}
/* Sends n frames, the first is acknowledged; returns the time from the T-ACK to the second */
static uint64_t gap(int n, bool peer_sends, uint32_t before)
{
    static uint16_t seq = 100;
    setup(0);
    if (peer_sends) { data_from_peer(++seq); run(before); nair = 0; }
    send_n(n);
    run(300);
    CHECK(nair == 1);
    uint64_t t = tack(0);
    run(1000);
    CHECK(nair >= 2 && air[1].type == TL_T_DATA);
    return air[1].t - t;
}

/* The example frame at 2 Mbit/s in the specification: built, whitened, and read back */
static void example(void)
{
    static const uint8_t body[] = {0x01, 0x01, 0x01, 0x4C, 0x4D, 0x34, 0x12, 0x5A, 0x90, 0x3C, 0x64};
    static const uint8_t plain[] = {0x41, 0xDC, 0x10, 0x4C, 0x4D, 0x02, 0x00, 0x00, 0xFE, 0xFF, 0x00, 0x00, 0x02,
                                    0x01, 0x00, 0x00, 0xFE, 0xFF, 0x00, 0x00, 0x02, 0x01, 0xEA, 0x2D, 0x31, 0x01,
                                    0x01, 0x01, 0x4C, 0x4D, 0x34, 0x12, 0x5A, 0x90, 0x3C, 0x64, 0xEB, 0x05};
    static const uint8_t sent[] = {0x26, 0xB1, 0xD2, 0xDD, 0xBA, 0x8F, 0x1B, 0x12, 0x75, 0xC3, 0x16, 0x1C, 0xB8,
                                   0xC9, 0x2A, 0x05, 0xAA, 0x40, 0xE9, 0xEC, 0xB6, 0x04, 0xDC, 0x2D, 0x9E, 0x9D,
                                   0x62, 0xD0, 0x5E, 0x56, 0x28, 0x38, 0x8A, 0xF3, 0x59, 0x53, 0x2D, 0x1D, 0xD6};
    uint8_t f[TL_154_FRAME_MAX], o[TL_2M_PSDU_MAX + 1], s[6], d[6];
    tl_2m_tables();
    CHECK(tl_154_build(f, ME, PEER, 0x10, body, sizeof(body)) == sizeof(plain) - 2 + 1);
    CHECK(f[0] == sizeof(plain) && !memcmp(f + 1, plain, sizeof(plain) - 2));
    tl_2m_seal(o, f);
    CHECK(!memcmp(o, sent, sizeof(sent)));
    CHECK(tl_2m_open(o, 0, o[0], 0) == 0 && !memcmp(o + 1, plain, sizeof(plain)));
    CHECK(tl_154_parse(o, sizeof(plain) - 1, PEER, s, d) == 26 && !memcmp(s, ME, 6));
}

int main(void)
{
    example();
    /* Only this device sends: the next frame goes at once after the T-ACK */
    CHECK(gap(4, false, 0) < 130);
    /* The peer sends too: with 2 or more frames waiting, this device lets it go first */
    uint64_t g = gap(4, true, 1500);
    CHECK(g >= 830 && g < 900);
    /* ... and goes on as soon as the peer had its turn */
    setup(0);
    data_from_peer(300);
    run(1500);
    nair = 0;
    send_n(4);
    run(300);
    (void)tack(0);
    run(300);
    CHECK(nair == 1);
    data_from_peer(301);
    uint64_t t1 = t_now;
    run(500);
    CHECK(nair >= 3 && air[1].type == TL_T_ACK && air[2].type == TL_T_DATA && air[2].t - t1 < 400);
    /* One frame waits: no delay */
    CHECK(gap(2, true, 1500) < 130);
    /* The peer's last frame is long ago: no delay */
    CHECK(gap(4, true, 6000) < 130);

    /* The missing T-ACK does not raise BE: a retry that also waits for the T-ACK to another frame draws from 0 to 3 */
    setup(7);
    send_n(2);
    run(4000);
    CHECK(nair >= 3 && !memcmp(air[2].seq, air[0].seq, 2));
    CHECK(air[2].t - air[1].end >= 980 && air[2].t - air[1].end < 1040);

    /* No T-ACK: the next frame waits for its time, then for a random number of backoff periods of 160 us */
    uint64_t d[4];
    for (uint32_t r = 0; r < 4; r++) {
        setup(r);
        send_n(2);
        run(1300);
        CHECK(nair >= 2);
        d[r] = air[1].t - air[0].end;
        CHECK(d[r] >= 500 + 160 * r && d[r] < 560 + 160 * r);
    }
    /* A T-ACK ends this wait, whatever the random number was */
    setup(3);
    send_n(2);
    run(300);
    uint64_t t = tack(0);
    run(300);
    CHECK(nair == 2 && air[1].t - t < 130);
    /* A T-ACK of this device does not wait for the answer to its own frame */
    setup(0);
    send_n(2);
    run(250);
    t = t_now;
    data_from_peer(500);
    run(200);
    CHECK(nair == 2 && air[1].type == TL_T_ACK && air[1].t - t < 200);

    printf("%s: %d checks, %d failed\n", fails ? "NG" : "OK", checks, fails);
    return fails != 0;
}
