/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Tests of SEC (spec 10) with two TLEs, A and B, in one program. The core is compiled twice; the second copy
 * has its public functions renamed to tlb_* (tl_rename_b.h). A fake medium queues the frames each TLE sends
 * and delivers them to the other, and can drop, modify, record, or replay frames.
 *
 *   cc -std=c99 -Wall -Wextra -pedantic -Werror -DTL_TEST -I../include -c ../src/ta_link.c -o ta_a.o
 *   cc -std=c99 -Wall -Wextra -pedantic -Werror -DTL_TEST -I../include -include tl_rename_b.h -c ../src/ta_link.c -o ta_b.o
 *   cc -std=c99 -Wall -Wextra -pedantic -Werror -I../include ta_a.o ta_b.o ../src/tl_ascon.c test_sec.c -o test_sec && ./test_sec
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ta_link.h"
#include "ta_link_hal.h"

/* The B copy of the API (same signatures as tl_*) */
tl_err_t tlb_init(const tl_config_t *cfg, const struct tl_hal *hal);
tl_err_t tlb_peer_add(const uint8_t mac[6]);
tl_err_t tlb_peer_del(const uint8_t mac[6]);
tl_err_t tlb_send(const uint8_t *dst, const void *data, size_t len, const tl_send_opt_t *opt);
tl_err_t tlb_peer_set_sec(const uint8_t mac[6], const tl_sec_opt_t *opt);
tl_err_t tlb_sec_rekey(const uint8_t mac[6]);
tl_err_t tlb_peer_info(const uint8_t mac[6], tl_peer_info_t *out);
tl_err_t tlb_announce_busy(uint16_t ms, uint8_t repeat);
void tlb_get_stats(tl_stats_t *out);
void tlb_input(const uint8_t src[6], const uint8_t dst[6], const uint8_t *body, size_t len, int8_t rssi, uint64_t t_rx_us);
void tlb_timer_fire(void);
void tlb_hal_tx_status(const uint8_t dst[6], const uint8_t *body, size_t len, bool ok);
int tlb_sec_idle(void);
void tlb_set_hw_ack(bool on);
void tl_test_ctr_add(uint32_t n);
void tl_test_sec_force(const uint8_t mac[6], uint8_t sid, const uint8_t ktx[16], const uint8_t krx[16], uint32_t ctr, uint8_t ep);
void tlb_test_sec_force(const uint8_t mac[6], uint8_t sid, const uint8_t ktx[16], const uint8_t krx[16], uint32_t ctr, uint8_t ep);

static int fails, checks;
#define CHECK(c)                                                              \
    do {                                                                      \
        checks++;                                                             \
        if (!(c)) {                                                           \
            fails++;                                                          \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);             \
        }                                                                     \
    } while (0)

static const uint8_t MAC_A[6] = {0x02, 0, 0, 0, 0, 0x01};
static const uint8_t MAC_B[6] = {0x02, 0, 0, 0, 0, 0x02};
static const uint8_t BC[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static uint64_t T = 1000000;

/* ---- Per-device fake HAL and upper layer ---- */
typedef struct {
    const uint8_t *mac;
    uint64_t timer;
    uint32_t rnd;
    int established, failed, recv, busy_ev;
    uint8_t last_sid;
    uint8_t data[300];
    size_t len;
    tl_rx_info_t info;
    int res_delivered, res_other;
} tdev_t;
static tdev_t DA, DB;

typedef struct {
    int from; /* 0 = A, 1 = B */
    uint8_t dst[6];
    uint8_t b[400];
    size_t len;
} frame_t;
static frame_t Q[512];
static int qn;
/* Medium hooks: return false to drop. May modify the frame. */
static bool (*hook)(frame_t *f);
static frame_t rec[64];
static int nrec;

static int h_tx(void *c, const uint8_t dst[6], const uint8_t *b, size_t len)
{
    if (qn < 512 && len <= sizeof Q[0].b) {
        Q[qn].from = c == &DA ? 0 : 1;
        memcpy(Q[qn].dst, dst, 6);
        memcpy(Q[qn].b, b, len);
        Q[qn].len = len;
        qn++;
    }
    return 0;
}
static uint64_t h_now(void *c) { (void)c; return T; }
static void h_timer(void *c, uint64_t at) { ((tdev_t *)c)->timer = at; }
static void h_lock(void *c) { (void)c; }
static void h_unlock(void *c) { (void)c; }
static void h_mac(void *c, uint8_t m[6]) { memcpy(m, ((tdev_t *)c)->mac, 6); }
static uint32_t h_rand(void *c)
{
    tdev_t *d = (tdev_t *)c;
    uint32_t x = d->rnd;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    d->rnd = x;
    return x;
}
static tl_hal_t HAL_A = {&DA, h_tx, h_now, h_timer, h_lock, h_unlock, NULL, NULL, h_mac, 1400, h_rand};
static tl_hal_t HAL_B = {&DB, h_tx, h_now, h_timer, h_lock, h_unlock, NULL, NULL, h_mac, 1400, h_rand};

static void cb_recv(const uint8_t src[6], const uint8_t *d, size_t len, const tl_rx_info_t *info, void *u)
{
    (void)src;
    tdev_t *v = (tdev_t *)u;
    v->recv++;
    memcpy(v->data, d, len);
    v->len = len;
    v->info = *info;
}
static void cb_result(uint32_t tag, tl_result_t r, const tl_tx_info_t *info, void *u)
{
    (void)tag; (void)info;
    tdev_t *v = (tdev_t *)u;
    if (r == TL_R_DELIVERED) v->res_delivered++;
    else v->res_other++;
}
static void cb_event(tl_event_t ev, const void *arg, void *u)
{
    tdev_t *v = (tdev_t *)u;
    if (ev == TL_EV_SEC_ESTABLISHED) { v->established++; v->last_sid = ((const tl_sec_ev_t *)arg)->session_id; }
    if (ev == TL_EV_SEC_FAILED) v->failed++;
    if (ev == TL_EV_PEER_BUSY) v->busy_ev++;
}

/* Delivers queued frames in order (including frames sent while delivering). */
static void pump(void)
{
    for (int i = 0; i < qn; i++) {
        frame_t f = Q[i];
        if (hook && !hook(&f)) continue;
        if (f.from == 0) tlb_input(MAC_A, f.dst, f.b, f.len, -40, T);
        else tl_input(MAC_B, f.dst, f.b, f.len, -40, T);
    }
    qn = 0;
}

/* Advances time in 100 us steps, firing timers and delivering frames. */
static void run(uint64_t us)
{
    pump();
    for (uint64_t k = 0; k < us; k += 100) {
        T += 100;
        if (DA.timer && DA.timer <= T) { DA.timer = 0; tl_timer_fire(); }
        if (DB.timer && DB.timer <= T) { DB.timer = 0; tlb_timer_fire(); }
        pump();
    }
}

static const uint8_t KEY[16] = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f};

static tl_config_t cfg_for(tdev_t *d)
{
    tl_config_t c;
    memset(&c, 0, sizeof c);
    c.net_id = 0x4D4C;
    c.no_jitter = true;
    c.cb.on_recv = cb_recv;
    c.cb.on_result = cb_result;
    c.cb.on_event = cb_event;
    c.cb.user = d;
    return c;
}

static void init_a(uint32_t seed)
{
    memset(&DA, 0, sizeof DA);
    DA.mac = MAC_A;
    DA.rnd = seed;
    tl_config_t c = cfg_for(&DA);
    tl_init(&c, &HAL_A);
    tl_peer_add(MAC_B);
}
static void init_b(uint32_t seed)
{
    memset(&DB, 0, sizeof DB);
    DB.mac = MAC_B;
    DB.rnd = seed;
    tl_config_t c = cfg_for(&DB);
    tlb_init(&c, &HAL_B);
    tlb_peer_add(MAC_A);
}

static void setup(void)
{
    qn = 0;
    hook = NULL;
    nrec = 0;
    init_a(0x1234567u);
    init_b(0x89abcdefu);
}

static tl_sec_opt_t sec_opt(const uint8_t *key)
{
    tl_sec_opt_t o;
    memset(&o, 0, sizeof o);
    o.required = true;
    o.suite = TL_SEC_SUITE_ASCON_T64;
    o.key_id = 7;
    memcpy(o.key, key, 16);
    return o;
}

static void establish(void)
{
    tl_sec_opt_t o = sec_opt(KEY);
    CHECK(tl_peer_set_sec(MAC_B, &o) == TL_OK);
    CHECK(tlb_peer_set_sec(MAC_A, &o) == TL_OK);
    run(5000);
}

static const tl_send_opt_t ACKD = {true, 3, 0, 1, false};

static bool contains(const uint8_t *b, size_t n, const uint8_t *pat, size_t m)
{
    for (size_t i = 0; i + m <= n; i++)
        if (memcmp(b + i, pat, m) == 0) return true;
    return false;
}

/* ---- Hooks ---- */
static bool hook_record_a(frame_t *f)
{
    if (f->from == 0 && nrec < 64) rec[nrec++] = *f;
    return true;
}
static bool hook_flip_a_data(frame_t *f)
{
    if (f->from == 0 && f->b[TL_OFF_TYPE] == TL_T_DATA && (f->b[TL_OFF_FLAGS] & TL_F_SEC)) f->b[f->len - 9] ^= 0x01; /* last ciphertext octet */
    return true;
}
static bool hook_drop_all(frame_t *f) { (void)f; return false; }
static int seen_plain_secret;
static const uint8_t SECRET[] = "note-on-60";
static bool hook_scan(frame_t *f)
{
    if (contains(f->b, f->len, SECRET, sizeof SECRET - 1)) seen_plain_secret++;
    return true;
}

/* ---- Tests ---- */
static void test_handshake(void)
{
    printf("Handshake from both sides at once (crossing SEC Init)\n");
    setup();
    establish();
    tl_peer_info_t ia, ib;
    tl_peer_info(MAC_B, &ia);
    tlb_peer_info(MAC_A, &ib);
    CHECK(DA.established == 1 && DB.established == 1);
    CHECK(ia.sec_state == TL_SEC_ESTABLISHED && ib.sec_state == TL_SEC_ESTABLISHED);
    CHECK(ia.sec_session != 0 && ia.sec_session == ib.sec_session);
    tl_stats_t sa, sb;
    tl_get_stats(&sa);
    tlb_get_stats(&sb);
    printf("  session 0x%02X, A: init %u ok %u resp %u, B: init %u ok %u resp %u\n", ia.sec_session, sa.sec_hs_start,
           sa.sec_hs_ok, sa.sec_resp_ok, sb.sec_hs_start, sb.sec_hs_ok, sb.sec_resp_ok);
    /* The lower MAC (A) remains the initiator */
    CHECK(sa.sec_hs_ok == 1 && sb.sec_resp_ok == 1 && sb.sec_hs_ok == 0);
}

static void test_data(void)
{
    printf("Protected DATA and T-ACK in both directions; no plaintext on the air\n");
    setup();
    establish();
    hook = hook_scan;
    seen_plain_secret = 0;
    CHECK(tl_send(MAC_B, SECRET, sizeof SECRET - 1, &ACKD) == TL_OK);
    run(2000);
    CHECK(DB.recv == 1 && DB.len == sizeof SECRET - 1 && memcmp(DB.data, SECRET, DB.len) == 0);
    CHECK(DB.info.sec && DB.info.to_me);
    CHECK(DA.res_delivered == 1);
    CHECK(tlb_send(MAC_A, SECRET, sizeof SECRET - 1, &ACKD) == TL_OK);
    run(2000);
    CHECK(DA.recv == 1 && DA.info.sec && DB.res_delivered == 1);
    /* unacknowledged, with Timestamp */
    tl_send_opt_t ts = {false, 0, 0, 2, true};
    CHECK(tl_send(MAC_B, "x", 1, &ts) == TL_OK);
    run(500);
    CHECK(DB.recv == 2 && DB.info.has_ts && DB.info.sec);
    CHECK(seen_plain_secret == 0);
    tl_stats_t sa;
    tl_get_stats(&sa);
    CHECK(sa.res_no_ack == 0 && sa.sec_auth_fail == 0);
}

static void test_tamper(void)
{
    printf("A modified frame is discarded and not acknowledged\n");
    setup();
    establish();
    hook = hook_flip_a_data;
    tl_send_opt_t once = {true, 0, 0, 3, false};
    CHECK(tl_send(MAC_B, "abc", 3, &once) == TL_OK);
    run(3000);
    tl_stats_t sb;
    tlb_get_stats(&sb);
    CHECK(DB.recv == 0 && sb.sec_auth_fail == 1);
    CHECK(DA.res_delivered == 0 && DA.res_other == 1);
}

static void test_replay(void)
{
    printf("A recorded frame sent again is not delivered again\n");
    setup();
    establish();
    hook = hook_record_a;
    tl_send_opt_t plain = {false, 0, 0, 4, false};
    CHECK(tl_send(MAC_B, "one", 3, &plain) == TL_OK);
    run(500);
    hook = NULL;
    CHECK(DB.recv == 1 && nrec >= 1);
    frame_t r = rec[nrec - 1];
    /* immediately (duplicate) */
    tlb_input(MAC_A, r.dst, r.b, r.len, -40, T);
    CHECK(DB.recv == 1);
    /* after more than the duplicate window: replay, not a new exchange */
    for (int i = 0; i < 40; i++) tl_send(MAC_B, "n", 1, &plain);
    run(500);
    int before = DB.recv;
    tlb_input(MAC_A, r.dst, r.b, r.len, -40, T);
    CHECK(DB.recv == before);
    tl_stats_t sb;
    tlb_get_stats(&sb);
    CHECK(sb.sec_replay >= 1);
}

static void test_unprotected(void)
{
    printf("Unprotected frames from a peer that requires protection\n");
    setup();
    establish();
    /* forged unprotected DATA from A's address, individually addressed: discarded, no ACK */
    uint8_t f[32] = {TL_VERSION, TL_T_DATA, TL_F_AR, 0x4C, 0x4D, 0x00, 0x10, 0x55, 'h', 'i'};
    qn = 0;
    tlb_input(MAC_A, MAC_B, f, 10, -40, T);
    CHECK(DB.recv == 0 && qn == 0);
    /* group addressed DATA: delivered, marked as not protected */
    f[2] = 0;
    tlb_input(MAC_A, BC, f, 10, -40, T);
    CHECK(DB.recv == 1 && !DB.info.sec && !DB.info.to_me && DB.len == 2);
    /* group addressed Busy from A: ignored */
    uint8_t bz[11] = {TL_VERSION, TL_T_CTRL, 0, 0x4C, 0x4D, 0x01, 0x10, 0x55, TL_CTRL_BUSY, 0x64, 0x00};
    tlb_input(MAC_A, BC, bz, 11, -40, T);
    CHECK(DB.busy_ev == 0);
    tl_stats_t sb;
    tlb_get_stats(&sb);
    CHECK(sb.sec_unprot_drop == 2);
}

static void test_busy(void)
{
    printf("Busy reaches a peer that requires protection as a protected frame\n");
    setup();
    establish();
    CHECK(tl_announce_busy(50, 2) == TL_OK);
    run(500);
    CHECK(DB.busy_ev == 1); /* the protected copy, processed once; the group copy is discarded */
    CHECK(tl_announce_busy(0, 2) == TL_OK);
    run(500);
    CHECK(DB.busy_ev == 2);
}

static void test_wrong_key(void)
{
    printf("Different keys: the handshake fails and sends are refused\n");
    setup();
    tl_sec_opt_t oa = sec_opt(KEY);
    uint8_t k2[16];
    memcpy(k2, KEY, 16);
    k2[0] ^= 1;
    tl_sec_opt_t ob = sec_opt(k2);
    tl_peer_set_sec(MAC_B, &oa);
    tlb_peer_set_sec(MAC_A, &ob);
    run(100000);
    CHECK(DA.established == 0 && DB.established == 0);
    CHECK(DA.failed >= 1);
    CHECK(tl_send(MAC_B, "x", 1, &ACKD) == TL_ERR_NOSESSION);
    tl_stats_t sa;
    tl_get_stats(&sa);
    CHECK(sa.sec_resp_bad >= 1);
}

static void test_restart(void)
{
    printf("A restarts: the session is set up again and data flows\n");
    setup();
    establish();
    uint8_t sid0 = DB.last_sid;
    init_a(0x5555aaaau); /* A restarts with no session */
    tl_sec_opt_t o = sec_opt(KEY);
    tl_peer_set_sec(MAC_B, &o);
    run(30000);
    CHECK(DA.established == 1 && DB.established == 2 && DB.last_sid != sid0);
    CHECK(tl_send(MAC_B, "after", 5, &ACKD) == TL_OK);
    run(2000);
    CHECK(DB.recv == 1 && DA.res_delivered == 1);
    /* B's frames reach A too */
    CHECK(tlb_send(MAC_A, "back", 4, &ACKD) == TL_OK);
    run(2000);
    CHECK(DA.recv == 1 && DB.res_delivered == 1);
}

static void test_b_restart(void)
{
    printf("B restarts: A's protected frames trigger a new session\n");
    setup();
    establish();
    init_b(0x7777u);
    tl_sec_opt_t o = sec_opt(KEY);
    /* B adds A again but has not set protection yet: protected frames from A are discarded */
    CHECK(tl_send(MAC_B, "lost", 4, &(tl_send_opt_t){false, 0, 0, 0, false}) == TL_OK);
    run(500);
    CHECK(DB.recv == 0);
    tlb_peer_set_sec(MAC_A, &o);
    run(30000);
    CHECK(DB.established == 1);
    CHECK(tl_send(MAC_B, "ok", 2, &ACKD) == TL_OK);
    run(2000);
    CHECK(DB.recv == 1 && DB.info.sec);
}

static void test_rekey(void)
{
    printf("Rekey: a new session, frames of the previous session in flight are still accepted\n");
    setup();
    establish();
    uint8_t sid0 = DB.last_sid;
    /* B sends a frame that is held back, then A starts a new session */
    tl_send_opt_t plain = {false, 0, 0, 0, false};
    tlb_send(MAC_A, "old", 3, &plain);
    frame_t held = Q[qn - 1];
    qn = 0;
    CHECK(tl_sec_rekey(MAC_B) == TL_OK);
    run(5000);
    CHECK(DA.established == 2 && DB.established == 2 && DB.last_sid != sid0);
    tl_input(MAC_B, held.dst, held.b, held.len, -40, T); /* B's old-session frame arrives late */
    CHECK(DA.recv == 1 && DA.len == 3 && memcmp(DA.data, "old", 3) == 0);
    CHECK(tl_send(MAC_B, "new", 3, &ACKD) == TL_OK);
    run(2000);
    CHECK(DB.recv == 1 && DA.res_delivered == 1);
    CHECK(tlb_send(MAC_A, "new", 3, &ACKD) == TL_OK);
    run(2000);
    CHECK(DA.recv == 2 && DB.res_delivered == 1);
}

static void test_prev_hold(void)
{
    printf("Rekey: retransmissions of the previous session arrive after new frames in both directions (PREV_HOLD)\n");
    setup();
    establish();
    tl_send_opt_t plain = {false, 0, 0, 0, false};
    tl_send(MAC_B, "fromA", 5, &plain); /* A (initiator) to B: held back */
    frame_t ha = Q[qn - 1];
    tlb_send(MAC_A, "fromB", 5, &plain); /* B (responder) to A: held back */
    frame_t hb = Q[qn - 1];
    qn = 0;
    CHECK(tl_sec_rekey(MAC_B) == TL_OK);
    run(5000);
    CHECK(DA.established == 2 && DB.established == 2);
    /* new-session frames in both directions */
    CHECK(tl_send(MAC_B, "n1", 2, &ACKD) == TL_OK);
    CHECK(tlb_send(MAC_A, "n2", 2, &ACKD) == TL_OK);
    run(3000);
    CHECK(DA.recv == 1 && DB.recv == 1);
    tl_stats_t sa0, sb0;
    tl_get_stats(&sa0);
    tlb_get_stats(&sb0);
    /* the held frames (as retransmissions with RT would be) still arrive */
    hb.b[TL_OFF_FLAGS] |= TL_F_RT;
    tl_input(MAC_B, hb.dst, hb.b, hb.len, -40, T);
    tlb_input(MAC_A, ha.dst, ha.b, ha.len, -40, T);
    CHECK(DA.recv == 2 && DA.len == 5 && memcmp(DA.data, "fromB", 5) == 0);
    CHECK(DB.recv == 2 && DB.len == 5 && memcmp(DB.data, "fromA", 5) == 0);
    /* a second copy is a duplicate */
    tl_input(MAC_B, hb.dst, hb.b, hb.len, -40, T);
    CHECK(DA.recv == 2);
    tl_stats_t sa, sb;
    tl_get_stats(&sa);
    tlb_get_stats(&sb);
    CHECK(sa.sec_no_session == sa0.sec_no_session && sb.sec_no_session == sb0.sec_no_session);
    CHECK(sa.sec_hs_start == sa0.sec_hs_start && sb.sec_hs_start == sb0.sec_hs_start); /* no extra handshake */
    /* after PREV_HOLD the previous session is gone */
    run(1100000);
    tlb_send(MAC_A, "x", 1, &plain);
    qn = 0;
    tl_input(MAC_B, hb.dst, hb.b, hb.len, -40, T);
    tl_get_stats(&sa);
    CHECK(DA.recv == 2 && sa.sec_no_session == sa0.sec_no_session + 1);
}

static void test_forged_init(void)
{
    printf("A replayed SEC Init does not disturb the current session\n");
    setup();
    hook = hook_record_a;
    establish();
    hook = NULL;
    frame_t init;
    bool found = false;
    for (int i = 0; i < nrec; i++)
        if (rec[i].b[TL_OFF_TYPE] == TL_T_CTRL && !(rec[i].b[TL_OFF_FLAGS] & TL_F_SEC) && rec[i].b[TL_HDR_LEN + 1] == TL_CTRL_SEC_INIT) {
            init = rec[i];
            found = true;
        }
    CHECK(found);
    if (!found) return;
    tlb_input(MAC_A, init.dst, init.b, init.len, -40, T); /* replay: B answers with a new pending session */
    qn = 0;                                              /* the SEC Resp is lost */
    CHECK(tl_send(MAC_B, "still", 5, &ACKD) == TL_OK);
    run(2000);
    CHECK(DB.recv == 1 && DA.res_delivered == 1);
    CHECK(tlb_send(MAC_A, "still", 5, &ACKD) == TL_OK);
    run(2000);
    CHECK(DA.recv == 1 && DB.res_delivered == 1);
}

static void test_ha_and_pre(void)
{
    printf("Precomputed initializations (tl_sec_idle)\n");
    setup();
    establish();
    for (int i = 0; i < 20; i++) {
        tl_sec_idle();
        tlb_sec_idle();
        CHECK(tl_send(MAC_B, "pp", 2, &ACKD) == TL_OK);
        run(1000);
    }
    tl_stats_t sa, sb;
    tl_get_stats(&sa);
    tlb_get_stats(&sb);
    printf("  A precomputed: hit %u miss %u; B: hit %u miss %u\n", sa.sec_pre_hit, sa.sec_pre_miss, sb.sec_pre_hit,
           sb.sec_pre_miss);
    CHECK(DB.recv == 20 && DA.res_delivered == 20);
    CHECK(sa.sec_pre_hit >= 20 && sb.sec_pre_hit >= 20);
}

static void test_off(void)
{
    printf("Protection off again: unprotected exchange works\n");
    setup();
    establish();
    tl_peer_set_sec(MAC_B, NULL);
    tlb_peer_set_sec(MAC_A, NULL);
    hook = NULL;
    CHECK(tl_send(MAC_B, "plain", 5, &ACKD) == TL_OK);
    run(2000);
    CHECK(DB.recv == 1 && !DB.info.sec && DA.res_delivered == 1);
}

static void test_lost_handshake(void)
{
    printf("Handshake messages lost: SEC_FAILED after HS_TRIES, then recovery on request\n");
    setup();
    hook = hook_drop_all;
    tl_sec_opt_t o = sec_opt(KEY);
    tl_peer_set_sec(MAC_B, &o);
    tlb_peer_set_sec(MAC_A, &o);
    run(60000);
    CHECK(DA.failed == 1);
    hook = NULL;
    CHECK(tl_sec_rekey(MAC_B) == TL_OK);
    run(5000);
    CHECK(DA.established == 1 && DB.established == 1);
}

static void test_hw_ack(void)
{
    printf("Link-assisted mode: the deferred, aggregated T-ACK is protected\n");
    setup();
    establish();
    tl_set_hw_ack(true);
    for (int i = 0; i < 3; i++) CHECK(tl_send(MAC_B, "h", 1, &ACKD) == TL_OK);
    run(5000);
    tl_stats_t sb;
    tlb_get_stats(&sb);
    CHECK(DB.recv == 3 && DA.res_delivered == 3 && sb.ack_agg_tx == 1 && sb.ack_agg_seqs == 3);
}

static int ex_seen;
static bool hook_example(frame_t *f)
{
    static const uint8_t data[] = {0x01, 0x01, 0x51, 0x4C, 0x4D, 0x34, 0x12, 0x01, 0x01, 0x00,
                                   0x5D, 0xCB, 0xD1, 0xFB, 0xD5, 0xCA, 0xD6, 0x3B, 0xD0, 0x9D, 0x54, 0xC3};
    static const uint8_t ack[] = {0x01, 0x02, 0x10, 0x4C, 0x4D, 0x00, 0x00, 0x01, 0x00, 0x00,
                                  0x06, 0xFD, 0x5F, 0x1C, 0x97, 0x06, 0xF6, 0x90, 0x52, 0x57};
    if (f->from == 0 && f->len == sizeof data && memcmp(f->b, data, sizeof data) == 0) ex_seen |= 1;
    if (f->from == 1 && f->len == sizeof ack && memcmp(f->b, ack, sizeof ack) == 0) ex_seen |= 2;
    return true;
}

static void test_spec_example(void)
{
    printf("The core produces the protected example frames of the specification (Appendix A)\n");
    setup();
    tl_sec_opt_t o = sec_opt(KEY);
    tl_peer_set_sec(MAC_B, &o);
    tlb_peer_set_sec(MAC_A, &o);
    qn = 0; /* drop the SEC Init frames */
    uint8_t k0[16], k1[16];
    for (int i = 0; i < 16; i++) { k0[i] = (uint8_t)i; k1[i] = (uint8_t)(0x10 + i); }
    tl_test_sec_force(MAC_B, 0x01, k0, k1, 0x00011234u, 0x5A);
    tlb_test_sec_force(MAC_A, 0x01, k1, k0, 0x00020000u, 0x33);
    tl_set_hw_ack(true);
    ex_seen = 0;
    hook = hook_example;
    static const uint8_t d[] = {0x90, 0x3C, 0x64};
    CHECK(tl_send(MAC_B, d, 3, &ACKD) == TL_OK);
    run(5000);
    CHECK(ex_seen == 3);
    CHECK(DB.recv == 1 && DB.len == 3 && memcmp(DB.data, d, 3) == 0 && DA.res_delivered == 1);
}

static void test_counter_limit(void)
{
    printf("A session is replaced before the counter has advanced by 2^31 (spec 10.4)\n");
    setup();
    establish();
    int ea = DA.established, eb = DB.established;
    /* below the threshold: no new session, although the counter jumped (sends to other destinations) */
    tl_test_ctr_add(0x6FFFFF00u);
    CHECK(tl_send(MAC_B, "a", 1, &ACKD) == TL_OK);
    run(20000);
    CHECK(DB.recv == 1 && DA.res_delivered == 1 && DA.established == ea);
    /* above it: the send still goes out, and a new session is set up */
    tl_test_ctr_add(0x200u);
    CHECK(tl_send(MAC_B, "b", 1, &ACKD) == TL_OK);
    run(20000);
    CHECK(DB.recv == 2 && DA.res_delivered == 2 && DA.established == ea + 1 && DB.established == eb + 1);
    CHECK(tl_send(MAC_B, "c", 1, &ACKD) == TL_OK);
    run(20000);
    CHECK(DB.recv == 3 && DA.res_delivered == 3 && DA.established == ea + 1);
    /* at the limit: the session is not used for sending any more */
    tl_test_ctr_add(0x7FFFFF00u);
    CHECK(tl_send(MAC_B, "d", 1, &ACKD) == TL_ERR_NOSESSION);
    run(20000);
    CHECK(DA.established == ea + 2);
    CHECK(tl_send(MAC_B, "e", 1, &ACKD) == TL_OK);
    run(20000);
    CHECK(DB.recv == 4 && DA.res_delivered == 4);
}

int main(void)
{
    test_spec_example();
    test_hw_ack();
    test_handshake();
    test_data();
    test_tamper();
    test_replay();
    test_unprotected();
    test_busy();
    test_wrong_key();
    test_restart();
    test_b_restart();
    test_rekey();
    test_prev_hold();
    test_forged_init();
    test_ha_and_pre();
    test_off();
    test_lost_handshake();
    test_counter_limit();
    printf("%s: %d/%d checks passed\n", fails ? "FAIL" : "OK", checks - fails, checks);
    return fails ? 1 : 0;
}
