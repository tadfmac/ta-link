/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * tl-linux: tool using the Linux HAL (check dongles, set up interfaces, measure round trips with an ESP32,
 * show received frames).
 *
 *   tl-linux info    <if>                       Show the driver name and its table row
 *   tl-linux table                              Show the dongle table
 *   tl-linux setup   <if> <ch>                  Put in monitor mode and set the channel (removes it from NetworkManager)
 *   tl-linux restore <if>                       Return to managed mode and to NetworkManager
 *   tl-linux ping    <if> <ch> <net> <dst-mac> [count] [interval-ms] [options]
 *        Send DATA that requests an ACK (1 byte, 0x00) and measure the time to the result (until DELIVERED)
 *   tl-linux listen  <if> <ch> <net> [seconds] [options]
 *        Show received DATA (the core sends the ACK)
 *   tl-linux echo    <if> <ch> <net> [seconds] [options]
 *        For received DATA starting with 'P', send back the same payload with 'E', requesting an ACK
 *        (answers pings from tl_peer on the ESP32)
 *   Options: --rate N (units of 500 kbps)  --rt PRIO (SCHED_FIFO)  --retries N  --tack US  --setup (set up the interface first)
 *            --quiet (do not print each ping)
 *            --echo (ping payload is 'P' + number; also measure the round trip to the peer's 'E' reply. Peer is tl_peer)
 *            --hw-retries N (link-layer retries of individually addressed frames: 0 = driver default, -1 = no 802.11 ACK
 *                            requested, 1-15 = radiotap DATA_RETRIES)
 *            --peer MAC (listen/echo: add this peer; needed for --sec)
 *            --sec KEY (32 hex digits: require SEC with this long-term key for the peer; spec section 10)
 *            --sec-tag 16 (suite 0x02 with a 16-octet tag; default suite 0x01, 8 octets)  --sec-keyid N (default 1)
 *
 * Run as root (for AF_PACKET, iw and SCHED_FIFO).
 */
#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "ta_link.h"
#include "ta_link_linux.h"

static int parse_mac(const char *s, uint8_t m[6])
{
    unsigned v[6];
    if (sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return -1;
    for (int i = 0; i < 6; i++) m[i] = (uint8_t)v[i];
    return 0;
}

static void usage(void)
{
    fprintf(stderr,
            "tl-linux " TL_LIB_VERSION " (spec " TL_SPEC_VERSION ", wire version %d)\n"
            "usage:\n"
            "  tl-linux info <if>\n  tl-linux table\n  tl-linux setup <if> <ch>\n  tl-linux restore <if>\n"
            "  tl-linux ping <if> <ch> <net-hex> <dst-mac> [count] [interval-ms] [--rate N] [--rt P] [--retries N] [--tack US] [--setup] [--quiet]\n"
            "  tl-linux listen <if> <ch> <net-hex> [seconds] [--rate N] [--rt P] [--setup]\n"
            "  tl-linux echo <if> <ch> <net-hex> [seconds] [--rate N] [--rt P] [--setup]\n"
            "  common: [--hw-retries N] [--peer MAC] [--sec KEY32HEX] [--sec-tag 8|16] [--sec-keyid N]\n", TL_VERSION);
}

static const char *state_name(tl_linux_dongle_state_t s)
{
    return s == TL_DONGLE_TESTED ? "tested" : s == TL_DONGLE_NG ? "unusable" : "untested";
}

static void print_dongle(const tl_linux_dongle_t *d)
{
    printf("  %-11s %s\n    monitor: %s, sends Ack: %s, state: %s\n    %s\n", d->driver, d->chips,
           d->mon == TL_MON_ACTIVE ? "active" : d->mon == TL_MON_IBSS ? "IBSS + monitor IF" : d->mon == TL_MON_AP ? "AP + monitor IF" : "plain", d->ack_rx > 0 ? "yes" : d->ack_rx == 0 ? "no" : "unknown",
           state_name(d->state), d->note ? d->note : "");
}

/* ---- ping ---- */
static pthread_mutex_t g_m = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_c = PTHREAD_COND_INITIALIZER;
static volatile uint32_t g_tag;
static volatile int g_res = -1;
static volatile uint32_t g_us, g_tries;
static volatile sig_atomic_t g_stop;
static bool g_echo_mode, g_quiet_rx;
static uint64_t *g_tsend;
static uint32_t *g_echo_us;
static long g_count;
static uint32_t g_echo_n, g_rx_p, g_replied;
static volatile int g_sec_up, g_sec_fail;
static uint32_t g_rx_sec, g_rx_plain;

static void on_result(uint32_t tag, tl_result_t r, const tl_tx_info_t *info, void *user)
{
    (void)user;
    pthread_mutex_lock(&g_m);
    if (tag == g_tag) {
        g_res = (int)r;
        g_us = (uint32_t)(info->t_result_us - info->t_first_us);
        g_tries = info->tries;
        pthread_cond_signal(&g_c);
    }
    pthread_mutex_unlock(&g_m);
}

static void on_recv(const uint8_t src[6], const uint8_t *d, size_t n, const tl_rx_info_t *info, void *user)
{
    (void)user;
    if (n >= 5 && d[0] == 'E' && g_tsend) { /* Reply to ping --echo */
        uint32_t seq;
        memcpy(&seq, d + 1, 4);
        if (seq >= 1 && (long)seq <= g_count && g_tsend[seq - 1]) {
            g_echo_us[seq - 1] = (uint32_t)(tl_now() - g_tsend[seq - 1]);
            g_echo_n++;
        }
        return;
    }
    if (info->sec) g_rx_sec++;
    else g_rx_plain++;
    if (g_echo_mode && n >= 1 && d[0] == 'P') {
        uint8_t b[64];
        size_t m = n < sizeof(b) ? n : sizeof(b);
        memcpy(b, d, m);
        b[0] = 'E';
        tl_send_opt_t so = {.ack = true, .retries = 3};
        g_rx_p++;
        if (tl_send(src, b, m, &so) == TL_OK) g_replied++;
        return;
    }
    if (g_quiet_rx) return;
    printf("rx %02x:%02x:%02x:%02x:%02x:%02x len=%zu rssi=%d seq=%u %s:", src[0], src[1], src[2], src[3], src[4], src[5], n,
           info->rssi, info->seq, info->to_me ? "unicast" : "bcast");
    for (size_t i = 0; i < n && i < 16; i++) printf(" %02x", d[i]);
    printf("\n");
    fflush(stdout);
}

static void on_event(tl_event_t ev, const void *arg, void *user)
{
    (void)user;
    if (ev == TL_EV_SEC_ESTABLISHED || ev == TL_EV_SEC_FAILED) {
        const tl_sec_ev_t *a = (const tl_sec_ev_t *)arg;
        if (ev == TL_EV_SEC_ESTABLISHED) g_sec_up++;
        else g_sec_fail++;
        printf("event %s %02x:%02x:%02x:%02x:%02x:%02x session=0x%02x %s\n", ev == TL_EV_SEC_ESTABLISHED ? "SEC_ESTABLISHED" : "SEC_FAILED",
               a->mac[0], a->mac[1], a->mac[2], a->mac[3], a->mac[4], a->mac[5], a->session_id, a->initiator ? "initiator" : "responder");
        fflush(stdout);
        return;
    }
    if ((ev == TL_EV_PEER_RESTARTED || ev == TL_EV_PEER_UNRESPONSIVE || ev == TL_EV_PEER_RESPONSIVE) && arg) {
        const uint8_t *m = ((const tl_peer_ev_t *)arg)->mac;
        printf("event %d %02x:%02x:%02x:%02x:%02x:%02x\n", (int)ev, m[0], m[1], m[2], m[3], m[4], m[5]);
        return;
    }
    printf("event %d\n", (int)ev);
}

static int parse_key(const char *s, uint8_t k[16])
{
    if (strlen(s) != 32) return -1;
    for (int i = 0; i < 16; i++) {
        unsigned v;
        if (sscanf(s + 2 * i, "%2x", &v) != 1) return -1;
        k[i] = (uint8_t)v;
    }
    return 0;
}

/* Waits up to ms milliseconds, calling tl_sec_idle() so that the next protected frames find a precomputed
 * initialization (spec 10.7). */
static void idle_wait(long ms)
{
    struct timespec t0, t;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (;;) {
        clock_gettime(CLOCK_MONOTONIC, &t);
        long el = (t.tv_sec - t0.tv_sec) * 1000L + (t.tv_nsec - t0.tv_nsec) / 1000000L;
        if (el >= ms || g_stop) break;
        if (tl_sec_idle() == 0) usleep(200);
    }
}

static int cmp_u32(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return x < y ? -1 : x > y;
}

static void on_sig(int s)
{
    (void)s;
    g_stop = 1;
}

static void print_stats(void)
{
    tl_stats_t s;
    tl_get_stats(&s);
    tl_linux_stats_t h;
    tl_linux_get_stats(&h);
    printf("core: tx_data=%u tx_ack=%u retry=%u rx_data=%u rx_ack=%u dup=%u drop_hdr=%u drop_net=%u drop_ver=%u ack_nomatch=%u\n",
           s.tx_data, s.tx_ack, s.tx_retry, s.rx_data, s.rx_ack, s.rx_dup, s.rx_drop_hdr, s.rx_drop_net, s.rx_drop_ver,
           s.rx_ack_nomatch);
    printf("hal : rx_frames=%u rx_tl=%u not_me=%u own=%u bad=%u tx_ok=%u tx_err=%u(errno %d) timer=%u\n", h.rx_frames, h.rx_tl,
           h.rx_not_me, h.rx_own, h.rx_bad, h.tx_ok, h.tx_err, h.tx_last_errno, h.timer_fires);
    if (s.sec_tx || s.sec_rx || s.sec_hs_start || s.sec_resp_ok)
        printf("sec : tx=%u rx=%u auth_fail=%u replay=%u unprot_drop=%u no_session=%u hs=%u/%u/%u resp=%u pre=%u/%u"
               " rx_data sec/plain=%u/%u\n",
               s.sec_tx, s.sec_rx, s.sec_auth_fail, s.sec_replay, s.sec_unprot_drop, s.sec_no_session, s.sec_hs_start,
               s.sec_hs_ok, s.sec_hs_fail, s.sec_resp_ok, s.sec_pre_hit, s.sec_pre_miss, g_rx_sec, g_rx_plain);
}

int main(int argc, char **argv)
{
    if (argc < 2) { usage(); return 2; }
    const char *cmd = argv[1];
    if (strcmp(cmd, "table") == 0) {
        for (const tl_linux_dongle_t *d = tl_linux_dongle_table(); d->driver; d++) print_dongle(d);
        return 0;
    }
    if (argc < 3) { usage(); return 2; }
    const char *ifn = argv[2];
    char drv[64] = "?";
    if (strcmp(cmd, "info") == 0) {
        int e = tl_linux_if_driver(ifn, drv, sizeof(drv));
        if (e) { fprintf(stderr, "cannot read the driver of %s (%s)\n", ifn, strerror(-e)); return 1; }
        printf("%s: driver %s\n", ifn, drv);
        print_dongle(tl_linux_dongle_find(drv));
        return 0;
    }
    if (strcmp(cmd, "restore") == 0) return tl_linux_if_restore(ifn) == 0 ? 0 : 1;
    if (argc < 4) { usage(); return 2; }
    int ch = atoi(argv[3]);
    if (strcmp(cmd, "setup") == 0) {
        tl_linux_if_driver(ifn, drv, sizeof(drv));
        return tl_linux_if_setup(ifn, (uint8_t)ch, tl_linux_dongle_find(drv)) == 0 ? 0 : 1;
    }
    bool is_ping = strcmp(cmd, "ping") == 0, is_listen = strcmp(cmd, "listen") == 0 || strcmp(cmd, "echo") == 0;
    g_echo_mode = strcmp(cmd, "echo") == 0;
    if (!is_ping && !is_listen) { usage(); return 2; }
    if (argc < (is_ping ? 6 : 5)) { usage(); return 2; }
    uint16_t net = (uint16_t)strtoul(argv[4], NULL, 16);
    uint8_t dst[6] = {0};
    int ai = 5;
    if (is_ping) {
        if (parse_mac(argv[5], dst) != 0) { fprintf(stderr, "malformed MAC: %s\n", argv[5]); return 2; }
        ai = 6;
    }
    long n1 = -1, n2 = -1;
    tl_linux_opt_t o = {.ifname = ifn, .channel = (uint8_t)ch};
    tl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.net_id = net;
    int retries = 3;
    bool quiet = false, echo = false, has_peer = is_ping;
    tl_sec_opt_t so_sec;
    memset(&so_sec, 0, sizeof(so_sec));
    so_sec.suite = TL_SEC_SUITE_ASCON_T64;
    so_sec.key_id = 1;
    for (; ai < argc; ai++) {
        const char *a = argv[ai];
        if (strcmp(a, "--rate") == 0 && ai + 1 < argc) o.tx_rate_500k = (uint8_t)atoi(argv[++ai]);
        else if (strcmp(a, "--rt") == 0 && ai + 1 < argc) o.rt_prio = atoi(argv[++ai]);
        else if (strcmp(a, "--retries") == 0 && ai + 1 < argc) retries = atoi(argv[++ai]);
        else if (strcmp(a, "--tack") == 0 && ai + 1 < argc) cfg.tack_us = (uint32_t)atol(argv[++ai]);
        else if (strcmp(a, "--setup") == 0) o.setup_if = true;
        else if (strcmp(a, "--quiet") == 0) quiet = true;
        else if (strcmp(a, "--echo") == 0) echo = true;
        else if (strcmp(a, "--hw-retries") == 0 && ai + 1 < argc) o.hw_retries = atoi(argv[++ai]);
        else if (strcmp(a, "--peer") == 0 && ai + 1 < argc) {
            if (parse_mac(argv[++ai], dst) != 0) { fprintf(stderr, "malformed MAC: %s\n", argv[ai]); return 2; }
            has_peer = true;
        } else if (strcmp(a, "--sec") == 0 && ai + 1 < argc) {
            if (parse_key(argv[++ai], so_sec.key) != 0) { fprintf(stderr, "--sec needs 32 hex digits\n"); return 2; }
            so_sec.required = true;
        } else if (strcmp(a, "--sec-tag") == 0 && ai + 1 < argc)
            so_sec.suite = atoi(argv[++ai]) == 16 ? TL_SEC_SUITE_ASCON_T128 : TL_SEC_SUITE_ASCON_T64;
        else if (strcmp(a, "--sec-keyid") == 0 && ai + 1 < argc) so_sec.key_id = (uint8_t)atoi(argv[++ai]);
        else if (n1 < 0) n1 = atol(a);
        else if (n2 < 0) n2 = atol(a);
        else { usage(); return 2; }
    }
    cfg.cb.on_result = on_result;
    cfg.cb.on_recv = on_recv;
    cfg.cb.on_event = on_event;
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    if (so_sec.required && !has_peer) { fprintf(stderr, "--sec needs a peer (ping destination or --peer)\n"); return 2; }
    int e = tl_linux_init(&o, &cfg);
    if (e) { fprintf(stderr, "init failed (%s)\n", strerror(-e)); return 1; }
    if (has_peer) tl_peer_add(dst);
    if (so_sec.required) {
        tl_err_t se = tl_peer_set_sec(dst, &so_sec);
        if (se != TL_OK) { fprintf(stderr, "tl_peer_set_sec failed %d\n", (int)se); tl_linux_deinit(); return 1; }
        if (is_ping) { /* wait for the session (the peer may also start it) */
            for (int i = 0; i < 300 && !g_sec_up && !g_stop; i++) idle_wait(10);
            if (!g_sec_up) printf("no SEC session yet (sends are refused until one is set up)\n");
        }
    }

    if (is_listen) {
        long sec = n1 > 0 ? n1 : 10;
        idle_wait(sec * 1000);
        if (g_echo_mode) printf("echo: received P=%u replied=%u\n", g_rx_p, g_replied);
        print_stats();
        tl_linux_deinit();
        return 0;
    }

    long count = n1 > 0 ? n1 : 20;
    long ivl_ms = n2 >= 0 ? n2 : 100;
    uint32_t *us = calloc((size_t)count, sizeof(uint32_t));
    g_count = count;
    if (echo) {
        g_tsend = calloc((size_t)count, sizeof(uint64_t));
        g_echo_us = calloc((size_t)count, sizeof(uint32_t));
    }
    long ok = 0, noack = 0, other = 0, first = 0;
    for (long i = 0; i < count && !g_stop; i++) {
        uint8_t b[9] = {0x00}; /* Default is 1 byte 0x00 (the mimuz-link upper layer discards it). With --echo, 'P' + number */
        size_t blen = 1;
        if (echo) {
            uint32_t seq = (uint32_t)(i + 1);
            b[0] = 'P';
            memcpy(b + 1, &seq, 4);
            blen = sizeof(b);
            g_tsend[i] = tl_now();
        }
        tl_send_opt_t so = {.ack = true, .retries = (uint8_t)retries, .tag = (uint32_t)(i + 1)};
        pthread_mutex_lock(&g_m);
        g_tag = (uint32_t)(i + 1);
        g_res = -1;
        pthread_mutex_unlock(&g_m);
        tl_err_t te = tl_send(dst, b, blen, &so);
        if (te != TL_OK) {
            printf("%ld: tl_send failed %d\n", i, (int)te);
            other++;
        } else {
            pthread_mutex_lock(&g_m);
            struct timespec dl;
            clock_gettime(CLOCK_REALTIME, &dl);
            dl.tv_nsec += 200 * 1000000L;
            if (dl.tv_nsec >= 1000000000L) { dl.tv_sec++; dl.tv_nsec -= 1000000000L; }
            while (g_res < 0)
                if (pthread_cond_timedwait(&g_c, &g_m, &dl) == ETIMEDOUT) break;
            int r = g_res;
            uint32_t t = g_us, tries = g_tries;
            pthread_mutex_unlock(&g_m);
            if (r == TL_R_DELIVERED) {
                us[ok++] = t;
                if (tries <= 1) first++;
            } else if (r == TL_R_NO_ACK) noack++;
            else other++;
            if (!quiet) printf("%ld: result=%d %.3f ms tries=%u\n", i, r, t / 1000.0, tries);
        }
        if (ivl_ms > 0) idle_wait(ivl_ms);
    }
    qsort(us, (size_t)ok, sizeof(uint32_t), cmp_u32);
    printf("ping: sent=%ld delivered=%ld (first try %ld) no_ack=%ld other=%ld\n", count, ok, first, noack, other);
    if (ok) {
#define P(q) (us[(size_t)((ok - 1) * (q))] / 1000.0)
        printf("send to DELIVERED (ms): min %.3f p50 %.3f p95 %.3f p99 %.3f max %.3f\n", us[0] / 1000.0, P(0.5), P(0.95),
               P(0.99), us[ok - 1] / 1000.0);
    }
    if (echo) {
        usleep(300000);
        uint32_t *ev = calloc((size_t)count, sizeof(uint32_t));
        long ne = 0;
        for (long i = 0; i < count; i++)
            if (g_echo_us[i]) ev[ne++] = g_echo_us[i];
        qsort(ev, (size_t)ne, sizeof(uint32_t), cmp_u32);
        printf("echo: replies %ld/%ld\n", ne, count);
        if (ne)
            printf("send to peer reply (ms): min %.3f p50 %.3f p95 %.3f p99 %.3f max %.3f\n", ev[0] / 1000.0,
                   ev[(size_t)((ne - 1) * 0.5)] / 1000.0, ev[(size_t)((ne - 1) * 0.95)] / 1000.0, ev[(size_t)((ne - 1) * 0.99)] / 1000.0,
                   ev[ne - 1] / 1000.0);
        free(ev);
    }
    print_stats();
    free(us);
    tl_linux_deinit();
    return 0;
}
