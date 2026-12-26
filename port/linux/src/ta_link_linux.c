/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link Linux HAL (mac80211 monitor mode + radiotap injection). See ta_link_linux.h for a description.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <linux/filter.h>
#include <linux/if_ether.h>
#include <linux/if_packet.h>
#include <net/if.h>
#include <pthread.h>
#include <sched.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/timerfd.h>
#include <time.h>
#include <unistd.h>

#include "ta_link_hal.h"
#include "ta_link_linux.h"

#define MACHDR 24
#define ACT 5                /* category (1) + OI (3) + Protocol Number (1) */
#define PRE (MACHDR + ACT)   /* everything before the ta-link header */
#define MAX_BODY 1400
#define RT_MAX 13            /* Maximum radiotap length on transmit */

/* Category, OI, and Protocol Number (spec 4.4). The OI is provisional */
static const uint8_t TL_ACT[ACT] = {127, TL_OI_0, TL_OI_1, TL_OI_2, TL_PROTOCOL};
#define ACT_ID32 ((127u << 24) | ((uint32_t)TL_OI_0 << 16) | ((uint32_t)TL_OI_1 << 8) | (uint32_t)TL_OI_2)
static const uint8_t BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

static struct {
    int fd;          /* AF_PACKET */
    int tfd;         /* timerfd */
    int efd;         /* Stop notification */
    int ifindex;
    char ifname[IFNAMSIZ];
    uint8_t mac[6];
    uint8_t ch;
    uint8_t rate;    /* In units of 500 kbps. 0 = leave it to the driver */
    uint16_t sc;     /* 802.11 Sequence Control number (assigned by us) */
    pthread_mutex_t mtx;   /* Core lock (recursive) */
    pthread_mutex_t txmtx; /* TX buffer and sequence number */
    pthread_t th;
    bool running;
    int rt_prio;
    int hw_retries;
    const tl_linux_dongle_t *dongle;
    void (*log)(const char *msg);
    tl_linux_stats_t st;
} L = {.fd = -1, .tfd = -1, .efd = -1};

static void logf_(const char *fmt, ...)
{
    char b[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    if (L.log) L.log(b);
    else fprintf(stderr, "ta-link: %s\n", b);
}

/* ---- HAL functions ---- */
static uint64_t h_now(void *ctx)
{
    (void)ctx;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static int h_tx(void *ctx, const uint8_t dst[6], const uint8_t *body, size_t len)
{
    (void)ctx;
    if (len > MAX_BODY || L.fd < 0) return -1;
    uint8_t f[RT_MAX + PRE + MAX_BODY];
    bool bcast = memcmp(dst, BCAST, 6) == 0;
    /* radiotap: RATE (bit 2, optional), TX_FLAGS (bit 15), DATA_RETRIES (bit 17, optional). TX_FLAGS: we assign the
     * sequence number ourselves (NOSEQNO), and group-addressed frames (and individually addressed frames when
     * hw_retries = -1) do not request an Ack (NOACK) */
    uint16_t txf = 0x0010 | (bcast || L.hw_retries < 0 ? 0x0008 : 0);
    bool retr = !bcast && L.hw_retries > 0;
    uint32_t present = (1u << 15) | (L.rate ? 1u << 2 : 0) | (retr ? 1u << 17 : 0);
    size_t rl = 8;
    if (L.rate) { f[rl++] = L.rate; f[rl++] = 0; }   /* RATE (u8) and padding to align TX_FLAGS on a 2-byte boundary */
    f[rl++] = (uint8_t)txf; f[rl++] = (uint8_t)(txf >> 8);
    if (retr) f[rl++] = (uint8_t)L.hw_retries;       /* DATA_RETRIES (u8) */
    f[0] = 0; f[1] = 0; f[2] = (uint8_t)rl; f[3] = 0;
    memcpy(f + 4, &present, 4);
    uint8_t *m = f + rl;
    m[0] = 0xD0; m[1] = 0x00; /* Management, Action */
    m[2] = 0; m[3] = 0;       /* Duration is filled in by the lower layer */
    memcpy(m + 4, dst, 6);
    memcpy(m + 10, L.mac, 6);
    memcpy(m + 16, bcast ? BCAST : L.mac, 6); /* Spec 4.3: Address 3 is our own address if individually addressed, broadcast if group addressed */
    memcpy(m + MACHDR, TL_ACT, ACT);
    memcpy(m + PRE, body, len);
    pthread_mutex_lock(&L.txmtx);
    L.sc = (uint16_t)(L.sc + 1u);
    uint16_t sc = (uint16_t)((L.sc & 0x0FFF) << 4);
    m[22] = (uint8_t)sc; m[23] = (uint8_t)(sc >> 8);
    ssize_t r = send(L.fd, f, rl + PRE + len, MSG_DONTWAIT);
    if (r < 0) {
        L.st.tx_err++;
        L.st.tx_last_errno = errno;
    } else L.st.tx_ok++;
    pthread_mutex_unlock(&L.txmtx);
    return r < 0 ? -1 : 0;
}

static void h_timer_set(void *ctx, uint64_t at_us)
{
    (void)ctx;
    struct itimerspec its;
    memset(&its, 0, sizeof(its));
    if (at_us) {
        its.it_value.tv_sec = (time_t)(at_us / 1000000u);
        its.it_value.tv_nsec = (long)(at_us % 1000000u) * 1000;
        /* 0 would disarm the timer, so use 1 ns even for a time in the past */
        if (its.it_value.tv_sec == 0 && its.it_value.tv_nsec == 0) its.it_value.tv_nsec = 1;
    }
    timerfd_settime(L.tfd, TFD_TIMER_ABSTIME, &its, NULL);
}

static void h_lock(void *ctx)
{
    (void)ctx;
    pthread_mutex_lock(&L.mtx);
}

static void h_unlock(void *ctx)
{
    (void)ctx;
    pthread_mutex_unlock(&L.mtx);
}

static int h_set_channel(void *ctx, uint8_t ch)
{
    (void)ctx;
    if (ch < 1 || ch > 14) return -1;
    if (tl_linux_if_set_channel(L.ifname, ch) != 0) {
        L.st.ch_set_err++;
        return -1;
    }
    L.ch = ch;
    return 0;
}

static uint8_t h_get_channel(void *ctx)
{
    (void)ctx;
    return L.ch;
}

static void h_get_mac(void *ctx, uint8_t mac[6])
{
    (void)ctx;
    memcpy(mac, L.mac, 6);
}

static uint32_t h_rand32(void *ctx)
{
    (void)ctx;
    /* Retry until the kernel returns random octets (getrandom only blocks before the entropy pool is initialized,
     * and it can be interrupted by signals). */
    uint32_t r = 0;
    while (getrandom(&r, sizeof(r), 0) != sizeof(r)) {
    }
    return r;
}

static const tl_hal_t HAL = {
    NULL, h_tx, h_now, h_timer_set, h_lock, h_unlock, h_set_channel, h_get_channel, h_get_mac, MAX_BODY, h_rand32,
};

/* ---- Receive ---- */
/* Read FLAGS (bit 1) and signal strength in dBm (bit 5) from radiotap. 0 = success */
static int rt_parse(const uint8_t *p, size_t n, size_t *rt_len, uint8_t *flags, int8_t *rssi)
{
    if (n < 8 || p[0] != 0) return -1;
    size_t len = (size_t)p[2] | ((size_t)p[3] << 8);
    if (len < 8 || len > n) return -1;
    uint32_t present;
    memcpy(&present, p + 4, 4);
    size_t off = 8;
    uint32_t pr = present;
    while (pr & 0x80000000u) { /* Skip extended present words */
        if (off + 4 > len) return -1;
        memcpy(&pr, p + off, 4);
        off += 4;
    }
    *flags = 0;
    *rssi = 0;
    /* Fields for bits 0-5: TSFT(8,8) FLAGS(1,1) RATE(1,1) CHANNEL(4,2) FHSS(2,1) DBM_ANTSIGNAL(1,1) */
    static const uint8_t sz[6] = {8, 1, 1, 4, 2, 1}, al[6] = {8, 1, 1, 2, 1, 1};
    for (int b = 0; b < 6; b++) {
        if (!(present & (1u << b))) continue;
        off = (off + al[b] - 1u) / al[b] * al[b];
        if (off + sz[b] > len) return -1;
        if (b == 1) *flags = p[off];
        if (b == 5) *rssi = (int8_t)p[off];
        off += sz[b];
    }
    *rt_len = len;
    return 0;
}

static void on_frame(const uint8_t *p, size_t n, uint64_t t)
{
    L.st.rx_frames++;
    size_t rl;
    uint8_t fl;
    int8_t rssi;
    if (rt_parse(p, n, &rl, &fl, &rssi) != 0 || (fl & 0x40)) { /* 0x40 = FCS error */
        L.st.rx_bad++;
        return;
    }
    const uint8_t *f = p + rl;
    size_t fn = n - rl;
    if (fl & 0x10) { /* FCS is present */
        if (fn < 4) { L.st.rx_bad++; return; }
        fn -= 4;
    }
    if (fn < PRE || f[0] != 0xD0 || (f[1] & 0x40) || memcmp(f + MACHDR, TL_ACT, ACT) != 0) {
        L.st.rx_bad++;
        return;
    }
    if (memcmp(f + 10, L.mac, 6) == 0) { L.st.rx_own++; return; }
    if (memcmp(f + 4, L.mac, 6) != 0 && memcmp(f + 4, BCAST, 6) != 0) { L.st.rx_not_me++; return; }
    L.st.rx_tl++;
    tl_input(f + 10, f + 4, f + PRE, fn - PRE, rssi, t);
}

/* BPF: read the radiotap length, then pass only frames that are Action (0xD0) followed by the category, the OI,
 * and the Protocol Number of ta-link (7F 32 22 E5 01) */
static int attach_bpf(int fd)
{
    struct sock_filter code[] = {
        BPF_STMT(BPF_LD | BPF_B | BPF_ABS, 3),           /* A = high byte of len */
        BPF_STMT(BPF_ALU | BPF_LSH | BPF_K, 8),
        BPF_STMT(BPF_MISC | BPF_TAX, 0),                 /* X = A */
        BPF_STMT(BPF_LD | BPF_B | BPF_ABS, 2),           /* A = low byte of len */
        BPF_STMT(BPF_ALU | BPF_OR | BPF_X, 0),           /* A = len */
        BPF_STMT(BPF_MISC | BPF_TAX, 0),                 /* X = len */
        BPF_STMT(BPF_LD | BPF_B | BPF_IND, 0),           /* A = first byte of Frame Control */
        BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, 0xD0, 0, 5),
        BPF_STMT(BPF_LD | BPF_W | BPF_IND, MACHDR),      /* A = category + OI (read as big endian) */
        BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, ACT_ID32, 0, 3),
        BPF_STMT(BPF_LD | BPF_B | BPF_IND, MACHDR + 4),  /* A = Protocol Number */
        BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, TL_PROTOCOL, 0, 1),
        BPF_STMT(BPF_RET | BPF_K, 0xFFFF),
        BPF_STMT(BPF_RET | BPF_K, 0),
    };
    struct sock_fprog prog = {(unsigned short)(sizeof(code) / sizeof(code[0])), code};
    return setsockopt(fd, SOL_SOCKET, SO_ATTACH_FILTER, &prog, sizeof(prog));
}

static void *rx_thread(void *arg)
{
    (void)arg;
    if (L.rt_prio > 0) {
        struct sched_param sp = {.sched_priority = L.rt_prio};
        if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) logf_("cannot set SCHED_FIFO (needs root or CAP_SYS_NICE)");
    }
    int ep = epoll_create1(0);
    struct epoll_event ev = {.events = EPOLLIN};
    ev.data.fd = L.fd;
    epoll_ctl(ep, EPOLL_CTL_ADD, L.fd, &ev);
    ev.data.fd = L.tfd;
    epoll_ctl(ep, EPOLL_CTL_ADD, L.tfd, &ev);
    ev.data.fd = L.efd;
    epoll_ctl(ep, EPOLL_CTL_ADD, L.efd, &ev);
    uint8_t buf[4096];
    for (;;) {
        struct epoll_event evs[4];
        int k = epoll_wait(ep, evs, 4, 50);
        if (k < 0 && errno != EINTR) break;
        bool stop = false;
        for (int i = 0; i < k; i++) {
            int fd = evs[i].data.fd;
            if (fd == L.efd) stop = true;
            else if (fd == L.tfd) {
                uint64_t x;
                if (read(L.tfd, &x, sizeof(x)) == sizeof(x)) {
                    L.st.timer_fires++;
                    tl_timer_fire();
                }
            } else if (fd == L.fd) {
                for (;;) {
                    struct sockaddr_ll sll;
                    socklen_t sl = sizeof(sll);
                    ssize_t r = recvfrom(L.fd, buf, sizeof(buf), MSG_DONTWAIT, (struct sockaddr *)&sll, &sl);
                    if (r < 0) break;
                    uint64_t t = h_now(NULL);
                    if (sll.sll_pkttype == PACKET_OUTGOING) continue;
                    on_frame(buf, (size_t)r, t);
                }
            }
        }
        if (stop) break;
        /* The core detects the HAL clock going backwards when it reads the time. Read it periodically (every 50 ms, as in the ESP32 HAL) */
        (void)tl_now();
    }
    close(ep);
    return NULL;
}

static int read_mac(const char *ifname, uint8_t mac[6])
{
    char path[128], s[32];
    snprintf(path, sizeof(path), "/sys/class/net/%s/address", ifname);
    FILE *fp = fopen(path, "r");
    if (!fp) return -errno;
    int ok = fgets(s, sizeof(s), fp) != NULL;
    fclose(fp);
    unsigned v[6];
    if (!ok || sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return -EINVAL;
    for (int i = 0; i < 6; i++) mac[i] = (uint8_t)v[i];
    return 0;
}

int tl_linux_init(const tl_linux_opt_t *opt, const tl_config_t *cfg)
{
    if (!opt || !opt->ifname || !cfg || L.running) return -EINVAL;
    if (opt->channel < 1 || opt->channel > 14) return -EINVAL;
    memset(&L.st, 0, sizeof(L.st));
    snprintf(L.ifname, sizeof(L.ifname), "%s", opt->ifname);
    L.log = opt->log;
    L.rt_prio = opt->rt_prio;
    L.hw_retries = opt->hw_retries < -1 ? -1 : opt->hw_retries > 15 ? 15 : opt->hw_retries;
    char drv[64] = "?";
    tl_linux_if_driver(L.ifname, drv, sizeof(drv));
    L.dongle = tl_linux_dongle_find(drv);
    logf_("IF %s, driver %s (%s, %s)", L.ifname, drv, L.dongle->chips,
          L.dongle->state == TL_DONGLE_TESTED ? "tested" : L.dongle->state == TL_DONGLE_NG ? "known unusable" : "untested");
    if (opt->setup_if && tl_linux_if_setup(L.ifname, opt->channel, L.dongle) != 0) return -EIO;
    /* Always set the channel even when setup is skipped (the interface may still be on the channel from a previous run) */
    if (!opt->setup_if && tl_linux_if_set_channel(L.ifname, opt->channel) != 0) {
        logf_("cannot set IF %s to ch %u", L.ifname, opt->channel);
        return -EIO;
    }
    int e = read_mac(L.ifname, L.mac);
    if (e) return e;
    L.ch = opt->channel;
    L.rate = opt->tx_rate_500k ? opt->tx_rate_500k : L.dongle->tx_rate_500k;
    /* Interface for TX/RX (with TL_MON_IBSS, the added monitor interface; channel changes are applied to L.ifname) */
    char dif[IFNAMSIZ];
    tl_linux_data_ifname(L.ifname, L.dongle, dif, sizeof(dif));
    if (strcmp(dif, L.ifname) != 0) logf_("TX/RX uses monitor IF %s", dif);
    L.ifindex = (int)if_nametoindex(dif);
    if (!L.ifindex) return -ENODEV;

    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    pthread_mutexattr_settype(&a, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&L.mtx, &a);
    pthread_mutexattr_destroy(&a);
    pthread_mutex_init(&L.txmtx, NULL);
    L.sc = (uint16_t)h_rand32(NULL);

    L.fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    if (L.fd < 0) return -errno;
    if (attach_bpf(L.fd) != 0) logf_("cannot attach BPF (all frames will be inspected and filtered)");
    int one = 1;
    setsockopt(L.fd, SOL_PACKET, PACKET_QDISC_BYPASS, &one, sizeof(one));
    struct sockaddr_ll sll;
    memset(&sll, 0, sizeof(sll));
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(ETH_P_ALL);
    sll.sll_ifindex = L.ifindex;
    if (bind(L.fd, (struct sockaddr *)&sll, sizeof(sll)) != 0) { e = -errno; goto fail; }
    L.tfd = timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK | TFD_CLOEXEC);
    L.efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (L.tfd < 0 || L.efd < 0) { e = -errno; goto fail; }

    tl_err_t te = tl_init(cfg, &HAL);
    if (te != TL_OK) { e = -EINVAL; goto fail; }
    L.running = true;
    if (pthread_create(&L.th, NULL, rx_thread, NULL) != 0) { L.running = false; e = -EAGAIN; goto fail; }
    logf_("started: MAC %02x:%02x:%02x:%02x:%02x:%02x, ch %u, rate %s", L.mac[0], L.mac[1], L.mac[2], L.mac[3], L.mac[4], L.mac[5],
          L.ch, L.rate ? "set" : "driver default");
    return 0;
fail:
    if (L.fd >= 0) close(L.fd);
    if (L.tfd >= 0) close(L.tfd);
    if (L.efd >= 0) close(L.efd);
    L.fd = L.tfd = L.efd = -1;
    return e;
}

void tl_linux_deinit(void)
{
    if (!L.running) return;
    uint64_t one = 1;
    if (write(L.efd, &one, sizeof(one)) < 0) {
    }
    pthread_join(L.th, NULL);
    L.running = false;
    close(L.fd);
    close(L.tfd);
    close(L.efd);
    L.fd = L.tfd = L.efd = -1;
}

void tl_linux_get_stats(tl_linux_stats_t *out)
{
    *out = L.st;
}

const tl_linux_dongle_t *tl_linux_current_dongle(void)
{
    return L.dongle;
}
