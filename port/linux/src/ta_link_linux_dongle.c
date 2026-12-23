/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link Linux HAL: per-dongle (per-driver) table, and interface setup/teardown.
 *
 * To use a new dongle:
 *   1. Find the driver name with `tl-linux info <if>`.
 *   2. Add one row to the table below (start with TL_MON_PLAIN, ack_rx = -1, TL_DONGLE_UNTESTED).
 *      If the hardware does not send Acks in monitor mode, try TL_MON_IBSS. If IBSS is not available, try TL_MON_AP.
 *   3. Test with tools/acktest.py and `tl-linux ping`, then update ack_rx, state and note.
 *      (See port/linux/README.md for how to test.)
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <spawn.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "ta_link_linux.h"

extern char **environ;

static const tl_linux_dongle_t TABLE[] = {
    {"mt76x2u", "MediaTek MT7612U", TL_MON_PLAIN, 12, 1, TL_DONGLE_TESTED,
     "2026-12-22 Pi 4 / kernel 6.12.75: TX/RX works in plain monitor mode, and the hardware Acks unicast frames "
     "addressed to its own MAC (confirmed with drv_fail on the ESP32 side). In active monitor mode injected frames "
     "do not enter the TX queue. No transmit status is reported. Without a rate setting it sends at 1 Mbps "
     "(send to DELIVERED p50 1.10 ms). 0.64 ms at 6 Mbps, 0.60 ms at 24 Mbps"},
    {"mt76x0u", "MediaTek MT7610U", TL_MON_PLAIN, 12, 1, TL_DONGLE_TESTED,
     "2026-12-22 Pi 4 / kernel 6.12.75 (PLANEX GW-450D): TX/RX works in plain monitor mode, and the hardware sends "
     "Acks (confirmed with drv_fail). Slower than MT7612U: to DELIVERED p50 0.87-0.91 ms (6/24 Mbps), "
     "mimuz-link PING round trip p50 1.35-1.40 ms. TX power on ch13 is 9 dBm (EEPROM limit). "
     "1 Mbps if no rate is set"},
    {"mt7921u", "MediaTek MT7921AU", TL_MON_AP, 0, 1, TL_DONGLE_TESTED,
     "2026-12-22 Pi 4 / kernel 6.12.75: no Acks in plain monitor mode (bridge drv_fail +2605 over 200 sends). "
     "Injected frames are not sent in active monitor mode. IBSS is not supported. Starting an AP and adding a "
     "monitor interface makes it send Acks (drv_fail +0). To DELIVERED p50 1.10 ms, mimuz-link PING round trip "
     "p50 1.50 ms / p99 4.25 ms. The rate setting seems to have no effect (unconfirmed)"},
    {"rtw_8812au", "Realtek RTL8812AU (rtw88, out-of-tree lwfinger/rtw88)", TL_MON_IBSS, 0, 1, TL_DONGLE_TESTED,
     "2026-12-22 Pi 4 / kernel 6.12.75 (BUFFALO WI-U3-866D, lwfinger/rtw88 f1dd7c3 built and loaded with insmod): "
     "TX/RX works in plain monitor mode, but the hardware sends no Acks (drv_fail rose by the number of frames sent). "
     "Putting the interface in IBSS mode on the channel and adding a monitor interface makes it send Acks "
     "(confirmed by comparison with a fake MAC). To DELIVERED p50 1.13-1.27 ms, mimuz-link PING round trip "
     "p50 1.63 ms. The rate setting seems to have no effect (unconfirmed). "
     "From kernel 6.14 the mainline kernel has rtw88_8812au (the module name differs, so it has its own row)"},
    {"rtw88_8812au", "Realtek RTL8812AU (rtw88 in kernel 6.14 and later)", TL_MON_IBSS, 0, -1, TL_DONGLE_UNTESTED,
     "Uses the same method as confirmed with the out-of-tree version (rtw_8812au)"},
    {"rtl88XXau", "Realtek RTL8812AU (aircrack-ng out-of-tree driver)", TL_MON_PLAIN, 0, -1, TL_DONGLE_UNTESTED,
     "Widely used for injection. Unknown whether it sends Acks"},
    {"rtl8812au", "Realtek RTL8812AU (out-of-tree driver)", TL_MON_PLAIN, 0, -1, TL_DONGLE_UNTESTED, ""},
    {"rtl8xxxu", "Realtek RTL8188CUS and others (rtl8xxxu)", TL_MON_PLAIN, 0, -1, TL_DONGLE_UNTESTED,
     "Current state of monitor mode support is unconfirmed"},
    {"rtl8192cu", "Realtek RTL8188CUS and others (old rtlwifi driver)", TL_MON_IBSS, 0, 1, TL_DONGLE_NG,
     "2026-12-22 Pi 4 / kernel 6.12.75 (0bda:8176): in plain monitor mode it cannot receive ESP32 frames, and no T-ACK arrives. "
     "With IBSS + a monitor interface it sends Acks (confirmed by comparison with a fake MAC), but received frames arrive late "
     "(send to T-ACK received: p50 11 ms, max 53 ms). It cannot receive group-addressed frames either, so pairing fails. "
     "Not usable for low latency"},
    {NULL, NULL, TL_MON_PLAIN, 0, -1, TL_DONGLE_UNTESTED, NULL},
};

static const tl_linux_dongle_t UNKNOWN = {
    "?", "Dongle not in the table", TL_MON_PLAIN, 0, -1, TL_DONGLE_UNTESTED, "Not in the table. Trying plain monitor mode",
};

const tl_linux_dongle_t *tl_linux_dongle_table(void)
{
    return TABLE;
}

const tl_linux_dongle_t *tl_linux_dongle_find(const char *driver)
{
    if (driver)
        for (const tl_linux_dongle_t *d = TABLE; d->driver; d++)
            if (strcmp(d->driver, driver) == 0) return d;
    return &UNKNOWN;
}

int tl_linux_if_driver(const char *ifname, char *out, size_t n)
{
    char path[PATH_MAX], link[PATH_MAX];
    snprintf(path, sizeof(path), "/sys/class/net/%s/device/driver", ifname);
    ssize_t r = readlink(path, link, sizeof(link) - 1);
    if (r < 0) return -errno;
    link[r] = 0;
    const char *b = strrchr(link, '/');
    snprintf(out, n, "%s", b ? b + 1 : link);
    return 0;
}

/* Run a command without a shell. Output is discarded. Returns the exit code (-1 if it could not be run) */
static int run(const char *const argv[], bool quiet_fail)
{
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_addopen(&fa, 1, "/dev/null", O_WRONLY, 0);
    posix_spawn_file_actions_addopen(&fa, 2, "/dev/null", O_WRONLY, 0);
    pid_t pid;
    int e = posix_spawnp(&pid, argv[0], &fa, NULL, (char *const *)argv, environ);
    posix_spawn_file_actions_destroy(&fa);
    if (e != 0) {
        if (!quiet_fail) fprintf(stderr, "ta-link: cannot run %s (%s)\n", argv[0], strerror(e));
        return -1;
    }
    int st = 0;
    while (waitpid(pid, &st, 0) < 0 && errno == EINTR) {
    }
    int code = WIFEXITED(st) ? WEXITSTATUS(st) : -1;
    if (code != 0 && !quiet_fail) {
        fprintf(stderr, "ta-link: failed (%d):", code);
        for (int i = 0; argv[i]; i++) fprintf(stderr, " %s", argv[i]);
        fprintf(stderr, "\n");
    }
    return code;
}

static const tl_linux_dongle_t *dongle_of(const char *ifname)
{
    char drv[64];
    if (tl_linux_if_driver(ifname, drv, sizeof(drv)) != 0) return tl_linux_dongle_find(NULL);
    return tl_linux_dongle_find(drv);
}

static bool uses_join(const tl_linux_dongle_t *d)
{
    return d && (d->mon == TL_MON_IBSS || d->mon == TL_MON_AP);
}

void tl_linux_data_ifname(const char *ifname, const tl_linux_dongle_t *d, char *out, size_t n)
{
    if (uses_join(d)) {
        /* Fit within IFNAMSIZ (16) */
        snprintf(out, n < 16 ? n : 16, "%.14sm", ifname);
    } else {
        snprintf(out, n, "%s", ifname);
    }
}

static void freq_str(uint8_t ch, char f[8])
{
    snprintf(f, 8, "%u", ch == 14 ? 2484u : 2407u + 5u * ch);
}

/* (Re)join the IBSS. The name is fixed (ta-link). Beacons are sent, but they do not affect ta-link operation */
static int ibss_join(const char *ifname, uint8_t ch)
{
    char f[8];
    freq_str(ch, f);
    const char *leave[] = {"iw", "dev", ifname, "ibss", "leave", NULL};
    const char *join[] = {"iw", "dev", ifname, "ibss", "join", "ta-link", f, "fixed-freq", NULL};
    run(leave, true);
    return run(join, false) == 0 ? 0 : -1;
}

static int read_mac_hex(const char *ifname, char out[13])
{
    char path[PATH_MAX], buf[32];
    snprintf(path, sizeof(path), "/sys/class/net/%s/address", ifname);
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    char *r = fgets(buf, sizeof(buf), f);
    fclose(f);
    if (!r) return -1;
    int j = 0;
    for (int i = 0; buf[i] && j < 12; i++)
        if (buf[i] != ':' && buf[i] != '\n') out[j++] = buf[i];
    out[j] = 0;
    return j == 12 ? 0 : -1;
}

/* (Re)start the AP. We build the beacon ourselves (no hostapd; authentication is not answered, so no one can connect) */
static int ap_start(const char *ifname, uint8_t ch)
{
    char m[13], f[8], head[160];
    if (read_mac_hex(ifname, m) != 0) return -1;
    freq_str(ch, f);
    /* Beacon: FC 80 00, Duration, DA broadcast, SA, BSSID, Seq, Timestamp, interval 100 TU, Capability ESS,
       SSID "ta-link", Supported Rates, DS Parameter (channel) */
    snprintf(head, sizeof(head),
             "80000000ffffffffffff%s%s0000"
             "0000000000000000"
             "6400"
             "0100"
             "0007"
             "74612d6c696e6b"
             "010882848b960c121824"
             "0301%02x",
             m, m, ch);
    const char *stop[] = {"iw", "dev", ifname, "ap", "stop", NULL};
    const char *start[] = {"iw", "dev", ifname, "ap", "start", "ta-link", f, "100", "1", "head", head, NULL};
    run(stop, true);
    return run(start, false) == 0 ? 0 : -1;
}

int tl_linux_if_set_channel(const char *ifname, uint8_t ch)
{
    tl_linux_mon_t mon = dongle_of(ifname)->mon;
    if (mon == TL_MON_IBSS) return ibss_join(ifname, ch);
    if (mon == TL_MON_AP) return ap_start(ifname, ch);
    char c[8];
    snprintf(c, sizeof(c), "%u", ch);
    const char *a[] = {"iw", "dev", ifname, "set", "channel", c, NULL};
    return run(a, false) == 0 ? 0 : -1;
}

/* Put the interface in IBSS or AP mode on the channel, and add a monitor interface for TX/RX */
static int setup_join(const char *ifname, uint8_t channel, bool ap)
{
    char mon[16];
    tl_linux_data_ifname(ifname, &(tl_linux_dongle_t){.mon = TL_MON_IBSS}, mon, sizeof(mon));
    const char *del[] = {"iw", "dev", mon, "del", NULL};
    run(del, true);
    const char *down[] = {"ip", "link", "set", ifname, "down", NULL};
    const char *type[] = {"iw", "dev", ifname, "set", "type", ap ? "__ap" : "ibss", NULL};
    const char *up[] = {"ip", "link", "set", ifname, "up", NULL};
    const char *add[] = {"iw", "dev", ifname, "interface", "add", mon, "type", "monitor", NULL};
    const char *mup[] = {"ip", "link", "set", mon, "up", NULL};
    /* If NetworkManager (wpa_supplicant) has not yet released the interface, the type is reset to managed and the join fails, so retry */
    int ok = 0;
    for (int i = 0; i < 4 && !ok; i++) {
        if (i) usleep(500 * 1000);
        bool last = i == 3;
        ok = run(down, !last) == 0 && run(type, !last) == 0 && run(up, !last) == 0 &&
             (ap ? ap_start(ifname, channel) : ibss_join(ifname, channel)) == 0;
    }
    if (!ok) return -1;
    if (run(add, false) != 0) return -1;
    return run(mup, false) == 0 ? 0 : -1;
}

int tl_linux_if_setup(const char *ifname, uint8_t channel, const tl_linux_dongle_t *d)
{
    /* Remove from NetworkManager control (failure is fine if it was not managed) */
    const char *disc[] = {"nmcli", "dev", "disconnect", ifname, NULL};
    const char *nm[] = {"nmcli", "dev", "set", ifname, "managed", "no", NULL};
    run(disc, true);
    run(nm, true);
    if (uses_join(d)) return setup_join(ifname, channel, d->mon == TL_MON_AP);
    const char *down[] = {"ip", "link", "set", ifname, "down", NULL};
    const char *type[] = {"iw", "dev", ifname, "set", "type", "monitor", NULL};
    const char *flg[] = {"iw", "dev", ifname, "set", "monitor", d && d->mon == TL_MON_ACTIVE ? "active" : "none", NULL};
    const char *up[] = {"ip", "link", "set", ifname, "up", NULL};
    if (run(down, false) != 0) return -1;
    if (run(type, false) != 0) return -1;
    if (run(flg, false) != 0) return -1;
    if (run(up, false) != 0) return -1;
    return tl_linux_if_set_channel(ifname, channel);
}

int tl_linux_if_restore(const char *ifname)
{
    char mon[16];
    tl_linux_data_ifname(ifname, &(tl_linux_dongle_t){.mon = TL_MON_IBSS}, mon, sizeof(mon));
    const char *del[] = {"iw", "dev", mon, "del", NULL};
    const char *leave[] = {"iw", "dev", ifname, "ibss", "leave", NULL};
    const char *stop[] = {"iw", "dev", ifname, "ap", "stop", NULL};
    run(del, true);
    run(leave, true);
    run(stop, true);
    const char *down[] = {"ip", "link", "set", ifname, "down", NULL};
    const char *type[] = {"iw", "dev", ifname, "set", "type", "managed", NULL};
    const char *up[] = {"ip", "link", "set", ifname, "up", NULL};
    const char *nm[] = {"nmcli", "dev", "set", ifname, "managed", "yes", NULL};
    int r = 0;
    if (run(down, false) != 0) r = -1;
    if (run(type, false) != 0) r = -1;
    if (run(up, false) != 0) r = -1;
    run(nm, true);
    return r;
}
