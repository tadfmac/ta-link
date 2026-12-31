/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * tl_peer_154: ping, echo, and statistics for ta-link in IEEE 802.15.4 frames. Network ID 0x4D4C.
 *   250 kbit/s: ESP32-C6 and XIAO MG24, channel 20, link-assisted mode
 *   2 Mbit/s:   XIAO nRF52840 and XIAO MG24 (with TL_154_2M), channel 62 (2430 MHz), immediate mode
 * Devices with different rates do not hear each other.
 *
 * Serial commands (115200, one per line):
 *   m                          Show the own MAC address, the channel, the output power, and the versions
 *   t <mac>                    Set the peer
 *   p <count> <ivl-ms> <len>   Send acknowledged DATA ('P') to the peer; measure the time to the result and to the reply ('E').
 *                              Both devices need the other's address only if both send pings
 *   a <0|1>                    Immediate mode / link-assisted mode (250 kbit/s only)
 *   g <count> <ivl-ms>         Send group addressed DATA ('G')
 *   v <channel>                Announce a channel move and follow it
 *   x <percent>                Discard this share of the received frames (test)
 *   s                          Statistics
 *   z                          Clear the statistics
 *
 * Build: run arduino/sync.sh, then
 *   arduino-cli compile --libraries arduino --fqbn esp32:esp32:XIAO_ESP32C6 examples/tl_peer_154
 *   arduino-cli compile --libraries arduino --fqbn SiliconLabs:silabs:xiao_mg24:protocol_stack=ble_silabs \
 *     --build-property "compiler.c.elf.extra_flags=-Wl,--wrap=sl_bt_rtos_init" examples/tl_peer_154
 *   For 2 Mbit/s on the XIAO MG24, add
 *     --build-property "compiler.c.extra_flags=-DTL_154_2M" --build-property "compiler.cpp.extra_flags=-DTL_154_2M"
 *   arduino-cli compile --libraries arduino --fqbn Seeeduino:nrf52:xiaonRF52840 examples/tl_peer_154
 */
#if defined(NRF52840_XXAA)
#include <Adafruit_TinyUSB.h> /* the Seeed nRF52 core needs it for Serial */
#endif
#include "ta_link.h"
#include "ta_link_154.h"

static const int NMAX = 1000;
static const int LEN_MAX = 92; /* without a timestamp (tl_get_limits gives the limit with one, 88) */
#if defined(TL_154_2M)
static const int CHANNEL = 62;
#else
static const int CHANNEL = 20;
#endif
static uint8_t peer[6];
static bool hasPeer, started;
static uint64_t tSend[NMAX];
static uint32_t resUs[NMAX], echoUs[NMAX];
static volatile uint8_t resKind[NMAX], echoN[NMAX]; /* resKind: 0 = not yet, 1 + tl_result_t */
static volatile uint32_t rxP, rxDup, rxG, rxBad, replyErr;
static uint8_t seen[NMAX / 8 + 1]; /* numbers received; clear with z before each series */

/* Body: kind, number (4 octets), length, then a pattern that depends on the number */
static void fill(uint8_t *b, char kind, uint32_t q, size_t n) {
  b[0] = (uint8_t)kind;
  memcpy(b + 1, &q, 4);
  b[5] = (uint8_t)n;
  for (size_t i = 6; i < n; i++) b[i] = (uint8_t)(q + i);
}

static void on_result(uint32_t tag, tl_result_t r, const tl_tx_info_t *info, void *) {
  if (tag == 0 || tag > (uint32_t)NMAX) return;
  resUs[tag - 1] = (uint32_t)(info->t_result_us - info->t_first_us);
  resKind[tag - 1] = (uint8_t)(1 + r);
}

static void on_recv(const uint8_t src[6], const uint8_t *d, size_t n, const tl_rx_info_t *info, void *) {
  uint32_t q = 0;
  bool good = n >= 6 && d[5] == n;
  if (good) {
    memcpy(&q, d + 1, 4);
    good = q >= 1 && q <= (uint32_t)NMAX;
    for (size_t i = 6; i < n; i++) good = good && d[i] == (uint8_t)(q + i);
  }
  if (!good) {
    rxBad++;
  } else if (!info->to_me) {
    rxG++;
  } else if (d[0] == 'E') {
    if (echoN[q - 1]++ == 0) echoUs[q - 1] = (uint32_t)(tl_now() - tSend[q - 1]);
  } else if (d[0] == 'P') {
    rxP++;
    if (seen[q / 8] & (1 << (q % 8))) rxDup++;
    seen[q / 8] |= (uint8_t)(1 << (q % 8));
    uint8_t b[100];
    memcpy(b, d, n);
    b[0] = 'E';
    tl_send_opt_t o = {};
    o.ack = true;
    o.retries = 3;
    if (tl_send(src, b, n, &o) != TL_OK) replyErr++;
  }
}

static void say(const char *f, ...) {
  char b[400];
  va_list v;
  va_start(v, f);
  vsnprintf(b, sizeof(b), f, v);
  va_end(v);
  Serial.print(b);
  Serial.flush();
}

static int cmpU32(const void *a, const void *b) {
  uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
  return x < y ? -1 : x > y;
}
static void printDist(const char *name, uint32_t *v, int n) {
  if (n <= 0) {
    say("%s n=0\n", name);
    return;
  }
  qsort(v, n, sizeof(uint32_t), cmpU32);
  say("%s n=%d min=%lu p50=%lu p95=%lu p99=%lu max=%lu [us]\n", name, n, (unsigned long)v[0], (unsigned long)v[(n - 1) / 2],
      (unsigned long)v[(n - 1) * 95 / 100], (unsigned long)v[(n - 1) * 99 / 100], (unsigned long)v[n - 1]);
}

static void doPing(int count, int ivl, int len) {
  if (!hasPeer) {
    say("ERR no peer (t <mac>)\n");
    return;
  }
  count = constrain(count, 1, NMAX);
  len = constrain(len, 6, LEN_MAX);
  memset((void *)resKind, 0, sizeof(resKind));
  memset((void *)echoN, 0, sizeof(echoN));
  int err = 0;
  uint32_t t0 = millis();
  for (int i = 0; i < count; i++) {
    uint8_t b[100];
    fill(b, 'P', i + 1, len);
    tl_send_opt_t o = {};
    o.ack = true;
    o.retries = 3;
    o.tag = i + 1;
    tSend[i] = tl_now();
    if (tl_send(peer, b, len, &o) != TL_OK) err++;
    while (millis() - t0 < (uint32_t)(i + 1) * ivl) delay(1);
  }
  delay(500);
  static uint32_t dv[NMAX], ev[NMAX];
  int nd = 0, nn = 0, no = 0, ne = 0, dup = 0;
  for (int i = 0; i < count; i++) {
    if (resKind[i] == 1 + TL_R_DELIVERED) dv[nd++] = resUs[i];
    else if (resKind[i] == 1 + TL_R_NO_ACK) nn++;
    else no++;
    if (echoN[i]) ev[ne++] = echoUs[i];
    if (echoN[i] > 1) dup++;
  }
  say("PING sent=%d delivered=%d no_ack=%d other=%d send_err=%d echo=%d echo_dup=%d\n", count, nd, nn, no, err, ne, dup);
  printDist("DELIV", dv, nd);
  printDist("ECHO", ev, ne);
}

static void printStats() {
  tl_stats_t s;
  tl_154_stats_t h;
  tl_get_stats(&s);
  tl_154_get_stats(&h);
  say("core: tx_data=%lu tx_ack=%lu retry=%lu rx_data=%lu rx_ack=%lu dup=%lu noack=%lu ack_nomatch=%lu\n", (unsigned long)s.tx_data,
      (unsigned long)s.tx_ack, (unsigned long)s.tx_retry, (unsigned long)s.rx_data, (unsigned long)s.rx_ack, (unsigned long)s.rx_dup,
      (unsigned long)s.res_no_ack, (unsigned long)s.rx_ack_nomatch);
  say("hal: rx=%lu form=%lu ring_full=%lu tx=%lu ok=%lu no_ack=%lu abort=%lu busy=%lu giveup=%lu stale=%lu q_full=%lu q_max=%lu tx_time_max=%lu\n",
      (unsigned long)h.rx_frames, (unsigned long)h.rx_drop_form, (unsigned long)h.rx_ring_full, (unsigned long)h.tx, (unsigned long)h.tx_ok,
      (unsigned long)h.tx_no_ack, (unsigned long)h.tx_abort, (unsigned long)h.cca_busy, (unsigned long)h.tx_giveup, (unsigned long)h.tx_stale,
      (unsigned long)h.q_full, (unsigned long)h.q_max, (unsigned long)h.tx_time_max);
  say("app: rxP=%lu dup=%lu group=%lu bad=%lu reply_err=%lu\n", (unsigned long)rxP, (unsigned long)rxDup, (unsigned long)rxG,
      (unsigned long)rxBad, (unsigned long)replyErr);
}

static void info() {
  uint8_t m[6];
  tl_154_get_mac(m);
  int p = tl_154_tx_power_ddbm();
  say("start=%d %s mac=%02x:%02x:%02x:%02x:%02x:%02x ch=%u power=%d [0.1 dBm]\n", started, tl_154_error(), m[0], m[1], m[2], m[3], m[4], m[5],
      tl_get_channel(), p);
  say("ta-link %s (spec %s, wire version %d)\n", TL_LIB_VERSION, TL_SPEC_VERSION, TL_VERSION);
}

void setup() {
  Serial.begin(115200);
  delay(300);
#if defined(ARDUINO_BOARD_XIAO_MG24)
  pinMode(PB5, OUTPUT); /* antenna switch of the XIAO MG24: power on, antenna on the board */
  digitalWrite(PB5, HIGH);
  pinMode(PB4, OUTPUT);
  digitalWrite(PB4, LOW);
#endif
  tl_154_opt_t o = {};
  o.channel = CHANNEL;
  tl_config_t c = {};
  c.net_id = 0x4D4C;
  c.hw_ack = true; /* 2 Mbit/s: cleared by tl_154_start */
  c.ch_auto_follow = true;
  c.cb.on_result = on_result;
  c.cb.on_recv = on_recv;
  started = tl_154_start(&o, &c) == TL_OK;
  info();
}

static void command(char *s) {
  int v[3] = {0, 0, 0};
  sscanf(s + 1, "%d %d %d", &v[0], &v[1], &v[2]);
  switch (s[0]) {
    case 'm': info(); break;
    case 't': {
      unsigned x[6];
      if (sscanf(s + 1, " %x:%x:%x:%x:%x:%x", &x[0], &x[1], &x[2], &x[3], &x[4], &x[5]) != 6) {
        say("ERR mac\n");
        break;
      }
      for (int i = 0; i < 6; i++) peer[i] = (uint8_t)x[i];
      hasPeer = tl_peer_add(peer) == TL_OK;
      break;
    }
    case 'p': doPing(v[0], v[1], v[2]); break;
#if !defined(TL_154_2M)
    case 'a': tl_set_hw_ack(v[0] != 0); break;
#endif
    case 'g':
      for (int i = 0; i < v[0] && i < NMAX; i++) {
        uint8_t b[20];
        fill(b, 'G', i + 1, sizeof(b));
        if (tl_send(NULL, b, sizeof(b), NULL) != TL_OK) say("ERR send\n");
        delay(v[1]);
      }
      break;
    case 'v': say("move=%d\n", (int)tl_channel_move((uint8_t)v[0], 100, 3)); break;
    case 'x': tl_154_test_drop((uint8_t)v[0]); break;
    case 's': printStats(); break;
    case 'z':
      tl_clear_stats();
      tl_154_clear_stats();
      memset(seen, 0, sizeof(seen));
      rxP = rxDup = rxG = rxBad = replyErr = 0;
      break;
    default: say("ERR command\n");
  }
  say("DONE\n");
}

void loop() {
  static char line[64];
  static size_t n = 0;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      line[n] = 0;
      if (n) command(line);
      n = 0;
    } else if (n < sizeof(line) - 1) {
      line[n++] = ch;
    }
  }
  delay(1);
}
