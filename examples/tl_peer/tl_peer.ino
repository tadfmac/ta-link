/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * tl_peer: test firmware to check ta-link interoperation between an ESP32 and Linux (tl-linux of port/linux).
 * No mimuz-link; only the ta-link core and the ESP32 HAL. ch 13, Network ID 0x4D4C, 11g 6 Mbps.
 *
 * Serial commands (115200, one per line):
 *   m                  Show the own MAC address
 *   t <mac>            Set the peer (Linux) MAC address (tl_peer_add)
 *   p <count> <ivl-ms> Send DATA requesting an ACK ('P' + number) to the peer; measure the time to the result (DELIVERED)
 *                      and the round trip to the peer's reply ('E')
 *   s                  Statistics (core, HAL; the HAL's tx_fail is the number of 802.11 Acks that did not come)
 *   z                  Clear the statistics (core only; use differences for the HAL counters)
 *   k <us> <0|1>       Change T_ack (microseconds) and automatic adjustment
 *   x <key> [8|16]     Require SEC (spec section 10) for the peer with the long-term key (32 hex digits) and the
 *                      tag length (suite 0x01 = 8, 0x02 = 16). Key ID 1. "x off" turns it off. "x r" starts a new session
 * A received 'P' is sent back with 'E', requesting an ACK (answers pings from Linux).
 * loop() calls tl_sec_idle() to precompute the next initializations.
 *
 * Build: run arduino/sync.sh, then for example
 *   arduino-cli compile --libraries arduino --fqbn esp32:esp32:esp32c6 examples/tl_peer
 */
#include <WiFi.h>
#include <esp_wifi.h>

#include "ta_link.h"
#include "ta_link_esp32.h"

static const uint16_t NET_ID = 0x4D4C;
static const uint8_t CHANNEL = 13;
static const int NMAX = 2000;

static uint8_t target[6];
static bool hasTarget = false;
static uint64_t tSend[NMAX];
static uint32_t resUs[NMAX], echoUs[NMAX];
static volatile uint8_t resKind[NMAX]; /* 0 = not yet, 1 + tl_result_t */
static volatile uint32_t echoN, echoReplied, rxP, rxOther, rxSec, rxPlain;
static volatile int secUp, secFail;

static void on_result(uint32_t tag, tl_result_t r, const tl_tx_info_t *info, void *) {
  if (tag == 0 || tag > NMAX) return;
  uint32_t i = tag - 1;
  resUs[i] = (uint32_t)(info->t_result_us - info->t_first_us);
  resKind[i] = (uint8_t)(1 + r);
}

static void on_recv(const uint8_t src[6], const uint8_t *d, size_t n, const tl_rx_info_t *info, void *) {
  if (info->sec) rxSec++;
  else rxPlain++;
  if (n >= 5 && d[0] == 'E') {
    uint32_t seq;
    memcpy(&seq, d + 1, 4);
    if (seq >= 1 && seq <= NMAX && tSend[seq - 1]) {
      echoUs[seq - 1] = (uint32_t)(tl_now() - tSend[seq - 1]);
      echoN++;
    }
  } else if (n >= 1 && d[0] == 'P') {
    rxP++;
    uint8_t b[32];
    size_t m = n < sizeof(b) ? n : sizeof(b);
    memcpy(b, d, m);
    b[0] = 'E';
    tl_send_opt_t o = {};
    o.ack = true;
    o.retries = 3;
    if (tl_send(src, b, m, &o) == TL_OK) echoReplied++;
  } else {
    rxOther++;
  }
}

static void on_event(tl_event_t ev, const void *arg, void *) {
  if (ev == TL_EV_SEC_ESTABLISHED || ev == TL_EV_SEC_FAILED) {
    const tl_sec_ev_t *a = (const tl_sec_ev_t *)arg;
    if (ev == TL_EV_SEC_ESTABLISHED) secUp++;
    else secFail++;
    /* Printed from the core's context: keep it short */
    Serial.printf("event %s session=0x%02x %s\n", ev == TL_EV_SEC_ESTABLISHED ? "SEC_ESTABLISHED" : "SEC_FAILED", a->session_id,
                  a->initiator ? "initiator" : "responder");
  }
}

static bool parseKey(const char *s, uint8_t k[16]) {
  for (int i = 0; i < 16; i++) {
    unsigned v;
    if (!s[2 * i] || !s[2 * i + 1] || sscanf(s + 2 * i, "%2x", &v) != 1) return false;
    k[i] = (uint8_t)v;
  }
  return true;
}

static bool parseMac(const char *s, uint8_t m[6]) {
  unsigned v[6];
  if (sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
  for (int i = 0; i < 6; i++) m[i] = (uint8_t)v[i];
  return true;
}

static int cmpU32(const void *a, const void *b) {
  uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
  return x < y ? -1 : x > y;
}

static void printDist(const char *name, uint32_t *v, int n) {
  if (n <= 0) {
    Serial.printf("%s n=0\n", name);
    return;
  }
  qsort(v, n, sizeof(uint32_t), cmpU32);
  auto q = [&](double p) { return v[(int)((n - 1) * p)] / 1000.0; };
  Serial.printf("%s n=%d min=%.3f p50=%.3f p95=%.3f p99=%.3f max=%.3f [ms]\n", name, n, v[0] / 1000.0, q(0.5), q(0.95), q(0.99),
                v[n - 1] / 1000.0);
}

static void printStats() {
  tl_stats_t s;
  tl_get_stats(&s);
  tl_esp32_stats_t h;
  tl_esp32_get_stats(&h);
  Serial.printf("core: tx_data=%lu tx_ack=%lu retry=%lu rx_data=%lu rx_ack=%lu dup=%lu noack=%lu ack_nomatch=%lu drop_hdr=%lu drop_net=%lu\n",
                (unsigned long)s.tx_data, (unsigned long)s.tx_ack, (unsigned long)s.tx_retry, (unsigned long)s.rx_data,
                (unsigned long)s.rx_ack, (unsigned long)s.rx_dup, (unsigned long)s.res_no_ack, (unsigned long)s.rx_ack_nomatch,
                (unsigned long)s.rx_drop_hdr, (unsigned long)s.rx_drop_net);
  Serial.printf("hal: tx_ok=%lu tx_fail=%lu rx_frames=%lu rx_11b=%lu\n", (unsigned long)h.tx_ok, (unsigned long)h.tx_fail,
                (unsigned long)h.rx_frames, (unsigned long)h.rx_11b);
  Serial.printf("app: rxP=%lu echoReplied=%lu rxOther=%lu rx_sec=%lu rx_plain=%lu\n", (unsigned long)rxP, (unsigned long)echoReplied,
                (unsigned long)rxOther, (unsigned long)rxSec, (unsigned long)rxPlain);
  Serial.printf("sec: tx=%lu rx=%lu auth_fail=%lu replay=%lu unprot_drop=%lu no_session=%lu hs=%lu/%lu/%lu resp=%lu pre=%lu/%lu up=%d fail=%d\n",
                (unsigned long)s.sec_tx, (unsigned long)s.sec_rx, (unsigned long)s.sec_auth_fail, (unsigned long)s.sec_replay,
                (unsigned long)s.sec_unprot_drop, (unsigned long)s.sec_no_session, (unsigned long)s.sec_hs_start,
                (unsigned long)s.sec_hs_ok, (unsigned long)s.sec_hs_fail, (unsigned long)s.sec_resp_ok, (unsigned long)s.sec_pre_hit,
                (unsigned long)s.sec_pre_miss, secUp, secFail);
}

static void doPing(int count, int ivl) {
  if (!hasTarget) {
    Serial.println("ERR no target (t <mac>)");
    return;
  }
  if (count > NMAX) count = NMAX;
  memset(tSend, 0, sizeof(tSend));
  memset((void *)resKind, 0, sizeof(resKind));
  echoN = 0;
  tl_esp32_stats_t h0;
  tl_esp32_get_stats(&h0);
  int sendErr = 0;
  for (int i = 0; i < count; i++) {
    uint8_t b[9] = {'P'};
    uint32_t seq = (uint32_t)(i + 1);
    memcpy(b + 1, &seq, 4);
    tl_send_opt_t o = {};
    o.ack = true;
    o.retries = 3;
    o.tag = seq;
    tSend[i] = tl_now();
    if (tl_send(target, b, sizeof(b), &o) != TL_OK) sendErr++;
    uint32_t t0 = millis();
    while (millis() - t0 < (uint32_t)ivl) {
      if (tl_sec_idle() == 0) delay(1);
    }
  }
  delay(300);
  tl_esp32_stats_t h1;
  tl_esp32_get_stats(&h1);
  static uint32_t dv[NMAX], ev[NMAX];
  int nd = 0, nn = 0, no = 0, ne = 0, first = 0;
  for (int i = 0; i < count; i++) {
    if (resKind[i] == 1 + TL_R_DELIVERED) dv[nd++] = resUs[i];
    else if (resKind[i] == 1 + TL_R_NO_ACK) nn++;
    else no++;
    if (echoUs[i] && tSend[i]) ev[ne++] = echoUs[i];
  }
  (void)first;
  Serial.printf("PING sent=%d delivered=%d no_ack=%d other=%d send_err=%d echo=%d hal_tx_ok=+%lu hal_tx_fail=+%lu\n", count, nd, nn,
                no, sendErr, ne, (unsigned long)(h1.tx_ok - h0.tx_ok), (unsigned long)(h1.tx_fail - h0.tx_fail));
  printDist("DELIV", dv, nd);
  printDist("ECHO", ev, ne);
  memset(echoUs, 0, sizeof(echoUs));
}

void setup() {
  Serial.begin(115200);
  delay(300);
  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  tl_esp32_opt_t o = {};
  o.channel = CHANNEL;
  o.phymode = WIFI_PHY_MODE_11G;
  o.rate = WIFI_PHY_RATE_6M;
  tl_config_t c = {};
  c.net_id = NET_ID;
  c.cb.on_result = on_result;
  c.cb.on_recv = on_recv;
  c.cb.on_event = on_event;
  esp_err_t e = tl_esp32_start(&o, &c);
  uint8_t m[6];
  esp_wifi_get_mac(WIFI_IF_STA, m);
  Serial.printf("tl_peer start=%d mac=%02x:%02x:%02x:%02x:%02x:%02x ch=%u net=%04x\n", (int)e, m[0], m[1], m[2], m[3], m[4], m[5], CHANNEL,
                NET_ID);
}

void loop() {
  static char line[64];
  static int ln = 0;
  while (Serial.available()) {
    int ch = Serial.read();
    if (ch == '\r') continue;
    if (ch != '\n') {
      if (ln < (int)sizeof(line) - 1) line[ln++] = (char)ch;
      continue;
    }
    line[ln] = 0;
    ln = 0;
    if (line[0] == 'm') {
      uint8_t m[6];
      esp_wifi_get_mac(WIFI_IF_STA, m);
      Serial.printf("mac=%02x:%02x:%02x:%02x:%02x:%02x\n", m[0], m[1], m[2], m[3], m[4], m[5]);
      Serial.printf("ta-link %s (spec %s, wire version %d)\n", TL_LIB_VERSION, TL_SPEC_VERSION, TL_VERSION);
    } else if (line[0] == 't') {
      if (parseMac(line + 2, target)) {
        tl_peer_add(target);
        hasTarget = true;
        Serial.println("OK target");
      } else Serial.println("ERR mac");
    } else if (line[0] == 'p') {
      int n = 20, ivl = 100;
      sscanf(line + 1, "%d %d", &n, &ivl);
      doPing(n, ivl);
    } else if (line[0] == 's') {
      printStats();
    } else if (line[0] == 'k') {
      unsigned us = 800, ad = 0;
      sscanf(line + 1, "%u %u", &us, &ad);
      Serial.printf("OK tack=%u adaptive=%u r=%d\n", us, ad, (int)tl_set_tack(us, ad != 0));
    } else if (line[0] == 'z') {
      tl_clear_stats();
      rxP = echoReplied = rxOther = rxSec = rxPlain = 0;
      Serial.println("OK clear");
    } else if (line[0] == 'x') {
      if (!hasTarget) {
        Serial.println("ERR no target (t <mac>)");
      } else if (strncmp(line + 1, " off", 4) == 0) {
        Serial.printf("OK sec off r=%d\n", (int)tl_peer_set_sec(target, nullptr));
      } else if (strncmp(line + 1, " r", 2) == 0 && line[3] == 0) {
        Serial.printf("OK rekey r=%d\n", (int)tl_sec_rekey(target));
      } else {
        tl_sec_opt_t so = {};
        int tag = 8;
        char key[40] = {0};
        sscanf(line + 1, "%39s %d", key, &tag);
        if (!parseKey(key, so.key)) {
          Serial.println("ERR key (32 hex digits)");
        } else {
          so.required = true;
          so.suite = tag == 16 ? TL_SEC_SUITE_ASCON_T128 : TL_SEC_SUITE_ASCON_T64;
          so.key_id = 1;
          Serial.printf("OK sec tag=%d r=%d\n", tag, (int)tl_peer_set_sec(target, &so));
        }
      }
    }
  }
  if (tl_sec_idle() == 0) delay(1);
}
