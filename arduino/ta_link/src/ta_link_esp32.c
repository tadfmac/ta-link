/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ESP32 HAL for ta-link (working name) (spec 0.1.12, wire version 1; frame format in section 4 of draft-kodama-talink-00).
 *
 * Send: as an 802.11 action frame (vendor-specific, category 127) with esp_wifi_80211_tx.
 *   Address 1 is the destination (FF..FF if group addressed), Address 2 is our own address, Address 3 is our own
 *   address if individually addressed and FF..FF if group addressed.
 *   The body has no destination field (the ta-link header follows the identifier directly).
 * Receive: promiscuous mode by default (management frames only). exp bit5 uses the net80211 receive hook, bit1 uses ROC.
 *   The identifier is checked, and the frame is passed to tl_input together with the destination (Address 1).
 * Timer: a one-shot esp_timer. The callback runs in the esp_timer task.
 * Watchdog: a FreeRTOS timer (driven by the tick). When esp_timer time goes backwards, esp_timer timers are also
 *   delayed (this happened twice on an ESP32-C6 in a 4-hour test on 2026-12-20), so the watchdog does not rely on
 *   esp_timer. It calls the core every 50 ms, and if the time went backwards the core re-arms the timer.
 * lock: a recursive FreeRTOS mutex.
 * If transmissions keep being refused (opt.refuse_ms, default 1 s), TL_EV_TX_REFUSED is reported. The recovery
 *   (rebuild) mechanism is tl_esp32_restart_wifi. The upper layer decides when to use it (spec 8.5).
 * IRAM: receive, transmit and timer functions are placed in IRAM (disable with TL_NO_IRAM).
 */
#if defined(ESP_PLATFORM) /* the Arduino library is also built for other chips, for IEEE 802.15.4 */
#include "ta_link_esp32.h"

#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_idf_version.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "ta_link_hal.h"

/* Version and chip pinning: the receive hook (exp bit5) relies on non-public functions of the Wi-Fi driver and on
 * the position of rx_ctrl before the MAC header (ABI). It has been verified only with ESP-IDF 5.5.4 (Arduino: esp32
 * core 3.3.8, which contains IDF 5.5.4) on ESP32-C6, ESP32-S3 and ESP32-C3, so the build stops for anything else.
 * To try another version or chip, define TL_ALLOW_UNTESTED_IDF (only a warning is issued; operation is not guaranteed). */
#define TL_TESTED_IDF ESP_IDF_VERSION_VAL(5, 5, 4)
#if ESP_IDF_VERSION != TL_TESTED_IDF
#if defined(TL_ALLOW_UNTESTED_IDF)
#warning "ta-link: built with an ESP-IDF other than the verified 5.5.4 (TL_ALLOW_UNTESTED_IDF)"
#else
#error "ta-link: verified only with ESP-IDF 5.5.4 (Arduino: esp32 core 3.3.8); use it, or define TL_ALLOW_UNTESTED_IDF"
#endif
#endif
#if !defined(CONFIG_IDF_TARGET_ESP32C6) && !defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(CONFIG_IDF_TARGET_ESP32C3)
#if defined(TL_ALLOW_UNTESTED_IDF)
#warning "ta-link: built for a chip other than the verified ESP32-C6 / ESP32-S3 / ESP32-C3 (TL_ALLOW_UNTESTED_IDF)"
#else
#error "ta-link: verified only on ESP32-C6, ESP32-S3 and ESP32-C3 (the rx_ctrl offset differs by chip); define TL_ALLOW_UNTESTED_IDF to try another"
#endif
#endif

#define FC_ACTION 0xd0
#define CAT_VENDOR 127
#define MACHDR 24
#define ACT 5              /* category (1) + OI (3) + Protocol Number (1) */
#define PRE (MACHDR + ACT) /* everything before the ta-link header */
#define MAX_BODY 1400

#if !defined(TL_NO_IRAM)
#define TL_PFAST IRAM_ATTR
#else
#define TL_PFAST
#endif

/* Category, OI, and Protocol Number (spec 4.4). */
static const uint8_t TL_ACT[ACT] = {CAT_VENDOR, TL_OI_0, TL_OI_1, TL_OI_2, TL_PROTOCOL};
static const uint8_t BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

/* Experimental (exp bit5): register the receive handler for category 127 actions with a non-public function of
 * net80211 (inside the Wi-Fi driver). ESP-NOW receives its frames the same way.
 * Not declared in public headers, so it is declared here (experimental; may break with
 * another IDF version) */
/* Number of bytes back from the MAC header to rx_ctrl (wifi_pkt_rx_ctrl_t). Value read from the disassembly of the
 * ESP-NOW receive handler (ieee80211_recv_action_vendor_esp_now). Differs by chip (ABI) (experimental):
 * 92 on ESP32-C6, 48 on ESP32-S3 and ESP32-C3 */
#if defined(__XTENSA__) || defined(CONFIG_IDF_TARGET_ESP32C3)
#define TL_RX_CTRL_BACK 48
#else
#define TL_RX_CTRL_BACK 92
#endif
typedef int (*tl_action_recv_fn_t)(void *arg, void *hdr, uint8_t *body, uint8_t *end);
extern int ieee80211_recv_action_register(uint8_t category, uint8_t action, tl_action_recv_fn_t fn);
extern int ieee80211_recv_action_vendor_spec(void *arg, void *hdr, uint8_t *body, uint8_t *end);
/* Experimental: called by ESP-NOW's mt_init. Sets the power-save wake window (to check whether this enables reception) */
extern int esp_wifi_internal_configure_wake_window(uint32_t module, const void *window);
static bool s_hook_ours;
/* Test filters (tl_esp32_set_test_filter). Modify frame content just before sending and just after receiving (before passing to the core) */
static tl_esp32_txf_t s_txf;
static tl_esp32_rxf_t s_rxf;

static struct {
    tl_esp32_opt_t opt;
    uint8_t mac[6];
    SemaphoreHandle_t mtx;
    /* Experimental (TL_F_HA): record of TX order. Driver completion notifications are assumed to arrive in TX
     * order and are matched from the head. Under load, info->data in the completion notification sometimes
     * pointed to a different frame (2026-12-20) */
    SemaphoreHandle_t txmtx;
    struct { uint8_t dst[6]; uint8_t hdr[TL_HDR_LEN]; bool hw; } txq[32];
    volatile uint32_t txq_head, txq_tail; /* head is advanced by the completion side, tail by the sending side */
    esp_timer_handle_t timer;
    TimerHandle_t watch;
    tl_esp32_sniffer_t sniffer;    /* Sees all frames (channel surveys etc.). NULL = none */
    uint32_t sniff_mask;
    int64_t clk_last;
    volatile uint32_t drop_pm;
    volatile uint32_t tx_pending;  /* Accepted but not yet completed */
    volatile int64_t t_last_done;
    volatile int64_t t_oldest_pending;
    bool stall_reported;
    volatile bool down;            /* No TX or RX during a rebuild */
    volatile int64_t refuse_since; /* Time refusals started (0 = not refused) */
    volatile int64_t refuse_last;  /* Time of the last refusal */
    bool refuse_reported;
    tl_esp32_stats_t st;
} H;

/* ---- HAL functions ---- */
/* Experimental (exp bit2): send frames that request a link-layer ACK with esp_wifi_action_tx_req. The result
 * arrives as a WIFI_EVENT_ACTION_TX_STATUS event. esp_wifi_80211_tx sometimes mistook another nearby ACK for
 * ours and reported success (2026-12-21), so check whether another path behaves the same */
static SemaphoreHandle_t s_atx_mtx;
static struct { uint8_t dst[6]; uint8_t hdr[TL_HDR_LEN]; } s_atxq[32];
static volatile uint32_t s_atxq_head, s_atxq_tail;

static int atx_send(const uint8_t dst[6], const uint8_t *body, size_t len, const uint8_t *act, size_t act_len)
{
    uint8_t rb[sizeof(wifi_action_tx_req_t) + 1500];
    if (act_len > 1500) return -1;
    wifi_action_tx_req_t *r = (wifi_action_tx_req_t *)rb;
    memset(r, 0, sizeof(*r));
    r->ifx = WIFI_IF_STA;
    memcpy(r->dest_mac, dst, 6);
    r->type = WIFI_OFFCHAN_TX_REQ;
    r->channel = H.opt.channel;
    r->sec_channel = WIFI_SECOND_CHAN_NONE;
    r->wait_time_ms = 0;
    r->no_ack = false;
    r->data_len = (uint32_t)act_len;
    memcpy(r->data, act, act_len);
    xSemaphoreTake(s_atx_mtx, portMAX_DELAY);
    uint32_t qi = s_atxq_tail;
    bool qok = qi - s_atxq_head < 32;
    if (qok) {
        memcpy(s_atxq[qi % 32].dst, dst, 6);
        memcpy(s_atxq[qi % 32].hdr, body, len >= TL_HDR_LEN ? TL_HDR_LEN : len);
        __atomic_store_n(&s_atxq_tail, qi + 1, __ATOMIC_RELEASE);
    } else H.st.txq_over++;
    esp_err_t e = esp_wifi_action_tx_req(r);
    if (e != ESP_OK && qok) __atomic_store_n(&s_atxq_tail, qi, __ATOMIC_RELEASE);
    xSemaphoreGive(s_atx_mtx);
    if (e != ESP_OK) {
        H.st.atx_err++;
        return -1;
    }
    return 0;
}

static void on_atx_status(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)id;
    const wifi_event_action_tx_status_t *ev = (const wifi_event_action_tx_status_t *)data;
    if (ev->status == WIFI_ACTION_TX_DURATION_COMPLETED) return; /* On success, one more event follows TX_DONE */
    bool ok = ev->status == WIFI_ACTION_TX_DONE;
    if (ok) H.st.atx_ok++;
    else H.st.atx_fail++;
    uint32_t h = s_atxq_head;
    if (h == __atomic_load_n(&s_atxq_tail, __ATOMIC_ACQUIRE)) return;
    uint8_t dst[6], hdr[TL_HDR_LEN];
    memcpy(dst, s_atxq[h % 32].dst, 6);
    memcpy(hdr, s_atxq[h % 32].hdr, TL_HDR_LEN);
    s_atxq_head = h + 1;
    H.st.hw_status_n++;
    tl_hal_tx_status(dst, hdr, TL_HDR_LEN, ok);
}

static TL_PFAST int h_tx(void *ctx, const uint8_t dst[6], const uint8_t *body, size_t len)
{
    (void)ctx;
#if TL_PROF
    int64_t t_enter = esp_timer_get_time();
#endif
    tl_esp32_txf_t txf = s_txf;
    uint8_t fb[txf ? 288 : 1];  /* Reserve stack space only when a test filter is used */
    if (txf && len <= 250) {
        int n = txf(dst, body, len, fb, sizeof fb);
        if (n >= 0) { body = fb; len = (size_t)n; }
    }
    if (len > MAX_BODY) return -1;
    if (H.down) {
        H.st.tx_down++;
        return -1;
    }
    /* Build the frame on the caller's stack, because the core calls this outside the lock (from several tasks at once) */
    uint8_t f[PRE + 6 + len];
    size_t pre = PRE;
    memset(f, 0, MACHDR);
    f[0] = FC_ACTION;
    /* Spec 4.3: every individually addressed frame uses Address 1 as the destination (the hardware does the
     * ACK and retransmission). For HA DATA, the transmit result is reported to the core */
    bool bcast = memcmp(dst, BCAST, 6) == 0;
    bool hw = len >= TL_HDR_LEN && body[TL_OFF_TYPE] == TL_T_DATA && (body[TL_OFF_FLAGS] & TL_F_HA) && !bcast;
    memcpy(f + 4, dst, 6);
    memcpy(f + 10, H.mac, 6);
    /* Address 3: our own MAC for individually addressed frames (anything else makes driver processing longer;
     * measured on 2026-12-20), FF for group-addressed frames (the net80211 receive path does not accept
     * group-addressed frames whose Address 3 is not FF; confirmed on 2026-12-21) */
    memcpy(f + 16, bcast ? BCAST : H.mac, 6);
    memcpy(f + MACHDR, TL_ACT, ACT);
    /* The body has no destination field (the 6 bytes used up to 0.1.3 were removed) */
    memcpy(f + pre, body, len);
    /* The 802.11 sequence number (Sequence Control) is assigned randomly. This was tried on suspicion that number
     * collisions caused frames to be discarded as duplicates (2026-12-20). Letting the driver assign it gave the same
     * result, so it was not the cause of the losses. The cause was the sender mistaking another ACK for its own
     * (2026-12-21). Which method to use is not decided yet */
    bool own_seq = !H.opt.sys_seq;
    if (own_seq) {
        /* esp_random takes about 9 µs on C6, so start from a random value and increment by one */
        static uint16_t s_sc;
        if (!s_sc) s_sc = (uint16_t)(esp_random() | 1u);
        s_sc = (uint16_t)(s_sc + 1u);
        uint16_t sc = (uint16_t)((s_sc & 0x0FFF) << 4);
        f[22] = (uint8_t)sc;
        f[23] = (uint8_t)(sc >> 8);
    }
    if (hw && (H.opt.exp & 4)) return atx_send(dst, body, len, f + MACHDR, pre - MACHDR + len);
    /* The driver copies the buffer */
    /* Increment the pending count before handing the frame to the driver. If it were incremented afterwards and the
     * completion notification (Wi-Fi task) came first, the decrement would be missed, the count would stay, and a
     * stall would be reported wrongly (found on 2026-12-20) */
    if (__atomic_fetch_add(&H.tx_pending, 1, __ATOMIC_RELAXED) == 0) {
#if TL_PROF
        H.t_oldest_pending = t_enter;
#else
        H.t_oldest_pending = esp_timer_get_time();
#endif
    }
    /* Add to the TX order record, then hand to the driver. Keep both steps from interleaving with other tasks */
    xSemaphoreTake(H.txmtx, portMAX_DELAY);
    uint32_t qi = H.txq_tail;
    bool qok = qi - H.txq_head < 32;
    if (qok) {
        memcpy(H.txq[qi % 32].dst, dst, 6);
        memcpy(H.txq[qi % 32].hdr, body, len >= TL_HDR_LEN ? TL_HDR_LEN : len);
        H.txq[qi % 32].hw = hw;
        __atomic_store_n(&H.txq_tail, qi + 1, __ATOMIC_RELEASE);
    } else H.st.txq_over++;
#if TL_PROF
    int64_t ta = esp_timer_get_time();
#endif
    esp_err_t e = esp_wifi_80211_tx(WIFI_IF_STA, f, (int)(pre + len), !own_seq);
#if TL_PROF
    int64_t tb = esp_timer_get_time();
#endif
    if (e != ESP_OK && qok) __atomic_store_n(&H.txq_tail, qi, __ATOMIC_RELEASE); /* No completion notification will come, so undo */
    xSemaphoreGive(H.txmtx);
#if TL_PROF
    int64_t tc = esp_timer_get_time();
    H.st.prof_api_sum += (uint32_t)(tb - ta);
    H.st.prof_tx_sum += (uint32_t)(tc - t_enter); /* From entry until the record mutex is released */
    H.st.prof_tx_n++;
#endif
    if (e != ESP_OK) {
        __atomic_fetch_sub(&H.tx_pending, 1, __ATOMIC_RELAXED);
        H.st.tx_api_err++;
        int64_t t = esp_timer_get_time();
        if (!H.refuse_since) H.refuse_since = t;
        H.refuse_last = t;
        return -1;
    }
    H.refuse_since = 0;
    H.refuse_reported = false;
    return 0;
}

static TL_PFAST uint64_t h_now(void *ctx)
{
    (void)ctx;
    return (uint64_t)esp_timer_get_time();
}

static TL_PFAST void h_timer_set(void *ctx, uint64_t at)
{
    (void)ctx;
#if TL_PROF
    int64_t t0 = esp_timer_get_time();
#endif
    esp_timer_stop(H.timer); /* Returns ESP_ERR_INVALID_STATE if not running, which is fine */
    if (at) {
        int64_t d = (int64_t)at - esp_timer_get_time();
        if (d < 1) d = 1;
        esp_timer_start_once(H.timer, (uint64_t)d);
    }
#if TL_PROF
    H.st.prof_timer_sum += (uint32_t)(esp_timer_get_time() - t0);
    H.st.prof_timer_n++;
#endif
}

static TL_PFAST void h_lock(void *ctx)
{
    (void)ctx;
    xSemaphoreTakeRecursive(H.mtx, portMAX_DELAY);
}

static TL_PFAST void h_unlock(void *ctx)
{
    (void)ctx;
    xSemaphoreGiveRecursive(H.mtx);
}

static int h_set_channel(void *ctx, uint8_t ch)
{
    (void)ctx;
    if (esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) != ESP_OK) return -1;
    H.opt.channel = ch;
    return 0;
}

static uint8_t h_get_channel(void *ctx)
{
    (void)ctx;
    uint8_t ch = 0;
    wifi_second_chan_t sc;
    esp_wifi_get_channel(&ch, &sc);
    return ch;
}

static void h_get_mac(void *ctx, uint8_t mac[6])
{
    (void)ctx;
    memcpy(mac, H.mac, 6);
}

static uint32_t h_rand32(void *ctx)
{
    (void)ctx;
    /* A true random number while the radio is on (ta-link always runs with Wi-Fi started) */
    return esp_random();
}

static const tl_hal_t HAL = {
    NULL, h_tx, h_now, h_timer_set, h_lock, h_unlock, h_set_channel, h_get_channel, h_get_mac, MAX_BODY, h_rand32,
};

/* ---- Notifications from the driver ---- */
/* Pass a received frame to the core (through the test filter first, if any) */
static TL_PFAST void rx_in(const uint8_t src[6], const uint8_t *dst, const uint8_t *b, size_t blen, int8_t rssi, uint64_t t)
{
    if (s_rxf) {
        int n = s_rxf(src, b, blen);
        if (n < 0) { H.st.rx_test_drop++; return; }
        blen = (size_t)n;
    }
    tl_input(src, dst, b, blen, rssi, t);
}

static TL_PFAST void on_timer(void *arg)
{
    (void)arg;
    tl_timer_fire();
}

static TL_PFAST void on_promisc(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (H.down) return;
    int64_t t = esp_timer_get_time();
    tl_esp32_sniffer_t sn = H.sniffer;
    if (sn) sn(buf, type);
    if (type != WIFI_PKT_MGMT) return;
    const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
    const uint8_t *f = p->payload;
    int n = (int)p->rx_ctrl.sig_len - 4; /* Exclude FCS */
    if (n < PRE || f[0] != FC_ACTION || memcmp(f + MACHDR, TL_ACT, ACT) != 0 ||
        (memcmp(f + 4, BCAST, 6) != 0 && memcmp(f + 4, H.mac, 6) != 0)) {
        if (H.opt.other_rx) H.opt.other_rx(p);
#if TL_PROF
        H.st.prof_other_rx_n++;
        H.st.prof_other_rx_sum += (uint32_t)(esp_timer_get_time() - t);
#endif
        return;
    }
    if ((H.opt.exp & 2) && memcmp(f + 4, H.mac, 6) == 0) {
        /* Experimental (exp bit1): frames addressed to us are received by the ROC receive function. Only count them here */
        H.st.roc_seen_promisc++;
        return;
    }
    /* Destination is Address 1; the body follows the identifier directly (spec 4.2). Address 1 was checked above */
    const uint8_t *dst = f + 4;
    int pre = PRE;
    H.st.rx_frames++;
    H.st.rx_rate_last = (uint8_t)p->rx_ctrl.rate;
#if CONFIG_SOC_WIFI_HE_SUPPORT
    if (p->rx_ctrl.cur_bb_format == RX_BB_FORMAT_11B) H.st.rx_11b++;
#else
    if (p->rx_ctrl.sig_mode == 0 && p->rx_ctrl.rate < 8) H.st.rx_11b++;
#endif
    if (H.drop_pm && (esp_random() % 1000) < H.drop_pm) {
        H.st.rx_test_drop++;
        return;
    }
#if TL_PROF
    int64_t ti = esp_timer_get_time();
#endif
    rx_in(f + 10, dst, f + pre, (size_t)(n - pre), (int8_t)p->rx_ctrl.rssi, (uint64_t)t);
#if TL_PROF
    int64_t te = esp_timer_get_time();
    H.st.prof_input_sum += (uint32_t)(te - ti);
    H.st.prof_rx_sum += (uint32_t)(te - t);
    H.st.prof_rx_n++;
#endif
}

/* Experimental (exp bit5): called from the normal STA receive path (management Action frames, category 127).
 * Arguments are passed through from ieee80211_recv_action: hdr is the 802.11 MAC header, body is the action body
 * starting at the category byte, end is its end. This is not promiscuous, so only frames addressed to us and
 * group-addressed frames arrive.
 * RSSI is read assuming rx_ctrl lies 92 bytes before the MAC header, as in the ESP-NOW receive handler
 * (ieee80211_recv_action_vendor_esp_now) (experimental; the offset comes from disassembly; to be confirmed on hardware) */
static TL_PFAST int on_action_normal(void *arg, void *hdr_v, uint8_t *act, uint8_t *end)
{
    (void)arg;
    if (H.down) return 0;
    int64_t t = esp_timer_get_time();
    if (!hdr_v || !act || end <= act) return 0;
    const uint8_t *hdr = (const uint8_t *)hdr_v;
    size_t alen = (size_t)(end - act);
    /* Category, OI, and Protocol Number, then the ta-link frame. Destination is Address 1 */
    const size_t before = ACT;
    if (alen < before + TL_HDR_LEN) return 0;
    if (memcmp(act, TL_ACT, ACT) != 0) return 0;
    const uint8_t *dst = hdr + 4;
    const uint8_t *b = act + before;
    size_t blen = alen - before;
    if (memcmp(dst, H.mac, 6) != 0 && memcmp(dst, BCAST, 6) != 0) return 0;
    const wifi_pkt_rx_ctrl_t *rx = (const wifi_pkt_rx_ctrl_t *)(hdr - TL_RX_CTRL_BACK);
    H.st.rx_frames++;
    H.st.rx_rate_last = (uint8_t)rx->rate;
    if (H.drop_pm && (esp_random() % 1000) < H.drop_pm) {
        H.st.rx_test_drop++;
        return 0;
    }
#if TL_PROF
    int64_t ti = esp_timer_get_time();
#endif
    rx_in(hdr + 10, dst, b, blen, (int8_t)rx->rssi, (uint64_t)t);
#if TL_PROF
    int64_t te = esp_timer_get_time();
    H.st.prof_input_sum += (uint32_t)(te - ti);
    H.st.prof_rx_sum += (uint32_t)(te - t);
    H.st.prof_rx_n++;
#endif
    return 0;
}

/* Experimental (exp bit1): receive action frames addressed to us with the ROC (remain on channel) receive function
 * instead of promiscuous mode. To check whether they go through the driver's normal receive path, as ESP-NOW does */
static esp_timer_handle_t s_roc_timer;
static TL_PFAST int on_roc_rx(uint8_t *hdr, uint8_t *payload, size_t len, uint8_t channel)
{
    (void)channel;
    if (H.down) return 0;
    int64_t t = esp_timer_get_time();
    H.st.roc_rx_all++;
    const size_t before = ACT; /* Category, OI, and Protocol Number. Destination is Address 1 */
    if (len < before + TL_HDR_LEN || memcmp(payload, TL_ACT, ACT) != 0) return 0;
    const uint8_t *dst = hdr + 4;
    if (memcmp(dst, H.mac, 6) != 0 && memcmp(dst, BCAST, 6) != 0) return 0;
    H.st.roc_rx++;
    H.st.rx_frames++;
    rx_in(hdr + 10, dst, payload + before, len - before, 0, (uint64_t)t);
    return 0;
}

static void roc_start(void);
static void on_roc_done(uint32_t context, uint8_t op_id, wifi_roc_done_status_t status)
{
    (void)context; (void)op_id; (void)status;
    H.st.roc_done++;
    if (s_roc_timer && !H.down) esp_timer_start_once(s_roc_timer, 1);
}

static void roc_start(void)
{
    wifi_roc_req_t r;
    memset(&r, 0, sizeof(r));
    r.ifx = WIFI_IF_STA;
    r.type = WIFI_ROC_REQ;
    /* Use the current Wi-Fi channel. If the upper layer changed the channel with esp_wifi_set_channel after
     * tl_esp32_start (the mimuz-link client does this), H.opt.channel is stale, and re-arming ROC would move to
     * a different channel (found on 2026-12-21) */
    uint8_t ch = 0;
    wifi_second_chan_t sc;
    if (esp_wifi_get_channel(&ch, &sc) != ESP_OK || ch < 1 || ch > 13) ch = H.opt.channel;
    r.channel = ch;
    r.sec_channel = WIFI_SECOND_CHAN_NONE;
    r.wait_time_ms = 10000;
    r.rx_cb = on_roc_rx;
    r.done_cb = on_roc_done;
    if (esp_wifi_remain_on_channel(&r) != ESP_OK) H.st.roc_err++;
}

static void on_roc_timer(void *arg)
{
    (void)arg;
    roc_start();
}

static void on_tx_done(const esp_80211_tx_info_t *info)
{
    int64_t t = esp_timer_get_time();
    bool ok = info->tx_status == WIFI_SEND_SUCCESS;
    if (ok) H.st.tx_ok++;
    else H.st.tx_fail++;
    uint32_t pend = H.tx_pending;
    while (pend && !__atomic_compare_exchange_n(&H.tx_pending, &pend, pend - 1, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
    }
    H.t_oldest_pending = t; /* Not strictly the "oldest", but good enough to detect a stall */
    H.t_last_done = t;
    H.stall_reported = false;
    if (H.opt.tx_done) H.opt.tx_done(ok, (uint64_t)t);
    /* For HA DATA, report the link-layer ACK result to the core (spec 6.4.2) */
    uint32_t h = H.txq_head;
    if (h != __atomic_load_n(&H.txq_tail, __ATOMIC_ACQUIRE)) {
        uint8_t dst[6], hdr[TL_HDR_LEN];
        bool hw = H.txq[h % 32].hw;
        memcpy(dst, H.txq[h % 32].dst, 6);
        memcpy(hdr, H.txq[h % 32].hdr, TL_HDR_LEN);
        H.txq_head = h + 1;
        /* Check that matching works: does the notification's destination (Address 1) match the recorded destination? */
        if (info->des_addr && memcmp(info->des_addr, dst, 6) != 0) H.st.hw_status_bad++;
        if (hw) {
            H.st.hw_status_n++;
            tl_hal_tx_status(dst, hdr, TL_HDR_LEN, ok);
        }
    }
}

/* Report if transmissions were accepted but no completion arrives for a while (stall; spec 8.5) */
static void on_watch(TimerHandle_t xt)
{
    (void)xt;
    int64_t t = esp_timer_get_time();
    if (H.clk_last && t < H.clk_last) {
        uint64_t back = (uint64_t)(H.clk_last - t);
        H.st.clock_back++;
        if (back > H.st.clock_back_max_us) H.st.clock_back_max_us = back;
        H.st.clock_before_us = (uint64_t)H.clk_last;
        H.st.clock_after_us = (uint64_t)t;
    }
    H.clk_last = t;
    (void)tl_now(); /* If the time went backwards, the core notices and re-arms the timer */
    /* Transmissions keep being refused: the span from the first to the last refusal exceeds refuse_ms, with no transmission accepted in between */
    int64_t rs = H.refuse_since;
    if (rs && !H.refuse_reported && H.refuse_last - rs >= (int64_t)H.opt.refuse_ms * 1000) {
        H.refuse_reported = true;
        H.st.refuse_events++;
        uint32_t ms = (uint32_t)((H.refuse_last - rs) / 1000);
        tl_hal_event(TL_EV_TX_REFUSED, &ms);
    }
    if (!H.tx_pending || H.stall_reported) return;
    int64_t age = esp_timer_get_time() - H.t_oldest_pending;
    if (age > (int64_t)H.opt.stall_ms * 1000) {
        H.stall_reported = true;
        H.st.stall_events++;
        tl_hal_event(TL_EV_STALL_SUSPECTED, NULL);
    }
}

/* Radio setup (receive method, TX completion notification, rate). Lost when Wi-Fi is stopped and restarted, so tl_esp32_rearm does it again */
static esp_err_t radio_setup(uint8_t ch)
{
    esp_err_t e;
    wifi_promiscuous_filter_t flt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | H.sniff_mask};
    if ((e = esp_wifi_set_promiscuous_filter(&flt)) != ESP_OK) return e;
    if ((e = esp_wifi_set_promiscuous_rx_cb(on_promisc)) != ESP_OK) return e;
    if ((e = esp_wifi_register_80211_tx_cb(on_tx_done)) != ESP_OK) return e;
    /* Experimental (exp bit4): do not enable promiscuous mode; receive only with the ROC receive function.
     * Experimental (exp bit5): use neither promiscuous mode nor ROC; receive through the normal STA receive path
     * (net80211 category 127) */
    if ((e = esp_wifi_set_promiscuous(!(H.opt.exp & (16 | 32)))) != ESP_OK) return e;
    if (ch && (e = esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE)) != ESP_OK) return e;
    /* TX rate. On S3, esp_wifi_config_80211_tx returns ESP_OK but has no effect, and frames are still sent at
     * 1 Mbps (11b). The older esp_wifi_config_80211_tx_rate works (IDF v5.5.4; confirmed from receiver logs on
     * 2026-12-20). On C6 the newer one works. Call both, the newer one last (both are called after Wi-Fi is started;
     * the documentation says "before start", but with Wi-Fi stopped both chips returned ESP_FAIL) */
    H.st.rate_api_err = 0;
    if (esp_wifi_config_80211_tx_rate(WIFI_IF_STA, H.opt.rate) != ESP_OK) H.st.rate_api_err |= 1;
    wifi_tx_rate_config_t rc;
    memset(&rc, 0, sizeof(rc));
    rc.phymode = H.opt.phymode;
    rc.rate = H.opt.rate;
    e = esp_wifi_config_80211_tx(WIFI_IF_STA, &rc);
    if (e != ESP_OK) H.st.rate_api_err |= 2;
    return e;
}

/* ---- Public functions ---- */
esp_err_t tl_esp32_rearm(void)
{
    if (!H.mtx) return ESP_ERR_INVALID_STATE;
    H.tx_pending = 0; /* Completions for transmissions on the stopped Wi-Fi will never come */
    H.txq_head = H.txq_tail; /* Also discard the TX order record */
    H.stall_reported = false;
    H.refuse_since = 0;
    H.refuse_reported = false;
    esp_err_t e = radio_setup(0);
    H.down = false;
    return e;
}

void tl_esp32_pause(bool pause)
{
    if (!H.mtx) return;
    /* Switched inside the core lock, so no transmission is in progress after the switch */
    xSemaphoreTakeRecursive(H.mtx, portMAX_DELAY);
    H.down = pause;
    xSemaphoreGiveRecursive(H.mtx);
}

esp_err_t tl_esp32_restart_wifi(bool full)
{
    if (!H.mtx) return ESP_ERR_INVALID_STATE;
    uint8_t ch = 0;
    wifi_second_chan_t sc;
    esp_wifi_get_channel(&ch, &sc);
    tl_esp32_pause(true);
    H.st.restarts++;
    H.st.heap_before = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    esp_err_t e = esp_wifi_stop();
    if (full && e == ESP_OK) {
        if ((e = esp_wifi_deinit()) == ESP_OK) {
            wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
            if ((e = esp_wifi_init(&ic)) == ESP_OK) {
                esp_wifi_set_storage(WIFI_STORAGE_RAM);
                e = esp_wifi_set_mode(WIFI_MODE_STA);
            }
        }
    }
    if (e == ESP_OK) e = esp_wifi_start();
    if (e == ESP_OK) {
        esp_wifi_set_ps(WIFI_PS_NONE);
        H.tx_pending = 0;
        H.txq_head = H.txq_tail;
        H.stall_reported = false;
        H.refuse_since = 0;
        H.refuse_reported = false;
        e = radio_setup(ch);
        if (e == ESP_OK) H.down = false;
    }
    H.st.heap_after = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (e != ESP_OK) H.st.restart_fail++;
    return e;
}

esp_err_t tl_esp32_set_sniffer(tl_esp32_sniffer_t cb, uint32_t filter_mask)
{
    if (!H.mtx) return ESP_ERR_INVALID_STATE;
    H.sniffer = cb;
    H.sniff_mask = cb ? filter_mask : 0;
    wifi_promiscuous_filter_t flt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | H.sniff_mask};
    return esp_wifi_set_promiscuous_filter(&flt);
}

esp_err_t tl_esp32_start(const tl_esp32_opt_t *opt, const tl_config_t *cfg)
{
    if (!opt || !cfg || opt->channel < 1 || opt->channel > 13) return ESP_ERR_INVALID_ARG;
    memset(&H, 0, sizeof(H));
    H.opt = *opt;
    if (!H.opt.stall_ms) H.opt.stall_ms = 200;
    if (!H.opt.refuse_ms) H.opt.refuse_ms = 1000;
    H.mtx = xSemaphoreCreateRecursiveMutex();
    if (!H.txmtx) H.txmtx = xSemaphoreCreateMutex();
    if (!H.mtx) return ESP_ERR_NO_MEM;
    esp_err_t e = esp_wifi_get_mac(WIFI_IF_STA, H.mac);
    if (e != ESP_OK) return e;

    esp_timer_create_args_t ta = {.callback = on_timer, .name = "tl"};
    if ((e = esp_timer_create(&ta, &H.timer)) != ESP_OK) return e;
    H.watch = xTimerCreate("tl_watch", pdMS_TO_TICKS(50) ? pdMS_TO_TICKS(50) : 1, pdTRUE, NULL, on_watch);
    if (!H.watch) return ESP_ERR_NO_MEM;

    if ((e = radio_setup(opt->channel)) != ESP_OK) return e;

    if (tl_init(cfg, &HAL) != TL_OK) return ESP_FAIL;
    /* Experimental (exp bit5): replace the category 127 receive handler with ours. Restore the original when turned off */
    if (H.opt.exp & 32) {
        uint32_t ww = 0xffff;
        esp_wifi_internal_configure_wake_window(1, &ww);
        if (ieee80211_recv_action_register(127, 0, on_action_normal) != 0) return ESP_FAIL;
        s_hook_ours = true;
    } else if (s_hook_ours) {
        ieee80211_recv_action_register(127, 0, ieee80211_recv_action_vendor_spec);
        s_hook_ours = false;
    }
    xTimerStart(H.watch, portMAX_DELAY);
    if ((H.opt.exp & 4) && !(H.opt.exp & 32)) {
        if (!s_atx_mtx) s_atx_mtx = xSemaphoreCreateMutex();
        s_atxq_head = s_atxq_tail = 0;
        esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_ACTION_TX_STATUS, on_atx_status, NULL);
    }
    if (H.opt.exp & 2) {
        if (!s_roc_timer) {
            esp_timer_create_args_t rt = {.callback = on_roc_timer, .name = "tl_roc"};
            esp_timer_create(&rt, &s_roc_timer);
        }
        roc_start();
    }
    return ESP_OK;
}

void tl_esp32_set_test_filter(tl_esp32_txf_t tx, tl_esp32_rxf_t rx) { s_txf = tx; s_rxf = rx; }
void tl_esp32_test_drop(uint32_t pm) { H.drop_pm = pm > 1000 ? 1000 : pm; }

void tl_esp32_get_stats(tl_esp32_stats_t *out)
{
    if (out) *out = H.st;
}
#endif /* ESP_PLATFORM */
