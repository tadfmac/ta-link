/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link over IEEE 802.15.4 on ESP32-C6, with the published driver API (esp_ieee802154.h).
 */
#include "ta_link_154_port.h"

#if defined(TL_154_ESP32)

#include <string.h>

#include "esp_ieee802154.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define POWER_DEFAULT_DBM 0
#define TASK_STACK 6144

static const char *g_err = "";
static bool g_started;
static TaskHandle_t g_task;
static SemaphoreHandle_t g_mx;
static esp_timer_handle_t g_tm;
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t g_air[TL_154_FRAME_MAX]; /* the driver reads the frame while it is transmitted */

uint64_t tl_154_p_now(void) { return (uint64_t)esp_timer_get_time(); }
uint32_t tl_154_p_rand(void) { return esp_random(); }
void tl_154_p_lock(void) { xSemaphoreTakeRecursive(g_mx, portMAX_DELAY); }
void tl_154_p_unlock(void) { xSemaphoreGiveRecursive(g_mx); }
void tl_154_p_enter(void) { portENTER_CRITICAL(&g_mux); }
void tl_154_p_exit(void) { portEXIT_CRITICAL(&g_mux); }
void tl_154_p_wake(void)
{
    if (g_task && xTaskGetCurrentTaskHandle() != g_task) xTaskNotifyGive(g_task);
}
bool tl_154_p_tx(const uint8_t *f, bool lack)
{
    (void)lack; /* the driver reads the AR bit */
    memcpy(g_air, f, f[0] - 1u);
    return esp_ieee802154_transmit(g_air, true) == ESP_OK;
}
bool tl_154_p_channel(uint8_t ch) { return esp_ieee802154_set_channel(ch) == ESP_OK && esp_ieee802154_receive() == ESP_OK; }

static TL_154_ISR void wake_isr(void)
{
    BaseType_t w = pdFALSE;
    if (g_task) vTaskNotifyGiveFromISR(g_task, &w);
    portYIELD_FROM_ISR(w);
}
/* Reported after the L-ACK has left, so a T-ACK can follow at once */
static TL_154_ISR void cb_rx(uint8_t *f, esp_ieee802154_frame_info_t *info)
{
    if (f[0] >= 2) tl_154_isr_rx(f, (uint8_t)(f[0] - 1), info->rssi, (uint64_t)esp_timer_get_time());
    esp_ieee802154_receive_handle_done(f);
    wake_isr();
}
static TL_154_ISR void cb_tx(const uint8_t *f, const uint8_t *ack, esp_ieee802154_frame_info_t *info)
{
    (void)f; (void)info;
    tl_154_isr_tx(TL_154_TX_OK, (uint64_t)esp_timer_get_time());
    if (ack) esp_ieee802154_receive_handle_done(ack);
    wake_isr();
}
static TL_154_ISR void cb_fail(const uint8_t *f, esp_ieee802154_tx_error_t e)
{
    (void)f;
    tl_154_isr_tx(e == ESP_IEEE802154_TX_ERR_CCA_BUSY ? TL_154_TX_BUSY
                  : e == ESP_IEEE802154_TX_ERR_NO_ACK || e == ESP_IEEE802154_TX_ERR_INVALID_ACK ? TL_154_TX_NOACK : TL_154_TX_ABORT,
                  (uint64_t)esp_timer_get_time());
    wake_isr();
}
/* The driver calls these without checking for NULL */
static TL_154_ISR void cb_none(void) {}
static TL_154_ISR void cb_none_tx(uint8_t *f) { (void)f; }
static TL_154_ISR void cb_none_ed(int8_t p) { (void)p; }

static void alarm_cb(void *a) { (void)a; xTaskNotifyGive(g_task); }

static void task(void *a)
{
    (void)a;
    for (;;) {
        uint64_t at = tl_154_poll(), t = tl_154_p_now();
        if (at && at <= t + 40) continue;
        if (at) {
            esp_timer_stop(g_tm);
            esp_timer_start_once(g_tm, at - t);
        }
        /* The tick does not depend on esp_timer: the core also notices when that clock went back (spec 8.1) */
        if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50))) tl_now();
    }
}

#define TRY(x) do { if ((x) != ESP_OK) { g_err = #x; return TL_ERR_STATE; } } while (0)

static tl_err_t radio_start(const tl_154_opt_t *o, uint16_t pan)
{
    uint8_t m[8], ext[8];
    if (o->mac) memcpy(m, o->mac, 6);
    else TRY(esp_read_mac(m, ESP_MAC_WIFI_STA)); /* the same link address as over 802.11 */
    tl_154_set_mac(m, ext);
    esp_ieee802154_event_cb_list_t c;
    memset(&c, 0, sizeof(c));
    c.rx_done_cb = cb_rx;
    c.tx_done_cb = cb_tx;
    c.tx_failed_cb = cb_fail;
    c.rx_sfd_done_cb = cb_none;
    c.tx_sfd_done_cb = cb_none_tx;
    c.ed_done_cb = cb_none_ed;
    TRY(esp_ieee802154_event_callback_list_register(c));
    TRY(esp_ieee802154_enable());
    TRY(esp_ieee802154_set_channel(o->channel));
    /* The driver takes whole dBm: round down */
    int p = o->tx_power_ddbm;
    TRY(esp_ieee802154_set_txpower((int8_t)(p == 0 ? POWER_DEFAULT_DBM : p > 0 ? p / 10 : -((9 - p) / 10))));
    TRY(esp_ieee802154_set_cca_threshold(o->cca_dbm ? o->cca_dbm : -75)); /* the driver's own default may be higher than the standard allows */
    TRY(esp_ieee802154_set_panid(pan));
    TRY(esp_ieee802154_set_short_address(0xFFFE)); /* none */
    TRY(esp_ieee802154_set_extended_address(ext));
    TRY(esp_ieee802154_set_promiscuous(false));
    TRY(esp_ieee802154_set_coordinator(false));
    TRY(esp_ieee802154_set_rx_when_idle(true));
    TRY(esp_ieee802154_receive());
    return TL_OK;
}

tl_err_t tl_154_start(const tl_154_opt_t *opt, const tl_config_t *cfg)
{
    static StackType_t stack[TASK_STACK];
    static StaticTask_t tcb;
    if (!cfg) return TL_ERR_ARG;
    if (g_started) { g_err = "already started"; return TL_ERR_STATE; }
    tl_config_t c = *cfg;
    tl_err_t e = tl_154_prepare(opt, &c);
    if (e != TL_OK) { g_err = "options"; return e; }
    if (!g_mx) g_mx = xSemaphoreCreateRecursiveMutex();
    const esp_timer_create_args_t a = {.callback = alarm_cb, .name = "tl154"};
    if (!g_mx || (!g_tm && esp_timer_create(&a, &g_tm) != ESP_OK)) { g_err = "memory"; return TL_ERR_STATE; }
    if ((e = radio_start(opt, c.net_id)) != TL_OK) return e;
    if ((e = tl_154_core_start(&c, opt->channel)) != TL_OK) { g_err = "tl_init"; return e; }
    g_task = xTaskCreateStatic(task, "tl154", TASK_STACK, NULL, configMAX_PRIORITIES - 2, stack, &tcb);
    g_err = "";
    g_started = true;
    return TL_OK;
}
const char *tl_154_error(void) { return g_err; }
int16_t tl_154_tx_power_ddbm(void) { return (int16_t)(esp_ieee802154_get_txpower() * 10); }

#endif /* TL_154_ESP32 */
