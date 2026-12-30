/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link over IEEE 802.15.4 on EFR32MG24, with RAIL and FreeRTOS (Arduino: Silicon Labs core, stack "BLE (Silabs)").
 */
#include "ta_link_154_port.h"

#if defined(TL_154_EFR32)

#include <string.h>

#include "FreeRTOS.h"
#include "em_device.h"
#include "em_system.h"
#include "rail.h"
#include "rail_ieee802154.h"
#include "semphr.h"
#include "sl_power_manager.h"
#include "sl_sleeptimer.h"
#include "sl_status.h"
#include "task.h"

RAIL_TxPowerConfig_t *sl_rail_util_pa_get_tx_power_config_2p4ghz(void);

#define POWER_DEFAULT_DDBM (-20)
#define TASK_STACK_WORDS 1536
#define LACK_US 700u      /* from the reception of a frame until our L-ACK has left at the latest */
#define LACK_AFTER_US 200u /* wait after our L-ACK before the channel is checked */

static const char *g_err = "";
static bool g_started;
static TaskHandle_t g_task;
static SemaphoreHandle_t g_mx;
static RAIL_Handle_t g_rail;
static RAIL_Config_t g_cfg;
__ALIGNED(4) static uint8_t g_fifo[256];
static RAIL_CsmaConfig_t g_csma = RAIL_CSMA_CONFIG_SINGLE_CCA;
static volatile bool g_wait_ack, g_on_air;
static uint8_t g_chan;
static uint32_t g_rnd;
static sl_sleeptimer_timer_handle_t g_tm;

#if defined(ARDUINO_SILABS_STACK_BLE_SILABS)
/* The Arduino core starts its Bluetooth stack before setup(), and that stack owns the radio. With the linker option
 * --wrap=sl_bt_rtos_init this function is called instead. */
static bool g_bt_off;
sl_status_t __wrap_sl_bt_rtos_init(void);
sl_status_t __wrap_sl_bt_rtos_init(void)
{
    g_bt_off = true;
    return SL_STATUS_OK;
}
#endif

uint64_t tl_154_p_now(void)
{
    static uint32_t hi, last;
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    uint32_t t = RAIL_GetTime(); /* 32 bits; called at least every 50 ms */
    if (t < last) hi++;
    last = t;
    uint64_t r = ((uint64_t)hi << 32) | t;
    __set_PRIMASK(m);
    return r;
}
uint32_t tl_154_p_rand(void) /* xorshift, seeded from the radio's noise */
{
    taskENTER_CRITICAL();
    uint32_t x = g_rnd;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rnd = x;
    taskEXIT_CRITICAL();
    return x;
}
void tl_154_p_lock(void) { xSemaphoreTakeRecursive(g_mx, portMAX_DELAY); }
void tl_154_p_unlock(void) { xSemaphoreGiveRecursive(g_mx); }
void tl_154_p_enter(void) { taskENTER_CRITICAL(); }
void tl_154_p_exit(void) { taskEXIT_CRITICAL(); }
void tl_154_p_wake(void)
{
    if (g_task && xTaskGetCurrentTaskHandle() != g_task) xTaskNotifyGive(g_task);
}
static void wake_isr(void)
{
    BaseType_t w = pdFALSE;
    if (g_task) vTaskNotifyGiveFromISR(g_task, &w);
    portYIELD_FROM_ISR(w);
}

bool tl_154_p_tx(const uint8_t *f, bool lack)
{
    g_wait_ack = lack;
    g_on_air = true;
    RAIL_WriteTxFifo(g_rail, f, f[0] - 1u, true);
    if (RAIL_StartCcaCsmaTx(g_rail, g_chan, lack ? RAIL_TX_OPTION_WAIT_FOR_ACK : RAIL_TX_OPTIONS_DEFAULT, &g_csma, NULL)
        == RAIL_STATUS_NO_ERROR) return true;
    g_on_air = false;
    return false;
}
bool tl_154_p_channel(uint8_t ch)
{
    RAIL_Idle(g_rail, RAIL_IDLE_ABORT, true);
    g_chan = ch;
    return RAIL_StartRx(g_rail, ch, NULL) == RAIL_STATUS_NO_ERROR;
}

static void end_tx(tl_154_txev_t e, uint64_t t)
{
    if (!g_on_air) return;
    g_on_air = false;
    tl_154_isr_tx(e, t);
}
static void on_rx(RAIL_Handle_t h, uint64_t t)
{
    RAIL_RxPacketInfo_t in;
    RAIL_RxPacketDetails_t d;
    uint8_t f[TL_154_FRAME_MAX];
    RAIL_RxPacketHandle_t ph = RAIL_GetRxPacketInfo(h, RAIL_RX_PACKET_HANDLE_NEWEST, &in);
    if (ph == RAIL_RX_PACKET_HANDLE_INVALID || in.packetStatus != RAIL_RX_PACKET_READY_SUCCESS) return;
    if (in.packetBytes < 4 || in.packetBytes > sizeof(f) - 2) return;
    RAIL_CopyRxPacket(f, &in);
    bool ok = RAIL_GetRxPacketDetailsAlt(h, ph, &d) == RAIL_STATUS_NO_ERROR;
    if ((f[1] & 7) == 2) { /* L-ACK */
        if (ok && d.isAck && g_wait_ack) end_tx(TL_154_TX_OK, t);
        return;
    }
    if (f[1] & 0x20) tl_154_isr_hold(t + LACK_US); /* reported before our L-ACK leaves */
    tl_154_isr_rx(f, (uint8_t)in.packetBytes, ok ? d.rssi : -128, t);
}
static void on_events(RAIL_Handle_t h, RAIL_Events_t ev)
{
    uint64_t t = tl_154_p_now();
    if ((ev & RAIL_EVENT_TX_PACKET_SENT) && !g_wait_ack) end_tx(TL_154_TX_OK, t);
    if (ev & RAIL_EVENT_RX_PACKET_RECEIVED) on_rx(h, t);
    if (ev & RAIL_EVENT_RX_ACK_TIMEOUT) end_tx(TL_154_TX_NOACK, t);
    if (ev & RAIL_EVENT_TX_CHANNEL_BUSY) end_tx(TL_154_TX_BUSY, t);
    if (ev & (RAIL_EVENT_TX_ABORTED | RAIL_EVENT_TX_BLOCKED | RAIL_EVENT_TX_UNDERFLOW)) end_tx(TL_154_TX_ABORT, t);
    if (ev & RAIL_EVENTS_TXACK_COMPLETION) tl_154_isr_hold(t + LACK_AFTER_US);
    if (ev & RAIL_EVENT_CAL_NEEDED) RAIL_Calibrate(h, NULL, RAIL_CAL_ALL_PENDING);
    wake_isr();
}

static void alarm_cb(sl_sleeptimer_timer_handle_t *h, void *d) { (void)h; (void)d; wake_isr(); }

static void task(void *a)
{
    (void)a;
    for (;;) {
        uint64_t at = tl_154_poll(), t = tl_154_p_now();
        if (at && at <= t + 40) continue;
        if (at) {
            uint64_t tk = (at - t) * sl_sleeptimer_get_timer_frequency() / 1000000u;
            sl_sleeptimer_stop_timer(&g_tm);
            sl_sleeptimer_start_timer(&g_tm, tk > 0xFFFFFFu ? 0xFFFFFFu : tk ? (uint32_t)tk : 1u, alarm_cb, NULL, 0, 0);
        }
        if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50))) tl_now();
    }
}

#define TRY(x) do { if ((uint32_t)(x) != 0) { g_err = #x; return TL_ERR_STATE; } } while (0)

static tl_err_t radio_start(const tl_154_opt_t *o, uint16_t pan)
{
    uint64_t id = SYSTEM_GetUnique();
    uint8_t m[6] = {(uint8_t)(id >> 56), (uint8_t)(id >> 48), (uint8_t)(id >> 40), (uint8_t)(id >> 16), (uint8_t)(id >> 8), (uint8_t)id};
    uint8_t ext[8];
    if (o->mac) memcpy(m, o->mac, 6);
    else if (((id >> 24) & 0xFFFF) != 0xFFFE) { g_err = "the chip has no 48-bit address: set opt.mac"; return TL_ERR_STATE; }
    tl_154_set_mac(m, ext);
    sl_power_manager_add_em_requirement(SL_POWER_MANAGER_EM1); /* keep the radio clocked */
    if (!g_rail) {
        g_cfg.eventsCallback = on_events;
        g_rail = RAIL_Init(&g_cfg, NULL);
    }
    if (!g_rail) { g_err = "RAIL_Init"; return TL_ERR_STATE; }
    if (RAIL_SetTxFifo(g_rail, g_fifo, 0, sizeof(g_fifo)) != sizeof(g_fifo)) { g_err = "RAIL_SetTxFifo"; return TL_ERR_STATE; }
    TRY(RAIL_ConfigCal(g_rail, RAIL_CAL_ALL));
    TRY(RAIL_IEEE802154_Config2p4GHzRadio(g_rail));
    static RAIL_IEEE802154_Config_t c;
    c.ackConfig.enable = true;
    c.ackConfig.ackTimeout = 672;
    c.ackConfig.rxTransitions.success = c.ackConfig.rxTransitions.error = RAIL_RF_STATE_RX;
    c.ackConfig.txTransitions.success = c.ackConfig.txTransitions.error = RAIL_RF_STATE_RX;
    c.timings.idleToRx = 100;
    c.timings.txToRx = 192 - 10;
    c.timings.idleToTx = 100;
    c.timings.rxToTx = 192;
    c.framesMask = RAIL_IEEE802154_ACCEPT_STANDARD_FRAMES;
    TRY(RAIL_IEEE802154_Init(g_rail, &c));
    TRY(RAIL_IEEE802154_SetPanId(g_rail, pan, 0));
    TRY(RAIL_IEEE802154_SetLongAddress(g_rail, ext, 0));
    /* Without this the epoch could be the same after a restart */
    if (RAIL_GetRadioEntropy(g_rail, (uint8_t *)&g_rnd, sizeof(g_rnd)) != sizeof(g_rnd)) g_rnd ^= (uint32_t)id ^ RAIL_GetTime();
    if (!g_rnd) g_rnd = 1;
    TRY(RAIL_ConfigEvents(g_rail, RAIL_EVENTS_ALL, RAIL_EVENT_RX_PACKET_RECEIVED | RAIL_EVENT_RX_ACK_TIMEOUT | RAIL_EVENTS_TX_COMPLETION |
                          RAIL_EVENTS_TXACK_COMPLETION | RAIL_EVENT_CAL_NEEDED));
    RAIL_TxPower_t p = o->tx_power_ddbm ? o->tx_power_ddbm : POWER_DEFAULT_DDBM;
    RAIL_TxPowerConfig_t pa = *sl_rail_util_pa_get_tx_power_config_2p4ghz();
    pa.mode = RAIL_TX_POWER_MODE_2P4GIG_HP;
    TRY(RAIL_ConfigTxPower(g_rail, &pa));
    TRY(RAIL_SetTxPowerDbm(g_rail, p));
    if (RAIL_GetTxPowerDbm(g_rail) > p + 1) { g_err = "output power above the requested one"; return TL_ERR_STATE; }
    g_csma.ccaThreshold = o->cca_dbm ? o->cca_dbm : -75;
    g_chan = o->channel;
    TRY(RAIL_StartRx(g_rail, g_chan, NULL));
    return TL_OK;
}

tl_err_t tl_154_start(const tl_154_opt_t *opt, const tl_config_t *cfg)
{
    static StackType_t stack[TASK_STACK_WORDS];
    static StaticTask_t tcb;
    if (!cfg) return TL_ERR_ARG;
    if (g_started) { g_err = "already started"; return TL_ERR_STATE; }
#if defined(ARDUINO_SILABS_STACK_BLE_SILABS)
    if (!g_bt_off) { g_err = "the Bluetooth stack runs: link with -Wl,--wrap=sl_bt_rtos_init"; return TL_ERR_STATE; }
#endif
    tl_config_t c = *cfg;
    tl_err_t e = tl_154_prepare(opt, &c);
    if (e != TL_OK) { g_err = "options"; return e; }
    if (!g_mx) g_mx = xSemaphoreCreateRecursiveMutex();
    if (!g_mx) { g_err = "memory"; return TL_ERR_STATE; }
    if ((e = radio_start(opt, c.net_id)) != TL_OK) return e;
    if ((e = tl_154_core_start(&c, opt->channel)) != TL_OK) { g_err = "tl_init"; return e; }
    g_task = xTaskCreateStatic(task, "tl154", TASK_STACK_WORDS, NULL, configMAX_PRIORITIES - 2, stack, &tcb);
    g_err = "";
    g_started = true;
    return TL_OK;
}
const char *tl_154_error(void) { return g_err; }
int16_t tl_154_tx_power_ddbm(void) { return g_rail ? (int16_t)RAIL_GetTxPowerDbm(g_rail) : 0; }

#endif /* TL_154_EFR32 */
