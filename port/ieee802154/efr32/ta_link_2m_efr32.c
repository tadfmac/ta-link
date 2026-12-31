/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link at 2 Mbit/s on EFR32MG24, with RAIL and FreeRTOS (Arduino: Silicon Labs core, stack "BLE (Silabs)").
 * RAIL cannot parse this frame format: the octets are taken from the FIFO, and the software ends the reception.
 */
#include "ta_link_154_port.h"

#if defined(TL_154_EFR32_2M)

#pragma GCC optimize("O2") /* Arduino compiles for size */

#include <string.h>

#include "FreeRTOS.h"
#include "em_cmu.h"
#include "em_device.h"
#include "em_system.h"
#include "rail.h"
#include "rail_ble.h"
#include "semphr.h"
#include "sl_power_manager.h"
#include "sl_status.h"
#include "ta_link_2m_codec.h"
#include "task.h"

RAIL_TxPowerConfig_t *sl_rail_util_pa_get_tx_power_config_2p4ghz(void);

#define POWER_DEFAULT_DDBM (-20)
#define TASK_STACK_WORDS 1536
#define RX_LEN 1000u  /* longer than any frame */
#define TAIL 16u      /* the last octets of a frame, 64 us, processed at its end */
#define CAL_US 1000000u /* the receiver is calibrated at a channel change and then this often */
#define RX_OPT (RAIL_RX_OPTION_IGNORE_CRC_ERRORS | RAIL_RX_OPTION_STORE_CRC)
#define RX_SKIP (RAIL_RX_OPTION_SKIP_DC_CAL | RAIL_RX_OPTION_SKIP_SYNTH_CAL)
#define READY_US 300u /* the receiver is ready to check the channel within this time */

static const char *g_err = "";
static bool g_started;
static TaskHandle_t g_task;
static SemaphoreHandle_t g_mx;
static RAIL_Handle_t g_rail;
static RAIL_Config_t g_cfg;
__ALIGNED(4) static uint8_t g_fifo[512];
static uint8_t g_rxb[TL_2M_PSDU_MAX + 5], g_txb[TL_2M_PSDU_MAX + 5];
static uint8_t g_have; /* octets of the PSDU processed so far */
static uint16_t g_crc;
static volatile uint8_t g_want; /* octets of the PSDU awaited, 0: the length octet is awaited */
static volatile bool g_txing;
static volatile bool g_turn; /* the radio stays idle after a DATA frame: the T-ACK follows at once */
static uint16_t g_chan; /* channel of the RAIL table: 2402 + 2 n MHz */
static int g_cca = -75, g_rssi;
static uint32_t g_rnd, g_cal_at;
static bool g_cal_due = true, g_cal_on = true;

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

TL_154_ISR uint64_t tl_154_p_now(void)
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
uint32_t tl_154_p_rand(void)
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
TL_154_ISR void tl_154_p_lock(void) { xSemaphoreTakeRecursive(g_mx, portMAX_DELAY); }
TL_154_ISR void tl_154_p_unlock(void) { xSemaphoreGiveRecursive(g_mx); }
TL_154_ISR void tl_154_p_enter(void) { taskENTER_CRITICAL(); }
TL_154_ISR void tl_154_p_exit(void) { taskEXIT_CRITICAL(); }
TL_154_ISR void tl_154_p_wake(void)
{
    if (g_task && xTaskGetCurrentTaskHandle() != g_task) xTaskNotifyGive(g_task);
}
TL_154_ISR static void wake_isr(void)
{
    BaseType_t w = pdFALSE;
    if (g_task) vTaskNotifyGiveFromISR(g_task, &w);
    portYIELD_FROM_ISR(w);
}

/* ---- Radio ---- */
TL_154_ISR static void set_cal(bool on)
{
    RAIL_ConfigRxOptions(g_rail, RX_SKIP, on ? RAIL_RX_OPTIONS_NONE : RX_SKIP);
    g_cal_on = on;
}
/* Receives, or prepares the next reception when the radio returns to it by itself after a transmission (started).
 * The FIFO may be reset only while the radio is idle: RAIL stops with an assertion if a frame arrives at that moment. After
 * a transmission it is empty: it was reset before the T-ACK, or no octet had come before the DATA frame */
TL_154_ISR static void listen(bool started)
{
    g_want = 0;
    if (!started) {
        RAIL_Idle(g_rail, RAIL_IDLE_ABORT, true);
        RAIL_ResetFifo(g_rail, false, true);
        /* Without the calibrations the receiver is ready 60 us after a transmission, not 140 us */
        uint32_t t = RAIL_GetTime();
        bool cal = g_cal_due || t - g_cal_at > CAL_US;
        if (cal != g_cal_on) set_cal(cal);
        if (cal) g_cal_at = t;
        g_cal_due = false;
    }
    RAIL_SetFixedLength(g_rail, RX_LEN);
    RAIL_SetRxFifoThreshold(g_rail, 0); /* reports the first octet */
    if (!started) RAIL_StartRx(g_rail, g_chan, NULL);
}
TL_154_ISR static void turn_over(void)
{
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    if (g_turn) {
        g_turn = false;
        listen(false);
    }
    __set_PRIMASK(m);
}
TL_154_ISR bool tl_154_p_tx(const uint8_t *f, bool now)
{
    uint32_t t0 = RAIL_GetTime();
    if (g_turn && !now) turn_over();
    for (;;) {
        uint32_t m = __get_PRIMASK();
        __disable_irq();
        RAIL_RadioState_t s = RAIL_GetRadioState(g_rail);
        bool frame = g_want || s == RAIL_RF_STATE_RX_ACTIVE, go = now && !frame && !g_txing;
        if (!go && !g_txing && (frame || s == RAIL_RF_STATE_RX)) {
            int v = frame ? 0 : RAIL_GetRssi(g_rail, false); /* quarter dBm */
            if (v != RAIL_RSSI_INVALID) {
                go = !frame && v < g_cca * 4;
                if (!go) {
                    __set_PRIMASK(m);
                    tl_154_isr_tx(TL_154_TX_BUSY, tl_154_p_now());
                    return true;
                }
            }
        }
        if (go) {
            g_txing = true;
            g_turn = false;
            if (now) { /* after a reception */
                RAIL_Idle(g_rail, RAIL_IDLE_ABORT, true);
                RAIL_ResetFifo(g_rail, false, true);
            }
            if (g_cal_on) set_cal(false); /* for the reception that follows by itself */
            RAIL_SetFixedLength(g_rail, f[0] + 1u);
            RAIL_WriteTxFifo(g_rail, f, 1, true); /* the length; the rest follows while the transmitter starts */
            bool ok = RAIL_StartTx(g_rail, g_chan, RAIL_TX_OPTION_REMOVE_CRC, NULL) == RAIL_STATUS_NO_ERROR;
            tl_2m_seal(g_txb, f);
            if (ok) RAIL_WriteTxFifo(g_rail, g_txb + 1, g_txb[0], false);
            if (!ok) {
                g_txing = false;
                listen(false);
            }
            __set_PRIMASK(m);
            return ok;
        }
        __set_PRIMASK(m);
        if (RAIL_GetTime() - t0 > READY_US) {
            tl_154_p_channel(0); /* the radio does not answer: start the reception again */
            return false;
        }
    }
}
TL_154_ISR static void on_events(RAIL_Handle_t h, RAIL_Events_t ev)
{
    uint64_t t = tl_154_p_now();
    if (ev & RAIL_EVENTS_TX_COMPLETION) {
        g_txing = false;
        listen(true); /* the radio returns to reception by itself */
        tl_154_isr_tx((ev & RAIL_EVENT_TX_PACKET_SENT) ? TL_154_TX_OK : TL_154_TX_ABORT, t);
        wake_isr();
    } else if ((ev & RAIL_EVENT_RX_FIFO_ALMOST_FULL) && g_txing) {
        /* A frame began to arrive at the moment of RAIL_StartTx: RAIL would delay the transmission until its end, which
         * only the software can tell. Both frames are lost to this device; the channel counts as busy */
        g_txing = false;
        listen(false);
        tl_154_isr_tx(TL_154_TX_BUSY, t);
        wake_isr();
    } else if (ev & RAIL_EVENT_RX_FIFO_ALMOST_FULL) {
        if (!g_want) {
            uint8_t n = 0;
            RAIL_ReadRxFifo(h, &n, 1);
            g_rssi = RAIL_GetRssi(h, false) / 4;
            if (n < 5 || n > TL_2M_PSDU_MAX) {
                listen(false);
            } else {
                g_rxb[0] = n;
                g_want = n;
                g_have = 0;
                g_crc = 0;
                RAIL_SetRxFifoThreshold(h, n > TAIL + 8u ? n - TAIL - 1u : n - 1u);
            }
        } else if (!g_have && g_want > TAIL + 8u) { /* all but the last octets: process them while those arrive */
            uint8_t n = (uint8_t)(g_want - TAIL);
            RAIL_ReadRxFifo(h, g_rxb + 1, n);
            RAIL_SetRxFifoThreshold(h, TAIL - 1u);
            g_have = n;
            g_crc = tl_2m_open(g_rxb, 0, n, 0);
        } else {
            RAIL_ReadRxFifo(h, g_rxb + 1 + g_have, g_want - g_have);
            RAIL_Idle(h, RAIL_IDLE_ABORT, false);
            RAIL_SetRxFifoThreshold(h, RAIL_FIFO_THRESHOLD_DISABLED);
            bool ok = tl_2m_open(g_rxb, g_have, g_want, g_crc) == 0;
            g_want = 0;
            const uint8_t *b = g_rxb + 26; /* ta-link header, when both addresses are long */
            g_turn = ok && g_rxb[0] >= 27 + TL_HDR_LEN && (g_rxb[2] & 0x0C) == 0x0C && b[TL_OFF_TYPE] == TL_T_DATA && (b[TL_OFF_FLAGS] & TL_F_AR);
            if (!g_turn) listen(false);
            if (ok) {
                tl_154_isr_rx(g_rxb, (uint8_t)(g_rxb[0] - 1), (int8_t)g_rssi, t);
                wake_isr();
            }
        }
    }
    if (ev & RAIL_EVENT_CAL_NEEDED) RAIL_Calibrate(h, NULL, RAIL_CAL_ALL_PENDING);
}
bool tl_154_p_channel(uint8_t ch)
{
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    RAIL_Idle(g_rail, RAIL_IDLE_ABORT, true);
    g_txing = false;
    g_turn = false;
    if (ch) g_chan = (uint16_t)((5u * (ch - 57u) + 3u) / 2u); /* 0: stays */
    g_cal_due = true;
    /* The channel is part of the parameters: this function resets the whitening, which stays disabled */
    bool ok = RAIL_BLE_ConfigChannelRadioParams(g_rail, 0x555555, TL_2M_SYNC, 37, true) == RAIL_STATUS_NO_ERROR;
    listen(false);
    __set_PRIMASK(m);
    return ok;
}

/* ---- Task ---- */
static void timer_cb(RAIL_Handle_t h) { (void)h; wake_isr(); }
TL_154_ISR static void task(void *a)
{
    (void)a;
    for (;;) {
        uint64_t at = tl_154_poll(), t = tl_154_p_now();
        if (g_turn) turn_over(); /* there was no T-ACK */
        if (at && at <= t + 20) continue;
        if (at && at - t < 50000) {
            if (RAIL_SetTimer(g_rail, (uint32_t)at, RAIL_TIME_ABSOLUTE, timer_cb) != RAIL_STATUS_NO_ERROR) continue;
        }
        if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(40))) tl_now();
    }
}

#define TRY(x) do { if ((uint32_t)(x) != 0) { g_err = #x; return TL_ERR_STATE; } } while (0)

/* The Arduino core runs the processor from the crystal, at 39 MHz. Twice that is within the limits of the chip */
static void cpu_fast(void)
{
    if (SystemCoreClockGet() > 40000000u || SystemHFXOClockGet() != 39000000u) return;
    CMU_DPLLInit_TypeDef pll = CMU_DPLL_HFXO_TO_80MHZ;
    pll.frequency = 78000000;
    pll.n = 3839;
    pll.m = 1919;
    if (CMU_DPLLLock(&pll)) CMU_ClockSelectSet(cmuClock_SYSCLK, cmuSelect_HFRCODPLL);
    SystemCoreClockUpdate();
}

static tl_err_t radio_start(const tl_154_opt_t *o)
{
    uint64_t id = SYSTEM_GetUnique();
    uint8_t m[6] = {(uint8_t)(id >> 56), (uint8_t)(id >> 48), (uint8_t)(id >> 40), (uint8_t)(id >> 16), (uint8_t)(id >> 8), (uint8_t)id};
    uint8_t ext[8];
    if (o->mac) memcpy(m, o->mac, 6);
    else if (((id >> 24) & 0xFFFF) != 0xFFFE) { g_err = "the chip has no 48-bit address: set opt.mac"; return TL_ERR_STATE; }
    tl_154_set_mac(m, ext);
    tl_2m_tables();
    cpu_fast();
    sl_power_manager_add_em_requirement(SL_POWER_MANAGER_EM1); /* keep the radio clocked */
    g_cfg.eventsCallback = on_events;
    if (!g_rail) g_rail = RAIL_Init(&g_cfg, NULL);
    if (!g_rail) { g_err = "RAIL_Init"; return TL_ERR_STATE; }
    if (RAIL_SetTxFifo(g_rail, g_fifo, 0, sizeof(g_fifo)) != sizeof(g_fifo)) { g_err = "RAIL_SetTxFifo"; return TL_ERR_STATE; }
    TRY(RAIL_ConfigCal(g_rail, RAIL_CAL_ALL));
    TRY(RAIL_BLE_Init(g_rail));
    if (RAIL_GetRadioEntropy(g_rail, (uint8_t *)&g_rnd, sizeof(g_rnd)) != sizeof(g_rnd)) g_rnd ^= (uint32_t)id ^ RAIL_GetTime();
    if (!g_rnd) g_rnd = 1;
    TRY(RAIL_ConfigEvents(g_rail, RAIL_EVENTS_ALL, RAIL_EVENT_RX_FIFO_ALMOST_FULL | RAIL_EVENTS_TX_COMPLETION | RAIL_EVENT_CAL_NEEDED));
    TRY(RAIL_BLE_ConfigPhy2MbpsViterbi(g_rail));
    TRY(RAIL_BLE_ConfigChannelRadioParams(g_rail, 0x555555, TL_2M_SYNC, 37, true));
    TRY(RAIL_ConfigRxOptions(g_rail, RAIL_RX_OPTIONS_ALL, RX_OPT));
    const RAIL_DataConfig_t dc = {TX_PACKET_DATA, RX_PACKET_DATA, PACKET_MODE, FIFO_MODE};
    TRY(RAIL_ConfigData(g_rail, &dc));
    const RAIL_StateTransitions_t tr = {RAIL_RF_STATE_RX, RAIL_RF_STATE_RX};
    TRY(RAIL_SetRxTransitions(g_rail, &tr));
    TRY(RAIL_SetTxTransitions(g_rail, &tr));
    static RAIL_StateTiming_t tm; /* 0: as fast as possible */
    TRY(RAIL_SetStateTiming(g_rail, &tm));
    RAIL_TxPower_t p = o->tx_power_ddbm ? o->tx_power_ddbm : POWER_DEFAULT_DDBM;
    RAIL_TxPowerConfig_t pa = *sl_rail_util_pa_get_tx_power_config_2p4ghz();
    pa.mode = RAIL_TX_POWER_MODE_2P4GIG_HP;
    TRY(RAIL_ConfigTxPower(g_rail, &pa));
    TRY(RAIL_SetTxPowerDbm(g_rail, p));
    if (RAIL_GetTxPowerDbm(g_rail) > p + 1) { g_err = "output power above the requested one"; return TL_ERR_STATE; }
    if (o->cca_dbm) g_cca = o->cca_dbm;
    if (!tl_154_p_channel(o->channel)) { g_err = "channel"; return TL_ERR_STATE; }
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
    if ((e = radio_start(opt)) != TL_OK) return e;
    if ((e = tl_154_core_start(&c, opt->channel)) != TL_OK) { g_err = "tl_init"; return e; }
    g_task = xTaskCreateStatic(task, "tl2m", TASK_STACK_WORDS, NULL, configMAX_PRIORITIES - 2, stack, &tcb);
    g_err = "";
    g_started = true;
    return TL_OK;
}
const char *tl_154_error(void) { return g_err; }
int16_t tl_154_tx_power_ddbm(void) { return g_rail ? (int16_t)RAIL_GetTxPowerDbm(g_rail) : 0; }

#endif /* TL_154_EFR32_2M */
