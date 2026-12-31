/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * ta-link at 2 Mbit/s on nRF52840: the RADIO peripheral, TIMER3, one PPI channel, and FreeRTOS (Arduino: Seeed nRF52 core).
 * The SoftDevice must not be enabled.
 */
#include "ta_link_154_port.h"

#if defined(TL_154_NRF52_2M)

#pragma GCC optimize("O2") /* Arduino compiles for size */

#include <string.h>

#include "FreeRTOS.h"
#include "nrf.h"
#include "semphr.h"
#include "ta_link_2m_codec.h"
#include "task.h"

#define PPI_END 10
#define TASK_STACK_WORDS 768
#define ST_RX 3u
#define S_RX (RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk | RADIO_SHORTS_ADDRESS_RSSISTART_Msk | RADIO_SHORTS_ADDRESS_BCSTART_Msk)
#define TAIL 12 /* the last octets of a frame, 48 us, processed at its end */
#define S_TX (RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk | RADIO_SHORTS_DISABLED_RXEN_Msk)
#define READY_US 300u /* the receiver is ready to check the channel within this time */

static const char *g_err = "";
static TaskHandle_t g_task;
static SemaphoreHandle_t g_mx;
static uint8_t g_rxb[2][TL_2M_PSDU_MAX + 5], g_txb[TL_2M_PSDU_MAX + 5];
static volatile uint8_t g_rxi;
static volatile bool g_txing;
static int g_cca = -75;
static uint32_t g_rnd;
static uint8_t g_have; /* octets of the PSDU processed so far */
static uint16_t g_crc;

static inline uint32_t now32(void)
{
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    NRF_TIMER3->TASKS_CAPTURE[0] = 1;
    uint32_t v = NRF_TIMER3->CC[0];
    __set_PRIMASK(m);
    return v;
}
TL_154_ISR uint64_t tl_154_p_now(void)
{
    static uint32_t hi, last;
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    uint32_t t = now32(); /* called at least every 50 ms */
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
static inline void wake_isr(void)
{
    BaseType_t w = pdFALSE;
    if (g_task) vTaskNotifyGiveFromISR(g_task, &w);
    /* The idle task sleeps until an interrupt is pending with the interrupts off, but the RADIO interrupt (reserved for the
     * SoftDevice) stays on: it would be served, leave nothing pending, and the idle task would sleep again, up to 40 ms */
    NVIC_SetPendingIRQ(TIMER3_IRQn);
    portYIELD_FROM_ISR(w);
}

/* ---- Radio ---- */
static inline void radio_off(void)
{
    NRF_RADIO->SHORTS = 0;
    if (NRF_RADIO->STATE) {
        NRF_RADIO->EVENTS_DISABLED = 0;
        NRF_RADIO->TASKS_DISABLE = 1;
        while (!NRF_RADIO->EVENTS_DISABLED) {}
    }
}
static inline void rx_parts(void) /* BCMATCH reports first the length octet, then the start of the tail */
{
    g_have = 0;
    g_crc = 0;
    NRF_RADIO->BCC = 16; /* the length octet and one more */
    NRF_RADIO->EVENTS_BCMATCH = 0;
}
static inline void radio_listen(void) /* the radio is off */
{
    g_txing = false;
    rx_parts();
    NRF_RADIO->SHORTS = S_RX;
    NRF_RADIO->PACKETPTR = (uint32_t)g_rxb[g_rxi];
    NRF_RADIO->TASKS_RXEN = 1;
}

TL_154_ISR bool tl_154_p_tx(const uint8_t *f, bool now)
{
    uint32_t t0 = now32();
    for (;;) {
        uint32_t m = __get_PRIMASK();
        __disable_irq();
        if (!g_txing && !NRF_RADIO->EVENTS_END) { /* else the interrupt is on its way */
            bool frame = NRF_RADIO->EVENTS_ADDRESS != 0, go = now && !frame;
            if (!go && (frame || NRF_RADIO->STATE == ST_RX)) {
                go = !frame;
                if (go) {
                    NRF_RADIO->EVENTS_RSSIEND = 0;
                    NRF_RADIO->TASKS_RSSISTART = 1;
                    while (!NRF_RADIO->EVENTS_RSSIEND) {} /* less than 1 us */
                    go = -(int)NRF_RADIO->RSSISAMPLE < g_cca && !NRF_RADIO->EVENTS_ADDRESS;
                }
                if (!go) {
                    __set_PRIMASK(m);
                    tl_154_isr_tx(TL_154_TX_BUSY, tl_154_p_now());
                    return true;
                }
            }
            if (go) {
                radio_off();
                NRF_RADIO->EVENTS_END = 0;
                NRF_RADIO->EVENTS_ADDRESS = 0;
                NVIC_ClearPendingIRQ(RADIO_IRQn);
                g_txing = true;
                NRF_RADIO->PACKETPTR = (uint32_t)g_txb;
                NRF_RADIO->SHORTS = S_TX;
                NRF_RADIO->TASKS_TXEN = 1; /* the first octet is read 40 us later */
                tl_2m_seal(g_txb, f);
                __set_PRIMASK(m);
                return true;
            }
        }
        __set_PRIMASK(m);
        if (now32() - t0 > READY_US) {
            tl_154_p_channel(0); /* the radio does not answer: start the reception again */
            return false;
        }
    }
}

TL_154_ISR void RADIO_IRQHandler(void)
{
    if (NRF_RADIO->EVENTS_ADDRESS && g_txing) {
        NRF_RADIO->EVENTS_ADDRESS = 0;
        NRF_RADIO->PACKETPTR = (uint32_t)g_rxb[g_rxi]; /* for the reception that follows by itself */
    }
    if (NRF_RADIO->EVENTS_BCMATCH) {
        NRF_RADIO->EVENTS_BCMATCH = 0;
        uint8_t *f = g_rxb[g_rxi];
        if (!g_txing && !NRF_RADIO->EVENTS_END) {
            int n = f[0] - TAIL;
            if (NRF_RADIO->BCC == 16) {
                if (n > 8 && n <= TL_2M_PSDU_MAX - TAIL) NRF_RADIO->BCC = 8u * (unsigned)(n + 2); /* one octet more than used */
            } else if (!g_have) {
                g_have = (uint8_t)n;
                g_crc = tl_2m_open(f, 0, n, 0);
            }
        }
    }
    if (!NRF_RADIO->EVENTS_END) return;
    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->EVENTS_ADDRESS = 0;
    uint32_t end = NRF_TIMER3->CC[1];
    uint64_t t = tl_154_p_now();
    t -= (uint32_t)((uint32_t)t - end);
    if (g_txing) {
        while (NRF_RADIO->STATE == 0 || NRF_RADIO->STATE > ST_RX) {} /* some us: the shortcut into reception must be used first */
        rx_parts();
        NRF_RADIO->SHORTS = S_RX;
        g_txing = false;
        tl_154_isr_tx(TL_154_TX_OK, t);
        wake_isr();
        return;
    }
    uint8_t *f = g_rxb[g_rxi];
    int rssi = -(int)NRF_RADIO->RSSISAMPLE;
    g_rxi ^= 1;
    while (NRF_RADIO->STATE) {} /* about 1 us; a start before that is lost */
    int have = g_have;
    uint16_t crc = g_crc;
    radio_listen();
    if (f[0] < 5 || f[0] > TL_2M_PSDU_MAX || tl_2m_open(f, have, f[0], crc)) return;
    tl_154_isr_rx(f, (uint8_t)(f[0] - 1), (int8_t)rssi, t);
    wake_isr();
}

bool tl_154_p_channel(uint8_t ch)
{
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    radio_off();
    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->EVENTS_ADDRESS = 0;
    NVIC_ClearPendingIRQ(RADIO_IRQn);
    if (ch) NRF_RADIO->FREQUENCY = 5u + 5u * (ch - 57u);
    radio_listen();
    __set_PRIMASK(m);
    return true;
}

/* ---- Task and timer ---- */
void TIMER3_IRQHandler(void)
{
    if (!NRF_TIMER3->EVENTS_COMPARE[2]) return;
    NRF_TIMER3->EVENTS_COMPARE[2] = 0;
    NRF_TIMER3->INTENCLR = TIMER_INTENCLR_COMPARE2_Msk;
    BaseType_t w = pdFALSE; /* not wake_isr: this interrupt would follow itself without end */
    if (g_task) vTaskNotifyGiveFromISR(g_task, &w);
    portYIELD_FROM_ISR(w);
}
TL_154_ISR static void task(void *a)
{
    (void)a;
    for (;;) {
        uint64_t at = tl_154_poll(), t = tl_154_p_now();
        if (at && at <= t + 10) continue;
        if (at && at - t < 50000) {
            NRF_TIMER3->INTENCLR = TIMER_INTENCLR_COMPARE2_Msk;
            NRF_TIMER3->CC[2] = (uint32_t)at;
            NRF_TIMER3->EVENTS_COMPARE[2] = 0;
            NRF_TIMER3->INTENSET = TIMER_INTENSET_COMPARE2_Msk;
            if (tl_154_p_now() + 2 >= at) continue;
        }
        if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(40))) tl_now();
    }
}

tl_err_t tl_154_start(const tl_154_opt_t *opt, const tl_config_t *cfg)
{
    static bool started;
    static StackType_t stack[TASK_STACK_WORDS];
    static StaticTask_t tcb;
    static StaticSemaphore_t mxb;
    if (!cfg) return TL_ERR_ARG;
    if (started) { g_err = "already started"; return TL_ERR_STATE; }
    tl_config_t c = *cfg;
    tl_err_t e = tl_154_prepare(opt, &c);
    if (e != TL_OK || opt->tx_power_ddbm) { g_err = "options"; return e != TL_OK ? e : TL_ERR_ARG; } /* 0 dBm only */
    uint8_t m[6], ext[8];
    uint32_t a = NRF_FICR->DEVICEADDR[0], b = NRF_FICR->DEVICEADDR[1];
    m[0] = (uint8_t)(((b >> 8) | 2u) & 0xFEu); /* random address of the chip, marked as locally administered */
    m[1] = (uint8_t)b; m[2] = (uint8_t)(a >> 24); m[3] = (uint8_t)(a >> 16); m[4] = (uint8_t)(a >> 8); m[5] = (uint8_t)a;
    tl_154_set_mac(opt->mac ? opt->mac : m, ext);
    if (opt->cca_dbm) g_cca = opt->cca_dbm;
    tl_2m_tables();
    g_mx = xSemaphoreCreateRecursiveMutexStatic(&mxb);

    NRF_RNG->TASKS_START = 1;
    for (int i = 0; i < 4; i++) {
        NRF_RNG->EVENTS_VALRDY = 0;
        while (!NRF_RNG->EVENTS_VALRDY) {}
        g_rnd = (g_rnd << 8) | (NRF_RNG->VALUE & 0xFF);
    }
    NRF_RNG->TASKS_STOP = 1;
    if (!g_rnd) g_rnd = 1;

    NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
    NRF_CLOCK->TASKS_HFCLKSTART = 1;
    while (!NRF_CLOCK->EVENTS_HFCLKSTARTED) {}
    NRF_NVMC->ICACHECNF = NVMC_ICACHECNF_CACHEEN_Msk;
    NRF_TIMER3->MODE = 0;
    NRF_TIMER3->BITMODE = 3;
    NRF_TIMER3->PRESCALER = 4; /* 1 us */
    NRF_TIMER3->TASKS_CLEAR = 1;
    NRF_TIMER3->TASKS_START = 1;
    NRF_PPI->CH[PPI_END].EEP = (uint32_t)&NRF_RADIO->EVENTS_END;
    NRF_PPI->CH[PPI_END].TEP = (uint32_t)&NRF_TIMER3->TASKS_CAPTURE[1];
    NRF_PPI->CHENSET = 1u << PPI_END;

    NRF_RADIO->POWER = 0;
    NRF_RADIO->POWER = 1;
    NRF_RADIO->MODE = RADIO_MODE_MODE_Ble_2Mbit;
    NRF_RADIO->MODECNF0 = 1u | (2u << 8); /* fast ramp-up */
    NRF_RADIO->TXPOWER = RADIO_TXPOWER_TXPOWER_0dBm;
    /* 1 octet of preamble by the radio, and an address of 5 octets: 3 more of preamble, and the SFD. With 2 octets of preamble
     * and an address of 4, the receiver reads a 1 after several 0 as 0 now and then: 2 % of the frames were lost between two
     * nRF52840 at any signal level */
    NRF_RADIO->BASE0 = (TL_2M_SYNC << 8) | 0x55u;
    NRF_RADIO->PREFIX0 = TL_2M_SYNC >> 24;
    NRF_RADIO->TXADDRESS = 0;
    NRF_RADIO->RXADDRESSES = 1;
    NRF_RADIO->PCNF0 = (8u << RADIO_PCNF0_LFLEN_Pos) | (RADIO_PCNF0_PLEN_8bit << RADIO_PCNF0_PLEN_Pos);
    NRF_RADIO->PCNF1 = ((uint32_t)TL_2M_PSDU_MAX << RADIO_PCNF1_MAXLEN_Pos) | (4u << RADIO_PCNF1_BALEN_Pos);
    NRF_RADIO->CRCCNF = 0;
    NRF_RADIO->INTENSET = RADIO_INTENSET_END_Msk | RADIO_INTENSET_ADDRESS_Msk | RADIO_INTENSET_BCMATCH_Msk;
    NVIC_SetPriority(RADIO_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    NVIC_SetPriority(TIMER3_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    tl_154_p_channel(opt->channel);
    NVIC_EnableIRQ(RADIO_IRQn);
    NVIC_EnableIRQ(TIMER3_IRQn);
    if ((e = tl_154_core_start(&c, opt->channel)) != TL_OK) { g_err = "tl_init"; return e; }
    g_task = xTaskCreateStatic(task, "tl2m", TASK_STACK_WORDS, NULL, configMAX_PRIORITIES - 1, stack, &tcb);
    started = true;
    return TL_OK;
}
const char *tl_154_error(void) { return g_err; }
int16_t tl_154_tx_power_ddbm(void) { return (int16_t)((int8_t)NRF_RADIO->TXPOWER * 10); }

#endif /* TL_154_NRF52_2M */
