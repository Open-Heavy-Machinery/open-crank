/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Reference controller on the NUCLEO-G431KB, built with CMake (no CubeIDE).
 * The behaviour is that of demo/main_user_code.c, the CubeIDE entry point:
 * every frame into RX FIFO 0, mc_step every 10 ms, TX never blocks, and the
 * DWT cycle counter keeps the worst observed mc_step in mc_step_cycles_max.
 * Keep the two in step when either changes.
 *
 * Since v0.3.1 (CMake build only, not in main_user_code.c): the IWDG
 * (board/watchdog.h, 100 ms) is kicked every control period, and after a
 * watchdog reset the controller starts in FAULT (mc_init_after_watchdog,
 * docs/safety.md SR-11). Built with OC_WDG_HANG_TEST (the separate target
 * oc-stm32g4-demo-hangtest, never the reference firmware), the board hangs
 * on purpose when it receives the test frame OC_TEST_HANG_ID, so that the
 * watchdog can be tested on the bus.
 *
 * Since v0.5: built with OC_MC_ADDRESS_CLAIMING (the target
 * oc-stm32g4-demo-claim), the controller claims 0x27 and follows its engine by
 * NAME (J1939-81, McParams.address_claiming), as the two-engine machines
 * (twin, mixed, ...) expect. The reference firmware oc-stm32g4-demo does not
 * claim, as the machine single expects.
 *
 * Since v1.0 (in main_user_code.c too after v1.3.0):
 * - built with OC_MC_CRANE as well (the target oc-stm32g4-demo-crane), the
 *   controller runs the machine crane (McParams.crane): the Level 1 board of
 *   the two-board bench (docs/porting.md, "The two-board bench");
 * - a software transmit queue of TXQ_FRAMES frames in front of the FDCAN's
 *   three transmit buffers: a crane step returns up to MC_STEP_MAX_FRAMES
 *   (five), more than the buffers hold. The queue is drained every pass of
 *   the main loop; a frame that finds it full is dropped and counted, never
 *   waited for;
 * - one line a second on the ST-LINK's virtual COM port (USART2, 115200 8N1):
 *   the frames sent, the queue's high-water mark, the frames dropped and the
 *   worst mc_step in cycles, so the bench reads them without a debugger.
 *
 * After v1.2.0 (oc-stm32g4-demo-crane only; in main_user_code.c too after
 * v1.3.0): two LEDs show
 * the load moment limiter, the state the board sends in OC_CRANE_VALVES, so a
 * viewer can see that the board is the controller. Green on PB4, red on PB6,
 * each through 1 kOhm to an LED to GND (active high). In RUN: green steady
 * below 90 % (OC_CRANE_LMB_NORMAL); red blinking at 2 Hz from 90 %
 * (OC_CRANE_LMB_WARNING); red steady from 100 % or with the sensors stale
 * (OC_CRANE_LMB_STOP, the cut). In FAULT, red steady (the safe state, pump at
 * 0). While waiting for the engine, both off. A board that is reset or hangs
 * leaves them off.
 *
 * After v1.3.0 (oc-stm32g4-demo-crane only): a third LED, on PB3 (D13), is the
 * bus heartbeat. It is on while frames come in, and off once 200 ms pass
 * without one (BUS_QUIET_MS), so a bus that stops (the cable pulled, the
 * adapter gone) shows on camera. It counts every extended frame the board
 * receives, whoever sent it. PB3 leaves its reset function, the debug probe's
 * SWO (SB4), which nothing here uses; SWD is on PA13 and PA14.
 *
 * After v1.3.0 (in main_user_code.c too): the board leaves bus-off by itself
 * (F-170, docs/safety.md SR-44, board/bus_off.h). In bus-off the FDCAN stops and
 * sets its own INIT bit; before, nothing cleared it and the board stayed off
 * the bus until a reset. Now the main loop sees it, drops every frame waiting
 * to be sent (the software queue and the FDCAN's pending requests), counts
 * the bus-off, and clears INIT. The FDCAN waits for 129 x 11 recessive bits,
 * about 5.7 ms on an idle bus at 250 kbit/s, and rejoins. Nothing queued
 * before the bus-off is sent after it. The controller is not told: a bus-off
 * long enough for the engine to drop TSC1 latches FAULT through SR-4 or SR-5
 * (EEC1 lost, or no longer showing the controller in control) and SR-7, until
 * the operator's fault reset; a shorter one is a gap of frames (SR-9).
 */
#include <stddef.h>
#include <stdint.h>

#include <opencrank/j1939.h>
#include <opencrank/machine_ctrl.h>

#include "board.h"
#include "bus_off.h"
#include "watchdog.h"

#define MC_PERIOD_MS 10U /* TSC1 and pump command every 10 ms */
#define REPORT_MS 1000U  /* a line on the VCP this often */
#define TXQ_FRAMES 16U   /* the software transmit queue: three crane steps and some */
#define CLK_HZ 170000000U
#define UART_BAUD 115200U

#if defined(OC_MC_CRANE)
#define OC_DEMO_BUILD "crane"
#elif defined(OC_MC_ADDRESS_CLAIMING)
#define OC_DEMO_BUILD "claim"
#else
#define OC_DEMO_BUILD "single"
#endif

static McCtx mc;
static McParams mc_params;
static uint32_t tx_dropped;  /* frames that found the software queue full */
static uint32_t tx_sent;     /* frames handed to the FDCAN */
static uint32_t txq_max;     /* the queue's high-water mark */
static uint32_t rx_frames;   /* frames received */
static OcBusOff bus_off_state; /* bus-offs seen (count) and the one being left */
static uint32_t tx_flushed;     /* frames dropped at a bus-off, never sent */
static J1939Frame txq[TXQ_FRAMES];
static uint32_t txq_head, txq_tail, txq_count;
static volatile uint32_t mc_step_cycles_max; /* worst observed mc_step, in CPU cycles */
static volatile bool started_after_watchdog;   /* for a debugger: this start followed an IWDG reset */

#ifdef OC_WDG_HANG_TEST
/* Test build only. Bench test frame, from the bench (0xFC), PGN 0xFF2D: the
 * same value as OC_TEST_HANG_ID in sim/runtime/src/bench.c. */
#define OC_TEST_HANG_ID 0x18FF2DFCUL

/* Stops the control loop without kicking the watchdog. */
static void __attribute__((noreturn, noinline)) oc_test_hang(void) {
    for (;;) {
        __NOP();
    }
}
#endif

static void can_poll_rx(uint32_t now_ms) {
    FDCAN_RxHeaderTypeDef rx;
    uint8_t d[8];

    /* Drain the FIFO: one frame per loop would lose frames at 100 frames/s+ */
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U) {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx, d) != HAL_OK) {
            break;
        }
        if (rx.IdType != FDCAN_EXTENDED_ID) {
            continue; /* J1939 is 29-bit only */
        }
        /* G4: DataLength is the byte count. (On H7 it is shifted 16 bits.) */
        const uint32_t len = rx.DataLength;
        if (len > 8U) {
            continue;
        }
        J1939Frame f;
        f.id = rx.Identifier & 0x1FFFFFFFU;
#ifdef OC_WDG_HANG_TEST
        if (f.id == OC_TEST_HANG_ID) {
            oc_test_hang();
        }
#endif
        f.dlc = (uint8_t)len;
        for (uint32_t i = 0U; i < 8U; i++) {
            f.data[i] = (i < len) ? d[i] : 0xFFU;
        }
        rx_frames++;
        mc_handle_frame(&mc, &f, now_ms);
    }
}

/* One frame into the FDCAN's transmit FIFO, which has room. */
static void fdcan_put(const J1939Frame *f) {
    FDCAN_TxHeaderTypeDef tx = { 0 };
    tx.Identifier = f->id;
    tx.IdType = FDCAN_EXTENDED_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = f->dlc; /* G4: plain byte count */
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker = 0U;
    uint8_t d[8];
    for (uint32_t i = 0U; i < 8U; i++) {
        d[i] = f->data[i];
    }
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, d) == HAL_OK) {
        tx_sent++;
    }
}

/* The queue, in order, into the FDCAN while its buffers have room. */
static void can_drain(void) {
    while ((txq_count > 0U) && (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U)) {
        fdcan_put(&txq[txq_tail]);
        txq_tail = (txq_tail + 1U) % TXQ_FRAMES;
        txq_count--;
    }
}

/* Queues a frame; a full queue drops it and counts it. Never blocks. */
static void can_send(const J1939Frame *f) {
    if (txq_count == TXQ_FRAMES) {
        tx_dropped++;
        return;
    }
    txq[txq_head] = *f;
    txq_head = (txq_head + 1U) % TXQ_FRAMES;
    txq_count++;
    if (txq_count > txq_max) {
        txq_max = txq_count;
    }
}

/*
 * Bus-off (SR-44, board/bus_off.h): drop what waits to be sent, so that
 * nothing stale goes out after the recovery, and clear INIT so the FDCAN
 * rejoins. The FDCAN's own pending requests (TXBRP) are reset only while CCE
 * is set (RM0440, "Operating modes"), so CCE is set and cleared again while
 * INIT holds. Called every pass of the main loop, before can_drain().
 */
static void can_bus_off_recover(void) {
    const OcBusOffAction a = oc_bus_off_step(&bus_off_state, (FDCAN1->PSR & FDCAN_PSR_BO) != 0U,
                                             (FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0U);
    if (a == OC_BUS_OFF_ENTERED) {
        tx_flushed += txq_count + (uint32_t)__builtin_popcount(FDCAN1->TXBRP & FDCAN_TXBRP_TRP);
        txq_head = 0U;
        txq_tail = 0U;
        txq_count = 0U;
        FDCAN1->CCCR |= FDCAN_CCCR_CCE;
        FDCAN1->CCCR &= ~FDCAN_CCCR_CCE;
    }
    if (a != OC_BUS_OFF_NONE) {
        FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
    }
}

/* ---- USART2 on PA2, the ST-LINK's virtual COM port: a buffer drained by the main loop ---- */

#define UART_BUF 256U
static char uart_buf[UART_BUF];
static uint32_t uart_head, uart_tail;

static void uart_init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE(); /* kernel clock: PCLK1, 170 MHz */
    GPIO_InitTypeDef pin = { 0 };
    pin.Pin = GPIO_PIN_2;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    pin.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &pin);
    USART2->BRR = (CLK_HZ + (UART_BAUD / 2U)) / UART_BAUD;
    USART2->CR1 = USART_CR1_FIFOEN | USART_CR1_TE | USART_CR1_UE;
}

static void uart_putc(char c) {
    const uint32_t next = (uart_head + 1U) % UART_BUF;
    if (next != uart_tail) { /* full: the character is lost, the loop is not held */
        uart_buf[uart_head] = c;
        uart_head = next;
    }
}

static void uart_puts(const char *str) {
    for (const char *c = str; *c != '\0'; c++) {
        uart_putc(*c);
    }
}

static void uart_u32(uint32_t v) {
    char d[10];
    uint32_t n = 0U;
    do {
        d[n] = (char)('0' + (v % 10U));
        n++;
        v /= 10U;
    } while (v != 0U);
    while (n > 0U) {
        n--;
        uart_putc(d[n]);
    }
}

static void uart_pump(void) {
    while ((uart_tail != uart_head) && ((USART2->ISR & USART_ISR_TXE_TXFNF) != 0U)) {
        USART2->TDR = (uint8_t)uart_buf[uart_tail];
        uart_tail = (uart_tail + 1U) % UART_BUF;
    }
}

#ifdef OC_MC_CRANE
/* ---- The LEDs: the LMB's green PB4 and red PB6, the bus heartbeat PB3; active high ---- */

#define LED_GREEN GPIO_PIN_4
#define LED_RED GPIO_PIN_6
#define LED_BUS GPIO_PIN_3
#define LED_BLINK_MS 250U /* half a period: 2 Hz for the warning */
#define BUS_QUIET_MS 200U /* the heartbeat goes off after this long without a frame */

static uint32_t bus_rx_frames; /* rx_frames when the heartbeat last looked */
static uint32_t bus_last_ms;   /* when it last saw rx_frames grow */
static bool bus_heard;         /* a frame came in less than BUS_QUIET_MS ago */

static void leds_init(void) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, LED_GREEN | LED_RED | LED_BUS, GPIO_PIN_RESET);
    GPIO_InitTypeDef pin = { 0 };
    pin.Pin = LED_GREEN | LED_RED | LED_BUS;
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &pin);
}

/* The LEDs from the controller's state and its LMB, after each mc_step. */
static void leds_update(uint32_t now_ms) {
    bool green = false;
    bool red = false;
    if (mc.state == MC_STATE_RUN) {
        if (mc.lmb == OC_CRANE_LMB_NORMAL) {
            green = true;
        } else if (mc.lmb == OC_CRANE_LMB_WARNING) {
            red = ((now_ms / LED_BLINK_MS) % 2U) == 0U;
        } else {
            red = true; /* OC_CRANE_LMB_STOP: the cut */
        }
    } else if (mc.state == MC_STATE_FAULT) {
        red = true;
    } else {
        /* MC_STATE_WAIT_ENGINE: both off */
    }
    HAL_GPIO_WritePin(GPIOB, LED_GREEN, green ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, LED_RED, red ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* The heartbeat: on while rx_frames keeps growing. */
    if (rx_frames != bus_rx_frames) {
        bus_rx_frames = rx_frames;
        bus_last_ms = now_ms;
        bus_heard = true;
    } else if (bus_heard && ((now_ms - bus_last_ms) >= BUS_QUIET_MS)) { /* wrap-safe */
        bus_heard = false;
    } else {
        /* no change */
    }
    HAL_GPIO_WritePin(GPIOB, LED_BUS, bus_heard ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
#endif

static void report_row(uint32_t now_ms) {
    const uint32_t v[] = { now_ms,     (uint32_t)mc.state, (uint32_t)mc.fault, rx_frames, tx_sent, txq_max,
                           tx_dropped, mc_step_cycles_max, bus_off_state.count, tx_flushed };
    for (uint32_t i = 0U; i < (sizeof(v) / sizeof(v[0])); i++) {
        if (i != 0U) {
            uart_putc(',');
        }
        uart_u32(v[i]);
    }
    uart_puts("\r\n");
}

int main(void) {
    /* Read the reset cause first; this also clears the reset flags (RMVF). */
    started_after_watchdog = oc_wdg_reset_was_watchdog();
    board_init(false);

    /* Accept every frame into RX FIFO 0: the controller decides what it needs. */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
        board_fail();
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        board_fail();
    }

    /* DWT cycle counter: worst observed execution time, not a proven bound. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    uart_init();
    uart_puts("# oc-stm32g4-demo start; build=" OC_DEMO_BUILD "; reset=");
    uart_puts(started_after_watchdog ? "watchdog" : "other");
    uart_puts("\r\nms,state,fault,rx_frames,tx_sent,txq_max,tx_dropped,mc_step_cycles_max,bus_off,tx_flushed\r\n");

    mc_params = MC_DEFAULT_PARAMS;
#ifdef OC_MC_ADDRESS_CLAIMING
    mc_params.address_claiming = true;
#endif
#ifdef OC_MC_CRANE
    mc_params.crane = true; /* the crane's levers, spools and LMB (v1.0's Level 1 board) */
    leds_init();
#endif
    if (started_after_watchdog) {
        mc_init_after_watchdog(&mc, &mc_params); /* FAULT until the operator's fault reset */
    } else {
        mc_init(&mc, &mc_params);
    }
    oc_wdg_start();
    uint32_t next = HAL_GetTick() + MC_PERIOD_MS;
    uint32_t next_report = HAL_GetTick() + REPORT_MS;

    for (;;) {
        const uint32_t now = HAL_GetTick();

        can_poll_rx(now);
        can_bus_off_recover();
        can_drain();
        uart_pump();

        /* Wrap-safe: true once `now` has reached `next`. */
        if ((int32_t)(now - next) >= 0) {
            next += MC_PERIOD_MS;

            J1939Frame out[MC_STEP_MAX_FRAMES];
            const uint32_t c0 = DWT->CYCCNT;
            const size_t n = mc_step(&mc, now, out, sizeof(out) / sizeof(out[0]));
            const uint32_t dc = DWT->CYCCNT - c0; /* wrap-safe */
            if (dc > mc_step_cycles_max) {
                mc_step_cycles_max = dc;
            }
            for (size_t k = 0U; k < n; k++) {
                can_send(&out[k]);
            }
            can_drain();
#ifdef OC_MC_CRANE
            leds_update(now);
#endif
            oc_wdg_kick(); /* once per control period: a stuck loop stops kicking */
        }
        if ((int32_t)(now - next_report) >= 0) {
            next_report += REPORT_MS;
            report_row(now);
        }
    }
}
