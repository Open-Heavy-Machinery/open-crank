/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Reference power management system on the NUCLEO-G431KB (v0.7), built with
 * CMake (no CubeIDE): the PMS of the machine power (portable/pms_ctrl), four
 * generator sets on the switchboard msb. The loop is the reference
 * controller's (demo/main.c, propulsion/main.c): every frame into RX FIFO 0,
 * pms_step every 10 ms, the DWT cycle counter keeps the worst observed
 * pms_step in pms_step_cycles_max, and the IWDG (board/watchdog.h, 100 ms) is
 * kicked every period.
 *
 * Transmit. pms_step returns up to PMS_MAX_FRAMES (four) frames: two sets'
 * TSC1, OC_EP_BREAKER when it has an order, its DM1 when due. The FDCAN has
 * three transmit buffers, so the frames go first into a queue of the
 * firmware's own, drained into the buffers whenever one is free, in order;
 * the loop never blocks. tx_queue_max is the deepest the queue has been, and
 * tx_dropped counts frames lost because the queue itself was full (0 unless
 * the bus is held for several periods).
 *
 * Receive. rx_fifo_lost counts the frames the FDCAN reported lost because RX
 * FIFO 0 (three elements) was full when they arrived.
 *
 * A debugger (or tools/board/bench.sh, through OpenOCD, without halting the
 * core) reads pms_step_cycles_max, tx_queue_max, tx_dropped and rx_fifo_lost.
 *
 * After any start, a watchdog reset included, the PMS starts with no set
 * known: it takes nothing for granted until the switchboard reports
 * (docs/safety.md, SR-33, SR-34).
 */
#include <stddef.h>
#include <stdint.h>

#include <opencrank/j1939.h>
#include <opencrank/pms_ctrl.h>

#include "board.h"
#include "watchdog.h"

#define PMS_PERIOD_MS 10U
#define TX_QUEUE_LEN 8U /* two periods of the PMS's worst case */

static PmsCtx pms;
static J1939Frame tx_queue[TX_QUEUE_LEN];
static uint32_t tx_head; /* next to send */
static uint32_t tx_count;
static volatile uint32_t tx_queue_max;        /* deepest the queue has been */
static volatile uint32_t tx_dropped;          /* lost because the queue was full */
static volatile uint32_t rx_fifo_lost;        /* lost because RX FIFO 0 was full */
static volatile uint32_t pms_step_cycles_max; /* worst observed pms_step, in CPU cycles */
static volatile bool started_after_watchdog;  /* for a debugger: this start followed an IWDG reset */

static void can_poll_rx(uint32_t now_ms) {
    FDCAN_RxHeaderTypeDef rx;
    uint8_t d[8];

    if (__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST) != 0U) {
        __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
        rx_fifo_lost++; /* at least one; the FDCAN does not count them */
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U) {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx, d) != HAL_OK) {
            break;
        }
        if (rx.IdType != FDCAN_EXTENDED_ID) {
            continue; /* 29-bit identifiers only */
        }
        const uint32_t len = rx.DataLength; /* G4: the byte count */
        if (len > 8U) {
            continue;
        }
        J1939Frame f;
        f.id = rx.Identifier & 0x1FFFFFFFU;
        f.dlc = (uint8_t)len;
        for (uint32_t i = 0U; i < 8U; i++) {
            f.data[i] = (i < len) ? d[i] : 0xFFU;
        }
        pms_handle_frame(&pms, &f, now_ms);
    }
}

static void tx_enqueue(const J1939Frame *f) {
    if (tx_count >= TX_QUEUE_LEN) {
        tx_dropped++; /* count it; never block */
        return;
    }
    tx_queue[(tx_head + tx_count) % TX_QUEUE_LEN] = *f;
    tx_count++;
    if (tx_count > tx_queue_max) {
        tx_queue_max = tx_count;
    }
}

/* Moves queued frames into the FDCAN's free transmit buffers, oldest first. */
static void tx_drain(void) {
    while ((tx_count > 0U) && (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U)) {
        const J1939Frame *f = &tx_queue[tx_head];
        FDCAN_TxHeaderTypeDef tx = { 0 };
        tx.Identifier = f->id;
        tx.IdType = FDCAN_EXTENDED_ID;
        tx.TxFrameType = FDCAN_DATA_FRAME;
        tx.DataLength = f->dlc;
        tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        tx.BitRateSwitch = FDCAN_BRS_OFF;
        tx.FDFormat = FDCAN_CLASSIC_CAN;
        tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        tx.MessageMarker = 0U;
        uint8_t d[8];
        for (uint32_t i = 0U; i < 8U; i++) {
            d[i] = f->data[i];
        }
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, d) != HAL_OK) {
            break; /* try again on the next pass */
        }
        tx_head = (tx_head + 1U) % TX_QUEUE_LEN;
        tx_count--;
    }
}

int main(void) {
    started_after_watchdog = oc_wdg_reset_was_watchdog(); /* also clears the reset flags */
    board_init(false);

    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
        board_fail();
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        board_fail();
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    pms_init(&pms, &PMS_DEFAULT_PARAMS);
    oc_wdg_start();
    uint32_t next = HAL_GetTick() + PMS_PERIOD_MS;

    for (;;) {
        const uint32_t now = HAL_GetTick();

        can_poll_rx(now);
        tx_drain();

        if ((int32_t)(now - next) >= 0) {
            next += PMS_PERIOD_MS;

            J1939Frame out[PMS_MAX_FRAMES];
            const uint32_t c0 = DWT->CYCCNT;
            const size_t n = pms_step(&pms, now, out, PMS_MAX_FRAMES);
            const uint32_t dc = DWT->CYCCNT - c0;
            if (dc > pms_step_cycles_max) {
                pms_step_cycles_max = dc;
            }
            for (size_t k = 0U; k < n; k++) {
                tx_enqueue(&out[k]);
            }
            tx_drain();
            oc_wdg_kick();
        }
    }
}
