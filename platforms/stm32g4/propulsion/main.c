/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Reference propulsion controller on the NUCLEO-G431KB (v0.6), built with
 * CMake (no CubeIDE): the bridge's remote control for the two-stroke engine
 * s50me of the machine vessel (portable/propulsion_ctrl). The loop is the
 * reference controller's (demo/main.c): every frame into RX FIFO 0, pc_step
 * every 10 ms (it sends OC_ME_TELEGRAPH every 100 ms and its DM1 every
 * second), TX never blocks, the DWT cycle counter keeps the worst observed
 * pc_step in pc_step_cycles_max, and the IWDG (board/watchdog.h, 100 ms) is
 * kicked every period.
 *
 * After any start, a watchdog reset included, the controller is in STANDBY:
 * it orders stop until the bridge lever is at stop (docs/safety.md), so a
 * restart never starts or speeds up the engine on its own.
 */
#include <stddef.h>
#include <stdint.h>

#include <opencrank/j1939.h>
#include <opencrank/propulsion_ctrl.h>

#include "board.h"
#include "watchdog.h"

#define PC_PERIOD_MS 10U

static PcCtx pc;
static uint32_t tx_dropped;
static volatile uint32_t pc_step_cycles_max; /* worst observed pc_step, in CPU cycles */
static volatile bool started_after_watchdog; /* for a debugger: this start followed an IWDG reset */

static void can_poll_rx(uint32_t now_ms) {
    FDCAN_RxHeaderTypeDef rx;
    uint8_t d[8];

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
        pc_handle_frame(&pc, &f, now_ms);
    }
}

static void can_send(const J1939Frame *f) {
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) {
        tx_dropped++; /* count it; never block */
        return;
    }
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
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, d);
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

    pc_init(&pc, &PC_DEFAULT_PARAMS);
    oc_wdg_start();
    uint32_t next = HAL_GetTick() + PC_PERIOD_MS;

    for (;;) {
        const uint32_t now = HAL_GetTick();

        can_poll_rx(now);

        if ((int32_t)(now - next) >= 0) {
            next += PC_PERIOD_MS;

            J1939Frame out[2];
            const uint32_t c0 = DWT->CYCCNT;
            const size_t n = pc_step(&pc, now, out, sizeof(out) / sizeof(out[0]));
            const uint32_t dc = DWT->CYCCNT - c0;
            if (dc > pc_step_cycles_max) {
                pc_step_cycles_max = dc;
            }
            for (size_t k = 0U; k < n; k++) {
                can_send(&out[k]);
            }
            oc_wdg_kick();
        }
    }
}
