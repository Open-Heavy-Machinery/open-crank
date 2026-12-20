/* SPDX-License-Identifier: Apache-2.0 */
/* Demo to paste into an STM32CubeIDE project (v0.2 step 1). It does not compile on its own and it is not portable code.
 * It behaves as demo/main.c, the CMake build, without the watchdog: a software transmit queue of 16 frames, one line a
 * second on the ST-LINK's virtual COM port (USART2 on PA2, 115200 8N1), and, for the crane, the three LEDs. Keep the
 * two in step when either changes.
 * After v1.3.0, as demo/main.c: the board leaves bus-off by itself (docs/safety.md SR-44), dropping every frame that
 * waited to be sent, and the VCP line counts the bus-offs and the frames dropped. The decision is
 * board/bus_off.h's, tested on the host (tests/test_bus_off.c); it is written out here so the project needs no
 * extra include path.
 * For the crane (the Level 1 board of the two-board bench), define OC_MC_CRANE: uncomment the line at the top of the
 * PV zone, or add the symbol in Project > Properties > C/C++ Build > Settings > MCU GCC Compiler > Preprocessor. */

/* USER CODE Includes */
#include <stdbool.h>
#include <opencrank/j1939.h>
#include <opencrank/machine_ctrl.h>

/* USER CODE PV */
/* #define OC_MC_CRANE */   /* the crane's levers, spools, LMB and LEDs */
#define MC_PERIOD_MS 10U    /* TSC1 and pump command every 10 ms */
#define REPORT_MS 1000U     /* a line on the VCP this often */
#define TXQ_FRAMES 16U      /* the software transmit queue: three crane steps and some */
#define CLK_HZ 170000000U   /* the clock tree of the STM32 README: USART2 from PCLK1 */
#define UART_BAUD 115200U
#define UART_BUF 256U
#ifdef OC_MC_CRANE
#define OC_DEMO_BUILD "crane"
#else
#define OC_DEMO_BUILD "single"
#endif
static McCtx mc;
static McParams mc_params;
static uint32_t tx_dropped;  /* frames that found the software queue full */
static uint32_t tx_sent;     /* frames handed to the FDCAN */
static uint32_t txq_max;     /* the queue's high-water mark */
static uint32_t rx_frames;   /* frames received */
static uint32_t bus_off;     /* bus-offs since start */
static bool bus_off_recovering; /* this bus-off was seen and INIT cleared */
static uint32_t tx_flushed;  /* frames dropped at a bus-off, never sent */
static J1939Frame txq[TXQ_FRAMES];
static uint32_t txq_head, txq_tail, txq_count;
static char uart_buf[UART_BUF];
static uint32_t uart_head, uart_tail;
static volatile uint32_t mc_step_cycles_max;   /* worst observed mc_step, in CPU cycles */

/* USER CODE 0 */
static void can_poll_rx(uint32_t now_ms)
 {
     FDCAN_RxHeaderTypeDef rx;
     uint8_t d[8];

     /* Drain the FIFO: one frame per loop would lose frames at 100 frames/s+ */
     while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U) {
         if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx, d) != HAL_OK) {
             break;
         }
         if (rx.IdType != FDCAN_EXTENDED_ID) {
             continue;                       /* J1939 is 29-bit only */
         }
         /* G4: DataLength is the byte count. (On H7 it is shifted 16 bits.) */
         uint32_t len = rx.DataLength;
         if (len > 8U) {
             continue;
         }
         J1939Frame f;
         f.id  = rx.Identifier & 0x1FFFFFFFU;
         f.dlc = (uint8_t)len;
         for (uint32_t i = 0U; i < 8U; i++) {
             f.data[i] = (i < len) ? d[i] : 0xFFU;
         }
         rx_frames++;
         mc_handle_frame(&mc, &f, now_ms);
     }
 }

 /* One frame into the FDCAN's transmit FIFO, which has room. */
 static void fdcan_put(const J1939Frame *f)
 {
     FDCAN_TxHeaderTypeDef tx = {0};
     tx.Identifier          = f->id;
     tx.IdType              = FDCAN_EXTENDED_ID;
     tx.TxFrameType         = FDCAN_DATA_FRAME;
     tx.DataLength          = f->dlc;        /* G4: plain byte count */
     tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
     tx.BitRateSwitch       = FDCAN_BRS_OFF;
     tx.FDFormat            = FDCAN_CLASSIC_CAN;
     tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
     tx.MessageMarker       = 0U;
     uint8_t d[8];
     for (uint32_t i = 0U; i < 8U; i++) { d[i] = f->data[i]; }
     if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, d) == HAL_OK) {
         tx_sent++;
     }
 }

 /* The queue, in order, into the FDCAN while its buffers have room. */
 static void can_drain(void)
 {
     while ((txq_count > 0U) && (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U)) {
         fdcan_put(&txq[txq_tail]);
         txq_tail = (txq_tail + 1U) % TXQ_FRAMES;
         txq_count--;
     }
 }

 /* Queues a frame; a full queue drops it and counts it. Never blocks. */
 static void can_send(const J1939Frame *f)
 {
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

 /* Bus-off (SR-44): board/bus_off.h's decision. A new bus-off (BO, and INIT set by the FDCAN): drop the software queue
  * and the FDCAN's pending requests (reset only while CCE is set), count it, clear INIT. INIT still read set during the
  * same bus-off: clear it again. The FDCAN rejoins after 129 x 11 recessive bits. */
 static void can_bus_off_recover(void)
 {
     if ((FDCAN1->PSR & FDCAN_PSR_BO) == 0U) {
         bus_off_recovering = false;
         return;
     }
     if ((FDCAN1->CCCR & FDCAN_CCCR_INIT) == 0U) {
         return;                             /* the recovery sequence is running */
     }
     if (!bus_off_recovering) {
         bus_off_recovering = true;
         bus_off++;
         tx_flushed += txq_count + (uint32_t)__builtin_popcount(FDCAN1->TXBRP & FDCAN_TXBRP_TRP);
         txq_head = 0U;
         txq_tail = 0U;
         txq_count = 0U;
         FDCAN1->CCCR |= FDCAN_CCCR_CCE;
         FDCAN1->CCCR &= ~FDCAN_CCCR_CCE;
     }
     FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
 }

 /* USART2 on PA2, set up here by register (it need not be in the .ioc): a buffer drained by the main loop. */
 static void uart_init(void)
 {
     __HAL_RCC_GPIOA_CLK_ENABLE();
     __HAL_RCC_USART2_CLK_ENABLE();          /* kernel clock: PCLK1, 170 MHz */
     GPIO_InitTypeDef pin = {0};
     pin.Pin       = GPIO_PIN_2;
     pin.Mode      = GPIO_MODE_AF_PP;
     pin.Pull      = GPIO_NOPULL;
     pin.Speed     = GPIO_SPEED_FREQ_LOW;
     pin.Alternate = GPIO_AF7_USART2;
     HAL_GPIO_Init(GPIOA, &pin);
     USART2->CR1 = 0U;
     USART2->BRR = (CLK_HZ + (UART_BAUD / 2U)) / UART_BAUD;
     USART2->CR1 = USART_CR1_FIFOEN | USART_CR1_TE | USART_CR1_UE;
 }

 static void uart_putc(char c)
 {
     const uint32_t next = (uart_head + 1U) % UART_BUF;
     if (next != uart_tail) {                /* full: the character is lost, the loop is not held */
         uart_buf[uart_head] = c;
         uart_head = next;
     }
 }

 static void uart_puts(const char *str)
 {
     for (const char *c = str; *c != '\0'; c++) { uart_putc(*c); }
 }

 static void uart_u32(uint32_t v)
 {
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

 static void uart_pump(void)
 {
     while ((uart_tail != uart_head) && ((USART2->ISR & USART_ISR_TXE_TXFNF) != 0U)) {
         USART2->TDR = (uint8_t)uart_buf[uart_tail];
         uart_tail = (uart_tail + 1U) % UART_BUF;
     }
 }

 static void report_row(uint32_t now_ms)
 {
     const uint32_t v[] = { now_ms, (uint32_t)mc.state, (uint32_t)mc.fault, rx_frames, tx_sent, txq_max, tx_dropped,
                            mc_step_cycles_max, bus_off, tx_flushed };
     for (uint32_t i = 0U; i < (sizeof(v) / sizeof(v[0])); i++) {
         if (i != 0U) { uart_putc(','); }
         uart_u32(v[i]);
     }
     uart_puts("\r\n");
 }

#ifdef OC_MC_CRANE
 /* The LEDs, active high, each through 1 kOhm to an LED to GND: the LMB's green PB4 and red PB6, the bus heartbeat
  * PB3 (D13). PB3 leaves its reset function, SWO, which the demo does not use. */
#define LED_GREEN GPIO_PIN_4
#define LED_RED GPIO_PIN_6
#define LED_BUS GPIO_PIN_3
#define LED_BLINK_MS 250U    /* half a period: 2 Hz for the warning */
#define BUS_QUIET_MS 200U    /* the heartbeat goes off after this long without a frame */
 static uint32_t bus_rx_frames;   /* rx_frames when the heartbeat last looked */
 static uint32_t bus_last_ms;     /* when it last saw rx_frames grow */
 static bool bus_heard;           /* a frame came in less than BUS_QUIET_MS ago */

 static void leds_init(void)
 {
     __HAL_RCC_GPIOB_CLK_ENABLE();
     HAL_GPIO_WritePin(GPIOB, LED_GREEN | LED_RED | LED_BUS, GPIO_PIN_RESET);
     GPIO_InitTypeDef pin = {0};
     pin.Pin   = LED_GREEN | LED_RED | LED_BUS;
     pin.Mode  = GPIO_MODE_OUTPUT_PP;
     pin.Pull  = GPIO_NOPULL;
     pin.Speed = GPIO_SPEED_FREQ_LOW;
     HAL_GPIO_Init(GPIOB, &pin);
 }

 /* After each mc_step. RUN: green below 90 %, red blinking from 90 %, red steady at the cut. FAULT: red. Waiting for
  * the engine: both off. The heartbeat: on while rx_frames keeps growing. */
 static void leds_update(uint32_t now_ms)
 {
     bool green = false;
     bool red = false;
     if (mc.state == MC_STATE_RUN) {
         if (mc.lmb == OC_CRANE_LMB_NORMAL) {
             green = true;
         } else if (mc.lmb == OC_CRANE_LMB_WARNING) {
             red = ((now_ms / LED_BLINK_MS) % 2U) == 0U;
         } else {
             red = true;                     /* OC_CRANE_LMB_STOP: the cut */
         }
     } else if (mc.state == MC_STATE_FAULT) {
         red = true;
     } else {
         /* MC_STATE_WAIT_ENGINE: both off */
     }
     HAL_GPIO_WritePin(GPIOB, LED_GREEN, green ? GPIO_PIN_SET : GPIO_PIN_RESET);
     HAL_GPIO_WritePin(GPIOB, LED_RED, red ? GPIO_PIN_SET : GPIO_PIN_RESET);

     if (rx_frames != bus_rx_frames) {
         bus_rx_frames = rx_frames;
         bus_last_ms = now_ms;
         bus_heard = true;
     } else if (bus_heard && ((now_ms - bus_last_ms) >= BUS_QUIET_MS)) {   /* wrap-safe */
         bus_heard = false;
     } else {
         /* no change */
     }
     HAL_GPIO_WritePin(GPIOB, LED_BUS, bus_heard ? GPIO_PIN_SET : GPIO_PIN_RESET);
 }
#endif

/* USER CODE 2 */

  /* Accept every frame into RX FIFO 0: the controller decides what it needs. */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }

  /* DWT cycle counter: worst observed execution time, not a proven bound. */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  uart_init();
  uart_puts("# oc-stm32g4-demo start; build=" OC_DEMO_BUILD "; cubeide\r\n");
  uart_puts("ms,state,fault,rx_frames,tx_sent,txq_max,tx_dropped,mc_step_cycles_max,bus_off,tx_flushed\r\n");

  mc_params = MC_DEFAULT_PARAMS;
#ifdef OC_MC_CRANE
  mc_params.crane = true;
  leds_init();
#endif
  mc_init(&mc, &mc_params);
  uint32_t next = HAL_GetTick() + MC_PERIOD_MS;
  uint32_t next_report = HAL_GetTick() + REPORT_MS;


/* USER CODE WHILE */
  while (1)
  {
    const uint32_t now = HAL_GetTick();

    can_poll_rx(now);
    can_bus_off_recover();
    can_drain();
    uart_pump();

    /* Wrap-safe: true once `now` has reached `next`. */
    if ((int32_t)(now - next) >= 0)
    {
      next += MC_PERIOD_MS;

      J1939Frame out[MC_STEP_MAX_FRAMES];
      const uint32_t c0 = DWT->CYCCNT;
      const size_t n = mc_step(&mc, now, out, sizeof(out) / sizeof(out[0]));
      const uint32_t dc = DWT->CYCCNT - c0;   /* wrap-safe */
      if (dc > mc_step_cycles_max) { mc_step_cycles_max = dc; }
      for (size_t k = 0U; k < n; k++)
      {
        can_send(&out[k]);
      }
      can_drain();
#ifdef OC_MC_CRANE
      leds_update(now);
#endif
    }
    if ((int32_t)(now - next_report) >= 0)
    {
      next_report += REPORT_MS;
      report_row(now);
    }
