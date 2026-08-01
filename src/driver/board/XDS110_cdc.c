/*
 *  ======== XDS110_cdc.c ========
 *  XDS110 CDC-UART backchannel driver  (UART0: PA10 TX, PA11 RX, 115200-8N1).
 *
 *  TX: DMA channel 0, triggered by UART0 TXIFG.  Non-blocking;
 *      FreeRTOS binary semaphore signals completion from ISR.
 *  RX: interrupt-driven ring buffer. The ISR drains the small hardware FIFO
 *      immediately so complete 115200-baud commands survive the 10 ms
 *      controller period.
 *
 *  SysConfig UART DMA setup (empty.syscfg):
 *    UART1.enableDMATX          = true
 *    UART1.enabledDMATXTriggers = "DL_UART_DMA_INTERRUPT_TX"
 *    UART1.DMA_CHANNEL_TX.peripheral.$assign = "DMA_CH0"
 *    → SysConfig generates DMA_CH0 with trigger = UART_0_INST_DMA_TRIGGER
 *      (= DMA_UART0_TX_TRIG) and triggerType = EXTERNAL.
 */

#include "include/XDS110_cdc.h"
#include "ti_msp_dl_config.h"

#include <FreeRTOS.h>
#include <semphr.h>

#include <string.h>
#include <stdbool.h>

/* DMA channel — SysConfig-generated constant */
#define TX_CHAN_ID      DMA_CH0_CHAN_ID    /* 0 */

/* TX buffer for DMA (persistent — DMA reads from it asynchronously) */
#define TX_BUF_SIZE     UART_TX_BUF_SIZE    /* from XDS110_cdc.h */
static uint8_t  g_tx_buf[TX_BUF_SIZE];
static volatile bool g_tx_busy = false;
static SemaphoreHandle_t g_tx_done_sem = NULL;

/* UART0's hardware FIFO is too small to hold a complete command until the
 * 100 Hz control task next runs. This single-producer (ISR), single-consumer
 * (task) ring keeps RX independent of task scheduling and uses no RTOS API in
 * the interrupt handler. The power-of-two size leaves 127 usable bytes. */
#define RX_RING_SIZE 128U
static uint8_t g_rx_buf[RX_RING_SIZE];
static volatile uint16_t g_rx_head = 0U;
static volatile uint16_t g_rx_tail = 0U;
static volatile uint32_t g_rx_dropped = 0U;

static bool uart_rx_ring_push(uint8_t byte)
{
    uint16_t head = g_rx_head;
    uint16_t next = (uint16_t)((head + 1U) & (RX_RING_SIZE - 1U));

    if (next == g_rx_tail) {
        g_rx_dropped++;
        return false;
    }

    g_rx_buf[head] = byte;
    g_rx_head = next;
    return true;
}

static bool uart_rx_ring_pop(uint8_t *byte)
{
    if (byte == NULL) {
        return false;
    }

    uint16_t tail = g_rx_tail;
    if (tail == g_rx_head) {
        return false;
    }

    *byte = g_rx_buf[tail];
    g_rx_tail = (uint16_t)((tail + 1U) & (RX_RING_SIZE - 1U));
    return true;
}

/* ---- DMA interrupt handler ---- */
void DMA_IRQHandler(void)
{
    switch (DL_DMA_getPendingInterrupt(DMA)) {
        case DL_DMA_EVENT_IIDX_DMACH0:
            DL_DMA_clearInterruptStatus(DMA, DL_DMA_INTERRUPT_CHANNEL0);
            DL_DMA_disableChannel(DMA, TX_CHAN_ID);
            DL_UART_disableDMATransmitEvent(UART_0_INST);
            g_tx_busy = false;
            if (g_tx_done_sem != NULL) {
                BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                xSemaphoreGiveFromISR(g_tx_done_sem, &xHigherPriorityTaskWoken);
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
            }
            break;
        default:
            break;
    }
}

/* ---- UART0 receive interrupt handler ---- */
void UART_0_INST_IRQHandler(void)
{
    uint8_t received;

    /* Drain every pending byte. At the one-entry threshold this normally
     * handles one byte, while the loop also recovers cleanly from latency. */
    while (DL_UART_Main_receiveDataCheck(UART_0_INST, &received)) {
        (void)uart_rx_ring_push(received);
    }
}

/* ---- public API ---- */

void uart_init(void)
{
    /* Re-assert the exact PA10/PA11 setup proven by the standalone hardware
     * test.  Keeping this in the UART driver makes receive independent of
     * other application initialization and leaves line following untouched. */
    NVIC_DisableIRQ(UART_0_INST_INT_IRQN);
    DL_UART_Main_disableInterrupt(
        UART_0_INST, DL_UART_MAIN_INTERRUPT_RX);
    DL_UART_Main_disable(UART_0_INST);
    DL_GPIO_initPeripheralOutputFunction(
        GPIO_UART_0_IOMUX_TX, GPIO_UART_0_IOMUX_TX_FUNC);
    DL_GPIO_initPeripheralInputFunction(
        GPIO_UART_0_IOMUX_RX, GPIO_UART_0_IOMUX_RX_FUNC);
    DL_UART_Main_setRXFIFOThreshold(
        UART_0_INST, DL_UART_MAIN_RX_FIFO_LEVEL_ONE_ENTRY);

    g_rx_head = 0U;
    g_rx_tail = 0U;
    g_rx_dropped = 0U;

    DL_UART_Main_enable(UART_0_INST);

    /* Discard any byte left by the boot/debug connection before accepting
     * host commands, then let the ISR protect subsequent bursts. */
    {
        uint8_t stale;
        while (DL_UART_Main_receiveDataCheck(UART_0_INST, &stale)) {
        }
    }
    DL_UART_Main_enableInterrupt(
        UART_0_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);

    DL_DMA_enableInterrupt(DMA, DL_DMA_INTERRUPT_CHANNEL0);
    NVIC_EnableIRQ(DMA_INT_IRQn);

    g_tx_done_sem = xSemaphoreCreateBinary();
}

/*
 * ---- Non-blocking DMA TX ----
 */

BaseType_t uart_send_async(const uint8_t *data, size_t len, TickType_t timeout)
{
    if (len == 0 || len > TX_BUF_SIZE) { return pdFALSE; }

    /* Wait for previous transfer (block on semaphore) */
    if (g_tx_busy) {
        if (xSemaphoreTake(g_tx_done_sem, timeout) != pdTRUE) {
            return pdFALSE;
        }
    }

    /* Copy to DMA-safe buffer */
    memcpy(g_tx_buf, data, len);

    /* Arm DMA */
    g_tx_busy = true;
    DL_DMA_setSrcAddr(DMA, TX_CHAN_ID, (uint32_t) g_tx_buf);
    DL_DMA_setDestAddr(DMA, TX_CHAN_ID, (uint32_t) &UART_0_INST->TXDATA);
    DL_DMA_setTransferSize(DMA, TX_CHAN_ID, (uint16_t) len);
    DL_DMA_enableChannel(DMA, TX_CHAN_ID);
    DL_UART_enableDMATransmitEvent(UART_0_INST);

    return pdTRUE;
}

/*
 * ---- RX ring consumer (non-blocking) ----
 */

bool uart_try_recv_byte(uint8_t *byte)
{
    return uart_rx_ring_pop(byte);
}
