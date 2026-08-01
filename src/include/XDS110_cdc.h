/*
 *  ======== XDS110_cdc.h ========
 *  XDS110 CDC-UART backchannel driver  (UART0: PA10 TX, PA11 RX, 115200-8N1).
 *  TX: DMA non-blocking. RX: interrupt-backed ring, non-blocking consumer.
 */

#ifndef XDS110_CDC_H
#define XDS110_CDC_H

#include <FreeRTOS.h>

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

/* TX buffer size — shared between XDS110_cdc.c and callers */
#define UART_TX_BUF_SIZE  256

void uart_init(void);

/// Non-blocking DMA TX.  Returns immediately; DMA sends in background.
/// If previous transfer is still in flight, waits no longer than `timeout`.
/// Pass 0 for timeout to skip (returns pdFALSE) if DMA is busy.
BaseType_t uart_send_async(const uint8_t *data, size_t len, TickType_t timeout);

/// Attempts one RX byte without waiting. Returns false when the RX ring is empty.
bool uart_try_recv_byte(uint8_t *byte);

#endif /* XDS110_CDC_H */
