/*
 * Standalone UART0 receive diagnostic.
 *
 * This image does not start FreeRTOS, line following, I2C, or the motor UART.
 * PA10 is UART0 TX and PA11 is UART0 RX at 115200 8N1.
 */

#include "ti_msp_dl_config.h"

#include <stddef.h>
#include <stdint.h>

#define RX_LINE_CAPACITY 64U

static void uart_send_byte(uint8_t byte)
{
    DL_UART_Main_transmitDataBlocking(UART_0_INST, byte);
}

static void uart_send_text(const char *text)
{
    while (*text != '\0') {
        uart_send_byte((uint8_t) *text);
        ++text;
    }
}

static void uart_send_u32(uint32_t value)
{
    char digits[10];
    size_t length = 0U;

    do {
        digits[length++] = (char) ('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U);

    while (length != 0U) {
        uart_send_byte((uint8_t) digits[--length]);
    }
}

static void uart_report_line(const uint8_t *line, size_t length,
                             uint32_t line_count, uint32_t byte_count)
{
    uart_send_text("# RX_LINE:");
    uart_send_u32(line_count);
    uart_send_text(" LEN:");
    uart_send_u32((uint32_t) length);
    uart_send_text(" TOTAL:");
    uart_send_u32(byte_count);
    uart_send_text(" DATA:");

    for (size_t index = 0U; index < length; ++index) {
        uart_send_byte(line[index]);
    }
    uart_send_text("\r\n");
}

int main(void)
{
    uint8_t line[RX_LINE_CAPACITY];
    size_t line_length = 0U;
    uint32_t byte_count = 0U;
    uint32_t line_count = 0U;

    SYSCFG_DL_init();

    /* Make the test independent of generated pin-init ordering. */
    DL_UART_Main_disable(UART_0_INST);
    DL_GPIO_initPeripheralOutputFunction(
        GPIO_UART_0_IOMUX_TX, GPIO_UART_0_IOMUX_TX_FUNC);
    DL_GPIO_initPeripheralInputFunction(
        GPIO_UART_0_IOMUX_RX, GPIO_UART_0_IOMUX_RX_FUNC);
    DL_UART_Main_setRXFIFOThreshold(
        UART_0_INST, DL_UART_MAIN_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_enable(UART_0_INST);

    uart_send_text("\r\n# UART0_RX_TEST READY PA10=TX PA11=RX BAUD=115200\r\n");
    uart_send_text("# SEND ASCII TEXT FOLLOWED BY CR OR LF\r\n");

    for (;;) {
        uint8_t received;

        if (!DL_UART_Main_receiveDataCheck(UART_0_INST, &received)) {
            continue;
        }

        ++byte_count;
        if (received == '\r' || received == '\n') {
            if (line_length != 0U) {
                ++line_count;
                uart_report_line(line, line_length, line_count, byte_count);
                line_length = 0U;
            }
        } else if (line_length < RX_LINE_CAPACITY) {
            line[line_length++] = received;
        }
    }
}
