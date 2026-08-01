/*
 *  ======== task_indicator.c ========
 *  LED heartbeat + logger telemetry output.
 *
 *  vBlueTask   — blink blue LED (PB3) @ 750ms
 *  vGreenTask  — blink green LED (PB2) @ 1000ms
 *  vLoggerTask — prints 20 Hz tuner traces while running, 2 Hz otherwise
 */

#include "include/app_tasks.h"
#include "include/build_in_led.h"
#include "include/led_reg.h"
#include "include/XDS110_cdc.h"
#include "include/imu_shadow.h"
#include "include/motor_driver_uart.h"
#include "include/line8_reg.h"

extern void i2c_scan_print_results(void);

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <stdio.h>

/* ---- Semaphores (created in main.c) ---- */
extern SemaphoreHandle_t g_scanDoneSem;
extern SemaphoreHandle_t g_motorDoneSem;

#define LOGGER_PERIOD_MS          10U
#define LOGGER_IDLE_LOG_DIVIDER   50U

static void logger_send_legacy_status(void)
{
    char buf[UART_TX_BUF_SIZE];
    unsigned long ticks = xTaskGetTickCount();
    unsigned long secs = ticks / configTICK_RATE_HZ;
    unsigned long ms =
        (ticks % configTICK_RATE_HZ) * 1000UL / configTICK_RATE_HZ;

    LineTelemetrySnapshot line = {0};
    MotorTelemetrySnapshot motor = {0};
    (void)app_line_telemetry_read(&line);
    (void)app_motor_telemetry_read(&motor);

    uint16_t msync = motor_get_smooth_sync_rate();
    int n = snprintf(buf,
                     sizeof(buf),
                     "[%lu.%03lus] state:%u run:%lums | "
                     "line mask:0x%02X cnt:%u pos:%d err:%+d ctrl:%+.0f | "
                     "cmd L:%.0f R:%.0f | wheel L:%.0f R:%.0f | "
                     "d10 L:%+d R:%+d msync:%u\r\n",
                     secs,
                     ms,
                     (unsigned int)g_ctrl_state,
                     (unsigned long)g_ctrl_elapsed_ms,
                     (unsigned int)line.mask,
                     (unsigned int)line.active_count,
                     (int)line.position,
                     (int)line.error,
                     (double)g_ctrl_err_left,
                     (double)g_ctrl_speed_left,
                     (double)g_ctrl_speed_right,
                     (double)motor.speed_left_mm_s,
                     (double)motor.speed_right_mm_s,
                     (int)motor.encoder_10ms_left,
                     (int)motor.encoder_10ms_right,
                     (unsigned int)msync);

    if (n > 0 && (size_t)n < sizeof(buf)) {
        (void)uart_send_async((const uint8_t *)buf, (size_t)n, 0);
    }
}

/* ── Blue LED blink ── */
void vBlueTask(void *pvParameters)
{
    (void) pvParameters;
    for (;;) {
        blue_led_toggle();
        led_inc_blue();
        vTaskDelay(pdMS_TO_TICKS(750));
    }
}

/* ── Green LED blink ── */
void vGreenTask(void *pvParameters)
{
    (void) pvParameters;
    for (;;) {
        green_led_toggle();
        led_inc_green();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* Logger task (prio 1): 20 Hz tuner trace while running, 2 Hz status otherwise.
 *
 *  Waits for:
 *   1. g_scanDoneSem  from vI2CScanTask  (I2C bus scan done)
 *   2. g_motorDoneSem from vMotorInitTask (motor config done, DMA-UART safe) */
void vLoggerTask(void *pvParameters)
{
    (void) pvParameters;

    uart_send_async((const uint8_t *)
        "MSPM0G3507 FreeRTOS — I2C Scan\r\n", 35, 0);

    /* Wait for I2C scan */
    xSemaphoreTake(g_scanDoneSem, portMAX_DELAY);
    i2c_scan_print_results();

    /* Wait for motor init to finish before printing encoder data */
    xSemaphoreTake(g_motorDoneSem, portMAX_DELAY);

    /* Read battery voltage (UART health check) and print */
    {
        uint16_t raw = motor_read_battery_voltage();
        char buf[64];
        int n = snprintf(buf, sizeof(buf),
                         "Motor battery: %u.%uV\r\n",
                         (unsigned int)(raw / 10U),
                         (unsigned int)(raw % 10U));
        if (n > 0 && (size_t) n < sizeof(buf)) {
            uart_send_async((const uint8_t *) buf, (size_t) n, 0);
        }
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    TickType_t xLastWakeTime = xTaskGetTickCount();
    CarCtrlState previous_state = g_ctrl_state;
    uint16_t idle_log_divider = LOGGER_IDLE_LOG_DIVIDER;
    uint32_t uart_dropped_samples = 0U;
#if LINE_PID_TUNING_ENABLED
    (void)uart_dropped_samples;
#endif
    bool trace_header_pending = false;
    bool run_end_pending = false;
    CarCtrlState run_end_state = CAR_CTRL_WAIT_START;
    bool tuning_ack_pending = false;
    ControlTuningAck tuning_ack = {0};
    uint32_t reported_uart1_tx_timeouts = 0U;

#if LINE_PID_TUNING_ENABLED
    static const char trace_header[] = "# RUN_START\r\n";
#else
    static const char trace_header[] =
        "TRACE v1 fields in README\r\n";
#endif

    for (;;) {
        CarCtrlState state = g_ctrl_state;
        uint32_t uart1_tx_timeouts = motor_get_uart_tx_timeout_count();
        if (state == CAR_CTRL_RUNNING && previous_state != CAR_CTRL_RUNNING) {
            trace_header_pending = true;
        }
        if (state != CAR_CTRL_RUNNING && previous_state == CAR_CTRL_RUNNING) {
            run_end_pending = true;
            run_end_state = state;
        }

        if (!tuning_ack_pending) {
            tuning_ack_pending = app_tuning_ack_pop(&tuning_ack);
        }

        /* Command ACKs outrank telemetry so STOP can be verified promptly. */
        if (tuning_ack_pending) {
            char ack_buf[UART_TX_BUF_SIZE];
            size_t ack_length = control_trace_format_tuning_ack(
                ack_buf, sizeof(ack_buf), &tuning_ack);
            if (ack_length != 0U &&
                uart_send_async((const uint8_t *)ack_buf,
                                ack_length,
                                0) == pdTRUE) {
                tuning_ack_pending = false;
            }
            idle_log_divider = 0U;
        } else if (trace_header_pending) {
            if (uart_send_async((const uint8_t *)trace_header,
                                sizeof(trace_header) - 1U,
                                0) == pdTRUE) {
                trace_header_pending = false;
            }
            idle_log_divider = 0U;
        } else if (uart1_tx_timeouts != reported_uart1_tx_timeouts) {
            char timeout_buf[48];
            int timeout_length = snprintf(
                timeout_buf,
                sizeof(timeout_buf),
                "# UART1_TX_TIMEOUT:%lu\r\n",
                (unsigned long)uart1_tx_timeouts);
            if (timeout_length > 0 &&
                (size_t)timeout_length < sizeof(timeout_buf) &&
                uart_send_async((const uint8_t *)timeout_buf,
                                (size_t)timeout_length,
                                0) == pdTRUE) {
                reported_uart1_tx_timeouts = uart1_tx_timeouts;
            }
            idle_log_divider = 0U;
        } else if (app_control_trace_pending() != 0U) {
            ControlTraceSample sample;
            uint32_t ring_dropped = 0U;

            if (app_control_trace_pop(&sample, &ring_dropped)) {
                char trace_buf[UART_TX_BUF_SIZE];
                size_t length =
#if LINE_PID_TUNING_ENABLED
                    control_trace_format_pid_tuner_csv(
                        trace_buf,
                        sizeof(trace_buf),
                        &sample);
#else
                    control_trace_format_csv(
                    trace_buf,
                    sizeof(trace_buf),
                    &sample,
                    ring_dropped,
                    uart_dropped_samples);
#endif

                if (length == 0U ||
                    uart_send_async((const uint8_t *)trace_buf,
                                    length,
                                    0) != pdTRUE) {
                    uart_dropped_samples++;
                }
            }
            idle_log_divider = 0U;
        } else if (run_end_pending) {
            const char *result = "UNKNOWN";
            if (run_end_state == CAR_CTRL_FINISHED) {
                result = "FINISHED";
            } else if (run_end_state == CAR_CTRL_LINE_LOST) {
                result = "LINE_LOST";
            } else if (run_end_state == CAR_CTRL_TUNING_STOPPED) {
                result = "HOST_STOP";
            } else if (run_end_state == CAR_CTRL_TUNING_TIMEOUT) {
                result = "RUN_TIMEOUT";
            } else if (run_end_state == CAR_CTRL_CONTROL_FAULT) {
                result = "CONTROL_FAULT";
            }

            char end_buf[40];
            int end_length = snprintf(end_buf,
                                      sizeof(end_buf),
                                      "# RUN_END:%s\r\n",
                                      result);
            if (end_length > 0 &&
                (size_t)end_length < sizeof(end_buf) &&
                uart_send_async((const uint8_t *)end_buf,
                                (size_t)end_length,
                                0) == pdTRUE) {
                run_end_pending = false;
            }
            idle_log_divider = 0U;
        } else if (state != CAR_CTRL_RUNNING) {
            if (idle_log_divider >= LOGGER_IDLE_LOG_DIVIDER - 1U) {
                logger_send_legacy_status();
                idle_log_divider = 0U;
            } else {
                idle_log_divider++;
            }
        }

        previous_state = state;
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(LOGGER_PERIOD_MS));
    }
}
