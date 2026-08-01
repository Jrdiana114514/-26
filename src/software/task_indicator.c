/*
 *  ======== task_indicator.c ========
 *  LED heartbeat + logger telemetry output.
 *
 *  vBlueTask   — blink blue LED (PB3) @ 750ms
 *  vGreenTask  — blink green LED (PB2) @ 1000ms
 *  vLoggerTask — prints compact line/motor tuning telemetry via DMA-UART @ 2Hz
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

/* ── Logger task (prio 1): compact line/motor telemetry via DMA-UART @ 2Hz ──
 *
 *  Waits for:
 *   1. g_scanDoneSem  from vI2CScanTask  (I2C bus scan done)
 *   2. g_motorDoneSem from vMotorInitTask (motor config done, DMA-UART safe) */
void vLoggerTask(void *pvParameters)
{
    (void) pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();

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

    for (;;) {
        char buf[UART_TX_BUF_SIZE];
        unsigned long ticks = xTaskGetTickCount();
        unsigned long secs  = ticks / configTICK_RATE_HZ;
        unsigned long ms    = (ticks % configTICK_RATE_HZ) * 1000UL / configTICK_RATE_HZ;

        /* Motor speed + encoder data — read from shadow register */
        float   spdL_mm_s  = motor_get_speed_left_mm_s();
        float   spdR_mm_s  = motor_get_speed_right_mm_s();

        uint16_t msync    = motor_get_smooth_sync_rate();
        int16_t enc10ms_left  = motor_get_encoder_10ms_left();
        int16_t enc10ms_right = motor_get_encoder_10ms_right();

        /* Line8 sensor data — read from shadow register */
        int16_t  line_pos   = line8_get_position();
        int16_t  line_err   = line8_get_error();
        uint8_t  line_mask  = line8_get_mask();
        uint8_t  line_cnt   = line8_get_active_count();
        /* Controller state */
        float ctrl_spdL = g_ctrl_speed_left;
        float ctrl_spdR = g_ctrl_speed_right;
        int16_t ctrl_fpos = g_ctrl_fpos;
        float ctrl_steering = g_ctrl_steering;
        float ctrl_base_speed = g_ctrl_base_speed;

        int n = snprintf(buf, sizeof(buf),
                         "[%lu.%03lus] state:%u run:%lums | "
                         "line mask:0x%02X cnt:%u pos:%d err:%+d | "
                         "fpos:%+d steer:%+.1f base:%.1f | "
                         "cmd L:%.0f R:%.0f | wheel L:%.0f R:%.0f | "
                         "d10 L:%+d R:%+d msync:%u\r\n",
                         secs, ms,
                         (unsigned int)g_ctrl_state,
                         (unsigned long)g_ctrl_elapsed_ms,
                         (unsigned int) line_mask,
                         (unsigned int) line_cnt,
                         (int) line_pos,
                         (int) line_err,
                         (int) ctrl_fpos,
                         (double) ctrl_steering,
                         (double) ctrl_base_speed,
                         (double) ctrl_spdL, (double) ctrl_spdR,
                         (double) spdL_mm_s, (double) spdR_mm_s,
                         (int) enc10ms_left, (int) enc10ms_right,
                         (unsigned int) msync);

        if (n > 0 && (size_t) n < sizeof(buf)) {
            uart_send_async((const uint8_t *) buf, (size_t) n, 0);
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(500));
    }
}
