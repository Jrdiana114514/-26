/*
 *  ======== task_control.c ========
 *  Safe 100 Hz car controller for the H-problem oval track.
 *
 *  Boot flow:
 *    sensor warm-up (20 s) -> wait for a debounced PA18 press -> follow line
 *    -> enable finish detection after 5 s -> stop on the next A marker.
 *
 *  The outer controller reproduces Sun's weighted-position low-pass, direct
 *  PD, black-count speed scheduling, large-offset slowdown, and line-loss
 *  hold. Wheel commands remain mm/s targets for this car's driver-board PID.
 */

#include "ti_msp_dl_config.h"

#include "include/app_tasks.h"
#include "include/line_follow_logic.h"
#include "include/motor_driver_uart.h"
#include "include/motor_driver_reg.h"
#include "include/line8_reg.h"

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <stdbool.h>
#include <stdint.h>

/* ---- Semaphores ---- */
extern SemaphoreHandle_t g_ctrlSyncSem;

/* ---- Controller state (read by logger task) ---- */
volatile float g_ctrl_speed_left  = 0.0f;
volatile float g_ctrl_speed_right = 0.0f;
volatile int16_t g_ctrl_fpos      = 0;
volatile float g_ctrl_steering    = 0.0f;
volatile float g_ctrl_base_speed  = 0.0f;

volatile CarCtrlState g_ctrl_state = CAR_CTRL_WARMUP;
volatile uint32_t g_ctrl_elapsed_ms = 0U;

#define LINE_SENSOR_WARMUP_MS         20000U
#define BUTTON_DEBOUNCE_CYCLES        3U

static bool start_button_is_pressed(void)
{
    /* PA18 is configured with an internal pull-down: pressed = logic high. */
    return DL_GPIO_readPins(KEY_PORT, KEY_PIN_18_PIN) != 0U;
}

static uint32_t elapsed_ms(TickType_t start, TickType_t now)
{
    TickType_t elapsed_ticks = now - start;
    return (uint32_t)(((uint64_t)elapsed_ticks * 1000ULL) /
                      (uint64_t)configTICK_RATE_HZ);
}

static void publish_stop(void)
{
    g_ctrl_speed_left = 0.0f;
    g_ctrl_speed_right = 0.0f;
    g_ctrl_steering = 0.0f;
    g_ctrl_base_speed = 0.0f;
    motor_send_stop();
}

/* ── Car Speed Control Task (prio 3): 100Hz ── */
void vCarCtrlTask(void *pvParameters)
{
    (void) pvParameters;

    xSemaphoreTake(g_ctrlSyncSem, portMAX_DELAY);

    if (!motor_is_initialized()) {
        vTaskDelete(NULL);
    }

    TickType_t xLastWakeTime = xTaskGetTickCount();
    TickType_t run_start_tick = 0U;

    LineFollowController controller;
    line_follow_reset(&controller);

    LineFinishDetector finish_detector;
    line_finish_reset(&finish_detector);

    bool button_released = false;
    uint8_t button_press_cycles = 0U;

    publish_stop();

    for (;;) {
        TickType_t now = xTaskGetTickCount();
        bool pressed = start_button_is_pressed();

        if (g_ctrl_state == CAR_CTRL_WARMUP) {
            if (now >= pdMS_TO_TICKS(LINE_SENSOR_WARMUP_MS)) {
                g_ctrl_state = CAR_CTRL_WAIT_START;
            }
        } else if (g_ctrl_state == CAR_CTRL_WAIT_START) {
            if (!pressed) {
                button_released = true;
                button_press_cycles = 0U;
            } else if (button_released &&
                       button_press_cycles < BUTTON_DEBOUNCE_CYCLES) {
                button_press_cycles++;
            }

            if (button_press_cycles >= BUTTON_DEBOUNCE_CYCLES &&
                line8_get_mask() != 0U) {
                line_follow_reset(&controller);
                line_finish_reset(&finish_detector);
                run_start_tick = now;
                g_ctrl_elapsed_ms = 0U;
                g_ctrl_state = CAR_CTRL_RUNNING;
                button_released = false;
                button_press_cycles = 0U;
            }
        } else if (g_ctrl_state == CAR_CTRL_RUNNING) {
            uint8_t line_mask = line8_get_mask();
            LineFollowOutput output =
                line_follow_step(&controller,
                                 line_mask,
                                 LINE_FOLLOW_CRUISE_SPEED_MM_S);

            g_ctrl_elapsed_ms = elapsed_ms(run_start_tick, now);
            g_ctrl_fpos = output.filtered_position;
            g_ctrl_steering = output.steering_mm_s;
            g_ctrl_base_speed = output.base_speed_mm_s;

            if (line_finish_update(&finish_detector,
                                   output.kind,
                                   g_ctrl_elapsed_ms)) {
                g_ctrl_state = CAR_CTRL_FINISHED;
                publish_stop();
            } else if (output.should_stop) {
                g_ctrl_state = CAR_CTRL_LINE_LOST;
                publish_stop();
            } else {
                g_ctrl_speed_left = output.left_mm_s;
                g_ctrl_speed_right = output.right_mm_s;
                motor_send_speed_mm_s(output.left_mm_s, output.right_mm_s);
            }
        } else {
            /*
             * Keep the terminal state and elapsed time visible. A deliberate
             * debounced press returns to WAIT_START; that state then requires
             * a release and a second press before another run can begin.
             */
            if (pressed && button_press_cycles < BUTTON_DEBOUNCE_CYCLES) {
                button_press_cycles++;
            } else if (!pressed) {
                button_press_cycles = 0U;
            }

            if (button_press_cycles >= BUTTON_DEBOUNCE_CYCLES) {
                button_released = false;
                button_press_cycles = 0U;
                g_ctrl_state = CAR_CTRL_WAIT_START;
            }
        }

        vTaskDelayUntil(&xLastWakeTime,
                        pdMS_TO_TICKS(LINE_FOLLOW_CONTROL_PERIOD_MS));
    }
}
