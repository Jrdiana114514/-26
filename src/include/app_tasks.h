/*
 *  ======== app_tasks.h ========
 *  Application task declarations.
 *
 *  Files:
 *    task_indicator.c  — LED heartbeat + logger telemetry output
 *    task_init.c       — one-shot init (I2C scan, motor config)
 *    task_telemetry.c  — sensor telemetry (IMU sync, motor sync, line8 sync, stats)
 *    task_control.c    — car speed / steering control
 */

#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <FreeRTOS.h>
#include <task.h>
#include <stdint.h>

void vBlueTask(void *pvParameters);
void vGreenTask(void *pvParameters);
void vLoggerTask(void *pvParameters);
void vI2CScanTask(void *pvParameters);
void vMotorInitTask(void *pvParameters);
void vLSM6DSV16XSyncTask(void *pvParameters);
void vMotorSyncTask(void *pvParameters);
void vCarCtrlTask(void *pvParameters);
void vStatsTask(void *pvParameters);
void vLine8SyncTask(void *pvParameters);

typedef enum {
    CAR_CTRL_WARMUP = 0,
    CAR_CTRL_WAIT_START,
    CAR_CTRL_RUNNING,
    CAR_CTRL_FINISHED,
    CAR_CTRL_LINE_LOST
} CarCtrlState;

/* ── Controller state (read by logger) ── */
extern volatile float g_ctrl_speed_left;
extern volatile float g_ctrl_speed_right;
extern volatile int16_t g_ctrl_fpos;
extern volatile float g_ctrl_steering;
extern volatile float g_ctrl_base_speed;
extern volatile CarCtrlState g_ctrl_state;
extern volatile uint32_t g_ctrl_elapsed_ms;

#endif /* APP_TASKS_H */
