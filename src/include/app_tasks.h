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
#include "control_trace.h"
#include <stdbool.h>
#include <stdint.h>

/* Build the UART0 stream for the lap-delimited Auto PID hardware profile. */
#define LINE_PID_TUNING_ENABLED 1

void vBlueTask(void *pvParameters);
void vGreenTask(void *pvParameters);
void vLoggerTask(void *pvParameters);
void vI2CScanTask(void *pvParameters);
void vMotorInitTask(void *pvParameters);
void vLSM6DSV16XSyncTask(void *pvParameters);
void vMotorSyncTask(void *pvParameters);
void vCarCtrlTask(void *pvParameters);
void vMotorSafetyTask(void *pvParameters);
void vStatsTask(void *pvParameters);
void vLine8SyncTask(void *pvParameters);

typedef enum {
    CAR_CTRL_WARMUP = 0,
    CAR_CTRL_WAIT_START,
    CAR_CTRL_RUNNING,
    CAR_CTRL_FINISHED,
    CAR_CTRL_LINE_LOST,
    CAR_CTRL_TUNING_STOPPED,
    CAR_CTRL_TUNING_TIMEOUT,
    CAR_CTRL_CONTROL_FAULT
} CarCtrlState;

typedef struct {
    uint32_t sequence;
    uint8_t  mask;
    uint8_t  active_count;
    int16_t  position;
    int16_t  error;
} LineTelemetrySnapshot;

typedef struct {
    uint32_t sequence;
    float    speed_left_mm_s;
    float    speed_right_mm_s;
    int16_t  encoder_10ms_left;
    int16_t  encoder_10ms_right;
} MotorTelemetrySnapshot;

/* Coherent 100 Hz samples published after each complete shadow update. */
bool app_line_telemetry_read(LineTelemetrySnapshot *snapshot);
bool app_motor_telemetry_read(MotorTelemetrySnapshot *snapshot);

/* Non-blocking controller-trace consumer API used by the logger task. */
bool app_control_trace_pop(ControlTraceSample *sample,
                           uint32_t *ring_dropped);
uint16_t app_control_trace_pending(void);
/* Command acknowledgements are queued so STATUS/SET/STOP cannot overwrite. */
bool app_tuning_ack_pop(ControlTuningAck *ack);

/* ── Controller state (read by logger) ── */
extern float g_ctrl_speed_left;
extern float g_ctrl_speed_right;
extern float g_ctrl_err_left;
extern float g_ctrl_err_right;
extern volatile CarCtrlState g_ctrl_state;
extern volatile uint32_t g_ctrl_elapsed_ms;

#endif /* APP_TASKS_H */
