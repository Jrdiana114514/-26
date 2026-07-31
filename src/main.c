/*
 *  ======== main.c ========
 *  Minimal FreeRTOS demo — two LEDs blinking asynchronously.
 *
 *  Blue LED (PB3): 500ms period (task priority 1)
 *  Green LED (PB2): 500ms period, 250ms phase offset (task priority 1)
 *
 *  Uses DriverLib DL_GPIO_* directly via build_in_led.c.
 *  Tasks are implemented in src/software/task.c.
 */

#include "ti_msp_dl_config.h"
#include "include/app_tasks.h"
#include "include/app_hooks.h"
#include "include/XDS110_cdc.h"
#include "include/i2c_scanner_reg.h"

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>

extern void i2c_test_init(void);

#define DELAY_100MS_CYCLES  (3200000U)

/* ---- Semaphore: I2C scan done → consumers can proceed ---- */
SemaphoreHandle_t g_scanDoneSem = NULL;

/* ---- Semaphore: motor init done → Logger can read encoder data ---- */
SemaphoreHandle_t g_motorDoneSem = NULL;

/* ---- Semaphore: motor init done → MotorSync can start periodic sync ---- */
SemaphoreHandle_t g_motorSyncSem = NULL;

/* ---- Binary semaphore: MotorSync done → CarCtrl runs PID ---- */
SemaphoreHandle_t g_ctrlSyncSem = NULL;

int main(void)
{
    /* ---- Hardware init ---- */
    SYSCFG_DL_init();
    uart_init();
    i2c_test_init();

    /* Create semaphore BEFORE scheduler starts.
     * Counting semaphore: max 2, initial 0.  vI2CScanTask gives it once
     * after scan+init; both vLSM6DSV16XSyncTask and vLoggerTask can take. */
    g_scanDoneSem = xSemaphoreCreateCounting(2, 0);

    /* Binary semaphore: motor init done → Logger can safely print encoder data.
     * Initial 0 — Logger blocks until vMotorInitTask gives it. */
    g_motorDoneSem = xSemaphoreCreateBinary();

    /* Binary semaphore: motor init done → MotorSync can start periodic sync.
     * Initial 0 — MotorSync blocks until vMotorInitTask gives it. */
    g_motorSyncSem = xSemaphoreCreateBinary();

    /* Binary semaphore: MotorSync → CarCtrl handshake.
     * Initial 0 — CarCtrl blocks until MotorSync gives it. */
    g_ctrlSyncSem = xSemaphoreCreateBinary();

    /* ---- Create application tasks ---- */
    BaseType_t xReturn;

    xReturn = xTaskCreate(vBlueTask,   "BlueLED",  configMINIMAL_STACK_SIZE,
                          NULL,        1,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vGreenTask,  "GreenLED", configMINIMAL_STACK_SIZE,
                          NULL,        1,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vI2CScanTask, "I2CScan",  configMINIMAL_STACK_SIZE * 2,
                          NULL,        2,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vLSM6DSV16XSyncTask, "L6Sync",  configMINIMAL_STACK_SIZE * 4,
                          NULL,        3,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vMotorInitTask, "MotorInit", configMINIMAL_STACK_SIZE * 6,
                          NULL,        2,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vMotorSyncTask, "MotorSync", configMINIMAL_STACK_SIZE * 4,
                          NULL,        3,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vCarCtrlTask, "CarCtrl",   configMINIMAL_STACK_SIZE * 4,
                          NULL,        3,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vMotorSafetyTask, "MotorSafe", configMINIMAL_STACK_SIZE * 2,
                          NULL,        4,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vLoggerTask, "Logger",   configMINIMAL_STACK_SIZE * 4,
                          NULL,        1,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vStatsTask, "Stats",    configMINIMAL_STACK_SIZE,
                          NULL,        1,          NULL);
    configASSERT(xReturn == pdPASS);

    xReturn = xTaskCreate(vLine8SyncTask, "Line8Sync", configMINIMAL_STACK_SIZE * 4,
                          NULL,        3,          NULL);
    configASSERT(xReturn == pdPASS);

    /* ---- Start FreeRTOS scheduler (never returns) ---- */
    vTaskStartScheduler();

    /* Should never reach here */
    for (;;) {}
}
