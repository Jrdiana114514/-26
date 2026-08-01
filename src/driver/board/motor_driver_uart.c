/*
 *  ======== motor_driver_uart.c ========
 *  4-Way Motor Driver Board Proxy — UART command/response.
 *
 *  The driver board has built-in PID.  Application sets PID params + target
 *  speed; the board controls motors closed-loop.  Direct PWM bypass is also
 *  available for testing.
 *
 *  Hardware:
 *    UART1: PA8 TX, PA9 RX @ 115200 8N1
 *
 *  Implementation: pure DriverLib + FreeRTOS queue (matching vendor's
 *  reference code in docs/4路电机驱动板/CarMove_USART/BSP/).
 *
 *  Protocol:
 *    Commands:  $cmd:args#         (no CR/LF — '#' is the terminator)
 *    Responses: $KEY:data#         (terminated by '#')
 *
 *    Board PID:
 *      $mpid:P,I,D#               — set PID parameters on board
 *      $spd:M1,M2,M3,M4#          — target wheel speed (mm/s)
 *
 *    Direct PWM:
 *      $pwm:M1,M2,M3,M4#          — raw PWM (-3600 ~ +3600)
 *
 *    Config:
 *      $mtype:N#  $deadzone:N#  $mline:N#  $mphase:N#  $wdiameter:F#
 *
 *    Upload (periodic responses):
 *      $upload:0,1,0#  →  $MTEP: every 10ms
 *
 *    Query:
 *      $read_vol#       →  $Battery:X.XXV#
 *
 *  Confirmed motor mapping:
 *    M2=RIGHT, M4=LEFT; positive speed drives both wheels forward.
 */

#include "include/motor_channel_map.h"
#include "include/motor_driver_uart.h"
#include "include/motor_protocol.h"
#include "ti_msp_dl_config.h"

#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include <semphr.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

/* ====================================================================
 *  UART1 hardware — PA8 TX / PA9 RX
 * ==================================================================== */

#define UART_1_INST          UART1
#define UART_1_IOMUX_RX      (IOMUX_PINCM20)
#define UART_1_IOMUX_RX_FUNC IOMUX_PINCM20_PF_UART1_RX
#define UART_1_IOMUX_TX      (IOMUX_PINCM19)
#define UART_1_IOMUX_TX_FUNC IOMUX_PINCM19_PF_UART1_TX

/* A complete speed command takes less than 3 ms at 115200 baud. Keep every
 * UART1 send bounded so a stuck peripheral cannot starve the logger and the
 * priority-4 motor safety task indefinitely. */
#define MOTOR_UART_TX_TIMEOUT_TICKS pdMS_TO_TICKS(4U)

/* ====================================================================
 *  RX — interrupt-driven byte queue (matching vendor's ISR pattern)
 * ==================================================================== */

#define RX_QUEUE_SIZE  256
static QueueHandle_t g_rx_queue = NULL;
static SemaphoreHandle_t g_tx_mutex = NULL;
/* Starts inhibited and is latched again by every stop path. */
static volatile bool g_motion_inhibited = true;
static volatile uint32_t g_tx_timeout_count = 0U;

static void motor_uart_note_tx_timeout(void)
{
    taskENTER_CRITICAL();
    if (g_tx_timeout_count != UINT32_MAX) {
        g_tx_timeout_count++;
    }
    taskEXIT_CRITICAL();
}

uint32_t motor_get_uart_tx_timeout_count(void)
{
    uint32_t count;
    taskENTER_CRITICAL();
    count = g_tx_timeout_count;
    taskEXIT_CRITICAL();
    return count;
}

void UART1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    switch (DL_UART_Main_getPendingInterrupt(UART_1_INST)) {
    case DL_UART_IIDX_RX: {
        uint8_t byte = DL_UART_Main_receiveData(UART_1_INST);
        xQueueSendFromISR(g_rx_queue, &byte, &xHigherPriorityTaskWoken);
        break;
    }
    default:
        break;
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* ---- Init UART1 (pure DriverLib, matching vendor BSP) ---- */

static bool g_uart_ready = false;

static bool motor_uart_init(void)
{
    if (g_uart_ready) return true;

    if (g_rx_queue == NULL) {
        g_rx_queue = xQueueCreate(RX_QUEUE_SIZE, sizeof(uint8_t));
    }
    if (g_rx_queue == NULL) return false;
    if (g_tx_mutex == NULL) {
        g_tx_mutex = xSemaphoreCreateMutex();
    }
    if (g_tx_mutex == NULL) return false;

    /* Power + reset */
    DL_UART_Main_reset(UART_1_INST);
    DL_UART_Main_enablePower(UART_1_INST);

    /* IOMUX */
    DL_GPIO_initPeripheralOutputFunction(UART_1_IOMUX_TX, UART_1_IOMUX_TX_FUNC);
    DL_GPIO_initPeripheralInputFunction(UART_1_IOMUX_RX, UART_1_IOMUX_RX_FUNC);

    /* Clock: BUSCLK / 1 = 32MHz */
    DL_UART_Main_ClockConfig clk = {
        .clockSel    = DL_UART_MAIN_CLOCK_BUSCLK,
        .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1,
    };
    DL_UART_Main_setClockConfig(UART_1_INST, &clk);

    /* UART: 8N1 */
    DL_UART_Main_Config cfg = {
        .mode        = DL_UART_MAIN_MODE_NORMAL,
        .direction   = DL_UART_MAIN_DIRECTION_TX_RX,
        .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
        .parity      = DL_UART_MAIN_PARITY_NONE,
        .wordLength  = DL_UART_MAIN_WORD_LENGTH_8_BITS,
        .stopBits    = DL_UART_MAIN_STOP_BITS_ONE,
    };
    DL_UART_Main_init(UART_1_INST, &cfg);

    /* Baud: 115200 @ 32MHz */
    DL_UART_Main_setOversampling(UART_1_INST, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART_1_INST, 17, 23);

    /* FIFOs */
    DL_UART_Main_enableFIFOs(UART_1_INST);
    DL_UART_Main_setRXFIFOThreshold(UART_1_INST, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART_1_INST, DL_UART_TX_FIFO_LEVEL_EMPTY);

    /* RX interrupt */
    DL_UART_Main_enableInterrupt(UART_1_INST, DL_UART_INTERRUPT_RX);
    NVIC_EnableIRQ(UART1_INT_IRQn);

    /* Go */
    DL_UART_Main_enable(UART_1_INST);

    g_uart_ready = true;
    return true;
}

/* ====================================================================
 *  TX — poll FIFO, matching vendor's Send_Motor_ArrayU8 pattern
 * ==================================================================== */

static bool motor_uart_send_locked(const char *s, TickType_t timeout_ticks)
{
    if (!s || !*s) return false;

    TickType_t start_tick = xTaskGetTickCount();
    while (*s) {
        while (!DL_UART_Main_transmitDataCheck(
                    UART_1_INST, (uint8_t)*s)) {
            if ((xTaskGetTickCount() - start_tick) >= timeout_ticks) {
                return false;
            }
            taskYIELD();
        }
        s++;
    }
    return true;
}

static bool motor_uart_send(const char *s)
{
    if (!s || !*s || g_tx_mutex == NULL) return false;
    if (xSemaphoreTake(g_tx_mutex, MOTOR_UART_TX_TIMEOUT_TICKS) != pdTRUE) {
        motor_uart_note_tx_timeout();
        return false;
    }
    bool sent = motor_uart_send_locked(s, MOTOR_UART_TX_TIMEOUT_TICKS);
    xSemaphoreGive(g_tx_mutex);
    if (!sent) {
        motor_uart_note_tx_timeout();
    }
    return sent;
}

/* ====================================================================
 *  RX — byte queue + '#' frame decoder, matching vendor pattern
 * ==================================================================== */

/* Read one byte with timeout. Returns <0 on timeout. */
static int motor_uart_getc(TickType_t timeout_ticks)
{
    uint8_t byte;
    if (xQueueReceive(g_rx_queue, &byte, timeout_ticks) == pdTRUE) {
        return byte;
    }
    return -1;
}

/* Drain any stale bytes from the queue. */
static void motor_uart_drain(void)
{
    uint8_t junk;
    while (xQueueReceive(g_rx_queue, &junk, 0) == pdTRUE) {}
}

/*
 *  Read a '#'-terminated frame.
 *  Matching vendor's Deal_Control_Rxtemp: starts on '$', ends on '#'.
 *  Returns pointer to static buffer (g_motor_rx_line), or empty string on
 *  timeout.
 */
#define RESP_BUF_SIZE 128
static char g_motor_rx_line[RESP_BUF_SIZE];

static const char *motor_uart_recv_frame(TickType_t timeout_ticks)
{
    /* 1. Wait for '$' start byte */
    for (;;) {
        int c = motor_uart_getc(timeout_ticks);
        if (c < 0) { g_motor_rx_line[0] = '\0'; return g_motor_rx_line; }
        if (c == '$') break;
    }

    /* 2. Read until '#' */
    size_t idx = 0;
    while (idx < sizeof(g_motor_rx_line) - 1) {
        int c = motor_uart_getc(timeout_ticks);
        if (c < 0) break;        /* timeout */
        if (c == '#') break;     /* frame end */
        g_motor_rx_line[idx++] = (char)c;
    }
    g_motor_rx_line[idx] = '\0';
    return g_motor_rx_line;
}

/* ====================================================================
 *  Command helper
 * ==================================================================== */

/*
 * Query battery voltage while ignoring asynchronous encoder/speed frames.
 *
 * The motor board is not reset by the MSPM0 nRST button, so it can continue
 * the previous 100 Hz upload stream while this MCU reboots. Reading only the
 * first frame would then mistake MTEP for the read_vol response.
 */
static bool motor_query_battery(float *volts, unsigned long timeout_ms)
{
    if (!motor_uart_init() || volts == NULL) {
        return false;
    }

    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    if (timeout_ticks == 0U) {
        timeout_ticks = 1U;
    }

    motor_uart_drain();
    motor_uart_send("$read_vol#");

    TickType_t start_tick = xTaskGetTickCount();
    for (;;) {
        TickType_t elapsed_ticks = xTaskGetTickCount() - start_tick;
        if (elapsed_ticks >= timeout_ticks) {
            return false;
        }

        const char *frame =
            motor_uart_recv_frame(timeout_ticks - elapsed_ticks);
        if (frame == NULL || *frame == '\0') {
            return false;
        }
        if (motor_protocol_parse_battery(frame, volts)) {
            return true;
        }
    }
}

/*
 *  Send a command that does NOT produce a response, then delay.
 */
static void motor_send_cmd_nowait(const char *cmd, unsigned long delay_ms)
{
    if (!motor_uart_init()) return;
    motor_uart_send(cmd);
    if (delay_ms) vTaskDelay(pdMS_TO_TICKS(delay_ms));
}

/* ====================================================================
 *  Public API
 * ==================================================================== */

bool motor_driver_init(void)
{
    motor_set_initialized(false);
    if (!motor_uart_init()) return false;

    /* Stop motors */
    motor_send_cmd_nowait("$spd:0,0,0,0#", 50);
    motor_send_cmd_nowait("$pwm:0,0,0,0#", 50);
    motor_send_cmd_nowait("$upload:0,0,0#", 50);
    motor_uart_drain();

    /* Health check — this one returns a response */
    float volts = 0.0f;
    if (motor_query_battery(&volts, 300)) {
        motor_set_comm_status((uint8_t)(volts * 10.0f));
        return true;
    }
    return false;
}

bool cmd_config_tt_encoder(MotorDriverReg *r)
{
    (void)r;
    motor_send_cmd_nowait("$upload:0,0,0#", 50);
    motor_uart_drain();
    motor_send_cmd_nowait("$mtype:3#", 100);
    motor_send_cmd_nowait("$deadzone:1810#", 100);
    motor_send_cmd_nowait("$mline:500#", 100);
    motor_send_cmd_nowait("$mphase:30#", 100);
    motor_send_cmd_nowait("$wdiameter:67#", 100);

    /*
     * The board reboots after $mpid. Configure it before enabling periodic
     * upload, wait for the reboot, then make sure both wheels remain stopped.
     */
    motor_send_pid(0.8f, 0.06f, 0.5f);
    motor_send_cmd_nowait("$spd:0,0,0,0#", 50);
    motor_send_cmd_nowait("$pwm:0,0,0,0#", 50);

    /* Verify with read_vol */
    float volts = 0.0f;
    if (!motor_query_battery(&volts, 300)) return false;

    /*
     * MTEP already contains the 10 ms encoder delta needed for odometry and
     * speed. One 100 Hz stream matches the 100 Hz consumer; enabling all
     * three streams previously overflowed the 256-byte RX queue.
     */
    motor_send_cmd_nowait("$upload:0,1,0#", 50);

    motor_set_motor_type(3);     motor_set_pulse_line(500);
    motor_set_reduction_ratio(30); motor_set_wheel_diameter(67.0f);
    motor_set_deadzone(1810);    motor_set_comm_status(0);
    motor_set_initialized(true);
    return true;
}

/* ---- Board PID: set PID parameters on the driver board ---- */

void motor_send_pid(float kp, float ki, float kd)
{
    char buf[64];
    int n = snprintf(buf, sizeof(buf), "$mpid:%.3f,%.3f,%.3f#",
                     (double)kp, (double)ki, (double)kd);
    if (n > 0 && (size_t)n < sizeof(buf)) {
        motor_send_cmd_nowait(buf, 500);
    }
}

/* ---- Speed control: target wheel speed in mm/s ----
 *
 *  Sends $spd:M1,M2,M3,M4#.
 *  Mapping: M2=RIGHT, M4=LEFT.  M1/M3 unused (set to 0). */

bool motor_send_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    char buf[64];
    int n = snprintf(buf, sizeof(buf), "$spd:%d,%d,%d,%d#",
                     (int)m1, (int)m2, (int)m3, (int)m4);
    if (n <= 0 || (size_t)n >= sizeof(buf) || g_tx_mutex == NULL) return false;

    if (xSemaphoreTake(g_tx_mutex, MOTOR_UART_TX_TIMEOUT_TICKS) != pdTRUE) {
        g_motion_inhibited = true;
        motor_uart_note_tx_timeout();
        return false;
    }
    bool sent;
    if (g_motion_inhibited) {
        sent = motor_uart_send_locked(
            "$spd:0,0,0,0#", MOTOR_UART_TX_TIMEOUT_TICKS);
    } else {
        sent = motor_uart_send_locked(buf, MOTOR_UART_TX_TIMEOUT_TICKS);
    }
    if (!sent) {
        g_motion_inhibited = true;
    }
    xSemaphoreGive(g_tx_mutex);
    if (!sent) {
        motor_uart_note_tx_timeout();
    }
    return sent;
}

bool motor_send_speed_mm_s(float left_mm_s, float right_mm_s)
{
    MotorChannelPair channels =
        motor_channels_from_wheels(left_mm_s, right_mm_s);
    return motor_send_speed(0, channels.m2, 0, channels.m4);
}

bool motor_motion_arm(void)
{
    if (!motor_is_initialized() || g_tx_mutex == NULL) return false;
    if (xSemaphoreTake(g_tx_mutex, MOTOR_UART_TX_TIMEOUT_TICKS) != pdTRUE) {
        motor_uart_note_tx_timeout();
        return false;
    }
    g_motion_inhibited = false;
    xSemaphoreGive(g_tx_mutex);
    return true;
}

/* ---- Direct PWM: raw PWM bypassing board PID ----
 *
 *  Sends $pwm:M1,M2,M3,M4#.  Range: -3600 ~ +3600. */

void motor_send_pwm(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    char buf[64];
    int n = snprintf(buf, sizeof(buf), "$pwm:%d,%d,%d,%d#",
                     (int)m1, (int)m2, (int)m3, (int)m4);
    if (n <= 0 || (size_t)n >= sizeof(buf) || g_tx_mutex == NULL) return;

    if (xSemaphoreTake(g_tx_mutex, MOTOR_UART_TX_TIMEOUT_TICKS) != pdTRUE) {
        g_motion_inhibited = true;
        motor_uart_note_tx_timeout();
        return;
    }
    bool sent;
    if (g_motion_inhibited) {
        sent = motor_uart_send_locked(
            "$pwm:0,0,0,0#", MOTOR_UART_TX_TIMEOUT_TICKS);
    } else {
        sent = motor_uart_send_locked(buf, MOTOR_UART_TX_TIMEOUT_TICKS);
    }
    if (!sent) {
        g_motion_inhibited = true;
    }
    xSemaphoreGive(g_tx_mutex);
    if (!sent) {
        motor_uart_note_tx_timeout();
    }
    vTaskDelay(pdMS_TO_TICKS(50));
}

/* ---- Stop: zero-speed + zero-PWM ---- */

void motor_send_stop(void)
{
    g_motion_inhibited = true;
    motor_send_cmd_nowait("$spd:0,0,0,0#", 0);
    motor_send_cmd_nowait("$pwm:0,0,0,0#", 50);
}

/* ---- Battery health check ---- */

uint16_t motor_read_battery_voltage(void)
{
    float volts = 0.0f;
    if (motor_query_battery(&volts, 300))
        return (uint16_t)(volts * 10.0f);
    return 0;
}

/* ---- SYNC: read UART1 → write shadow register ---- */

void sync_encoder_from_device(MotorDriverReg *r)
{
    /*
     * Drain pending frames. $upload:0,1,0# sends one $MTEP frame every
     * 10 ms, matching this task's 100 Hz service rate.
     *
     * IMPORTANT: MAll is int16 (-32768..32767) and wraps around in <1 sec
     * at 60000 counts/rev.  We IGNORE it and instead ACCUMULATE MTEP (10ms
     * delta, also int16 but small per tick) into encoder_total_left/right
     * which are int32 — won't overflow for ~16 hours at 100 Hz.
     *
     * Each call reads up to 3 frames (catch-up cap), stopping when no more '$'
     * is immediately available.
     */
    (void)r;
    bool got_data = false;
    uint16_t n_frames = 0;

    for (int i = 0; i < 3; i++) {
        const char *resp =
            motor_uart_recv_frame(pdMS_TO_TICKS(2));
        if (!resp || !*resp) break;

        int16_t m[4] = {0};

        if (strncmp(resp, "MAll:", 5) == 0) {
            /* int16 — wraps fast, ignore; use MTEP accumulation instead */
            if (sscanf(resp + 5, "%hd,%hd,%hd,%hd",
                       &m[0], &m[1], &m[2], &m[3]) >= 4) {
                got_data = true; n_frames++;
            }
        } else if (strncmp(resp, "MTEP:", 5) == 0) {
            if (sscanf(resp + 5, "%hd,%hd,%hd,%hd",
                       &m[0], &m[1], &m[2], &m[3]) >= 4) {
                /* Accumulate 10ms delta into int32 total */
                int32_t prev_l = motor_get_encoder_left();
                int32_t prev_r = motor_get_encoder_right();
                MotorWheelPair wheels =
                    motor_wheels_from_channels(m[1], m[3]);
                motor_set_encoder_left(prev_l + (int32_t)wheels.left);
                motor_set_encoder_right(prev_r + (int32_t)wheels.right);
                motor_set_encoder_10ms_left(wheels.left);
                motor_set_encoder_10ms_right(wheels.right);
                got_data = true; n_frames++;
            }
        } else if (strncmp(resp, "MSPD:", 5) == 0) {
            if (sscanf(resp + 5, "%hd,%hd,%hd,%hd",
                       &m[0], &m[1], &m[2], &m[3]) >= 4) {
                MotorWheelPair wheels =
                    motor_wheels_from_channels(m[1], m[3]);
                motor_set_speed_left(wheels.left);
                motor_set_speed_right(wheels.right);
                got_data = true; n_frames++;
            }
        }
    }

    motor_add_sync_count(n_frames);
    motor_set_comm_status(got_data ? 0 : 0xFE);
}

void sync_config_from_device(MotorDriverReg *r) { (void)r; }

void motor_uart_putchar(char c)
{
    while (DL_UART_Main_isBusy(UART_1_INST)) { vTaskDelay(pdMS_TO_TICKS(1)); }
    DL_UART_Main_transmitData(UART_1_INST, (uint8_t)c);
}

/* ====================================================================
 *  Print motor config to debug-UART (UART0, DMA non-blocking)
 * ==================================================================== */

#include "include/XDS110_cdc.h"    /* uart_send_async */

void motor_print_config(bool ok)
{
    if (ok) {
        char buf[64];
        int n = snprintf(buf, sizeof(buf),
                         "Motor init OK: type=%u enc=%u ratio=%u dia=%.1fmm dz=%u\r\n",
                         (unsigned int) motor_get_motor_type(),
                         (unsigned int) motor_get_pulse_line(),
                         (unsigned int) motor_get_reduction_ratio(),
                         (double) motor_get_wheel_diameter(),
                         (unsigned int) motor_get_deadzone());
        if (n > 0 && (size_t) n < sizeof(buf)) {
            uart_send_async((const uint8_t *) buf, (size_t) n, 0);
        }
    } else {
        char buf[48];
        int n = snprintf(buf, sizeof(buf),
                         "Motor init FAIL: err_step=0x%02X\r\n",
                         (unsigned int) motor_get_comm_status());
        if (n > 0 && (size_t) n < sizeof(buf)) {
            uart_send_async((const uint8_t *) buf, (size_t) n, 0);
        }
    }
}

/* ====================================================================
 *  Encoder → travel distance + real-time speed conversion
 *
 *  Uses REAL encoder parameters stored in shadow register:
 *    counts_per_rev = pulse_line × 4 (quadrature edges) × reduction_ratio
 *    mm_per_count   = (π × wheel_diameter) / counts_per_rev
 *
 *  Speed: encoder_10ms is the delta over 10ms (from $MTEP).
 *    speed_mm_s = encoder_10ms × mm_per_count × 100
 *
 *  Called by vMotorSyncTask every 10ms after sync_encoder_from_device.
 * ==================================================================== */

void motor_update_derived(void)
{
    float pulse_line       = (float)motor_get_pulse_line();       /* 500 */
    float reduction_ratio  = (float)motor_get_reduction_ratio();  /* 30 */
    float wheel_diameter   = motor_get_wheel_diameter();          /* 67.0 */

    /* counts per wheel revolution (real encoder, not board-config) */
    float counts_per_rev   = pulse_line * 4.0f * reduction_ratio;
    float wheel_circ_mm    = 3.1415926f * wheel_diameter;
    float mm_per_count     = wheel_circ_mm / counts_per_rev;

    /* ---- travel distance from accumulated encoder total ---- */
    float dist_left  = (float)motor_get_encoder_left()  * mm_per_count;
    float dist_right = (float)motor_get_encoder_right() * mm_per_count;
    motor_set_distance_left_mm(dist_left);
    motor_set_distance_right_mm(dist_right);

    /* ---- real-time speed from 10ms encoder delta ---- */
    float spd_left  = (float)motor_get_encoder_10ms_left()  * mm_per_count * 100.0f;
    float spd_right = (float)motor_get_encoder_10ms_right() * mm_per_count * 100.0f;
    motor_set_speed_left_mm_s(spd_left);
    motor_set_speed_right_mm_s(spd_right);
}

/* Backward-compat wrapper */
void motor_update_distance(void)
{
    motor_update_derived();
}
