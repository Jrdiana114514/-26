/*
 *  ======== task_control.c ========
 *  Safe 100 Hz car controller for the H-problem oval track.
 *
 *  Boot flow:
 *    sensor warm-up (20 s) -> wait for a debounced PA18 press -> follow line
 *    -> enable finish detection after 5 s -> stop on the next A marker.
 *
 *  The proven outer-loop baseline is direct PD (P=14, I=0, D=30). Auto PID
 *  may apply a bounded I term between runs; its accumulator is clamped so the
 *  discrete 8-channel error cannot wind up into an unsafe steering command.
 */

#include "ti_msp_dl_config.h"

#include "include/app_tasks.h"
#include "include/line_follow_logic.h"
#include "include/motor_driver_uart.h"
#include "include/motor_driver_reg.h"
#include "include/line8_reg.h"
#include "include/XDS110_cdc.h"

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <stdbool.h>
#include <stdint.h>

/* ---- Semaphores ---- */
extern SemaphoreHandle_t g_ctrlSyncSem;

/* ---- Controller state (read by logger task) ---- */
float g_ctrl_speed_left  = 0.0f;
float g_ctrl_speed_right = 0.0f;
float g_ctrl_err_left    = 0.0f;
float g_ctrl_err_right   = 0.0f;

volatile CarCtrlState g_ctrl_state = CAR_CTRL_WARMUP;
volatile uint32_t g_ctrl_elapsed_ms = 0U;
static volatile TickType_t g_ctrl_heartbeat_tick = 0U;

static ControlTraceBuffer g_control_trace;

#define TUNING_ACK_QUEUE_CAPACITY 8U
static ControlTuningAck g_tuning_ack_queue[TUNING_ACK_QUEUE_CAPACITY];
static uint8_t g_tuning_ack_head;
static uint8_t g_tuning_ack_tail;
static uint8_t g_tuning_ack_count;
static uint32_t g_tuning_ack_sequence;

static int16_t trace_round_speed(float value)
{
    if (value >= 32767.0f) {
        return 32767;
    }
    if (value <= -32768.0f) {
        return -32768;
    }
    return (int16_t)(value + ((value >= 0.0f) ? 0.5f : -0.5f));
}

static void reset_control_trace(void)
{
    taskENTER_CRITICAL();
    control_trace_reset(&g_control_trace);
    taskEXIT_CRITICAL();
}

static void push_control_trace(const ControlTraceSample *sample)
{
    taskENTER_CRITICAL();
    control_trace_push(&g_control_trace, sample);
    taskEXIT_CRITICAL();
}

bool app_control_trace_pop(ControlTraceSample *sample,
                           uint32_t *ring_dropped)
{
    bool popped;

    taskENTER_CRITICAL();
    popped = control_trace_pop(&g_control_trace, sample);
    if (ring_dropped != NULL) {
        *ring_dropped = control_trace_dropped(&g_control_trace);
    }
    taskEXIT_CRITICAL();
    return popped;
}

uint16_t app_control_trace_pending(void)
{
    uint16_t pending;

    taskENTER_CRITICAL();
    pending = control_trace_pending(&g_control_trace);
    taskEXIT_CRITICAL();
    return pending;
}

static ControlTuningAckKind tuning_ack_kind(LineTuningCommandKind kind)
{
    if (kind == LINE_TUNING_COMMAND_SET_PID) {
        return CONTROL_TUNING_ACK_SET_PID;
    }
    if (kind == LINE_TUNING_COMMAND_STATUS) {
        return CONTROL_TUNING_ACK_STATUS;
    }
    if (kind == LINE_TUNING_COMMAND_STOP) {
        return CONTROL_TUNING_ACK_STOP;
    }
    return CONTROL_TUNING_ACK_NONE;
}

static void publish_tuning_ack(LineTuningCommandKind kind,
                               bool accepted,
                               const LineFollowPid *pid)
{
    if (pid == NULL || kind == LINE_TUNING_COMMAND_NONE) {
        return;
    }

    ControlTuningAck ack = {
        .kind = tuning_ack_kind(kind),
        .accepted = accepted,
        .state = (uint8_t)g_ctrl_state,
        .pid_p = pid->p,
        .pid_i = pid->i,
        .pid_d = pid->d,
    };

    taskENTER_CRITICAL();
    ack.sequence = ++g_tuning_ack_sequence;
    if (g_tuning_ack_count >= TUNING_ACK_QUEUE_CAPACITY) {
        g_tuning_ack_tail = (uint8_t)(
            (g_tuning_ack_tail + 1U) % TUNING_ACK_QUEUE_CAPACITY);
        g_tuning_ack_count--;
    }
    g_tuning_ack_queue[g_tuning_ack_head] = ack;
    g_tuning_ack_head = (uint8_t)(
        (g_tuning_ack_head + 1U) % TUNING_ACK_QUEUE_CAPACITY);
    g_tuning_ack_count++;
    taskEXIT_CRITICAL();
}

bool app_tuning_ack_pop(ControlTuningAck *ack)
{
    if (ack == NULL) {
        return false;
    }

    bool popped = false;
    taskENTER_CRITICAL();
    if (g_tuning_ack_count != 0U) {
        *ack = g_tuning_ack_queue[g_tuning_ack_tail];
        g_tuning_ack_tail = (uint8_t)(
            (g_tuning_ack_tail + 1U) % TUNING_ACK_QUEUE_CAPACITY);
        g_tuning_ack_count--;
        popped = true;
    }
    taskEXIT_CRITICAL();
    return popped;
}

/*
 * 160 mm/s completed a stable 45.491 s lap. The 170 mm/s midpoint test
 * oscillated from X1 to X8 and lost the line after 13.369 s, so return to the
 * last proven speed before changing one controller variable at a time.
 */
#define LF_CRUISE_SPEED_MM_S          160.0f
#define CONTROL_PERIOD_MS             10U
#define LINE_SENSOR_WARMUP_MS         20000U
#define BUTTON_DEBOUNCE_CYCLES        3U
#define LINE_TUNING_MAX_RUN_MS     60000U
#define LINE_TUNING_RX_CAPACITY       96U

typedef struct {
    char data[LINE_TUNING_RX_CAPACITY];
    uint8_t length;
    bool overflow;
} LineTuningRx;

static bool receive_tuning_command(LineTuningRx *rx,
                                   LineTuningCommand *command)
{
    if (rx == NULL || command == NULL) {
        return false;
    }

    uint8_t received = 0U;
    while (uart_try_recv_byte(&received)) {
        char byte = (char)received;
        if (byte == '\r') {
            continue;
        }
        if (byte != '\n') {
            if (!rx->overflow) {
                if (rx->length < sizeof(rx->data) - 1U) {
                    rx->data[rx->length++] = byte;
                } else {
                    rx->overflow = true;
                }
            }
            continue;
        }

        if (rx->overflow) {
            rx->length = 0U;
            rx->overflow = false;
            return false;
        }

        rx->data[rx->length] = '\0';
        rx->length = 0U;
        return line_tuning_parse_command(rx->data, command);
    }

    return false;
}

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
    motor_send_stop();
}

/*
 * Priority 4 safety supervisor. It is independent of UART0 command parsing
 * and the priority 3 controller, so a stalled controller cannot leave the
 * motor board holding its last non-zero target indefinitely.
 */
void vMotorSafetyTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();

    for (;;) {
        TickType_t now = xTaskGetTickCount();
        uint32_t heartbeat_age_ms = elapsed_ms(g_ctrl_heartbeat_tick, now);
        if (line_control_watchdog_expired(
                g_ctrl_state == CAR_CTRL_RUNNING,
                heartbeat_age_ms)) {
            g_ctrl_state = CAR_CTRL_CONTROL_FAULT;
            publish_stop();
        } else if (g_ctrl_state == CAR_CTRL_CONTROL_FAULT) {
            /* The driver board holds its last target. Retry zero commands so
             * a transient UART1 fault cannot leave that target latched. */
            publish_stop();
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(50U));
    }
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
    uint32_t control_sequence = 0U;

    LineFollowController controller;
    line_follow_reset(&controller);
    LineFollowPid active_pid = line_follow_default_pid();
    LineTuningRx tuning_rx = {0};

    LineFinishDetector finish_detector;
    line_finish_reset(&finish_detector);

    bool button_released = false;
    uint8_t button_press_cycles = 0U;

    publish_stop();

    for (;;) {
        TickType_t now = xTaskGetTickCount();
        g_ctrl_heartbeat_tick = now;
        bool pressed = start_button_is_pressed();

#if LINE_PID_TUNING_ENABLED
        LineTuningCommand tuning_command = {0};
        if (receive_tuning_command(&tuning_rx, &tuning_command)) {
            bool accepted = true;
            if (tuning_command.kind == LINE_TUNING_COMMAND_STOP) {
                if (g_ctrl_state == CAR_CTRL_RUNNING) {
                    g_ctrl_state = CAR_CTRL_TUNING_STOPPED;
                    publish_stop();
                }
            } else if (tuning_command.kind == LINE_TUNING_COMMAND_SET_PID) {
                accepted = g_ctrl_state != CAR_CTRL_RUNNING;
                if (accepted) {
                    active_pid = tuning_command.pid;
                }
            }
            publish_tuning_ack(tuning_command.kind, accepted, &active_pid);
        }
#endif

        if (g_ctrl_state == CAR_CTRL_WARMUP) {
            if (now >= pdMS_TO_TICKS(LINE_SENSOR_WARMUP_MS)) {
                g_ctrl_state = CAR_CTRL_WAIT_START;
            }
        } else if (g_ctrl_state == CAR_CTRL_WAIT_START) {
            LineTelemetrySnapshot start_line = {0};
            bool has_line_sample = app_line_telemetry_read(&start_line);

            if (!pressed) {
                button_released = true;
                button_press_cycles = 0U;
            } else if (button_released &&
                       button_press_cycles < BUTTON_DEBOUNCE_CYCLES) {
                button_press_cycles++;
            }

            if (button_press_cycles >= BUTTON_DEBOUNCE_CYCLES &&
                has_line_sample && start_line.mask != 0U) {
                line_follow_reset(&controller);
                line_finish_reset(&finish_detector);
                reset_control_trace();
                control_sequence = 0U;
                run_start_tick = now;
                g_ctrl_elapsed_ms = 0U;
                if (!motor_motion_arm()) {
                    g_ctrl_state = CAR_CTRL_CONTROL_FAULT;
                    publish_stop();
                } else {
                    g_ctrl_state = CAR_CTRL_RUNNING;
                }
                button_released = false;
                button_press_cycles = 0U;
            }
        } else if (g_ctrl_state == CAR_CTRL_RUNNING) {
            LineTelemetrySnapshot line_sample = {0};
            (void)app_line_telemetry_read(&line_sample);

            LineFollowOutput output =
                line_follow_step_with_pid(&controller,
                                          line_sample.mask,
                                          line_sample.error,
                                          LF_CRUISE_SPEED_MM_S,
                                          &active_pid);

            g_ctrl_elapsed_ms = elapsed_ms(run_start_tick, now);
            g_ctrl_err_left = controller.control_error * 1000.0f;
            g_ctrl_err_right = -g_ctrl_err_left;

            ControlTraceAction trace_action = CONTROL_TRACE_ACTION_SPEED;
            float command_left = output.left_mm_s;
            float command_right = output.right_mm_s;

            if (line_finish_update(&finish_detector,
                                   output.kind,
                                   g_ctrl_elapsed_ms)) {
                g_ctrl_state = CAR_CTRL_FINISHED;
                publish_stop();
                trace_action = CONTROL_TRACE_ACTION_STOP;
                command_left = 0.0f;
                command_right = 0.0f;
            } else if (output.should_stop) {
                g_ctrl_state = CAR_CTRL_LINE_LOST;
                publish_stop();
                trace_action = CONTROL_TRACE_ACTION_STOP;
                command_left = 0.0f;
                command_right = 0.0f;
#if LINE_PID_TUNING_ENABLED
            } else if (g_ctrl_elapsed_ms >= LINE_TUNING_MAX_RUN_MS) {
                g_ctrl_state = CAR_CTRL_TUNING_TIMEOUT;
                publish_stop();
                trace_action = CONTROL_TRACE_ACTION_STOP;
                command_left = 0.0f;
                command_right = 0.0f;
#endif
            } else {
                g_ctrl_speed_left = output.left_mm_s;
                g_ctrl_speed_right = output.right_mm_s;
                if (!motor_send_speed_mm_s(
                        output.left_mm_s, output.right_mm_s)) {
                    g_ctrl_state = CAR_CTRL_CONTROL_FAULT;
                    publish_stop();
                    trace_action = CONTROL_TRACE_ACTION_STOP;
                    command_left = 0.0f;
                    command_right = 0.0f;
                }
            }

            MotorTelemetrySnapshot motor_sample = {0};
            (void)app_motor_telemetry_read(&motor_sample);

            ControlTraceSample trace_sample = {
                .control_sequence = ++control_sequence,
                .run_elapsed_ms = g_ctrl_elapsed_ms,
                .line_sequence = line_sample.sequence,
                .motor_sequence = motor_sample.sequence,
                .line_mask = line_sample.mask,
                .action = (uint8_t)trace_action,
                .line_error = line_sample.error,
                .control_error_milli =
                    trace_round_speed(controller.control_error * 1000.0f),
                .command_left_mm_s = trace_round_speed(command_left),
                .command_right_mm_s = trace_round_speed(command_right),
                .wheel_left_mm_s =
                    trace_round_speed(motor_sample.speed_left_mm_s),
                .wheel_right_mm_s =
                    trace_round_speed(motor_sample.speed_right_mm_s),
                .encoder_10ms_left = motor_sample.encoder_10ms_left,
                .encoder_10ms_right = motor_sample.encoder_10ms_right,
                .pid_p = active_pid.p,
                .pid_i = active_pid.i,
                .pid_d = active_pid.d,
            };
#if LINE_PID_TUNING_ENABLED
            if (control_trace_should_emit_for_tuner(
                    trace_sample.control_sequence,
                    trace_action)) {
                push_control_trace(&trace_sample);
            }
#else
            push_control_trace(&trace_sample);
#endif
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

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}
