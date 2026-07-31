#include "include/control_trace.h"

#include <stddef.h>
#include <stdio.h>

void control_trace_reset(ControlTraceBuffer *buffer)
{
    if (buffer == NULL) {
        return;
    }

    buffer->head = 0U;
    buffer->tail = 0U;
    buffer->count = 0U;
    buffer->dropped = 0U;
}

void control_trace_push(ControlTraceBuffer *buffer,
                        const ControlTraceSample *sample)
{
    if (buffer == NULL || sample == NULL) {
        return;
    }

    if (buffer->count >= CONTROL_TRACE_CAPACITY) {
        buffer->tail =
            (uint16_t)((buffer->tail + 1U) % CONTROL_TRACE_CAPACITY);
        buffer->count--;
        buffer->dropped++;
    }

    buffer->samples[buffer->head] = *sample;
    buffer->head =
        (uint16_t)((buffer->head + 1U) % CONTROL_TRACE_CAPACITY);
    buffer->count++;
}

bool control_trace_pop(ControlTraceBuffer *buffer,
                       ControlTraceSample *sample)
{
    if (buffer == NULL || sample == NULL || buffer->count == 0U) {
        return false;
    }

    *sample = buffer->samples[buffer->tail];
    buffer->tail =
        (uint16_t)((buffer->tail + 1U) % CONTROL_TRACE_CAPACITY);
    buffer->count--;
    return true;
}

uint16_t control_trace_pending(const ControlTraceBuffer *buffer)
{
    return (buffer == NULL) ? 0U : buffer->count;
}

uint32_t control_trace_dropped(const ControlTraceBuffer *buffer)
{
    return (buffer == NULL) ? 0U : buffer->dropped;
}

bool control_trace_should_emit_for_tuner(
    uint32_t control_sequence,
    ControlTraceAction action)
{
    return action == CONTROL_TRACE_ACTION_STOP ||
           (control_sequence % CONTROL_TRACE_TUNER_DECIMATION) == 0U;
}

size_t control_trace_format_csv(char *buffer,
                                size_t capacity,
                                const ControlTraceSample *sample,
                                uint32_t ring_dropped,
                                uint32_t uart_dropped)
{
    if (buffer == NULL || capacity == 0U || sample == NULL) {
        return 0U;
    }

    char action = 'N';
    if (sample->action == CONTROL_TRACE_ACTION_SPEED) {
        action = 'S';
    } else if (sample->action == CONTROL_TRACE_ACTION_STOP) {
        action = 'X';
    }

    int written = snprintf(buffer,
                           capacity,
                           "T,%lu,%lu,%lu,%02X,%+d,%+d,%c,%d,%d,%lu,"
                           "%d,%d,%+d,%+d,%lu,%lu\r\n",
                           (unsigned long)sample->control_sequence,
                           (unsigned long)sample->run_elapsed_ms,
                           (unsigned long)sample->line_sequence,
                           (unsigned int)sample->line_mask,
                           (int)sample->line_error,
                           (int)sample->control_error_milli,
                           action,
                           (int)sample->command_left_mm_s,
                           (int)sample->command_right_mm_s,
                           (unsigned long)sample->motor_sequence,
                           (int)sample->wheel_left_mm_s,
                           (int)sample->wheel_right_mm_s,
                           (int)sample->encoder_10ms_left,
                           (int)sample->encoder_10ms_right,
                           (unsigned long)ring_dropped,
                           (unsigned long)uart_dropped);

    if (written <= 0 || (size_t)written >= capacity) {
        buffer[0] = '\0';
        return 0U;
    }
    return (size_t)written;
}

size_t control_trace_format_pid_tuner_csv(
    char *buffer,
    size_t capacity,
    const ControlTraceSample *sample)
{
    if (buffer == NULL || capacity == 0U || sample == NULL) {
        return 0U;
    }

    float error = (float)sample->control_error_milli / 1000.0f;
    float steering =
        ((float)sample->command_left_mm_s -
         (float)sample->command_right_mm_s) * 0.5f;
    int written = snprintf(buffer,
                           capacity,
                           "%lu,0.000,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
                           (unsigned long)sample->run_elapsed_ms,
                           (double)-error,
                           (double)steering,
                           (double)error,
                           (double)sample->pid_p,
                           (double)sample->pid_i,
                           (double)sample->pid_d);

    if (written <= 0 || (size_t)written >= capacity) {
        buffer[0] = '\0';
        return 0U;
    }
    return (size_t)written;
}

size_t control_trace_format_tuning_ack(
    char *buffer,
    size_t capacity,
    const ControlTuningAck *ack)
{
    if (buffer == NULL || capacity == 0U || ack == NULL) {
        return 0U;
    }

    const char *command = "UNKNOWN";
    if (ack->kind == CONTROL_TUNING_ACK_SET_PID) {
        command = "SET";
    } else if (ack->kind == CONTROL_TUNING_ACK_STATUS) {
        command = "STATUS";
    } else if (ack->kind == CONTROL_TUNING_ACK_STOP) {
        command = "STOP";
    }

    int written = snprintf(buffer,
                           capacity,
                           "# %s:%s seq:%lu state:%u "
                           "P:%.3f I:%.3f D:%.3f\r\n",
                           ack->accepted ? "ACK" : "NACK",
                           command,
                           (unsigned long)ack->sequence,
                           (unsigned int)ack->state,
                           (double)ack->pid_p,
                           (double)ack->pid_i,
                           (double)ack->pid_d);

    if (written <= 0 || (size_t)written >= capacity) {
        buffer[0] = '\0';
        return 0U;
    }
    return (size_t)written;
}
