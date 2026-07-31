/*
 *  100 Hz line-control diagnostic trace.
 *
 *  The ring itself is platform-independent and deliberately does not lock.
 *  FreeRTOS callers wrap push/pop/drop reads in a short critical section.
 */

#ifndef CONTROL_TRACE_H
#define CONTROL_TRACE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CONTROL_TRACE_CAPACITY 64U
/* 100 Hz controller / 5 = 20 Hz wireless tuner stream. */
#define CONTROL_TRACE_TUNER_DECIMATION 5U

typedef enum {
    CONTROL_TRACE_ACTION_NONE = 0,
    CONTROL_TRACE_ACTION_SPEED,
    CONTROL_TRACE_ACTION_STOP
} ControlTraceAction;

typedef struct {
    uint32_t control_sequence;
    uint32_t run_elapsed_ms;
    uint32_t line_sequence;
    uint32_t motor_sequence;
    uint8_t  line_mask;
    uint8_t  action;
    int16_t  line_error;
    int16_t  control_error_milli;
    int16_t  command_left_mm_s;
    int16_t  command_right_mm_s;
    int16_t  wheel_left_mm_s;
    int16_t  wheel_right_mm_s;
    int16_t  encoder_10ms_left;
    int16_t  encoder_10ms_right;
    float    pid_p;
    float    pid_i;
    float    pid_d;
} ControlTraceSample;

typedef struct {
    ControlTraceSample samples[CONTROL_TRACE_CAPACITY];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
    uint32_t dropped;
} ControlTraceBuffer;

typedef enum {
    CONTROL_TUNING_ACK_NONE = 0,
    CONTROL_TUNING_ACK_SET_PID,
    CONTROL_TUNING_ACK_STATUS,
    CONTROL_TUNING_ACK_STOP
} ControlTuningAckKind;

typedef struct {
    uint32_t sequence;
    ControlTuningAckKind kind;
    bool accepted;
    uint8_t state;
    float pid_p;
    float pid_i;
    float pid_d;
} ControlTuningAck;

void control_trace_reset(ControlTraceBuffer *buffer);
void control_trace_push(ControlTraceBuffer *buffer,
                        const ControlTraceSample *sample);
bool control_trace_pop(ControlTraceBuffer *buffer,
                       ControlTraceSample *sample);
uint16_t control_trace_pending(const ControlTraceBuffer *buffer);
uint32_t control_trace_dropped(const ControlTraceBuffer *buffer);
bool control_trace_should_emit_for_tuner(
    uint32_t control_sequence,
    ControlTraceAction action);
size_t control_trace_format_csv(char *buffer,
                                size_t capacity,
                                const ControlTraceSample *sample,
                                uint32_t ring_dropped,
                                uint32_t uart_dropped);
size_t control_trace_format_pid_tuner_csv(
    char *buffer,
    size_t capacity,
    const ControlTraceSample *sample);
size_t control_trace_format_tuning_ack(
    char *buffer,
    size_t capacity,
    const ControlTuningAck *ack);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_TRACE_H */
