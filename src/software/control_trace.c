#include "include/control_trace.h"

#include <stddef.h>
#include <string.h>

void control_trace_reset(ControlTraceBuffer *buffer)
{
    if (buffer == NULL) {
        return;
    }

    memset(buffer, 0, sizeof(*buffer));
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
