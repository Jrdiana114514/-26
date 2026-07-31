#include "include/control_trace.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static ControlTraceSample sample_with_sequence(uint32_t sequence)
{
    ControlTraceSample sample = {0};
    sample.control_sequence = sequence;
    return sample;
}

static void test_fifo_preserves_every_sample_in_order(void)
{
    ControlTraceBuffer buffer;
    control_trace_reset(&buffer);

    for (uint32_t sequence = 1U; sequence <= 10U; ++sequence) {
        ControlTraceSample sample = sample_with_sequence(sequence);
        control_trace_push(&buffer, &sample);
    }

    assert(control_trace_pending(&buffer) == 10U);
    assert(control_trace_dropped(&buffer) == 0U);

    for (uint32_t sequence = 1U; sequence <= 10U; ++sequence) {
        ControlTraceSample sample = {0};
        assert(control_trace_pop(&buffer, &sample));
        assert(sample.control_sequence == sequence);
    }
    assert(!control_trace_pop(&buffer, NULL));
}

static void test_overflow_keeps_newest_samples_and_counts_overwrite(void)
{
    ControlTraceBuffer buffer;
    control_trace_reset(&buffer);

    const uint32_t extra_samples = 5U;
    for (uint32_t sequence = 1U;
         sequence <= CONTROL_TRACE_CAPACITY + extra_samples;
         ++sequence) {
        ControlTraceSample sample = sample_with_sequence(sequence);
        control_trace_push(&buffer, &sample);
    }

    assert(control_trace_pending(&buffer) == CONTROL_TRACE_CAPACITY);
    assert(control_trace_dropped(&buffer) == extra_samples);

    for (uint32_t index = 0U; index < CONTROL_TRACE_CAPACITY; ++index) {
        ControlTraceSample sample = {0};
        assert(control_trace_pop(&buffer, &sample));
        assert(sample.control_sequence == extra_samples + index + 1U);
    }
}

static void test_reset_clears_samples_and_drop_counter(void)
{
    ControlTraceBuffer buffer;
    control_trace_reset(&buffer);

    ControlTraceSample sample = sample_with_sequence(7U);
    control_trace_push(&buffer, &sample);
    control_trace_reset(&buffer);

    assert(control_trace_pending(&buffer) == 0U);
    assert(control_trace_dropped(&buffer) == 0U);
    assert(!control_trace_pop(&buffer, &sample));
}

int main(void)
{
    test_fifo_preserves_every_sample_in_order();
    test_overflow_keeps_newest_samples_and_counts_overwrite();
    test_reset_clears_samples_and_drop_counter();
    puts("control_trace_test: PASS");
    return 0;
}
