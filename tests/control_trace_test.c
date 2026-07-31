#include "include/control_trace.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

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

static void test_csv_record_is_compact_and_unambiguous(void)
{
    ControlTraceSample sample = {
        .control_sequence = 42U,
        .run_elapsed_ms = 123U,
        .line_sequence = 9U,
        .motor_sequence = 11U,
        .line_mask = 0xA5U,
        .action = CONTROL_TRACE_ACTION_SPEED,
        .line_error = -1500,
        .control_error_milli = -1000,
        .command_left_mm_s = 120,
        .command_right_mm_s = 180,
        .wheel_left_mm_s = 130,
        .wheel_right_mm_s = 140,
        .encoder_10ms_left = 370,
        .encoder_10ms_right = 400,
    };
    char record[128];

    size_t length = control_trace_format_csv(record,
                                              sizeof(record),
                                              &sample,
                                              3U,
                                              4U);

    assert(length == strlen(record));
    assert(strcmp(record,
                  "T,42,123,9,A5,-1500,-1000,S,120,180,11,130,140,"
                  "+370,+400,3,4\r\n") == 0);
}

static void test_csv_record_rejects_truncated_output(void)
{
    ControlTraceSample sample = sample_with_sequence(UINT32_MAX);
    char record[16];

    assert(control_trace_format_csv(record,
                                    sizeof(record),
                                    &sample,
                                    UINT32_MAX,
                                    UINT32_MAX) == 0U);
}

static void test_pid_tuner_csv_uses_outer_loop_signs_and_gains(void)
{
    ControlTraceSample sample = {
        .run_elapsed_ms = 123U,
        .control_error_milli = 1500,
        .command_left_mm_s = 175,
        .command_right_mm_s = 125,
        .pid_p = 14.0f,
        .pid_i = 0.0f,
        .pid_d = 30.0f,
    };
    char record[128];

    size_t length = control_trace_format_pid_tuner_csv(
        record, sizeof(record), &sample);

    assert(length == strlen(record));
    assert(strcmp(record,
                  "123,0.000,-1.500,25.000,1.500,14.000,0.000,30.000\r\n") == 0);
}

static void test_wireless_trace_is_decimated_but_stop_is_immediate(void)
{
    assert(!control_trace_should_emit_for_tuner(
        1U, CONTROL_TRACE_ACTION_SPEED));
    assert(!control_trace_should_emit_for_tuner(
        CONTROL_TRACE_TUNER_DECIMATION - 1U,
        CONTROL_TRACE_ACTION_SPEED));
    assert(control_trace_should_emit_for_tuner(
        CONTROL_TRACE_TUNER_DECIMATION,
        CONTROL_TRACE_ACTION_SPEED));
    assert(control_trace_should_emit_for_tuner(
        1U, CONTROL_TRACE_ACTION_STOP));
}

static void test_tuning_command_ack_is_machine_readable(void)
{
    ControlTuningAck ack = {
        .sequence = 7U,
        .kind = CONTROL_TUNING_ACK_STOP,
        .accepted = true,
        .state = 5U,
        .pid_p = 14.0f,
        .pid_i = 0.0f,
        .pid_d = 30.0f,
    };
    char record[128];

    size_t length = control_trace_format_tuning_ack(
        record, sizeof(record), &ack);

    assert(length == strlen(record));
    assert(strcmp(record,
                  "# ACK:STOP seq:7 state:5 "
                  "P:14.000 I:0.000 D:30.000\r\n") == 0);

    ack.kind = CONTROL_TUNING_ACK_SET_PID;
    ack.accepted = false;
    length = control_trace_format_tuning_ack(record, sizeof(record), &ack);
    assert(length == strlen(record));
    assert(strncmp(record, "# NACK:SET ", 11U) == 0);
}

int main(void)
{
    test_fifo_preserves_every_sample_in_order();
    test_overflow_keeps_newest_samples_and_counts_overwrite();
    test_reset_clears_samples_and_drop_counter();
    test_csv_record_is_compact_and_unambiguous();
    test_csv_record_rejects_truncated_output();
    test_pid_tuner_csv_uses_outer_loop_signs_and_gains();
    test_wireless_trace_is_decimated_but_stop_is_immediate();
    test_tuning_command_ack_is_machine_readable();
    puts("control_trace_test: PASS");
    return 0;
}
