#include "include/line_follow_logic.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static bool nearly_equal(float a, float b)
{
    return fabsf(a - b) < 0.01f;
}

static void test_sensor_pattern_classification(void)
{
    assert(line_follow_classify(0x00U) == LINE_FOLLOW_LOST);
    assert(line_follow_classify(0x18U) == LINE_FOLLOW_TRACK);
    assert(line_follow_classify(0x0CU) == LINE_FOLLOW_TRACK);
    assert(line_follow_classify(0x98U) == LINE_FOLLOW_TRACK);
    assert(line_follow_classify(0x3CU) == LINE_FOLLOW_MARKER);
    assert(line_follow_classify(0x1FU) == LINE_FOLLOW_MARKER);
    assert(line_follow_classify(0xBEU) == LINE_FOLLOW_MARKER);
    assert(line_follow_classify(0xFFU) == LINE_FOLLOW_MARKER);
}

static void test_finish_detector_ignores_a_marker_during_first_five_seconds(void)
{
    LineFinishDetector detector;
    line_finish_reset(&detector);

    assert(!line_finish_update(&detector, LINE_FOLLOW_MARKER, 0U));
    assert(!line_finish_update(&detector,
                               LINE_FOLLOW_MARKER,
                               LINE_FINISH_MIN_RUN_MS - 1U));
}

static void test_finish_detector_accepts_one_marker_sample_after_five_seconds(void)
{
    LineFinishDetector detector;
    line_finish_reset(&detector);

    /* A diagonal pass can expose only four A-marker sensors for one sample. */
    assert(line_finish_update(&detector,
                              line_follow_classify(0x3CU),
                              LINE_FINISH_MIN_RUN_MS));
}

static void test_finish_detector_ignores_x8_false_trigger_on_normal_line(void)
{
    LineFinishDetector detector;
    line_finish_reset(&detector);

    /* 0x18 is the normal center line; bit 7 adds the known X8 false trigger. */
    assert(!line_finish_update(&detector,
                               line_follow_classify(0x98U),
                               LINE_FINISH_MIN_RUN_MS));
}

static void test_centered_line_drives_straight(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out =
        line_follow_step(&controller, 0x18U, 0, 220.0f);

    assert(out.kind == LINE_FOLLOW_TRACK);
    assert(!out.should_stop);
    assert(nearly_equal(out.left_mm_s, out.right_mm_s));
    assert(nearly_equal(out.left_mm_s, 220.0f));
}

static void test_extreme_error_reaches_turn_command_without_outer_slew_lag(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    (void)line_follow_step(&controller, 0x18U, 0, 140.0f);
    LineFollowOutput edge =
        line_follow_step(&controller, 0x80U, 3500, 140.0f);

    /* The motor board already filters speed through its internal PID. */
    assert(edge.left_mm_s > edge.right_mm_s);
    assert(edge.right_mm_s < 80.0f);
}

static void test_correction_direction_matches_physical_wheels(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput line_on_left =
        line_follow_step(&controller, 0x06U, -2000, 220.0f);
    assert(line_on_left.left_mm_s < line_on_left.right_mm_s);

    line_follow_reset(&controller);
    LineFollowOutput line_on_right =
        line_follow_step(&controller, 0x60U, 2000, 220.0f);
    assert(line_on_right.left_mm_s > line_on_right.right_mm_s);
}

static void test_either_center_sensor_is_a_straight_deadband(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput x4_only =
        line_follow_step(&controller, 0x08U, -500, 160.0f);
    assert(nearly_equal(x4_only.left_mm_s, x4_only.right_mm_s));

    line_follow_reset(&controller);
    LineFollowOutput x5_only =
        line_follow_step(&controller, 0x10U, 500, 160.0f);
    assert(nearly_equal(x5_only.left_mm_s, x5_only.right_mm_s));
}

static void test_derivative_brakes_when_line_returns_to_center(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out = {0};
    for (unsigned int i = 0U; i < 20U; ++i) {
        out = line_follow_step(&controller, 0x30U, 1000, 140.0f);
    }
    assert(out.left_mm_s > out.right_mm_s);

    LineFollowOutput first_center =
        line_follow_step(&controller, 0x18U, 0, 140.0f);
    assert(first_center.left_mm_s < first_center.right_mm_s);

    LineFollowOutput second_center =
        line_follow_step(&controller, 0x18U, 0, 140.0f);
    assert(nearly_equal(second_center.left_mm_s,
                        second_center.right_mm_s));
}

static void test_short_loss_searches_then_stops(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    (void)line_follow_step(&controller, 0x06U, -2000, 220.0f);

    LineFollowOutput out =
        line_follow_step(&controller, 0x00U, 0, 220.0f);
    assert(out.kind == LINE_FOLLOW_LOST);
    assert(!out.should_stop);
    assert(out.left_mm_s < out.right_mm_s);

    for (unsigned int i = 1U; i < LINE_FOLLOW_LOST_STOP_CYCLES; ++i) {
        out = line_follow_step(&controller, 0x00U, 0, 220.0f);
    }
    assert(out.should_stop);
    assert(nearly_equal(out.left_mm_s, 0.0f));
    assert(nearly_equal(out.right_mm_s, 0.0f));
}

static void test_start_marker_is_crossed_straight(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out =
        line_follow_step(&controller, 0xFFU, 0, 220.0f);

    assert(out.kind == LINE_FOLLOW_MARKER);
    assert(!out.should_stop);
    assert(nearly_equal(out.left_mm_s, out.right_mm_s));
    assert(out.left_mm_s > 0.0f);
}

static void test_cruise_limit_is_never_exceeded(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out =
        line_follow_step(&controller, 0x18U, 0, 100.0f);

    assert(out.left_mm_s <= 100.0f);
    assert(out.right_mm_s <= 100.0f);
}

static void test_logged_zigzag_sequence_has_bounded_steering(void)
{
    static const struct {
        uint8_t mask;
        int16_t error;
        unsigned int cycles;
    } phases[] = {
        {0x10U,   500, 50U},
        {0x08U,  -500, 50U},
        {0x0CU, -1000, 50U},
        {0x20U,  1500, 100U},
    };

    LineFollowController controller;
    line_follow_reset(&controller);
    for (unsigned int phase = 0U;
         phase < sizeof(phases) / sizeof(phases[0]);
         ++phase) {
        for (unsigned int cycle = 0U;
             cycle < phases[phase].cycles;
             ++cycle) {
            LineFollowOutput out =
                line_follow_step(&controller,
                                 phases[phase].mask,
                                 phases[phase].error,
                                 220.0f);
            float wheel_difference = out.left_mm_s - out.right_mm_s;

            assert(fabsf(wheel_difference) <= 90.01f);
        }
    }
}

static float steady_wheel_split(uint8_t mask, int16_t error)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out = {0};
    for (unsigned int i = 0U; i < 20U; ++i) {
        out = line_follow_step(&controller, mask, error, 140.0f);
    }
    return fabsf(out.left_mm_s - out.right_mm_s);
}

static void test_outer_weighted_positions_increase_steering_toward_each_edge(void)
{
    float right_x5 = steady_wheel_split(0x10U, 500);
    float right_x6 = steady_wheel_split(0x20U, 1500);
    float right_x7 = steady_wheel_split(0x40U, 2500);
    float right_x8 = steady_wheel_split(0x80U, 3500);

    assert(nearly_equal(right_x5, 0.0f));
    assert(right_x6 > right_x5);
    assert(right_x7 > right_x6);
    assert(right_x8 > right_x7);

    float left_x4 = steady_wheel_split(0x08U, -500);
    float left_x3 = steady_wheel_split(0x04U, -1500);
    float left_x2 = steady_wheel_split(0x02U, -2500);
    float left_x1 = steady_wheel_split(0x01U, -3500);

    assert(nearly_equal(left_x4, 0.0f));
    assert(left_x3 > left_x4);
    assert(left_x2 > left_x3);
    assert(left_x1 > left_x2);
}

static void test_steering_gain_does_not_scale_with_cruise_speed(void)
{
    LineFollowController controller_140;
    LineFollowController controller_160;
    LineFollowController controller_180;
    line_follow_reset(&controller_140);
    line_follow_reset(&controller_160);
    line_follow_reset(&controller_180);

    LineFollowOutput out_140 = {0};
    LineFollowOutput out_160 = {0};
    LineFollowOutput out_180 = {0};
    for (unsigned int i = 0U; i < 20U; ++i) {
        out_140 = line_follow_step(&controller_140,
                                   0x60U,
                                   2000,
                                   140.0f);
        out_160 = line_follow_step(&controller_160,
                                   0x60U,
                                   2000,
                                   160.0f);
        out_180 = line_follow_step(&controller_180,
                                   0x60U,
                                   2000,
                                   180.0f);
    }

    float split_140 = out_140.left_mm_s - out_140.right_mm_s;
    float split_160 = out_160.left_mm_s - out_160.right_mm_s;
    float split_180 = out_180.left_mm_s - out_180.right_mm_s;
    assert(nearly_equal(split_160, split_140));
    assert(nearly_equal(split_180, split_140));
}

static void test_runtime_pid_changes_outer_steering_gain(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowPid gentle = {.p = 8.0f, .i = 0.0f, .d = 0.0f};
    LineFollowPid strong = {.p = 16.0f, .i = 0.0f, .d = 0.0f};

    LineFollowOutput gentle_out = line_follow_step_with_pid(
        &controller, 0x20U, 1500, 160.0f, &gentle);
    line_follow_reset(&controller);
    LineFollowOutput strong_out = line_follow_step_with_pid(
        &controller, 0x20U, 1500, 160.0f, &strong);

    assert((strong_out.left_mm_s - strong_out.right_mm_s) >
           (gentle_out.left_mm_s - gentle_out.right_mm_s));
}

static void test_runtime_pid_limits_and_command_parser(void)
{
    LineFollowPid defaults = line_follow_default_pid();
    assert(nearly_equal(defaults.p, 14.0f));
    assert(nearly_equal(defaults.i, 0.0f));
    assert(nearly_equal(defaults.d, 30.0f));

    assert(line_follow_pid_is_safe(&(LineFollowPid){25.0f, 0.5f, 50.0f}));
    assert(!line_follow_pid_is_safe(&(LineFollowPid){25.1f, 0.0f, 30.0f}));
    assert(!line_follow_pid_is_safe(&(LineFollowPid){14.0f, -0.1f, 30.0f}));

    LineTuningCommand command = {0};
    assert(line_tuning_parse_command(
        "SET P:12.5 I:0.02 D:28", &command));
    assert(command.kind == LINE_TUNING_COMMAND_SET_PID);
    assert(nearly_equal(command.pid.p, 12.5f));
    assert(nearly_equal(command.pid.i, 0.02f));
    assert(nearly_equal(command.pid.d, 28.0f));
    assert(line_tuning_parse_command(
        "SET P:14.000000 I:0.000000 D:30.000000", &command));
    assert(line_tuning_parse_command(
        "SET P:1.4e1 I:2e-2 D:3e1", &command));

    assert(line_tuning_parse_command("STATUS", &command));
    assert(command.kind == LINE_TUNING_COMMAND_STATUS);
    assert(line_tuning_parse_command("STOP", &command));
    assert(command.kind == LINE_TUNING_COMMAND_STOP);
    assert(!line_tuning_parse_command("SET P:40 I:0 D:30", &command));
    assert(!line_tuning_parse_command("SET P:14 I:0 D:30 trailing", &command));
    assert(!line_tuning_parse_command("SET P: I:0 D:30", &command));
    assert(!line_tuning_parse_command("SET P:14 I:0 D:nan", &command));
}

static void test_integral_action_is_anti_windup_bounded(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);
    LineFollowPid integral_only = {.p = 0.0f, .i = 0.5f, .d = 0.0f};
    LineFollowOutput out = {0};

    for (unsigned int i = 0U; i < 1000U; ++i) {
        out = line_follow_step_with_pid(
            &controller, 0x20U, 1500, 160.0f, &integral_only);
    }

    assert(fabsf(out.left_mm_s - out.right_mm_s) <= 90.01f);
    assert(fabsf(controller.integral_error) <= 20.01f);
}

static void test_control_watchdog_expires_only_while_running(void)
{
    assert(!line_control_watchdog_expired(
        false, LINE_CONTROL_WATCHDOG_TIMEOUT_MS));
    assert(!line_control_watchdog_expired(
        true, LINE_CONTROL_WATCHDOG_TIMEOUT_MS - 1U));
    assert(line_control_watchdog_expired(
        true, LINE_CONTROL_WATCHDOG_TIMEOUT_MS));
}

int main(void)
{
    test_sensor_pattern_classification();
    test_finish_detector_ignores_a_marker_during_first_five_seconds();
    test_finish_detector_accepts_one_marker_sample_after_five_seconds();
    test_finish_detector_ignores_x8_false_trigger_on_normal_line();
    test_centered_line_drives_straight();
    test_extreme_error_reaches_turn_command_without_outer_slew_lag();
    test_correction_direction_matches_physical_wheels();
    test_either_center_sensor_is_a_straight_deadband();
    test_derivative_brakes_when_line_returns_to_center();
    test_short_loss_searches_then_stops();
    test_start_marker_is_crossed_straight();
    test_cruise_limit_is_never_exceeded();
    test_logged_zigzag_sequence_has_bounded_steering();
    test_outer_weighted_positions_increase_steering_toward_each_edge();
    test_steering_gain_does_not_scale_with_cruise_speed();
    test_runtime_pid_changes_outer_steering_gain();
    test_runtime_pid_limits_and_command_parser();
    test_integral_action_is_anti_windup_bounded();
    test_control_watchdog_expires_only_while_running();
    puts("line_follow_logic_test: PASS");
    return 0;
}
