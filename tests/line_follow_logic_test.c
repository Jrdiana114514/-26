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

static LineFollowOutput run_track_cycles(LineFollowController *controller,
                                         uint8_t mask,
                                         int16_t error,
                                         float cruise_speed_mm_s,
                                         unsigned int cycles)
{
    LineFollowOutput out = {0};
    for (unsigned int i = 0U; i < cycles; ++i) {
        out = line_follow_step(controller,
                               mask,
                               error,
                               cruise_speed_mm_s);
    }
    return out;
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
        run_track_cycles(&controller, 0x18U, 0, 220.0f, 20U);

    assert(out.kind == LINE_FOLLOW_TRACK);
    assert(!out.should_stop);
    assert(nearly_equal(out.left_mm_s, out.right_mm_s));
    assert(nearly_equal(out.left_mm_s, 220.0f));
}

static void test_centered_start_ramps_up_over_ten_control_steps(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    const float expected_step_mm_s = 14.0f;
    LineFollowOutput out = {0};
    for (unsigned int cycle = 1U; cycle <= 10U; ++cycle) {
        out = line_follow_step(&controller, 0x18U, 0, 140.0f);
        assert(nearly_equal(out.left_mm_s,
                            expected_step_mm_s * (float)cycle));
        assert(nearly_equal(out.right_mm_s,
                            expected_step_mm_s * (float)cycle));
    }

    assert(nearly_equal(out.left_mm_s, 140.0f));
    assert(nearly_equal(out.right_mm_s, 140.0f));
}

static void test_large_steering_change_is_rate_limited_per_wheel(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput centered =
        run_track_cycles(&controller, 0x18U, 0, 140.0f, 10U);
    LineFollowOutput edge =
        line_follow_step(&controller, 0x80U, 3500, 140.0f);

    assert(edge.left_mm_s > edge.right_mm_s);
    assert(fabsf(edge.left_mm_s - centered.left_mm_s) <= 14.01f);
    assert(fabsf(edge.right_mm_s - centered.right_mm_s) <= 14.01f);
}

static void test_reset_clears_wheel_command_history(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);
    (void)run_track_cycles(&controller, 0x18U, 0, 140.0f, 10U);

    line_follow_reset(&controller);
    LineFollowOutput restarted =
        line_follow_step(&controller, 0x18U, 0, 140.0f);

    assert(nearly_equal(restarted.left_mm_s, 14.0f));
    assert(nearly_equal(restarted.right_mm_s, 14.0f));
}

static void test_correction_direction_matches_physical_wheels(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput line_on_left =
        run_track_cycles(&controller, 0x06U, -2000, 220.0f, 20U);
    assert(line_on_left.left_mm_s < line_on_left.right_mm_s);

    line_follow_reset(&controller);
    LineFollowOutput line_on_right =
        run_track_cycles(&controller, 0x60U, 2000, 220.0f, 20U);
    assert(line_on_right.left_mm_s > line_on_right.right_mm_s);
}

static void test_each_center_sensor_keeps_its_weight(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput x4_only =
        run_track_cycles(&controller, 0x08U, -500, 140.0f, 20U);
    assert(x4_only.left_mm_s < x4_only.right_mm_s);

    line_follow_reset(&controller);
    LineFollowOutput x5_only =
        run_track_cycles(&controller, 0x10U, 500, 140.0f, 20U);
    assert(x5_only.left_mm_s > x5_only.right_mm_s);
}

static void test_derivative_does_not_add_lag_after_returning_to_center(void)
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
    assert(nearly_equal(first_center.left_mm_s,
                        first_center.right_mm_s));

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

static void test_line_loss_deceleration_bypasses_track_slew_limit(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);
    (void)run_track_cycles(&controller, 0x18U, 0, 140.0f, 10U);

    LineFollowOutput lost =
        line_follow_step(&controller, 0x00U, 0, 140.0f);

    assert(lost.kind == LINE_FOLLOW_LOST);
    assert(!lost.should_stop);
    assert(nearly_equal(lost.left_mm_s, 60.0f));
    assert(nearly_equal(lost.right_mm_s, 60.0f));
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

static void test_weighted_positions_increase_steering_toward_each_edge(void)
{
    float right_x5 = steady_wheel_split(0x10U, 500);
    float right_x6 = steady_wheel_split(0x20U, 1500);
    float right_x7 = steady_wheel_split(0x40U, 2500);
    float right_x8 = steady_wheel_split(0x80U, 3500);

    assert(right_x5 > 0.0f);
    assert(right_x6 > right_x5);
    assert(right_x7 > right_x6);
    assert(right_x8 > right_x7);

    float left_x4 = steady_wheel_split(0x08U, -500);
    float left_x3 = steady_wheel_split(0x04U, -1500);
    float left_x2 = steady_wheel_split(0x02U, -2500);
    float left_x1 = steady_wheel_split(0x01U, -3500);

    assert(left_x4 > 0.0f);
    assert(left_x3 > left_x4);
    assert(left_x2 > left_x3);
    assert(left_x1 > left_x2);
}

static void test_steering_profile_scales_with_cruise_speed(void)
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

    const float speed_ratio_160 = 160.0f / 140.0f;
    const float speed_ratio_180 = 180.0f / 140.0f;
    assert(nearly_equal(out_160.left_mm_s,
                        out_140.left_mm_s * speed_ratio_160));
    assert(nearly_equal(out_160.right_mm_s,
                        out_140.right_mm_s * speed_ratio_160));
    assert(nearly_equal(out_180.left_mm_s,
                        out_140.left_mm_s * speed_ratio_180));
    assert(nearly_equal(out_180.right_mm_s,
                        out_140.right_mm_s * speed_ratio_180));
}

int main(void)
{
    test_sensor_pattern_classification();
    test_finish_detector_ignores_a_marker_during_first_five_seconds();
    test_finish_detector_accepts_one_marker_sample_after_five_seconds();
    test_finish_detector_ignores_x8_false_trigger_on_normal_line();
    test_centered_line_drives_straight();
    test_centered_start_ramps_up_over_ten_control_steps();
    test_large_steering_change_is_rate_limited_per_wheel();
    test_reset_clears_wheel_command_history();
    test_correction_direction_matches_physical_wheels();
    test_each_center_sensor_keeps_its_weight();
    test_derivative_does_not_add_lag_after_returning_to_center();
    test_short_loss_searches_then_stops();
    test_line_loss_deceleration_bypasses_track_slew_limit();
    test_start_marker_is_crossed_straight();
    test_cruise_limit_is_never_exceeded();
    test_logged_zigzag_sequence_has_bounded_steering();
    test_weighted_positions_increase_steering_toward_each_edge();
    test_steering_profile_scales_with_cruise_speed();
    puts("line_follow_logic_test: PASS");
    return 0;
}
