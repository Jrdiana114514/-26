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

    /*
     * The GPIO layer already debounces every sensor for 20-30 ms. A diagonal
     * pass can expose only four A-marker sensors for one control sample.
     */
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
        line_follow_step(&controller, 0x08U, -500, 140.0f);
    assert(nearly_equal(x4_only.left_mm_s, x4_only.right_mm_s));

    line_follow_reset(&controller);
    LineFollowOutput x5_only =
        line_follow_step(&controller, 0x10U, 500, 140.0f);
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

    out = line_follow_step(&controller, 0x18U, 0, 140.0f);
    assert(out.left_mm_s < out.right_mm_s);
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

int main(void)
{
    test_sensor_pattern_classification();
    test_finish_detector_ignores_a_marker_during_first_five_seconds();
    test_finish_detector_accepts_one_marker_sample_after_five_seconds();
    test_finish_detector_ignores_x8_false_trigger_on_normal_line();
    test_centered_line_drives_straight();
    test_correction_direction_matches_physical_wheels();
    test_either_center_sensor_is_a_straight_deadband();
    test_derivative_brakes_when_line_returns_to_center();
    test_short_loss_searches_then_stops();
    test_start_marker_is_crossed_straight();
    test_cruise_limit_is_never_exceeded();
    test_logged_zigzag_sequence_has_bounded_steering();
    puts("line_follow_logic_test: PASS");
    return 0;
}
