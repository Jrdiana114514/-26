#include "include/line_follow_logic.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static bool nearly_equal(float a, float b)
{
    return fabsf(a - b) < 0.05f;
}

static void test_sensor_pattern_classification(void)
{
    assert(line_follow_classify(0x00U) == LINE_FOLLOW_LOST);
    assert(line_follow_classify(0x18U) == LINE_FOLLOW_TRACK);
    assert(line_follow_classify(0x98U) == LINE_FOLLOW_TRACK);
    assert(line_follow_classify(0x3CU) == LINE_FOLLOW_MARKER);
    assert(line_follow_classify(0xFFU) == LINE_FOLLOW_MARKER);
}

static void test_black_line_weights_match_this_car_orientation(void)
{
    assert(line_follow_weighted_position(0x01U) == -350);
    assert(line_follow_weighted_position(0x08U) == -50);
    assert(line_follow_weighted_position(0x18U) == 0);
    assert(line_follow_weighted_position(0x10U) == 50);
    assert(line_follow_weighted_position(0x80U) == 350);
    assert(line_follow_weighted_position(0x0CU) == -200);
    assert(line_follow_weighted_position(0x30U) == 200);
}

static void test_reference_low_pass_and_pd_first_step(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out =
        line_follow_step(&controller, 0x0CU, 160.0f);

    /* raw=-200, alpha=3: fpos=-60 on the first 10 ms step. */
    assert(out.filtered_position == -60);
    assert(nearly_equal(out.base_speed_mm_s, 160.0f));
    assert(nearly_equal(out.steering_mm_s, -10.4f));
    assert(nearly_equal(out.left_mm_s, 149.6f));
    assert(nearly_equal(out.right_mm_s, 170.4f));
}

static void test_400_mm_s_offset_start_avoids_wheel_saturation(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput first =
        line_follow_step(&controller, 0x06U, 400.0f);
    LineFollowOutput second =
        line_follow_step(&controller, 0x06U, 400.0f);

    assert(fabsf(first.steering_mm_s) < 100.0f);
    assert(first.left_mm_s > 0.0f);
    assert(first.right_mm_s < LINE_FOLLOW_MAX_WHEEL_SPEED_MM_S);
    assert(fabsf(second.steering_mm_s) < 100.0f);
    assert(second.left_mm_s > 0.0f);
    assert(second.right_mm_s < LINE_FOLLOW_MAX_WHEEL_SPEED_MM_S);
}

static void test_400_mm_s_sustained_offset_does_not_oversteer(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out = {0};
    for (unsigned int i = 0U; i < 30U; ++i) {
        out = line_follow_step(&controller, 0x60U, 400.0f);
    }

    assert(out.filtered_position > 390);
    assert(out.steering_mm_s > 50.0f);
    assert(out.steering_mm_s < 60.0f);
    assert(out.left_mm_s < 400.0f);
}

static void test_centered_line_drives_straight(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out =
        line_follow_step(&controller, 0x18U, 160.0f);

    assert(out.kind == LINE_FOLLOW_TRACK);
    assert(!out.should_stop);
    assert(out.black_count == 2U);
    assert(out.filtered_position == 0);
    assert(nearly_equal(out.left_mm_s, 160.0f));
    assert(nearly_equal(out.right_mm_s, 160.0f));
}

static void test_correction_direction_matches_physical_wheels(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput line_on_left =
        line_follow_step(&controller, 0x0CU, 160.0f);
    assert(line_on_left.left_mm_s < line_on_left.right_mm_s);

    line_follow_reset(&controller);
    LineFollowOutput line_on_right =
        line_follow_step(&controller, 0x30U, 160.0f);
    assert(line_on_right.left_mm_s > line_on_right.right_mm_s);
}

static void test_center_sensor_deadband_settles_to_straight(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out = {0};
    for (unsigned int i = 0U; i < 30U; ++i) {
        out = line_follow_step(&controller, 0x08U, 160.0f);
    }
    assert(fabsf((float)out.filtered_position) <
           (float)LINE_FOLLOW_FPOS_DEADBAND);
    assert(nearly_equal(out.steering_mm_s, 0.0f));
    assert(nearly_equal(out.left_mm_s, out.right_mm_s));
}

static void test_speed_schedule_uses_black_count(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput single =
        line_follow_step(&controller, 0x10U, 160.0f);
    assert(nearly_equal(single.base_speed_mm_s, 160.0f));

    line_follow_reset(&controller);
    LineFollowOutput normal =
        line_follow_step(&controller, 0x18U, 160.0f);
    assert(nearly_equal(normal.base_speed_mm_s, 160.0f));

    line_follow_reset(&controller);
    LineFollowOutput marker =
        line_follow_step(&controller, 0x3CU, 160.0f);
    assert(nearly_equal(marker.base_speed_mm_s, 128.0f));
}

static void test_large_offset_reduces_speed_continuously(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out = {0};
    for (unsigned int i = 0U; i < 40U; ++i) {
        out = line_follow_step(&controller, 0x03U, 160.0f);
    }

    assert(out.filtered_position < -590);
    assert(out.base_speed_mm_s > 103.0f);
    assert(out.base_speed_mm_s < 105.0f);
}

static void test_derivative_brakes_when_line_returns_to_center(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out = {0};
    for (unsigned int i = 0U; i < 30U; ++i) {
        out = line_follow_step(&controller, 0x30U, 160.0f);
    }
    assert(out.left_mm_s > out.right_mm_s);

    out = line_follow_step(&controller, 0x18U, 160.0f);
    assert(out.left_mm_s < out.right_mm_s);
}

static void test_short_line_loss_holds_last_command_then_stops(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput valid =
        line_follow_step(&controller, 0x0CU, 160.0f);
    LineFollowOutput lost =
        line_follow_step(&controller, 0x00U, 160.0f);

    assert(lost.kind == LINE_FOLLOW_LOST);
    assert(!lost.should_stop);
    assert(nearly_equal(lost.left_mm_s, valid.left_mm_s));
    assert(nearly_equal(lost.right_mm_s, valid.right_mm_s));

    for (unsigned int i = 1U; i < LINE_FOLLOW_LOST_STOP_CYCLES; ++i) {
        lost = line_follow_step(&controller, 0x00U, 160.0f);
    }
    assert(lost.should_stop);
    assert(nearly_equal(lost.left_mm_s, 0.0f));
    assert(nearly_equal(lost.right_mm_s, 0.0f));
}

static void test_valid_line_decays_loss_counter_instead_of_clearing_it(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    (void)line_follow_step(&controller, 0x18U, 160.0f);
    (void)line_follow_step(&controller, 0x00U, 160.0f);
    (void)line_follow_step(&controller, 0x00U, 160.0f);
    assert(controller.lost_cycles == 2U);

    (void)line_follow_step(&controller, 0x18U, 160.0f);
    assert(controller.lost_cycles == 1U);
}

static void test_all_black_holds_motion_without_counting_line_loss(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput valid =
        line_follow_step(&controller, 0x18U, 160.0f);
    for (unsigned int i = 0U; i < 200U; ++i) {
        LineFollowOutput all_black =
            line_follow_step(&controller, 0xFFU, 160.0f);
        assert(!all_black.should_stop);
        assert(nearly_equal(all_black.left_mm_s, valid.left_mm_s));
        assert(nearly_equal(all_black.right_mm_s, valid.right_mm_s));
    }
    assert(controller.lost_cycles == 0U);
}

static void test_start_marker_is_crossed_straight_from_reset(void)
{
    LineFollowController controller;
    line_follow_reset(&controller);

    LineFollowOutput out =
        line_follow_step(&controller, 0xFFU, 160.0f);

    assert(out.kind == LINE_FOLLOW_MARKER);
    assert(!out.should_stop);
    assert(out.left_mm_s > 0.0f);
    assert(nearly_equal(out.left_mm_s, out.right_mm_s));
}

static void test_finish_detector_requires_three_marker_samples(void)
{
    LineFinishDetector detector;
    line_finish_reset(&detector);

    assert(!line_finish_update(&detector,
                               LINE_FOLLOW_MARKER,
                               LINE_FINISH_MIN_RUN_MS - 1U));
    assert(!line_finish_update(&detector,
                               LINE_FOLLOW_MARKER,
                               LINE_FINISH_MIN_RUN_MS));
    assert(!line_finish_update(&detector,
                               LINE_FOLLOW_MARKER,
                               LINE_FINISH_MIN_RUN_MS + 10U));
    assert(line_finish_update(&detector,
                              LINE_FOLLOW_MARKER,
                              LINE_FINISH_MIN_RUN_MS + 20U));
}

static void test_finish_detector_resets_confirmation_on_normal_line(void)
{
    LineFinishDetector detector;
    line_finish_reset(&detector);

    assert(!line_finish_update(&detector,
                               LINE_FOLLOW_MARKER,
                               LINE_FINISH_MIN_RUN_MS));
    assert(!line_finish_update(&detector,
                               LINE_FOLLOW_TRACK,
                               LINE_FINISH_MIN_RUN_MS + 10U));
    assert(!line_finish_update(&detector,
                               LINE_FOLLOW_MARKER,
                               LINE_FINISH_MIN_RUN_MS + 20U));
}

int main(void)
{
    test_sensor_pattern_classification();
    test_black_line_weights_match_this_car_orientation();
    test_reference_low_pass_and_pd_first_step();
    test_400_mm_s_offset_start_avoids_wheel_saturation();
    test_400_mm_s_sustained_offset_does_not_oversteer();
    test_centered_line_drives_straight();
    test_correction_direction_matches_physical_wheels();
    test_center_sensor_deadband_settles_to_straight();
    test_speed_schedule_uses_black_count();
    test_large_offset_reduces_speed_continuously();
    test_derivative_brakes_when_line_returns_to_center();
    test_short_line_loss_holds_last_command_then_stops();
    test_valid_line_decays_loss_counter_instead_of_clearing_it();
    test_all_black_holds_motion_without_counting_line_loss();
    test_start_marker_is_crossed_straight_from_reset();
    test_finish_detector_requires_three_marker_samples();
    test_finish_detector_resets_confirmation_on_normal_line();
    puts("line_follow_logic_test: PASS");
    return 0;
}
