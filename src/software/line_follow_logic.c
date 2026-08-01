#include "include/line_follow_logic.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

static const int8_t k_sensor_weights[8] = {
    -35, -25, -15, -5, 5, 15, 25, 35
};

static float clampf(float value, float low, float high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static int16_t abs_i16(int16_t value)
{
    return (value < 0) ? (int16_t)-value : value;
}

static uint8_t count_black_sensors(uint8_t mask)
{
    uint8_t count = 0U;
    while (mask != 0U) {
        count = (uint8_t)(count + (mask & 1U));
        mask >>= 1U;
    }
    return count;
}

static LineFollowOutput stopped_output(LineFollowKind kind,
                                       uint8_t black_count,
                                       int16_t filtered_position)
{
    LineFollowOutput output = {
        .left_mm_s = 0.0f,
        .right_mm_s = 0.0f,
        .base_speed_mm_s = 0.0f,
        .steering_mm_s = 0.0f,
        .filtered_position = filtered_position,
        .black_count = black_count,
        .kind = kind,
        .should_stop = true,
    };
    return output;
}

static LineFollowOutput held_output(const LineFollowController *controller,
                                    LineFollowKind kind,
                                    uint8_t black_count)
{
    LineFollowOutput output = {
        .left_mm_s = controller->last_left_mm_s,
        .right_mm_s = controller->last_right_mm_s,
        .base_speed_mm_s = controller->last_base_speed_mm_s,
        .steering_mm_s = controller->last_steering_mm_s,
        .filtered_position = controller->filtered_position,
        .black_count = black_count,
        .kind = kind,
        .should_stop = false,
    };
    return output;
}

static void remember_output(LineFollowController *controller,
                            const LineFollowOutput *output)
{
    controller->last_left_mm_s = output->left_mm_s;
    controller->last_right_mm_s = output->right_mm_s;
    controller->last_base_speed_mm_s = output->base_speed_mm_s;
    controller->last_steering_mm_s = output->steering_mm_s;
    controller->has_motion_command = true;
}

LineFollowKind line_follow_classify(uint8_t line_mask)
{
    uint8_t black_count = count_black_sensors(line_mask);
    if (black_count == 0U) {
        return LINE_FOLLOW_LOST;
    }
    if (black_count >= 4U) {
        return LINE_FOLLOW_MARKER;
    }
    return LINE_FOLLOW_TRACK;
}

int16_t line_follow_weighted_position(uint8_t line_mask)
{
    int16_t weighted_sum = 0;
    for (uint8_t i = 0U; i < 8U; ++i) {
        if ((line_mask & (uint8_t)(1U << i)) != 0U) {
            weighted_sum = (int16_t)(weighted_sum + k_sensor_weights[i]);
        }
    }
    return (int16_t)(weighted_sum * 10 * LINE_FOLLOW_POSITION_SIGN);
}

void line_finish_reset(LineFinishDetector *detector)
{
    if (detector != NULL) {
        detector->armed = false;
        detector->marker_cycles = 0U;
    }
}

bool line_finish_update(LineFinishDetector *detector,
                        LineFollowKind kind,
                        uint32_t run_elapsed_ms)
{
    if (detector == NULL) {
        return false;
    }

    if (run_elapsed_ms < LINE_FINISH_MIN_RUN_MS) {
        detector->marker_cycles = 0U;
        return false;
    }
    detector->armed = true;

    if (kind != LINE_FOLLOW_MARKER) {
        detector->marker_cycles = 0U;
        return false;
    }

    if (detector->marker_cycles < UINT8_MAX) {
        detector->marker_cycles++;
    }
    return detector->marker_cycles >= LINE_FINISH_CONFIRM_CYCLES;
}

void line_follow_reset(LineFollowController *controller)
{
    if (controller != NULL) {
        memset(controller, 0, sizeof(*controller));
    }
}

LineFollowOutput line_follow_step(LineFollowController *controller,
                                  uint8_t line_mask,
                                  float cruise_speed_mm_s)
{
    uint8_t black_count = count_black_sensors(line_mask);
    LineFollowKind kind = line_follow_classify(line_mask);

    if (controller == NULL) {
        return stopped_output(kind, black_count, 0);
    }

    cruise_speed_mm_s = clampf(cruise_speed_mm_s,
                               0.0f,
                               LINE_FOLLOW_MAX_WHEEL_SPEED_MM_S);

    if (black_count == 0U) {
        if (controller->lost_cycles < UINT16_MAX) {
            controller->lost_cycles++;
        }
        if (controller->lost_cycles >= LINE_FOLLOW_LOST_STOP_CYCLES) {
            return stopped_output(kind,
                                  black_count,
                                  controller->filtered_position);
        }
        return held_output(controller, kind, black_count);
    }

    /*
     * All-black patches keep the last valid command and do not age the loss
     * timeout. From reset, cross the start marker conservatively at 0.8x;
     * Sun's direct-PWM car used a separate 120 ms full-power start boost.
     */
    if (black_count == 8U) {
        if (controller->has_motion_command) {
            return held_output(controller, kind, black_count);
        }

        LineFollowOutput start_marker = {
            .left_mm_s = cruise_speed_mm_s *
                         LINE_FOLLOW_MULTI_SPEED_MULTIPLIER,
            .right_mm_s = cruise_speed_mm_s *
                          LINE_FOLLOW_MULTI_SPEED_MULTIPLIER,
            .base_speed_mm_s = cruise_speed_mm_s *
                               LINE_FOLLOW_MULTI_SPEED_MULTIPLIER,
            .steering_mm_s = 0.0f,
            .filtered_position = controller->filtered_position,
            .black_count = black_count,
            .kind = kind,
            .should_stop = false,
        };
        remember_output(controller, &start_marker);
        return start_marker;
    }

    /* Reference code decays a previous loss one count per valid sample. */
    if (controller->lost_cycles > 0U) {
        controller->lost_cycles--;
    }

    int16_t raw_position = line_follow_weighted_position(line_mask);
    int16_t alpha = (black_count >= 3U) ? 2 : 3;
    controller->filtered_position = (int16_t)(
        ((10 - alpha) * controller->filtered_position +
         alpha * raw_position) / 10);

    float base_speed = cruise_speed_mm_s;
    if (black_count <= 1U) {
        base_speed = cruise_speed_mm_s *
                     LINE_FOLLOW_SINGLE_SPEED_MULTIPLIER;
    } else if (black_count >= 4U) {
        base_speed = cruise_speed_mm_s *
                     LINE_FOLLOW_MULTI_SPEED_MULTIPLIER;
    }

    int16_t abs_position = abs_i16(controller->filtered_position);
    if (abs_position > LINE_FOLLOW_SLOW_FPOS_START) {
        int16_t range = LINE_FOLLOW_SLOW_FPOS_FULL -
                        LINE_FOLLOW_SLOW_FPOS_START;
        int16_t over = abs_position - LINE_FOLLOW_SLOW_FPOS_START;
        if (over > range) {
            over = range;
        }
        base_speed -= base_speed * (float)over *
                      LINE_FOLLOW_SLOW_MAX_RATIO / (float)range;
    }

    int16_t proportional = controller->filtered_position;
    if (proportional > -LINE_FOLLOW_FPOS_DEADBAND &&
        proportional < LINE_FOLLOW_FPOS_DEADBAND) {
        proportional = 0;
    }
    int16_t derivative = (int16_t)(controller->filtered_position -
                                   controller->previous_position);
    controller->previous_position = controller->filtered_position;

    float steering_gain_speed =
        (base_speed > cruise_speed_mm_s) ? cruise_speed_mm_s : base_speed;
    float steering = ((float)proportional * LINE_FOLLOW_PD_KP +
                      (float)derivative * LINE_FOLLOW_PD_KD) *
                     steering_gain_speed /
                     LINE_FOLLOW_PD_REF_SPEED /
                     LINE_FOLLOW_PD_GAIN_DIV;

    float steering_limit = base_speed * (4.0f / 3.0f);
    if (steering_limit < 20.0f) {
        steering_limit = 20.0f;
    }
    steering = clampf(steering, -steering_limit, steering_limit);

    LineFollowOutput output = {
        .left_mm_s = clampf(base_speed + steering,
                            -LINE_FOLLOW_MAX_WHEEL_SPEED_MM_S,
                            LINE_FOLLOW_MAX_WHEEL_SPEED_MM_S),
        .right_mm_s = clampf(base_speed - steering,
                             -LINE_FOLLOW_MAX_WHEEL_SPEED_MM_S,
                             LINE_FOLLOW_MAX_WHEEL_SPEED_MM_S),
        .base_speed_mm_s = base_speed,
        .steering_mm_s = steering,
        .filtered_position = controller->filtered_position,
        .black_count = black_count,
        .kind = kind,
        .should_stop = false,
    };

    remember_output(controller, &output);
    return output;
}
