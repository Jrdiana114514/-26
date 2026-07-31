#include "include/line_follow_logic.h"

#include <stddef.h>

#define LINE_FOLLOW_REFERENCE_SPEED_MM_S       140.0f
#define LINE_FOLLOW_KP_AT_REFERENCE_MM_S        14.0f
#define LINE_FOLLOW_KD_AT_REFERENCE_MM_S        30.0f
#define LINE_FOLLOW_MAX_CORRECTION_AT_REFERENCE 45.0f
#define LINE_FOLLOW_SLOWDOWN_AT_REFERENCE       16.0f
#define LINE_FOLLOW_MIN_SPEED_AT_REFERENCE     100.0f
/* Ten 10 ms steps from zero to the 140 mm/s reference cruise speed. */
#define LINE_FOLLOW_MAX_WHEEL_DELTA_AT_REFERENCE 14.0f
#define LINE_FOLLOW_MARKER_SPEED       140.0f
#define LINE_FOLLOW_SEARCH_SPEED        60.0f
#define LINE_FOLLOW_SEARCH_CORRECTION   20.0f
#define LINE_FOLLOW_MAX_WHEEL_SPEED    500.0f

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

static float absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float slew_toward(float current, float target, float max_delta)
{
    if (target > current + max_delta) {
        return current + max_delta;
    }
    if (target < current - max_delta) {
        return current - max_delta;
    }
    return target;
}

static void remember_wheel_commands(LineFollowController *controller,
                                    const LineFollowOutput *output)
{
    controller->previous_left_mm_s = output->left_mm_s;
    controller->previous_right_mm_s = output->right_mm_s;
}

static void apply_track_slew(LineFollowController *controller,
                             LineFollowOutput *output,
                             float max_delta)
{
    output->left_mm_s =
        slew_toward(controller->previous_left_mm_s,
                    output->left_mm_s,
                    max_delta);
    output->right_mm_s =
        slew_toward(controller->previous_right_mm_s,
                    output->right_mm_s,
                    max_delta);
    remember_wheel_commands(controller, output);
}

static uint8_t count_active_sensors(uint8_t mask)
{
    uint8_t count = 0U;
    while (mask != 0U) {
        count = (uint8_t)(count + (mask & 1U));
        mask >>= 1U;
    }
    return count;
}

LineFollowKind line_follow_classify(uint8_t line_mask)
{
    if (line_mask == 0U) {
        return LINE_FOLLOW_LOST;
    }

    /*
     * The normal 1.8 cm guide line covers only the central few probes.  The
     * car crosses the 5 cm transverse A marker diagonally, so four active
     * probes are sufficient. Normal line plus the known X8 false trigger has
     * reached only three probes in testing.
     */
    if (count_active_sensors(line_mask) >= 4U) {
        return LINE_FOLLOW_MARKER;
    }

    return LINE_FOLLOW_TRACK;
}

void line_finish_reset(LineFinishDetector *detector)
{
    if (detector == NULL) {
        return;
    }

    detector->armed = false;
}

bool line_finish_update(LineFinishDetector *detector,
                        LineFollowKind kind,
                        uint32_t run_elapsed_ms)
{
    if (detector == NULL) {
        return false;
    }

    if (run_elapsed_ms >= LINE_FINISH_MIN_RUN_MS) {
        detector->armed = true;
    }

    /*
     * Each sensor bit has already passed the GPIO integrator debounce. Four
     * simultaneous active probes are wider than the normal 1.8 cm line,
     * so one classified marker sample is sufficient during a dynamic pass.
     */
    return detector->armed && kind == LINE_FOLLOW_MARKER;
}

void line_follow_reset(LineFollowController *controller)
{
    if (controller == NULL) {
        return;
    }

    controller->control_error = 0.0f;
    controller->previous_error = 0.0f;
    controller->previous_left_mm_s = 0.0f;
    controller->previous_right_mm_s = 0.0f;
    controller->lost_cycles = 0U;
}

LineFollowOutput line_follow_step(LineFollowController *controller,
                                  uint8_t line_mask,
                                  int16_t position_error,
                                  float cruise_speed_mm_s)
{
    LineFollowOutput output = {
        .left_mm_s = 0.0f,
        .right_mm_s = 0.0f,
        .kind = line_follow_classify(line_mask),
        .should_stop = false,
    };

    if (controller == NULL) {
        output.should_stop = true;
        return output;
    }

    cruise_speed_mm_s =
        clampf(cruise_speed_mm_s, 0.0f, LINE_FOLLOW_MAX_WHEEL_SPEED);

    if (cruise_speed_mm_s <= 0.0f) {
        controller->previous_left_mm_s = 0.0f;
        controller->previous_right_mm_s = 0.0f;
        return output;
    }

    float speed_scale =
        cruise_speed_mm_s / LINE_FOLLOW_REFERENCE_SPEED_MM_S;
    float max_wheel_delta =
        LINE_FOLLOW_MAX_WHEEL_DELTA_AT_REFERENCE * speed_scale;

    if (output.kind == LINE_FOLLOW_MARKER) {
        float marker_speed =
            clampf(cruise_speed_mm_s, 0.0f, LINE_FOLLOW_MARKER_SPEED);
        controller->lost_cycles = 0U;
        controller->control_error = 0.0f;
        controller->previous_error = 0.0f;
        output.left_mm_s = marker_speed;
        output.right_mm_s = marker_speed;
        apply_track_slew(controller, &output, max_wheel_delta);
        return output;
    }

    if (output.kind == LINE_FOLLOW_LOST) {
        controller->lost_cycles++;
        if (controller->lost_cycles >= LINE_FOLLOW_LOST_STOP_CYCLES) {
            output.should_stop = true;
            remember_wheel_commands(controller, &output);
            return output;
        }

        float correction = 0.0f;
        if (controller->control_error < -0.1f) {
            correction = -LINE_FOLLOW_SEARCH_CORRECTION;
        } else if (controller->control_error > 0.1f) {
            correction = LINE_FOLLOW_SEARCH_CORRECTION;
        }

        output.left_mm_s = LINE_FOLLOW_SEARCH_SPEED + correction;
        output.right_mm_s = LINE_FOLLOW_SEARCH_SPEED - correction;
        remember_wheel_commands(controller, &output);
        return output;
    }

    controller->lost_cycles = 0U;

    float raw_error = (float)position_error / 1000.0f;
    controller->control_error = raw_error;

    /*
     * Direct PD follows the structure used by Pololu's documented QTR line
     * follower and 3pi+ example. The derivative uses only the current
     * position change. It is not low-pass filtered: the 180 mm/s track test
     * showed that extending D across later samples adds destabilizing lag.
     *
     * https://pololu.github.io/qtr-sensors-arduino/md_usage.html#pid-control
     * https://github.com/pololu/pololu-3pi-2040-robot/blob/master/micropython_demo/line_follower.py
     */
    float derivative =
        controller->control_error - controller->previous_error;
    controller->previous_error = controller->control_error;

    /*
     * Scale the proven 140 mm/s wheel profile with cruise speed. This keeps
     * the inner/outer wheel ratio, and therefore nominal path curvature,
     * unchanged while speed is raised one test step at a time.
     */
    float base_speed = cruise_speed_mm_s -
        LINE_FOLLOW_SLOWDOWN_AT_REFERENCE * speed_scale *
        absf(controller->control_error);
    float minimum_track_speed =
        clampf(LINE_FOLLOW_MIN_SPEED_AT_REFERENCE * speed_scale,
               0.0f,
               cruise_speed_mm_s);
    base_speed =
        clampf(base_speed, minimum_track_speed, cruise_speed_mm_s);

    float correction = speed_scale *
        (LINE_FOLLOW_KP_AT_REFERENCE_MM_S * controller->control_error +
         LINE_FOLLOW_KD_AT_REFERENCE_MM_S * derivative);
    float max_correction =
        LINE_FOLLOW_MAX_CORRECTION_AT_REFERENCE * speed_scale;
    correction = clampf(correction,
                        -max_correction,
                        max_correction);

    /*
     * Negative error: line is on the left, so slow the left wheel and speed
     * up the right wheel to steer left. Positive error does the opposite.
     */
    output.left_mm_s =
        clampf(base_speed + correction, 0.0f, LINE_FOLLOW_MAX_WHEEL_SPEED);
    output.right_mm_s =
        clampf(base_speed - correction, 0.0f, LINE_FOLLOW_MAX_WHEEL_SPEED);
    apply_track_slew(controller, &output, max_wheel_delta);
    return output;
}
