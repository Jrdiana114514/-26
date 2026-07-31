#include "include/line_follow_logic.h"

#include <stddef.h>
#include <string.h>

#define LINE_FOLLOW_CENTER_DEADBAND     0.50f
#define LINE_FOLLOW_KP_MM_S            14.0f
#define LINE_FOLLOW_KD_MM_S            30.0f
#define LINE_FOLLOW_MAX_CORRECTION      45.0f
#define LINE_FOLLOW_CURVE_SLOWDOWN     16.0f
#define LINE_FOLLOW_MIN_TRACK_SPEED    100.0f
#define LINE_FOLLOW_MARKER_SPEED       140.0f
#define LINE_FOLLOW_SEARCH_SPEED        60.0f
#define LINE_FOLLOW_SEARCH_CORRECTION   20.0f
#define LINE_FOLLOW_MAX_WHEEL_SPEED    500.0f
#define LINE_FOLLOW_INTEGRAL_LIMIT      20.0f
#define LINE_FOLLOW_PID_P_MAX           25.0f
#define LINE_FOLLOW_PID_I_MAX            0.5f
#define LINE_FOLLOW_PID_D_MAX           50.0f

static const LineFollowPid k_default_pid = {
    .p = LINE_FOLLOW_KP_MM_S,
    .i = 0.0f,
    .d = LINE_FOLLOW_KD_MM_S,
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

static float absf(float value)
{
    return (value < 0.0f) ? -value : value;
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
    controller->integral_error = 0.0f;
    controller->lost_cycles = 0U;
}

LineFollowPid line_follow_default_pid(void)
{
    return k_default_pid;
}

bool line_follow_pid_is_safe(const LineFollowPid *pid)
{
    return pid != NULL &&
           pid->p >= 0.0f && pid->p <= LINE_FOLLOW_PID_P_MAX &&
           pid->i >= 0.0f && pid->i <= LINE_FOLLOW_PID_I_MAX &&
           pid->d >= 0.0f && pid->d <= LINE_FOLLOW_PID_D_MAX;
}

bool line_control_watchdog_expired(bool running,
                                   uint32_t heartbeat_age_ms)
{
    return running &&
           heartbeat_age_ms >= LINE_CONTROL_WATCHDOG_TIMEOUT_MS;
}

/*
 * Parse the small decimal values used by the tuning protocol without pulling
 * floating-point scanf into the 100 Hz control task.  Besides using much less
 * stack on MSPM0, the explicit cursor makes the wire grammar strict.
 */
static bool parse_pid_decimal(const char **cursor, float *value)
{
    if (cursor == NULL || *cursor == NULL || value == NULL) {
        return false;
    }

    const char *p = *cursor;
    bool negative = false;
    if (*p == '+' || *p == '-') {
        negative = (*p == '-');
        p++;
    }

    bool has_digit = false;
    float parsed = 0.0f;
    while (*p >= '0' && *p <= '9') {
        has_digit = true;
        parsed = parsed * 10.0f + (float)(*p - '0');
        if (parsed > 1000000.0f) {
            return false;
        }
        p++;
    }

    if (*p == '.') {
        float place = 0.1f;
        p++;
        while (*p >= '0' && *p <= '9') {
            has_digit = true;
            parsed += (float)(*p - '0') * place;
            place *= 0.1f;
            p++;
        }
    }

    if (!has_digit) {
        return false;
    }

    if (*p == 'e' || *p == 'E') {
        bool exponent_negative = false;
        uint8_t exponent = 0U;
        p++;
        if (*p == '+' || *p == '-') {
            exponent_negative = (*p == '-');
            p++;
        }
        if (*p < '0' || *p > '9') {
            return false;
        }
        while (*p >= '0' && *p <= '9') {
            exponent = (uint8_t)(exponent * 10U + (uint8_t)(*p - '0'));
            if (exponent > 20U) {
                return false;
            }
            p++;
        }
        while (exponent > 0U) {
            parsed = exponent_negative ? parsed * 0.1f : parsed * 10.0f;
            exponent--;
        }
    }

    *value = negative ? -parsed : parsed;
    *cursor = p;
    return true;
}

bool line_tuning_parse_command(const char *text, LineTuningCommand *command)
{
    if (text == NULL || command == NULL) {
        return false;
    }

    command->kind = LINE_TUNING_COMMAND_NONE;
    command->pid = k_default_pid;

    if (strcmp(text, "STATUS") == 0) {
        command->kind = LINE_TUNING_COMMAND_STATUS;
        return true;
    }
    if (strcmp(text, "STOP") == 0) {
        command->kind = LINE_TUNING_COMMAND_STOP;
        return true;
    }

    const char *cursor = text;
    LineFollowPid candidate = {0};
    if (strncmp(cursor, "SET P:", 6U) != 0) {
        return false;
    }
    cursor += 6;
    if (!parse_pid_decimal(&cursor, &candidate.p) ||
        strncmp(cursor, " I:", 3U) != 0) {
        return false;
    }
    cursor += 3;
    if (!parse_pid_decimal(&cursor, &candidate.i) ||
        strncmp(cursor, " D:", 3U) != 0) {
        return false;
    }
    cursor += 3;
    if (!parse_pid_decimal(&cursor, &candidate.d) || *cursor != '\0' ||
        !line_follow_pid_is_safe(&candidate)) {
        return false;
    }

    command->kind = LINE_TUNING_COMMAND_SET_PID;
    command->pid = candidate;
    return true;
}

LineFollowOutput line_follow_step_with_pid(LineFollowController *controller,
                                           uint8_t line_mask,
                                           int16_t position_error,
                                           float cruise_speed_mm_s,
                                           const LineFollowPid *pid)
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

    if (!line_follow_pid_is_safe(pid)) {
        pid = &k_default_pid;
    }

    cruise_speed_mm_s =
        clampf(cruise_speed_mm_s, 0.0f, LINE_FOLLOW_MAX_WHEEL_SPEED);

    if (output.kind == LINE_FOLLOW_MARKER) {
        float marker_speed =
            clampf(cruise_speed_mm_s, 0.0f, LINE_FOLLOW_MARKER_SPEED);
        controller->lost_cycles = 0U;
        controller->control_error = 0.0f;
        controller->previous_error = 0.0f;
        controller->integral_error = 0.0f;
        output.left_mm_s = marker_speed;
        output.right_mm_s = marker_speed;
        return output;
    }

    if (output.kind == LINE_FOLLOW_LOST) {
        controller->lost_cycles++;
        if (controller->lost_cycles >= LINE_FOLLOW_LOST_STOP_CYCLES) {
            output.should_stop = true;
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
        return output;
    }

    controller->lost_cycles = 0U;

    float raw_error = (float)position_error / 1000.0f;
    controller->control_error =
        (absf(raw_error) <= LINE_FOLLOW_CENTER_DEADBAND) ? 0.0f : raw_error;

    /*
     * The default direct-PD profile follows the structure used by Pololu's
     * documented QTR line follower and 3pi+ example. Runtime tuning may add a
     * bounded I term. The whole +/-0.5 center band is straight:
     * this is the profile that completed the track at 140, 160 and 180 mm/s.
     * When an outer sensor returns to that band, the one-step D term applies
     * an opposing command instead of continuing the old turn through center.
     *
     * https://pololu.github.io/qtr-sensors-arduino/md_usage.html#pid-control
     * https://github.com/pololu/pololu-3pi-2040-robot/blob/master/micropython_demo/line_follower.py
     */
    float derivative =
        controller->control_error - controller->previous_error;
    controller->previous_error = controller->control_error;
    controller->integral_error = clampf(
        controller->integral_error + controller->control_error,
        -LINE_FOLLOW_INTEGRAL_LIMIT,
        LINE_FOLLOW_INTEGRAL_LIMIT);

    /*
     * Keep steering gain and the low-speed floor independent of cruise speed.
     * Scaling them with cruise made the already proven 160 mm/s profile more
     * aggressive than the earlier 180 mm/s profile and drove edge-to-edge
     * oscillation.
     */
    float base_speed = cruise_speed_mm_s -
        LINE_FOLLOW_CURVE_SLOWDOWN * absf(controller->control_error);
    float minimum_track_speed =
        clampf(LINE_FOLLOW_MIN_TRACK_SPEED, 0.0f, cruise_speed_mm_s);
    base_speed =
        clampf(base_speed, minimum_track_speed, cruise_speed_mm_s);

    float correction =
        pid->p * controller->control_error +
        pid->i * controller->integral_error +
        pid->d * derivative;
    correction = clampf(correction,
                        -LINE_FOLLOW_MAX_CORRECTION,
                        LINE_FOLLOW_MAX_CORRECTION);

    /*
     * Negative error: line is on the left, so slow the left wheel and speed
     * up the right wheel to steer left. Positive error does the opposite.
     */
    output.left_mm_s =
        clampf(base_speed + correction, 0.0f, LINE_FOLLOW_MAX_WHEEL_SPEED);
    output.right_mm_s =
        clampf(base_speed - correction, 0.0f, LINE_FOLLOW_MAX_WHEEL_SPEED);
    return output;
}

LineFollowOutput line_follow_step(LineFollowController *controller,
                                  uint8_t line_mask,
                                  int16_t position_error,
                                  float cruise_speed_mm_s)
{
    return line_follow_step_with_pid(controller,
                                     line_mask,
                                     position_error,
                                     cruise_speed_mm_s,
                                     &k_default_pid);
}
