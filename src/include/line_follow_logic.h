/*
 * Pure line-following control logic derived from Sun's proven controller.
 *
 * This module has no DriverLib or FreeRTOS dependency, so the complete
 * sensor-to-wheel calculation can be tested on a host computer.
 *
 * Sensor mask: bit 0 = X1 (leftmost), bit 7 = X8 (rightmost), 1 = black.
 * Motors: left_mm_s = physical left/M4, right_mm_s = physical right/M2.
 */

#ifndef LINE_FOLLOW_LOGIC_H
#define LINE_FOLLOW_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* First parameters to tune on the car. Keep them together. */
#define LINE_FOLLOW_CRUISE_SPEED_MM_S       400.0f
#define LINE_FOLLOW_POSITION_SIGN             1
#define LINE_FOLLOW_FPOS_DEADBAND             60
#define LINE_FOLLOW_PD_KP                   0.05f
#define LINE_FOLLOW_PD_KD                   0.16f
#define LINE_FOLLOW_PD_REF_SPEED            40.0f
#define LINE_FOLLOW_PD_GAIN_DIV              3.0f

/* Reference speed scheduling, expressed as ratios so mm/s remains coherent. */
#define LINE_FOLLOW_SINGLE_SPEED_MULTIPLIER   1.0f
#define LINE_FOLLOW_MULTI_SPEED_MULTIPLIER    0.8f
#define LINE_FOLLOW_SLOW_FPOS_START           200
#define LINE_FOLLOW_SLOW_FPOS_FULL            600
#define LINE_FOLLOW_SLOW_MAX_RATIO           0.35f
#define LINE_FOLLOW_MAX_WHEEL_SPEED_MM_S     500.0f

/* Stop promptly during track testing instead of holding a lost line for 1 s. */
#define LINE_FOLLOW_CONTROL_PERIOD_MS          10U
#define LINE_FOLLOW_LOST_TIMEOUT_MS           200U
#define LINE_FOLLOW_LOST_STOP_CYCLES \
    (LINE_FOLLOW_LOST_TIMEOUT_MS / LINE_FOLLOW_CONTROL_PERIOD_MS)

/* Keep the existing five-second start-line lockout, then confirm for 30 ms. */
#define LINE_FINISH_MIN_RUN_MS               5000U
#define LINE_FINISH_CONFIRM_CYCLES              3U

typedef enum {
    LINE_FOLLOW_TRACK = 0,
    LINE_FOLLOW_LOST,
    LINE_FOLLOW_MARKER
} LineFollowKind;

typedef struct {
    int16_t  filtered_position;
    int16_t  previous_position;
    float    last_base_speed_mm_s;
    float    last_steering_mm_s;
    float    last_left_mm_s;
    float    last_right_mm_s;
    uint16_t lost_cycles;
    bool     has_motion_command;
} LineFollowController;

typedef struct {
    float          left_mm_s;
    float          right_mm_s;
    float          base_speed_mm_s;
    float          steering_mm_s;
    int16_t        filtered_position;
    uint8_t        black_count;
    LineFollowKind kind;
    bool           should_stop;
} LineFollowOutput;

typedef struct {
    bool    armed;
    uint8_t marker_cycles;
} LineFinishDetector;

LineFollowKind line_follow_classify(uint8_t line_mask);

/* Weighted black-line position in fpos units: -800..+800, center = 0. */
int16_t line_follow_weighted_position(uint8_t line_mask);

void line_follow_reset(LineFollowController *controller);
void line_finish_reset(LineFinishDetector *detector);
bool line_finish_update(LineFinishDetector *detector,
                        LineFollowKind kind,
                        uint32_t run_elapsed_ms);

/* Run one 10 ms sensor-to-wheel controller step. */
LineFollowOutput line_follow_step(LineFollowController *controller,
                                  uint8_t line_mask,
                                  float cruise_speed_mm_s);

#ifdef __cplusplus
}
#endif

#endif /* LINE_FOLLOW_LOGIC_H */
