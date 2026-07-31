/*
 *  Pure line-following control logic.
 *
 *  This module deliberately has no DriverLib or FreeRTOS dependency so its
 *  sensor-pattern and steering behaviour can be checked outside the target.
 *
 *  Sensor mask convention:
 *    bit 0 = X1 (leftmost), bit 7 = X8 (rightmost), 1 = black line.
 *
 *  Motor convention:
 *    left_mm_s  -> physical left wheel (driver channel M4)
 *    right_mm_s -> physical right wheel (driver channel M2)
 */

#ifndef LINE_FOLLOW_LOGIC_H
#define LINE_FOLLOW_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* At 100 Hz this allows 70 ms of line-loss recovery, then stops on cycle 8. */
#define LINE_FOLLOW_LOST_STOP_CYCLES  8U
/* Ignore A markers during the first five seconds of motor operation. */
#define LINE_FINISH_MIN_RUN_MS  5000U
/* Independent supervisor stops motion after 250 ms without control progress. */
#define LINE_CONTROL_WATCHDOG_TIMEOUT_MS 250U

typedef enum {
    LINE_FOLLOW_TRACK = 0,
    LINE_FOLLOW_LOST,
    LINE_FOLLOW_MARKER
} LineFollowKind;

typedef struct {
    float    control_error;
    float    previous_error;
    float    integral_error;
    uint16_t lost_cycles;
} LineFollowController;

typedef struct {
    float p;
    float i;
    float d;
} LineFollowPid;

typedef enum {
    LINE_TUNING_COMMAND_NONE = 0,
    LINE_TUNING_COMMAND_SET_PID,
    LINE_TUNING_COMMAND_STATUS,
    LINE_TUNING_COMMAND_STOP
} LineTuningCommandKind;

typedef struct {
    LineTuningCommandKind kind;
    LineFollowPid pid;
} LineTuningCommand;

typedef struct {
    float          left_mm_s;
    float          right_mm_s;
    LineFollowKind kind;
    bool           should_stop;
} LineFollowOutput;

typedef struct {
    bool armed;
} LineFinishDetector;

LineFollowKind line_follow_classify(uint8_t line_mask);
void line_follow_reset(LineFollowController *controller);
void line_finish_reset(LineFinishDetector *detector);
bool line_finish_update(LineFinishDetector *detector,
                        LineFollowKind kind,
                        uint32_t run_elapsed_ms);

/*
 * Run one 10 ms controller step.
 *
 * position_error is the weighted sensor error from -3500 to +3500:
 * negative means the line is left of the car, positive means it is right.
 */
LineFollowOutput line_follow_step(LineFollowController *controller,
                                  uint8_t line_mask,
                                  int16_t position_error,
                                  float cruise_speed_mm_s);
LineFollowOutput line_follow_step_with_pid(LineFollowController *controller,
                                           uint8_t line_mask,
                                           int16_t position_error,
                                           float cruise_speed_mm_s,
                                           const LineFollowPid *pid);
LineFollowPid line_follow_default_pid(void);
bool line_follow_pid_is_safe(const LineFollowPid *pid);
bool line_tuning_parse_command(const char *text, LineTuningCommand *command);
bool line_control_watchdog_expired(bool running,
                                   uint32_t heartbeat_age_ms);

#ifdef __cplusplus
}
#endif

#endif /* LINE_FOLLOW_LOGIC_H */
