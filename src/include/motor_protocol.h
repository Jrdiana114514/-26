/*
 * Pure helpers for classifying motor-board UART response payloads.
 *
 * Frames passed here do not include the leading '$' or trailing '#'.
 */

#ifndef MOTOR_PROTOCOL_H
#define MOTOR_PROTOCOL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

bool motor_protocol_parse_battery(const char *frame, float *volts);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_PROTOCOL_H */
