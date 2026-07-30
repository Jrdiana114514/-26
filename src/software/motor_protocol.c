#include "include/motor_protocol.h"

#include <stdio.h>
#include <string.h>

bool motor_protocol_parse_battery(const char *frame, float *volts)
{
    if (frame == NULL || volts == NULL ||
        strncmp(frame, "Battery:", 8U) != 0) {
        return false;
    }

    float parsed_volts = 0.0f;
    char suffix = '\0';
    char extra = '\0';
    int fields =
        sscanf(frame, "Battery:%f%c%c", &parsed_volts, &suffix, &extra);

    if (fields != 2 || suffix != 'V' ||
        parsed_volts <= 0.0f || parsed_volts > 60.0f) {
        return false;
    }

    *volts = parsed_volts;
    return true;
}
