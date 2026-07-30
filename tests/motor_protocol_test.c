#include "include/motor_protocol.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_telemetry_frame_is_not_a_battery_response(void)
{
    float volts = 0.0f;

    assert(!motor_protocol_parse_battery("MTEP:0,12,0,11", &volts));
    assert(!motor_protocol_parse_battery("MSPD:0,140,0,140", &volts));
}

static void test_battery_response_is_parsed_after_stale_telemetry(void)
{
    static const char *frames[] = {
        "MTEP:0,12,0,11",
        "MSPD:0,140,0,140",
        "Battery:12.34V",
    };
    float volts = 0.0f;
    bool found = false;

    for (unsigned int i = 0U;
         i < sizeof(frames) / sizeof(frames[0]);
         ++i) {
        if (motor_protocol_parse_battery(frames[i], &volts)) {
            found = true;
            break;
        }
    }

    assert(found);
    assert(fabsf(volts - 12.34f) < 0.001f);
}

static void test_malformed_battery_response_is_rejected(void)
{
    float volts = 0.0f;

    assert(!motor_protocol_parse_battery(NULL, &volts));
    assert(!motor_protocol_parse_battery("Battery:bad", &volts));
    assert(!motor_protocol_parse_battery("Battery:12.3", &volts));
    assert(!motor_protocol_parse_battery("Battery:12.3Vextra", &volts));
    assert(!motor_protocol_parse_battery("Battery:12.3V", NULL));
}

int main(void)
{
    test_telemetry_frame_is_not_a_battery_response();
    test_battery_response_is_parsed_after_stale_telemetry();
    test_malformed_battery_response_is_rejected();
    puts("motor_protocol_test: PASS");
    return 0;
}
