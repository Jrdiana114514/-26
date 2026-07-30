#include "include/motor_channel_map.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static void test_logical_wheel_commands_map_left_to_m4_and_right_to_m2(void)
{
    MotorChannelPair channels =
        motor_channels_from_wheels(123.0f, 456.0f);

    assert(channels.m2 == 456);
    assert(channels.m4 == 123);
}

static void test_channel_feedback_maps_m4_to_left_and_m2_to_right(void)
{
    MotorWheelPair wheels = motor_wheels_from_channels(456, 123);

    assert(wheels.left == 123);
    assert(wheels.right == 456);
}

static void test_command_mapping_preserves_direction_and_limits_range(void)
{
    MotorChannelPair channels =
        motor_channels_from_wheels(-1200.0f, 1000.6f);

    assert(channels.m4 == -1000);
    assert(channels.m2 == 1000);
}

int main(void)
{
    test_logical_wheel_commands_map_left_to_m4_and_right_to_m2();
    test_channel_feedback_maps_m4_to_left_and_m2_to_right();
    test_command_mapping_preserves_direction_and_limits_range();
    puts("motor_channel_map_test: PASS");
    return 0;
}
