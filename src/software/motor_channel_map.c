#include "include/motor_channel_map.h"

static int16_t speed_to_command(float speed)
{
    if (speed > 1000.0f) {
        speed = 1000.0f;
    } else if (speed < -1000.0f) {
        speed = -1000.0f;
    }

    return (int16_t)(speed >= 0.0f ? speed + 0.5f : speed - 0.5f);
}

MotorChannelPair motor_channels_from_wheels(float left, float right)
{
    MotorChannelPair channels = {
        .m2 = speed_to_command(right),
        .m4 = speed_to_command(left),
    };
    return channels;
}

MotorWheelPair motor_wheels_from_channels(int16_t m2, int16_t m4)
{
    MotorWheelPair wheels = {
        .left = m4,
        .right = m2,
    };
    return wheels;
}
