#ifndef MOTOR_CHANNEL_MAP_H
#define MOTOR_CHANNEL_MAP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int16_t m2;
    int16_t m4;
} MotorChannelPair;

typedef struct {
    int16_t left;
    int16_t right;
} MotorWheelPair;

/* Confirmed hardware wiring: M4=left wheel, M2=right wheel. */
MotorChannelPair motor_channels_from_wheels(float left, float right);
MotorWheelPair motor_wheels_from_channels(int16_t m2, int16_t m4);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CHANNEL_MAP_H */
