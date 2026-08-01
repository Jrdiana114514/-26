/*
 *  ======== motor_driver_uart.h ========
 *  4-Way Motor Driver Board — UART1 proxy + board PID API.
 *
 *  The driver board has its own built-in closed-loop PID speed controller.
 *  We set PID params and target speed on the board; it runs PID internally.
 *  Direct PWM bypass is also available.
 *
 *  Hardware:
 *    UART1: PA8 TX, PA9 RX @ 115200 8N1
 *
 *  Protocol:
 *    Commands:  $cmd:args#          (no CR/LF — '#' is the terminator)
 *    Responses: $KEY:data#          (terminated by '#')
 *
 *    Board PID speed control:
 *      $mpid:P,I,D#                 — set board internal PID parameters
 *      $spd:M1,M2,M3,M4#            — target wheel speed (mm/s)
 *
 *    Direct PWM:
 *      $pwm:M1,M2,M3,M4#            — raw PWM (-3600 ~ +3600)
 *
 *    Config / Upload:
 *      $mtype:N#  $deadzone:N#  $mline:N#  $mphase:N#  $wdiameter:F#
 *      $upload:ALL,10ms,SPD#         — enable periodic encoder/speed upload
 *
 *    Query:
 *      $read_vol#                    →  $Battery:X.XXV#
 *
 *  Motor mapping (our 2-wheel car uses M2 and M4):
 *    M2=RIGHT, M4=LEFT; positive speed drives both wheels forward.
 */

#ifndef MOTOR_DRIVER_UART_H
#define MOTOR_DRIVER_UART_H

#include "motor_driver_reg.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Init ---- */
bool motor_driver_init(void);

/* ---- TT Encoder config sequence ---- */
bool cmd_config_tt_encoder(MotorDriverReg *r);

/* ---- Board PID parameters (sets $mpid:P,I,D#) ---- */
void motor_send_pid(float kp, float ki, float kd);

/* ---- Speed control (board PID, target wheel speed in mm/s) ----
 *
 *  Sends $spd:M1,M2,M3,M4#.  M1/M3 should be 0 for our 2-wheel car.
 *  Mapping: M2=RIGHT, M4=LEFT.
 */
bool motor_send_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4);

/* Speed in mm/s — maps left to M4 and right to M2, then sends $spd:. */
bool motor_send_speed_mm_s(float left_mm_s, float right_mm_s);

/* Clear the stop latch immediately before a deliberate new run. */
bool motor_motion_arm(void);

/* Number of UART1 command deliveries that exceeded the bounded TX wait. */
uint32_t motor_get_uart_tx_timeout_count(void);

/* ---- Direct PWM (raw, bypasses board PID) ----
 *
 *  Sends $pwm:M1,M2,M3,M4#.  M1/M3 should be 0 for our 2-wheel car.
 *  Range: -3600 ~ +3600.  Deadzone is configured separately on the board.
 */
void motor_send_pwm(int16_t m1, int16_t m2, int16_t m3, int16_t m4);

/* ---- Stop ---- */
void motor_send_stop(void);

/* ---- SYNC: read UART1 → write shadow register ---- */
void sync_encoder_from_device(MotorDriverReg *r);
void sync_config_from_device(MotorDriverReg *r);

/* ---- Battery health check ---- */
uint16_t motor_read_battery_voltage(void);

/* ---- printf redirect (fputc override) ---- */
void motor_uart_putchar(char c);

/* ---- Print motor config to debug-UART (UART0, non-blocking) ---- */
void motor_print_config(bool ok);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_DRIVER_UART_H */
