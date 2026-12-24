/** @file motor.h  @brief PWM and direction for 4 motors (owner: Malak). */
#ifndef MOTOR_H
#define MOTOR_H
#include <stdbool.h>
#include "robot_config.h"

/** Set up direction pins, start PWM at 0 duty. False if a PWM timer is not configured. */
bool motor_init(void);
/** duty in -1..1, positive = robot forward. Clamped to ROBOT_MAX_DUTY. ISR safe. */
void motor_set_duty(int wheel, float duty);
/** All outputs off (coast). ISR safe. */
void motor_stop_all(void);
#endif
