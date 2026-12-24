/** @file wheel_control.h  @brief 4-wheel speed loop and the comms interface. */
#ifndef WHEEL_CONTROL_H
#define WHEEL_CONTROL_H
#include <stdbool.h>
#include "encoder.h"
#include "motor.h"

/** Call once after all MX_..._Init(). False = hardware not configured, motors stay off. */
bool wheel_control_init(void);
/** Option A: call continuously from the main loop. Runs at ROBOT_CONTROL_HZ. */
void wheel_control_poll(void);
/** Option B: call from a ROBOT_CONTROL_HZ timer ISR. Use A or B, never both. */
void wheel_control_update(float dt_s);

/* ---- Interface used by Omar's comms code -------------------------------- */
/** Targets in rad/s, FL FR RL RR. A NaN or infinite value stops the robot. */
void motors_set_target(const float speed[WHEEL_COUNT]);
/** Zero the outputs and targets and reset the PID integrators. */
void motors_stop(void);
#endif
