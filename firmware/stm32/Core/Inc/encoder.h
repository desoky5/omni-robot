/** @file encoder.h  @brief Quadrature encoders (owner: Malak). */
#ifndef ENCODER_H
#define ENCODER_H
#include <stdbool.h>
#include <stdint.h>
#include "robot_config.h"

/** Start the 4 timers in encoder mode. False if one is not configured. */
bool encoders_init(void);
/** Read counters and update totals and speeds. Call only from the control loop. */
void encoders_update(float dt_s);
/** Running totals, positive = forward. int32, wraps around. */
void encoders_get_ticks(int32_t ticks[WHEEL_COUNT]);
/** Filtered wheel speeds in rad/s. */
void encoders_get_speed(float speed[WHEEL_COUNT]);
#endif
