/**
 * @file robot_config.h
 * @brief Shared robot constants (owners: Omar and Malak).
 *
 * Wheel order everywhere: FL, FR, RL, RR. Speeds are rad/s at the wheel,
 * positive = robot drives forward.
 *
 * Motor: JGB37-520, 12 V, 110 RPM no-load, 90:1, 11 PPR encoder
 * (RAM Electronics product page).
 *
 * Every value marked TODO is unverified. Measure it before driving.
 * Each macro can be overridden with -D or by defining it before this header.
 */
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "stm32f4xx_hal.h"

enum { WHEEL_FL = 0, WHEEL_FR, WHEEL_RL, WHEEL_RR, WHEEL_COUNT };

/* ---- Control loop ------------------------------------------------------- */
#ifndef ROBOT_CONTROL_HZ
#define ROBOT_CONTROL_HZ 200.0f
#endif

/* ---- Encoders ----------------------------------------------------------- */
/* Counts per WHEEL revolution in x4 mode = 11 PPR * 4 * 90 = 3960.
 * TODO: verify. Turn a wheel 10 turns, divide the count by 10. If the real
 * ratio is lower than 90, the robot drives FASTER than commanded. */
#ifndef ROBOT_TICKS_PER_REV
#define ROBOT_TICKS_PER_REV 3960.0f
#endif

/* Low-pass on measured speed: 1.0 = no filter, smaller = smoother but slower. */
#ifndef ROBOT_SPEED_FILTER_ALPHA
#define ROBOT_SPEED_FILTER_ALPHA 0.35f
#endif

/* Power the encoders from the Black Pill 3V3 pin (rated 3.3-5 V), so A/B
 * stay at 3.3 V. Seller's colors: blue = VCC, black = GND, yellow = A,
 * green = B; red and white = motor. Check your motor before connecting. */

/* ---- Signs (order FL, FR, RL, RR) --------------------------------------- */
/* TODO: verify with the wheels off the ground (see NOTES.md). A wrong
 * encoder sign relative to the motor sign makes the PID run away. */
#ifndef ROBOT_MOTOR_SIGNS
#define ROBOT_MOTOR_SIGNS   { 1, -1, 1, -1 }
#endif
#ifndef ROBOT_ENCODER_SIGNS
#define ROBOT_ENCODER_SIGNS { 1, -1, 1, -1 }
#endif

/* ---- Limits and PID ----------------------------------------------------- */
/* 110 RPM no-load = 11.5 rad/s at 12 V; rated 85 RPM = 8.9 rad/s at 12 V.
 * The L298N drops some voltage, so expect less.
 * TODO: measure under load (full duty, robot on the ground). */
#ifndef ROBOT_MAX_WHEEL_RAD_S
#define ROBOT_MAX_WHEEL_RAD_S 8.0f
#endif

/* Maximum PWM duty, 0..1. Lower it for first tests. */
#ifndef ROBOT_MAX_DUTY
#define ROBOT_MAX_DUTY 1.0f
#endif

/* TODO: tune. Output is duty (-1..1), error is rad/s. */
#ifndef ROBOT_PID_KP
#define ROBOT_PID_KP 0.03f
#endif
#ifndef ROBOT_PID_KI
#define ROBOT_PID_KI 0.20f
#endif
#ifndef ROBOT_PID_KD
#define ROBOT_PID_KD 0.0f
#endif
#ifndef ROBOT_PID_KF
#define ROBOT_PID_KF (1.0f / 9.5f)   /* about no-load speed via L298 */
#endif

/* ---- Motor driver ------------------------------------------------------- */
/* Two L298N modules. Per motor: IN1, IN2 and PWM on ENA/ENB
 * (REMOVE the ENA/ENB jumpers). */

/* Direction pins (proposal). PB3 and PB10 are left free for I2C2 (IMU). */
#ifndef MOTOR_FL_IN1_PORT
#define MOTOR_FL_IN1_PORT GPIOA
#define MOTOR_FL_IN1_PIN  GPIO_PIN_4
#define MOTOR_FL_IN2_PORT GPIOA
#define MOTOR_FL_IN2_PIN  GPIO_PIN_5
#define MOTOR_FR_IN1_PORT GPIOA
#define MOTOR_FR_IN1_PIN  GPIO_PIN_6
#define MOTOR_FR_IN2_PORT GPIOA
#define MOTOR_FR_IN2_PIN  GPIO_PIN_7
#define MOTOR_RL_IN1_PORT GPIOB
#define MOTOR_RL_IN1_PIN  GPIO_PIN_0
#define MOTOR_RL_IN2_PORT GPIOB
#define MOTOR_RL_IN2_PIN  GPIO_PIN_1
#define MOTOR_RR_IN1_PORT GPIOB
#define MOTOR_RR_IN1_PIN  GPIO_PIN_12
#define MOTOR_RR_IN2_PORT GPIOB
#define MOTOR_RR_IN2_PIN  GPIO_PIN_13
#endif

/* ---- Timer handles (change here if the .ioc differs) -------------------- */
#ifndef ENC_FL_HTIM
#define ENC_FL_HTIM htim1   /* PA8, PA9 */
#define ENC_FR_HTIM htim2   /* PA0, PA1 */
#define ENC_RL_HTIM htim3   /* PB4, PB5 */
#define ENC_RR_HTIM htim4   /* PB6, PB7 */
#endif

#ifndef PWM_FL_HTIM
#define PWM_FL_HTIM    htim9    /* PA2 */
#define PWM_FL_CHANNEL TIM_CHANNEL_1
#define PWM_FR_HTIM    htim9    /* PA3 */
#define PWM_FR_CHANNEL TIM_CHANNEL_2
#define PWM_RL_HTIM    htim10   /* PB8 */
#define PWM_RL_CHANNEL TIM_CHANNEL_1
#define PWM_RR_HTIM    htim11   /* PB9 */
#define PWM_RR_CHANNEL TIM_CHANNEL_1
#endif

#endif /* ROBOT_CONFIG_H */
