/** @file wheel_control.c */
#include <math.h>
#include <stdint.h>
#include "wheel_control.h"
#include "pid.h"

static float target[WHEEL_COUNT];
static pid_ctrl_t pid[WHEEL_COUNT];
static volatile uint32_t stop_count;   /* detects a stop during an update */
static uint32_t last_ms;
static bool ready;

bool wheel_control_init(void)
{
    ready = false;
    for (int i = 0; i < WHEEL_COUNT; i++) {
        pid_init(&pid[i], ROBOT_PID_KP, ROBOT_PID_KI, ROBOT_PID_KD,
                 ROBOT_PID_KF, ROBOT_MAX_DUTY);
    }
    if (!motor_init() || !encoders_init()) return false;
    ready = true;
    motors_stop();
    last_ms = HAL_GetTick();
    return true;
}

void motors_set_target(const float speed[WHEEL_COUNT])
{
    float t[WHEEL_COUNT];
    float peak = 0.0f;

    for (int i = 0; i < WHEEL_COUNT; i++) {
        t[i] = speed[i];
        if (!isfinite(t[i])) { motors_stop(); return; }
        if (fabsf(t[i]) > peak) peak = fabsf(t[i]);
    }
    /* Scale all four together so the direction of motion is kept. */
    if (peak > ROBOT_MAX_WHEEL_RAD_S) {
        for (int i = 0; i < WHEEL_COUNT; i++) t[i] *= ROBOT_MAX_WHEEL_RAD_S / peak;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < WHEEL_COUNT; i++) target[i] = t[i];
    __set_PRIMASK(primask);
}

void motors_stop(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < WHEEL_COUNT; i++) {
        target[i] = 0.0f;
        pid_reset(&pid[i]);
    }
    stop_count++;
    motor_stop_all();
    __set_PRIMASK(primask);
}

void wheel_control_update(float dt_s)
{
    float t[WHEEL_COUNT], meas[WHEEL_COUNT], duty[WHEEL_COUNT];
    pid_ctrl_t work[WHEEL_COUNT];

    if (!ready || !(dt_s > 0.0f)) return;

    encoders_update(dt_s);
    encoders_get_speed(meas);

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t seen = stop_count;
    for (int i = 0; i < WHEEL_COUNT; i++) { t[i] = target[i]; work[i] = pid[i]; }
    __set_PRIMASK(primask);

    for (int i = 0; i < WHEEL_COUNT; i++) {
        if (t[i] == 0.0f) {          /* no creeping or buzzing at standstill */
            pid_reset(&work[i]);
            duty[i] = 0.0f;
        } else {
            duty[i] = pid_update(&work[i], t[i], meas[i], dt_s);
        }
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (seen == stop_count) {        /* else a stop arrived: discard results */
        for (int i = 0; i < WHEEL_COUNT; i++) {
            pid[i] = work[i];
            motor_set_duty(i, duty[i]);
        }
    }
    __set_PRIMASK(primask);
}

void wheel_control_poll(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - last_ms;
    if (elapsed >= (uint32_t)(1000.0f / ROBOT_CONTROL_HZ)) {
        last_ms = now;
        wheel_control_update((float)elapsed * 0.001f);
    }
}
