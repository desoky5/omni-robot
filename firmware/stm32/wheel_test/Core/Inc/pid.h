/** @file pid.h  @brief PID with feedforward for one wheel. No HAL dependency. */
#ifndef PID_H
#define PID_H
#include <stdbool.h>

typedef struct {
    float kp, ki, kd, kf;
    float out_limit;     /* output is clamped to +/- this */
    float integral;      /* already scaled by ki */
    float prev_meas;
    bool  has_prev;
} pid_ctrl_t;

void  pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float kf, float out_limit);
void  pid_reset(pid_ctrl_t *p);
float pid_update(pid_ctrl_t *p, float target, float meas, float dt_s);
#endif
