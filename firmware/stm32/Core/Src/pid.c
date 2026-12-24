/** @file pid.c */
#include "pid.h"

void pid_reset(pid_ctrl_t *p)
{
    p->integral = 0.0f;
    p->prev_meas = 0.0f;
    p->has_prev = false;
}

void pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float kf, float out_limit)
{
    p->kp = kp; p->ki = ki; p->kd = kd; p->kf = kf;
    p->out_limit = out_limit;
    pid_reset(p);
}

float pid_update(pid_ctrl_t *p, float target, float meas, float dt_s)
{
    float err = target - meas;
    /* Derivative on measurement: no kick when the target steps. */
    float d = p->has_prev ? -p->kd * (meas - p->prev_meas) / dt_s : 0.0f;
    p->prev_meas = meas;
    p->has_prev = true;

    float i_new = p->integral + p->ki * err * dt_s;
    float out = p->kf * target + p->kp * err + i_new + d;

    /* Anti-windup: do not integrate further into saturation. */
    if (out > p->out_limit) {
        out = p->out_limit;
        if (err < 0.0f) p->integral = i_new;
    } else if (out < -p->out_limit) {
        out = -p->out_limit;
        if (err > 0.0f) p->integral = i_new;
    } else {
        p->integral = i_new;
    }
    return out;
}
