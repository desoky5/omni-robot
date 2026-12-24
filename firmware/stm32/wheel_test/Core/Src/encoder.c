/** @file encoder.c */
#include "encoder.h"

#ifndef ROBOT_NO_WEAK_HANDLES
__weak TIM_HandleTypeDef htim1;
__weak TIM_HandleTypeDef htim2;
__weak TIM_HandleTypeDef htim3;
__weak TIM_HandleTypeDef htim4;
#endif
extern TIM_HandleTypeDef ENC_FL_HTIM, ENC_FR_HTIM, ENC_RL_HTIM, ENC_RR_HTIM;

static TIM_HandleTypeDef *const tim[WHEEL_COUNT] = {
    &ENC_FL_HTIM, &ENC_FR_HTIM, &ENC_RL_HTIM, &ENC_RR_HTIM
};
static const int8_t sign[WHEEL_COUNT] = ROBOT_ENCODER_SIGNS;

static uint32_t last_count[WHEEL_COUNT];
static int32_t  total[WHEEL_COUNT];
static float    speed_rad_s[WHEEL_COUNT];
static bool     ready;

bool encoders_init(void)
{
    ready = false;
    for (int i = 0; i < WHEEL_COUNT; i++) {
        if (tim[i]->Instance == NULL) return false;
    }
    for (int i = 0; i < WHEEL_COUNT; i++) {
        if (HAL_TIM_Encoder_Start(tim[i], TIM_CHANNEL_ALL) != HAL_OK) return false;
        last_count[i] = __HAL_TIM_GET_COUNTER(tim[i]);
        total[i] = 0;
        speed_rad_s[i] = 0.0f;
    }
    ready = true;
    return true;
}

void encoders_update(float dt_s)
{
    const float rad_per_tick = 6.28318530718f / ROBOT_TICKS_PER_REV;
    int32_t delta[WHEEL_COUNT];
    float v[WHEEL_COUNT];

    if (!ready || !(dt_s > 0.0f)) return;

    for (int i = 0; i < WHEEL_COUNT; i++) {
        uint32_t now = __HAL_TIM_GET_COUNTER(tim[i]);
        uint32_t diff = now - last_count[i];
        last_count[i] = now;
        /* The auto-reload must be the full range: 0xFFFF or 0xFFFFFFFF (TIM2). */
        int32_t d = (__HAL_TIM_GET_AUTORELOAD(tim[i]) > 0xFFFFu)
                        ? (int32_t)diff
                        : (int32_t)(int16_t)(uint16_t)diff;
        delta[i] = d * sign[i];
        float raw = (float)delta[i] * rad_per_tick / dt_s;
        v[i] = speed_rad_s[i] + ROBOT_SPEED_FILTER_ALPHA * (raw - speed_rad_s[i]);
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < WHEEL_COUNT; i++) {
        total[i] = (int32_t)((uint32_t)total[i] + (uint32_t)delta[i]);
        speed_rad_s[i] = v[i];
    }
    __set_PRIMASK(primask);
}

void encoders_get_ticks(int32_t ticks[WHEEL_COUNT])
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < WHEEL_COUNT; i++) ticks[i] = total[i];
    __set_PRIMASK(primask);
}

void encoders_get_speed(float speed[WHEEL_COUNT])
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < WHEEL_COUNT; i++) speed[i] = speed_rad_s[i];
    __set_PRIMASK(primask);
}
