/** @file motor.c  @brief L298N motor output. Only this file knows the driver. */
#include <math.h>
#include "motor.h"

#if !defined(HAL_TIM_MODULE_ENABLED)
#error "Enable the HAL TIM module (configure a timer in the .ioc)"
#endif

/* Weak placeholders: CubeMX's real handles override these at link time. */
#ifndef ROBOT_NO_WEAK_HANDLES
__weak TIM_HandleTypeDef htim9;
__weak TIM_HandleTypeDef htim10;
__weak TIM_HandleTypeDef htim11;
#endif
extern TIM_HandleTypeDef PWM_FL_HTIM, PWM_FR_HTIM, PWM_RL_HTIM, PWM_RR_HTIM;

typedef struct {
    TIM_HandleTypeDef *tim;
    uint32_t channel;
    GPIO_TypeDef *in1_port; uint16_t in1_pin;
    GPIO_TypeDef *in2_port; uint16_t in2_pin;
} motor_hw_t;

#define MOTOR_HW(W) { &PWM_##W##_HTIM, PWM_##W##_CHANNEL,       \
    MOTOR_##W##_IN1_PORT, MOTOR_##W##_IN1_PIN,                  \
    MOTOR_##W##_IN2_PORT, MOTOR_##W##_IN2_PIN }

static const motor_hw_t hw[WHEEL_COUNT] = {
    MOTOR_HW(FL), MOTOR_HW(FR), MOTOR_HW(RL), MOTOR_HW(RR)
};
static const int8_t sign[WHEEL_COUNT] = ROBOT_MOTOR_SIGNS;
static volatile bool ready;

static void pin_output(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_InitTypeDef g = {0};
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    g.Pin = pin;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &g);
}

static void write(const motor_hw_t *m, float duty)
{
    float mag = fabsf(duty);
    HAL_GPIO_WritePin(m->in1_port, m->in1_pin, duty > 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(m->in2_port, m->in2_pin, duty < 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET);
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(m->tim) + 1u;
    __HAL_TIM_SET_COMPARE(m->tim, m->channel, (uint32_t)(mag * (float)period));
}

bool motor_init(void)
{
    ready = false;
    for (int i = 0; i < WHEEL_COUNT; i++) {
        if (hw[i].tim->Instance == NULL) return false;
    }
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    for (int i = 0; i < WHEEL_COUNT; i++) {
        pin_output(hw[i].in1_port, hw[i].in1_pin);
        pin_output(hw[i].in2_port, hw[i].in2_pin);
        __HAL_TIM_SET_COMPARE(hw[i].tim, hw[i].channel, 0u);
        if (HAL_TIM_PWM_Start(hw[i].tim, hw[i].channel) != HAL_OK) return false;
    }
    ready = true;
    return true;
}

void motor_set_duty(int wheel, float duty)
{
    if (!ready || wheel < 0 || wheel >= WHEEL_COUNT) return;
    if (!isfinite(duty)) duty = 0.0f;
    if (duty >  ROBOT_MAX_DUTY) duty =  ROBOT_MAX_DUTY;
    if (duty < -ROBOT_MAX_DUTY) duty = -ROBOT_MAX_DUTY;
    write(&hw[wheel], duty * (float)sign[wheel]);
}

void motor_stop_all(void)
{
    for (int i = 0; i < WHEEL_COUNT; i++) motor_set_duty(i, 0.0f);
}
