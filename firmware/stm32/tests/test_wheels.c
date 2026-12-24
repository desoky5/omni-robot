/* PC test with a mock HAL and simple simulated motors.
 * gcc -std=c11 -Wall -Wextra -Itests -ICore/Inc tests/test_wheels.c Core/Src/{motor,encoder,pid,wheel_control}.c -lm -o test_wheels */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "wheel_control.h"

GPIO_TypeDef mock_gpioa, mock_gpiob;
static uint32_t ms;
uint32_t HAL_GetTick(void) { return ms; }

static TIM_TypeDef t1, t2, t3, t4, t9, t10, t11;
TIM_HandleTypeDef htim1 = {&t1}, htim2 = {&t2}, htim3 = {&t3}, htim4 = {&t4};
TIM_HandleTypeDef htim9 = {&t9}, htim10 = {&t10}, htim11 = {&t11};

static float wheel_speed[4], frac[4];
static const int msign[4] = ROBOT_MOTOR_SIGNS, esign[4] = ROBOT_ENCODER_SIGNS;

static float raw_duty(int i)
{
    static const uint16_t in1[4] = {GPIO_PIN_4, GPIO_PIN_6, GPIO_PIN_0, GPIO_PIN_12};
    static const uint16_t in2[4] = {GPIO_PIN_5, GPIO_PIN_7, GPIO_PIN_1, GPIO_PIN_13};
    uint16_t odr = (i < 2) ? mock_gpioa.ODR : mock_gpiob.ODR;
    uint32_t ccr[4] = {t9.CCR[0], t9.CCR[1], t10.CCR[0], t11.CCR[0]};
    float m = (float)ccr[i] / 4200.0f;
    return (odr & in1[i]) ? m : (odr & in2[i]) ? -m : 0.0f;
}

static void step(void)
{
    TIM_TypeDef *enc[4] = {&t1, &t2, &t3, &t4};
    for (int i = 0; i < 4; i++) {
        float want = raw_duty(i) * (float)msign[i] * 9.0f;    /* weaker than assumed */
        wheel_speed[i] += (want - wheel_speed[i]) * 0.005f / 0.08f;
        frac[i] += wheel_speed[i] * 0.005f * ROBOT_TICKS_PER_REV / 6.2831853f;
        int32_t whole = (int32_t)frac[i];
        frac[i] -= (float)whole;
        enc[i]->CNT = (enc[i]->CNT + (uint32_t)(whole * esign[i])) & enc[i]->ARR;
    }
    ms += 5;
    wheel_control_poll();
}

int main(void)
{
    t1.ARR = t3.ARR = t4.ARR = 0xFFFFu;
    t2.ARR = 0xFFFFFFFFu;
    t9.ARR = t10.ARR = t11.ARR = 4199u;
    assert(wheel_control_init());

    const float cmd[4] = {7.0f, -7.0f, 3.0f, -3.0f};
    motors_set_target(cmd);
    for (int k = 0; k < 2000; k++) step();   /* 10 s, counters wrap */

    float v[4]; int32_t ticks[4];
    encoders_get_speed(v);
    encoders_get_ticks(ticks);
    for (int i = 0; i < 4; i++) {
        printf("wheel %d target %5.1f true %6.2f measured %6.2f ticks %d\n",
               i, cmd[i], wheel_speed[i], v[i], (int)ticks[i]);
        assert(fabsf(wheel_speed[i] - cmd[i]) < 0.5f);
        float expect = cmd[i] * 10.0f * ROBOT_TICKS_PER_REV / 6.2831853f;
        assert(fabsf((float)ticks[i] - expect) < 0.03f * fabsf(expect));
    }

    motors_stop();
    for (int i = 0; i < 4; i++) assert(raw_duty(i) == 0.0f);
    step();
    for (int i = 0; i < 4; i++) assert(raw_duty(i) == 0.0f);

    const float bad[4] = {1.0f, NAN, 1.0f, 1.0f};
    motors_set_target(cmd);
    step();
    motors_set_target(bad);
    for (int i = 0; i < 4; i++) assert(raw_duty(i) == 0.0f);
    puts("ALL TESTS PASSED");
    return 0;
}
