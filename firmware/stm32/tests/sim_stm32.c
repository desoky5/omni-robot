/* A pretend STM32 on Linux: the real comms.c, protocol.c, wheel_control.c and
 * PID, with simulated motors, on a virtual serial port. Run from firmware/stm32:
 * gcc -std=c11 -Wall -Wextra -Itests -ICore/Inc tests/sim_stm32.c Core/Src/{comms,protocol,wheel_control,motor,encoder,pid}.c -lm -o sim_stm32 && ./sim_stm32
 * It prints the port name. Then, in another terminal:
 * python3 tests/pi_link_test.py <port> --check
 * It does not test uart_link.c, the wiring, or real timing. */
#define _GNU_SOURCE
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include "comms.h"
#include "uart_link.h"
#include "wheel_control.h"

GPIO_TypeDef mock_gpioa, mock_gpiob;
static TIM_TypeDef t1 = {.ARR = 0xFFFF}, t2 = {.ARR = 0xFFFFFFFF}, t3 = {.ARR = 0xFFFF}, t4 = {.ARR = 0xFFFF};
static TIM_TypeDef t9 = {.ARR = 4199}, t10 = {.ARR = 4199}, t11 = {.ARR = 4199};
TIM_HandleTypeDef htim1 = {&t1}, htim2 = {&t2}, htim3 = {&t3}, htim4 = {&t4};
TIM_HandleTypeDef htim9 = {&t9}, htim10 = {&t10}, htim11 = {&t11};

uint32_t HAL_GetTick(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)(t.tv_sec * 1000 + t.tv_nsec / 1000000);
}

static int fd;
bool uart_link_init(void) { return true; }
void uart_link_poll(void) {}
size_t uart_link_read(uint8_t *out, size_t max)
{
    ssize_t n = read(fd, out, max);
    return n > 0 ? (size_t)n : 0;
}
bool uart_link_write(const uint8_t *d, size_t len) { return write(fd, d, len) == (ssize_t)len; }

/* 1 ms of motor physics: speed follows duty, encoder follows speed. */
static void simulate(void)
{
    static const uint16_t in1[4] = {GPIO_PIN_4, GPIO_PIN_6, GPIO_PIN_0, GPIO_PIN_12};
    static const uint16_t in2[4] = {GPIO_PIN_5, GPIO_PIN_7, GPIO_PIN_1, GPIO_PIN_13};
    static const int msign[4] = ROBOT_MOTOR_SIGNS, esign[4] = ROBOT_ENCODER_SIGNS;
    static float speed[4], part[4];
    TIM_TypeDef *enc[4] = {&t1, &t2, &t3, &t4};
    uint32_t ccr[4] = {t9.CCR[0], t9.CCR[1], t10.CCR[0], t11.CCR[0]};

    for (int i = 0; i < 4; i++) {
        uint16_t odr = i < 2 ? mock_gpioa.ODR : mock_gpiob.ODR;
        float duty = (float)ccr[i] / 4200.0f;
        duty = (odr & in1[i]) ? duty : (odr & in2[i]) ? -duty : 0.0f;
        speed[i] += (duty * (float)msign[i] * 9.5f - speed[i]) * 0.001f / 0.08f;
        part[i] += speed[i] * 0.001f * ROBOT_TICKS_PER_REV / 6.2831853f;
        int32_t whole = (int32_t)part[i];
        part[i] -= (float)whole;
        enc[i]->CNT = (enc[i]->CNT + (uint32_t)(whole * esign[i])) & enc[i]->ARR;
    }
}

int main(void)
{
    struct termios raw;
    fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0 || grantpt(fd) || unlockpt(fd)) { perror("pty"); return 1; }
    /* Keep the other end open, so the port survives between test runs. */
    int other = open(ptsname(fd), O_RDWR | O_NOCTTY);
    if (other < 0) { perror("pty"); return 1; }
    tcgetattr(other, &raw);
    cfmakeraw(&raw);
    tcsetattr(other, TCSANOW, &raw);
    printf("%s\n", ptsname(fd));
    fflush(stdout);

    if (!wheel_control_init() || !comms_init()) return 1;
    for (uint32_t last = HAL_GetTick();;) {
        while (last != HAL_GetTick()) { last++; simulate(); }
        comms_poll();
        wheel_control_poll();
        usleep(200);
    }
}
