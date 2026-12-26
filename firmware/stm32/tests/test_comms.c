/* PC test for the command rules and timeouts, with fake motors and UART.
 * Run from firmware/stm32:
 * gcc -std=c11 -Wall -Wextra -Itests -ICore/Inc tests/test_comms.c Core/Src/comms.c Core/Src/protocol.c -lm -o test_comms && ./test_comms */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "comms.h"
#include "protocol.h"
#include "uart_link.h"
#include "wheel_control.h"

/* ---- Fakes --------------------------------------------------------------- */
static uint32_t ms;
uint32_t HAL_GetTick(void) { return ms; }

static float target[4];
void motors_set_target(const float s[4]) { memcpy(target, s, sizeof target); }
void motors_stop(void) { memset(target, 0, sizeof target); }
void encoders_get_ticks(int32_t t[4]) { for (int i = 0; i < 4; i++) t[i] = i + 1; }
void encoders_get_speed(float s[4]) { for (int i = 0; i < 4; i++) s[i] = (float)i; }

static uint8_t in[256];
static size_t in_len;
static int acks, feedbacks, statuses;
static uint8_t ack_version, flags;
static uint16_t crc_errors;
static protocol_parser_t pi;

bool uart_link_init(void) { return true; }
void uart_link_poll(void) {}
size_t uart_link_read(uint8_t *out, size_t max)
{
    size_t n = in_len < max ? in_len : max;
    memcpy(out, in, n);
    in_len -= n;
    memmove(in, in + n, in_len);
    return n;
}
bool uart_link_write(const uint8_t *d, size_t len)
{
    protocol_frame_t f;
    for (size_t i = 0; i < len; i++) {
        protocol_parser_push(&pi, d[i]);
        while (protocol_parser_next(&pi, &f)) {
            if (f.type == MSG_HELLO_ACK) { acks++; ack_version = f.payload[0]; }
            if (f.type == MSG_FEEDBACK) feedbacks++;
            if (f.type == MSG_STATUS) {
                statuses++;
                flags = f.payload[0];
                crc_errors = (uint16_t)(f.payload[1] | f.payload[2] << 8);
            }
        }
    }
    return true;
}

/* ---- The Pi's side ------------------------------------------------------- */
static void put(uint8_t type, const void *payload, uint8_t len, bool damage)
{
    uint8_t *b = in + in_len;
    b[0] = 0xAA; b[1] = 0x55; b[2] = type; b[3] = len;
    if (len) memcpy(b + 4, payload, len);
    uint16_t crc = protocol_crc16(b + 2, len + 2u);
    b[4 + len] = (uint8_t)crc;
    b[5 + len] = (uint8_t)(crc >> 8);
    if (damage) b[4] ^= 1;
    in_len += len + 6u;
}
static void hello(uint8_t v) { put(MSG_HELLO, &v, 1, false); }
static void stop(void) { put(MSG_CMD_STOP, NULL, 0, false); }
static void vel(float v) { float s[4] = {v, v, v, v}; put(MSG_CMD_WHEEL_VEL, s, 16, false); }

static void run(uint32_t t) { for (uint32_t end = ms + t; ms != end;) { ms++; comms_poll(); } }
static void reset(void)
{
    in_len = 0; acks = feedbacks = statuses = 0; flags = 0;
    protocol_parser_init(&pi);
    motors_set_target((float[4]){0});
    assert(comms_init());
}
static bool moving(void) { return target[0] != 0.0f; }

int main(void)
{
    ms = 0xFFFFFF00u;                          /* the clock wraps during the test */

    /* Silent and still until HELLO */
    reset();
    vel(5); run(1500);
    assert(!moving() && acks + feedbacks + statuses == 0);

    /* Normal driving: 50 Hz commands for 2 s */
    hello(1); run(1);
    assert(acks == 1 && ack_version == PROTOCOL_VERSION && !moving());
    for (int i = 0; i < 100; i++) { vel(5); run(20); assert(moving()); }
    assert(feedbacks >= 199 && feedbacks <= 201 && statuses == 2 && flags == 0);

    /* Commands stop: still driving at 199 ms, stopped at 200 ms */
    vel(5); run(1);
    run(199); assert(moving());
    run(1);   assert(!moving());
    vel(3); run(1); assert(moving());          /* short gap: drives again */

    /* Damaged and NaN commands never keep the robot moving */
    float s[4] = {5, 5, 5, 5};
    for (int i = 0; i < 15; i++) { put(MSG_CMD_WHEEL_VEL, s, 16, true); run(20); }
    assert(!moving());
    vel(5); run(1); assert(moving());
    vel(NAN); run(1); assert(!moving());

    /* CMD_STOP holds until a new HELLO */
    vel(5); run(1); assert(moving());
    stop(); run(1); assert(!moving());
    for (int i = 0; i < 60; i++) { vel(5); run(20); assert(!moving()); }
    assert((flags & COMMS_FLAG_STOPPED) && crc_errors == 15);
    hello(1); vel(5); run(1); assert(moving());

    /* Link lost for 1 s: silent, and needs HELLO to drive again */
    run(1100); assert(!moving());
    feedbacks = statuses = 0;
    vel(5); run(500);
    assert(!moving() && feedbacks + statuses == 0);

    /* Wrong version: answer with ours, but do not drive or send feedback */
    acks = 0;
    hello(2); vel(5); run(100);
    assert(acks == 1 && ack_version == PROTOCOL_VERSION && !moving() && feedbacks == 0);

    puts("ALL TESTS PASSED");
    return 0;
}
