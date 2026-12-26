/* PC test for the serial frames. Run from firmware/stm32:
 * gcc -std=c11 -Wall -Wextra -ICore/Inc tests/test_protocol.c Core/Src/protocol.c -o test_protocol && ./test_protocol
 *
 * The reference frames were made in Python (struct + binascii.crc_hqx), not
 * with this C code, so they also check that both sides agree byte for byte. */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "protocol.h"

static const uint8_t HELLO[] = {0xAA, 0x55, 0x01, 0x01, 0x01, 0xBC, 0xD8};
static const uint8_t ACK[]   = {0xAA, 0x55, 0x02, 0x01, 0x01, 0xEC, 0x81};
static const uint8_t STOP[]  = {0xAA, 0x55, 0x11, 0x00, 0x4D, 0x2D};
/* 1.5, -2.0, 0.0, 8.0 rad/s */
static const uint8_t VEL[] = {
    0xAA, 0x55, 0x10, 0x10, 0x00, 0x00, 0xC0, 0x3F, 0x00, 0x00, 0x00,
    0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x41, 0x94, 0x97};
/* t = 123456; ticks 1000, -1000, INT32_MAX, INT32_MIN; speeds as in VEL */
static const uint8_t FEEDBACK[] = {
    0xAA, 0x55, 0x20, 0x24, 0x40, 0xE2, 0x01, 0x00, 0xE8, 0x03, 0x00,
    0x00, 0x18, 0xFC, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x7F, 0x00, 0x00,
    0x00, 0x80, 0x00, 0x00, 0xC0, 0x3F, 0x00, 0x00, 0x00, 0xC0, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x41, 0x1B, 0x9D};
/* flags 5, crc_errors 0x1234 */
static const uint8_t STATUS[] = {0xAA, 0x55, 0x7F, 0x03, 0x05, 0x34, 0x12, 0x7D, 0xE2};

static protocol_parser_t parser;
static protocol_frame_t last;

/* Feed bytes one at a time, return how many valid frames came out. */
static int feed(const uint8_t *data, size_t len)
{
    int frames = 0;
    for (size_t i = 0; i < len; i++) {
        protocol_parser_push(&parser, data[i]);
        while (protocol_parser_next(&parser, &last)) frames++;
    }
    return frames;
}

static void test_crc(void)
{
    assert(protocol_crc16((const uint8_t *)"123456789", 9) == 0x29B1);
}

static void test_write(void)
{
    const int32_t ticks[4] = {1000, -1000, INT32_MAX, INT32_MIN};
    const float speed[4] = {1.5f, -2.0f, 0.0f, 8.0f};
    uint8_t out[PROTOCOL_MAX_FRAME];

    assert(protocol_write_hello_ack(out, 1) == sizeof ACK);
    assert(memcmp(out, ACK, sizeof ACK) == 0);
    assert(protocol_write_feedback(out, 123456, ticks, speed) == sizeof FEEDBACK);
    assert(memcmp(out, FEEDBACK, sizeof FEEDBACK) == 0);
    assert(protocol_write_status(out, 5, 0x1234) == sizeof STATUS);
    assert(memcmp(out, STATUS, sizeof STATUS) == 0);
}

static void test_read(void)
{
    uint8_t version = 0;
    float v[4];

    protocol_parser_init(&parser);
    assert(feed(HELLO, sizeof HELLO) == 1);
    assert(protocol_read_hello(&last, &version) && version == 1);
    assert(!protocol_read_wheel_vel(&last, v));      /* wrong type */
    assert(feed(VEL, sizeof VEL) == 1);
    assert(protocol_read_wheel_vel(&last, v));
    assert(v[0] == 1.5f && v[1] == -2.0f && v[2] == 0.0f && v[3] == 8.0f);
    assert(feed(STOP, sizeof STOP) == 1 && last.type == MSG_CMD_STOP && last.len == 0);
    assert(parser.crc_errors == 0);
}

/* Flip every single bit in turn: a damaged frame must never get through,
 * and the good frames after it must still arrive. */
static void test_bit_errors(void)
{
    for (size_t bit = 0; bit < 8 * sizeof VEL; bit++) {
        uint8_t bad[sizeof VEL];
        memcpy(bad, VEL, sizeof VEL);
        bad[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        protocol_parser_init(&parser);
        assert(feed(bad, sizeof bad) == 0);
        /* Damage after the 4 header bytes is caught by the CRC and counted.
         * A damaged header is skipped as noise. */
        assert(parser.crc_errors == (bit / 8 >= 4 ? 1 : 0));
        assert(feed(VEL, sizeof VEL) == 1);
    }
}

/* Lose each byte in turn: only that frame is lost. */
static void test_lost_byte(void)
{
    for (size_t lost = 0; lost < sizeof VEL; lost++) {
        protocol_parser_init(&parser);
        assert(feed(VEL, lost) == 0);
        assert(feed(VEL + lost + 1, sizeof VEL - lost - 1) == 0);
        assert(feed(VEL, sizeof VEL) == 1);
        assert(feed(STOP, sizeof STOP) == 1);
    }
}

static void test_garbage(void)
{
    const uint8_t tricky[] = {0xAA, 0xAA, 0x55, 0x55, 0xAA, 0x55, 0x99, 0xAA, 0x55, 0x10, 0xFF, 0xAA};
    protocol_parser_init(&parser);
    assert(feed(tricky, sizeof tricky) == 0);
    assert(feed(VEL, sizeof VEL) == 1);
    assert(parser.crc_errors == 0);                  /* never looked like a frame */

    /* Random noise between frames. Fixed seed, so a failure repeats. */
    srand(1);
    protocol_parser_init(&parser);
    int vel = 0;
    const int rounds = 20000;
    for (int k = 0; k < rounds; k++) {
        int n = rand() % 60;
        for (int i = 0; i < n; i++) {
            uint8_t b = (uint8_t)(rand() >> 7);
            feed(&b, 1);
        }
        vel += feed(VEL, sizeof VEL);
        assert(parser.count <= sizeof parser.buf);
    }
    printf("noise: %d of %d frames received, %u crc errors\n", vel, rounds, parser.crc_errors);
    assert(vel >= rounds - 5);
}

int main(void)
{
    test_crc();
    test_write();
    test_read();
    test_bit_errors();
    test_lost_byte();
    test_garbage();
    puts("ALL TESTS PASSED");
    return 0;
}
