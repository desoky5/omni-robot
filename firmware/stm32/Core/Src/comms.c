/** @file comms.c */
#include <math.h>
#include "comms.h"
#include "protocol.h"
#include "uart_link.h"
#include "wheel_control.h"

_Static_assert((int)WHEEL_COUNT == PROTOCOL_WHEELS, "both use FL, FR, RL, RR");

static protocol_parser_t parser;
static bool link_open;                 /* HELLO accepted, we may send */
static bool stopped;                   /* ignore speed commands until HELLO */
static bool timed_out;
static uint32_t last_frame_ms, last_cmd_ms, last_feedback_ms, last_status_ms;

static void on_hello(uint8_t version, uint32_t now)
{
    uint8_t out[PROTOCOL_MAX_FRAME];

    motors_stop();
    link_open = (version == PROTOCOL_VERSION);
    stopped = !link_open;
    timed_out = false;
    last_cmd_ms = last_feedback_ms = last_status_ms = now;
    /* Always answer, so the Pi can see which version we speak. */
    uart_link_write(out, protocol_write_hello_ack(out, PROTOCOL_VERSION));
}

static void on_wheel_vel(const float speed[WHEEL_COUNT], uint32_t now)
{
    if (!link_open || stopped) return;
    for (int i = 0; i < WHEEL_COUNT; i++) {
        /* Not a usable command: stop, and do not reset the timeout. */
        if (!isfinite(speed[i])) { motors_stop(); return; }
    }
    motors_set_target(speed);
    last_cmd_ms = now;
    timed_out = false;
}

static void handle(const protocol_frame_t *f, uint32_t now)
{
    uint8_t version;
    float speed[WHEEL_COUNT];

    last_frame_ms = now;
    if (protocol_read_hello(f, &version)) {
        on_hello(version, now);
    } else if (protocol_read_wheel_vel(f, speed)) {
        on_wheel_vel(speed, now);
    } else if (f->type == MSG_CMD_STOP) {
        motors_stop();
        stopped = true;
    }
}

static void receive(uint32_t now)
{
    uint8_t bytes[32];
    protocol_frame_t frame;
    size_t n;

    while ((n = uart_link_read(bytes, sizeof bytes)) > 0) {
        for (size_t i = 0; i < n; i++) {
            protocol_parser_push(&parser, bytes[i]);
            while (protocol_parser_next(&parser, &frame)) handle(&frame, now);
        }
    }
}

static void check_timeouts(uint32_t now)
{
    if (!link_open) return;
    if (!timed_out && now - last_cmd_ms >= COMMS_CMD_TIMEOUT_MS) {
        motors_stop();
        timed_out = true;
    }
    /* The Pi may be rebooting: our bytes would interrupt U-Boot. */
    if (now - last_frame_ms >= COMMS_LINK_TIMEOUT_MS) {
        motors_stop();
        link_open = false;
    }
}

static void send(uint32_t now)
{
    uint8_t out[PROTOCOL_MAX_FRAME];

    if (!link_open) return;
    if (now - last_feedback_ms >= COMMS_FEEDBACK_MS) {
        int32_t ticks[WHEEL_COUNT];
        float speed[WHEEL_COUNT];
        last_feedback_ms = now;
        encoders_get_ticks(ticks);
        encoders_get_speed(speed);
        uart_link_write(out, protocol_write_feedback(out, now, ticks, speed));
    }
    if (now - last_status_ms >= COMMS_STATUS_MS) {
        uint8_t flags = (uint8_t)((stopped ? COMMS_FLAG_STOPPED : 0u) |
                                  (timed_out ? COMMS_FLAG_TIMEOUT : 0u));
        last_status_ms = now;
        uart_link_write(out, protocol_write_status(out, flags, parser.crc_errors));
    }
}

bool comms_init(void)
{
    protocol_parser_init(&parser);
    link_open = false;
    stopped = true;
    timed_out = false;
    return uart_link_init();
}

void comms_poll(void)
{
    uint32_t now = HAL_GetTick();
    receive(now);
    check_timeouts(now);
    send(now);
    uart_link_poll();
}
