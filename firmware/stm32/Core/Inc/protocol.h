/**
 * @file protocol.h
 * @brief Pi <-> STM32 serial frames, protocol v1 (owner: Omar).
 *
 * Frame: AA 55 | TYPE | LEN | PAYLOAD | CRC16 (low byte first)
 * CRC16-CCITT-FALSE over TYPE + LEN + PAYLOAD. All values little endian.
 *
 * No HAL dependency, so it also builds and runs on a PC. Spec: root README,
 * section 4. Any change here must be made on the Python side too.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROTOCOL_VERSION     1u
#define PROTOCOL_WHEELS      4        /* FL, FR, RL, RR */
#define PROTOCOL_MAX_PAYLOAD 36u      /* FEEDBACK is the longest */
#define PROTOCOL_OVERHEAD    6u       /* AA 55 TYPE LEN + 2 CRC bytes */
#define PROTOCOL_MAX_FRAME   (PROTOCOL_MAX_PAYLOAD + PROTOCOL_OVERHEAD)

typedef enum {
    MSG_HELLO         = 0x01,  /* Pi -> STM: u8 version */
    MSG_HELLO_ACK     = 0x02,  /* STM -> Pi: u8 version */
    MSG_CMD_WHEEL_VEL = 0x10,  /* Pi -> STM: 4x f32 rad/s */
    MSG_CMD_STOP      = 0x11,  /* Pi -> STM: empty */
    MSG_FEEDBACK      = 0x20,  /* STM -> Pi: u32 t_ms, 4x i32 ticks, 4x f32 rad/s */
    MSG_STATUS        = 0x7F   /* STM -> Pi: u8 flags, u16 crc_errors */
} msg_type_t;

typedef struct {
    uint8_t type;
    uint8_t len;
    uint8_t payload[PROTOCOL_MAX_PAYLOAD];
} protocol_frame_t;

/** Receive state. Use one per serial port, from one context only. */
typedef struct {
    uint8_t  buf[PROTOCOL_MAX_FRAME];
    size_t   count;
    uint16_t crc_errors;       /* wraps around */
} protocol_parser_t;

uint16_t protocol_crc16(const uint8_t *data, size_t len);

/* ---- Receive ------------------------------------------------------------ */
void protocol_parser_init(protocol_parser_t *p);
/** Add one received byte. Call protocol_parser_next() until false after each. */
void protocol_parser_push(protocol_parser_t *p, uint8_t byte);
/** Get the next valid frame. Bad frames are dropped and counted. */
bool protocol_parser_next(protocol_parser_t *p, protocol_frame_t *out);

/** False if the frame is not HELLO. */
bool protocol_read_hello(const protocol_frame_t *f, uint8_t *version);
/** False if the frame is not CMD_WHEEL_VEL. Does not check for NaN. */
bool protocol_read_wheel_vel(const protocol_frame_t *f, float speed[PROTOCOL_WHEELS]);

/* ---- Send: write a frame to out, return its size in bytes ---------------- */
size_t protocol_write_hello_ack(uint8_t out[PROTOCOL_MAX_FRAME], uint8_t version);
size_t protocol_write_feedback(uint8_t out[PROTOCOL_MAX_FRAME], uint32_t t_ms,
                               const int32_t ticks[PROTOCOL_WHEELS],
                               const float speed[PROTOCOL_WHEELS]);
size_t protocol_write_status(uint8_t out[PROTOCOL_MAX_FRAME], uint8_t flags,
                             uint16_t crc_errors);
#endif
