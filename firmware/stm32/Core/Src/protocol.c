/** @file protocol.c */
#include <string.h>
#include "protocol.h"

#define SYNC0 0xAAu
#define SYNC1 0x55u
#define HEADER_LEN 4u      /* AA 55 TYPE LEN */

_Static_assert(sizeof(float) == 4, "the protocol sends 32-bit floats");

/* Payload size of each message, or -1 if the type is unknown. */
static int payload_len(uint8_t type)
{
    switch (type) {
    case MSG_HELLO:         return 1;
    case MSG_HELLO_ACK:     return 1;
    case MSG_CMD_WHEEL_VEL: return 16;
    case MSG_CMD_STOP:      return 0;
    case MSG_FEEDBACK:      return 36;
    case MSG_STATUS:        return 3;
    default:                return -1;
    }
}

/* ---- Little-endian helpers ---------------------------------------------- */
static void put_u16(uint8_t *b, uint16_t v)
{
    b[0] = (uint8_t)v;
    b[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *b, uint32_t v)
{
    for (int i = 0; i < 4; i++) b[i] = (uint8_t)(v >> (8 * i));
}

static void put_f32(uint8_t *b, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof bits);
    put_u32(b, bits);
}

static float get_f32(const uint8_t *b)
{
    uint32_t bits = 0;
    float v;
    for (int i = 0; i < 4; i++) bits |= (uint32_t)b[i] << (8 * i);
    memcpy(&v, &bits, sizeof v);
    return v;
}

/* CRC16-CCITT-FALSE: polynomial 0x1021, start 0xFFFF, no reflection. */
uint16_t protocol_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)(data[i] << 8);
        for (int bit = 0; bit < 8; bit++) {
            bool top = (crc & 0x8000u) != 0;
            crc = (uint16_t)(crc << 1);
            if (top) crc ^= 0x1021u;
        }
    }
    return crc;
}

/* ---- Receive ------------------------------------------------------------ */
void protocol_parser_init(protocol_parser_t *p)
{
    p->count = 0;
    p->crc_errors = 0;
}

static void drop(protocol_parser_t *p, size_t n)
{
    p->count -= n;
    memmove(p->buf, p->buf + n, p->count);
}

void protocol_parser_push(protocol_parser_t *p, uint8_t byte)
{
    /* Only full if the caller did not drain with protocol_parser_next(). */
    if (p->count == sizeof p->buf) drop(p, 1);
    p->buf[p->count++] = byte;
}

/* Could the buffered bytes be the start of a frame? */
static bool header_ok(const protocol_parser_t *p)
{
    if (p->buf[0] != SYNC0) return false;
    if (p->count > 1 && p->buf[1] != SYNC1) return false;
    if (p->count > 2 && payload_len(p->buf[2]) < 0) return false;
    if (p->count > 3 && payload_len(p->buf[2]) != (int)p->buf[3]) return false;
    return true;
}

bool protocol_parser_next(protocol_parser_t *p, protocol_frame_t *out)
{
    while (p->count > 0) {
        if (!header_ok(p)) { drop(p, 1); continue; }
        if (p->count < HEADER_LEN) return false;

        uint8_t len = p->buf[3];
        size_t total = len + PROTOCOL_OVERHEAD;
        if (p->count < total) return false;

        uint16_t crc = protocol_crc16(p->buf + 2, len + 2u);
        const uint8_t *rx = p->buf + HEADER_LEN + len;
        if (rx[0] != (uint8_t)crc || rx[1] != (uint8_t)(crc >> 8)) {
            /* Drop one byte, not the whole frame: if a byte was lost, the
             * next real frame may already have started inside this one. */
            p->crc_errors++;
            drop(p, 1);
            continue;
        }

        out->type = p->buf[2];
        out->len = len;
        memcpy(out->payload, p->buf + HEADER_LEN, len);
        drop(p, total);
        return true;
    }
    return false;
}

bool protocol_read_hello(const protocol_frame_t *f, uint8_t *version)
{
    if (f->type != MSG_HELLO) return false;
    *version = f->payload[0];
    return true;
}

bool protocol_read_wheel_vel(const protocol_frame_t *f, float speed[PROTOCOL_WHEELS])
{
    if (f->type != MSG_CMD_WHEEL_VEL) return false;
    for (int i = 0; i < PROTOCOL_WHEELS; i++) speed[i] = get_f32(f->payload + 4 * i);
    return true;
}

/* ---- Send --------------------------------------------------------------- */
/* The payload is already in place at out + HEADER_LEN. */
static size_t finish(uint8_t *out, msg_type_t type)
{
    size_t len = (size_t)payload_len((uint8_t)type);
    out[0] = SYNC0;
    out[1] = SYNC1;
    out[2] = (uint8_t)type;
    out[3] = (uint8_t)len;
    put_u16(out + HEADER_LEN + len, protocol_crc16(out + 2, len + 2u));
    return len + PROTOCOL_OVERHEAD;
}

size_t protocol_write_hello_ack(uint8_t out[PROTOCOL_MAX_FRAME], uint8_t version)
{
    out[HEADER_LEN] = version;
    return finish(out, MSG_HELLO_ACK);
}

size_t protocol_write_feedback(uint8_t out[PROTOCOL_MAX_FRAME], uint32_t t_ms,
                               const int32_t ticks[PROTOCOL_WHEELS],
                               const float speed[PROTOCOL_WHEELS])
{
    uint8_t *b = out + HEADER_LEN;
    put_u32(b, t_ms);
    for (int i = 0; i < PROTOCOL_WHEELS; i++) {
        put_u32(b + 4 + 4 * i, (uint32_t)ticks[i]);
        put_f32(b + 20 + 4 * i, speed[i]);
    }
    return finish(out, MSG_FEEDBACK);
}

size_t protocol_write_status(uint8_t out[PROTOCOL_MAX_FRAME], uint8_t flags,
                             uint16_t crc_errors)
{
    out[HEADER_LEN] = flags;
    put_u16(out + HEADER_LEN + 1, crc_errors);
    return finish(out, MSG_STATUS);
}
