"""
Pi to STM32 serial frames, protocol v1.

Must match firmware/stm32/Core/Src/protocol.c byte for byte. The full
definition is in section 4 of the root README.
"""
import binascii
import struct

VERSION = 1

HELLO = 0x01
HELLO_ACK = 0x02
CMD_WHEEL_VEL = 0x10
CMD_STOP = 0x11
FEEDBACK = 0x20
STATUS = 0x7F

PAYLOAD_LENGTH = {HELLO: 1, HELLO_ACK: 1, CMD_WHEEL_VEL: 16, CMD_STOP: 0, FEEDBACK: 36, STATUS: 3}


def crc16(data):
    """CRC16-CCITT-FALSE."""
    return binascii.crc_hqx(data, 0xFFFF)


def encode(msg_type, payload=b''):
    body = bytes([msg_type, len(payload)]) + payload
    return b'\xaa\x55' + body + struct.pack('<H', crc16(body))


def hello():
    return encode(HELLO, bytes([VERSION]))


def wheel_vel(speeds):
    """Speeds in rad/s: FL, FR, RL, RR."""
    return encode(CMD_WHEEL_VEL, struct.pack('<4f', *speeds))


def stop():
    return encode(CMD_STOP)


def read_feedback(payload):
    """Return time in ms, 4 tick counts and 4 speeds in rad/s."""
    v = struct.unpack('<I4i4f', payload)
    return v[0], v[1:5], v[5:9]


class Parser:
    """Finds frames in a stream of bytes."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0

    def _header_ok(self):
        b = self.buf
        return (b[0] == 0xAA
                and (len(b) < 2 or b[1] == 0x55)
                and (len(b) < 3 or b[2] in PAYLOAD_LENGTH)
                and (len(b) < 4 or b[3] == PAYLOAD_LENGTH[b[2]]))

    def feed(self, data):
        """Add received bytes, return the complete frames as (type, payload)."""
        frames = []
        b = self.buf
        b += data
        while b:
            if not self._header_ok():
                del b[0]
                continue
            if len(b) < 4 or len(b) < b[3] + 6:
                break
            end = b[3] + 4
            if crc16(bytes(b[2:end])) != int.from_bytes(b[end:end + 2], 'little'):
                # Drop one byte only: a real frame may start inside this one.
                self.crc_errors += 1
                del b[0]
                continue
            frames.append((b[2], bytes(b[4:end])))
            del b[:end + 2]
        return frames
