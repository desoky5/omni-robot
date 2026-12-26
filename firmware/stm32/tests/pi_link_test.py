#!/usr/bin/env python3
"""Talk to the STM32 from the Pi (or a PC): HELLO, speed commands, feedback.

Needs pyserial. Keep the motor battery off, or the wheels off the ground.

    python3 pi_link_test.py /dev/serial0                    # zero speed
    python3 pi_link_test.py /dev/serial0 --speed 2 2 2 2    # FL FR RL RR, rad/s
    python3 pi_link_test.py /dev/serial0 --check            # test the safety rules
"""
import argparse
import binascii
import struct
import sys
import time

import serial

VERSION = 1
HELLO, HELLO_ACK, CMD_WHEEL_VEL, CMD_STOP = 0x01, 0x02, 0x10, 0x11
FEEDBACK, STATUS = 0x20, 0x7F
LENGTHS = {HELLO: 1, HELLO_ACK: 1, CMD_WHEEL_VEL: 16, CMD_STOP: 0, FEEDBACK: 36, STATUS: 3}
FLAG_STOPPED, FLAG_TIMEOUT = 0x01, 0x02


def encode(msg_type, payload=b''):
    body = bytes([msg_type, len(payload)]) + payload
    return b'\xaa\x55' + body + struct.pack('<H', binascii.crc_hqx(body, 0xFFFF))


class Parser:
    """Same rules as protocol.c: after an error, drop one byte and look again."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data):
        self.buf += data
        frames = []
        while self.buf:
            b = self.buf
            if (b[0] != 0xAA or (len(b) > 1 and b[1] != 0x55)
                    or (len(b) > 2 and b[2] not in LENGTHS)
                    or (len(b) > 3 and b[3] != LENGTHS[b[2]])):
                del b[0]
                continue
            if len(b) < 4 or len(b) < b[3] + 6:
                break
            end = b[3] + 4
            if binascii.crc_hqx(bytes(b[2:end]), 0xFFFF) != struct.unpack_from('<H', b, end)[0]:
                self.crc_errors += 1
                del b[0]
                continue
            frames.append((b[2], bytes(b[4:end])))
            del b[:end + 2]
        return frames


class Link:
    def __init__(self, port):
        self.serial = serial.Serial(port, 115200, timeout=0)
        self.serial.reset_input_buffer()
        self.parser = Parser()
        self.clear()

    def clear(self):
        self.feedback, self.status, self.ack = [], [], None

    def hello(self, version=VERSION):
        self.serial.write(encode(HELLO, bytes([version])))

    def stop(self):
        self.serial.write(encode(CMD_STOP))

    def run(self, seconds, speed=None):
        """Receive for a while. Send speed at 50 Hz unless it is None."""
        end = time.monotonic() + seconds
        next_cmd = time.monotonic()
        while time.monotonic() < end:
            if speed is not None and time.monotonic() >= next_cmd:
                next_cmd += 0.02
                self.serial.write(encode(CMD_WHEEL_VEL, struct.pack('<4f', *speed)))
            for msg_type, payload in self.parser.feed(self.serial.read(512)):
                if msg_type == HELLO_ACK:
                    self.ack = payload[0]
                elif msg_type == FEEDBACK:
                    v = struct.unpack('<I4i4f', payload)
                    self.feedback.append((v[0], v[1:5], v[5:9]))
                elif msg_type == STATUS:
                    self.status.append(struct.unpack('<BH', payload))
            time.sleep(0.002)


def drive(link, speed):
    link.hello()
    link.run(0.3, (0, 0, 0, 0))
    if link.ack is None:
        sys.exit('No answer to HELLO. Check TX/RX, ground, and that the board is running.')
    if link.ack != VERSION:
        sys.exit(f'STM32 speaks protocol v{link.ack}, this script v{VERSION}.')
    print(f'Connected, protocol v{link.ack}. Ctrl+C to stop.')
    try:
        while True:
            link.clear()
            link.run(0.5, speed)
            if not link.feedback:
                print('no feedback')
                continue
            t, ticks, measured = link.feedback[-1]
            print(f't={t} ms  ticks={ticks}  rad/s=' + ' '.join(f'{v:6.2f}' for v in measured)
                  + (f'  flags={link.status[-1][0]} crc={link.status[-1][1]}' if link.status else ''))
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
        link.serial.flush()
        print('\nCMD_STOP sent.')


def check(link):
    """Checks the link at zero speed, so the motors never turn."""
    zero = (0, 0, 0, 0)
    results = []

    def expect(name, ok, detail=''):
        results.append(ok)
        print(('PASS  ' if ok else 'FAIL  ') + name + (f'  ({detail})' if detail else ''))

    link.run(1.3)
    link.clear()
    link.run(0.5)
    expect('silent before HELLO', not (link.feedback or link.status))

    link.hello(VERSION + 1)
    link.run(0.3, zero)
    expect('wrong version: answers, no feedback', link.ack == VERSION and not link.feedback)

    link.clear()
    link.hello()
    link.run(3.0, zero)
    expect('HELLO answered', link.ack == VERSION)
    rate = len(link.feedback) / 3.0
    expect('feedback near 100 Hz', 90 <= rate <= 110, f'{rate:.0f} Hz')
    expect('status about once a second', 2 <= len(link.status) <= 3)
    expect('no flags while commands arrive', all(s[0] == 0 for s in link.status))

    link.clear()
    link.stop()
    link.run(1.5, zero)
    expect('CMD_STOP sets the stopped flag', bool(link.status) and bool(link.status[-1][0] & FLAG_STOPPED))

    link.hello()
    link.run(0.3, zero)
    link.clear()
    link.run(1.3)
    link.clear()
    link.run(0.5)
    expect('silent after 1 s without frames', not (link.feedback or link.status))
    expect('no damaged frames received', link.parser.crc_errors == 0)
    print('ALL PASSED' if all(results) else 'SOME CHECKS FAILED')
    return all(results)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('port')
    p.add_argument('--speed', type=float, nargs=4, default=(0, 0, 0, 0), metavar=('FL', 'FR', 'RL', 'RR'))
    p.add_argument('--check', action='store_true', help='check the link rules at zero speed')
    a = p.parse_args()
    link = Link(a.port)
    if a.check:
        sys.exit(0 if check(link) else 1)
    drive(link, a.speed)


if __name__ == '__main__':
    main()
