from omni_base import protocol

# The same reference frames as firmware/stm32/tests/test_protocol.c
VEL = bytes.fromhex('AA5510100000C03F000000C000000000000000419497')
FEEDBACK = bytes.fromhex(
    'AA55202440E20100E803000018FCFFFFFFFFFF7F00000080'
    '0000C03F000000C000000000000000411B9D')


def test_frames_match_the_firmware():
    assert protocol.crc16(b'123456789') == 0x29B1
    assert protocol.hello() == bytes.fromhex('AA55010101BCD8')
    assert protocol.stop() == bytes.fromhex('AA5511004D2D')
    assert protocol.wheel_vel((1.5, -2.0, 0.0, 8.0)) == VEL


def test_read_feedback():
    (msg_type, payload), = protocol.Parser().feed(FEEDBACK)
    assert msg_type == protocol.FEEDBACK
    assert protocol.read_feedback(payload) == (
        123456, (1000, -1000, 2**31 - 1, -2**31), (1.5, -2.0, 0.0, 8.0))


def test_one_byte_at_a_time():
    parser = protocol.Parser()
    frames = [f for b in FEEDBACK + VEL for f in parser.feed(bytes([b]))]
    assert [f[0] for f in frames] == [protocol.FEEDBACK, protocol.CMD_WHEEL_VEL]


def test_damaged_frames_are_dropped():
    for bit in range(8 * len(VEL)):
        bad = bytearray(VEL)
        bad[bit // 8] ^= 1 << (bit % 8)
        parser = protocol.Parser()
        assert parser.feed(bytes(bad)) == []
        assert len(parser.feed(VEL)) == 1


def test_lost_byte_loses_one_frame():
    for i in range(len(VEL)):
        assert len(protocol.Parser().feed(VEL[:i] + VEL[i + 1:] + VEL)) == 1
