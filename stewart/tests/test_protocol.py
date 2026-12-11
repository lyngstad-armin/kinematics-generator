import as5600                                   # the firmware's own frame code
from stewart.protocol import (motor_packet, packet, decode_frame, decode_diag, version_in,
                              FrameReader, Frame, Diag, PACKET_LEN, MOTOR, ON, PROTOCOL_VERSION)


def firmware_decode(pkt):
    """The Pico's decoding of a MOTOR packet, as in firmware main.py: (on, direction, rate) per motor."""
    motors = []
    for motor in range(6):
        b0, b1, b2 = pkt[1 + 3 * motor: 4 + 3 * motor]
        payload = ((b0 & 0x7F) << 14) | ((b1 & 0x7F) << 7) | (b2 & 0x7F)
        motors.append(((payload >> 20) & 1, (payload >> 19) & 1, payload & 0x7FFFF))
    return motors


def test_packets_keep_the_framing_rule():
    for pkt in (packet(ON), motor_packet([500, -500, 0, 40000, -600000, 3])):
        assert len(pkt) == PACKET_LEN
        assert not pkt[0] & 0x80 and all(byte & 0x80 for byte in pkt[1:])


def test_motor_packet_as_the_firmware_reads_it():
    pkt = motor_packet([500, -500, 0, 40000, -600000, 3])
    assert pkt[0] == MOTOR
    assert firmware_decode(pkt) == [(1, 1, 500), (1, 0, 500), (0, 0, 0),
                                    (1, 1, 40000),          # beyond the old 14-bit limit
                                    (1, 0, 524287),         # clamped to the 19-bit field
                                    (0, 0, 0)]              # below 11 steps/s: off


def test_version_in_the_on_reply():
    assert version_in(bytes([0x01, PROTOCOL_VERSION])) == PROTOCOL_VERSION
    assert version_in(bytes([0x02, 0x01, 0x02])) == 2       # an OFF reply in front doesn't matter
    assert version_in(bytes([0x01])) == 1                   # old firmware: ON reply alone
    assert version_in(b"") is None                          # no reply at all


def test_encoder_frame_from_the_firmware():
    counts = [0, 4095, -12345, 500000, -1, 77]
    frame = bytes(as5600.encode_frame(counts, 0x5A5A5, 0b100101))
    assert decode_frame(frame) == Frame(counts, 0x5A5A5, 0b100101)


def test_damaged_frame_is_rejected():
    frame = bytearray(as5600.encode_frame([1, 2, 3, 4, 5, 6], 7, 0))
    frame[5] ^= 0x01                              # one bit flipped in transit
    assert decode_frame(bytes(frame)) is None


def test_diagnostics_frame_from_the_firmware():
    no_encoders = as5600.Encoders(None, 0, [None] * 6)
    diag = decode_diag(bytes(no_encoders.diag_frame()))
    assert isinstance(diag, Diag) and diag.errors == [0] * 6 and diag.found == 0


def test_reader_splits_and_skips():
    """Frames split across reads, mixed with reply bytes and noise, come out whole and in order."""
    a = bytes(as5600.encode_frame([1, 2, 3, 4, 5, 6], 9, 0))
    b = bytes(as5600.encode_frame([6, 5, 4, 3, 2, 1], 9, 1))
    stream = bytes([1]) + a + b"oops" + b
    reader = FrameReader()
    found = reader.feed(stream[:10]) + reader.feed(stream[10:40]) + reader.feed(stream[40:])
    assert [f.counts for f in found] == [[1, 2, 3, 4, 5, 6], [6, 5, 4, 3, 2, 1]]
    assert bytes(reader.other) == bytes([1]) + b"oops"