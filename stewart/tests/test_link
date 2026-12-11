import time
import pytest
from stewart.link import Link, LinkError
from stewart.pico_sim import PicoSim
from stewart.protocol import ON_REPLY


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def test_connect_checks_the_protocol_version():
    link = Link(PicoSim(clock=Clock()), threaded=False)
    link.connect()                                   # no error: the simulated Pico speaks version 2
    assert link.port.enabled


class OldPico(PicoSim):
    """A Pico with the firmware from before protocol 2: ON is answered with 0x01 alone."""
    def _handle(self, command, words):
        super()._handle(command, words)
        if self.outbox[-2:] == bytes([ON_REPLY, 2]):
            del self.outbox[-1]


def test_old_firmware_is_refused_and_switched_off():
    link = Link(OldPico(clock=Clock()), threaded=False)
    with pytest.raises(LinkError, match="protocol 1"):
        link.connect()
    assert not link.port.enabled


def test_every_motor_packet_brings_a_frame():
    clock = Clock()
    link = Link(PicoSim(clock=clock), threaded=False)
    link.connect()
    start = link.read_frame().counts
    link.motor([1000, 0, 0, 0, 0, 0])
    clock.t += 0.1
    link.motor([0] * 6)                              # stops leg 1, and asks for the encoders
    link.poll()
    assert link.frames == 3
    assert abs(link.latest[0].counts[0] - start[0]) == 1024


def test_reader_thread_with_the_real_clock():
    link = Link(PicoSim())                           # threaded, real time
    try:
        link.connect()
        link.motor([2000, 0, 0, 0, 0, 0])
        time.sleep(0.05)
        frame = link.read_frame()
        assert link.frames >= 2 and frame.counts[1:] == link.read_frame().counts[1:]
    finally:
        link.close()
    assert not link.thread.is_alive() and not link.port.is_open


def test_firmware_error_text():
    link = Link(PicoSim(clock=Clock()), threaded=False)
    link.reader.feed(b"\x02\xffNameError: name 'x' isn't defined\n")
    assert link.firmware_error() == "NameError: name 'x' isn't defined"