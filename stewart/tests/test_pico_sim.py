import as5600
from stewart.pico_sim import PicoSim, COUNTS
from stewart.protocol import (packet, motor_packet, encode_frame, version_in,
                              FrameReader, ON, OFF, READ, PROTOCOL_VERSION)


class Clock:
    """A clock the test moves by hand."""
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def read_counts(pico):
    pico.write(packet(READ))
    return FrameReader().feed(pico.read(pico.in_waiting))[0].counts


def started(seed=0):
    clock = Clock()
    pico = PicoSim(seed=seed, clock=clock)
    pico.write(packet(ON))
    pico.read(pico.in_waiting)
    return pico, clock


def test_frames_match_the_firmware():
    counts = [5, -6, 7, 0, 99999, -1]
    assert encode_frame(counts, 1234, 3) == bytes(as5600.encode_frame(counts, 1234, 3))


def test_on_reports_the_protocol_version():
    pico = PicoSim(clock=Clock())
    pico.write(packet(ON))
    assert version_in(pico.read(pico.in_waiting)) == PROTOCOL_VERSION


def test_a_motor_turns_at_the_rate_it_is_sent():
    pico, clock = started()
    before = read_counts(pico)
    pico.write(motor_packet([1000, 0, 0, 0, 0, 0]))
    clock.t += 0.1                                         # 100 steps = 1024 counts
    after = read_counts(pico)
    assert abs(after[0] - before[0]) == 1024 and after[1:] == before[1:]


def test_nothing_moves_while_the_drivers_are_off():
    pico, clock = started()
    pico.write(packet(OFF))
    before = read_counts(pico)
    pico.write(motor_packet([1000] * 6))
    clock.t += 0.1
    assert read_counts(pico) == before


def test_motors_stop_when_packets_stop():
    pico, clock = started()
    before = read_counts(pico)
    pico.write(motor_packet([1000, 0, 0, 0, 0, 0]))
    clock.t += 1.0                                         # but only 0.25 s may count
    assert abs(read_counts(pico)[0] - before[0]) == 2560    # 250 steps x 10.24 counts


def test_a_stalled_leg_stays_put():
    pico, clock = started()
    pico.stall[2] = True
    before = read_counts(pico)
    pico.write(motor_packet([1000] * 6))
    clock.t += 0.1
    after = read_counts(pico)
    assert after[2] == before[2] and after[0] != before[0]


def test_reboot_forgets_whole_turns():
    pico, clock = started()
    pico.write(motor_packet([4000] * 6))
    clock.t += 0.2                                         # 800 steps = two turns
    pico.write(packet(READ))
    old = FrameReader().feed(pico.read(pico.in_waiting))[0]
    pico.reboot()
    pico.write(packet(READ))
    new = FrameReader().feed(pico.read(pico.in_waiting))[0]
    assert new.session != old.session
    assert all(0 <= c < COUNTS for c in new.counts)        # only the angle within one turn is left
    assert [c % COUNTS for c in new.counts] == [c % COUNTS for c in old.counts]