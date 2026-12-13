import numpy as np
import pytest
from stewart.encoders import Calibration, LegEncoders, COUNTS, EncoderFault
from stewart.geometry import Geometry, STEPS_PER_MM
from stewart.pico_sim import PicoSim
from stewart.protocol import Frame

HOME = Geometry().legs(np.zeros(6))


def calibrated_sim(seed=0):
    """A simulated Pico and the calibration that matches it exactly (what Calibrate would find)."""
    pico = PicoSim(seed=seed, clock=lambda: 0.0)
    cal = Calibration(sign=pico.direction, mm_per_rev=[400 / STEPS_PER_MM] * 6,
                      home_raw=[p % COUNTS for p in pico.phase])
    return pico, cal


def move(pico, leg, mm):
    pico.steps[leg] += mm * STEPS_PER_MM


def test_at_home_the_legs_are_home():
    pico, cal = calibrated_sim()
    enc = LegEncoders(cal, HOME)
    enc.set_home(pico.counts(), pico.session)
    assert np.allclose(enc.legs(pico.counts()), HOME)


def test_a_leg_moved_out_measures_longer():
    pico, cal = calibrated_sim()
    enc = LegEncoders(cal, HOME)
    enc.set_home(pico.counts(), pico.session)
    move(pico, 3, 12.5)
    measured = enc.legs(pico.counts())
    assert abs(measured[3] - (HOME[3] + 12.5)) < 0.001          # within a count (0.001 mm)
    assert np.allclose(np.delete(measured, 3), np.delete(HOME, 3))


def test_snap_after_a_reboot():
    """After a reboot only the angle within a turn is known; the expected legs find the turn."""
    pico, cal = calibrated_sim()
    for leg, mm in enumerate([30, -20, 9.9, 0, 41.3, -7]):
        move(pico, leg, mm)
    truth = HOME + [30, -20, 9.9, 0, 41.3, -7]
    pico.reboot()
    enc = LegEncoders(cal, HOME)
    difference, ok = enc.snap(pico.counts(), pico.session, truth + 0.5)   # saved pose 0.5 mm off
    assert ok and enc.referenced(pico.session)
    assert np.allclose(difference, -0.5, atol=0.001)
    assert np.allclose(enc.legs(pico.counts()), truth, atol=0.001)


def test_snap_refuses_a_guess_too_far_off():
    pico, cal = calibrated_sim()
    pico.reboot()
    enc = LegEncoders(cal, HOME)
    difference, ok = enc.snap(pico.counts(), pico.session, HOME + 2.0)    # half a turn off
    assert not ok and not enc.referenced(pico.session)


def test_reference_belongs_to_one_boot():
    pico, cal = calibrated_sim()
    enc = LegEncoders(cal, HOME)
    enc.set_home(pico.counts(), pico.session)
    old = pico.session
    pico.reboot()
    assert enc.referenced(old) and not enc.referenced(pico.session)


def test_frames_in_leg_order():
    cal = Calibration([1] * 6, [4.17] * 6, [0] * 6, enc_index=[0, 5, 4, 3, 1, 2])
    frame = Frame([10, 11, 12, 13, 14, 15], 7, 0b000010)            # encoder 2 (index 1) is bad
    ordered = cal.in_leg_order(frame)
    assert ordered.counts == [10, 15, 14, 13, 11, 12]
    assert ordered.status == 0b010000                              # ...and it belongs to Leg5


def test_reads_the_old_apps_file(tmp_path):
    path = tmp_path / "encoder_cal.json"
    path.write_text('{"sign": [-1, -1, -1, -1, -1, -1], '
                    '"mm_per_rev": [4.16693, 4.17158, 4.15802, 4.15718, 4.15948, 4.17266], '
                    '"home_raw": [566, 130, 2532, 1991, 2277, 1662], "enc_index": [0, 5, 4, 3, 1, 2]}')
    cal = Calibration.load(path)
    assert cal.enc_index == [0, 5, 4, 3, 1, 2] and cal.mm_per_rev[1] == 4.17158
    cal.save(path)
    assert Calibration.load(path).home_raw.tolist() == [566, 130, 2532, 1991, 2277, 1662]

def referenced_encoders():
    encoders = LegEncoders(Calibration([1] * 6, [4.0] * 6, [0] * 6), HOME)
    encoders.set_home([0] * 6, session=7)
    return encoders


def test_a_reboot_is_a_fault():
    encoders = referenced_encoders()
    with pytest.raises(EncoderFault, match="rebooted"):
        encoders.check(Frame([0] * 6, session=8, status=0), now=0.0)


def test_a_short_encoder_glitch_is_not_a_fault():
    encoders = referenced_encoders()
    encoders.check(Frame([0] * 6, 7, status=0b100), now=0.0)
    encoders.check(Frame([0] * 6, 7, status=0b100), now=0.4)
    encoders.check(Frame([0] * 6, 7, status=0), now=0.5)
    encoders.check(Frame([0] * 6, 7, status=0b100), now=0.8)


def test_an_encoder_that_keeps_failing_is_a_fault():
    encoders = referenced_encoders()
    encoders.check(Frame([0] * 6, 7, status=0b100), now=0.0)
    with pytest.raises(EncoderFault, match="leg 3"):
        encoders.check(Frame([0] * 6, 7, status=0b100), now=0.6)