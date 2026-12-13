import numpy as np
import pytest
from stewart.encoders import COUNTS, Calibration
from stewart.geometry import Geometry, STEPS_PER_MM
from stewart.link import Link
from stewart.pico_sim import PicoSim
from stewart.run import Runner, StartError
from stewart.trajectory import MoveTo

GEOMETRY = Geometry()
HOME = GEOMETRY.actuators(np.zeros(6))
ENCODER_ORDER = [0, 5, 4, 3, 1, 2]       # the real platform's order


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self,seconds):
        self.t += seconds


class ShuffledPico(PicoSim):
    """A simulated Pico whose encoders are wired in a different order than the motors."""
    def counts(self):
        by_motor = super().counts()
        by_encoder = [0] * 6
        for leg, encoder in enumerate(ENCODER_ORDER):
            by_encoder[encoder] = by_motor[leg]
        return by_encoder


def platform(start_pose=np.zeros(6)):
    """A simulated platform standing at start_pose, and a calibration that matches it."""
    clock = Clock()
    pico = ShuffledPico(clock=clock)
    pico.steps = list((GEOMETRY.actuators(start_pose) - HOME) * STEPS_PER_MM)
    pico._boot()
    home_raw = [pico.phase[leg] % COUNTS for leg in range(6)]
    calibration = Calibration(sign=pico.direction, mm_per_rev=[400 / STEPS_PER_MM] * 6,
                              home_raw=home_raw, enc_index=ENCODER_ORDER)
    link = Link(pico, threaded=False, clock=clock)
    return Runner(link, GEOMETRY, calibration, sleep=clock.sleep), pico, clock


def legs_of(pico):
    return HOME + np.array(pico.steps) / STEPS_PER_MM


def test_start_finds_the_legs():
    pose = np.array([5.0, -3.0, 10.0, 0.02, -0.01, 0.03])
    runner, pico, clock = platform(pose)
    runner.start(pose + [0.5, 0, 0, 0, 0, 0])          # roughly where it was left is enough
    assert np.allclose(runner.controller.estimate, legs_of(pico), atol=0.01)
    assert np.allclose(runner.pose, pose, atol=0.01)


def test_start_refuses_a_platform_that_is_somewhere_else():
    runner, pico, clock = platform(np.array([0, 0, 2.3, 0, 0, 0]))     # about half a turn on every leg
    with pytest.raises(StartError, match="Difference per leg"):
        runner.start(np.zeros(6))


def test_ticks_move_the_platform_to_a_pose():
    runner, pico, clock = platform()
    runner.start(np.zeros(6))
    target = np.array([10.0, 0.0, 5.0, 0.0, 0.05, 0.0])
    for _ in range(160):
        runner.tick(target)
        clock.t += runner.controller.dt
    pico.advance()
    assert np.allclose(legs_of(pico), GEOMETRY.actuators(target), atol=0.02)


def test_a_slipping_leg_is_corrected_through_the_encoders():
    runner, pico, clock = platform()
    runner.start(np.zeros(6))
    pico.slip[4] = 0.05
    target = np.array([0.0, 0.0, 15.0, 0.0, 0.0, 0.0])
    for _ in range(240):
        runner.tick(target)
        clock.t += runner.controller.dt
    pico.advance()
    assert np.allclose(legs_of(pico), GEOMETRY.actuators(target), atol=0.03)

def test_run_moves_the_platform_and_ticks_at_the_rate():
    runner, pico, clock = platform()
    runner.start(np.zeros(6))
    target = np.array([10.0, -5.0, 8.0, 0.03, 0.0, -0.04])
    move = MoveTo(np.zeros(6), target, duration=2.0)
    asked_at = []

    def source(t):
        asked_at.append(clock.t)
        return move(t)

    runner.run(source)
    pico.advance()
    assert np.allclose(legs_of(pico), GEOMETRY.actuators(target), atol=0.02)
    assert np.allclose(np.diff(asked_at), runner.controller.dt)
    assert not np.any(runner.controller.rates)