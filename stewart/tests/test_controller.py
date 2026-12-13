import numpy as np
import pytest
from stewart.controller import Controller, Fault
from stewart.geometry import Geometry, STEPS_PER_MM
from stewart.link import Link
from stewart.pico_sim import PicoSim
from stewart.encoders import Calibration, LegEncoders


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def setup():
    clock = Clock()
    pico = PicoSim(clock=clock)
    link = Link(pico, threaded=False)
    link.connect()
    controller = Controller(link, Geometry(), clock=clock)
    controller.start(np.zeros(6))
    return controller, pico, clock


def pico_mm(pico):
    return np.array(pico.steps) / STEPS_PER_MM


def run(controller, pico, clock, target, seconds):
    for _ in range(round(seconds / controller.dt)):
        controller.drive_to(target)
        clock.t += controller.dt
    controller.update_estimate()
    pico.advance()


def test_the_legs_reach_the_target():
    controller, pico, clock = setup()
    target = np.array([1.0, 2.0, -1.0, 0.5, 0.0, 3.0])
    run(controller, pico, clock, target, 1.0)
    assert np.allclose(pico_mm(pico), target, atol=1 / STEPS_PER_MM)


def test_the_estimate_follows_the_motors():
    controller, pico, clock = setup()
    run(controller, pico, clock, [40.0, -40.0, 10.0, 0.0, 5.0, -5.0], 0.2)
    assert np.allclose(controller.estimate, pico_mm(pico))


def test_the_estimate_stops_when_the_firmware_does():
    controller, pico, clock = setup()
    controller.drive_to([50.0] * 6)
    clock.t += 1.0
    controller.update_estimate()
    pico.advance()
    assert np.allclose(controller.estimate, pico_mm(pico))

def encoders_for(pico, link):
    mm_per_rev = 400 / STEPS_PER_MM
    calibration = Calibration(sign=pico.direction, mm_per_rev=[mm_per_rev] * 6, home_raw=[0] * 6)
    encoders = LegEncoders(calibration, home_legs=np.zeros(6))
    frame = link.read_frame()
    encoders.set_home(frame.counts, frame.session)
    return encoders


def run_measured(controller, pico, clock, encoders, target, seconds):
    link = controller.link
    for _ in range(round(seconds / controller.dt)):
        controller.drive_to(target)
        link.poll()
        controller.measured(encoders.legs(link.latest[0].counts), taken_at=clock.t)
        clock.t += controller.dt
    controller.update_estimate()
    pico.advance()


def test_a_slipping_leg_gets_there_with_the_encoders():
    controller, pico, clock = setup()
    encoders = encoders_for(pico, controller.link)
    pico.slip[2] = 0.05
    target = np.array([10.0, 10.0, 10.0, -10.0, 0.0, 5.0])
    run_measured(controller, pico, clock, encoders, target, 2.0)
    assert np.allclose(pico_mm(pico), target, atol=0.03)


def test_a_slipping_leg_falls_short_without_them():
    controller, pico, clock = setup()
    pico.slip[2] = 0.05
    run(controller, pico, clock, [10.0] * 6, 2.0)
    assert pico_mm(pico)[2] < 9.6


def test_a_correct_measurement_changes_nothing():
    controller, pico, clock = setup()
    controller.drive_to([20.0] * 6)
    clock.t += 0.005
    before = controller.estimate_at(clock.t)
    error = controller.measured(before, taken_at=clock.t)
    assert np.allclose(error, 0)
    assert np.allclose(controller.estimate_at(clock.t), before)


def test_an_old_measurement_is_compared_with_the_old_estimate():
    controller, pico, clock = setup()
    for _ in range(4):
        controller.drive_to([20.0] * 6)
        clock.t += controller.dt
    controller.update_estimate()
    back_then = clock.t - 2.5 * controller.dt
    error = controller.measured(controller.estimate_at(back_then), taken_at=back_then)
    assert np.allclose(error, 0)

def test_a_stuck_leg_is_a_fault():
    controller, pico, clock = setup()
    encoders = encoders_for(pico, controller.link)
    pico.stall[2] = True
    with pytest.raises(Fault, match="Actuator 3"):
        run_measured(controller, pico, clock, encoders, [10.0] * 6, 2.0)


def test_one_bad_measurement_is_not_a_fault():
    controller, pico, clock = setup()
    controller.drive_to(np.zeros(6))
    controller.measured(np.full(6, 5.0), taken_at=clock.t)
    for _ in range(10):
        clock.t += controller.dt
        controller.drive_to(np.zeros(6))
        controller.measured(controller.estimate_at(clock.t), taken_at=clock.t)


def test_measurements_that_stop_are_a_fault():
    controller, pico, clock = setup()
    controller.drive_to(np.zeros(6))
    controller.measured(np.zeros(6), taken_at=clock.t)
    clock.t += 0.6
    with pytest.raises(Fault, match="No measurements"):
        controller.drive_to(np.zeros(6))

def record(controller, pico, clock, targets):
    positions, rates = [], []
    for target in targets:
        controller.drive_to(target)
        clock.t += controller.dt
        pico.advance()
        positions.append(pico_mm(pico))
        rates.append(controller.rates.copy())
    return np.array(positions), np.array(rates)


def test_a_far_target_is_reached_without_overshoot():
    controller, pico, clock = setup()
    positions, rates = record(controller, pico, clock, [[40.0, -40.0, 3.0, 0.2, 0.0, 100.0]] * 200)
    assert np.allclose(positions[-1], [40.0, -40.0, 3.0, 0.2, 0.0, 100.0], atol=0.01)
    assert np.all(positions.max(axis=0) <= [40.01, 0.0, 3.01, 0.21, 0.0, 100.01])
    assert np.all(positions.min(axis=0) >= [0.0, -40.01, 0.0, 0.0, 0.0, 0.0])


def test_the_speed_never_changes_faster_than_max_accel():
    controller, pico, clock = setup()
    _, rates = record(controller, pico, clock, [[40.0, -40.0, 3.0, 0.2, 0.0, 100.0]] * 200)
    jumps = np.abs(np.diff(np.vstack([np.zeros(6), rates]), axis=0))
    assert jumps.max() <= controller.max_accel * controller.dt + 1


def test_a_smooth_move_is_followed_without_lag():
    controller, pico, clock = setup()
    times = np.arange(160) * controller.dt
    stroke = 10.0 * (1 - np.cos(np.pi * times))          # 0 to 20 mm and back, starting at rest
    targets = np.outer(stroke, [1, -1, 0.5, 0, 1, 1])
    positions, _ = record(controller, pico, clock, targets)
    assert np.allclose(positions, targets, atol=0.02)

def test_targets_are_clamped_to_the_limits():
    controller, pico, clock = setup()
    controller.limits = (np.full(6, -2.0), np.full(6, 5.0))
    run(controller, pico, clock, [10.0, -10.0, 3.0, 0, 0, 0], 2.0)
    assert np.allclose(pico_mm(pico), [5.0, -2.0, 3.0, 0, 0, 0], atol=0.02)

def test_no_dithering_once_the_target_is_reached():
    controller, pico, clock = setup()
    target = [3.0, -2.0, 1.0, 0.5, 0.0, 7.0]
    record(controller, pico, clock, [target] * 160)          # get there and settle
    controller.estimate[2] += 0.003                          # what an encoder correction does: 0.3 of a step
    _, rates = record(controller, pico, clock, [target] * 80)
    assert not np.any(rates)