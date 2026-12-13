import numpy as np
from stewart.geometry import Geometry
from stewart.trajectory import MoveTo, SETTLE, move_duration, smooth

GEOMETRY = Geometry()


def test_smooth_starts_and_stops_gently():
    assert smooth(0.0) == 0.0 and smooth(1.0) == 1.0
    tiny = 1e-4
    assert smooth(tiny) / tiny < 1e-6            # no speed at the start...
    assert (1 - smooth(1 - tiny)) / tiny < 1e-6  # ...or at the end
    assert smooth(-1.0) == 0.0 and smooth(2.0) == 1.0


def test_a_move_goes_from_start_to_end_and_then_ends():
    start = np.zeros(6)
    end = np.array([10.0, 0, 5.0, 0, 0.05, 0])
    move = MoveTo(start, end, duration=2.0)
    assert np.allclose(move(0.0), start)
    assert np.allclose(move(2.0), end)
    assert np.allclose(move(2.0 + SETTLE), end)
    assert move(2.0 + SETTLE + 0.01) is None


def test_the_duration_keeps_the_legs_within_the_limits():
    start = np.zeros(6)
    end = np.array([20.0, -10.0, 15.0, 0.05, 0.0, 0.1])
    speed, accel = 20.0, 100.0
    duration = move_duration(GEOMETRY, start, end, speed, accel)
    move = MoveTo(start, end, duration)
    dt = duration / 2000
    legs = np.array([GEOMETRY.actuators(move(k * dt)) for k in range(2001)])
    leg_speed = np.diff(legs, axis=0) / dt
    leg_accel = np.diff(leg_speed, axis=0) / dt
    assert np.abs(leg_speed).max() <= speed * 1.05
    assert np.abs(leg_accel).max() <= accel * 1.05

def test_a_move_can_hold_its_end_for_longer():
    end = np.array([0, 0, 10.0, 0, 0, 0])
    move = MoveTo(np.zeros(6), end, duration=2.0, hold=5.0)
    assert np.allclose(move(6.9), end)
    assert move(7.01) is None