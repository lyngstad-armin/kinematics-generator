import numpy as np
from stewart.geometry import Geometry
from stewart.trajectory import Circle, MoveTo, SETTLE, move_duration, smooth, smooth_area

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

START = np.array([2.0, -1.0, 25.0, 0.01, -0.02, 0.03])


def sampled(source, step=0.001):
    times = np.arange(0, source.duration + step / 2, step)
    return times, np.array([source(t) for t in times])


def test_smooth_area_is_the_area_under_smooth():
    fractions = np.linspace(0, 1, 10001)
    numeric = np.cumsum([smooth(f) for f in fractions]) * (fractions[1] - fractions[0])
    assert np.allclose([smooth_area(f) for f in fractions[::1000]], numeric[::1000], atol=1e-3)
    assert smooth_area(1.0) == 0.5


def test_a_circle_starts_where_the_platform_is_and_ends_on_the_circle():
    circle = Circle(START, radius=20.0, speed=15.0, accel=50.0, laps=2)
    assert np.allclose(circle(0.0), START)
    end = START + [20.0, 0, 0, 0, 0, 0]
    assert np.allclose(circle(circle.duration), end)
    assert np.allclose(circle(circle.duration + SETTLE), end)
    assert circle(circle.duration + SETTLE + 0.01) is None


def test_on_the_circle_only_x_and_y_move():
    circle = Circle(START, radius=20.0, speed=15.0, accel=50.0, laps=2)
    times, poses = sampled(circle)
    going_round = poses[times >= circle.approach.duration]
    assert np.allclose(np.hypot(going_round[:, 0] - START[0], going_round[:, 1] - START[1]), 20.0)
    assert np.allclose(poses[:, 2:], START[2:])


def test_a_circle_keeps_within_speed_and_acceleration():
    circle = Circle(START, radius=20.0, speed=15.0, accel=50.0, laps=2)
    times, poses = sampled(circle)
    velocity = np.diff(poses[:, :2], axis=0) / 0.001
    speed = np.linalg.norm(velocity, axis=1)
    accel = np.linalg.norm(np.diff(velocity, axis=0) / 0.001, axis=1)
    assert speed.max() <= 15.0 * 1.01
    assert accel.max() <= 50.0 * 1.25            # tangential and centripetal at once, briefly
    assert np.isclose(np.sum(speed[times[1:] > circle.approach.duration]) * 0.001, 2 * 2 * np.pi * 20.0, rtol=1e-3)


def test_a_small_circle_slows_down_to_go_round():
    circle = Circle(START, radius=2.0, speed=30.0, accel=50.0)
    assert circle.speed <= np.sqrt(50.0 * 2.0) + 1e-9