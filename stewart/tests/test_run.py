import numpy as np
import pytest
import csv
from stewart.encoders import COUNTS, Calibration
from stewart.geometry import Geometry, STEPS_PER_MM
from stewart.link import Link
from stewart.pico_sim import PicoSim
from stewart.run import CsvLog, Runner, StartError, from_user, load_pose, save_pose, main, read_poses, LimitError, check_move
from stewart.trajectory import MoveTo, SETTLE, Circle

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
    target = np.array([10.0, 0.0, 15.0, 0.0, 0.05, 0.0])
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

def test_the_log_has_a_row_per_tick(tmp_path):
    runner, pico, clock = platform()
    runner.start(np.zeros(6))
    log = CsvLog(tmp_path / "run.csv")
    runner.run(MoveTo(np.zeros(6), [0, 0, 5.0, 0, 0, 0], duration=1.0), log)
    log.close()
    with open(tmp_path / "run.csv") as f:
        rows = list(csv.reader(f))
    assert rows[0][:7] == ["t", "x", "y", "z", "rx", "ry", "rz"]
    assert len(rows[0]) == 7 + 4 * 6
    assert len(rows) - 1 == pytest.approx((1.0 + SETTLE) / runner.controller.dt, abs=2)
    last = [float(value) for value in rows[-1]]
    assert last[3] == pytest.approx(5.0)                                    # z
    assert np.allclose(last[7:13], GEOMETRY.actuators([0, 0, 5.0, 0, 0, 0]), atol=1e-4)   # target legs
    assert np.allclose(last[19:25], last[7:13], atol=0.03)                  # measured legs


def test_the_measured_pose_is_where_the_platform_is():
    runner, pico, clock = platform()
    runner.start(np.zeros(6))
    target = np.array([3.0, 2.0, 6.0, 0.01, -0.02, 0.03])
    runner.run(MoveTo(np.zeros(6), target, duration=1.0))
    assert np.allclose(runner.measured_pose(), target, atol=0.01)


def test_a_saved_pose_loads_again(tmp_path):
    pose = np.array([1.0, 2.0, 3.0, 0.1, 0.2, 0.3])
    save_pose(tmp_path / "pose.json", pose)
    assert np.allclose(load_pose(tmp_path / "pose.json"), pose)
    assert np.allclose(load_pose(tmp_path / "missing.json"), np.zeros(6))


def test_poses_are_typed_in_degrees():
    pose = from_user([1, 2, 3, 90, 0, -45])
    assert np.allclose(pose, [1, 2, 3, np.pi / 2, 0, -np.pi / 4])

def test_the_command_line_is_built_correctly(monkeypatch, capsys):
    monkeypatch.setattr("sys.argv", ["run.py", "--help"])
    with pytest.raises(SystemExit):
        main()
    assert "--start" in capsys.readouterr().out

def test_a_log_reads_back_as_poses(tmp_path):
    runner, pico, clock = platform()
    runner.start(np.zeros(6))
    log = CsvLog(tmp_path / "run.csv")
    target = [2.0, -1.0, 5.0, 0.01, 0.0, -0.02]
    runner.run(MoveTo(np.zeros(6), target, duration=1.0), log)
    log.close()
    times, poses = read_poses(tmp_path / "run.csv")
    assert len(times) == len(poses) and np.all(np.diff(times) > 0)
    assert np.allclose(poses[0], 0, atol=1e-3)
    assert np.allclose(poses[-1], target, atol=1e-5)

def test_a_pose_out_of_reach_is_refused_before_anything_moves():
    runner, pico, clock = platform()
    runner.start(np.zeros(6))
    with pytest.raises(LimitError, match="longest"):
        runner.tick(np.array([0, 0, 80.0, 0, 0, 0]))
    assert not np.any(runner.controller.rates)
    assert np.allclose(pico.steps, 0)


def test_a_move_that_would_leave_the_stroke_is_refused_before_it_starts():
    move = MoveTo(np.zeros(6), [0, 0, 80.0, 0, 0, 0], duration=5.0)
    with pytest.raises(LimitError, match="longest"):
        check_move(GEOMETRY, move)
    check_move(GEOMETRY, MoveTo(np.zeros(6), [0, 0, 30.0, 0, 0, 0], duration=5.0))


def test_tilting_at_home_is_out_of_reach():
    with pytest.raises(LimitError, match="shortest"):
        check_move(GEOMETRY, MoveTo(np.zeros(6), [0, 0, 0, 0.05, 0, 0], duration=2.0))

def test_a_circle_fits_at_working_height_but_not_at_home():
    check_move(GEOMETRY, Circle([0, 0, 25.0, 0, 0, 0], radius=20.0, speed=10.0, accel=50.0, laps=2))
    with pytest.raises(LimitError, match="shortest"):
        check_move(GEOMETRY, Circle(np.zeros(6), radius=20.0, speed=10.0, accel=50.0))


def test_run_goes_round_a_circle(tmp_path):
    runner, pico, clock = platform(np.array([0, 0, 25.0, 0, 0, 0]))
    runner.start(np.array([0, 0, 25.0, 0, 0, 0]))
    circle = Circle(runner.pose, radius=15.0, speed=10.0, accel=50.0)
    runner.run(circle)
    pico.advance()
    assert np.allclose(runner.measured_pose(), circle(circle.duration), atol=0.01)