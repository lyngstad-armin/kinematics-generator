import argparse
import csv
import json
import os
import time
import numpy as np
from stewart.controller import Controller, Fault
from stewart.encoders import Calibration, EncoderFault, LegEncoders
from stewart.geometry import Geometry
from stewart.link import Link, LinkError, open_serial
from stewart.trajectory import MoveTo, move_duration, SETTLE, Circle

SAMPLE_DELAY = 0.002
HERE = os.path.dirname(os.path.abspath(__file__))
CALIBRATION_FILE = os.path.join(HERE, "encoder_cal.json")
POSE_FILE = os.path.join(HERE, "last_pose.json")
POSE_NAMES = ("x","y","z","rx","ry","rz")

class StartError(RuntimeError):
    pass

class LimitError(RuntimeError):
    pass

def check_pose(geometry, pose):
    excess = geometry.beyond_limits(geometry.actuators(pose))
    worst = int(np.argmax(np.abs(excess)))
    if excess[worst] != 0:
        side = "longest" if excess[worst] > 0 else "shortest"
        raise LimitError(f"Leg {worst + 1} should be {abs(excess[worst]):.1f} mm past its {side} length")

def check_move(geometry,move, samples=200):
    for t in np.linspace(0, move.duration, samples):
        check_pose(geometry, move(t))


class Runner:
    def __init__(self, link, geometry, calibration, controller = None, sleep= time.sleep):
        self.link = link
        self.geometry = geometry
        self.calibration = calibration
        self.controller = controller or Controller(link,geometry, limits=geometry.limits, clock=link.clock)
        self.encoders = LegEncoders(calibration, geometry.actuators(np.zeros(6)))
        self.pose = np.zeros(6)
        self.frames_used = 0
        self.sleep = sleep
        self.started = False
        self.target_legs = None
        self.measured_legs = None

    def start(self, pose):
        self.link.connect()
        frame = self.calibration.in_leg_order(self.link.read_frame())
        difference, ok = self.encoders.snap(frame.counts, frame.session, self.geometry.actuators(pose))
        if not ok:
            raise StartError("The encoders don't match where the platform was left."
                             "Difference per leg in mm: "
                             + ", ".join(f"{mm:+.2f}" for mm in difference))
        legs = self.encoders.legs(frame.counts)
        self.controller.start(legs)
        self.pose, _ = self.geometry.pose(legs, guess=pose)
        self.frames_used = self.link.frames
        self.target_legs = legs
        self.measured_legs = legs
        self.started = True

    def tick(self,pose):
        check_pose(self.geometry, pose)
        self.target_legs = self.geometry.actuators(pose)
        self.controller.drive_to(self.target_legs)
        self.pose = np.asarray(pose, dtype=float)
        if self.link.thread is None:
            self.link.poll()
        if self.link.frames == self.frames_used:
            return
        self.frames_used = self.link.frames
        frame, arrived = self.link.latest
        frame = self.calibration.in_leg_order(frame)
        self.encoders.check(frame, arrived)
        self.measured_legs = self.encoders.legs(frame.counts)
        self.controller.measured(self.measured_legs, taken_at= arrived - SAMPLE_DELAY)

    def measured_pose(self):
        pose, _ = self.geometry.pose(self.measured_legs, guess = self.pose)
        return pose

    def run(self,source, log = None):
        clock = self.link.clock
        began = clock()
        next_tick = began
        while True:
            pose = source(clock() - began)
            if pose is None:
                break
            self.tick(pose)
            if log is not None:
                log.write(clock()-began, self)
            next_tick += self.controller.dt
            delay = next_tick - clock()
            if delay > 0:
                self.sleep(delay)
            else:
                next_tick = clock()
        self.controller.stop()


class CsvLog:
    def __init__(self,path, n_actuators=6):
        self.file = open(path, "w", newline="")
        self.writer = csv.writer(self.file)
        columns = ["t"] + list(POSE_NAMES)
        for what in ("target", "estimate", "measured", "rate"):
            columns += [f"{what}{actuator +1}" for actuator in range(n_actuators)]
        self.writer.writerow(columns)

    def write(self, t, runner):
        controller = runner.controller
        row = [t, *runner.pose, *runner.target_legs, *controller.estimate,
               *runner.measured_legs, *controller.rates]
        self.writer.writerow([f"{value:.6g}" for value in row])

    def close(self):
        self.file.close()

def load_pose(path):
    if not os.path.exists(path):
        return np.zeros(6)
    with open(path) as f:
        return np.array(json.load(f), dtype=float)

def read_poses(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    times = np.array([float(row["t"]) for row in rows])
    poses = np.array([[float(row[name]) for name in POSE_NAMES] for row in rows])
    return times, poses

def save_pose(path, pose):
    with open(path, "w") as f:
        json.dump([float(value) for value in pose], f)

def from_user(values):
    pose = np.array(values, dtype=float)
    pose[3:] = np.radians(pose[3:])
    return pose

def to_user(pose):
    return (f"x {pose[0]:.2f} y {pose[1]:.2f} z {pose[2]:.2f} mm "
            f"rx {np.degrees(pose[3]):.2f} ry {np.degrees(pose[4]):.2f} rz {np.degrees(pose[5]):.2f} deg")

def main():
    parser = argparse.ArgumentParser(description="Run the Stewart Platform")
    parser.add_argument("port", help="serial port, e.g. COM6")
    parser.add_argument("--to", nargs=6, type=float, metavar=POSE_NAMES,
                        help="move to this pose: x y z in mm, rx ry rz in degrees")
    parser.add_argument("--speed", type=float, default=10.0, help="largest leg speed, mm/s")
    parser.add_argument("--accel", type=float, default=50.0, help="largest leg acceleration, mm/s2")
    parser.add_argument("--start", nargs = 6, type=float, metavar=POSE_NAMES, help="roughly where the platform is right now, if not where it was left")
    parser.add_argument("--log", help="write every tick to this CSV file")
    parser.add_argument("--hold", type=float, default = 0.0, help="then stay still for this many seconds, still logging")
    parser.add_argument("--circle", type=float, metavar="RADIUS", help="go round a circle of this radius (mm) about where the platform is;"
                        "--speed and --accel then apply along the circle")
    parser.add_argument("--laps", type=float, default=1.0, help="times round the circle")
    parser.add_argument("--calibration", default=CALIBRATION_FILE)
    args = parser.parse_args()

    geometry = Geometry()
    calibration = Calibration.load(args.calibration)
    start_pose = from_user(args.start) if args.start else load_pose(POSE_FILE)
    link = Link(open_serial(args.port))
    runner = Runner(link, geometry, calibration)
    log = CsvLog(args.log) if args.log else None
    try:
        runner.start(start_pose)
        print("Platform at:", to_user(runner.pose))
        if args.circle:
            move = Circle(runner.pose, args.circle, args.speed, args.accel, args.laps)
            print(f"Circle: radius {args.circle:.1f} mm, {args.laps:g} laps at {move.speed:.1f} mm/s"
                  f"({move.duration:.1f} s)")
            check_move(geometry, move)
            runner.run(move, log)
        elif args.to or args.hold:
            end = from_user(args.to) if args.to else runner.pose
            duration = move_duration(geometry, runner.pose, end, args.speed, args.accel)
            hold = max(SETTLE, args.hold)
            print(f"Moving to: {to_user(end)} ({duration:.1f} s), then holding {hold:.1f} s")
            move = MoveTo(runner.pose, end, duration, hold=hold)
            check_move(geometry,move)
            runner.run(move, log)
    except (StartError, Fault, EncoderFault, LinkError, LimitError) as error:
        print("Stopped:", error)
    except KeyboardInterrupt:
        print("Stopped by Ctrl+C")
    finally:
        link.close()
        if log is not None:
            log.close()
        if runner.started:
            save_pose(POSE_FILE, runner.measured_pose())
            print("Left at:", to_user(runner.measured_pose()))

if __name__ == "__main__":
    main()