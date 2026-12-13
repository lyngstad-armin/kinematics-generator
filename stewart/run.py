import numpy as np
import time
from stewart.controller import Controller
from stewart.encoders import LegEncoders

SAMPLE_DELAY = 0.002

class StartError(RuntimeError):
    pass

class Runner:
    def __init__(self, link, geometry, calibration, controller = None, sleep= time.sleep):
        self.link = link
        self.geometry = geometry
        self.calibration = calibration
        self.controller = controller or Controller(link,geometry, clock=link.clock)
        self.encoders = LegEncoders(calibration, geometry.actuators(np.zeros(6)))
        self.pose = np.zeros(6)
        self.frames_used = 0
        self.sleep = sleep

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

    def tick(self,pose):
        self.controller.drive_to(self.geometry.actuators(pose))
        self.pose = np.asarray(pose, dtype=float)
        if self.link.thread is None:
            self.link.poll()
        if self.link.frames == self.frames_used:
            return
        self.frames_used = self.link.frames
        frame, arrived = self.link.latest
        frame = self.calibration.in_leg_order(frame)
        self.encoders.check(frame, arrived)
        self.controller.measured(self.encoders.legs(frame.counts), taken_at= arrived - SAMPLE_DELAY)

    def run(self,source):
        clock = self.link.clock
        began = clock()
        next_tick = began
        while True:
            pose = source(clock() - began)
            if pose is None:
                break
            self.tick(pose)
            next_tick += self.controller.dt
            delay = next_tick - clock()
            if delay > 0:
                self.sleep(delay)
            else:
                next_tick = clock()
        self.controller.stop()