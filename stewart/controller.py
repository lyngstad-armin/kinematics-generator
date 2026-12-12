import time
import numpy as np
from stewart.protocol import SPEED_MIN

COMMAND_TIMEOUT = 0.25

class Controller:
    def __init__(self, link, mechanism, dt=1/80, max_rate=2**14 -1, clock=time.perf_counter):
        self.link = link
        self.steps_per_unit = mechanism.steps_per_unit
        self.dt = dt
        self.max_rate = max_rate
        self.clock = clock
        self.estimate = np.zeros(mechanism.n_actuators)
        self.rates = np.zeros(mechanism.n_actuators)
        self.sent_at = None

    def start(self, actuators):
        self.estimate = np.array(actuators, dtype=float)
        self.rates = np.zeros_like(self.estimate)
        self.sent_at = None

    def update_estimate(self):
        now = self.clock()
        if self.sent_at is not None:
            elapsed = min(now - self.sent_at, COMMAND_TIMEOUT)
            self.estimate += self.rates / self.steps_per_unit * elapsed
            if now - self.sent_at > COMMAND_TIMEOUT:
                self.rates = np.zeros_like(self.rates)
        self.sent_at = now

    def drive_to(self, target):
        self.update_estimate()
        wanted = (np.asarray(target, dtype=float) - self.estimate) / self.dt * self.steps_per_unit
        rates = np.clip(np.round(wanted), -self.max_rate, self.max_rate)
        rates[np.abs(rates) < SPEED_MIN] = 0
        self.link.motor(rates)
        self.rates = rates

    def stop(self):
        self.update_estimate()
        self.rates = np.zeros_like(self.rates)
        self.link.motor(self.rates)
        