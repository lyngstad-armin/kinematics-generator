import time
from collections import deque
import numpy as np
from stewart.protocol import SPEED_MIN

COMMAND_TIMEOUT = 0.25

# Encoder corretion in actuator units
GAIN = 0.25
MAX_CORRECTION = 0.1
DEAD_BAND = 0.015
DEAD_BAND_TIME = 0.004
HISTORY = 16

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
        self.history = deque(maxlen=HISTORY)

    def start(self, actuators):
        self.estimate = np.array(actuators, dtype=float)
        self.rates = np.zeros_like(self.estimate)
        self.sent_at = None
        self.history.clear()

    def update_estimate(self):
        now = self.clock()
        if self.sent_at is not None:
            elapsed = min(now - self.sent_at, COMMAND_TIMEOUT)
            self.estimate += self.rates / self.steps_per_unit * elapsed
            if now - self.sent_at > COMMAND_TIMEOUT:
                self.rates = np.zeros_like(self.rates)
        self.sent_at = now
        self.history.append((now,self.estimate.copy()))

    def estimate_at(self, t):
        last_time, last_estimate = self.history[-1]
        if t >= last_time:
            elapsed = min(t - last_time, COMMAND_TIMEOUT)
            return last_estimate + self.rates / self.steps_per_unit * elapsed
        times = [when for when, _ in self.history]
        positions = np.array([position for _, position in self.history])
        return np.array([np.interp(t, times, positions[:, actuator])
                         for actuator in range(len(self.estimate))])

    def measured(self,actuators, taken_at):
        error = np.asarray(actuators, dtype=float) - self.estimate_at(taken_at)
        speed = np.abs(self.rates) / self.steps_per_unit
        band = DEAD_BAND + speed * DEAD_BAND_TIME
        excess = np.sign(error) * np.maximum(np.abs(error) - band, 0)
        correction = np.clip(GAIN * excess, -MAX_CORRECTION, MAX_CORRECTION)
        self.estimate += correction
        self.history = deque(((when, position + correction) for when, position in self.history), maxlen=HISTORY)
        return error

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
