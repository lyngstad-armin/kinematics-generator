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

# Fault checks
FAULT_TOLERANCE = 1.5
FAULT_LATENCY = 0.03
FAULT_COUNT = 4
STALE_TIME = 0.5

class Fault(RuntimeError):
    pass

class Controller:
    def __init__(self, link, mechanism, dt=1/80, max_rate=2**14 -1, max_accel=20000, limits=None, clock=time.perf_counter):
        self.link = link
        self.steps_per_unit = mechanism.steps_per_unit
        self.dt = dt
        self.max_rate = max_rate
        self.max_accel = max_accel
        self.limits = limits
        self.clock = clock
        self.estimate = np.zeros(mechanism.n_actuators)
        self.rates = np.zeros(mechanism.n_actuators)
        self.sent_at = None
        self.target = None
        self.history = deque(maxlen=HISTORY)
        self.last_measured = None
        self.bad_measurements = 0

    def start(self, actuators):
        self.estimate = np.array(actuators, dtype=float)
        self.rates = np.zeros_like(self.estimate)
        self.sent_at = None
        self.target = None
        self.history.clear()
        self.last_measured = None
        self.bad_measurements = 0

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
        self.last_measured = self.clock()
        allowed = FAULT_TOLERANCE + speed * FAULT_LATENCY
        if np.any(np.abs(error) > allowed):
            self.bad_measurements += 1
        else:
            self.bad_measurements = 0
        if self.bad_measurements >= FAULT_COUNT:
            worst = int(np.argmax(np.abs(error) - allowed))
            raise Fault(f"Actuator {worst + 1} is {error[worst]:+.1f} from where it should be")
        band = DEAD_BAND + speed * DEAD_BAND_TIME
        excess = np.sign(error) * np.maximum(np.abs(error) - band, 0)
        correction = np.clip(GAIN * excess, -MAX_CORRECTION, MAX_CORRECTION)
        self.estimate += correction
        self.history = deque(((when, position + correction) for when, position in self.history), maxlen=HISTORY)
        return error

    def drive_to(self, target):
        self.update_estimate()
        if self.last_measured is not None and self.sent_at - self.last_measured > STALE_TIME:
            raise Fault(f"No measurements for {self.sent_at - self.last_measured:.1f} s")
        target = np.asarray(target, dtype=float)
        if self.limits is not None:
            target = np.clip(target, *self.limits)
        previous = self.target if self.target is not None else target
        follow = (target - previous) / self.dt * self.steps_per_unit
        error = (previous - self.estimate) * self.steps_per_unit
        error[np.abs(error) < 0.5] = 0
        slow_down = self.max_accel * self.dt
        ticks = np.sqrt(2 * np.abs(error) / (slow_down * self.dt) + 0.25) - 0.5
        limit = slow_down * ticks
        catch_up = np.clip(error / self.dt, -limit, limit)
        wanted = np.clip(follow + catch_up, -self.max_rate, self.max_rate)
        rates = np.round(np.clip(wanted, self.rates - slow_down, self.rates + slow_down))
        rates[np.abs(rates) < SPEED_MIN] = 0
        self.link.motor(rates)
        self.rates = rates
        self.target = target

    def stop(self):
        self.update_estimate()
        self.rates = np.zeros_like(self.rates)
        self.link.motor(self.rates)
