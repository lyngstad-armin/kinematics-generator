import numpy as np

SETTLE = 0.5

def smooth(fraction):
    s = min(max(fraction ,0.0), 1.0)
    return s**3 * (10-15 * s + 6 * s**2)

def move_duration(geometry, start, end, speed, accel):
    distance = np.max(np.abs(geometry.actuators(end) - geometry.actuators(start)))
    return max(1.875 * distance / speed, np.sqrt(5.774 * distance / accel))

class MoveTo:
    def __init__(self, start, end, duration, hold = SETTLE):
        self.start = np.asarray(start, dtype=float)
        self.end = np.asarray(end, dtype=float)
        self.duration = duration
        self.hold = hold

    def __call__(self, t):
        if t > self.duration + self.hold:
            return None
        if self.duration <= 0:
            return self.end
        return self.start + (self.end - self.start) * smooth(t/self.duration)