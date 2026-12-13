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

def smooth_area(fraction):
    s = min(max(fraction, 0.0), 1.0)
    return s**4 * (2.5 - 3 * s + s**2)

def smooth_duration(distance, speed, accel):
    return max(1.875 * distance / speed, np.sqrt(5.774 * distance / accel))

class Circle:
    def __init__(self, start, radius, speed, accel, laps = 1, hold = SETTLE):
        self.start = np.asarray(start,dtype=float)
        self.radius = radius
        self.length = 2 * np.pi * radius * laps
        speed = min(speed, np.sqrt(accel * radius))
        ramp = 1.875 * speed / accel
        if speed * ramp > self.length:
            speed = np.sqrt(self.length * accel / 1.875)
            ramp = 1.875 * speed/ accel
        self.speed, self.ramp = speed, ramp
        self.cruise = (self.length - speed * ramp) / speed
        self.circle_time = 2 * ramp + self.cruise
        on_circle = self.start.copy()
        on_circle[0] += radius
        self.approach = MoveTo(self.start, on_circle, smooth_duration(radius, speed, accel), hold = 0.0)
        self.duration = self.approach.duration + self.circle_time
        self.hold = hold
    def distance_along(self, t):
        if t < self.ramp:
            return self.speed * self.ramp * smooth_area(t / self.ramp)
        if t < self.ramp + self.cruise:
            return self.speed * (self.ramp/ 2 + t - self.ramp)
        return self.length - self.speed * self.ramp * smooth_area((self.circle_time - t) / self.ramp)

    def __call__(self, t):
        if t > self.duration + self.hold:
            return None
        if t < self.approach.duration:
            return self.approach(t)
        angle = self.distance_along(min(t - self.approach.duration, self.circle_time)) / self.radius
        pose = self.start.copy()
        pose[0] += self.radius * np.cos(angle)
        pose[1] += self.radius * np.sin(angle)
        return pose