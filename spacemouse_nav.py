import math
from PyQt5.QtCore import QTimer
try:
    import pyspacemouse
except ImportError:
    pyspacemouse = None

def shape(v, dead_zone, power):

    if abs(v) <= dead_zone:
        return 0.0
    scaled = (abs(v) - dead_zone) / (1.0 - dead_zone)
    return math.copysign(scaled ** power, v)

class SpaceMouseNav:
    def __init__(self, get_view, parent, interval_ms = 10):
        self.get_view = get_view
        self.device = None
        self.dead_zone = 0.08
        self.power = 2.0
        self.rotate_speed = 0.05
        self.pan_speed = 25
        self.zoom_speed = 0.06
        self.timer = QTimer(parent)
        self.timer.timeout.connect(self.tick)
        self.interval_ms = interval_ms

    def start(self):
        if pyspacemouse is None:
            return "pyspacemouse is not installed"
        self.device = pyspacemouse.open()
        if not self.device:
            return "no SpaceMouse found"
        self.timer.start(self.interval_ms)
        return None

    def stop(self):
        self.timer.stop()
        if self.device:
            self.device.close()
            self.device = None

    def tick(self):
        state = self.device.read()
        view = self.get_view()
        if state is None or view is None:
            return

        x = shape(state.x, self.dead_zone, self.power)
        y = shape(state.y, self.dead_zone, self.power)
        z = shape(state.z, self.dead_zone, self.power)
        roll = shape(state.roll, self.dead_zone, self.power)
        pitch = shape(state.pitch, self.dead_zone, self.power)
        yaw = shape(state.yaw, self.dead_zone, self.power)

        if pitch or roll or yaw:
            view.Rotate(pitch * self.rotate_speed,
                        roll * self.rotate_speed,
                        yaw * self.rotate_speed)
        if x or y:
            view.Pan(int(x*self.pan_speed), int(y*self.pan_speed))
        if z:
            view.SetZoom(1.0 + z * self.zoom_speed, True)

        