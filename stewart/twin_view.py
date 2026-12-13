import sys
import time
import numpy as np
from OCC.Display.backend import load_backend
load_backend("pyqt5")
from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QMainWindow
from model import matrix_to_trsf
from preferences import Preferences
from scene import Scene
from step_io import sphere_centres
from widgets import Viewer
from stewart.geometry import Geometry
from stewart.run import read_poses
from stewart.twin import build_twin, transform_of

TURN_DEG = 30
FRAME_MS = 33
HOLD = 1.0
LEG_ONE_COLOUR = (0.85, 0.2, 0.2)

def demo(t):
    return np.array([10 * np.sin(0.6 * t), 10 * np.sin(0.45 * t), 12 + 8 * np.sin(0.3 * t),
                     np.radians(4) * np.sin(0.5 * t), np.radians(4) * np.sin(0.7 * t),
                     np.radians(6) * np.sin(0.35 * t)])

class TwinWindow(QMainWindow):
    def __init__(self, step_path, log_path = None):
        super().__init__()
        self.setWindowTitle("Stewart Platform: Digital Twin")
        self.resize(1000,800)
        self.viewer = Viewer(self)
        self.setCentralWidget(self.viewer)
        self.scene = Scene(Preferences())
        self.scene.show_frames = False
        self.step_path = step_path
        self.log = read_poses(log_path) if log_path else None
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)

    def start(self):
        self.scene.display = self.viewer._display
        self.scene.load_step(self.step_path)
        spheres = [sphere_centres(body.shape) for body in self.scene.bodies]
        self.twin, self.roles = build_twin(spheres, Geometry(), TURN_DEG)
        red = Quantity_Color(*LEG_ONE_COLOUR, Quantity_TOC_RGB)
        for index, role in self.roles.items():
            if role[0] in ("housing", "rod") and role[1] == 0:
                self.scene.display.Context.SetColor(self.scene.bodies[index].ais, red, False)
        self.show_pose(np.zeros(6))
        self.scene.display.View_Iso()
        self.scene.display.FitAll()
        self.began = time.perf_counter()
        self.timer.start(FRAME_MS)

    def show_pose(self,pose):
        drawn = self.twin.transforms(pose)
        for index, role in self.roles.items():
            self.scene.set_world_trsf(self.scene.bodies[index], matrix_to_trsf(transform_of(drawn, role)))
        self.scene.display.Context.UpdateCurrentViewer()

    def pose_at(self, t):
        if self.log is None:
            return demo(t)
        times, poses = self.log
        t = t % (times[-1] + HOLD)
        return np.array([np.interp(t,times,poses[:,axis]) for axis in range(6)])

    def tick(self):
        self.show_pose(self.pose_at(time.perf_counter() - self.began))


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = TwinWindow(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
    window.show()
    window.viewer.InitDriver()
    window.start()
    app.exec_()