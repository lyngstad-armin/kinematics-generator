import sys
import time
import numpy as np
from OCC.Display.backend import load_backend
load_backend("pyqt5")
from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCC.Core.Graphic3d import Graphic3d_Camera
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QMainWindow
from model import matrix_to_trsf
from preferences import Preferences
from scene import Scene
from step_io import sphere_centres
from widgets import Viewer
from stewart.geometry import Geometry
from stewart.run import read_poses
from stewart.twin import build_twin, transform_of, leg_states

TURN_DEG = 30
FRAME_MS = 33
HOLD = 1.0
LEG_ONE_COLOUR = (0.5, 0.94, 0.9)
STATE_COLOURS = {"near": (0.95, 0.6, 0.1),
                 "past": (0.85, 0.2, 0.2)}

def demo(t):
    return np.array([6 * np.sin(0.6 * t), 6 * np.sin(0.45 * t), 40 + 25 * np.sin(0.3 * t),
                     np.radians(3) * np.sin(0.5 * t), np.radians(3) * np.sin(0.7 * t),
                     np.radians(4) * np.sin(0.35 * t)])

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
        self.geometry = Geometry()
        self.twin, self.roles = build_twin(spheres, self.geometry, TURN_DEG)
        self.leg_bodies = [[] for _ in range(len(self.twin.base_joints))]
        for index, role in self.roles.items():
            if role[0] in ("housing","rod"):
                self.leg_bodies[role[1]].append(self.scene.bodies[index])
        self.shown_states = [None] * len(self.leg_bodies)
        self.show_pose(np.zeros(6))
        self.scene.display.View_Top()
        self.scene.display.FitAll()
        self.scene.display.View.Camera().SetProjectionType(Graphic3d_Camera.Projection_Orthographic)
        self.began = time.perf_counter()
        self.timer.start(FRAME_MS)

    def show_pose(self,pose):
        drawn = self.twin.transforms(pose)
        for index, role in self.roles.items():
            self.scene.set_world_trsf(self.scene.bodies[index], matrix_to_trsf(transform_of(drawn, role)))
        for leg, state in enumerate(leg_states(self.geometry, pose)):
            if state != self.shown_states[leg]:
                self.colour_leg(leg, state)
                self.shown_states[leg] = state
        self.scene.display.Context.UpdateCurrentViewer()

    def pose_at(self, t):
        if self.log is None:
            return demo(t)
        times, poses = self.log
        t = t % (times[-1] + HOLD)
        return np.array([np.interp(t,times,poses[:,axis]) for axis in range(6)])

    def tick(self):
        self.show_pose(self.pose_at(time.perf_counter() - self.began))

    def colour_leg(self, leg, state):
        for body in self.leg_bodies[leg]:
            if state in STATE_COLOURS:
                colour = STATE_COLOURS[state]
            elif leg == 0:
                colour = LEG_ONE_COLOUR
            else:
                self.scene.style_body(body)
                continue
            self.scene.display.Context.SetColor(body.ais, Quantity_Color(*colour, Quantity_TOC_RGB), False)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = TwinWindow(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
    window.show()
    window.viewer.InitDriver()
    window.start()
    app.exec_()