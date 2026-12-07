import sys, os, time
import numpy as np
from OCC.Display.backend import load_backend
load_backend("pyqt5")

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
                             QDockWidget, QSplitter, QGroupBox, QLabel, QTabWidget,
                             QPushButton, QSlider, QComboBox, QPlainTextEdit, QFileDialog, QDialog)
from preferences import Preferences, PreferencesDialog
from scene import Scene
from datetime import datetime
from widgets import make_view_toolbar, Viewer
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),"MFM"))
from sim_engine import engine_from_scene
from MFM.forces import JointDamping
from plot import CornerPanel, PlotSlot, signal_choices

class SimWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Kinematic Simulator - Alpha Build 0.0")
        self.resize(1400,900)
        self.prefs = Preferences()
        self.scene = Scene(self.prefs)

        #Simulation state
        self.engine = None
        self.system = None
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)


        self.make_menus()
        self.setCentralWidget(self.make_centre())
        self.addDockWidget(Qt.LeftDockWidgetArea, self.make_left_dock())
        self.addDockWidget(Qt.BottomDockWidgetArea, self.make_log_dock())
        self.setCorner(Qt.BottomLeftCorner, Qt.LeftDockWidgetArea)

    def make_menus(self):
        file_menu = self.menuBar().addMenu("File")
        file_menu.addAction("Open Project...").triggered.connect(self.on_open_project)
        file_menu.addAction("Save Project...")
        file_menu.addSeparator()
        file_menu.addAction("Exit").triggered.connect(self.close)
        self.menuBar().addMenu("Edit").addAction("Preferences...").triggered.connect(self.open_preferences)
        self.menuBar().addMenu("Tools")
        self.menuBar().addMenu("View")

    def make_centre(self):
        ribbon = QTabWidget()
        for name in ["Trajectory", "Collisions", "Click-n-Drag", "View", "Appearance", "Plots"]:
            if name == "View":
                page = make_view_toolbar(self.scene, self)
            else:
                page = QLabel(f" {name} tools go here")
            ribbon.addTab(page, name)
        ribbon.setMaximumHeight(80)

        self.viewer= Viewer(self)

        self.plot_panel = CornerPanel(self.viewer)
        self.plot_panel.setFixedWidth(340)
        self.plot_layout = QVBoxLayout(self.plot_panel)
        self.plot_layout.setContentsMargins(8,8,8,8)
        self.plot_layout.setSpacing(8)
        add_plot = QPushButton("+ Add plot")
        add_plot.clicked.connect(self.add_plot)
        self.plot_layout.addWidget(add_plot)
        self.plot_slots = []
        self.plot_choices = []
        self.add_plot()

        self.start_button = QPushButton("Start")
        self.start_button.clicked.connect(self.start_simulation)
        self.pause_button = QPushButton("Pause")
        self.pause_button.clicked.connect(self.pause_simulation)
        self.stop_button = QPushButton("Stop")
        self.stop_button.clicked.connect(self.stop_simulation)
        self.time_slider = QSlider(Qt.Horizontal)
        self.time_slider.setEnabled(False)
        self.time_label = QLabel("t = 0.000s")
        self.time_scale = QComboBox()
        self.time_scale.addItems(["0.1x","0.25x","0.5x","0.75x","1x","2x"])
        self.time_scale.setCurrentText("1x")

        playback = QHBoxLayout()
        for w in (self.start_button, self.pause_button, self.stop_button):
            playback.addWidget(w)
        playback.addWidget(self.time_slider, 1)
        playback.addWidget(self.time_label)
        playback.addWidget(self.time_scale)

        centre = QWidget()
        layout = QVBoxLayout(centre)
        layout.setContentsMargins(0,0,0,0)
        layout.addWidget(ribbon)
        layout.addWidget(self.viewer,1)
        layout.addLayout(playback)
        return centre

    def placeholder_box(self, title, text):
        box = QGroupBox(title)
        QVBoxLayout(box).addWidget(QLabel(text))
        return box

    def make_left_dock(self):
        splitter = QSplitter(Qt.Vertical)
        splitter.addWidget(self.placeholder_box("Bodies", "From project"))
        splitter.addWidget(self.placeholder_box("Forces","Loads, Springs, Gravity"))
        splitter.addWidget(self.placeholder_box("Initial conditions", "q0,q-dot0 per link"))
        splitter.addWidget(self.placeholder_box("Joint elements", "Damping, friction, motors"))
        dock = QDockWidget("Model",self)
        dock.setWidget(splitter)
        return dock

    def make_log_dock(self):
        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(200)
        
        line = self.log_box.fontMetrics().lineSpacing()
        margins = 2*self.log_box.frameWidth() + 2*int(self.log_box.document().documentMargin())
        self.log_box.setFixedHeight(3 * line + margins)
        
        dock = QDockWidget("Log",self)
        dock.setWidget(self.log_box)
        return dock
    
    def log(self,message):
        self.log_box.appendPlainText(f"[{datetime.now():%H:%M:%S}]: {message}")

    def on_open_project(self):
        self.stop_simulation()
        path, _ = QFileDialog.getOpenFileName(self, "Open Project", "", "Kinematics Project (*kin)")
        if path:
            self.open_project(path)

    def open_project(self, path):
        try:
            warnings = self.scene.open_project(path)
        except Exception as e:
            self.log(f"Could not open {path}: {e}")
            return
        for warning in warnings:
            self.log(warning)
        self.scene.display.FitAll()
        self.refresh_plot_choices()
        self.log(f"Opened {path}")

    def open_preferences(self):
        dialog = PreferencesDialog(self.prefs, self)
        if dialog.exec_() == QDialog.Accepted:
            dialog.save_values()
            self.scene.redraw_all()
            self.log("Preferences applied")

    def start_simulation(self):
        if not self.scene.bodies:
            self.log("Open a project first")
            return
        if self.engine is None:
            try:
                self.engine, self.system = engine_from_scene(self.scene, dt=self.prefs.get("simulation/step_s"))
            except ValueError as e:
                self.log(f"Can't simulate: {e}")
                return
            self.start_q = self.system.q.copy()
            M0 = self.system.sim.mass_matrix(self.system.q)
            self.system.elements.append(JointDamping(np.diag(M0) / self.prefs.get("simulation/damping_tau_s")))
            
            # Default plot signals
            for slot in self.plot_slots:
                slot.on_choice(slot.choice.currentIndex())

            self.log("Simulation started")
        self.last_wall = time.perf_counter()
        self.rate_mark = (self.last_wall, self.engine.t)
        self.rate_text = ""
        self.timer.start(self.prefs.get("simulation/frame_ms"))

    def pause_simulation(self):
        self.timer.stop()

    def stop_simulation(self):
        self.timer.stop()
        if self.engine is not None:
            self.scene.q_to_pose(self.system.order, self.system.dyn.chain.coord_frame, self.start_q)
            self.log(f"Simulation stopped at t = {self.engine.t:.3f} s")
        self.engine, self.system = None, None
        self.time_label.setText("t = 0.000 s")

    def tick(self):
        now = time.perf_counter()
        wall = min(now - self.last_wall, 0.1)
        self.last_wall = now
        scale = float(self.time_scale.currentText().rstrip("x"))
        try:
            self.engine.advance(wall*scale)
        except np.linalg.LinAlgError:
            self.log("Simulation stopped: the mass matrix became singular")
            self.stop_simulation()
            return
        self.scene.q_to_pose(self.system.order, self.system.dyn.chain.coord_frame, self.system.q)

        # Update plot signals
        for slot in self.plot_slots:
            slot.update_from(self.engine.recorder)
        
        # Achieved time scale
        wall_mark, t_mark = self.rate_mark
        if now - wall_mark > 0.5:
            achieved = (self.engine.t - t_mark) / (now - wall_mark)
            self.rate_text = f" (running at {achieved:.2g}x)" if achieved < 0.95 * scale else ""
            self.rate_mark = (now, self.engine.t)
        self.time_label.setText(f"t = {self.engine.t:.3f} s{self.rate_text}")

    def refresh_plot_choices(self):
        try:
            _, order = self.scene.kinematics_dict()
        except ValueError:
            order = []
        coord_frame = [k for k, body in enumerate(order) if body.joint is not None]
        self.plot_choices = signal_choices(order,coord_frame)
        for i, slot in enumerate(self.plot_slots):
            slot.set_choices(self.plot_choices,i)
        
    def add_plot(self):
        if self.viewer.isVisible() and self.plot_panel.height() + 188 > self.viewer.height() - 24:
            self.log("No room for another plot")
            return
        slot = PlotSlot()
        slot.closed.connect(self.remove_plot)
        self.plot_layout.insertWidget(len(self.plot_slots), slot)
        self.plot_slots.append(slot)
        slot.show()
        slot.set_choices(self.plot_choices, len(self.plot_slots) - 1)
        if self.engine is not None:
            slot.update_from(self.engine.recorder)
        self.plot_panel.fit()
        
    def remove_plot(self,slot):
        self.plot_slots.remove(slot)
        self.plot_layout.removeWidget(slot)
        slot.hide()
        slot.deleteLater()
        self.plot_panel.fit()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = SimWindow()
    window.show()
    window.viewer.InitDriver()
    window.scene.display = window.viewer._display
    window.log("Ready")
    app.exec_()