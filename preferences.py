from PyQt5.QtCore import QSettings
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (QDialog, QDialogButtonBox, QFormLayout, QDoubleSpinBox, QColorDialog,
                             QTabWidget, QVBoxLayout, QWidget, QPushButton)

class PreferencesDialog(QDialog):
    # (Key, label, minimum, maximum, decimals, step, suffix)
    APPEARANCE = [
        ("appearance/body_transparency", "Body transparency", 0.0, 1.0, 2, 0.05, ""),
        ("appearance/frame_size", "Frame size", 1, 1000, 1, 5, " mm"),
        ("appearance/ground_frame_size", "Ground frame size", 1, 1000, 1, 5, " mm"),
        ("appearance/axis_half_length", "Motion link line (half length)", 1, 1000, 1, 5, " mm"),
        ("appearance/joint_axis_thickness", "Motion link thickness", 1, 10, 1, 1, "px"),
        ("appearance/gravity_shaft", "Gravity arrow length", 1, 1000, 1, 5, " mm"),
        ("appearance/gravity_head", "Gravity arrow head", 1, 200, 1, 1, " mm"),
        ("appearance/gravity_gap", "Gravity to frame gap", 0, 2, 2, 0.1, "")
    ]
    SIMULATION = [
        ("simulation/step_s", "RK4 time step", 0.0001, 0.01, 4, 0.0005, " s"),
        ("simulation/frame_ms", "Screen update interval", 5, 100, 0, 1, " ms"),
        ("simulation/damping_tau_s", "Damping time constant", 0.1, 1000, 1, 0.5, " s"),
        ("simulation/servo_hz", "Slider servo frequency", 0.1, 20, 1, 0.5, " Hz"),
        ("simulation/servo_zeta", "Slider servo damping ratio", 0.0, 2.0, 2, 0.05, ""),
        ("simulation/kick_revolute", "Initial kick, revolute", 0.0, 1.0, 4, 0.005, " rad/s"),
        ("simulation/kick_prismatic", "Initial kick, prismatic", 0.0, 0.1, 4, 0.0005, " m/s"),
    ]
    COLORS = [
        ("appearance/body_color", "Body colour"),
        ("appearance/ground_color", "Ground colour"),
        ("appearance/gravity_color", "Gravity arrow colour"),
        ("appearance/joint_axis_color", "Motion link colour"),
    ]
    def __init__(self,prefs,parent=None):
        super().__init__(parent)
        self.setWindowTitle("Preferences")
        self.prefs = prefs
        self.fields = {}
        self.color_buttons = {}
        self.colors = {}

        tabs = QTabWidget()
        tabs.addTab(self.make_page(self.APPEARANCE, with_color=True), "Appearance")
        tabs.addTab(self.make_page(self.SIMULATION), "Simulation")

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel | QDialogButtonBox.RestoreDefaults)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        buttons.button(QDialogButtonBox.RestoreDefaults).clicked.connect(self.restore_defaults)

        layout = QVBoxLayout(self)
        layout.addWidget(tabs)
        layout.addWidget(buttons)
        self.show_values(self.prefs.get)

    def make_page(self, rows, with_color = False):
        page = QWidget()
        form = QFormLayout(page)
        if with_color:
            for key, label in self.COLORS:
                button = QPushButton()
                button.clicked.connect(lambda checked = False, k=key: self.pick_color(k))
                self.color_buttons[key] = button
                form.addRow(label, button)
        for key, label, lo, hi, decimals, step, suffix in rows:
            box = QDoubleSpinBox()
            box.setRange(lo,hi)
            box.setDecimals(decimals)
            box.setSingleStep(step)
            box.setSuffix(suffix)
            form.addRow(label,box)
            self.fields[key] = box
        return page

    def show_values(self,get):
        for key,box in self.fields.items():
            box.setValue(get(key))
        for key, _ in self.COLORS:
            self.set_color(key, get(key))

    def restore_defaults(self):
        self.show_values(lambda key: DEFAULTS[key])

    def set_color(self, key, rgb):
        self.colors[key] = list(rgb)
        self.color_buttons[key].setStyleSheet(f"background-color: {QColor.fromRgbF(*rgb).name()};")

    def pick_color(self, key):
        c = QColorDialog.getColor(QColor.fromRgbF(*self.colors[key]), self)
        if c.isValid():
            self.set_color(key, [c.redF(),c.greenF(),c.blueF()])
    
    def save_values(self):
        for key, box in self.fields.items():
            value = box.value()
            if isinstance(DEFAULTS[key],int):
                value = int(round(value))
            self.prefs.set(key,value)
        for key, rgb in self.colors.items():
            self.prefs.set(key, rgb)

DEFAULTS = {
    "appearance/body_color": [0.16, 0.22, 0.07],
    "appearance/ground_color": [0.80, 0.80, 0.80],
    "appearance/gravity_color": [0.15, 0.18, 0.25],
    "appearance/joint_axis_color" : [1,1,1],
    "appearance/body_transparency": 0.1,
    "appearance/frame_size": 25.0,
    "appearance/ground_frame_size": 60.0,
    "appearance/axis_half_length": 30.0,
    "appearance/joint_axis_thickness" : 1,
    "appearance/gravity_shaft": 30.0,
    "appearance/gravity_head": 7.0,
    "appearance/gravity_gap":0.2,
    "simulation/step_s": 0.001,
    "simulation/frame_ms": 16,
    "simulation/damping_tau_s": 5.0,
    "simulation/servo_hz": 2.0,
    "simulation/servo_zeta": 0.7,
    "simulation/kick_revolute": 0.01,
    "simulation/kick_prismatic": 0.001,
}

AXIS_COLORS = {1: (0.85, 0.15, 0.15), 2: (0.15, 0.70, 0.20), 3: (0.15, 0.35, 0.90)}

class Preferences:
    """
    Settings that survive restarting the app
    """
    def __init__(self):
        self.store = QSettings(QSettings.IniFormat, QSettings.UserScope,
                               "lyngstad-armin","kinematic-configurer")

    def get(self, key):
        default = DEFAULTS[key]
        value = self.store.value(key)
        if value is None:
            return default
        if isinstance(default, list):
            return [float(v) for v in str(value).split(",")]
        return type(default)(value)

    def set(self, key, value):
        if isinstance(value, (list, tuple)):
            value = ",".join(str(v) for v in value)
        self.store.setValue(key, value)

    def reset(self):
        self.store.clear()

