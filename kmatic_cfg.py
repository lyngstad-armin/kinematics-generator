## 3D
from OCC.Display.backend import load_backend
load_backend("pyqt5")
from OCC.Display.qtDisplay import qtViewer3d
import sys
import tempfile, sympy, os, zipfile, json, traceback, math
import numpy as np

## OpenGL
from PyQt5.QtWebEngineWidgets import QWebEngineView
from PyQt5.QtCore import Qt, QCoreApplication, QUrl, pyqtSignal, QTimer
QCoreApplication.setAttribute(Qt.AA_ShareOpenGLContexts)
# QT Imports
from PyQt5.QtWidgets import QApplication, QMainWindow, QListWidgetItem
from PyQt5.QtWidgets import QLabel, QDockWidget, QTreeWidget, QTreeWidgetItem, QWidget, QVBoxLayout, QPushButton, QHBoxLayout, QListWidget
from PyQt5.QtWidgets import QHeaderView, QInputDialog, QFileDialog, QMenu, QPlainTextEdit, QSlider, QTreeWidgetItemIterator, QTabWidget


## Step Reader Import
from OCC.Core.STEPCAFControl import STEPCAFControl_Reader
from OCC.Core.TDocStd import TDocStd_Document
from OCC.Core.XCAFDoc import XCAFDoc_DocumentTool
from OCC.Core.TDF import TDF_LabelSequence, TDF_Label
from OCC.Core.IFSelect import IFSelect_RetDone

## Face handling on selection Imports
from OCC.Core.TopoDS import topods
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.GeomAbs import GeomAbs_Plane, GeomAbs_Cylinder
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge

## Coordinate trihedron, gravity arrow Imports
from OCC.Core.AIS import AIS_Trihedron
from OCC.Core.Geom import Geom_Axis2Placement
from OCC.Core.gp import gp_Ax2, gp_Pnt, gp_Dir, gp_Ax1, gp_Vec
from OCC.Core.Prs3d import Prs3d_DatumParts_XAxis, Prs3d_DatumParts_YAxis, Prs3d_DatumParts_ZAxis
from OCC.Core.TCollection import TCollection_ExtendedString
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeCone
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Fuse

## Volume, Mass and Inertia Imports
from OCC.Core.GProp import GProp_GProps
from OCC.Core.BRepGProp import brepgprop

## Imports for log window
from datetime import datetime

## Preview motion imports
import math
from OCC.Core.gp import gp_Trsf
from OCC.Core.TopLoc import TopLoc_Location
from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCC.Core.Graphic3d import Graphic3d_MaterialAspect, Graphic3d_NOM_PLASTIC

## Import MFM Library
sys.path.insert(0,os.path.join(os.path.dirname(os.path.abspath(__file__)), "MFM"))
from MFM.loader import chain_from_dict
from MFM.dynamics import Dynamics
from MFM.simulate import Simulator

## Settings
from PyQt5.QtCore import QSettings
from PyQt5.QtWidgets import QDialog, QDialogButtonBox, QFormLayout, QDoubleSpinBox, QColorDialog
from PyQt5.QtGui import QColor

## Toolbar imports
from PyQt5.QtWidgets import QToolBar, QToolButton, QGroupBox, QAction

## Frame customization imports
from OCC.Core.Prs3d import (Prs3d_DatumParts_XAxis, Prs3d_DatumParts_YAxis, Prs3d_DatumParts_ZAxis,
                            Prs3d_DatumParts_XArrow, Prs3d_DatumParts_YArrow, Prs3d_DatumParts_ZArrow,
                            Prs3d_DatumParts_Origin, Prs3d_DM_Shaded)
from OCC.Core.Graphic3d import Graphic3d_MaterialAspect, Graphic3d_NOM_PLASTIC, Graphic3d_ZLayerId_Topmost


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
    "appearance/joint_axis_color" : [1,0.2,1],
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


## Read Step Body
def read_step_bodies(path):
    doc = TDocStd_Document("step-doc")
    shape_tool = XCAFDoc_DocumentTool.ShapeTool(doc.Main())
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError(f"Could not read {path}")
    reader.Transfer(doc)

    bodies = []
    roots = TDF_LabelSequence()
    shape_tool.GetFreeShapes(roots)
    root = roots.Value(1)

    if not shape_tool.IsAssembly(root):
        return [(root.GetLabelName(), shape_tool.GetShape(root))]

    components = TDF_LabelSequence()
    shape_tool.GetComponents(root, components)
    for i in range(1, components.Length() + 1):
        comp = components.Value(i)
        name = comp.GetLabelName()
        if not name:
            ref = TDF_Label()
            shape_tool.GetReferredShape(comp, ref)
            name = ref.GetLabelName()
        bodies.append((name, shape_tool.GetShape(comp)))
    return bodies

## Custom subclass to interrupt for context menu in the 3d viewer
class Viewer(qtViewer3d):
    right_clicked = pyqtSignal(object)

    ## Click detection and transparency
    def mousePressEvent(self, event):
        if event.button() == Qt.RightButton:
            self.right_press_pos = event.pos()
        super().mousePressEvent(event)

    ## Click release and context menu 
    def mouseReleaseEvent(self, event):
        super().mouseReleaseEvent(event)
        if event.button() == Qt.RightButton:
            moved = (event.pos() - self.right_press_pos).manhattanLength()
            if moved < 5:
                self.right_clicked.emit(event.pos())


class MainWindow(QMainWindow):
    def __init__(self):

        self.prefs = Preferences()

        ## Main Window
        super().__init__()
        self.setWindowTitle("Kinematic Configurer - Alpha 0.0 Build")
        self.resize(1200,800)

        ## File menu
        file_menu = self.menuBar().addMenu("File")
        open_action = file_menu.addAction("Open STEP...")
        open_action.triggered.connect(self.on_open_step)

        file_menu.addSeparator()

        save_action = file_menu.addAction("Save Project...")
        save_action.triggered.connect(self.on_save_project)

        open_action = file_menu.addAction("Load Project...")
        open_action.triggered.connect(self.on_open_project)

        file_menu.addSeparator()

        export_action = file_menu.addAction("Export Kinematics...")
        export_action.triggered.connect(self.on_export_kinematics)

        file_menu.addSeparator()

        exit_action = file_menu.addAction("Exit")
        exit_action.triggered.connect(self.close)

        ## Preferences Menu
        edit_menu = self.menuBar().addMenu("Edit")
        prefs_action = edit_menu.addAction("Preferences...")
        prefs_action.triggered.connect(self.open_preferences)

        ## Tabs: 3D view and matrices
        self.viewer = Viewer(self)
        self.viewer.right_clicked.connect(self.on_viewer_menu)
        self.matrix_page = QWidget()

        self.tabs = QTabWidget()
        ## Toolbar above viewer
        view_page = QWidget()
        view_layout = QVBoxLayout(view_page)
        view_layout.setContentsMargins(0,0,0,0)
        view_layout.setSpacing(0)
        view_layout.addWidget(self.make_view_toolbar())
        view_layout.addWidget(self.viewer)
        self.tabs.addTab(view_page, "Kinematic Tree")
        self.tabs.addTab(self.matrix_page, "Matrices")
        self.tabs.currentChanged.connect(self.on_tab_changed)
        self.setCentralWidget(self.tabs)

        ## Matrix page
        matrix_layout = QVBoxLayout(self.matrix_page)
        build = QPushButton("Build Matrices")
        build.clicked.connect(self.build_matrices)
        matrix_layout.addWidget(build)

        row = QHBoxLayout()
        self.matrix_list = QListWidget()
        self.matrix_list.setMaximumWidth(180)
        self.matrix_view = QWebEngineView()
        row.addWidget(self.matrix_list)
        row.addWidget(self.matrix_view, 1)
        matrix_layout.addLayout(row)

        self.fill_matrix_list()
        self.matrix_list.currentRowChanged.connect(lambda _: self.show_matrix())

        ## Define the tree
        self.tree = QTreeWidget()
        self.tree.setHeaderLabels(["Body", "Parent"])
        header = self.tree.header()
        header.setSectionResizeMode(0, QHeaderView.Stretch)
        header.setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.tree.expandAll()
        self.tree.itemClicked.connect(self.on_tree_click)

        ## Tree context menu
        self.tree.setContextMenuPolicy(Qt.CustomContextMenu)
        self.tree.customContextMenuRequested.connect(self.on_tree_menu)
        self.tree.itemChanged.connect(self.on_item_changed)

        ## Joint Slider Panel
        panel = QWidget()
        self.joint_slider = QSlider(Qt.Horizontal)
        self.joint_slider.setEnabled(False)
        self.joint_slider.valueChanged.connect(self.on_joint_slider)
        self.joint_slider.sliderPressed.connect(self.on_slider_pressed)
        self.joint_slider.sliderReleased.connect(self.on_slider_released)
        layout = QVBoxLayout(panel)
        reset = QPushButton("Reset Pose")
        reset.clicked.connect(self.reset_pose)
        layout.addWidget(self.tree)
        layout.addWidget(reset)
        layout.addWidget(self.joint_slider)

        ## Simulation controls
        sim_row = QHBoxLayout()
        self.play_button = QPushButton("Simulate")
        self.play_button.clicked.connect(self.toggle_simulation)
        stop_button = QPushButton("Stop")
        stop_button.clicked.connect(self.stop_simulation)
        sim_row.addWidget(self.play_button)
        sim_row.addWidget(stop_button)
        layout.addLayout(sim_row)

        self.sim_timer = QTimer(self)
        self.sim_timer.timeout.connect(self.sim_tick)

        ## Message log
        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(200)

        log_dock = QDockWidget("Log", self)
        log_dock.setWidget(self.log_box)
        self.addDockWidget(Qt.BottomDockWidgetArea, log_dock)

        dock = QDockWidget("Object Tree", self)
        dock.setWidget(panel)
        self.addDockWidget(Qt.LeftDockWidgetArea, dock)
        self.setCorner(Qt.BottomLeftCorner, Qt.LeftDockWidgetArea)
        line = self.log_box.fontMetrics().lineSpacing()
        margins = 2*self.log_box.frameWidth() + 2*int(self.log_box.document().documentMargin())
        self.log_box.setFixedHeight(3 * line + margins)

        ## Initial values
        self.pending_child = None
        self.bodies = []
        self.ground_body = None
        self.ground_trihedron = None
        self.slider_body = None
        self.pending_orient = None
        self.step_bytes = None
        self.gravity = None
        self.gravity_ais = None
        self.dyn = None
        self.matrix_bodies = []
        self.sim = None
        self.sim_state = None
        self.matrix_gravity = None
        self.SIM_DT = self.prefs.get("simulation/step_s")
        self.FRAME_MS = self.prefs.get("simulation/frame_ms")
        self.servo = None
        self.pending_link = None
        self.show_gravity = True
        self.show_frames = True
        self.show_axes = True

    ## Class attributes
    BODY_MATRICES = ["E (relative)", "E (absolute)", "Psi", "Omega"]
    CHAIN_MATRICES = ["B", "B dot", "M", "D", "M*", "N*"]

    ## Create List items for every matrix
    def fill_matrix_list(self):
        for heading, names in [("Selected body", self.BODY_MATRICES),
                              ("Whole chain", self.CHAIN_MATRICES)]:
            item = QListWidgetItem(heading)
            item.setFlags(Qt.NoItemFlags)
            font = item.font()
            font.setBold(True)
            item.setFont(font)
            self.matrix_list.addItem(item)
            for name in names:
                self.matrix_list.addItem(QListWidgetItem("    " + name))

    ## Turn matrices into Latex
    def round_floats(self, e, digits=4):
        """Round decimals to a few significant digits; exact integers stay exact."""
        reps = {}
        for f in e.atoms(sympy.Float):
            r = sympy.Float(f, digits)
            reps[f] = sympy.Integer(int(r)) if r == int(r) else r
        return e.xreplace(reps)

    def simplify_entry(self, e, qd_syms):
        """Expand, round, trig-simplify if small enough, then group by q-dot."""
        e = self.round_floats(sympy.expand(e))
        if sympy.count_ops(e) < 60:                   # trigsimp is slow on big expressions
            e = sympy.trigsimp(e)
        return sympy.collect(sympy.expand(e), qd_syms)

    def matrix_latex(self, m):
        n = len(self.dyn.q)
        qd_syms = [sympy.Symbol(f"qd{i + 1}") for i in range(n)]
        M = sympy.Matrix(sympy.sympify(m)).applyfunc(lambda e: self.simplify_entry(e, qd_syms))

        names = {sympy.Symbol(f"q{i + 1}"): f"q_{{{i + 1}}}" for i in range(n)}
        names.update({sympy.Symbol(f"qd{i + 1}"): rf"\dot{{q}}_{{{i + 1}}}" for i in range(n)})
        return sympy.latex(M, mat_str="bmatrix", mat_delim="", symbol_names=names)
    KATEX_PAGE = """<!DOCTYPE html>
                    <html><head>
                    <meta charset="utf-8">
                    <link rel="stylesheet" href="katex/katex.min.css">
                    <script src="katex/katex.min.js"></script>
                    </head><body style="font-size: 18px; padding: 12px; overflow: auto;">
                    <div id="out"></div>
                    <script>
                    katex.render(String.raw`LATEX`, document.getElementById("out"),
                                {displayMode: true, throwOnError: false});
                    </script></body></html>"""

    ## Show HTML in Latex/Katex
    def show_html_latex(self,latex):
        base = QUrl.fromLocalFile(os.path.dirname(os.path.abspath(__file__))+"/")
        self.matrix_view.setHtml(self.KATEX_PAGE.replace("LATEX",latex),base)

    def show_matrix(self):
        item = self.matrix_list.currentItem()
        if item is None or self.dyn is None:
            return
        name = item.text().strip()

        if name in self.CHAIN_MATRICES:
            m = {"B": self.dyn.B,
                 "B dot": self.dyn.B_dot,
                 "M" : self.dyn.M,
                 "M*" : self.dyn.M_star,
                 "D" : self.dyn.D,
                 "N*": self.dyn.N_star,
                 }[name]
            self.show_html_latex(self.matrix_latex(m))
            return

        # Per body
        tree_item = self.tree.currentItem()
        body = tree_item.data(0, Qt.UserRole) if tree_item is not None else None
        if body not in self.matrix_bodies:
            self.show_html_latex(r"\text{Select a moving body in the tree}")
            return
        k = self.matrix_bodies.index(body)
        chain, n = self.dyn.chain, len(self.dyn.q)

        if name == "E (relative)":
            m = chain.E_rel[k]
        elif name == "E (absolute)":
            m = chain.E_abs[k]
        elif name == "Psi":
            if chain.psi[k] is None:
                self.show_html_latex(r"\text{Fixed frame: no } \Psi")
                return
            m = chain.psi[k]
        elif name == "Omega":
            m = chain.twist(k, self.dyn.qd)
        else:
            self.show_html_latex(r"\text{Error selecting matrix}")
            return
        self.show_html_latex(self.matrix_latex(m))

    ## Redraw 3d viewer on tab change
    def on_tab_changed(self, index):
        if index == 0 and hasattr(self,"display"):
            self.display.View.Redraw()
    
    ## Print to log widget
    def log(self, message):
        self.log_box.appendPlainText(f"[{datetime.now():%H:%M:%S}]: {message}")

    ## Context menu in 3D view
    def on_viewer_menu(self, pos):
        ctx = self.display.Context
        if not ctx.HasDetected():
            return
        shape = ctx.DetectedShape()
        if shape.ShapeType() != TopAbs_FACE:
            return
        face = topods.Face(shape)
        body = self.find_body(face)
        
        menu = QMenu(self)
        if body is not None:
            self.log(f"Face on body {body.name} selected") 

            # Revolute selector
            set_rotation = menu.addAction("Set Revolute Joint")
            set_rotation.triggered.connect(lambda: self.set_joint(body, face, "revolute"))

            # Prismatic selector
            set_extension = menu.addAction("Set Prismatic Joint")
            set_extension.triggered.connect(lambda: self.set_joint(body, face, "prismatic"))

            menu.addSeparator()

            # Make Ground/Inertial Selector
            make_ground = menu.addAction("Set as body as ground")
            make_ground.triggered.connect(lambda: self.make_ground(body))

            if body is self.ground_body:
                gravity_menu = menu.addMenu("Gravity direction")
                for sign in (1, -1):
                    for axis in (1,2,3):
                        name = f"e{axis}" if sign > 0 else f"-e{axis}"
                        a = gravity_menu.addAction(name)
                        a.triggered.connect(lambda checked=False, ax=axis, s=sign: self.set_gravity(ax,s))

            menu.addSeparator()

            # Reorient frame
            orient_menu = menu.addMenu("Orient Frame")
            closest = orient_menu.addAction("Closest Axis")
            closest.triggered.connect(lambda: self.start_orient(body, None))
            orient_menu.addSeparator()
            for i in (1,2,3):
                a = orient_menu.addAction(f"Axis {i}")
                a.triggered.connect(lambda checked = False, i=i: self.start_orient(body, i))

            # Create massless frame
            menu.addSeparator()
            add_frame = menu.addAction("Add massless frame here")
            add_frame.triggered.connect(lambda: self.add_massless_frame(body,face))
            menu.exec_(self.viewer.mapToGlobal(pos))

    ## Text helper
    def set_bold(self, item, bold):
        font = item.font(0)
        font.setBold(bold)
        item.setFont(0, font)

    ## Find axis of selected face
    def axis_from_face(self, face, kind):
        surf = BRepAdaptor_Surface(face)
        surface_type = surf.GetType()

        ## Hole or Shaft
        if surface_type == GeomAbs_Cylinder:
            axis = surf.Cylinder().Axis()
            centre = self.project_axis(self.face_centre(face),axis)
            return gp_Ax1(centre, axis.Direction())

        ## Flat Face
        if surface_type == GeomAbs_Plane and kind == "prismatic":
            normal = surf.Plane().Axis().Direction()
            if face.Orientation() == TopAbs_REVERSED:
                normal.Reverse()
            return gp_Ax1(self.face_centre(face), normal)
        
        return None

    ## Apply joint to face and update tree
    def set_joint(self, body, face, kind):
        if body is self.ground_body:
            self.log("The ground body can't have a motion link")
            return
        axis = self.axis_from_face(face, kind)
        if axis is None:
            if kind == "revolute":
                self.log("A revolute link needs a cylindrical face (hole or shaft)")
            else:
                self.log("A prismatic link needs a cylindrical or flat face")
            return
        if self.aligned_axis(axis.Direction(), self.body_frame(body)) is None:
                    self.log("Only motion links along the body frame's e1, e2 or e3 are supported for now")
                    return
        
        body.joint = Joint(kind, axis)
        self.rebuild_tree()
        self.log(f"{body.name}: {kind} link set")

        self.draw_joint_axis(body)

    ## Check if axis is aligned with frame (only inertial for now)
    def aligned_axis(self, d, frame, tol=1e-6):
        components = [d.Dot(frame.XDirection()), d.Dot(frame.YDirection()), d.Dot(frame.Direction())]
        for i, c in enumerate(components, start = 1):
            if abs(abs(c) -1) < tol:
                return i, (1 if c > 0 else -1)
        return None

    ## Find face centre
    def face_centre(self, face):
        props = GProp_GProps()
        brepgprop.SurfaceProperties(face, props)
        return props.CentreOfMass()
    
    ## Create Axis
    def project_axis(self, point, axis):
        p = axis.Location()
        d = gp_Vec(axis.Direction())
        t = gp_Vec(p, point).Dot(d)
        return p.Translated(d.Multiplied(t))

    ## Draw joint axis
    def draw_joint_axis(self, body):
        half_length = self.prefs.get("appearance/axis_half_length")
        ctx = self.display.Context
        if body.axis_ais is not None:
            ctx.Remove(body.axis_ais, False)
            body.axis_ais = None
        if body.joint is None:
            ctx.UpdateCurrentViewer()
            return

        p = body.joint.axis.Location()
        v = gp_Vec(body.joint.axis.Direction()).Multiplied(half_length)
        if body.joint.kind == "revolute":
            start, end = p.Translated(v.Reversed()), p.Translated(v)
        else:
            start, end = p, p.Translated(v)

        edge = BRepBuilderAPI_MakeEdge(start, end).Edge()
        body.axis_ais = self.display.DisplayShape(edge, update = False)[0]
        r, g, b = self.prefs.get("appearance/joint_axis_color")
        ctx.SetColor(body.axis_ais, Quantity_Color(r,g,b, Quantity_TOC_RGB), False)
        ctx.SetWidth(body.axis_ais, self.prefs.get("appearance/joint_axis_thickness"), False)
        ctx.Deactivate(body.axis_ais)
        self.set_shown(body.axis_ais, body.visible and self.show_axes)
        ctx.UpdateCurrentViewer()

    ## Name directions
    def direction_text(self, body):
        d = body.joint.axis.Direction()
        aligned = self.aligned_axis(d, self.body_frame(body))
        if aligned is None:
            return f"({d.X():.2f}, {d.Y():.2f}, {d.Z():.2f})"
        i, sign = aligned
        return f"e{i}" if sign > 0 else f"-e{i}"

    ## Ground body
    def make_ground(self, body):
        old_ground = self.ground_body
        self.ground_body = body
        body.parent = None
        if body.joint is not None:
            self.log(f"{body.name} has a motion link; removed, since ground can't move")
        body.joint = None
        self.update_positions()
        if self.slider_body is body:
            self.select_for_slider(body)
        self.draw_joint_axis(body)
        self.rebuild_tree()
        if old_ground is not None:
            self.draw_body_frame(old_ground)
        self.draw_body_frame(body)
        self.draw_gravity()

        if old_ground is not None and old_ground is not body:
            self.style_body(old_ground)
        self.style_body(body, update = True)

    ## Selecting bodies in the tree
    def on_tree_click(self, item, column):

        ## Handles setting parent functionality
        if self.pending_child is not None:
            new_parent = item.data(0, Qt.UserRole)
            if new_parent is not None:
                self.set_parent(self.pending_child, new_parent)
            self.pending_child = None
            return

        body = item.data(0, Qt.UserRole)
        self.select_for_slider(body)

        if body is None or body.ais is None:
            return
        ctx = self.display.Context
        ctx.ClearSelected(False)
        ctx.SetSelected(body.ais,True)

        if self.tabs.currentIndex() == 1:
            self.show_matrix()

    ## Tree context menu
    def on_tree_menu(self, pos):
        
        ## Retrieve selected item
        item = self.tree.itemAt(pos)
        if item is None:
            return
        body = item.data(0, Qt.UserRole)
        if body is None:
            return

        # Define context menu
        menu = QMenu(self)

        ## Property Level Context Menu
        if item.data(0, Qt.UserRole + 1 ) != "body":
            label = item.data(0, Qt.UserRole + 1)

            # Edit
            if label in ("Mass", "Limit min", "Limit max") and not (label == "Mass" and body.massless):
                edit = menu.addAction("Edit")
                edit.triggered.connect(lambda: self.click_edit_properties(body, label))

            if label == "Motion Link":
                flip_axis = menu.addAction("Flip Axis")
                flip_axis.triggered.connect(lambda: self.flip_axis(body))
                flip_axis.setEnabled(body.joint is not None)
                if body.joint is not None and body.joint.kind == "revolute":
                    limits_action = menu.addAction("Joint Limits")
                    limits_action.setCheckable(True)
                    limits_action.setChecked(body.joint.limited)
                    limits_action.triggered.connect(lambda checked:self.set_limited(body, checked))


                menu.addSeparator()

                clear_motion_link = menu.addAction("Clear Motion Link")
                clear_motion_link.triggered.connect(lambda: self.clear_joint(body))
                clear_motion_link.setEnabled(body.joint is not None)

            # Show context menu
            menu.exec_(self.tree.viewport().mapToGlobal(pos))
            return

        ## Body Level Context Menu

        # Rename trigger
        rename = menu.addAction("Rename")
        rename.triggered.connect(lambda: self.on_click_rename(item))

        menu.addSeparator()

        # Set Parent
        set_parent = menu.addAction("Set Parent")
        set_parent.triggered.connect(lambda: self.start_set_parent(body))

        # Remove Parent
        unparent = menu.addAction("Remove Parent")
        unparent.triggered.connect(lambda: self.unparent(body))

        menu.addSeparator()

        # Motion link from face
        link_menu = menu.addMenu("Set Motion Link from Face")
        for kind in ("revolute","prismatic"):
            a = link_menu.addAction(kind.capitalize())
            a.triggered.connect(lambda checked=False, k = kind: self.start_link_pick(body,k))

        # Orient from face
        orient_menu = menu.addMenu("Orient Frame")
        closest = orient_menu.addAction("Closest Axis")
        closest.triggered.connect(lambda: self.start_orient(body, None))
        orient_menu.addSeparator()
        for i in (1,2,3):
            a = orient_menu.addAction(f"Axis {i}")
            a.triggered.connect(lambda checked=False, i=i: self.start_orient(body, i))

        menu.addSeparator()

        # Hide
        hide = menu.addAction("Hide Body")
        hide.triggered.connect(lambda: self.hide_body(body))

        # Show
        show = menu.addAction("Show Body")
        show.triggered.connect(lambda: self.show_body(body))

        menu.addSeparator()
        
        # Delete
        delete_item = menu.addAction("Delete")
        delete_item.triggered.connect(lambda: self.delete_body(body))

        # Show context menu
        menu.exec_(self.tree.viewport().mapToGlobal(pos))

    def on_item_changed(self, item, column):
        if item.data(0, Qt.UserRole + 1) != "body":
            return
        body = item.data(0, Qt.UserRole)
        if body is not None and column == 0:
            body.name = item.text(0)

    def on_click_rename(self, item):
        item.setFlags(item.flags() | Qt.ItemIsEditable)
        self.tree.editItem(item,0)

    def start_set_parent(self, body):
        self.pending_child = body
        self.log(f"Select new parent for {body.name}")

    def set_parent(self, body, new_parent):
        if body is self.ground_body:
            self.log("The ground body can't have a parent")
            return
        p = new_parent
        while p is not None:
            if p is body:
                self.log("Can't parent a body to itself or its own child")
                return
            p = p.parent
        body.parent = new_parent
        self.rebuild_tree()

    def unparent(self, body):
        body.parent = None
        self.rebuild_tree()

    def children_of(self, body):
        return [b for b in self.bodies if b.parent is body]

    def parent_text(self, body):
        if body is self.ground_body:
            return "Ground"
        if body.parent is None:
            return "Unconnected"
        return body.parent.name

    ## Refresh Object Tree
    def rebuild_tree(self):
        expanded = self.expanded_keys()
        self.tree.blockSignals(True)
        self.tree.clear()
        if self.ground_body is not None:
            self.add_body_item(self.ground_body)
        for body in self.bodies:
            if body.parent is None and body is not self.ground_body:
                self.add_body_item(body)
        for item in self.all_items():
            if self.item_key(item) in expanded:
                item.setExpanded(True)
        self.tree.blockSignals(False)

    ## Update Labels and object text in tree
    def add_body_item(self, body):
        item = QTreeWidgetItem([body.name, self.parent_text(body)])
        item.setData(0, Qt.UserRole, body)
        body.item = item
        self.tree.addTopLevelItem(item)

        ## ChildLevel for tree view (Inertia, Mass, Axis of Rotation)
        item.setData(0, Qt.UserRole + 1, "body")
        for label in ["Mass", "Motion Link"]:
            prop = QTreeWidgetItem(item, [label, self.property_text(body, label)])
            prop.setData(0, Qt.UserRole, body)
            prop.setData(0, Qt.UserRole + 1 , label)
        
            ## Sublevel under motion link (limits)
            if label == "Motion Link" and body.joint is not None and body.joint.limited:
                symbol = "θ" if body.joint.kind == "revolute" else "d"
                for limit, name in [("Limit min", f"{symbol} min"), ("Limit max", f"{symbol} max")]:
                    sub = QTreeWidgetItem(prop, [name, self.property_text(body, limit)])
                    sub.setData(0, Qt.UserRole, body)
                    sub.setData(0, Qt.UserRole + 1, limit)
        
        if body is self.ground_body:
            self.set_bold(item, True)
        for child in self.children_of(body):
            self.add_body_item(child)

    def hide_body(self, body):
        body.visible = True
        ctx = self.display.Context
        for ais in (body.ais, body.axis_ais, body.frame_ais):
            if ais is not None:
                ctx.Erase(ais, False)
        ctx.UpdateCurrentViewer()

    def show_body(self, body):
        body.visible = True
        ctx = self.display.Context
        if body.ais is not None:
            ctx.Display(body.ais, False)
        self.set_shown(body.frame_ais, self.show_frames)
        self.set_shown(body.axis_ais, self.show_axes)
        ctx.UpdateCurrentViewer()

    def delete_body(self, body):
        ctx = self.display.Context
        ctx.ClearSelected(False)

        for child in self.children_of(body):
            child.parent = None
        if body.ais is not None:
            self.display.Context.Remove(body.ais, True)
        self.bodies.remove(body)

        if body.axis_ais is not None:
            self.display.Context.Remove(body.axis_ais, True)

        if body.frame_ais is not None:
            self.display.Context.Remove(body.frame_ais, True)
        
        if self.pending_child is body:
            self.pending_child = None

        if self.pending_orient is not None and self.pending_orient[0] is body:
            self.pending_orient = None

        if self.pending_link is not None and self.pending_link[0] is body:
            self.pending_link = None
        
        if self.slider_body is body:
            self.slider_body = None
            self.joint_slider.setEnabled(False)
        
        if body is self.ground_body:
            self.ground_body = None
            self.gravity = None
            self.draw_gravity()

        self.stop_simulation()

        ctx.UpdateCurrentViewer()
        self.display.View.Redraw()
        self.rebuild_tree()

    ## Body finder (for face selection)
    def find_body(self,face):
        # Exact match, works for bodies with Identity transformation
        solids = [b for b in self.bodies if not b.massless]
        for body in solids:
            for f in self.faces_of(body):
                if f.IsSame(face):
                    return body
                
        # Same face, ignorig position
        candidates = [b for b in solids if any(f.IsPartner(face) for f in self.faces_of(b))]
        if len(candidates) == 0:
            return
        if len(candidates) == 1:
            return candidates[0]

        # Several identical parts
        target = self.face_centre(face)
        def distance(body):
            return min(self.face_centre(f).Transformed(body.world_trsf).Distance(target) for f in self.faces_of(body) if f.IsPartner(face))
        return min(candidates, key=distance)

    ## STEP Loading sequence
    def load_step(self,path):
        parts = read_step_bodies(path)
        self.clear_scene()
        with open(path, "rb") as f:
            self.step_bytes = f.read()
        for i, (name, shape) in enumerate(parts):
            body = Body(name or "Unnamed")
            body.index = i
            body.source_name = name
            body.shape = shape
            self.compute_properties(body)
            self.draw_body_frame(body)
            body.ais = self.display.DisplayShape(shape, update = False)[0]
            self.bodies.append(body)
            self.style_body(body)
        self.rebuild_tree()
        self.display.FitAll()
        self.display.SetSelectionModeFace()

    ## STEP file browser
    def on_open_step(self):
        path, _ = QFileDialog.getOpenFileName(self, "Open Step file", "", "STEP files (*.step *.stp)")
        if not path:
            return
        try:
            self.load_step(path)
        except Exception as e:
            self.log(f"Could not open {path}: {e}")

    ## STEP face selector
    def on_face_selected(self,shapes,*args):
        if not shapes:
            return
        for shape in shapes:
            if shape.ShapeType() != TopAbs_FACE:
                continue
            face = topods.Face(shape)

            if self.pending_orient is not None:
                body, axis_index = self.pending_orient
                self.pending_orient = None
                self.orient_frame(body, axis_index, face)
                return

            if self.pending_link is not None:
                body, kind = self.pending_link
                self.pending_link = None
                self.set_joint(body,face,kind)
                return

            surf = BRepAdaptor_Surface(face)
            kind = surf.GetType()
            if kind == GeomAbs_Plane:
                print(f"Selected Plane face")
            elif kind == GeomAbs_Cylinder:
                print(f"Selected Cylinder with radius {surf.Cylinder().Radius()}")
            else:
                print("Selected unknown face type")

            body = self.find_body(face)
            if body is not None:
                print(f"Face selected on body: {body.name}")
                self.tree.scrollToItem(body.item)
                self.tree.setCurrentItem(body.item)
                self.select_for_slider(body)

    ## Compute Body Properties
    def compute_properties(self, body):
        props = GProp_GProps()
        brepgprop.VolumeProperties(body.shape,props)
        body.volume = props.Mass()
        body.cog = props.CentreOfMass()
        body.inertia = props.MatrixOfInertia()

    ## Write propery text in subs of tree
    def property_text(self, body, label):
        if label == "Mass":
            if body.massless:
                return "No mass"
            mass = body.volume * body.density * 1e-3
            return f"{mass:.2f}g"
        if label == "Inertia":
            m = body.inertia
            k = body.density * 1e-3
            return (f"Ixx {m.Value(1,1)*k:.1f}  Iyy {m.Value(2,2)*k:.1f}  "
                    f"Izz {m.Value(3,3)*k:.1f} g·mm^2")
        if label == "Motion Link":
            if body.joint is None:
                return "Not set"
            d = body.joint.axis.Direction()
            return f"{body.joint.kind.capitalize()} {self.direction_text(body)}"
        if label in ("Limit min", "Limit max"):
            j = body.joint
            value = j.min if label == "Limit min" else j.max
            unit = "°" if j.kind == "revolute" else "mm"
            return f"{value:.1f}{unit}"
        return ""

    ## Edit properties
    def click_edit_properties(self, body, label):
        if label == "Mass":
            current = body.volume * body.density * 1e-3
            value, ok = QInputDialog.getDouble(
                self, "Edit mass", f"Mass of {body.name} [g]:", current, 0 , 1e12, 2)
            if ok and body.volume > 0:
                body.density = value / (body.volume * 1e-3)
                self.rebuild_tree()
        elif label in ("Limit min", "Limit max"):
            j = body.joint
            unit = "°" if j.kind == "revolute" else "mm"
            current = j.min if label == "Limit min" else j.max
            value, ok = QInputDialog.getDouble(
                self, "Edit Limit", f"{label} [{unit}]:", current, -1e6, 1e6, 1)
            if not ok:
                return
            if (label == "Limit min" and value >= j.max) or (label == "Limit max" and value <= j.min):
                self.log("Min must be smaller than max")
                return
            if label == "Limit min":
                j.min = value
            else:
                j.max = value
            j.value = max(j.min, min(j.value, j.max))
            self.update_positions()
            if self.slider_body is body:
                self.select_for_slider(body)
            self.rebuild_tree()

    ## Slider select
    def select_for_slider(self, body):
        self.slider_body = body
        s = self.joint_slider
        if body.joint is None:
            s.setEnabled(False)
            return
        s.blockSignals(True)
        if body.joint.limited:
            s.setRange(int(body.joint.min), int(body.joint.max))
        else:
            s.setRange(-180,180)
        s.setValue(int(body.joint.value))
        s.blockSignals(False)
        s.setEnabled(True)

    ## On joint slider
    def on_joint_slider(self,value):

        if self.sim is not None:
            if self.servo is not None:
                i, _ = self.servo
                self.servo = (i, self.slider_target(self.slider_body,value))
            return

        if self.slider_body is None or self.slider_body.joint is None:
            return
        self.slider_body.joint.value = value
        self.update_positions()

    ## Joint to transformation
    def joint_trsf(self, joint):
        t = gp_Trsf()
        if joint is None:
            return t
        if joint.kind == "revolute":
            t.SetRotation(joint.axis, math.radians(joint.value))
        elif joint.kind == "prismatic":
            t.SetTranslation(gp_Vec(joint.axis.Direction()).Multiplied(joint.value))
        return t

    ## Update body positions
    def update_positions(self):
        for body in self.bodies:
            if body.parent is None:
                self.place_body(body, gp_Trsf())
        self.display.Context.UpdateCurrentViewer()

    ## Transform / place bodies
    def place_body(self, body, parent_world):
        world = parent_world.Multiplied(self.joint_trsf(body.joint))
        body.world_trsf = world
        ctx = self.display.Context
        if body.ais is not None:
            ctx.SetLocation(body.ais, TopLoc_Location(world))
        if body.axis_ais is not None:
            ctx.SetLocation(body.axis_ais, TopLoc_Location(parent_world))
        for child in self.children_of(body):
            self.place_body(child, world)
        if body.frame_ais is not None:
            ctx.SetLocation(body.frame_ais, TopLoc_Location(world))

    ## Reset Pose
    def reset_pose(self):
        for body in self.bodies:
            if body.joint is not None:
                body.joint.value = 0.0
        self.update_positions()
        if self.slider_body is not None:
            self.select_for_slider(self.slider_body)

    ## Clear Motion Link
    def clear_joint(self, body):
        if body.joint is None:
            return
        body.joint = None
        self.draw_joint_axis(body)
        self.update_positions()
        if self.slider_body is body:
            self.select_for_slider(body)
        self.rebuild_tree()
        self.log(f"{body.name}: motion link cleared")

    ## Enable/disable joint limits
    def set_limited(self, body, limited):
        body.joint.limited = limited
        if self.slider_body is body:
            self.select_for_slider(body)
        self.rebuild_tree()
        self.log(f"{body.name}: joint limits {'on' if limited else 'off'}")
   
    ## Flip motion link axis
    def flip_axis(self, body):
        if body.joint is None:
            return
        body.joint.axis.Reverse()
        body.joint.min, body.joint.max = -body.joint.max, -body.joint.min
        body.joint.value = - body.joint.value
        self.draw_joint_axis(body)
        self.update_positions()
        if self.slider_body is body:
            self.select_for_slider(body)
        self.rebuild_tree()
        self.log(f"{body.name}: motion link flipped")

    ## Make trihedron for bodyframes
    def make_trihedron(self, frame, size):
        t = AIS_Trihedron(Geom_Axis2Placement(frame))
        t.SetSize(size)
        t.SetDatumDisplayMode(Prs3d_DM_Shaded)               # solid arrows instead of lines
        parts = [(1, Prs3d_DatumParts_XAxis, Prs3d_DatumParts_XArrow),
                 (2, Prs3d_DatumParts_YAxis, Prs3d_DatumParts_YArrow),
                 (3, Prs3d_DatumParts_ZAxis, Prs3d_DatumParts_ZArrow)]
        for number, axis_part, arrow_part in parts:
            r, g, b = AXIS_COLORS[number]
            colour = Quantity_Color(r, g, b, Quantity_TOC_RGB)
            t.SetDatumPartColor(axis_part, colour)           # the shaft...
            t.SetDatumPartColor(arrow_part, colour)          # ...and its arrowhead
            t.SetLabel(axis_part, TCollection_ExtendedString(str(number)))
        t.SetDatumPartColor(Prs3d_DatumParts_Origin, Quantity_Color(0.8, 0.8, 0.8, Quantity_TOC_RGB))
        return t

    ## Build body frame
    def body_frame(self, body):
        origin = body.origin if body.massless else body.cog
        return gp_Ax2(origin, body.frame_z, body.frame_x)

    ## Draw body frames
    def draw_body_frame(self, body):
        ctx = self.display.Context
        if body.frame_ais is not None:
            ctx.Remove(body.frame_ais, False)
        size = self.prefs.get("appearance/ground_frame_size") if body is self.ground_body else self.prefs.get("appearance/frame_size")
        body.frame_ais = self.make_trihedron(self.body_frame(body), size)
        ctx.Display(body.frame_ais, False)
        ctx.SetZLayer(body.frame_ais, Graphic3d_ZLayerId_Topmost)
        ctx.Deactivate(body.frame_ais)
        self.set_shown(body.frame_ais, body.visible and self.show_frames)
        self.display.Context.UpdateCurrentViewer()

    ## Clear scene
    def clear_scene(self):
        self.display.Context.RemoveAll(False)
        self.stop_simulation()
        self.bodies = []
        self.ground_body = None
        self.pending_child = None
        self.pending_orient = None
        self.pending_link = None
        self.slider_body = None
        self.joint_slider.setEnabled(False)
        self.gravity = None
        self.gravity_ais = None
        self.dyn = None

    ## Find direction on a face
    def face_direction(self, face):
        surf = BRepAdaptor_Surface(face)
        surface_type = surf.GetType()
        if surface_type == GeomAbs_Plane:
            d = surf.Plane().Axis().Direction()
            if face.Orientation() == TopAbs_REVERSED:
                d.Reverse()
            return d
        if surface_type == GeomAbs_Cylinder:
            return surf.Cylinder().Axis().Direction()
        return None

    ## Orient the frame
    def orient_frame(self, body, axis_index, face):
        if body not in self.bodies:
            return
        d = self.face_direction(face)
        if d is None:
            self.log("Pick a flat or cylindrical face to orient the frame")
            return

        frame = self.body_frame(body)
        axes = {1: frame.XDirection(), 2: frame.YDirection(), 3: frame.Direction()}

        ## Closest Axis
        if axis_index is None:
            axis_index = max(axes, key=lambda i: axes[i].Dot(d))

        a = axes[axis_index]
        angle = a.Angle(d)
        if angle < 1e-9:
            self.log(f"{body.name}: axis {axis_index} already points along the face")
            return
        if abs(angle - math.pi) < 1e-9:
            turn_dir = axes[2 if axis_index == 1 else 1]
        else:
            turn_dir = a.Crossed(d)

        frame.Rotate(gp_Ax1(frame.Location(), turn_dir), angle)
        body.frame_z = frame.Direction()
        body.frame_x = frame.XDirection()

        self.draw_body_frame(body)
        self.log(f"{body.name}: frame axis {axis_index} oriented along face")

        if body.joint is not None and self.aligned_axis(body.joint.axis.Direction(), self.body_frame(body)) is None:
            self.log(f"Warning: {body.name}'s motion link is no longer along a frame axis")

        if body is self.ground_body:
            self.draw_gravity()
        self.rebuild_tree()

    ## Start orienting frame
    def start_orient(self, body, axis_index):
        self.reset_pose()
        self.pending_link = None
        self.pending_orient = (body,axis_index)
        which = "the closest axis" if axis_index is None else f"axis {axis_index}"
        self.log(f"Click a face to orient {which} of {body.name}")

    ## Log what tree entries represent
    def item_key(self, item):
        return(item.data(0, Qt.UserRole), item.data(0, Qt.UserRole + 1))
    
    ## Check every item in the tree
    def all_items(self):
        items = []
        it = QTreeWidgetItemIterator(self.tree)
        while it.value():
            items.append(it.value())
            it += 1
        return items
    
    ## Key items that are expanded
    def expanded_keys(self):
        return {self.item_key(item) for item in self.all_items() if item.isExpanded()}

    ## Pack body to dict
    def body_to_dict(self, body):
        data = {
            "index" : body.index,
            "source_name" : body.source_name,
            "name" : body.name,
            "parent" : body.parent.index if body.parent is not None else None,
            "density" : body.density,
            "frame_z" : dir_to_list(body.frame_z),
            "frame_x" : dir_to_list(body.frame_x),
            "joint" : None,
            "massless": body.massless,
            "origin": pnt_to_list(body.origin) if body.massless else None,
        }
        if body.joint is not None:
            j = body.joint
            data["joint"] = {
                "kind" : j.kind,
                "point" : pnt_to_list(j.axis.Location()),
                "direction" : dir_to_list(j.axis.Direction()),
                "min" : j.min,
                "max" : j.max,
                "limited": j.limited,
            }
        return data

    ## Pack project to dict
    def project_to_dict(self):
        return {
            "format" : 1,
            "ground" : self.ground_body.index if self.ground_body is not None else None,
            "bodies" : [self.body_to_dict(b) for b in self.bodies],
            "gravity": list(self.gravity) if self.gravity is not None else None,
        }

    ## Save project
    def on_save_project(self):
        if self.step_bytes is None:
            self.log("Nothing to save: load a STEP file first")
            return
        path, _ = QFileDialog.getSaveFileName(self, "Save project", "", "Kinematics Project (*.kin)")
        if not path:
            return
        if not path.endswith(".kin"):
            path += ".kin"

        with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
            z.writestr("model.step", self.step_bytes)
            z.writestr("project.json", json.dumps(self.project_to_dict(), indent = 2))
        self.log(f"Project saved to {path}")

    ## Open saved project
    def on_open_project(self):
        path, _ = QFileDialog.getOpenFileName(self, "Open Project", "", "Kinematics Project (*.kin)")
        if not path:
            return
        try:
            with zipfile.ZipFile(path,"r") as z:
                data = json.loads(z.read("project.json"))
                step_bytes = z.read("model.step")
        except Exception as e:
            self.log(f"Could not open {path} : {e}")
            return

        if data.get("format") != 1:
            self.log(f"Unsupported project format: {data.get('format')}")
            return

        ## Step reader needs a real file, make temp
        fd, tmp_path = tempfile.mkstemp(suffix=".step")
        with os.fdopen(fd, "wb") as f:
            f.write(step_bytes)
        try:
            self.load_step(tmp_path)
        except Exception as e:
            self.log(f"Could not load the model in {path} : {e}")
            return
        finally:
            os.remove(tmp_path)

        self.apply_project(data)
        self.log(f"Project opened from {path}")

    ## Apply data to loaded file
    def apply_project(self, data):

        saved_indices = {bd["index"] for bd in data["bodies"]}
        for body in list(self.bodies):
            if body.index not in saved_indices:
                self.delete_body(body)


        for bd in data["bodies"]:
            if bd.get("massless"):
                frame = Body(bd["name"])
                frame.massless = True
                frame.index = bd["index"]
                frame.origin = list_to_pnt(bd["origin"])
                self.bodies.append(frame)

        by_index = {b.index: b for b in self.bodies}
        
        # Pass 1, create bodies
        for bd in data["bodies"]:
            body = by_index.get(bd["index"])
            if body is None or body.source_name != bd["source_name"]:
                self.log(f"Warning: saved body {bd['index']} ({bd['source_name']}) doesn't match the model")
                continue
            body.name = bd["name"]
            body.density = bd["density"]
            body.frame_z = list_to_dir(bd["frame_z"])
            body.frame_x = list_to_dir(bd["frame_x"])
            j = bd["joint"]
            if j is not None:
                axis = gp_Ax1(list_to_pnt(j["point"]),list_to_dir(j["direction"]))
                body.joint = Joint(j["kind"], axis)
                body.joint.min, body.joint.max = j["min"], j["max"]
                body.joint.limited = j.get("limited",True)
        # Pass 2, add parents
        for bd in data["bodies"]:
            body = by_index.get(bd["index"])
            if body is not None and bd["parent"] is not None:
                body.parent = by_index.get(bd["parent"])

        if data["ground"] is not None:
            self.ground_body = by_index.get(data["ground"])
        
        g = data.get("gravity")
        self.gravity = tuple(g) if g is not None else None

        for body in self.bodies:
            self.draw_body_frame(body)
            self.draw_joint_axis(body)
            self.style_body(body)
        self.draw_gravity()
        self.rebuild_tree()
        self.update_positions()

    ## List a bodies faces
    def faces_of(self, body):
        faces = []
        exp = TopExp_Explorer(body.shape, TopAbs_FACE)
        while exp.More():
            faces.append(topods.Face(exp.Current()))
            exp.Next()
        return faces

    def draw_gravity(self):
        shaft_length = self.prefs.get("appearance/gravity_shaft")
        head_length = self.prefs.get("appearance/gravity_head")
        ctx = self.display.Context
        if self.gravity_ais is not None:
            ctx.Remove(self.gravity_ais, False)
            self.gravity_ais = None
        if self.gravity is None or self.ground_body is None:
            ctx.UpdateCurrentViewer()
            return

        frame = self.body_frame(self.ground_body)
        axis,sign = self.gravity
        d = {1: frame.XDirection(), 2: frame.YDirection(), 3: frame.Direction()}[axis]
        if sign < 0:
            d = d.Reversed()

        gap = self.prefs.get("appearance/gravity_gap") * self.prefs.get("appearance/ground_frame_size")
        start = frame.Location().Translated(gp_Vec(d).Multiplied(gap))
        head_base = start.Translated(gp_Vec(d).Multiplied(shaft_length))
        shaft = BRepPrimAPI_MakeCylinder(gp_Ax2(start,d), 1.5, shaft_length).Shape()
        head = BRepPrimAPI_MakeCone(gp_Ax2(head_base, d), 4, 0, head_length).Shape()
        arrow = BRepAlgoAPI_Fuse(shaft, head).Shape()

        r, g, b = self.prefs.get("appearance/gravity_color")
        self.gravity_ais = self.display.DisplayShape(arrow, update=False)[0]
        ctx.SetColor(self.gravity_ais, Quantity_Color(r,g,b, Quantity_TOC_RGB), False)
        ctx.SetZLayer(self.gravity_ais, Graphic3d_ZLayerId_Topmost)
        ctx.Deactivate(self.gravity_ais)
        self.set_shown(self.gravity_ais, self.show_gravity)
        ctx.UpdateCurrentViewer()

    def set_gravity(self, axis, sign):
        self.gravity = (axis, sign)
        self.draw_gravity()
        name = f"e{axis}" if sign > 0 else f"-e{axis}"
        self.log(f"Gravity set to {name} of ground frame")

    ## Packing frame axes and origin
    def frame_axes(self, body):
        f = self.body_frame(body)
        return [f.XDirection(), f.YDirection(), f.Direction()], f.Location()

    ## Export order of frames
    def export_order(self):
        order = []
        def visit(body):
            for child in self.children_of(body):
                order.append(child)
                visit(child)
        visit(self.ground_body)
        return order

    ## Frame to dict
    def frame_to_dict(self, body, parent_index):
        axes_c, origin_c = self.frame_axes(body)
        axes_p, origin_p = self.frame_axes(body.parent)

        # Relative transform (mm -> m)
        R_rel = [[dot(axes_p[i], axes_c[j]) for j in range(3)] for i in range(3)]
        offset = gp_Vec(origin_p,origin_c)
        p_rel = [dot(axes_p[i], offset) * 1e-3 for i in range(3)]

        # Inertia is calculated in world axis and rotated back to body frame via: R^T * I * R
        if body.massless:
            mass, J = None, None
        else:
            k = body.density * 1e-12
            I = body.inertia
            J = [[k * sum(axes_c[i].Coord(a + 1) * I.Value(a + 1, b + 1) * axes_c[j].Coord(b + 1)
                            for a in range(3) for b in range(3))
                            for j in range(3)] for i in range(3)]
            mass = body.volume * body.density * 1e-6

        # Joint
        joint = None
        if body.joint is not None:
            jt = body.joint
            aligned = self.aligned_axis(jt.axis.Direction(), self.body_frame(body))
            if aligned is None:
                raise ValueError(f"{body.name}: motion link is not along a frame axis")
            axis, sign = aligned
            joint = {
                    "type": jt.kind,
                    "axis": axis,
                    "sign": sign,
                    "rotation":"post",
                     }
            if jt.kind == "revolute":
                # Joint location from child frame
                s_world = gp_Vec(jt.axis.Location(),origin_c)
                joint["s_cm_from_joint"] = [dot(axes_c[i], s_world) * 1e-3 for i in range(3)]
                # Joint location from parent frame
                jt_world = gp_Vec(origin_p, jt.axis.Location())
                joint["s_joint_from_parent_cm"] = [dot(axes_p[i], jt_world) *1e-3 for i in range(3)]

                # Joint limit
                if jt.limited:
                    joint["min"], joint["max"] = math.radians(jt.min), math.radians(jt.max)
                else:
                    joint["min"], joint["max"] = None, None
            else:
                joint["min"], joint["max"] = jt.min * 1e-3, jt.max * 1e-3
        return {
            "name" : body.name,
            "parent" : parent_index,
            "R_rel" : R_rel,
            "p_rel" : p_rel,
            "joint" : joint,
            "mass" : mass,
            "inertia" : J,
        }

    ## Export kinematics to JSON
    def on_export_kinematics(self):
        try:
            data, order = self.kinematics_dict()
        except ValueError as e:
            self.log(f"Export stopped: {e}")
            return

        skipped = [b.name for b in self.bodies if b is not self.ground_body and b not in order]
        if skipped:
            self.log(f"Not connected to the ground, left out: {', '.join(skipped)}")
        if self.gravity is None:
            self.log("Warning: no gravity direction set")

        path, _ = QFileDialog.getSaveFileName(self, "Export kinematics", "", "Kinematics JSON (*.json)")

        if not path:
            return
        if not path.endswith(".json"):
            path += ".json"
        with open(path,"w") as f:
            json.dump(data,f,indent=2)
        self.log(f"Kinematics exported to {path} ({len(data["frames"])} frames)")

    ## Pack kinematics to dict
    def kinematics_dict(self):
        if self.ground_body is None:
                    self.log("Set a ground body before exporting")
                    return
        order = self.export_order()
        index = {b: i for i, b in enumerate(order)}
        frames = [self.frame_to_dict(b, index.get(b.parent)) for b in order]
        data = {
                    "format" : 1,
                    "units" : {"length": "m", "mass" : "kg", "angle": "rad"},
                    "gravity": None if self.gravity is None
                                else {"axis" : self.gravity[0], "sign" : self.gravity[1]},
                    "frames": frames,
                }
        return data, order

    ## Build matrices for matrix page
    def build_matrices(self):
        try:
            data, order = self.kinematics_dict()
            chain, gravity = chain_from_dict(data)
        except ValueError as e:
            self.log(f"Can't build matrices: {e}")
            return
        self.log("Building matrices...")
        self.dyn = Dynamics(chain)
        self.matrix_gravity = gravity
        self.matrix_bodies = order
        rows, cols = self.dyn.B.shape
        self.log(f"Matrices built: B is {rows} x {cols}, {len(chain.q)} coordinates")
        self.show_matrix()

    ## Toggle Simulation
    def toggle_simulation(self):
        if self.sim_timer.isActive():
            self.sim_timer.stop()
            self.play_button.setText("Simulate")
        elif self.sim is not None:
            self.sim_timer.start(self.FRAME_MS)
            self.play_button.setText("Pause")
        else:
            self.start_simulation()

    ## Start Simulation
    def start_simulation(self):
        self.SIM_DT = self.prefs.get("simulation/step_s")
        self.FRAME_MS = self.prefs.get("simulation/frame_ms")

        self.build_matrices()
        if self.dyn is None:
            return
        if self.matrix_gravity is None:
            self.log(f"Warning: no gravity, nothing will move")
        self.sim = Simulator(self.dyn, self.matrix_gravity)

        # Start from pose on screen
        q0 = []
        for k in self.dyn.chain.coord_frame:
            j = self.matrix_bodies[k].joint
            q0.append(math.radians(j.value) if j.kind == "revolute" else j.value * 1e-3)

        # Slight kick in start of sim
        kick = []
        for k in self.dyn.chain.coord_frame:
            j = self.matrix_bodies[k].joint
            size = self.prefs.get("simulation/kick_revolute") if j.kind == "revolute" else self.prefs.get("simulation/kick_prismatic")
            kick.append(np.random.uniform(-size, size))
        self.sim_state = (np.array(q0), np.array(kick))

        # Damping
        TAU = self.prefs.get("simulation/damping_tau_s")
        n = len(q0)
        x0 = np.concatenate([np.array(q0), np.zeros(n)])
        M0 = np.array(self.sim.M_f(x0), dtype=float).reshape(n,n)
        self.sim.damping = np.diag(M0) / TAU

        # Virtual servo
        wn, zeta = 2 * math.pi * self.prefs.get("simulation/servo_hz"), self.prefs.get("simulation/servo_zeta")
        self.servo_k = np.diag(M0) * wn**2
        self.servo_c = np.diag(M0) * 2 * zeta * wn
        self.servo = None

        self.sim_timer.start(self.FRAME_MS)
        self.play_button.setText("Pause")
        self.log("Simulation started")

    ## Stop Simulation
    def stop_simulation(self):
        self.sim_timer.stop()
        self.sim = None
        self.sim_state = None
        self.play_button.setText("Simulate")
        self.reset_pose()

    ## Apply limits to simulated links
    def apply_limits(self, q ,qd):
        """Hard stops as plastic impacts: stop the coordinate with an impulse,
        and let the rest of the chain respon throguh M*."""
        for i, k in enumerate(self.dyn.chain.coord_frame):
            if self.dyn.chain.frames[k].limits is None:
                continue
            lo, hi = self.dyn.chain.frames[k].limits
            moving_into = (q[i] <= lo and qd[i] < 0) or (q[i] >= hi and qd[i] > 0)
            q[i] = min(max(q[i], lo), hi)
            if moving_into:
                Minv = np.linalg.inv(self.sim.mass_matrix(q))
                qd = qd - Minv[:, i] * (qd[i] / Minv[i, i])
        return q, qd

    ## Step the sim forwards
    def sim_tick(self):
        q, qd = self.sim_state
        steps = int(self.FRAME_MS * 1e-3 / self.SIM_DT)
        try:
            for _ in range(steps):
                tau = None
                if self.servo is not None:
                    i, target = self.servo
                    tau = np.zeros(len(q))
                    tau[i] = self.servo_k[i] * (target - q[i]) - self.servo_c[i] * qd[i]
                q, qd = self.sim.step(q,qd,self.SIM_DT, tau)
                q, qd = self.apply_limits(q, qd)
        except np.linalg.LinAlgError:
            self.log("Simulation stopped: the mass matrix became singular")
            self.stop_simulation()
            return
        self.sim_state = (q, qd)

        for i, k in enumerate(self.dyn.chain.coord_frame):
            j = self.matrix_bodies[k].joint
            if j.kind == "revolute":
                deg = math.degrees(q[i])
                j.value = deg if j.limited else (deg + 180) % 360 -180
            else:
                j.value = q[i] * 1e3
        self.update_positions()
        if self.slider_body is not None and not self.joint_slider.isSliderDown():
            self.select_for_slider(self.slider_body)

    ## Find coordinate of body
    def coordinate_of(self,body):
        if self.dyn is None or body not in self.matrix_bodies:
            return None
        k = self.matrix_bodies.index(body)
        coords = self.dyn.chain.coord_frame
        return coords.index(k) if k in coords else None

    ## Slider target coordinate
    def slider_target(self, body, value):
        return math.radians(value) if body.joint.kind == "revolute" else value * 1e-3

    ## Slider pressed behaviour
    def on_slider_pressed(self):
        if self.sim is None or self.slider_body is None:
            return
        i = self.coordinate_of(self.slider_body)
        if i is not None:
            self.servo = (i, self.slider_target(self.slider_body, self.joint_slider.value()))

    ## Slider release behaviour
    def on_slider_released(self):
        self.servo = None

    ## Style body
    def style_body(self, body, update = False):
        if body.ais is None:
            return
        ctx = self.display.Context
        ctx.SetMaterial(body.ais, Graphic3d_MaterialAspect(Graphic3d_NOM_PLASTIC), False)
        key = "appearance/ground_color" if body is self.ground_body else "appearance/body_color"
        r, g, b = self.prefs.get(key)
        ctx.SetColor(body.ais, Quantity_Color(r,g,b, Quantity_TOC_RGB), False)
        ctx.SetTransparency(body.ais, self.prefs.get("appearance/body_transparency"), update)

    ## Open preferences
    def open_preferences(self):
        dialog = PreferencesDialog(self.prefs, self)
        if dialog.exec_() == QDialog.Accepted:
            dialog.save_values()
            self.apply_preferences()

    ## Apply preferences
    def apply_preferences(self):
        for body in self.bodies:
            if body.ais is not None:
                self.style_body(body)
            self.draw_body_frame(body)
            self.draw_joint_axis(body)
        self.draw_gravity()
        self.update_positions()
        self.display.Context.UpdateCurrentViewer()
        self.log("Preferences Applied")

    ## Add intermediate/massless frame
    def add_massless_frame(self,parent,face):
        d = self.face_direction(face)
        if d is None:
            self.log("Pick a flat or cylindrical face to place a massless frame")
            return
        self.reset_pose()

        surf = BRepAdaptor_Surface(face)
        if surf.GetType() == GeomAbs_Cylinder:
            origin = self.project_axis(self.face_centre(face), surf.Cylinder().Axis())
        else:
            origin = self.face_centre(face)

        n = sum(1 for b in self.bodies if b.massless) + 1
        frame = Body(f"Frame {n}")
        frame.massless = True
        frame.index = min([b.index for b in self.bodies if b.massless] + [0]) - 1
        frame.origin = origin
        axes = gp_Ax2(origin, d)
        frame.frame_z, frame.frame_x = axes.Direction(), axes.XDirection()
        frame.parent = parent

        self.bodies.append(frame)
        self.draw_body_frame(frame)
        self.rebuild_tree()
        self.log(f"Added {frame.name} on {parent.name}")

    ## Start Motion link picking from tree
    def start_link_pick(self, body, kind):
        self.reset_pose()
        self.pending_orient = None
        self.pending_link = (body, kind)
        self.log(f"Click a face to define the {kind} link of {body.name}")

    def make_group(self, title, actions):
        box = QGroupBox(title)
        row = QHBoxLayout(box)
        row.setContentsMargins(4,2,4,2)
        for action in actions:
            button = QToolButton()
            button.setDefaultAction(action)
            row.addWidget(button)
        return box
    
    ## Make view toolbar
    def make_view_toolbar(self):

        views = []
        for text, view in [("Fit","FitAll"),("Iso","View_Iso"),("Front", "View_Front"),("Top","View_Top"),("Right","View_Right")]:
            a = QAction(text, self)
            a.triggered.connect(lambda checked = False, v = view: getattr(self.display, v)())
            views.append(a)
        

        # Visibility
        visibility = []
        for text, flag in [("Frames","show_frames"),("Motion Links","show_axes"),("Gravity","show_gravity")]:
            a = QAction(text, self)
            a.setCheckable(True)
            a.setChecked(True)
            a.toggled.connect(lambda on, f=flag: self.set_view_flag(f, on))
            visibility.append(a)

        bar = QToolBar()
        bar.addWidget(self.make_group("View",views))
        bar.addSeparator()
        bar.addWidget(self.make_group("Show",visibility))
        return bar

    def set_view_flag(self,flag,on):
        setattr(self,flag,on)
        self.refresh_visibility()

    ## Display or erase helper
    def set_shown(self,ais,shown):
        if ais is None:
            return
        ctx = self.display.Context
        if shown:
            if not ctx.IsDisplayed(ais):
                ctx.Display(ais, False)
                ctx.Deactivate(ais)
        else:
            ctx.Erase(ais, False)

    def refresh_visibility(self):
        for body in self.bodies:
            self.set_shown(body.frame_ais, body.visible and self.show_frames)
            self.set_shown(body.axis_ais, body.visible and self.show_axes)
        self.set_shown(self.gravity_ais, self.show_gravity)
        self.display.Context.UpdateCurrentViewer()



class Body:
    def __init__(self,name):
        self.name = name
        self.shape = None
        self.ais = None
        self.item = None
        self.parent = None
        self.axis_ais = None
        self.visible = True

        # Properties
        self.volume = None
        self.cog = None
        self.inertia = None
        self.density = 1.28  # Default PLA g/cm^3
        self.joint = None

        # Frame
        self.frame_z = gp_Dir(0,0,1)
        self.frame_x = gp_Dir(1,0,0)
        self.frame_ais = None
        self.massless = False
        self.origin = None

        # Save state
        self.index = None
        self.source_name = None

        # Transform
        self.world_trsf = gp_Trsf()

class Joint:
    def __init__(self, kind, axis):
        self.kind = kind
        self.axis = axis
        self.value = 0.0
        self.limited = True

        if kind == "revolute":
            self.min, self.max = -180.0, 180.0
        else:
            self.min, self.max = -100.0, 100.0

# Prevent crashed and handle errors in the log window
def handle_error(exc_type, exc, tb):
    traceback.print_exception(exc_type, exc, tb)
    window.log(f"Error: {exc}")

# Pack direction vectors
def dir_to_list(d):
    return [d.X(), d.Y(), d.Z()]

# Pack points
def pnt_to_list(p):
    return [p.X(), p.Y(), p.Z()]

# Unpack direction vectors
def list_to_dir(values):
    return (gp_Dir(*values))

# Unpack points
def list_to_pnt(values):
    return (gp_Pnt(*values))

# Dot products of any two OCCT directions/vectors
def dot(a,b):
    return a.X() * b.X() + a.Y() * b.Y() + a.Z() * b.Z()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    window.viewer.InitDriver()
    window.display = window.viewer._display
    sys.excepthook = handle_error
    window.display.register_select_callback(window.on_face_selected)

    # Debug load file
    if len(sys.argv) > 1:
        try:
            window.load_step(sys.argv[1])
        except Exception as e:
            window.log(f"Could not open {sys.argv[1]}: {e}")

    app.exec_()