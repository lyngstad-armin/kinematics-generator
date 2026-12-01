## 3D
from OCC.Display.backend import load_backend
load_backend("pyqt5")
from OCC.Display.qtDisplay import qtViewer3d
import sys

# QT Imports
from PyQt5.QtWidgets import QApplication, QMainWindow
from PyQt5.QtWidgets import (QLabel, QDockWidget, QTreeWidget, QTreeWidgetItem, QWidget, QVBoxLayout, QPushButton)
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QMenu
from PyQt5.QtWidgets import QFileDialog
from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import QHeaderView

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
from OCC.Core.TopAbs import TopAbs_FACE

## Coordinate trihedron Imports
from OCC.Core.AIS import AIS_Trihedron
from OCC.Core.Geom import Geom_Axis2Placement
from OCC.Core.gp import gp_Ax2, gp_Pnt, gp_Dir

## Volume, Mass and Inertia Imports
from OCC.Core.GProp import GProp_GProps
from OCC.Core.BRepGProp import brepgprop

path = r"C:\Users\Public\Documents\test_view_asm.stp"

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

        ## Main Window
        super().__init__()
        self.setWindowTitle("Kinematic Configurer - Alpha 0.0 Build")
        self.resize(1200,800)

        ## File menu
        file_menu = self.menuBar().addMenu("File")
        open_action = file_menu.addAction("Open STEP...")
        open_action.triggered.connect(self.on_open_step)

        ## Define 3D view
        self.viewer = Viewer(self)
        self.viewer.right_clicked.connect(self.on_viewer_menu)
        self.setCentralWidget(self.viewer)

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

        ## Panel holding button
        panel = QWidget()
        pbutton = QPushButton("Placeholder button")
        layout = QVBoxLayout(panel)
        layout.addWidget(self.tree)
        layout.addWidget(pbutton)

        dock = QDockWidget("Object Tree", self)
        dock.setWidget(panel)
        self.addDockWidget(Qt.LeftDockWidgetArea, dock)

        ## Initial values
        self.pending_child = None
        self.bodies = []
        self.ground_body = None
        self.ground_trihedron = None

    def on_viewer_menu(self, pos):
        ctx = self.display.Context
        if not ctx.HasDetected():
            return
        face = topods.Face(ctx.DetectedShape())
        body = self.find_body(face)
        print("right-clicked a face on", body.name if body else "?") 
       
        menu = QMenu(self)

        # Rotation Axis Selector
        set_rotation = menu.addAction("Set Rotation Axis")
        set_rotation.triggered.connect(lambda: self.set_rotation(body, face))

        # Make Ground/Inertial Selector
        if body is not None:
            make_ground = menu.addAction("Set as Ground")
            make_ground.triggered.connect(lambda: self.make_ground(body))

        menu.exec_(self.viewer.mapToGlobal(pos))

    def show_ground_frame(self, frame):
        ctx = self.display.Context
        if self.ground_trihedron is not None:
            ctx.Remove(self.ground_trihedron, False)
        trihedron = AIS_Trihedron(Geom_Axis2Placement(frame))
        trihedron.SetSize(50)
        ctx.Display(trihedron, True)
        ctx.Deactivate(trihedron)
        self.ground_trihedron = trihedron

    def set_bold(self, item, bold):
        font = item.font(0)
        font.setBold(bold)
        item.setFont(0, font)

    def set_rotation(self, body, face):
        pass

    def make_ground(self, body):
        body.parent = None
        self.ground_body = body
        self.rebuild_tree()
        cog = self.centre_of_g(body)
        frame = gp_Ax2(cog, gp_Dir(0,0,1), gp_Dir(1,0,0))
        self.show_ground_frame(frame)

    def on_tree_click(self, item, column):

        ## Handles setting parent functionality
        if self.pending_child is not None:
            new_parent = item.data(0, Qt.UserRole)
            if new_parent is not None:
                self.set_parent(self.pending_child, new_parent)
            self.pending_child = None
            return
        
        body = item.data(0, Qt.UserRole)
        if body is None or body.ais is None:
            return
        ctx = self.display.Context
        ctx.ClearSelected(False)
        ctx.SetSelected(body.ais,True)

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
        body = item.data(0, Qt.UserRole)
        if body is not None and column == 0:
            body.name = item.text(0)

    def on_click_rename(self, item):
        item.setFlags(item.flags() | Qt.ItemIsEditable)
        self.tree.editItem(item,0)

    def start_set_parent(self, body):
        self.pending_child = body
        print("Click new parent for", body.name)

    def set_parent(self, body, new_parent):
        if body is self.ground_body:
            print("The ground body can't have a parent")
            return
        p = new_parent
        while p is not None:
            if p is body:
                print("Can't parent a body to itself or its own child")
                return
            p = p.parent
        body.parent = new_parent
        self.rebuild_tree()

    def take_item(self,item):
        old_parent = item.parent()
        if old_parent is None:
            index = self.tree.indexOfTopLevelItem(item)
            self.tree.takeTopLevelItem(index)
        else:
            old_parent.removeChild(item)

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

    def rebuild_tree(self):
        self.tree.clear()
        if self.ground_body is not None:
            self.add_body_item(self.ground_body)
        for body in self.bodies:
            if body.parent is None and body is not self.ground_body:
                self.add_body_item(body)
        self.tree.expandAll()

    def add_body_item(self, body):
        item = QTreeWidgetItem([body.name, self.parent_text(body)])
        item.setData(0, Qt.UserRole, body)
        body.item = item
        self.tree.addTopLevelItem(item)
        if body is self.ground_body:
            self.set_bold(item, True)
        for child in self.children_of(body):
            self.add_body_item(child)

    def hide_body(self, body):
        if body.ais is not None:
            self.display.Context.Erase(body.ais, True)

    def show_body(self, body):
        if body.ais is not None:
            self.display.Context.Display(body.ais, True)

    def delete_body(self, body):
        for child in self.children_of(body):
            child.parent = None
        if body.ais is not None:
            self.display.Context.Remove(body.ais, True)
        self.bodies.remove(body)

        if body is self.ground_body:
            self.ground_body = None
            if self.ground_trihedron is not None:
                self.display.Context.Remove(self.ground_trihedron, True)
                self.ground_trihedron = None
        
        if self.pending_child is body:
            self.pending_child = None
        self.rebuild_tree()

    ## Body finder (for face selection)
    def find_body(self,face):
        for body in self.bodies:
            exp = TopExp_Explorer(body.shape, TopAbs_FACE)
            while exp.More():
                if exp.Current().IsSame(face):
                    return body
                exp.Next()
        return None

    ## STEP Loading sequence
    def load_step(self,path):
        self.ground_body = None
        self.display.EraseAll()
        self.bodies = []
        for name, shape in read_step_bodies(path):
            body = Body(name or "Unnamed")
            body.shape = shape
            body.ais = self.display.DisplayShape(shape, update = False)[0]
            self.bodies.append(body)
        self.rebuild_tree()
        self.display.FitAll()
        self.display.SetSelectionModeFace()

    ## STEP file browser
    def on_open_step(self):
        path, _ = QFileDialog.getOpenFileName(self, "Open Step file", "", "STEP files (*.step *.stp)")
        if not path:
            return
        self.load_step(path)

    ## STEP face selector
    def on_face_selected(self,shapes,*args):
        if not shapes:
            return
        for shape in shapes:
            face = topods.Face(shape)
            surf = BRepAdaptor_Surface(face)
            kind = surf.GetType()
            if kind == GeomAbs_Plane:
                print("plane")
            elif kind == GeomAbs_Cylinder:
                print("cylinder, radius",surf.Cylinder().Radius())
            else:
                print("other surface type")

            body = self.find_body(face)
            if body is not None:
                print("on body:", body.name)
                self.tree.setCurrentItem(body.item)

    ## Centre of Gravity helper
    def centre_of_g(self, body):
        props = GProp_GProps()
        brepgprop.VolumeProperties(body.shape, props)
        return props.CentreOfMass() #gp_Pnt
    
class Body:
    def __init__(self,name):
        self.name = name
        self.shape = None
        self.ais = None
        self.item = None
        self.parent = None



app = QApplication(sys.argv)
window = MainWindow()
window.show()
window.viewer.InitDriver()
window.display = window.viewer._display
window.display.register_select_callback(window.on_face_selected)
window.load_step(path)
app.exec_()