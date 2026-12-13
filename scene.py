# What both apps show: bodies, locations, appearance. No editing in here
import math
from OCC.Core.gp import gp_Trsf, gp_Vec, gp_Ax2, gp_Ax1
from OCC.Core.TopLoc import TopLoc_Location
from OCC.Core.GProp import GProp_GProps
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.AIS import AIS_Trihedron
from OCC.Core.Geom import Geom_Axis2Placement
from OCC.Core.Prs3d import (Prs3d_DatumParts_XAxis, Prs3d_DatumParts_YAxis, Prs3d_DatumParts_ZAxis,
                            Prs3d_DatumParts_XArrow, Prs3d_DatumParts_YArrow, Prs3d_DatumParts_ZArrow,
                            Prs3d_DatumParts_Origin, Prs3d_DM_Shaded)
from OCC.Core.TCollection import TCollection_ExtendedString
from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCC.Core.Graphic3d import Graphic3d_MaterialAspect, Graphic3d_NOM_PLASTIC, Graphic3d_ZLayerId_Topmost
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeCone
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Fuse

from preferences import AXIS_COLORS
from model import Body, Joint, dir_to_list, pnt_to_list, list_to_dir, list_to_pnt, dot, aligned_axis
from step_io import read_step_bodies, read_kin

import os, tempfile

class Scene:
    def __init__(self, prefs):
        self.prefs = prefs
        self.display = None
        self.bodies = []
        self.ground_body = None
        self.gravity = None
        self.gravity_ais = None
        self.step_bytes = None
        self.show_frames = True
        self.show_axes = True
        self.show_gravity = True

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

    ## Children of
    def children_of(self, body):
        return [b for b in self.bodies if b.parent is body]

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

    ## Place body directly in the world
    def set_world_trsf(self, body, world):
        body.world_trsf = world
        location = TopLoc_Location(world)
        ctx = self.display.Context
        if body.ais is not None:
            ctx.SetLocation(body.ais, location)
        if body.frame_ais is not None:
            ctx.SetLocation(body.frame_ais, location)
            
    ## Update body positions
    def update_positions(self):
        for body in self.bodies:
            if body.parent is None:
                self.place_body(body, gp_Trsf())
        self.display.Context.UpdateCurrentViewer()

    ## Build body frame
    def body_frame(self, body):
        origin = body.origin if body.massless else body.cog
        return gp_Ax2(origin, body.frame_z, body.frame_x)

    ## Compute Body Properties
    def compute_properties(self, body):
        props = GProp_GProps()
        brepgprop.VolumeProperties(body.shape,props)
        body.volume = props.Mass()
        body.cog = props.CentreOfMass()
        body.inertia = props.MatrixOfInertia()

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

    ## Draw gravity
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

    ## Refresh visibility
    def refresh_visibility(self):
        for body in self.bodies:
            self.set_shown(body.frame_ais, body.visible and self.show_frames)
            self.set_shown(body.axis_ais, body.visible and self.show_axes)
        self.set_shown(self.gravity_ais, self.show_gravity)
        self.display.Context.UpdateCurrentViewer()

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

    ## Remove a body from the model and the display
    def remove_body(self, body):
        ctx = self.display.Context
        ctx.ClearSelected(False)

        for child in self.children_of(body):
            child.parent = None
        if body.ais is not None:
            ctx.Remove(body.ais, True)
        self.bodies.remove(body)

        if body.axis_ais is not None:
            ctx.Remove(body.axis_ais, True)

        if body.frame_ais is not None:
            ctx.Remove(body.frame_ais, True)

        if body is self.ground_body:
            self.ground_body = None
            self.gravity = None
            self.draw_gravity()

        ctx.UpdateCurrentViewer()
        self.display.View.Redraw()

    ## Empty the scene
    def clear(self):
        self.display.Context.RemoveAll(False)
        self.bodies = []
        self.ground_body = None
        self.gravity = None
        self.gravity_ais = None

    ## Load STEP file
    def load_step(self, path):
        parts = read_step_bodies(path)
        self.clear()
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

    ## Apply a saved project to the loaded model. Returns warnings for the app to show.
    def apply_project(self, data):
        warnings = []

        saved_indices = {bd["index"] for bd in data["bodies"]}
        for body in list(self.bodies):
            if body.index not in saved_indices:
                self.remove_body(body)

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
                warnings.append(f"Warning: saved body {bd['index']} ({bd['source_name']}) doesn't match the model")
                continue
            body.name = bd["name"]
            body.density = bd["density"]
            body.frame_z = list_to_dir(bd["frame_z"])
            body.frame_x = list_to_dir(bd["frame_x"])
            j = bd["joint"]
            if j is not None:
                axis = gp_Ax1(list_to_pnt(j["point"]), list_to_dir(j["direction"]))
                body.joint = Joint(j["kind"], axis)
                body.joint.min, body.joint.max = j["min"], j["max"]
                body.joint.limited = j.get("limited", True)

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
        self.update_positions()
        return warnings

    ## Open a .kin project: load its STEP model, then apply the saved setup. Returns warnings.
    def open_project(self, path):
        data, step_bytes = read_kin(path)
        fd, tmp_path = tempfile.mkstemp(suffix=".step")     # the STEP reader needs a real file
        with os.fdopen(fd, "wb") as f:
            f.write(step_bytes)
        try:
            self.load_step(tmp_path)
        finally:
            os.remove(tmp_path)
        return self.apply_project(data)

    ## Redraw all
    def redraw_all(self):
        for body in self.bodies:
            if body.ais is not None:
                self.style_body(body)
            self.draw_body_frame(body)
            self.draw_joint_axis(body)
        self.draw_gravity()
        self.update_positions()
        self.display.Context.UpdateCurrentViewer()

    def set_view_flag(self,flag,on):
        setattr(self,flag,on)
        self.refresh_visibility()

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
            aligned = aligned_axis(jt.axis.Direction(), self.body_frame(body))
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

    ## Pack kinematics to dict
    def kinematics_dict(self):
        if self.ground_body is None:
                    raise ValueError("Set a ground body first")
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

    def pose_to_q(self, order, coord_frame):
        return [order[k].joint.to_q() for k in coord_frame]

    def q_to_pose(self, order, coord_frame, q):
        for i, k in enumerate(coord_frame):
            order[k].joint.set_from_q(q[i])
        self.update_positions()
