# What both apps show: bodies, locations, appearance. No editing in here
import math
from OCC.Core.gp import gp_Trsf, gp_Vec, gp_Ax2
from OCC.Core.TopLoc import TopLoc_Location
from OCC.Core.GProp import GProp_GProps
from OCC.Core.BRepGProp import brepgprop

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