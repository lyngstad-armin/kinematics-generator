from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Trsf
import math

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

## Check if axis is aligned with frame (only inertial for now)
def aligned_axis( d, frame, tol=1e-6):
    components = [d.Dot(frame.XDirection()), d.Dot(frame.YDirection()), d.Dot(frame.Direction())]
    for i, c in enumerate(components, start = 1):
        if abs(abs(c) -1) < tol:
            return i, (1 if c > 0 else -1)
    return None

# 4x4 Transform to an OCCT gp_trsf
def matrix_to_trsf(m):
    t = gp_Trsf()
    t.SetValues(float(m[0][0]), float(m[0][1]), float(m[0][2]), float(m[0][3]),
                float(m[1][0]), float(m[1][1]), float(m[1][2]), float(m[1][3]),
                float(m[2][0]), float(m[2][1]), float(m[2][2]), float(m[2][3]))
    return t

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

    def to_q(self, value = None):
        v = self.value if value is None else value
        return math.radians(v) if self.kind == "revolute" else v * 1e-3

    def set_from_q(self,q):
        if self.kind == "revolute":
            deg = math.degrees(q)
            self.value = deg if self.limited else (deg + 180) % 360 - 180
        else:
            self.value = q * 1e3