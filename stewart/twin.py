import numpy as np
from stewart.geometry import rotation

NEAR_TOP = 3.0

def rigid(R=np.eye(3), p = np.zeros(3)):
    "4x4 Transform"
    transform = np.eye(4)
    transform[:3, :3] = R
    transform[:3, 3] = p
    return transform

def apply(transform, point):
    return transform[:3, :3] @ point + transform[:3, 3]

def smallest_rotation(u, v):
    u = u / np.linalg.norm(u)
    v = v / np.linalg.norm(v)
    axis = np.cross(u, v)
    sin = np.linalg.norm(axis)
    cos = np.dot(u,v)
    if sin < 1e-12:
        return np.eye(3)
    k = np.array([[0, -axis[2], axis[1]],
                  [axis[2], 0, -axis[0]],
                  [-axis[1], axis[0], 0]])
    return np.eye(3) + k + k @ k * (1 - cos) / sin ** 2

def cad_frame(turn_deg, base_height):
    y_up_to_z_up = np.array([[1,0,0],
                             [0,0,-1],
                             [0,1,0]])
    turn = rotation(0,0, np.radians(turn_deg))
    return rigid(turn @ y_up_to_z_up, [0,0,-base_height])


class Twin:
    def __init__(self,base_joints,top_joints,frame):
        self.base_joints = np.asarray(base_joints, dtype=float)
        self.top_joints = np.asarray(top_joints,dtype=float)
        self.frame = frame
        self.centre = np.array([0.0,0.0, self.top_joints[:, 2].mean()])
        self.home_legs = self.top_joints - self.base_joints
        self.home_lengths = np.linalg.norm(self.home_legs, axis= 1)

    def top_motion(self,pose):
        R = rotation(*pose[3:6])
        return rigid(R, self.centre + pose[:3] - R @ self.centre)

    def transforms(self, pose):
        pose = np.asarray(pose, dtype=float)
        top = self.top_motion(pose)
        housings, rods = [] ,[]
        for leg in range(len(self.base_joints)):
            base = self.base_joints[leg]
            new_leg = apply(top, self.top_joints[leg]) - base
            new_length = np.linalg.norm(new_leg)
            turn = smallest_rotation(self.home_legs[leg], new_leg)
            housing = rigid(turn, base - turn @ base)
            slide = rigid(p=new_leg / new_length * (new_length - self.home_lengths[leg]))
            housings.append(housing @ self.frame)
            rods.append(slide @ housing @ self.frame)
        return {"base": self.frame, "top": top @ self.frame, "housings": housings, "rods": rods}

def distinct(points, decimals = 2):
    points = np.asarray(points, dtype=float)
    _, first = np.unique(np.round(points, decimals), axis = 0 , return_index = True)
    return points[np.sort(first)]

def nearest(points,target):
    distances = np.linalg.norm(points - target, axis=1)
    return int(np.argmin(distances)), float(distances.min())

def build_twin(sphere_centres, geometry, turn_deg, tolerance = 10.0):
    upright = cad_frame(turn_deg, base_height =0.0)
    centres = [np.array([apply(upright,p) for p in distinct(points)]) if len(points) else np.zeros((0,3)) for points in sphere_centres]
    plates = [body for body, points in enumerate(centres) if len(points) >= 3]
    legs = [body for body, points in enumerate(centres) if len(points) == 1]
    if len(plates) != 2:
        raise ValueError(f"Expected 2 bodies with the six balls, found {len(plates)}")
    base, top = sorted(plates, key=lambda body: centres[body][:, 2].mean())
    base_height = centres[base][:, 2].mean()
    frame = cad_frame(turn_deg, base_height)
    lift = np.array([0.0,0.0,base_height])

    roles = {base: ("base",), top : ("top",)}
    joints = {}
    expected = {"housing": geometry.base, "rod": geometry.top_joints(np.zeros(6))}
    for kind, plate in (("housing", base), ("rod", top)):
        height = centres[plate][:, 2].mean()
        bodies = [body for body in legs if abs(centres[body][0, 2] - height) < tolerance]
        points = np.array([centres[body][0] - lift for body in bodies])
        joints[kind] = np.zeros((len(expected[kind]), 3))
        for leg, target in enumerate(expected[kind]):
            if len(points) == 0:
                raise ValueError(f"No {kind} found for leg {leg+1}")
            pick, distance = nearest(points,target)
            if distance > tolerance:
                raise ValueError(f"No {kind} near leg {leg+1}: the closest is {distance:.1f} mm away")
            roles[bodies[pick]] = (kind, leg)
            joints[kind][leg] = points[pick]
    return Twin(joints["housing"], joints["rod"], frame), roles

def transform_of(drawn, role):
    if role[0] in ("base", "top"):
        return drawn[role[0]]
    return drawn[role[0] + "s"][role[1]]

def leg_states(geometry, pose, near_top=NEAR_TOP):
    legs = geometry.actuators(pose)
    past = geometry.beyond_limits(legs) != 0
    near = legs > geometry.limits[1] - near_top
    return ["past" if past[leg] else "near" if near[leg] else "ok" for leg in range(len(legs))]