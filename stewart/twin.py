import numpy as np
from stewart.geometry import rotation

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
    