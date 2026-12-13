import numpy as np

BASE = dict(radius = 161.5, fleet_deg = 36.06 / 2, offset_deg = -30.0)
TOP = dict(radius = 108, fleet_deg = 32.3/2, offset_deg = 30.0)
HEIGHT = 166.9
STEPS_PER_MM = 96
STROKE = 60.0
BELOW_HOME = 1.0

def joint_ring(radius, fleet_deg, offset_deg):
    angles = []
    for i in range(6):
        centre = offset_deg + 120 * ((i+1) // 2)
        side = 1 if i % 2 == 0 else -1
        angles.append(np.radians(centre + side * fleet_deg))
    angles = np.array(angles)
    return np.column_stack([radius * np.cos(angles), radius * np.sin(angles), np.zeros(6)])

def rotation(r1, r2, r3):
    c1, s1, c2, s2, c3, s3 = np.cos(r1), np.sin(r1), np.cos(r2), np.sin(r2), np.cos(r3), np.sin(r3)
    Rx = np.array([[1, 0, 0], [0, c1, -s1], [0, s1, c1]])
    Ry = np.array([[c2, 0, s2], [0, 1, 0], [-s2, 0, c2]])
    Rz = np.array([[c3, -s3, 0], [s3, c3, 0], [0, 0, 1]])
    return Rx @ Ry @ Rz

class Geometry:
    n_actuators = 6
    steps_per_unit = STEPS_PER_MM

    def __init__(self,base=BASE, top=TOP, height=HEIGHT):
        self.top = joint_ring(**top)
        self.base = np.roll(joint_ring(**base), -1, axis=0)
        self.height = height
        home = self.legs(np.zeros(6))
        self.limits = (home - BELOW_HOME, home + STROKE)

    def top_joints(self,pose):
        R = rotation(*pose[3:6])
        centre = np.array([pose[0], pose[1], pose[2] + self.height])
        return self.top @ R.T + centre

    def actuators(self,pose):
        return self.legs(pose)
    
    def legs(self, pose):
        return np.linalg.norm(self.top_joints(pose) - self.base, axis=1)

    def pose(self, legs, guess=np.zeros(6), tol=1e-9, max_iter = 20):
        x = np.array(guess, float)
        target = np.asarray(legs,float)
        step = np.array([1e-4,1e-4,1e-4,1e-6,1e-6,1e-6])
        for _ in range(max_iter):
            error = self.legs(x) - target
            if np.max(np.abs(error)) < tol:
                break
            J = np.column_stack([(self.legs(x + np.eye(6)[k] * step[k]) - target - error)/step[k] for k in range(6)])
            x = x - np.linalg.solve(J,error)
        return x, float(np.max(np.abs(self.legs(x) - target)))

    def beyond_limits(self, actuators):
        low, high = self.limits
        actuators = np.asarray(actuators, dtype=float)
        return np.minimum(actuators - low, 0) + np.maximum(actuators - high, 0)
        

    
