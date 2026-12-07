import numpy as np

class JointDamping:
    def __init__(self,c):
        self.c = np.asarray(c, dtype=float)

    def generalized_force(self,q,qd,t):
        return -self.c * qd

class Servo:
    def __init__(self, n, i, k, c):
        self.n, self.i, self.k, self.c = n, i, k, c
        self.target = None

    def generalized_force(self, q, qd, t):
        tau = np.zeros(self.n)
        if self.target is not None:
            tau[self.i] = self.k * (self.target - q[self.i]) - self.c * qd[self.i]
        return tau