import numpy as np
from MFM.simulate import Simulator

class ChainSystem:
    def __init__(self, dyn, gravity, q0, qd0=None):
        self.sim = Simulator(dyn, gravity)
        self.n = self.sim.n
        self.q = np.array(q0, dtype=float)
        self.qd = np.zeros(self.n) if qd0 is None else np.array(qd0, dtype=float)
        self.elements = []

    def forces(self,q,qd,t):
        tau = np.zeros(self.n)
        for element in self.elements:
            tau += element.generalized_force(q,qd,t)
        return tau

    def step(self, dt, t=0.0):
        tau = (lambda q, qd: self.forces(q,qd,t)) if self.elements else None
        self.q, self.qd = self.sim.step(self.q, self.qd, dt, tau)
        self.q, self.qd = self.sim.apply_limits(self.q, self.qd)

class Engine:
    def __init__(self, dt=1e-3):
        self.dt = dt
        self.t = 0.0
        self.systems = []
        self.couplings = []
        self.leftover = 0.0

    def step(self):
        for system in self.systems:
            system.step(self.dt, self.t)
        self.t += self.dt

    def advance(self,duration):
        self.leftover += duration
        steps = int(self.leftover / self.dt + 1e-9)
        self.leftover -= steps * self.dt
        for _ in range(steps):
            self.step()
        return steps