import numpy as np
from MFM.simulate import Simulator
from MFM.loader import chain_from_dict
from MFM.dynamics import Dynamics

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
        self.recorder = Recorder()

    def step(self):
        self.recorder.maybe_record(self.t,self.systems)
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

class Recorder:
    def __init__(self,interval=0.01):
        self.interval = interval
        self.t = []
        self.samples = []

    def maybe_record(self,t,systems):
        if t + 1e-9 < len(self.t) * self.interval:
            return
        self.t.append(t)
        self.samples.append([(s.q.copy(), s.qd.copy(), s.forces(s.q, s.qd, t)) for s in systems])

    def series(self,system, what, start=0):
        column = {"q":0, "qd":1, "tau":2}[what]
        return np.array(self.t[start:]), np.array([sample[system][column] for sample in self.samples[start:]])

    def index_at(self,time):
        return max(0, min(len(self.t) -1, int(time / self.interval + 1e-9)))

def engine_from_scene(scene, dt=1e-3):
    data, order = scene.kinematics_dict()
    chain, gravity = chain_from_dict(data)
    dyn = Dynamics(chain)
    q0 = scene.pose_to_q(order, chain.coord_frame)
    system = ChainSystem(dyn, gravity, q0)
    system.dyn = dyn
    system.order = order
    engine = Engine(dt)
    engine.systems.append(system)
    return engine, system
