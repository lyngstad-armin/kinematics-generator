"""Small RK4 simulator to watch gravity act on current kinematic chain"""
import numpy as np
from MFM.numeric import NumericModel, G

class Simulator:
    def __init__(self,dyn,gravity,g = G,damping=0.0):
        self.model = NumericModel(dyn,gravity,g)
        self.n = self.model.n
        self.damping = damping
        self.limits = self.model.limits

    def accel(self, q, qd, tau= None):
        return self.model.accel(q,qd,tau,self.damping)

    def mass_matrix(self,q):
        return self.model.mass_matrix(q)

    def step(self, q, qd, dt, tau = None):
        """
        One RK4 step of full state
        """
        def f(q,qd):
            t = tau(q,qd) if callable(tau) else tau
            return qd, self.accel(q,qd,t)
        
        k1q, k1v = f(q, qd)
        k2q, k2v = f(q + dt / 2 * k1q, qd + dt / 2 * k1v)
        k3q, k3v = f(q + dt / 2 * k2q, qd + dt / 2 * k2v)
        k4q, k4v = f(q + dt * k3q, qd + dt * k3v)
        q_new = q + dt / 6 * (k1q + 2 * k2q + 2 * k3q + k4q)
        qd_new = qd + dt / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
        return q_new, qd_new

    def apply_limits(self,q,qd):
        """ Hard stops for joint limits"""
        q, qd = q.copy(), qd.copy()
        for i, lim in enumerate(self.limits):
            if lim is None:
                continue
            lo, hi = lim
            moving_into = (q[i] <= lo and qd[i] < 0) or (q[i] >= hi and qd[i] > 0)
            q[i] = min(max(q[i], lo), hi)
            if moving_into:
                Minv = np.linalg.inv(self.mass_matrix(q))
                qd = qd - Minv[:, i] * (qd[i] / Minv[i,i])
                qd[i] = 0.0
        return q, qd