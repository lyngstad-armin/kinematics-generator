"""Small RK4 simulator to watch gravity act on current kinematic chain"""
import numpy as np
import symengine as se

G = 9.81

def gravity_forces(dyn,gravity,g=G):
    """F* = B^T F where F = {mg;0} for every body with mass
    gravity is (axis, sign) in the inertial frame, or None
    """
    massed = [f for f in dyn.chain.frames if f.has_mass]
    F = se.zeros(6*len(massed), 1)
    if gravity is not None:
        axis, sign = gravity
        for row, f in enumerate(massed):
            F[6 * row + axis - 1] = sign * g * f.mass
    return dyn.B.T * F

class Simulator:
    def __init__(self,dyn,gravity,g=G,damping=0.0):
        self.n = len(dyn.q)
        args = list(dyn.q) + list(dyn.qd)
        self.M_f = se.Lambdify(args, dyn.M_star)
        self.N_f = se.Lambdify(args, dyn.N_star)
        self.F_f = se.Lambdify(args, gravity_forces(dyn,gravity,g))
        self.damping = damping
        self.limits = [getattr(dyn.chain.frames[k], "limits", None) for k in dyn.chain.coord_frame]

    def accel(self, q, qd, tau= None):
        x = np.concatenate([q,qd])
        M = np.array(self.M_f(x), dtype=float).reshape(self.n,self.n)
        N = np.array(self.N_f(x), dtype=float).reshape(self.n,self.n)
        F = np.array(self.F_f(x), dtype=float).reshape(self.n)
        rhs = F - N @ qd - self.damping * qd
        if tau is not None:
            rhs = rhs + tau
        return np.linalg.solve(M, rhs)

    def step(self, q, qd, dt, tau = None):
        """
        One RK4 step of full state
        """
        def f(q,qd):
            return qd, self.accel(q,qd,tau)
        k1q, k1v = f(q, qd)
        k2q, k2v = f(q + dt / 2 * k1q, qd + dt / 2 * k1v)
        k3q, k3v = f(q + dt / 2 * k2q, qd + dt / 2 * k2v)
        k4q, k4v = f(q + dt * k3q, qd + dt * k3v)
        q_new = q + dt / 6 * (k1q + 2 * k2q + 2 * k3q + k4q)
        qd_new = qd + dt / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
        return q_new, qd_new

    def mass_matrix(self, q):
        x = np.concatenate([q, np.zeros(self.n)])
        return np.array(self.M_f(x), dtype=float).reshape(self.n,self.n)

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