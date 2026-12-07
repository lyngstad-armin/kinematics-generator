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

class NumericModel:
    def __init__(self,dyn,gravity, g=G):
        self.n = len(dyn.q)
        args = list(dyn.q) + list(dyn.qd)
        self.M_f = se.Lambdify(args, dyn.M_star)
        self.N_f = se.Lambdify(args, dyn.N_star)
        self.F_f = se.Lambdify(args, gravity_forces(dyn, gravity, g))
        self.limits = [getattr(dyn.chain.frames[k], "limits", None) for k in dyn.chain.coord_frame]

    def evaluate(self,q,qd):
        x = np.concatenate([q,qd])
        M = np.array(self.M_f(x), dtype=float).reshape(self.n,self.n)
        N = np.array(self.N_f(x), dtype=float).reshape(self.n,self.n)
        F = np.array(self.F_f(x), dtype=float).reshape(self.n)
        return M, N, F

    def mass_matrix(self, q):
        x = np.concatenate([q, np.zeros(self.n)])
        return np.array(self.M_f(x), dtype=float).reshape(self.n,self.n)

    def accel(self,q,qd,tau=None,damping=0.0):
        M,N,F = self.evaluate(q,qd)
        rhs = F - N @ qd - damping * qd
        if tau is not None:
            rhs = rhs + tau
        return np.linalg.solve(M, rhs)

    def inverse_dynamics(self, q, qd, qdd):
        M, N, F = self.evaluate(q, qd)
        return M @ qdd + N @ qd - F