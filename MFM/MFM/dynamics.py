import symengine as se
from .lie import rot, skew
from .joints import unit

def mass_matrix(chain):
    massed = [f for f in chain.frames if f.has_mass]
    M = se.zeros(6 * len(massed), 6*len(massed))
    for row, f in enumerate(massed):
        b = 6 * row
        for i in range(3):
            M[b+i,b+i] = f.mass
            for j in range(3):
                M[b+3+i,b+3+j] = f.inertia[i,j]
    return M

def angular_velocities(chain,qd):
    omegas = []
    col = 0
    for k,f in enumerate(chain.frames):
        parent_w = se.zeros(3,1) if f.parent is None else omegas[f.parent]
        w = rot(chain.E_rel[k]).T * parent_w
        if f.joint == "revolute":
            w = w + unit(f.axis) * qd[col]
        if f.joint is not None:
            col += 1
        omegas.append(w)
    return omegas

def D_matrix(chain, qd):
    omegas = angular_velocities(chain,qd)
    massed = [a for a, f in enumerate(chain.frames) if f.has_mass]
    D = se.zeros(6*len(massed), 6*len(massed))
    for row , a in enumerate(massed):
        b = 6 * row
        W = skew(omegas[a])
        for i in range(3):
            for j in range(3):
                D[b + 3+ i, b+ 3 + j] = W[i,j]
    return D

class Dynamics:
    def __init__(self,chain):
        self.chain = chain
        self.q = chain.q
        self.qd = [se.Symbol(f"qd{i+1}") for i in range(len(self.q))]
        self.B = chain.B()
        self.B_dot = chain.B_dot(self.qd)
        self.M = mass_matrix(chain)
        self.D = D_matrix(chain, self.qd)
        self.M_star = self.B.T * self.M * self.B
        self.N_star = self.B.T * (self.M * self.B_dot + self.D * self.M * self.B)
        