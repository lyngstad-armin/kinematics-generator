import symengine as se
from .joints import revolute_E, prismatic_E, psi_revolute, psi_prismatic
from .lie import rot, inv_E, Ad, ad, transmute, Lambda

class Frame:
    def __init__(self, name, parent, E0, joint=None, axis=None, s= None, rotation="post", mass = None, inertia = None):
        self.name = name
        self.parent = parent
        self.E0 = E0
        self.joint = joint
        self.axis = axis
        self.s = s
        self.rotation = rotation
        self.mass = mass
        self.inertia = inertia
        self.has_mass = mass is not None

class Chain:
    def __init__(self,frames):
        self.frames = frames
        self.q = []
        self.coord_frame = []
        for k,f in enumerate(frames):
            assert f.parent is None or f.parent < k, "Parents must come before children"
            if f.joint is not None:
                self.q.append(se.Symbol(f"q{len(self.q) + 1}"))
                self.coord_frame.append(k)
        self._build()

    def _build(self):
        self.E_rel, self.E_abs, self.psi, self.Ad_parent = [], [], [], []
        qi = 0
        for f in self.frames:
            if f.joint == "revolute":
                E = revolute_E(f.E0,f.axis, f.s, self.q[qi])
                psi = psi_revolute(f.axis, f.s)
                qi += 1
            elif f.joint == "prismatic":
                E = prismatic_E(f.E0, f.axis, self.q[qi], f.rotation)
                psi = psi_prismatic(f.axis, f.rotation, rot(f.E0))
                qi += 1
            else:
                E, psi = f.E0, None
            parent_E = se.eye(4) if f.parent is None else self.E_abs[f.parent]
            self.E_rel.append(E)
            self.E_abs.append(parent_E*E)
            self.psi.append(psi)
            self.Ad_parent.append(Ad(inv_E(E)))

    def Ad_between(self, a ,k):
        """
        [Ad_(a<-k)] by walk up from a. None if k isn't on a's path to root
        """
        M = se.eye(6)
        current = a
        while current != k:
            if current is None:
                return None
            M = M * self.Ad_parent[current]
            current = self.frames[current].parent
        return M

    def B(self):
        massed = [a for a, f in enumerate(self.frames) if f.has_mass]
        B = se.zeros(6* len(massed), len(self.q))
        for row, a in enumerate(massed):
            T = transmute(rot(self.E_abs[a]))
            for col, k in enumerate(self.coord_frame):
                Ad_ak = self.Ad_between(a,k)
                if Ad_ak is None:
                    continue
                block = T * Ad_ak * self.psi[k]
                for i in range(6):
                    B[6 * row + i, col] = block[i]
        return B

    def twist(self, a ,qd):
        """
        Omega^a = sum over k on a's path of Ad(a<-k) Psi(k) q(k)
        """
        Om = se.zeros(6,1)
        for col, k in enumerate(self.coord_frame):
            Ad_ak = self.Ad_between(a,k)
            if Ad_ak is not None:
                Om = Om + Ad_ak * self.psi[k] * qd[col]
        return Om

    def B_dot(self, qd):
        """
        Bdot[a, k] = T(a) (Lambda(a) Ad Psi(k) + Ad ad Omega(k) Psi(k))
        The Ad Psidot(k) term is zero: Psi is constant for the current joint types
        """
        massed = [a for a, f in enumerate(self.frames) if f.has_mass]
        twists = [self.twist(a, qd) for a in range(len(self.frames))]
        Bd = se.zeros(6*len(massed), len(self.q))
        for row, a in enumerate(massed):
            T = transmute(rot(self.E_abs[a]))
            Lam = Lambda(twists[a])
            for col, k in enumerate(self.coord_frame):
                Ad_ak = self.Ad_between(a, k)
                if Ad_ak is None:
                    continue
                block = T * (Lam * Ad_ak * self.psi[k] + Ad_ak * ad(twists[k]) * self.psi[k])
                for i in range(6):
                    Bd[6 * row + i, col] = block[i]
        return Bd
