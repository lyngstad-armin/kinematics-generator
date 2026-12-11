import math
import random
import symengine as se
from test_lie import assert_close, random_E
from test_chain import random_chain, random_inertia
from MFM.lie import make_E, mat_diff
from MFM.chain import Frame, Chain
from MFM.dynamics import Dynamics, angular_velocities


## ---------------- Helpers ----------------

def random_values(q, qd):
    """Random numbers for every q and q' symbol."""
    values = {qk: random.uniform(-3, 3) for qk in q}
    values.update({qdk: random.uniform(-2, 2) for qdk in qd})
    return values


def assert_number(a, b, tol=1e-9):
    assert abs(float(a) - float(b)) < tol


def check_lagrange(dyn):
    """From Lagrange with K = 1/2 q'^T M* q':  N* q' = M*' q' - dK/dq."""
    qd = se.Matrix(dyn.qd)

    lhs = dyn.N_star * qd

    M_star_dot = se.zeros(*dyn.M_star.shape)
    for qk, qdk in zip(dyn.q, dyn.qd):
        M_star_dot = M_star_dot + mat_diff(dyn.M_star, qk) * qdk
    dK_dq = se.Matrix([(qd.T * mat_diff(dyn.M_star, qk) * qd)[0, 0] / 2 for qk in dyn.q])
    rhs = M_star_dot * qd - dK_dq

    values = random_values(dyn.q, dyn.qd)
    assert_close(lhs.subs(values), rhs.subs(values), tol=1e-8)


## ---------------- Consistency tests (random chains) ----------------

def test_M_star_is_symmetric():
    dyn = Dynamics(random_chain(3))
    M_star = dyn.M_star.subs(random_values(dyn.q, dyn.qd))
    assert_close(M_star, M_star.T, tol=1e-9)


def test_omega_recursion_matches_twist():
    """The SO(3) recursion must give the same omega as the angular half of the full twist."""
    chain = random_chain(4)
    qd = [se.Symbol(f"qd{i + 1}") for i in range(len(chain.q))]
    omegas = angular_velocities(chain, qd)
    values = random_values(chain.q, qd)
    for a in range(len(chain.frames)):
        twist = chain.twist(a, qd)
        w_from_twist = se.Matrix([twist[3], twist[4], twist[5]])
        assert_close(omegas[a].subs(values), w_from_twist.subs(values), tol=1e-9)


def test_N_star_matches_lagrange():
    check_lagrange(Dynamics(random_chain(3)))


def test_gyroscopic_chain_matches_lagrange():
    """Two non-parallel revolute joints ahead of a body with mass, so the
    gyroscopic term in D is exercised every run (random chains only sometimes do)."""
    frames = [
        Frame(name="yaw", parent=None, E0=random_E(),
              joint="revolute", axis=(3, 1),
              s=se.Matrix([random.uniform(-1, 1) for _ in range(3)]),
              mass=random.uniform(0.5, 2.0), inertia=random_inertia()),
        Frame(name="pitch", parent=0, E0=random_E(),
              joint="revolute", axis=(1, 1),
              s=se.Matrix([random.uniform(-1, 1) for _ in range(3)]),
              mass=random.uniform(0.5, 2.0), inertia=random_inertia()),
    ]
    check_lagrange(Dynamics(Chain(frames)))


## ---------------- Known answers ----------------

def test_single_pendulum():
    """One revolute joint about e3, CM a distance l from it: M* = Izz + m l^2."""
    m, l, Izz = 1.7, 0.6, 0.05
    pendulum = Frame(
        name="pendulum", parent=None,
        E0=make_E(se.eye(3), se.Matrix([l, 0, 0])),
        joint="revolute", axis=(3, 1), s=se.Matrix([l, 0, 0]),
        mass=m, inertia=se.Matrix([[0.02, 0, 0], [0, 0.03, 0], [0, 0, Izz]]),
    )
    dyn = Dynamics(Chain([pendulum]))
    q = random.uniform(-3, 3)
    assert_number(dyn.M_star.subs({dyn.q[0]: q})[0, 0], Izz + m * l**2)


def test_two_link_planar_arm():
    """The textbook mass matrix of a two-link planar arm (joints about e3)."""
    m1, m2 = 1.2, 0.8
    l1, lc1, lc2 = 1.0, 0.45, 0.35
    I1, I2 = 0.07, 0.04

    def inertia(Izz):
        return se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, Izz]])

    link1 = Frame(
        name="link1", parent=None,
        E0=make_E(se.eye(3), se.Matrix([lc1, 0, 0])),
        joint="revolute", axis=(3, 1), s=se.Matrix([lc1, 0, 0]),
        mass=m1, inertia=inertia(I1),
    )
    link2 = Frame(
        name="link2", parent=0,
        E0=make_E(se.eye(3), se.Matrix([l1 - lc1 + lc2, 0, 0])),
        joint="revolute", axis=(3, 1), s=se.Matrix([lc2, 0, 0]),
        mass=m2, inertia=inertia(I2),
    )
    dyn = Dynamics(Chain([link1, link2]))
    q1, q2 = random.uniform(-3, 3), random.uniform(-3, 3)
    M = dyn.M_star.subs({dyn.q[0]: q1, dyn.q[1]: q2})
    c2 = math.cos(q2)

    assert_number(M[0, 0], m1*lc1**2 + I1 + m2*(l1**2 + lc2**2 + 2*l1*lc2*c2) + I2)
    assert_number(M[0, 1], m2*(lc2**2 + l1*lc2*c2) + I2)
    assert_number(M[1, 1], m2*lc2**2 + I2)