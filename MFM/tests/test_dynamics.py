import random
import symengine as se
from test_lie import assert_close
from test_chain import random_chain
from MFM.lie import *
from MFM.dynamics import *


def random_values(q, qd):
    """Random numbers for every q and q' symbol."""
    values = {qk: random.uniform(-3, 3) for qk in q}
    values.update({qdk: random.uniform(-2, 2) for qdk in qd})
    return values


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
    """From Lagrange with K = 1/2 q'^T M* q':  N* q' = M*' q' - dK/dq."""
    dyn = Dynamics(random_chain(3))
    qd = se.Matrix(dyn.qd)

    lhs = dyn.N_star * qd

    M_star_dot = se.zeros(*dyn.M_star.shape)
    for qk, qdk in zip(dyn.q, dyn.qd):
        M_star_dot = M_star_dot + mat_diff(dyn.M_star, qk) * qdk
    dK_dq = se.Matrix([(qd.T * mat_diff(dyn.M_star, qk) * qd)[0, 0] / 2 for qk in dyn.q])
    rhs = M_star_dot * qd - dK_dq

    values = random_values(dyn.q, dyn.qd)
    assert_close(lhs.subs(values), rhs.subs(values), tol=1e-8)