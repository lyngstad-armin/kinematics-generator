import random
import symengine as se
from test_lie import assert_close, random_E
from MFM.lie import rot, trans, mat_diff
from MFM.chain import Frame, Chain

def random_inertia():
    """A random symmetric positive definite 3x3, like a real inertia tensor."""
    A = se.Matrix(3, 3, [random.uniform(-1, 1) for _ in range(9)])
    return A * A.T + se.eye(3) * 0.1

def random_chain(n=4):
    frames = []
    for k in range(n):
        joint = "revolute" if k == 0 else random.choice(["revolute", "prismatic", None])
        frames.append(Frame(
            name=f"F{k}",
            parent=k - 1 if k > 0 else None,
            E0=random_E(),
            joint=joint,
            axis=(random.randint(1, 3), random.choice([1, -1])),
            s=se.Matrix([random.uniform(-1, 1) for _ in range(3)]),
            rotation=random.choice(["pre", "post"]),
            mass=None if k == 1 else random.uniform(0.5, 2.0),
            inertia = random_inertia()
        ))
    return Chain(frames)


def B_the_slow_way(chain):
    massed = [a for a, f in enumerate(chain.frames) if f.has_mass]
    B = se.zeros(6 * len(massed), len(chain.q))
    for row, a in enumerate(massed):
        R, p = rot(chain.E_abs[a]), trans(chain.E_abs[a])
        for col, qk in enumerate(chain.q):
            dp = mat_diff(p, qk)                     # inertial velocity of the CM
            W = R.T * mat_diff(R, qk)                # skew(omega), body frame
            for i in range(3):
                B[6 * row + i, col] = dp[i]
            B[6 * row + 3, col] = W[2, 1]
            B[6 * row + 4, col] = W[0, 2]
            B[6 * row + 5, col] = W[1, 0]
    return B


def test_B_matches_forward_kinematics():
    for _ in range(5):
        chain = random_chain()
        values = {qk: random.uniform(-3, 3) for qk in chain.q}
        assert_close(chain.B().subs(values), B_the_slow_way(chain).subs(values), tol=1e-9)

def test_B_dot_matches_symbolic_derivative():
    chain = random_chain(3)
    qd = [se.Symbol(f"qd{i + 1}") for i in range(len(chain.q))]
    fast = chain.B_dot(qd)

    B = chain.B()
    slow = se.zeros(*B.shape)
    for qk, qdk in zip(chain.q, qd):
        slow = slow + mat_diff(B, qk) * qdk

    values = {qk: random.uniform(-3, 3) for qk in chain.q}
    values.update({qdk: random.uniform(-2, 2) for qdk in qd})
    assert_close(fast.subs(values), slow.subs(values), tol=1e-8)