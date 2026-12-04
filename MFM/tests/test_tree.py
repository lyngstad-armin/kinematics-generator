import random
import symengine as se
from test_lie import assert_close, random_E
from test_chain import random_inertia, B_the_slow_way
from test_dynamics import check_lagrange, random_values
from MFM.lie import mat_diff
from MFM.chain import Frame, Chain
from MFM.dynamics import Dynamics

PARENTS = [None, 0, 1, 0]          # base, a1, a2, b1
BRANCH_A = [1, 2]                  # frame indices of the first branch
BRANCH_B = [3]                     # frame index of the second branch


def random_tree_chain():
    frames = []
    for k, parent in enumerate(PARENTS):
        frames.append(Frame(
            name=f"F{k}",
            parent=parent,
            E0=random_E(),
            joint="revolute" if k == 0 else random.choice(["revolute", "prismatic"]),
            axis=(random.randint(1, 3), random.choice([1, -1])),
            s=se.Matrix([random.uniform(-1, 1) for _ in range(3)]),
            rotation=random.choice(["pre", "post"]),
            mass=random.uniform(0.5, 2.0),
            inertia=random_inertia(),
        ))
    return Chain(frames)


def test_tree_B_matches_forward_kinematics():
    for _ in range(3):
        chain = random_tree_chain()
        values = {qk: random.uniform(-3, 3) for qk in chain.q}
        assert_close(chain.B().subs(values), B_the_slow_way(chain).subs(values), tol=1e-9)


def test_tree_branches_dont_move_each_other():
    """Every frame here has a joint and a mass, so frame k is both coordinate k
    and row block k of B. A coordinate in one branch must give exactly zero
    velocity to the bodies of the other branch."""
    B = random_tree_chain().B()
    for a in BRANCH_B:
        for k in BRANCH_A:
            assert all(B[6 * a + i, k] == 0 for i in range(6))
    for a in BRANCH_A:
        for k in BRANCH_B:
            assert all(B[6 * a + i, k] == 0 for i in range(6))


def test_tree_B_dot_matches_symbolic_derivative():
    chain = random_tree_chain()
    qd = [se.Symbol(f"qd{i + 1}") for i in range(len(chain.q))]
    fast = chain.B_dot(qd)
    B = chain.B()
    slow = se.zeros(*B.shape)
    for qk, qdk in zip(chain.q, qd):
        slow = slow + mat_diff(B, qk) * qdk
    values = random_values(chain.q, qd)
    assert_close(fast.subs(values), slow.subs(values), tol=1e-8)


def test_tree_dynamics_match_lagrange():
    check_lagrange(Dynamics(random_tree_chain()))