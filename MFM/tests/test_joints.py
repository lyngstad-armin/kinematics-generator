import random
import symengine as se
from test_lie import assert_close, random_E
from MFM.lie import rot, inv_E, vee, mat_diff
from MFM.joints import revolute_E, prismatic_E, psi_revolute, psi_prismatic

ALL_AXES = [(i, sign) for i in (1,2,3) for sign in (1,-1)]
q = se.Symbol("q")

def psi_the_slow_way(E):
    """
    {Psi} = vee(E^-1 dE/dq), at a random q
    """
    value = random.uniform(-3,3)
    psi = vee(inv_E(E) * mat_diff(E, q))
    return psi.subs({q: value}), value

def test_revolute_psi():
    for axis in ALL_AXES:
        E0 = random_E()
        s = se.Matrix([random.uniform(-1,1) for _ in range(3)])
        expected, _ = psi_the_slow_way(revolute_E(E0, axis, s, q))
        assert_close(psi_revolute(axis, s), expected)

def test_prismatic_post_psi():
    for axis in ALL_AXES:
        E0 = random_E()
        expected, _ = psi_the_slow_way(prismatic_E(E0, axis, q, "post"))
        assert_close(psi_prismatic(axis,"post"), expected)

def test_prismatic_pre_psi():
    for axis in ALL_AXES:
        E0 = random_E()
        expected, _ = psi_the_slow_way(prismatic_E(E0, axis, q, "pre"))
        assert_close(psi_prismatic(axis, "pre", rot(E0)), expected)

def test_joint_is_E0_at_rest():
    E0 = random_E()
    s = se.Matrix([random.uniform(-1,1) for _ in range(3)])
    assert_close(revolute_E(E0,(3,1),s,q).subs({q: 0}), E0)
    

