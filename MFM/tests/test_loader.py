import os
from MFM.loader import load_kinematics
from MFM.dynamics import Dynamics
from test_dynamics import check_lagrange

DATA = os.path.join(os.path.dirname(__file__), "data", "SCARA.json")

def test_load_export():
    chain, gravity = load_kinematics(DATA)
    assert [f.name for f in chain.frames] == ["L1","L2","L3","EE"]
    assert [f.joint for f in chain.frames] == ["prismatic", "revolute", "revolute", "prismatic"]
    assert [f.parent for f in chain.frames] == [None, 0, 1, 2]
    assert gravity == (3,-1)
    assert len(chain.q) == 4

def test_exported_chain_dynamics_are_consistent():
    chain, _ = load_kinematics(DATA)
    check_lagrange(Dynamics(chain))