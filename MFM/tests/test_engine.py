import numpy as np
import symengine as se
from MFM.lie import make_E
from MFM.chain import Frame, Chain
from MFM.dynamics import Dynamics
from MFM.simulate import Simulator
from sim_engine import Engine, ChainSystem


def pendulum_dyn(m=1.0, l=0.5, Izz=0.02):
    f = Frame(name="pendulum", parent=None, E0=make_E(se.eye(3), se.Matrix([l, 0, 0])),
              joint="revolute", axis=(3, 1), s=se.Matrix([l, 0, 0]),
              mass=m, inertia=se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, Izz]]))
    return Dynamics(Chain([f]))


def test_advance_steps_whole_steps_and_carries_the_rest():
    engine = Engine(dt=1e-3)
    assert engine.advance(0.0165) == 16      # 16.5 steps' worth: 16 now, half a step left over
    assert engine.advance(0.0005) == 1       # the leftover half plus this half make one more
    assert abs(engine.t - 0.017) < 1e-12


def test_engine_matches_the_simulator():
    """Stepping through the engine must give exactly what stepping the Simulator by hand gives."""
    dyn = pendulum_dyn()
    engine = Engine(dt=1e-3)
    chain = ChainSystem(dyn, gravity=(2, -1), q0=[0.3])
    engine.systems.append(chain)
    engine.advance(0.5)

    sim = Simulator(dyn, gravity=(2, -1))
    q, qd = np.array([0.3]), np.zeros(1)
    for _ in range(500):
        q, qd = sim.step(q, qd, 1e-3)
        q, qd = sim.apply_limits(q, qd)
    assert np.allclose(chain.q, q) and np.allclose(chain.qd, qd)

def test_force_elements_are_added_up():
    """Two half-strength dampers on a chain must act exactly like one full-strength damper."""
    from MFM.forces import JointDamping
    dyn = pendulum_dyn()
    results = []
    for dampers in ([JointDamping([0.3])], [JointDamping([0.15]), JointDamping([0.15])]):
        engine = Engine(dt=1e-3)
        chain = ChainSystem(dyn, gravity=(2, -1), q0=[0.3])
        chain.elements.extend(dampers)
        engine.systems.append(chain)
        engine.advance(0.5)
        results.append(chain.q.copy())
    assert np.allclose(results[0], results[1])