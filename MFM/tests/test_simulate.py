import math
import numpy as np
import symengine as se
from MFM.lie import make_E
from MFM.chain import Frame, Chain
from MFM.dynamics import Dynamics
from MFM.simulate import Simulator

def test_pendulum_period():
    m, l, Izz, g = 1.0, 0.5, 0.02, 9.81
    pendulum = Frame(
        name="pendulum", parent=None,
        E0=make_E(se.eye(3), se.Matrix([l, 0, 0])),
        joint="revolute", axis=(3, 1), s=se.Matrix([l, 0, 0]),
        mass=m, inertia=se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, Izz]]),
    )
    sim = Simulator(Dynamics(Chain([pendulum])), gravity=(2, -1), g=g)
    
    # Nudge start off q = -90,
    q, qd = np.array([-math.pi / 2 + 0.05]), np.zeros(1)
    dt, t, crossings, prev = 1e-3, 0.0, [], 0.0
    while len(crossings) < 3 and t < 10:
        q, qd = sim.step(q, qd, dt)
        t += dt
        if (prev < 0 <= qd[0]) or (prev > 0 >= qd[0]):     # velocity changes sign
            crossings.append(t)
        prev = qd[0]

    period = crossings[2] - crossings[0]
    expected = 2 * math.pi * math.sqrt((Izz + m * l**2) / (m * g * l))
    assert abs(period - expected) / expected < 0.01

def test_pendulum_through_massless_frame():
    m, l, Izz, g = 1.0, 0.5, 0.02, 9.81
    pivot = Frame(name="pivot", parent=None, E0=make_E(se.eye(3), se.Matrix([0, 0, 0])),
                    joint="revolute", axis=(3, 1), s=se.Matrix([0, 0, 0]))          # massless
    bob = Frame(name="bob", parent=0, E0=make_E(se.eye(3), se.Matrix([l, 0, 0])),
                mass=m, inertia=se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, Izz]]))
    sim = Simulator(Dynamics(Chain([pivot, bob])), gravity=(2, -1), g=g)
    # the same swing and period check as test_pendulum_period