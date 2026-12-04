import math
import numpy as np
import symengine as se
import random
from MFM.lie import make_E
from MFM.chain import Frame, Chain
from MFM.dynamics import Dynamics
from MFM.simulate import Simulator

def measure_period(sim, q0, dt=1e-3):
    """Swing from q0 at rest; return the time between the 1st and 3rd velocity sign change."""
    q, qd = np.array([q0]), np.zeros(1)
    t, crossings, prev = 0.0, [], 0.0
    while len(crossings) < 3 and t < 10:
        q, qd = sim.step(q, qd, dt)
        t += dt
        if (prev < 0 <= qd[0]) or (prev > 0 >= qd[0]):      # velocity changes sign
            crossings.append(t)
        prev = qd[0]
    return crossings[2] - crossings[0]

def pendulum_period(m, l, Izz, g):
    """Small-swing period of a pendulum about its pivot."""
    return 2 * math.pi * math.sqrt((Izz + m * l**2) / (m * g * l))

def test_pendulum_period():
    m, l, Izz, g = 1.0, 0.5, 0.02, 9.81
    pendulum = Frame(
        name="pendulum", parent=None,
        E0=make_E(se.eye(3), se.Matrix([l, 0, 0])),
        joint="revolute", axis=(3, 1), s=se.Matrix([l, 0, 0]),
        mass=m, inertia=se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, Izz]]),
    )
    sim = Simulator(Dynamics(Chain([pendulum])), gravity=(2, -1), g=g)

    # Start slightly off q = -90 deg, where the CM hangs straight below the pivot
    period = measure_period(sim, -math.pi / 2 + 0.05)
    expected = pendulum_period(m, l, Izz, g)
    assert abs(period - expected) / expected < 0.01

def test_pendulum_through_massless_frame():
    """The same pendulum, built as a massless pivot frame with the joint and the
    bob welded to it. The physics is identical, so the period must be too."""
    m, l, Izz, g = 1.0, 0.5, 0.02, 9.81
    pivot = Frame(name="pivot", parent=None, E0=make_E(se.eye(3), se.Matrix([0, 0, 0])),
                  joint="revolute", axis=(3, 1), s=se.Matrix([0, 0, 0]))           # massless
    bob = Frame(name="bob", parent=0, E0=make_E(se.eye(3), se.Matrix([l, 0, 0])),
                mass=m, inertia=se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, Izz]]))
    sim = Simulator(Dynamics(Chain([pivot, bob])), gravity=(2, -1), g=g)

    period = measure_period(sim, -math.pi / 2 + 0.05)
    expected = pendulum_period(m, l, Izz, g)
    assert abs(period - expected) / expected < 0.01

def double_pendulum(limits=((-1.0, 1.0), None)):
    """Two links of 0.5 m along e1, joints about e3, gravity along -e2."""
    inertia = se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, 0.02]])
    upper = Frame(name="upper", parent=None,
                  E0=make_E(se.eye(3), se.Matrix([0.25, 0, 0])),
                  joint="revolute", axis=(3, 1), s=se.Matrix([0.25, 0, 0]),
                  mass=1.0, inertia=inertia)
    lower = Frame(name="lower", parent=0,
                  E0=make_E(se.eye(3), se.Matrix([0.5, 0, 0])),
                  joint="revolute", axis=(3, 1), s=se.Matrix([0.25, 0, 0]),
                  mass=0.5, inertia=inertia)
    upper.limits, lower.limits = limits
    return Simulator(Dynamics(Chain([upper, lower])), gravity=(2, -1))

def kinetic_energy(sim, q, qd):
    return 0.5 * qd @ sim.mass_matrix(q) @ qd

def test_impact_stops_the_joint():
    sim = double_pendulum()
    q, qd = np.array([1.05, 0.3]), np.array([2.0, -1.0])     # past the upper limit, moving further in
    q2, qd2 = sim.apply_limits(q, qd)
    assert q2[0] == 1.0
    assert qd2[0] == 0.0

def test_impact_never_gains_energy():
    sim = double_pendulum()
    for _ in range(20):
        q = np.array([1.0 + random.uniform(0, 0.1), random.uniform(-2, 2)])
        qd = np.array([random.uniform(0.1, 3), random.uniform(-3, 3)])
        q2, qd2 = sim.apply_limits(q, qd)
        assert kinetic_energy(sim, q2, qd2) <= kinetic_energy(sim, q2, qd) + 1e-12

def test_impulse_acts_only_on_the_stopped_joint():
    """The change in generalized momentum, M* (qd2 - qd), must be zero for every other joint."""
    sim = double_pendulum()
    q, qd = np.array([1.02, 0.7]), np.array([1.5, 2.0])
    q2, qd2 = sim.apply_limits(q, qd)
    dp = sim.mass_matrix(q2) @ (qd2 - qd)
    assert abs(dp[1]) < 1e-12

def test_free_and_inside_joints_are_untouched():
    sim = double_pendulum()
    q, qd = np.array([0.5, 7.0]), np.array([2.0, 5.0])        # joint 1 inside, joint 2 free
    q2, qd2 = sim.apply_limits(q, qd)
    assert np.array_equal(q2, q) and np.array_equal(qd2, qd)