import math
import numpy as np
import symengine as se
from MFM.lie import make_E
from MFM.chain import Frame, Chain
from MFM.dynamics import Dynamics
from MFM.numeric import NumericModel


def pendulum_model(m=1.0, l=0.5, g=9.81):
    """One link: CM l along e1 from the pivot at q = 0, joint about e3, gravity along -e2."""
    pendulum = Frame(name="pendulum", parent=None,
                     E0=make_E(se.eye(3), se.Matrix([l, 0, 0])),
                     joint="revolute", axis=(3, 1), s=se.Matrix([l, 0, 0]),
                     mass=m, inertia=se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, 0.02]]))
    return NumericModel(Dynamics(Chain([pendulum])), gravity=(2, -1), g=g)


def test_holding_torque_of_a_pendulum():
    """Held still at angle q, the joint must carry the weight's moment: m g l cos(q)."""
    m, l, g = 1.0, 0.5, 9.81
    model = pendulum_model(m, l, g)
    for q in (0.0, 0.4, -0.9, math.pi / 2):
        tau = model.inverse_dynamics(np.array([q]), np.zeros(1), np.zeros(1))
        assert abs(tau[0] - m * g * l * math.cos(q)) < 1e-9


def test_inverse_dynamics_undoes_forward_dynamics():
    """accel turns tau into q-ddot; inverse_dynamics must turn that q-ddot back into the same tau."""
    inertia = se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, 0.02]])
    upper = Frame(name="upper", parent=None, E0=make_E(se.eye(3), se.Matrix([0.25, 0, 0])),
                  joint="revolute", axis=(3, 1), s=se.Matrix([0.25, 0, 0]), mass=1.0, inertia=inertia)
    lower = Frame(name="lower", parent=0, E0=make_E(se.eye(3), se.Matrix([0.5, 0, 0])),
                  joint="revolute", axis=(3, 1), s=se.Matrix([0.25, 0, 0]), mass=0.5, inertia=inertia)
    model = NumericModel(Dynamics(Chain([upper, lower])), gravity=(2, -1))
    rng = np.random.default_rng(1)
    for _ in range(5):
        q, qd, tau = rng.uniform(-2, 2, 2), rng.uniform(-3, 3, 2), rng.uniform(-5, 5, 2)
        qdd = model.accel(q, qd, tau)
        assert np.allclose(model.inverse_dynamics(q, qd, qdd), tau, atol=1e-9)