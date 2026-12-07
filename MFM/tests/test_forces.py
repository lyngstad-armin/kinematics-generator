import math
import numpy as np
import symengine as se
from MFM.lie import make_E
from MFM.chain import Frame, Chain
from MFM.dynamics import Dynamics
from MFM.simulate import Simulator
from MFM.forces import JointDamping, Servo


def pendulum_dyn(m=1.0, l=0.5, Izz=0.02):
    f = Frame(name="pendulum", parent=None, E0=make_E(se.eye(3), se.Matrix([l, 0, 0])),
              joint="revolute", axis=(3, 1), s=se.Matrix([l, 0, 0]),
              mass=m, inertia=se.Matrix([[0.01, 0, 0], [0, 0.01, 0], [0, 0, Izz]]))
    return Dynamics(Chain([f]))


def test_damping_decays_exponentially():
    """Without gravity a damped joint slows as qd0 exp(-c t / I), with I = Izz + m l^2 about the pivot."""
    m, l, Izz, c = 1.0, 0.5, 0.02, 0.3
    sim = Simulator(pendulum_dyn(m, l, Izz), gravity=None)
    damping = JointDamping([c])
    q, qd, dt = np.zeros(1), np.array([2.0]), 1e-3
    for _ in range(1000):
        q, qd = sim.step(q, qd, dt, lambda q, qd: damping.generalized_force(q, qd, 0.0))
    I = Izz + m * l**2
    assert abs(qd[0] - 2.0 * math.exp(-c * 1.0 / I)) < 1e-6


def test_servo_settles_on_its_target():
    sim = Simulator(pendulum_dyn(), gravity=None)
    servo = Servo(n=1, i=0, k=5.0, c=1.5)
    servo.target = 0.8
    q, qd = np.zeros(1), np.zeros(1)
    for _ in range(5000):
        q, qd = sim.step(q, qd, 1e-3, lambda q, qd: servo.generalized_force(q, qd, 0.0))
    assert abs(q[0] - 0.8) < 1e-3 and abs(qd[0]) < 1e-3


def test_servo_without_target_does_nothing():
    servo = Servo(n=2, i=1, k=5.0, c=1.5)
    assert np.all(servo.generalized_force(np.ones(2), np.ones(2), 0.0) == 0)