import numpy as np
from stewart.geometry import Geometry

# Leg lengths from the old SPIK code, at four poses: the new code must reproduce them exactly
OLD = [
    ([0, 0, 0, 0, 0, 0],
     [184.933614, 184.933614, 184.933614, 184.933614, 184.933614, 184.933614]),
    ([20, -10, 15, 0.1, -0.2, 0.3],
     [213.179723, 202.262012, 176.614406, 215.17587, 187.994643, 224.744795]),
    ([0, 0, -30, 0, 0, 0.5],
     [147.126953, 190.301617, 147.126953, 190.301617, 147.126953, 190.301617]),
    ([-25, 30, 5, -0.3, 0.25, -0.1],
     [145.996405, 171.462069, 215.951141, 223.047601, 233.89996, 177.306031]),
]


def test_matches_the_old_inverse_kinematics():
    g = Geometry()
    for pose, legs in OLD:
        assert np.allclose(g.legs(np.array(pose, float)), legs, atol=1e-6)


def test_forward_kinematics_undoes_inverse_kinematics():
    g = Geometry()
    rng = np.random.default_rng(2)
    for _ in range(10):
        pose = np.concatenate([rng.uniform(-30, 30, 3), rng.uniform(-0.3, 0.3, 3)])
        found, residual = g.pose(g.legs(pose))
        assert residual < 1e-6 and np.allclose(found, pose, atol=1e-6)

def test_the_stroke_starts_at_home():
    geometry = Geometry()
    home = geometry.legs(np.zeros(6))
    assert np.allclose(geometry.beyond_limits(home), 0)
    assert np.allclose(geometry.beyond_limits(home + 60.5), 0.5)
    assert np.allclose(geometry.beyond_limits(home - 1.5), -0.5)
    assert np.allclose(geometry.beyond_limits(home + 30), 0)