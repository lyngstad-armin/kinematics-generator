import math
import random
import symengine as se
from MFM.lie import skew, trans, make_E, inv_E, Ad, ad, vee

def rot_x(t):
    c, s = math.cos(t), math.sin(t)
    return se.Matrix([[1,0,0],[0,c,-s],[0,s,c]])

def rot_z(t):
    c, s = math.cos(t), math.sin(t)
    return se.Matrix([[c, -s, 0],[s,c,0],[0,0,1]])

def rot_y(t):
    c, s = math.cos(t), math.sin(t)
    return se.Matrix([[c,0,s],[0,1,0],[-s,0,c]])

def random_E():
    R = rot_z(random.uniform(-3,3)) * rot_x(random.uniform(-3,3)) * rot_y(random.uniform(-3,3))
    p = se.Matrix([random.uniform(-1,1) for _ in range(3)])
    return make_E(R,p)

def assert_close(A, B, tol=1e-12):
    assert A.shape == B.shape
    rows, cols = A.shape
    for i in range(rows):
        for j in range(cols):
            assert abs(float(A[i, j] - B[i, j])) < tol

def test_inverse():
    E = random_E()
    assert_close(E * inv_E(E), se.eye(4))

def test_ad_is_homomorphism():
    X, Y = random_E(), random_E()
    assert_close(Ad( X * Y ), Ad(X) * Ad(Y) )

def test_ad_matches_conjugation():
    E = random_E()
    v = se.Matrix([random.uniform(-1,1) for _ in range(3)])
    w = se.Matrix([random.uniform(-1,1) for _ in range(3)])
    twist = make_E(skew(w),v)
    twist[3,3] = 0
    conj = E * twist * inv_E(E)
    expected = trans(conj).col_join(se.Matrix([conj[2,1],conj[0,2],conj[1,0]]))
    assert_close(Ad(E)*v.col_join(w), expected)

def test_rotations_are_proper():
    for rot in (rot_x,rot_y,rot_z):
        R = rot(random.uniform(-3,3))
        assert abs(float(R.det()) - 1) < 1e-12

def test_skew_is_cross_product():
    a = [random.uniform(-1,1) for _ in range(3)]
    b = [random.uniform(-1,1) for _ in range(3)]
    cross = se.Matrix([a[1]*b[2] - a[2]*b[1],
                       a[2]*b[0] - a[0]*b[2],
                       a[0]*b[1] - a[1]*b[0]])
    assert_close(skew(se.Matrix(a))*se.Matrix(b),cross)

def random_twist_hat():
    v = se.Matrix([random.uniform(-1, 1) for _ in range(3)])
    w = se.Matrix([random.uniform(-1, 1) for _ in range(3)])
    hat = make_E(skew(w), v)
    hat[3,3] = 0
    return hat

def test_ad_is_lie_bracket():
    X, Y = random_twist_hat(), random_twist_hat()
    assert_close(ad(vee(X)) * vee(Y), vee(X*Y-Y*X))
    