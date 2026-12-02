import symengine as se

from .lie import skew, make_E

def unit(axis):
    """
    (index, sign) -> unit colum vector
    """
    index, sign = axis
    v = [0,0,0]
    v[index-1] = sign
    return se.Matrix(v)

def axis_rotation(axis, angle):
    """
    Standard rotation matrices about e1/e2/e3 (with sign) by angle"""
    index , sign = axis
    c, s = se.cos(sign*angle), se.sin(sign*angle)
    if index == 1:
        return se.Matrix([[1, 0, 0], [0, c, -s], [0, s, c]])
    if index == 2:
        return se.Matrix([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return se.Matrix([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def revolute_E(E0, axis, s, q):
    """
    E(q) = E0 * X(q), X rotating by q about the axis through the joint point (-s)
    """
    R = axis_rotation(axis, q)
    joint_point = -s
    X = make_E(R, (se.eye(3) - R) * joint_point)
    return E0 * X

def prismatic_E(E0, axis, q, rotation="post"):
    """
    Post: E0 * Trans(e q), e in child coords.
    Pre: E0 * Trans(e q), e in parent coords.
    """
    T = make_E(se.eye(3), unit(axis) * q)
    return E0 * T if rotation == "post" else T * E0

def psi_revolute(axis, s):
    e = unit(axis)
    return (-skew(s) * e).col_join(e)

def psi_prismatic(axis, rotation="post", R0=None):
    e = unit(axis)
    linear = e if rotation == "post" else R0.T * e
    return linear.col_join(se.zeros(3,1))
