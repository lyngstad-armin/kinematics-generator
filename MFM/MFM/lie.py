import symengine as se


def skew(v):
    """
    3x1 vector -> 3x3 skew symmetric matrix,
    skew(a) * b = a x b
    """
    return se.Matrix([[0, -v[2], v[1]],
                      [v[2], 0, -v[0]],
                      [-v[1], v[0], 0]])

def rot(E):
    """
    Retrieves rotation matrix from assembled E-matrix
    """
    return se.Matrix(3,3, [E[i,j] for i in range(3) for j in range(3)])

def trans(E):
    """
    Retrieves position vector from assembled E-matrix
    """
    return se.Matrix([E[0,3], E[1,3], E[2,3]])

def make_E(R,p):
    """
    Build E from R and p
    """
    return R.row_join(p).col_join(se.Matrix([[0,0,0,1]]))

def inv_E(E):
    """
    Quick inverse of E matrix
    """
    R, p = rot(E), trans(E)
    return make_E(R.T, -R.T*p)

def Ad(E):
    """
    6x6 Adjoint of E
    """
    R, p = rot(E), trans(E)
    top = R.row_join(skew(p) * R)
    bottom = se.zeros(3,3).row_join(R)
    return top.col_join(bottom)

def transmute(R):
    """
    Transmute helper for rotating only linear velocities back into inertial frame
    """
    top = R.row_join(se.zeros(3,3))
    bottom = se.zeros(3,3).row_join(se.eye(3))
    return top.col_join(bottom)

def vee(twist):
    """
    turns 4x4 twist matrix to 6x1 column"""
    v = se.Matrix([twist[0, 3], twist[1, 3], twist[2, 3]])
    w = se.Matrix([twist[2, 1], twist[0, 2], twist[1, 0]])
    return v.col_join(w)

def mat_diff(M, x):
    """
    Differentiates matrix with respect to x"""
    rows, cols = M.shape
    return se.Matrix(rows, cols, [M[i,j].diff(x) for i in range(rows) for j in range(cols)])

def ad(twist):
    """
    6x6 small adjoint of twist
    """
    v = se.Matrix([twist[0], twist[1], twist[2]])
    w = se.Matrix([twist[3], twist[4], twist[5]])
    top = skew(w).row_join(skew(v))
    bottom = se.zeros(3,3).row_join(skew(w))
    return top.col_join(bottom)

def Lambda(twist):
    """
    leftover block from B-dot derivation
    """
    v = se.Matrix([twist[0], twist[1], twist[2]])
    w = se.Matrix([twist[3], twist[4], twist[5]])
    top = se.zeros(3, 3).row_join(-skew(v))
    bottom = se.zeros(3, 3).row_join(-skew(w))
    return top.col_join(bottom)
