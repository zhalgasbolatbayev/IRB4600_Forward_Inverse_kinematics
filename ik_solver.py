"""Closed-form inverse kinematics of the IRB-4600 (Successive Screw Displacements, wrist center method).

Input: hand pose [u v w q] in the fixed Joint 1 frame. Output: every joint set theta1..theta6 that reaches it.

1. Wrist center  P = q - a6 w. It lies on the J4, J5 and J6 axes, so P = A1 A2 A3 P0 depends on theta1..3 only.
2. theta1 (2 values), theta3 (2 values) and theta2 (1 value) from the position of P.
3. theta5 (2 values), theta4 and theta6 from M = (R1 R2 R3)^T R R0^T = R4 R5 R6.
   In total up to 2 x 2 x 2 = 8 solutions (angles within -180 .. 180 deg).

Running this file checks the derivation symbolically, then puts every solution back into the FK.
CoppeliaSim is not needed. Requires sympy (pip install sympy).

    python ik_solver.py

    from ik_solver import ik, fk, within_limits      (to use it in another script)
"""
import math

import numpy as np

# Distances a_i [m] (Table 2)
a1, a2, a3, a4, a5, a6 = 0.3355, 0.175, 1.095, 0.175, 1.270, 0.1349
H = a1 + a3 + a4                          # height of the forearm line (J4 / J6 axis)

# Table 1: screw axis s_i and a point s_oi on it (home position, fixed Joint 1 frame)
TABLE1 = [
    ((0, 0, 1), (0, 0, 0)),
    ((0, 1, 0), (a2, 0, a1)),
    ((0, 1, 0), (a2, 0, a1 + a3)),
    ((1, 0, 0), (0, 0, H)),
    ((0, 1, 0), (a2 + a5, 0, H)),
    ((1, 0, 0), (0, 0, H)),
]
Q0 = np.array([a2 + a5 + a6, 0, H])                             # hand point at home
R0 = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], dtype=float)  # columns u0, v0, w0

# Joint limits [deg] read from the CoppeliaSim model
LIMITS = [(-180, 180), (-90, 150), (-180, 75), (-400, 400), (-125, 120), (-400, 400)]

SINGULAR = 1e-6                           # below this, sin(theta5) or the distance of P to the J1 axis counts as 0


def screw_matrix(s, so, theta):
    """Numeric A_i for a revolute joint: A_i = [R_i, (I - R_i) s_oi; 0 1]."""
    sx, sy, sz = s
    K = np.array([[0, -sz, sy], [sz, 0, -sx], [-sy, sx, 0]])
    R = np.eye(3) + math.sin(theta) * K + (1 - math.cos(theta)) * K @ K
    A = np.eye(4)
    A[:3, :3] = R
    A[:3, 3] = (np.eye(3) - R) @ np.array(so)
    return A


def fk(theta_deg):
    """Hand pose as a 4x4 matrix [u v w q; 0 0 0 1] = A1 A2 A3 A4 A5 A6 T0."""
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R0, Q0
    for (s, so), t in reversed(list(zip(TABLE1, theta_deg))):
        T = screw_matrix(s, so, math.radians(t)) @ T
    return T


def wrap(angle):
    """Angle [rad] -> degrees in -180 .. 180."""
    return math.degrees(math.atan2(math.sin(angle), math.cos(angle)))


def ik(pose, wrist_tol=SINGULAR, elbow_tol=1e-9):
    """All solutions [theta1 .. theta6] in degrees (-180 .. 180) for the 4x4 hand pose [u v w q; 0 0 0 1].
    The joint limits are not applied here, see within_limits(). The list is empty if the pose is out of reach.

    wrist_tol: |sin(theta5)| below this counts as a wrist singularity (theta5 = 0 or 180 deg).
    elbow_tol: |D| = |cos(theta3 + gamma)| closer to 1 than this counts as a straight (or folded) arm.

    Singular poses have infinitely many solutions, one representative of each family is returned:
    wrist (theta5 = 0): theta4 = 0 is chosen; shoulder (P on the J1 axis): theta1 = 0 and 180 are chosen."""
    R, q = pose[:3, :3], pose[:3, 3]

    # 1. Wrist center
    P = q - a6 * R[:, 2]

    solutions = []
    L = math.hypot(a4, a5)
    on_j1_axis = math.hypot(P[0], P[1]) < SINGULAR
    first = 0.0 if on_j1_axis else math.atan2(P[1], P[0])

    # 2. theta1: facing P, or turned by 180 deg (P behind)
    for t1 in (first, first + math.pi):
        X = P[0] * math.cos(t1) + P[1] * math.sin(t1) - a2
        Z = P[2] - a1

        # 3. theta3: a4 c3 - a5 s3 = K, i.e. D = cos(theta3 + gamma) = K / L
        K = (X**2 + Z**2 - a3**2 - a4**2 - a5**2) / (2 * a3)
        D = K / L
        if abs(D) > 1 + elbow_tol:
            continue  # |D| > 1: this branch cannot reach P
        if abs(D) >= 1 - elbow_tol:  # |D| = 1: arm straight or folded, the two elbows are one
            bend, signs3 = (0.0 if D > 0 else math.pi), (1,)
        else:  # |D| < 1: elbow on one side or the other
            bend, signs3 = math.acos(D), (1, -1)
        for sign3 in signs3:
            t3 = -math.atan2(a5, a4) + sign3 * bend

            # 4. theta2: X = m s2 + n c2,  Z = m c2 - n s2
            m = a3 + a4 * math.cos(t3) - a5 * math.sin(t3)
            n = a4 * math.sin(t3) + a5 * math.cos(t3)
            t2 = math.atan2(m * X - n * Z, n * X + m * Z)

            # 5. Wrist: M = (R1 R2 R3)^T R R0^T = R4 R5 R6
            R123 = np.eye(3)
            for (s, so), t in zip(TABLE1, (t1, t2, t3)):
                R123 = R123 @ screw_matrix(s, so, t)[:3, :3]
            M = R123.T @ R @ R0.T
            s5 = math.hypot(M[0, 1], M[0, 2])  # |sin(theta5)|
            if s5 < wrist_tol:  # J4 and J6 on one line
                c5 = math.copysign(1, M[0, 0])
                wrist = [(0.0, math.acos(c5), math.atan2(c5 * M[2, 1], M[1, 1]))]
            else:
                wrist = [(math.atan2(sign5 * M[1, 0], -sign5 * M[2, 0]),
                          math.atan2(sign5 * s5, M[0, 0]),
                          math.atan2(sign5 * M[0, 1], sign5 * M[0, 2])) for sign5 in (1, -1)]
            for t4, t5, t6 in wrist:
                solutions.append([wrap(t) for t in (t1, t2, t3, t4, t5, t6)])
    return solutions


def within_limits(theta_deg, tol=1e-6):
    return all(lo - tol <= t <= hi + tol for t, (lo, hi) in zip(theta_deg, LIMITS))


# ------------------------------------------------------------------------------------------------
# Checks
# ------------------------------------------------------------------------------------------------
def check_derivation():
    """Symbolic check of every formula used in ik()."""
    import sympy as sp
    t1, t2, t3, t4, t5, t6 = th = sp.symbols('theta1:7', real=True)
    b1, b2, b3, b4, b5 = sp.symbols('a1:6', positive=True)
    h = b1 + b3 + b4

    def A(s, so, t):
        K = sp.Matrix([[0, -s[2], s[1]], [s[2], 0, -s[0]], [-s[1], s[0], 0]])
        R = sp.eye(3) + sp.sin(t) * K + (1 - sp.cos(t)) * K**2
        return R.row_join((sp.eye(3) - R) * sp.Matrix(so)).col_join(sp.Matrix([[0, 0, 0, 1]]))

    axes = [((0, 0, 1), (0, 0, 0)), ((0, 1, 0), (b2, 0, b1)), ((0, 1, 0), (b2, 0, b1 + b3)),
            ((1, 0, 0), (0, 0, h)), ((0, 1, 0), (b2 + b5, 0, h)), ((1, 0, 0), (0, 0, h))]
    As = [A(s, so, t) for (s, so), t in zip(axes, th)]
    zero = lambda e: sp.simplify(sp.expand(sp.expand_trig(e))) == 0

    P0 = sp.Matrix([b2 + b5, 0, h, 1])
    print('\nSymbolic checks of the derivation')
    print('  A4, A5, A6 leave P0 in place:            ', all(zero(e) for Ai in As[3:] for e in Ai * P0 - P0))

    s23, c23 = sp.sin(t2 + t3), sp.cos(t2 + t3)
    X = b3 * sp.sin(t2) + b4 * s23 + b5 * c23
    Z = b3 * sp.cos(t2) + b4 * c23 - b5 * s23
    P = As[0] * As[1] * As[2] * P0
    expected = sp.Matrix([sp.cos(t1) * (b2 + X), sp.sin(t1) * (b2 + X), b1 + Z])
    print('  P = (c1 (a2 + X), s1 (a2 + X), a1 + Z):  ', all(zero(e) for e in P[:3, 0] - expected))

    K = b4 * sp.cos(t3) - b5 * sp.sin(t3)
    print('  X^2 + Z^2 = a3^2 + a4^2 + a5^2 + 2 a3 K: ',
          zero(X**2 + Z**2 - b3**2 - b4**2 - b5**2 - 2 * b3 * K))

    m, n = b3 + K, b4 * sp.sin(t3) + b5 * sp.cos(t3)
    print('  X = m s2 + n c2,  Z = m c2 - n s2:       ',
          zero(X - m * sp.sin(t2) - n * sp.cos(t2)) and zero(Z - m * sp.cos(t2) + n * sp.sin(t2)))

    M = As[3][:3, :3] * As[4][:3, :3] * As[5][:3, :3]
    s4, c4, s5, c5, s6, c6 = [f(t) for t in (t4, t5, t6) for f in (sp.sin, sp.cos)]
    print('  M row 1 = (c5, s5 s6, s5 c6):            ',
          all(zero(e) for e in (M[0, 0] - c5, M[0, 1] - s5 * s6, M[0, 2] - s5 * c6)))
    print('  M column 1 = (c5, s4 s5, -c4 s5):        ', zero(M[1, 0] - s4 * s5) and zero(M[2, 0] + c4 * s5))
    S = M.subs(t5, 0)
    print('  theta5 = 0: M22 = cos(th4+th6), M32 = sin(th4+th6): ',
          zero(S[1, 1] - sp.cos(t4 + t6)) and zero(S[2, 1] - sp.sin(t4 + t6)))


def check_random(count=5000):
    """FK -> IK -> FK on random joint sets within the limits."""
    rng = np.random.default_rng(0)
    worst, found = 0.0, 0
    numbers = {}
    for _ in range(count):
        theta = [rng.uniform(max(lo, -180), min(hi, 180)) for lo, hi in LIMITS]
        pose = fk(theta)
        solutions = ik(pose)
        numbers[len(solutions)] = numbers.get(len(solutions), 0) + 1
        worst = max([worst] + [np.abs(fk(s) - pose).max() for s in solutions])
        found += any(np.allclose(s, theta, atol=1e-4) for s in solutions)
    print(f'\nFK -> IK -> FK on {count} random joint sets')
    print(f'  largest pose error of all solutions: {worst:.1e}')
    print(f'  original joints among the solutions: {found} of {count}')
    print('  number of solutions: ', ', '.join(f'{k} ({v} poses)' for k, v in sorted(numbers.items(), reverse=True)))


def show(theta, note=''):
    """Print all solutions for the pose reached by theta."""
    pose = fk(theta)
    print(f'\nPose of joints {theta} deg  {note}')
    print(f'  q = {np.round(pose[:3, 3], 4) + 0.0},  wrist center P = {np.round(pose[:3, 3] - a6 * pose[:3, 2], 4) + 0.0}')
    print('  ' + ''.join(f'{"th" + str(i):>10s}' for i in range(1, 7)) + '   limits   FK error')
    for s in ik(pose):
        print('  ' + ''.join(f'{t + 0.0:10.3f}' for t in s) + f'   {"ok " if within_limits(s) else "OUT"}'
              f'      {np.abs(fk(s) - pose).max():.0e}')


if __name__ == '__main__':
    check_derivation()
    check_random()
    show([30, 20, -20, 45, 30, 60])
    show([-60, 45, -30, 120, -70, 15])
    show([90, 0, 0, 0, 0, 0], '(wrist singularity: theta5 = 0, only theta4 + theta6 is fixed)')
    show([0, 0, 0, 30, 0, 40], '(wrist singularity: theta4 + theta6 = 70)')
