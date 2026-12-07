"""
arm.py -- robot data and mathematical models of the box-handling arm.

Every script of the project imports this file, so all of them use the same
numbers and the same maps.  Each function is written next to the lesson
(and book section) where the mathematics comes from.

Robot: cylindrical arm R-P-P plus a wrist roll R (joint vector q in R^4)

    q1  base rotation about the vertical axis        [rad]  (Link 1, column)
    q2  vertical lift of the carriage                 [m]    (Link 2, carriage)
    q3  horizontal extension of the arm               [m]    (Link 3, arm beam)
    q4  wrist rotation of the gripper (box yaw)       [rad]  (gripper)

The gripper fingers (open / close) are not part of q because they do not move
the tool centre point (TCP); they are modelled separately.

Units: SI (m, rad, kg, s, N, N*m).
"""

import numpy as np

G = 9.81  # gravity [m/s^2]

# =============================================================================
# Lesson 2 (orientation) and Lesson 3 (rigid motions)
# Book: Corke RVC3 Ch. 2.  Slides: Craig Ch. 2.
# =============================================================================


def rotx(a):
    """Elementary rotation about x: R in SO(3)."""
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def roty(a):
    """Elementary rotation about y: R in SO(3)."""
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotz(a):
    """Elementary rotation about z: R in SO(3)."""
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def make_T(R=np.eye(3), p=(0.0, 0.0, 0.0)):
    """Homogeneous transform T = [[R, p], [0, 1]] in SE(3)."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def transl(x, y, z):
    return make_T(np.eye(3), (x, y, z))


def trotx(a):
    return make_T(rotx(a))


def troty(a):
    return make_T(roty(a))


def trotz(a):
    return make_T(rotz(a))


def T_inv(T):
    """Inverse of a rigid transform: [[R^T, -R^T p], [0, 1]] (Lesson 3)."""
    R, p = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ p)


def is_rotation(R, tol=1e-9):
    """SO(3) test of Lesson 2: R^T R = I and det R = +1."""
    return bool(np.allclose(R.T @ R, np.eye(3), atol=tol)
                and abs(np.linalg.det(R) - 1.0) < tol)


def skew(w):
    """[w]_x in so(3), so that skew(w) @ v = w x v."""
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def exp_so3(w, theta):
    """Rodrigues formula R = exp(theta [w]_x) for a unit axis w (Lesson 2)."""
    K = skew(np.asarray(w, float))
    return np.eye(3) + np.sin(theta) * K + (1 - np.cos(theta)) * K @ K


def exp_se3(S, theta):
    """Matrix exponential of a unit screw S = (v, w) times theta (Lesson 3/4, POE).

    Revolute (|w| = 1) uses the closed form; prismatic (w = 0) is a translation.
    """
    S = np.asarray(S, float)
    v, w = S[:3], S[3:]
    if np.linalg.norm(w) < 1e-12:
        return make_T(np.eye(3), v * theta)
    K = skew(w)
    R = exp_so3(w, theta)
    Gm = np.eye(3) * theta + (1 - np.cos(theta)) * K + (theta - np.sin(theta)) * K @ K
    return make_T(R, Gm @ v)


def rot_to_axis_angle(R):
    """R -> (unit axis u, angle theta) with theta in [0, pi]."""
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    theta = np.arccos(c)
    if theta < 1e-9:
        return np.array([0.0, 0.0, 1.0]), 0.0
    if np.pi - theta < 1e-6:  # 180 deg: axis from R + I
        M = (R + np.eye(3)) / 2
        u = np.sqrt(np.clip(np.diag(M), 0, None))
        i = int(np.argmax(u))
        u = M[:, i] / u[i]
        return u / np.linalg.norm(u), theta
    u = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return u / (2 * np.sin(theta)), theta


def rot_to_zyx(R):
    """R -> ZYX Euler angles (yaw, pitch, roll) with R = Rz(yaw) Ry(pitch) Rx(roll).

    Singular (gimbal lock) when pitch = +-90 deg: then only yaw - roll or
    yaw + roll is defined.  This is a representation singularity, not a robot one.
    """
    pitch = np.arcsin(-np.clip(R[2, 0], -1, 1))
    if abs(np.cos(pitch)) < 1e-9:
        yaw = 0.0
        roll = np.arctan2(-R[1, 2], R[1, 1]) * np.sign(-R[2, 0])
    else:
        yaw = np.arctan2(R[1, 0], R[0, 0])
        roll = np.arctan2(R[2, 1], R[2, 2])
    return np.array([yaw, pitch, roll])


def rot_to_quat(R):
    """R -> unit quaternion (w, x, y, z) with w >= 0 (q and -q are the same rotation)."""
    u, th = rot_to_axis_angle(R)
    qt = np.r_[np.cos(th / 2), np.sin(th / 2) * u]
    return qt if qt[0] >= 0 else -qt


def wrap(a):
    """Wrap an angle to (-pi, pi]."""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


# =============================================================================
# Robot design data (justified in docs/ch01, ch07 and ch09)
# =============================================================================

JOINT_NAMES = ["q1 base", "q2 lift", "q3 extension", "q4 wrist"]
JOINT_TYPES = "RPPR"
JOINT_UNITS = ["rad", "m", "m", "rad"]

COLUMN_HEIGHT = 2.10   # height of the vertical column (Link 1) [m]
BEAM_LENGTH = 1.50     # length of the sliding arm beam (Link 3) [m]
L_TOOL = 0.40          # wrist axis point -> TCP (grasp point), along z4 (down) [m]
GRIP_BODY = (0.10, 0.20)   # gripper body between these distances below the wrist [m]
FINGER_TIP = 0.45          # finger tips are this far below the wrist [m]

# joint limits, speed and acceleration limits (actuator data sheet values)
Q_MIN = np.array([np.deg2rad(-150), 0.60, 0.50, -np.pi])
Q_MAX = np.array([np.deg2rad(150), 1.90, 1.40, np.pi])
QD_MAX = np.array([np.deg2rad(120), 1.00, 1.00, np.deg2rad(180)])
QDD_MAX = np.array([np.deg2rad(240), 3.00, 3.00, np.deg2rad(360)])

# Modified DH table (Craig convention, Lesson 4):  i-1_T_i = Rx(alpha) Tx(a) Rz(theta) Tz(d)
# columns: alpha_{i-1}, a_{i-1}, theta_i (offset), d_i (offset); the joint variable is
# added to theta_i (R joint) or to d_i (P joint).
MDH = [
    # alpha    a     theta      d
    (0.0,      0.0,  0.0,       0.0),   # 1: R, theta1 = q1      (column, base)
    (0.0,      0.0,  np.pi / 2, 0.0),   # 2: P, d2 = q2          (carriage, lift)
    (np.pi / 2, 0.0, 0.0,       0.0),   # 3: P, d3 = q3          (arm beam, extension)
    (np.pi / 2, 0.0, 0.0,       0.0),   # 4: R, theta4 = q4      (wrist)
]
T_4_TOOL = transl(0, 0, L_TOOL)  # flange -> tool (TCP), z4 points down

# Task data (box handling cell), expressed in the base frame {0}
BOX_SIZE = 0.30            # cube boxes 0.30 m
PAYLOAD = 5.0              # nominal box mass [kg]
PAYLOAD_MAX = 7.5          # +50 % margin [kg]
PALLET_TOP = 0.15          # pallet height [m]
DECK_TOP = 0.75            # AGV deck height at the pick (dock) station [m]
PICK_CENTER = np.array([0.90, 0.0, DECK_TOP + BOX_SIZE / 2])
PICK_YAW_RANGE = np.deg2rad(20)          # boxes arrive with yaw in +-20 deg
PALLET_X = [-0.45, -0.15, 0.15, 0.45]
PALLET_Y = [0.85, 1.15]
N_LAYERS = 3
CLEARANCE = 0.10           # carried box bottom must stay 0.10 m above obstacles


def pallet_slots():
    """Box centres on the pallet (layer by layer). Returns array (24, 3)."""
    pts = []
    for k in range(N_LAYERS):
        z = PALLET_TOP + BOX_SIZE * (k + 0.5)
        for y in PALLET_Y:
            for x in PALLET_X:
                pts.append([x, y, z])
    return np.array(pts)


# =============================================================================
# Lesson 4: forward kinematics (four model languages)
# Book: RVC3 Sec. 7.1, 7.5.3 (modified DH), 7.5.4 (POE).  Slides: Craig Ch. 3.
# =============================================================================


def mdh_T(alpha, a, theta, d):
    """One modified DH link transform  Rx(alpha) Tx(a) Rz(theta) Tz(d)."""
    return trotx(alpha) @ transl(a, 0, 0) @ trotz(theta) @ transl(0, 0, d)


def link_transforms(q):
    """Return [0_T_1, 0_T_2, 0_T_3, 0_T_4] (cumulative frame chain)."""
    T = np.eye(4)
    out = []
    for i, (alpha, a, th, d) in enumerate(MDH):
        if JOINT_TYPES[i] == "R":
            th = th + q[i]
        else:
            d = d + q[i]
        T = T @ mdh_T(alpha, a, th, d)
        out.append(T)
    return out


def fk(q):
    """Forward map f: Q -> SE(3), q -> 0_T_TCP (DH chain + tool transform)."""
    return link_transforms(q)[-1] @ T_4_TOOL


def tool_yaw(q):
    """Yaw of the gripper x-axis in the base frame: psi = q1 + pi/2 - q4."""
    return wrap(q[0] + np.pi / 2 - q[3])


def fk_direct(q):
    """Direct geometry (cylindrical coordinates), independent of the DH table."""
    p = np.array([q[2] * np.cos(q[0]), q[2] * np.sin(q[0]), q[1] - L_TOOL])
    R = rotz(tool_yaw(q)) @ rotx(np.pi)  # gripper points down
    return make_T(R, p)


def fk_ets(q):
    """Elementary transform sequence (ETS), written along the physical chain."""
    return (trotz(q[0]) @ transl(0, 0, q[1]) @ transl(q[2], 0, 0)
            @ trotz(np.pi / 2) @ trotx(np.pi) @ trotz(q[3]) @ transl(0, 0, L_TOOL))


# POE: screw axes S_i = (v_i, w_i) in the base frame at the home pose q = 0
SCREWS = np.array([
    [0, 0, 0, 0, 0, 1],     # S1: revolute about +z through the origin
    [0, 0, 1, 0, 0, 0],     # S2: prismatic along +z
    [1, 0, 0, 0, 0, 0],     # S3: prismatic along +x (radial direction at q1 = 0)
    [0, 0, 0, 0, 0, -1],    # S4: revolute about -z; axis passes the origin at home
], float)
M_HOME = make_T(rotz(np.pi / 2) @ rotx(np.pi), (0, 0, -L_TOOL))


def fk_poe(q):
    """Product of exponentials  T(q) = e^[S1]q1 ... e^[S4]q4 M."""
    T = np.eye(4)
    for S, qi in zip(SCREWS, q):
        T = T @ exp_se3(S, qi)
    return T @ M_HOME


# =============================================================================
# Lesson 5: inverse kinematics (closed form, numerical, nearest point)
# Book: RVC3 Sec. 7.2, 8.5.  Slides: Craig Ch. 4.
# =============================================================================


def in_limits(q, tol=1e-9):
    return bool(np.all(q >= Q_MIN - tol) and np.all(q <= Q_MAX + tol))


def ik_all(p, psi, symmetry=4):
    """Set-valued closed-form IK  S(p, psi) = {q : f(q) = (p, psi)}.

    Two arm branches (q3 = +r or q3 = -r with q1 + pi) and, because a square box
    can be held in `symmetry` ways (4 for a square top, 2 for a rectangle),
    several wrist solutions q4 for each branch.  Joint limits are NOT applied here.
    """
    x, y, z = p
    r = np.hypot(x, y)
    phi = np.arctan2(y, x)
    sols = []
    for q1, q3 in [(phi, r), (wrap(phi + np.pi), -r)]:
        for k in range(symmetry):
            psi_k = psi + k * 2 * np.pi / symmetry
            q4 = wrap(q1 + np.pi / 2 - psi_k)
            sols.append(np.array([q1, z + L_TOOL, q3, q4]))
    return sols


def ik(p, psi, q_ref=None, symmetry=4):
    """Feasible IK: keep solutions inside the joint limits and return the one
    closest to q_ref (branch continuity, Lesson 5 "feasible IK").  None if empty."""
    if q_ref is None:
        q_ref = np.array([0, 1.2, 1.0, 0])
    feas = [s for s in ik_all(p, psi, symmetry) if in_limits(s)]
    if not feas:
        return None
    w = np.array([1.0, 1.0, 1.0, 0.5])  # weighted joint change (rad and m)
    d = [np.sum(w * np.abs(np.r_[wrap(s[0] - q_ref[0]), s[1:3] - q_ref[1:3],
                                 wrap(s[3] - q_ref[3])])) for s in feas]
    return feas[int(np.argmin(d))]


def task_x(q):
    """Task variable x = (px, py, pz, psi): what the box-handling task needs."""
    return np.r_[fk(q)[:3, 3], tool_yaw(q)]


def jacobian_task(q):
    """Analytical Jacobian dx/dq of x = (p, psi)  (4 x 4)."""
    J = np.zeros((4, 4))
    J[:3] = jacobian(q)[:3]
    J[3] = [1, 0, 0, -1]
    return J


def ik_dls(x_d, q0, lam=0.05, tol=1e-10, max_iter=200, alpha=1.0):
    """Numerical IK by damped least squares (Lesson 5, script 3):
        dq = J^T (J J^T + lam^2 I)^-1 e ,   e = x_d - x(q)
    Joint limits are not enforced, so the seed decides the branch.
    Returns (q, list of residual norms)."""
    q = np.array(q0, float)
    hist = []
    for _ in range(max_iter):
        x = task_x(q)
        e = x_d - x
        e[3] = wrap(e[3])
        hist.append(np.linalg.norm(e))
        if hist[-1] < tol:
            break
        J = jacobian_task(q)
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(4), e)
        q = q + alpha * dq
    q[0], q[3] = wrap(q[0]), wrap(q[3])
    return q, hist


def nearest_reachable(p_d, seeds=8, rng=None):
    """q* = argmin_q ||p(q) - p_d|| with q inside the limits (Lesson 5, script 6)."""
    from scipy.optimize import minimize
    rng = np.random.default_rng(0) if rng is None else rng
    best = None
    bounds = list(zip(Q_MIN, Q_MAX))
    for _ in range(seeds):
        q0 = rng.uniform(Q_MIN, Q_MAX)
        res = minimize(lambda q: np.sum((fk(q)[:3, 3] - p_d) ** 2), q0,
                       bounds=bounds, method="L-BFGS-B")
        if best is None or res.fun < best.fun:
            best = res
    return best.x, np.sqrt(best.fun)


# =============================================================================
# Lesson 6: differential kinematics
# Book: RVC3 Ch. 8.
# =============================================================================


def jacobian(q, point=None):
    """Geometric Jacobian J(q) (6 x 4), rows (v; w), base frame, at the TCP.

    Column i (modified DH -> joint i moves about z_i of frame i):
        revolute : (z_i x (p - o_i); z_i)      prismatic : (z_i; 0)
    `point` (in base coords) replaces the TCP, used for centre-of-mass Jacobians.
    """
    Ts = link_transforms(q)
    p = fk(q)[:3, 3] if point is None else np.asarray(point)
    J = np.zeros((6, 4))
    for i, T in enumerate(Ts):
        z, o = T[:3, 2], T[:3, 3]
        if JOINT_TYPES[i] == "R":
            J[:3, i] = np.cross(z, p - o)
            J[3:, i] = z
        else:
            J[:3, i] = z
    return J


def jacobian_numeric(q, h=1e-7):
    """Finite-difference Jacobian of x = (p, psi), used as an independent check."""
    J = np.zeros((4, 4))
    for i in range(4):
        dq = np.zeros(4)
        dq[i] = h
        d = task_x(q + dq) - task_x(q - dq)
        d[3] = wrap(d[3])
        J[:, i] = d / (2 * h)
    return J


def manipulability(J):
    """Yoshikawa measure w = sqrt(det(J J^T))."""
    return float(np.sqrt(max(np.linalg.det(J @ J.T), 0.0)))


# =============================================================================
# Lesson 7: mass properties and dynamics  (book Ch. 9, extra)
# Book: Corke RVC3 Sec. 3.2, 9.2-9.3.
# =============================================================================

# Rigid bodies attached to the link frames.  com and inertia are expressed in
# the frame of that link; inertia is about the centre of mass.
BODIES = [
    dict(name="column + turntable (Link 1)", frame=1, m=30.0, com=(0, 0, 1.05),
         I=np.diag([11.1, 11.1, 0.22])),
    dict(name="carriage (Link 2)", frame=2, m=10.0, com=(0, -0.10, 0),
         I=np.diag([0.10, 0.10, 0.10])),
    dict(name="arm beam (Link 3)", frame=3, m=8.0, com=(0, 0, -BEAM_LENGTH / 2),
         I=np.diag([8.0 * BEAM_LENGTH ** 2 / 12, 8.0 * BEAM_LENGTH ** 2 / 12, 0.01])),
    dict(name="wrist + gripper", frame=4, m=5.0, com=(0, 0, 0.20),
         I=np.diag([0.06, 0.06, 0.02])),
]
FRICTION_VISCOUS = np.array([2.0, 20.0, 15.0, 0.2])   # B: N*m*s/rad or N*s/m


def bodies(payload=0.0):
    """List of bodies, with the box (cube, mass `payload`) added at the TCP."""
    out = list(BODIES)
    if payload > 0:
        Ib = payload * BOX_SIZE ** 2 / 6 * np.eye(3)
        out = out + [dict(name="box (payload)", frame=4, m=payload,
                          com=(0, 0, L_TOOL), I=Ib)]
    return out


def body_state(q, payload=0.0):
    """World centre of mass, world inertia and frame index of each body."""
    Ts = link_transforms(q)
    res = []
    for b in bodies(payload):
        T = Ts[b["frame"] - 1]
        c = T[:3, :3] @ np.asarray(b["com"], float) + T[:3, 3]
        Iw = T[:3, :3] @ b["I"] @ T[:3, :3].T           # I_A = R I_B R^T (Lesson 7)
        res.append((b, c, Iw))
    return res


def body_jacobian(q, c, frame):
    """Jacobian of a point c rigidly attached to link `frame` (later joints zeroed)."""
    J = jacobian(q, point=c)
    J[:, frame:] = 0.0
    return J


def total_com(q, payload=0.0):
    """Centre of mass p_C = (1/M) sum m_i p_i (affine average, Lesson 7)."""
    st = body_state(q, payload)
    M = sum(b["m"] for b, _, _ in st)
    return sum(b["m"] * c for b, c, _ in st) / M, M


def mass_matrix(q, payload=0.0):
    """M(q) = sum m Jv^T Jv + Jw^T I Jw   (symmetric, positive definite)."""
    M = np.zeros((4, 4))
    for b, c, Iw in body_state(q, payload):
        J = body_jacobian(q, c, b["frame"])
        Jv, Jw = J[:3], J[3:]
        M += b["m"] * Jv.T @ Jv + Jw.T @ Iw @ Jw
    return M


def gravity(q, payload=0.0):
    """g(q) = dU/dq = sum m_i Jv_i^T (0, 0, g): effort needed to hold the arm."""
    g = np.zeros(4)
    for b, c, _ in body_state(q, payload):
        Jv = body_jacobian(q, c, b["frame"])[:3]
        g += b["m"] * Jv.T @ np.array([0, 0, G])
    return g


def potential_energy(q, payload=0.0):
    return sum(b["m"] * G * c[2] for b, c, _ in body_state(q, payload))


def kinetic_energy(q, qd, payload=0.0):
    return 0.5 * qd @ mass_matrix(q, payload) @ qd


def coriolis(q, qd, payload=0.0, h=1e-6):
    """C(q, qd) from the Christoffel symbols of M(q) (numerical dM/dq)."""
    dM = np.zeros((4, 4, 4))
    for k in range(4):
        e = np.zeros(4)
        e[k] = h
        dM[k] = (mass_matrix(q + e, payload) - mass_matrix(q - e, payload)) / (2 * h)
    C = np.zeros((4, 4))
    for i in range(4):
        for j in range(4):
            C[i, j] = 0.5 * sum((dM[k][i, j] + dM[j][i, k] - dM[i][j, k]) * qd[k]
                                for k in range(4))
    return C


def inverse_dynamics(q, qd, qdd, payload=0.0, friction=True):
    """tau = M(q) qdd + C(q, qd) qd + g(q) + B qd."""
    tau = mass_matrix(q, payload) @ qdd + coriolis(q, qd, payload) @ qd + gravity(q, payload)
    if friction:
        tau = tau + FRICTION_VISCOUS * qd
    return tau


def forward_dynamics(q, qd, tau, payload=0.0, friction=True):
    """qdd = M^-1 (tau - C qd - g - B qd)."""
    rhs = tau - coriolis(q, qd, payload) @ qd - gravity(q, payload)
    if friction:
        rhs = rhs - FRICTION_VISCOUS * qd
    return np.linalg.solve(mass_matrix(q, payload), rhs)


def dynamics_closed_form(q, qd, payload=0.0):
    """Closed-form Euler-Lagrange model of this R-P-P-R arm (derived in docs/ch09_dynamics_control.md).

    Returns M(q), the Coriolis/centrifugal vector C(q, qd) qd and g(q).  It is
    verified against the generic Jacobian-based functions in 06_dynamics.py and is
    much faster, so trajectory and control simulations use it.
    """
    b = BODIES
    m2, m3, m4, mp = b[1]["m"], b[2]["m"], b[3]["m"], payload
    I1, I2, I3, I4 = b[0]["I"][2, 2], b[1]["I"][2, 2], b[2]["I"][0, 0], b[3]["I"][2, 2]
    Ib = mp * BOX_SIZE ** 2 / 6
    q3 = q[2]
    d3 = q3 - BEAM_LENGTH / 2                      # beam COM radius
    c2 = -b[1]["com"][1]                           # carriage COM radius
    M = np.zeros((4, 4))
    M[0, 0] = I1 + I2 + m2 * c2 ** 2 + I3 + m3 * d3 ** 2 + I4 + Ib + (m4 + mp) * q3 ** 2
    M[1, 1] = m2 + m3 + m4 + mp
    M[2, 2] = m3 + m4 + mp
    M[3, 3] = I4 + Ib
    M[0, 3] = M[3, 0] = -(I4 + Ib)
    g = np.array([0.0, (m2 + m3 + m4 + mp) * G, 0.0, 0.0])
    h = m3 * d3 + (m4 + mp) * q3                   # (1/2) dM11/dq3
    Cqd = np.array([2 * h * qd[0] * qd[2], 0.0, -h * qd[0] ** 2, 0.0])
    return M, Cqd, g


def inverse_dynamics_fast(q, qd, qdd, payload=0.0, friction=True):
    M, Cqd, g = dynamics_closed_form(q, qd, payload)
    tau = M @ qdd + Cqd + g
    return tau + FRICTION_VISCOUS * qd if friction else tau


def forward_dynamics_fast(q, qd, tau, payload=0.0, friction=True):
    M, Cqd, g = dynamics_closed_form(q, qd, payload)
    rhs = tau - Cqd - g - (FRICTION_VISCOUS * qd if friction else 0.0)
    return np.linalg.solve(M, rhs)


# Actuator ratings chosen in 07_trajectory.py (peak effort the drive can deliver)
# base [N*m], lift [N], extension [N], wrist [N*m]
TAU_PEAK = np.array([120.0, 500.0, 100.0, 2.0])


# =============================================================================
# Lesson 8: time laws  (book Ch. 3)
# Book: RVC3 Sec. 3.3, 7.3.
# =============================================================================

QUINTIC_V = 1.875        # peak of ds/dt for s(t) quintic, times T
QUINTIC_A = 5.7735       # peak of d2s/dt2, times T^2


def quintic(t, T):
    """Rest-to-rest quintic time law s(t) in [0, 1] and its derivatives."""
    tau = np.clip(np.asarray(t, float) / T, 0, 1)
    s = 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
    sd = (30 * tau ** 2 - 60 * tau ** 3 + 30 * tau ** 4) / T
    sdd = (60 * tau - 180 * tau ** 2 + 120 * tau ** 3) / T ** 2
    return s, sd, sdd


def quintic_min_time(dq, vmax=QD_MAX, amax=QDD_MAX):
    """Smallest T so that a quintic move dq respects the speed and acceleration limits."""
    dq = np.abs(np.asarray(dq, float))
    return float(np.max(np.maximum(QUINTIC_V * dq / vmax, np.sqrt(QUINTIC_A * dq / amax))))


def transfer_height(slot_index, adaptive=True):
    """TCP height for the transfer move to slot `slot_index`.

    v1 (adaptive=False): one fixed height that clears the highest possible stack.
    v2 (adaptive=True) : clear only what is already on the pallet and the AGV deck.
    """
    deck = DECK_TOP + BOX_SIZE / 2 + CLEARANCE          # lift box off the deck
    if not adaptive:
        top = PALLET_TOP + N_LAYERS * BOX_SIZE
    else:
        per_layer = len(PALLET_X) * len(PALLET_Y)
        layer, pos = divmod(slot_index, per_layer)
        top = PALLET_TOP + BOX_SIZE * (layer + (1 if pos > 0 else 0))
    return max(deck, top + BOX_SIZE / 2 + CLEARANCE)


def plan_cycle(slot_index, pick_yaw=0.0, place_yaw=0.0, adaptive=True, dt=0.01,
               grip_time=0.4):
    """Multi-segment joint-space plan of one pick-and-place cycle (RVC3 3.3.3).

    Cycle: hover over pick -> down -> grip -> up -> transfer -> down -> release -> up
    -> transfer back.  Every segment is a rest-to-rest quintic with the shortest
    duration that respects QD_MAX and QDD_MAX (all joints synchronised).
    Returns dict with t, q, qd, qdd, payload flag and the segment list.
    """
    slot = pallet_slots()[slot_index]
    zt = transfer_height(slot_index, adaptive)
    p_pick_hover = np.r_[PICK_CENTER[:2], zt]
    p_place_hover = np.r_[slot[:2], zt]
    q_a = ik(p_pick_hover, pick_yaw, q_ref=np.array([0, 1.5, 0.9, 0]))
    q_b = ik(PICK_CENTER, pick_yaw, q_ref=q_a)
    q_c = ik(p_place_hover, place_yaw, q_ref=q_a)
    q_d = ik(slot, place_yaw, q_ref=q_c)
    segs = [("down to pick", q_a, q_b, False), ("grip", q_b, q_b, False),
            ("lift box", q_b, q_a, True), ("transfer", q_a, q_c, True),
            ("down to place", q_c, q_d, True), ("release", q_d, q_d, True),
            ("up", q_d, q_c, False), ("return", q_c, q_a, False)]
    T_list, Q, QD, QDD, PAY, names = [], [], [], [], [], []
    t0 = 0.0
    seg_info = []
    for name, qs, qe, carry in segs:
        dq = qe - qs
        if name in ("grip", "release"):
            T = grip_time
        else:
            T = np.ceil(quintic_min_time(dq) / 0.05) * 0.05
        tt = np.arange(0, T, dt)
        s, sd, sdd = quintic(tt, T)
        Q.append(qs + np.outer(s, dq))
        QD.append(np.outer(sd, dq))
        QDD.append(np.outer(sdd, dq))
        PAY.append(np.full(len(tt), carry))
        seg_info.append(dict(name=name, t0=t0, T=T))
        t0 += T
    Q.append(q_a[None, :])
    QD.append(np.zeros((1, 4)))
    QDD.append(np.zeros((1, 4)))
    PAY.append(np.array([False]))
    q = np.vstack(Q)
    return dict(t=np.arange(len(q)) * dt, q=q, qd=np.vstack(QD), qdd=np.vstack(QDD),
                carry=np.concatenate(PAY), segments=seg_info, T=t0, transfer_z=zt,
                slot=slot)


# =============================================================================
# Drawing helpers (3D)
# =============================================================================


def box_corners(center, yaw, size=BOX_SIZE):
    """8 corner points of a box (cube) with centre `center` and yaw angle."""
    h = size / 2
    c = np.array([[sx, sy, sz] for sz in (-h, h) for sy in (-h, h) for sx in (-h, h)])
    return (rotz(yaw) @ c.T).T + center


def draw_box(ax, center, yaw=0.0, size=BOX_SIZE, color="#c8a165", alpha=0.35, edge="#7a5a2b"):
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    P = box_corners(center, yaw, size)
    faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]
    ax.add_collection3d(Poly3DCollection([[P[i] for i in f] for f in faces],
                                         facecolor=color, edgecolor=edge, alpha=alpha, lw=0.6))


def draw_frame(ax, T, length=0.15, label=None, lw=1.5):
    o = T[:3, 3]
    for k, c in enumerate(["#d62728", "#2ca02c", "#1f77b4"]):
        a = T[:3, k] * length
        ax.plot([o[0], o[0] + a[0]], [o[1], o[1] + a[1]], [o[2], o[2] + a[2]], color=c, lw=lw)
    if label:
        ax.text(*(o + 0.03), label, fontsize=8)


def draw_arm(ax, q, color="#34495e", grip_open=0.36, box=False, alpha=1.0, lw=4):
    """Stick drawing of the arm at configuration q."""
    Ts = link_transforms(q)
    T4 = Ts[3]
    radial = np.array([np.cos(q[0]), np.sin(q[0]), 0.0])
    # column (Link 1)
    ax.plot([0, 0], [0, 0], [0, COLUMN_HEIGHT], color=color, lw=lw + 3, alpha=alpha,
            solid_capstyle="butt")
    # carriage (Link 2)
    zc = q[1]
    ax.plot([0, 0.18 * radial[0]], [0, 0.18 * radial[1]], [zc, zc], color="#e67e22",
            lw=lw + 4, alpha=alpha)
    # arm beam (Link 3)
    a, b = (q[2] - BEAM_LENGTH) * radial, q[2] * radial
    ax.plot([a[0], b[0]], [a[1], b[1]], [zc, zc], color="#2980b9", lw=lw, alpha=alpha)
    # wrist + gripper body
    w = T4[:3, 3]
    zdir = T4[:3, 2]
    g0, g1 = w + GRIP_BODY[0] * zdir, w + GRIP_BODY[1] * zdir
    ax.plot([w[0], g0[0]], [w[1], g0[1]], [w[2], g0[2]], color="#7f8c8d", lw=lw, alpha=alpha)
    xT = fk(q)[:3, 0]
    gb = [g0 - 0.5 * grip_open * xT - 0.02 * xT, g0 + 0.5 * grip_open * xT + 0.02 * xT]
    ax.plot([gb[0][0], gb[1][0]], [gb[0][1], gb[1][1]], [g0[2], g0[2]], color="#7f8c8d",
            lw=lw, alpha=alpha)
    for s in (-1, 1):
        f0 = g0 + s * 0.5 * grip_open * xT
        f1 = f0 + (FINGER_TIP - GRIP_BODY[0]) * zdir
        ax.plot([f0[0], f1[0]], [f0[1], f1[1]], [f0[2], f1[2]], color="#c0392b", lw=lw - 1,
                alpha=alpha)
    if box:
        draw_box(ax, fk(q)[:3, 3], tool_yaw(q), alpha=0.6 * alpha)


def set_axes_equal(ax, lim=((-1.6, 1.6), (-1.0, 1.8), (0, 2.2))):
    ax.set_xlim(*lim[0])
    ax.set_ylim(*lim[1])
    ax.set_zlim(*lim[2])
    ax.set_box_aspect([lim[0][1] - lim[0][0], lim[1][1] - lim[1][0], lim[2][1] - lim[2][0]])
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")


def draw_cell(ax, stacked=None):
    """Draw the docked AGV, the pallet and (optionally) stacked boxes."""
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    def slab(x0, x1, y0, y1, z0, z1, color, alpha=0.25):
        P = np.array([[x, y, z] for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)])
        faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4],
                 [1, 3, 7, 5]]
        ax.add_collection3d(Poly3DCollection([[P[i] for i in f] for f in faces],
                                             facecolor=color, edgecolor="#555", alpha=alpha,
                                             lw=0.4))
    slab(0.35, 1.45, -0.30, 0.30, 0.10, DECK_TOP, "#5d6d7e", 0.25)      # docked AGV
    slab(-0.60, 0.60, 0.60, 1.40, 0.0, PALLET_TOP, "#d4ac6e")         # pallet
    if stacked is not None:
        for c in stacked:
            draw_box(ax, c, 0.0, alpha=0.25)


# =============================================================================
# Output helpers
# =============================================================================

import json as _json
import os as _os

ROOT = _os.path.dirname(_os.path.abspath(__file__))
FIG_DIR = _os.path.join(ROOT, "figures")
RES_DIR = _os.path.join(ROOT, "results")


def savefig(fig, name):
    _os.makedirs(FIG_DIR, exist_ok=True)
    path = _os.path.join(FIG_DIR, name)
    fig.savefig(path, dpi=130, bbox_inches="tight")
    print(f"  figure  -> figures/{name}")


def save_results(name, data):
    """Write a dict of numbers to results/<name>.json (used by 09_verification.py)."""
    _os.makedirs(RES_DIR, exist_ok=True)

    def conv(o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating, np.integer)):
            return o.item()
        if isinstance(o, np.bool_):
            return bool(o)
        raise TypeError(type(o))
    with open(_os.path.join(RES_DIR, name + ".json"), "w") as f:
        _json.dump(data, f, indent=2, default=conv)
    print(f"  results -> results/{name}.json")


def load_results(name):
    with open(_os.path.join(RES_DIR, name + ".json")) as f:
        return _json.load(f)
