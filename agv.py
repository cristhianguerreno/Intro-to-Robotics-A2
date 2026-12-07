"""
agv.py -- models of the mobile robot (AGV) that brings the boxes to the arm.

Book chapters 4-6 (Corke RVC3):
  Ch. 4  differentially-steered vehicle: kinematics and motion control
  Ch. 5  map-based navigation: occupancy grid, distance transform, A*
  Ch. 6  localization: odometry (dead reckoning) and an EKF with a landmark map

All poses are x = (x, y, theta) in the warehouse frame {W}; the arm base {B} sits at
T_WB = (ARM_BASE_W, 90 deg) and the AGV docks next to it (see dock_pose()).
"""

import heapq
import numpy as np
import arm as A

# --- AGV design data ------------------------------------------------------------
WHEEL_R = 0.10          # wheel radius [m]
TRACK_W = 0.50          # distance between the wheels [m]
AGV_LEN, AGV_WID = 1.10, 0.60
AGV_RADIUS = 0.63       # circle that contains the footprint [m]
V_MAX = 1.0             # [m/s]
W_MAX = 1.5             # [rad/s]
WHEEL_MAX = (V_MAX + W_MAX * TRACK_W / 2) / WHEEL_R    # wheel speed limit [rad/s]

# --- warehouse ------------------------------------------------------------------
MAP_W, MAP_H, CELL = 20.0, 12.0, 0.10       # map size [m] and grid resolution [m]
ARM_BASE_W = np.array([4.0, 6.0])           # arm base position in {W}
T_WB = A.transl(*ARM_BASE_W, 0) @ A.trotz(np.pi / 2)


def dock_pose():
    """Docking pose: the AGV centre (= box) lands on the arm's pick point PICK_CENTER.
    The AGV drives in heading towards the arm (theta = heading of -x_B in {W})."""
    p = (T_WB @ np.r_[A.PICK_CENTER[:2], 0, 1])[:3]
    heading = np.arctan2(*(T_WB[:3, :3] @ np.array([-1.0, 0, 0]))[1::-1])
    return np.array([p[0], p[1], heading])


def predock_pose(dist=1.7):
    """Pose `dist` metres before the dock on the approach line (end of the planned path)."""
    d = dock_pose()
    return d - np.array([dist * np.cos(d[2]), dist * np.sin(d[2]), 0.0])


START_POSES = {"shelf A": np.array([11.0, 3.0, np.pi / 2]),
               "shelf B": np.array([14.0, 9.0, -np.pi / 2]),
               "shelf C": np.array([16.5, 6.0, np.pi])}


def unicycle_step(x, v, w, dt):
    """Kinematic model (RVC3 4.1.2):  x_dot = v cos th, y_dot = v sin th, th_dot = w."""
    return x + dt * np.array([v * np.cos(x[2]), v * np.sin(x[2]), w])


def wheel_speeds(v, w):
    """Inverse kinematics of the differential drive: right and left wheel speeds."""
    return (v + w * TRACK_W / 2) / WHEEL_R, (v - w * TRACK_W / 2) / WHEEL_R


def clamp_cmd(v, w):
    """Respect V_MAX, W_MAX and the wheel speed limit (scale both together)."""
    v = np.clip(v, -V_MAX, V_MAX)
    w = np.clip(w, -W_MAX, W_MAX)
    wr, wl = wheel_speeds(v, w)
    s = max(1.0, abs(wr) / WHEEL_MAX, abs(wl) / WHEEL_MAX)
    return v / s, w / s


def pose_controller(x, goal, k_rho=0.6, k_alpha=2.0, k_beta=-0.6, backwards=False):
    """Moving to a pose (RVC3 4.1.1.4, polar coordinates rho, alpha, beta).
    Stable for k_rho > 0, k_beta < 0, k_alpha - k_rho > 0."""
    dx, dy = goal[0] - x[0], goal[1] - x[1]
    rho = np.hypot(dx, dy)
    alpha = A.wrap(np.arctan2(dy, dx) - x[2])
    beta = A.wrap(-x[2] - alpha + goal[2])
    v = k_rho * rho
    w = k_alpha * alpha + k_beta * beta
    return clamp_cmd(v, w)


def pure_pursuit(x, path, lookahead=0.8, v=0.8):
    """Follow a path (RVC3 4.1.1.3): steer towards a point `lookahead` ahead on it."""
    d = np.linalg.norm(path - x[:2], axis=1)
    i = int(np.argmin(d))
    j = i
    while j < len(path) - 1 and np.linalg.norm(path[j] - x[:2]) < lookahead:
        j += 1
    tgt = path[j]
    alpha = A.wrap(np.arctan2(tgt[1] - x[1], tgt[0] - x[0]) - x[2])
    curv = 2 * np.sin(alpha) / max(np.linalg.norm(tgt - x[:2]), 1e-6)
    v_cmd = v * max(0.3, np.cos(alpha))
    return clamp_cmd(v_cmd, v_cmd * curv), i


# --- occupancy grid -------------------------------------------------------------
def make_map():
    """Occupancy grid of the warehouse: True = occupied.  Returns grid and obstacle list."""
    nx, ny = int(MAP_W / CELL), int(MAP_H / CELL)
    grid = np.zeros((ny, nx), bool)
    rects = []
    # walls
    rects += [(0, 0, MAP_W, 0.2), (0, MAP_H - 0.2, MAP_W, MAP_H), (0, 0, 0.2, MAP_H),
              (MAP_W - 0.2, 0, MAP_W, MAP_H)]
    # shelf rows (storage), with aisles between them
    for k, x0 in enumerate([9.0, 12.0, 15.0]):
        rects.append((x0, 1.5, x0 + 1.0, 5.0))
        rects.append((x0, 7.0, x0 + 1.0, 10.5))
    # robot cell (fenced): arm column + pallet; the dock lane above it stays free
    rects.append((2.3, 4.5, 4.45, 6.25))
    rects.append((2.3, 6.25, 3.5, 6.8))
    rects.append((5.5, 0.2, 6.2, 3.8))      # charging station / wall stub
    rects.append((6.5, 8.0, 7.5, 11.8))     # packing table
    for (x0, y0, x1, y1) in rects:
        grid[int(y0 / CELL):int(np.ceil(y1 / CELL)), int(x0 / CELL):int(np.ceil(x1 / CELL))] = True
    return grid, rects


def inflate(grid, radius):
    """Configuration-space obstacles for a round robot: grow obstacles by `radius`
    (RVC3 5.4: plan for a point robot in the inflated map)."""
    r = int(np.ceil(radius / CELL))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = (xx ** 2 + yy ** 2) <= r ** 2
    out = grid.copy()
    for (dy, dx) in zip(*np.nonzero(disk)):
        dy, dx = dy - r, dx - r
        out |= np.roll(np.roll(grid, dy, 0), dx, 1)
    return out


NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, np.sqrt(2)), (1, -1, np.sqrt(2)), (-1, 1, np.sqrt(2)), (-1, -1, np.sqrt(2))]


def to_cell(p):
    return int(round(p[1] / CELL)), int(round(p[0] / CELL))


def to_xy(c):
    return np.array([c[1] * CELL, c[0] * CELL])


def distance_transform(occ, goal_xy):
    """Distance transform from the goal over free space (RVC3 5.4.1), 8-connected.
    Each free cell gets its path distance to the goal [m]; obstacles = inf."""
    D = np.full(occ.shape, np.inf)
    g = to_cell(goal_xy)
    D[g] = 0.0
    pq = [(0.0, g)]
    while pq:
        d, (i, j) = heapq.heappop(pq)
        if d > D[i, j]:
            continue
        for di, dj, c in NEIGH:
            a, b = i + di, j + dj
            if 0 <= a < occ.shape[0] and 0 <= b < occ.shape[1] and not occ[a, b]:
                nd = d + c * CELL
                if nd < D[a, b]:
                    D[a, b] = nd
                    heapq.heappush(pq, (nd, (a, b)))
    return D


def dt_path(D, start_xy):
    """Steepest descent on the distance transform from start to goal."""
    c = to_cell(start_xy)
    path = [c]
    while D[c] > 0:
        best = min(((D[c[0] + di, c[1] + dj], (c[0] + di, c[1] + dj)) for di, dj, _ in NEIGH
                    if 0 <= c[0] + di < D.shape[0] and 0 <= c[1] + dj < D.shape[1]))
        if best[0] >= D[c]:
            raise RuntimeError("no descent: start not connected to goal")
        c = best[1]
        path.append(c)
    return np.array([to_xy(p) for p in path])


def astar(occ, start_xy, goal_xy):
    """A* search with the Euclidean heuristic (RVC3 5.3, 5.7.1). Returns path, expanded."""
    s, g = to_cell(start_xy), to_cell(goal_xy)
    h = lambda c: CELL * np.hypot(c[0] - g[0], c[1] - g[1])
    G = {s: 0.0}
    parent = {s: None}
    pq = [(h(s), s)]
    closed = set()
    while pq:
        _, c = heapq.heappop(pq)
        if c in closed:
            continue
        closed.add(c)
        if c == g:
            break
        for di, dj, cost in NEIGH:
            n = (c[0] + di, c[1] + dj)
            if 0 <= n[0] < occ.shape[0] and 0 <= n[1] < occ.shape[1] and not occ[n]:
                nd = G[c] + cost * CELL
                if nd < G.get(n, np.inf):
                    G[n] = nd
                    parent[n] = c
                    heapq.heappush(pq, (nd + h(n), n))
    path, c = [], g
    while c is not None:
        path.append(to_xy(c))
        c = parent[c]
    return np.array(path[::-1]), len(closed)


def path_length(P):
    return float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))


def smooth_path(P, occ, step=1):
    """Shortcut smoothing: drop waypoints while the straight segment stays free."""
    def free(a, b):
        n = int(np.ceil(np.linalg.norm(b - a) / (CELL / 2))) + 1
        for s in np.linspace(0, 1, n):
            c = to_cell(a + s * (b - a))
            if occ[c]:
                return False
        return True
    out = [P[0]]
    i = 0
    while i < len(P) - 1:
        j = len(P) - 1
        while j > i + 1 and not free(P[i], P[j]):
            j -= 1
        out.append(P[j])
        i = j
    # resample densely for the path follower
    dense = [out[0]]
    for a, b in zip(out[:-1], out[1:]):
        n = max(int(np.linalg.norm(b - a) / 0.05), 1)
        dense += [a + (b - a) * s for s in np.linspace(0, 1, n + 1)[1:]]
    return np.array(dense)


# --- localization (Ch. 6) ------------------------------------------------------
LANDMARKS = np.array([[6.5, 4.0], [8.5, 6.0], [11.5, 6.0], [14.5, 6.0], [5.0, 3.6],
                      [5.6, 8.0], [17.5, 6.0], [7.0, 2.0]])   # reflectors on posts / pillars
SENSOR_RANGE = 6.0


def odometry_noise_cov(dd, dth):
    """Covariance of an odometry increment (distance dd, rotation dth): grows with motion."""
    return np.diag([(0.02 * abs(dd) + 1e-4) ** 2, (0.01 * abs(dd) + 0.005 * abs(dth) + 1e-4) ** 2])


def ekf_predict(x, P, dd, dth, V):
    """EKF prediction with the odometry model x+ = x + (dd cos th, dd sin th, dth)."""
    th = x[2]
    xn = x + np.array([dd * np.cos(th), dd * np.sin(th), dth])
    Fx = np.array([[1, 0, -dd * np.sin(th)], [0, 1, dd * np.cos(th)], [0, 0, 1]])
    Fv = np.array([[np.cos(th), 0], [np.sin(th), 0], [0, 1]])
    return xn, Fx @ P @ Fx.T + Fv @ V @ Fv.T


def range_bearing(x, lm):
    d = lm - x[:2]
    return np.array([np.hypot(*d), A.wrap(np.arctan2(d[1], d[0]) - x[2])])


def ekf_update(x, P, z, lm, W):
    """EKF update with a range-bearing observation of a known landmark (RVC3 6.2)."""
    d = lm - x[:2]
    r = np.hypot(*d)
    H = np.array([[-d[0] / r, -d[1] / r, 0], [d[1] / r ** 2, -d[0] / r ** 2, -1]])
    nu = z - range_bearing(x, lm)
    nu[1] = A.wrap(nu[1])
    S = H @ P @ H.T + W
    K = P @ H.T @ np.linalg.inv(S)
    return x + K @ nu, (np.eye(3) - K @ H) @ P


def footprint_clear(x, grid, n=12):
    """True if the AGV rectangle at pose x does not overlap an occupied cell."""
    c, s = np.cos(x[2]), np.sin(x[2])
    for u in np.linspace(-AGV_LEN / 2, AGV_LEN / 2, n):
        for w in np.linspace(-AGV_WID / 2, AGV_WID / 2, 5):
            p = x[:2] + [c * u - s * w, s * u + c * w]
            if grid[to_cell(p)]:
                return False
    return True


def plan_path(start_xy):
    """Inflated map + distance transform + descent + smoothing to the pre-dock pose."""
    grid, _ = make_map()
    occ = inflate(grid, AGV_RADIUS)
    D = distance_transform(occ, predock_pose()[:2])
    return smooth_path(dt_path(D, start_xy), occ)


def run_mission(start, path, dt=0.05, t_max=120.0):
    """Pure pursuit along `path` to the pre-dock pose, then the docking pose controller."""
    x = start.copy()
    X = [x.copy()]
    t, docking = 0.0, False
    goal, dock = predock_pose(), dock_pose()
    while t < t_max:
        if not docking and np.hypot(*(x[:2] - goal[:2])) > 0.35:
            v, w = pure_pursuit(x, path)[0]
        else:
            docking = True
            v, w = pose_controller(x, dock)
            if np.hypot(*(x[:2] - dock[:2])) < 0.005 and abs(A.wrap(x[2] - dock[2])) < 0.01:
                break
        x = unicycle_step(x, v, w, dt)
        X.append(x.copy())
        t += dt
    return np.array(X), t
