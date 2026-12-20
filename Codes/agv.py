"""
agv.py -- a simple model of the mobile robot (AGV) that brings the boxes to the arm.

Book chapters 4-6 (Corke RVC3), at a basic level:
  Ch. 4  differential-drive kinematics and a "move to a point" controller
  Ch. 5  occupancy-grid map and the distance-transform planner
  Ch. 6  dead reckoning: odometry error grows while the AGV drives

Poses are x = (x, y, theta) in the warehouse frame {W}.  The arm base {B} is at
T_WB = transl(4, 6, 0) Rz(90 deg).
"""

import heapq
import numpy as np
import arm as A

# --- AGV data -------------------------------------------------------------------
WHEEL_R = 0.10          # wheel radius r [m]
TRACK_W = 0.50          # distance between the two wheels W [m]
AGV_LEN, AGV_WID = 1.10, 0.60
AGV_RADIUS = 0.63       # circle around the AGV, used to grow the obstacles [m]
V_MAX = 0.8             # [m/s]
W_MAX = 1.5             # [rad/s]
K_V, K_H = 0.8, 2.5     # "move to a point" gains: v = K_V * distance, w = K_H * heading error
APPROACH_DIST = 1.5     # stop on the dock lane this far before the dock, turn on the spot, drive straight in [m]
ODO_K_D, ODO_K_TH = 0.02, 0.01   # odometry noise (Ch. 6): sigma = K * distance moved
MARKER_SIGMA = 0.005    # position accuracy of the dock marker [m]

# --- warehouse ------------------------------------------------------------------
MAP_W, MAP_H, CELL = 14.0, 10.0, 0.10       # map size [m] and grid cell [m]
ARM_BASE_W = np.array([4.0, 6.0])
T_WB = A.transl(*ARM_BASE_W, 0) @ A.trotz(np.pi / 2)
START = np.array([11.0, 2.0, np.pi / 2])    # AGV at the shelves, box loaded


def dock_pose():
    """AGV pose at the dock: its centre (= the box) is on the arm's pick point and it
    faces the arm (direction -x_B), so it arrives from +y_W."""
    p = (T_WB @ np.r_[A.PICK_CENTER[:2], 0, 1])[:2]
    return np.array([p[0], p[1], -np.pi / 2])


def approach_pose(dist=APPROACH_DIST):
    """Point on the dock lane, `dist` metres before the dock."""
    d = dock_pose()
    return np.array([d[0], d[1] + dist, d[2]])


def box_pose_in_arm(x_agv):
    """Link to the arm (Ch. 4, Ch. 6): pose of the box seen from the arm base {B}.

        B_T_box = (W_T_B)^-1 . W_T_AGV

    x_agv = (x, y, theta) of the AGV in {W}, real or estimated.  The box centre is the
    centre of the AGV deck, at the pick height."""
    W_T_AGV = A.transl(x_agv[0], x_agv[1], A.PICK_CENTER[2]) @ A.trotz(x_agv[2])
    return A.T_inv(T_WB) @ W_T_AGV


def unicycle_step(x, v, w, dt):
    """Kinematic model (RVC3 4.1.2):  x' = v cos th,  y' = v sin th,  th' = w."""
    return x + dt * np.array([v * np.cos(x[2]), v * np.sin(x[2]), w])


def wheel_speeds(v, w):
    """Right and left wheel speeds [rad/s] for a forward speed v and turn rate w."""
    return (v + w * TRACK_W / 2) / WHEEL_R, (v - w * TRACK_W / 2) / WHEEL_R


def go_to_point(x, target, k_v=K_V, k_h=K_H):
    """Moving to a point (RVC3 4.1.1.1): speed ~ distance, turn ~ heading error."""
    d = target[:2] - x[:2]
    if np.hypot(*d) < 0.05:          # very close: do not turn any more, just creep in
        return k_v * (d @ [np.cos(x[2]), np.sin(x[2])]), 0.0
    heading_err = A.wrap(np.arctan2(d[1], d[0]) - x[2])
    v = min(k_v * np.hypot(*d), V_MAX) * max(np.cos(heading_err), 0.0)  # slow when not facing
    w = np.clip(k_h * heading_err, -W_MAX, W_MAX)
    return v, w


def drive_waypoints(start, waypoints, dt=0.05, tol=0.15, t_max=200.0):
    """Drive through the waypoints (x, y, heading) one after the other.

    heading = nan: just pass near the point (within `tol`).
    heading given: stop on the point (2 cm), then turn on the spot to that heading.
    The last waypoint is the goal (stop within 1 cm)."""
    x = start.copy()
    X = [x.copy()]
    t, i = 0.0, 0
    while t < t_max and i < len(waypoints):
        wp = waypoints[i]
        last = i == len(waypoints) - 1
        stop = last or not np.isnan(wp[2])
        dist = np.hypot(*(wp[:2] - x[:2]))
        if dist < (0.01 if last else 0.02 if stop else tol):
            if stop and not last and abs(A.wrap(wp[2] - x[2])) > np.deg2rad(0.5):
                v, w = 0.0, np.clip(K_H * A.wrap(wp[2] - x[2]), -W_MAX, W_MAX)  # turn on the spot
            else:
                i += 1
                continue
        else:
            v, w = go_to_point(x, wp)
        x = unicycle_step(x, v, w, dt)
        x[2] = A.wrap(x[2])
        X.append(x.copy())
        t += dt
    return np.array(X), t


# --- map and planner (Ch. 5) -------------------------------------------------------
OBSTACLES = [
    (0, 0, MAP_W, 0.2), (0, MAP_H - 0.2, MAP_W, MAP_H), (0, 0, 0.2, MAP_H),
    (MAP_W - 0.2, 0, MAP_W, MAP_H),                  # walls
    (8.0, 3.5, 9.0, 9.8),                             # shelf row 1
    (12.0, 3.5, 13.0, 9.8),                           # shelf row 2
    (2.3, 4.5, 4.45, 6.25), (2.3, 6.25, 3.5, 6.8),    # fenced arm cell (arm + pallet)
    (5.5, 0.2, 6.2, 4.0),                             # wall stub
]


def make_map():
    """Occupancy grid: True = occupied."""
    grid = np.zeros((int(MAP_H / CELL), int(MAP_W / CELL)), bool)
    for (x0, y0, x1, y1) in OBSTACLES:
        grid[int(y0 / CELL):int(np.ceil(y1 / CELL)), int(x0 / CELL):int(np.ceil(x1 / CELL))] = True
    return grid


def grow_obstacles(grid, radius=AGV_RADIUS):
    """Grow every obstacle by the AGV radius, so the AGV can be planned as a point."""
    r = int(np.ceil(radius / CELL))
    out = grid.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                out |= np.roll(np.roll(grid, dy, 0), dx, 1)
    return out


def to_cell(p):
    return int(round(p[1] / CELL)), int(round(p[0] / CELL))


def to_xy(c):
    return np.array([c[1] * CELL, c[0] * CELL])


NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, np.sqrt(2)), (1, -1, np.sqrt(2)), (-1, 1, np.sqrt(2)), (-1, -1, np.sqrt(2))]


def distance_transform(occ, goal_xy):
    """Distance transform (RVC3 5.4.1): distance from every free cell to the goal."""
    D = np.full(occ.shape, np.inf)
    g = to_cell(goal_xy)
    D[g] = 0.0
    queue = [(0.0, g)]
    while queue:
        d, (i, j) = heapq.heappop(queue)
        if d > D[i, j]:
            continue
        for di, dj, c in NEIGH:
            a, b = i + di, j + dj
            if 0 <= a < occ.shape[0] and 0 <= b < occ.shape[1] and not occ[a, b]:
                if d + c * CELL < D[a, b]:
                    D[a, b] = d + c * CELL
                    heapq.heappush(queue, (D[a, b], (a, b)))
    return D


def dt_path(D, start_xy):
    """Path = always step to the neighbour with the smallest distance."""
    c = to_cell(start_xy)
    path = [c]
    while D[c] > 0:
        c = min(((c[0] + di, c[1] + dj) for di, dj, _ in NEIGH), key=lambda n: D[n])
        path.append(c)
    return np.array([to_xy(p) for p in path])


def waypoints_from_path(P, occ):
    """Keep few waypoints: from each kept point jump to the farthest path point that
    can be reached in a straight line without crossing an occupied cell."""
    def free(a, b):
        n = int(np.linalg.norm(b - a) / (CELL / 2)) + 2
        return not any(occ[to_cell(a + s * (b - a))] for s in np.linspace(0, 1, n))
    keep, i = [P[0]], 0
    while i < len(P) - 1:
        j = len(P) - 1
        while j > i + 1 and not free(P[i], P[j]):
            j -= 1
        keep.append(P[j])
        i = j
    return np.array(keep)


def path_length(P):
    return float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))


# --- odometry (Ch. 6) ---------------------------------------------------------------
def dead_reckoning(X_true, rng, k_d=ODO_K_D, k_th=ODO_K_TH):
    """Integrate noisy odometry increments.  Noise std grows with the distance moved:
    sigma_d = k_d * |dd|, sigma_th = k_th * |dd|.  Returns the estimated path."""
    d = np.diff(X_true, axis=0)
    dd = d[:, 0] * np.cos(X_true[:-1, 2]) + d[:, 1] * np.sin(X_true[:-1, 2])
    dth = A.wrap(d[:, 2])
    x = X_true[0].copy()
    Xe = [x.copy()]
    for a, b in zip(dd, dth):
        a_n = a + rng.normal(0, k_d * abs(a) + 1e-6)
        b_n = b + rng.normal(0, k_th * abs(a) + 1e-6)
        x = x + np.array([a_n * np.cos(x[2]), a_n * np.sin(x[2]), b_n])
        Xe.append(x.copy())
    return np.array(Xe)
