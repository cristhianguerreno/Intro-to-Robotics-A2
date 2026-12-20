"""
09_agv.py -- Book Chapters 4, 5 and 6 at a basic level: the AGV that brings the boxes

  Ch. 4  differential-drive model, wheel speeds, "move to a point" controller
  Ch. 5  occupancy-grid map, obstacles grown by the AGV size, distance-transform path
  Ch. 6  dead reckoning: the odometry error grows with the distance driven; a marker
         at the dock resets the position before the last metres
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import arm as A
import agv as V

np.set_printoptions(precision=3, suppress=True)
print("09  AGV: vehicle model (Ch. 4), path (Ch. 5), odometry (Ch. 6)")

# --- Ch. 4: model --------------------------------------------------------------------
print(f"""
Ch. 4  Differential drive (two driven wheels, r = {V.WHEEL_R} m, W = {V.TRACK_W} m)
  x_dot = v cos(th),  y_dot = v sin(th),  th_dot = w
  wheel speeds: w_R = (v + w W/2) / r,   w_L = (v - w W/2) / r
  the AGV cannot move sideways: x_dot sin(th) - y_dot cos(th) = 0 (nonholonomic)
  example: v = 0.5 m/s, w = 0.4 rad/s -> wheels = {np.round(V.wheel_speeds(0.5, 0.4), 2)} rad/s
  AGV {V.AGV_LEN} x {V.AGV_WID} m, deck at {A.DECK_TOP} m (the box centre is at z = {A.PICK_CENTER[2]} m)
  limits: v <= {V.V_MAX} m/s, w <= {V.W_MAX} rad/s
  controller 'move to a point': v = k_v d,  w = k_h (theta* - theta),  k_v = {V.K_V}, k_h = {V.K_H}
  (d = distance to the waypoint, theta* = direction towards it; it slows down when it is not facing it)""")

# --- Ch. 5: map and path -------------------------------------------------------------
grid = V.make_map()
occ = V.grow_obstacles(grid)
goal = V.approach_pose()
D = V.distance_transform(occ, goal[:2])
P = V.dt_path(D, V.START[:2])
W = V.waypoints_from_path(P, occ)
print(f"\nCh. 5  Map {V.MAP_W} x {V.MAP_H} m in cells of {V.CELL} m; obstacles grown by the AGV radius"
      f" {V.AGV_RADIUS} m so the AGV can be planned as a point.")
print(f"  distance-transform path from the shelves {V.START[:2]} to the dock lane {goal[:2]}:"
      f" {V.path_length(P):.2f} m, {len(P)} cells -> {len(W)} waypoints ({V.path_length(W):.2f} m)")

free_cells = int(np.isfinite(D).sum())
far = np.unravel_index(np.argmax(np.where(np.isfinite(D), D, -1)), D.shape)
P_far = V.dt_path(D, V.to_xy(far))
print(f"  the same distance transform ({free_cells} free cells reached) gives the path from ANY start,"
      f" e.g. from the farthest cell {V.to_xy(far)}: {V.path_length(P_far):.2f} m")

wps = np.vstack([np.c_[W[:-1], np.full(len(W) - 1, np.nan)], goal, V.dock_pose()])
X, T = V.drive_waypoints(V.START, wps)
dock = V.dock_pose()
e_pos = np.hypot(*(X[-1, :2] - dock[:2]))
e_th = abs(A.wrap(X[-1, 2] - dock[2]))
dX = np.diff(X, axis=0) / 0.05
v_hist = np.hypot(dX[:, 0], dX[:, 1])
w_hist = np.array([A.wrap(a) for a in np.diff(X[:, 2])]) / 0.05
wheels = np.array([V.wheel_speeds(a, b) for a, b in zip(v_hist, w_hist)])


def collision_free(x):
    c, s = np.cos(x[2]), np.sin(x[2])
    for u in np.linspace(-V.AGV_LEN / 2, V.AGV_LEN / 2, 12):
        for w in np.linspace(-V.AGV_WID / 2, V.AGV_WID / 2, 5):
            if grid[V.to_cell(x[:2] + [c * u - s * w, s * u + c * w])]:
                return False
    return True


clear = all(collision_free(x) for x in X[::4])
print(f"  driven with 'move to a point' between the waypoints: {T:.1f} s, final error at the dock"
      f" {1000 * e_pos:.0f} mm and {np.rad2deg(e_th):.1f} deg, AGV never touches an obstacle: {clear}")

print("\nCh. 4  Docking:")
print(f"  manoeuvre: stop on the dock lane at {goal[:2]}, turn on the spot to {np.rad2deg(goal[2]):.0f} deg"
      f" (facing the arm), drive straight {V.APPROACH_DIST} m into the dock")
R10_POS, R10_ANG = 0.030, 3.0
r10 = clear and e_pos <= R10_POS and np.rad2deg(e_th) <= R10_ANG
print(f"  R10: dock error {1000 * e_pos:.0f} mm <= {1000 * R10_POS:.0f} mm and {np.rad2deg(e_th):.1f} deg"
      f" <= {R10_ANG:.0f} deg, no collision -> {'PASS' if r10 else 'FAIL'}")
T_B_box = V.box_pose_in_arm(X[-1])
yaw_box = np.arctan2(T_B_box[1, 0], T_B_box[0, 0])
yaw_sym = (yaw_box + np.pi / 4) % (np.pi / 2) - np.pi / 4        # a square box repeats every 90 deg
print(f"  link to the arm: B_T_box = (W_T_B)^-1 W_T_AGV -> p = {T_B_box[:3, 3]} m, yaw = {np.rad2deg(yaw_box):.1f} deg"
      f" (= {np.rad2deg(yaw_sym):.1f} deg for a square box; the wrist corrects up to"
      f" +-{np.rad2deg(A.PICK_YAW_RANGE):.0f} deg)")

# --- Ch. 6: odometry ------------------------------------------------------------------
dist = float(np.sum(np.hypot(*np.diff(X[:, :2], axis=0).T)))
rng = np.random.default_rng(1)
k_last = int(np.argmin(np.hypot(*(X[:, :2] - goal[:2]).T)))   # where the AGV sees the dock marker
err_odo, err_marker, est_marker, est_paths = [], [], [], []
for run in range(30):
    Xe = V.dead_reckoning(X, rng)
    est_paths.append(Xe)
    err_odo.append(Xe[-1, :2] - X[-1, :2])
    # the marker at the dock resets the estimate to within 5 mm, then odometry again
    X_last = X[k_last:]
    Xe2 = V.dead_reckoning(X_last, rng)
    mk = rng.normal(0, V.MARKER_SIGMA, 2)
    err_marker.append(Xe2[-1, :2] - X_last[-1, :2] + mk)
    est_marker.append(np.r_[Xe2[-1, :2] + mk, Xe2[-1, 2]])
err_odo, err_marker = np.array(err_odo) * 1000, np.array(err_marker) * 1000
cap = 30.0
in_odo = np.mean(np.all(np.abs(err_odo) <= cap, axis=1))
in_mark = np.mean(np.all(np.abs(err_marker) <= cap, axis=1))
print(f"\nCh. 6  Dead reckoning over {dist:.1f} m (30 runs with odometry noise {100 * V.ODO_K_D:.0f} % of the distance):")
print(f"  odometry only : mean error {np.mean(np.hypot(*err_odo.T)):.0f} mm, max {np.max(np.hypot(*err_odo.T)):.0f} mm"
      f" -> {100 * in_odo:.0f} % of boxes inside the gripper range (+-{cap:.0f} mm)")
print(f"  marker at dock: mean error {np.mean(np.hypot(*err_marker.T)):.1f} mm, max {np.max(np.hypot(*err_marker.T)):.1f} mm"
      f" -> {100 * in_mark:.0f} % inside")
print("  -> the error of odometry grows with distance, so the AGV corrects its position with a")
print(f"     marker (landmark) at the dock before the last {V.APPROACH_DIST} m.")
T_hat = V.box_pose_in_arm(est_marker[0])
print(f"  link to the arm: B_T_box from the ESTIMATED AGV pose (run 1, with marker) -> p = {T_hat[:3, 3]} m,"
      f" {1000 * np.linalg.norm(T_hat[:3, 3] - T_B_box[:3, 3]):.1f} mm from the true box position"
      f" (gripper range +-{cap:.0f} mm)")

A.save_results("09_agv", dict(path_len=V.path_length(P), waypoints=len(W), drive_time=T,
                              dock_err_pos=e_pos, dock_err_heading=e_th, collision_free=clear,
                              odo_mean_err_mm=np.mean(np.hypot(*err_odo.T)),
                              marker_max_err_mm=np.max(np.hypot(*err_marker.T)),
                              inside_odo=in_odo, inside_marker=in_mark, box_p_arm=T_B_box[:3, 3],
                              box_yaw_sym_deg=np.rad2deg(yaw_sym),
                              wheel_peak=np.abs(wheels).max()))

# --- Figure ------------------------------------------------------------------------
fig, axs = plt.subplots(1, 3, figsize=(17, 5.2), gridspec_kw=dict(width_ratios=[1.3, 1, 1]))
ext = [0, V.MAP_W, 0, V.MAP_H]
ax = axs[0]
im = ax.imshow(np.ma.masked_invalid(D), origin="lower", extent=ext, cmap="viridis", alpha=0.8)
ax.imshow(np.ma.masked_where(~occ, occ), origin="lower", extent=ext, cmap="Greys", alpha=0.3,
          vmin=0, vmax=1.5)
ax.imshow(np.ma.masked_where(~grid, grid), origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=1)
fig.colorbar(im, ax=ax, label="distance to the dock lane [m]", shrink=0.8)
ax.plot(P[:, 0], P[:, 1], "w:", lw=1.5, label="grid path")
ax.plot(W[:, 0], W[:, 1], "wo", ms=5, label="waypoints")
ax.plot(X[:, 0], X[:, 1], "r-", lw=2, label="driven")


def draw_agv(x, color):
    c, s = np.cos(x[2]), np.sin(x[2])
    pts = np.array([[-1, -1], [1, -1], [1.25, 0], [1, 1], [-1, 1]]) * [V.AGV_LEN / 2, V.AGV_WID / 2]
    ax.add_patch(Polygon(pts @ np.array([[c, s], [-s, c]]) + x[:2], fc=color, ec="k", alpha=0.7))


draw_agv(V.START, "#f1c40f")
draw_agv(X[-1], "#e67e22")
ax.text(V.START[0] + 0.5, V.START[1], "shelves\n(start)", color="w", fontsize=8)
ax.text(2.4, 4.0, "arm cell", fontsize=9)
ax.set_title("Ch. 5: distance transform and path; Ch. 4: driven path")
ax.legend(fontsize=8, loc="upper right")
ax.set_xlabel("x_W [m]")
ax.set_ylabel("y_W [m]")

ax = axs[1]
tt = np.arange(len(v_hist)) * 0.05
ax.plot(tt, v_hist, label="v [m/s]")
ax.plot(tt, w_hist, label=r"$\omega$ [rad/s]")
ax.plot(tt, wheels[:, 0] / 10, "--", label="right wheel [10 rad/s]")
ax.plot(tt, wheels[:, 1] / 10, "--", label="left wheel [10 rad/s]")
ax.set_xlabel("t [s]")
ax.legend(fontsize=8)
ax.set_title("Ch. 4: speeds and wheel speeds\n(turn on the spot = wheels in opposite directions)")

ax = axs[2]
ax.scatter(err_odo[:, 0], err_odo[:, 1], s=15, c="#c0392b", label="odometry only")
ax.scatter(err_marker[:, 0], err_marker[:, 1], s=15, c="#27ae60", label="marker at the dock")
ax.add_patch(plt.Rectangle((-cap, -cap), 2 * cap, 2 * cap, fill=False, ls="--",
                           label="gripper range ±30 mm"))
ax.set_aspect("equal")
lim = max(60, 1.1 * np.abs(err_odo).max())
ax.set_xlim(-lim, lim)
ax.set_ylim(-lim, lim)
ax.set_xlabel("x error at the dock [mm]")
ax.set_ylabel("y error [mm]")
ax.legend(fontsize=8)
ax.set_title("Ch. 6: position error of the box at the dock\n(30 runs with odometry noise)")
fig.tight_layout()
A.savefig(fig, "09_agv.png")
