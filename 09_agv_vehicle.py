"""
09_agv_vehicle.py -- Book Ch. 4 (Mobile Robot Vehicles)

The boxes reach the arm on an AGV (differentially-steered vehicle).  This script
models the vehicle and designs the docking manoeuvre next to the arm:

  * kinematic model and wheel speeds, the nonholonomic constraint      RVC3 4.1.2, 4.3.1
  * moving to a point vs moving to a pose (polar-coordinate controller) RVC3 4.1.1
  * docking accuracy (R10) and what it means for the arm's grasp
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import arm as A
import agv as V

np.set_printoptions(precision=3, suppress=True)
print("09  AGV vehicle model and docking (Ch. 4)")

print(f"""
Differential drive:  x_dot = v cos(th),  y_dot = v sin(th),  th_dot = w
  wheels: w_R = (v + w W/2) / r,  w_L = (v - w W/2) / r     (r = {V.WHEEL_R} m, W = {V.TRACK_W} m)
  nonholonomic constraint: x_dot sin(th) - y_dot cos(th) = 0  (no sideways motion)
  -> 3 configuration variables (x, y, th) but only 2 inputs (v, w): the AGV can reach
     any pose, but not along any path.  Limits: v <= {V.V_MAX} m/s, w <= {V.W_MAX} rad/s,
     wheel speed <= {V.WHEEL_MAX:.1f} rad/s.""")

goal = V.dock_pose()
print(f"Dock pose in {{W}} (box on the arm's pick point): {goal[:2]} m, heading "
      f"{np.rad2deg(goal[2]):.0f} deg")


def run(x0, mode, dt=0.02, T=25.0):
    x = x0.copy()
    X, U = [x.copy()], []
    for _ in range(int(T / dt)):
        if mode == "pose":
            v, w = V.pose_controller(x, goal)
        else:  # moving to a point (RVC3 4.1.1.1): heading towards the goal
            d = goal[:2] - x[:2]
            v, w = V.clamp_cmd(0.6 * np.hypot(*d), 2.0 * A.wrap(np.arctan2(d[1], d[0]) - x[2]))
        if np.hypot(*(goal[:2] - x[:2])) < 0.003 and (mode == "point" or abs(A.wrap(goal[2] - x[2])) < 0.005):
            break
        x = V.unicycle_step(x, v, w, dt)
        X.append(x.copy())
        U.append([v, w, *V.wheel_speeds(v, w)])
    return np.array(X), np.array(U)


starts = [V.predock_pose(), V.predock_pose() + [0.8, 0.3, -0.6], V.predock_pose() + [-0.9, 0.4, 0.7],
          V.predock_pose() + [1.2, 1.0, 1.2], V.predock_pose() + [-0.5, 1.5, -1.0]]
results = {"pose": [], "point": []}
for mode in results:
    for x0 in starts:
        X, U = run(x0, mode)
        e_p = np.hypot(*(X[-1, :2] - goal[:2]))
        e_th = abs(A.wrap(X[-1, 2] - goal[2]))
        results[mode].append(dict(X=X, U=U, e_p=e_p, e_th=e_th, T=len(U) * 0.02))
    ep = max(r["e_p"] for r in results[mode])
    eth = max(r["e_th"] for r in results[mode])
    print(f"\nMoving to a {mode}: final position error max {1000 * ep:.1f} mm, heading error max "
          f"{np.rad2deg(eth):.1f} deg, time {max(r['T'] for r in results[mode]):.1f} s")
print("  -> the point controller leaves an arbitrary heading: the box would arrive rotated and")
print("     maybe outside the arm's +-20 deg yaw range; the pose controller fixes x, y AND th.")
wheel_peak = max(np.abs(r["U"][:, 2:]).max() for r in results["pose"])
print(f"  peak wheel speed {wheel_peak:.1f} rad/s (limit {V.WHEEL_MAX:.1f})")

e_p = max(r["e_p"] for r in results["pose"])
e_th = max(r["e_th"] for r in results["pose"])
# box pose in the arm frame after docking (Lesson 3 chain)
x_end = results["pose"][0]["X"][-1]
T_W_agv = A.transl(x_end[0], x_end[1], A.PICK_CENTER[2]) @ A.trotz(x_end[2])
T_B_box = A.T_inv(V.T_WB) @ T_W_agv
print(f"\nBox pose seen by the arm: B_T_box = B_T_W W_T_agv -> p = {T_B_box[:3, 3]},"
      f" yaw = {np.rad2deg(np.arctan2(T_B_box[1, 0], T_B_box[0, 0])):.2f} deg"
      " (= 0 deg for a square box, 90 deg symmetry)")
print("  the point controller also lets the AGV body swing into the fenced cell (left figure).")

A.save_results("09_agv_vehicle", dict(dock=goal, pose_err_pos=e_p, pose_err_heading=e_th,
                                      point_err_heading=max(r["e_th"] for r in results["point"]),
                                      wheel_peak=wheel_peak, wheel_max=V.WHEEL_MAX,
                                      dock_time_max=max(r["T"] for r in results["pose"])))

# --- Figure ------------------------------------------------------------------------
fig, axs = plt.subplots(1, 3, figsize=(17, 5.6))
grid, rects = V.make_map()


def draw_agv(ax, x, color="#34495e", alpha=0.5):
    c, s = np.cos(x[2]), np.sin(x[2])
    R = np.array([[c, -s], [s, c]])
    pts = np.array([[-1, -1], [1, -1], [1.25, 0], [1, 1], [-1, 1]]) * [V.AGV_LEN / 2, V.AGV_WID / 2]
    ax.add_patch(Polygon((R @ pts.T).T + x[:2], closed=True, fc=color, alpha=alpha, ec="k"))


for ax, mode in zip(axs[:2], ["point", "pose"]):
    for (x0, y0, x1, y1) in rects:
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, color="#7f8c8d", alpha=0.6))
    ax.plot(*V.ARM_BASE_W, "ko", ms=10)
    ax.text(V.ARM_BASE_W[0] - 1.2, V.ARM_BASE_W[1] - 0.9, "arm + pallet\n(fenced)", fontsize=8)
    for r in results[mode]:
        ax.plot(r["X"][:, 0], r["X"][:, 1], lw=1.5)
        draw_agv(ax, r["X"][0], "#95a5a6", 0.3)
        draw_agv(ax, r["X"][-1], "#e67e22", 0.25)
    ax.plot(*goal[:2], "r+", ms=14, mew=2)
    ax.set_xlim(1.5, 7.0)
    ax.set_ylim(4.0, 11.0)
    ax.set_aspect("equal")
    ax.set_xlabel("x_W [m]")
    ax.set_ylabel("y_W [m]")
    eth = max(r["e_th"] for r in results[mode])
    ax.set_title(f"Moving to a {mode}: final heading error up to {np.rad2deg(eth):.1f}°"
                 + ("\n" + r"$v = k_\rho \rho$, $\omega = k_\alpha \alpha + k_\beta \beta$" if mode == "pose"
                    else "\n" + r"$v = k_v d$, $\omega = k_h (\theta^* - \theta)$"))

ax = axs[2]
r = results["pose"][3]
tt = np.arange(len(r["U"])) * 0.02
ax.plot(tt, r["U"][:, 0], label="v [m/s]")
ax.plot(tt, r["U"][:, 1], label=r"$\omega$ [rad/s]")
ax.plot(tt, r["U"][:, 2] / V.WHEEL_MAX, "--", label="right wheel / limit")
ax.plot(tt, r["U"][:, 3] / V.WHEEL_MAX, "--", label="left wheel / limit")
ax.axhline(1, color="r", ls=":")
ax.axhline(-1, color="r", ls=":")
ax.set_xlabel("t [s]")
ax.set_title("Docking commands (one start pose)\nwheel speeds stay inside the limits")
ax.legend(fontsize=8)
fig.tight_layout()
A.savefig(fig, "09_agv_docking.png")
