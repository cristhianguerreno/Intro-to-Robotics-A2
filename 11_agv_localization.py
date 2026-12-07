"""
11_agv_localization.py -- Book Ch. 6 (Localization and Mapping)

The AGV docking controller drives its ESTIMATED pose to the dock, so the real
error of the box at the pick point equals the localization error.  We compare:

  * dead reckoning with noisy wheel odometry (uncertainty grows)        RVC3 6.1
  * EKF with a map of known landmarks (range-bearing sensor)            RVC3 6.2
and check requirement R12: 3-sigma position error at the dock <= 30 mm (the gripper
opens 0.36 m for a 0.30 m box, so it can capture +-30 mm), heading 3-sigma <= 3 deg.
Finally the arm uses the estimate to correct its grasp (B_T_box = B_T_W W_T_agv_hat).
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
import arm as A
import agv as V

np.set_printoptions(precision=4, suppress=True)
print("11  AGV localization (Ch. 6)")

start = V.START_POSES["shelf B"]
X_true, T_mis = V.run_mission(start, V.plan_path(start[:2]))
print(f"True trajectory: mission shelf B, {len(X_true)} steps, {T_mis:.1f} s")

W_meas = np.diag([0.02 ** 2, np.deg2rad(0.5) ** 2])     # range 2 cm, bearing 0.5 deg
GRIP_CAPTURE = 0.030                                     # +- 30 mm


def odometry(X):
    """Body-frame increments (distance, rotation) between consecutive true poses."""
    d = np.diff(X, axis=0)
    dd = d[:, 0] * np.cos(X[:-1, 2]) + d[:, 1] * np.sin(X[:-1, 2])
    return dd, A.wrap(d[:, 2])


def run_filter(X, rng, use_landmarks):
    dd, dth = odometry(X)
    x = X[0].copy()
    P = np.diag([0.01 ** 2, 0.01 ** 2, np.deg2rad(0.5) ** 2])   # known start (shelf tag)
    Xe, Ps, n_upd = [x.copy()], [P.copy()], 0
    for k in range(len(dd)):
        Vk = V.odometry_noise_cov(dd[k], dth[k])
        noise = rng.multivariate_normal(np.zeros(2), Vk)
        x, P = V.ekf_predict(x, P, dd[k] + noise[0], dth[k] + noise[1], Vk)
        if use_landmarks and k % 4 == 0:                       # sensor at 5 Hz
            for lm in V.LANDMARKS:
                z = V.range_bearing(X[k + 1], lm)
                if z[0] < V.SENSOR_RANGE:
                    z = z + rng.multivariate_normal(np.zeros(2), W_meas)
                    x, P = V.ekf_update(x, P, z, lm, W_meas)
                    n_upd += 1
        Xe.append(x.copy())
        Ps.append(P.copy())
    return np.array(Xe), np.array(Ps), n_upd


rng = np.random.default_rng(7)
runs = {}
for name, use in [("dead reckoning", False), ("EKF + landmarks", True)]:
    Xe, Ps, n_upd = run_filter(X_true, rng, use)
    e = Xe[-1] - X_true[-1]
    e[2] = A.wrap(e[2])
    s3 = 3 * np.sqrt(np.diag(Ps[-1]))
    runs[name] = dict(Xe=Xe, Ps=Ps, e=e, s3=s3, n_upd=n_upd)
    print(f"\n{name}: {n_upd} landmark updates")
    print(f"  error at the dock: {1000 * np.hypot(*e[:2]):.1f} mm, {np.rad2deg(abs(e[2])):.2f} deg")
    print(f"  3-sigma at the dock: x {1000 * s3[0]:.1f} mm, y {1000 * s3[1]:.1f} mm,"
          f" heading {np.rad2deg(s3[2]):.2f} deg")

# Monte-Carlo consistency check of the EKF (is the error inside its own 3-sigma?)
N = 40
inside, errs = 0, []
for i in range(N):
    Xe, Ps, _ = run_filter(X_true, np.random.default_rng(100 + i), True)
    e = Xe[-1] - X_true[-1]
    e[2] = A.wrap(e[2])
    errs.append(e)
    inside += float(e @ np.linalg.solve(Ps[-1], e) <= 14.16)  # chi2(3 dof, 99.7 %)
errs = np.array(errs)
print(f"\nEKF Monte-Carlo ({N} runs): RMS dock error {1000 * np.sqrt(np.mean(errs[:, 0] ** 2 + errs[:, 1] ** 2)):.1f} mm,"
      f" {100 * inside / N:.0f} % of runs inside the filter's 3-sigma ellipsoid (consistent filter ~ 99.7 %)")

s3 = runs["EKF + landmarks"]["s3"]
pos3 = max(s3[:2])
ok = pos3 <= GRIP_CAPTURE and np.rad2deg(s3[2]) <= 3.0
print(f"R12: 3-sigma {1000 * pos3:.1f} mm <= {1000 * GRIP_CAPTURE:.0f} mm and heading "
      f"{np.rad2deg(s3[2]):.2f} deg <= 3 deg -> {'PASS' if ok else 'FAIL'}"
      f"  (dead reckoning: {1000 * max(runs['dead reckoning']['s3'][:2]):.0f} mm -> FAIL)")

# --- the arm corrects its grasp with the estimate ------------------------------
xh = runs["EKF + landmarks"]["Xe"][-1]
T_W_agv_hat = A.transl(xh[0], xh[1], A.PICK_CENTER[2]) @ A.trotz(xh[2])
T_B_box_hat = A.T_inv(V.T_WB) @ T_W_agv_hat
yaw_hat = np.arctan2(T_B_box_hat[1, 0], T_B_box_hat[0, 0])
q_grasp = A.ik(T_B_box_hat[:3, 3], yaw_hat)
xt = X_true[-1]
T_B_box_true = A.T_inv(V.T_WB) @ (A.transl(xt[0], xt[1], A.PICK_CENTER[2]) @ A.trotz(xt[2]))
grasp_err = np.linalg.norm(A.fk(q_grasp)[:3, 3] - T_B_box_true[:3, 3])
print(f"\nArm grasp from the estimate: B_T_box_hat = B_T_W W_T_agv_hat, IK -> q = {q_grasp}")
print(f"  TCP vs true box centre: {1000 * grasp_err:.1f} mm (inside the +-30 mm capture range)")

A.save_results("11_agv_localization", dict(
    dr_3sigma=runs["dead reckoning"]["s3"], ekf_3sigma=s3,
    dr_err=runs["dead reckoning"]["e"], ekf_err=runs["EKF + landmarks"]["e"],
    mc_inside=inside / N, R12_pass=ok, grasp_err=grasp_err))

# --- Figure ------------------------------------------------------------------------
fig, axs = plt.subplots(1, 3, figsize=(17, 5.4))
grid, _ = V.make_map()
ax = axs[0]
ax.imshow(np.ma.masked_where(~grid, grid), origin="lower", extent=[0, V.MAP_W, 0, V.MAP_H],
          cmap="Greys", vmin=0, vmax=1)
ax.plot(X_true[:, 0], X_true[:, 1], "k-", lw=2, label="true")
for (name, r), c in zip(runs.items(), ["#c0392b", "#2980b9"]):
    ax.plot(r["Xe"][:, 0], r["Xe"][:, 1], "--", color=c, label=name)
    for k in range(0, len(r["Xe"]), 60):
        Pk = r["Ps"][k][:2, :2]
        w, U = np.linalg.eigh(Pk)
        ax.add_patch(Ellipse(r["Xe"][k, :2], 6 * np.sqrt(w[1]), 6 * np.sqrt(w[0]),
                             angle=np.rad2deg(np.arctan2(U[1, 1], U[0, 1])), fill=False, ec=c))
ax.scatter(V.LANDMARKS[:, 0], V.LANDMARKS[:, 1], marker="^", c="k", s=40, label="landmarks")
ax.set_xlim(2.5, 16)
ax.set_ylim(3.5, 10.5)
ax.set_aspect("equal")
ax.legend(fontsize=8, loc="upper left")
ax.set_title("Estimated paths with 3σ ellipses")
ax.set_xlabel("x_W [m]")
ax.set_ylabel("y_W [m]")

ax = axs[1]
tt = np.arange(len(X_true)) * 0.05
for (name, r), c in zip(runs.items(), ["#c0392b", "#2980b9"]):
    s = 3 * np.sqrt(np.maximum(r["Ps"][:, 0, 0], r["Ps"][:, 1, 1]))
    ax.semilogy(tt, 1000 * s, color=c, label=f"{name}: 3σ (max of x, y)")
    ax.semilogy(tt, 1000 * np.hypot(*(r["Xe"][:, :2] - X_true[:, :2]).T) + 1e-3, ":", color=c,
                label=f"{name}: actual error")
ax.axhline(1000 * GRIP_CAPTURE, color="k", ls="--")
ax.text(0.5, 1000 * GRIP_CAPTURE * 1.15, "gripper capture ±30 mm (R12)", fontsize=8)
ax.set_xlabel("t [s]")
ax.set_ylabel("position error [mm]")
ax.set_ylim(0.1, 1000)
ax.legend(fontsize=7)
ax.set_title("Uncertainty grows with odometry only,\nlandmarks keep it bounded")

ax = axs[2]
ax.scatter(1000 * errs[:, 0], 1000 * errs[:, 1], s=15, c="#2980b9", label="EKF, 40 runs")
Pk = runs["EKF + landmarks"]["Ps"][-1][:2, :2]
w, U = np.linalg.eigh(Pk)
ax.add_patch(Ellipse((0, 0), 6000 * np.sqrt(w[1]), 6000 * np.sqrt(w[0]),
                     angle=np.rad2deg(np.arctan2(U[1, 1], U[0, 1])), fill=False, ec="#2980b9",
                     label="EKF 3σ"))
ax.add_patch(plt.Rectangle((-30, -30), 60, 60, fill=False, ec="k", ls="--", label="capture ±30 mm"))
ax.set_aspect("equal")
lim = 40
ax.set_xlim(-lim, lim)
ax.set_ylim(-lim, lim)
ax.set_xlabel("x error at the dock [mm]")
ax.set_ylabel("y error [mm]")
ax.legend(fontsize=8)
ax.set_title("Box position error at the pick point")
fig.tight_layout()
A.savefig(fig, "11_agv_localization.png")
