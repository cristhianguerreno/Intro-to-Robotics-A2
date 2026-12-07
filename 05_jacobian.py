"""
05_jacobian.py -- Lesson 6 (differential kinematics) and a first look at statics

  * geometric Jacobian, column meaning, check against finite differences
  * rank, null space (wrist motion does not move the TCP), singularities
  * SVD, manipulability w = sqrt(det J J^T), condition number, velocity ellipses
  * geometric vs analytical Jacobian
  * resolved-rate straight line (q_dot = J^-1 v) and force mapping tau = J^T F
Book: Corke RVC3 Ch. 8 (8.1-8.4).
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
import arm as A

np.set_printoptions(precision=4, suppress=True)
print("05  Jacobian, singularities and manipulability")

print("""
Geometric Jacobian at the TCP (columns: what ONE joint does at unit speed)
          q1 (R, z up)     q2 (P, z)   q3 (P, radial)   q4 (R, z down)
  v  =  [ -r sin q1          0          cos q1            0 ]
        [  r cos q1          0          sin q1            0 ]
        [   0                1           0                0 ]
  w  =  [   0                0           0                0 ]
        [   0                0           0                0 ]
        [   1                0           0               -1 ]
  col 1: base turns -> TCP moves on a circle (tangent, speed r)
  col 2: lift      -> TCP moves straight up
  col 3: extension -> TCP moves straight out (radial)
  col 4: wrist     -> no TCP velocity (axis passes through the TCP), only yaw rate""")

q = np.array([np.deg2rad(40), 1.2, 1.1, np.deg2rad(25)])
J = A.jacobian(q)
r = q[2]
J_closed = np.array([[-r * np.sin(q[0]), 0, np.cos(q[0]), 0],
                     [r * np.cos(q[0]), 0, np.sin(q[0]), 0],
                     [0, 1, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [1, 0, 0, -1]])
Ja = A.jacobian_task(q)
err_closed = np.abs(J - J_closed).max()
err_num = np.abs(Ja - A.jacobian_numeric(q)).max()
print(f"\nAt q = {q}:")
print(f"  |J_geometric - closed form|          = {err_closed:.1e}")
print(f"  |J_analytical - finite differences|  = {err_num:.1e}")
print("  analytical row of psi = (1, 0, 0, -1) = geometric w_z row: for a pure yaw the")
print("  two Jacobians agree (no Euler-angle representation singularity here).")

# --- rank, null space, determinant ----------------------------------------------
detJa = np.linalg.det(Ja)
print(f"\ndet J_task = {detJa:.4f} = -r = {-r:.4f}  -> singular only at r = 0 (on the column axis)")
print(f"  r = 0 is outside the limits (q3 >= {A.Q_MIN[2]} m): the arm can never reach its singularity.")
Jp = J[:3]                                  # position task only (3 x 4)
_, s, Vt = np.linalg.svd(Jp)
null = Vt[-1]
print(f"  position task: rank J_v = {np.linalg.matrix_rank(Jp)}, null space ker J_v = span{null.round(3)}")
print("  -> turning the wrist (q4) does not move the TCP: null-space motion used to")
print("     align the gripper with the box without disturbing the position.")
# check null space motion
q_ns = q + 0.3 * null
print(f"     check: |p(q + 0.3 n) - p(q)| = {np.linalg.norm(A.fk(q_ns)[:3, 3] - A.fk(q)[:3, 3]):.1e} m")

# --- SVD and manipulability -----------------------------------------------------
print("\nSVD of the 3x3 position Jacobian (joints q1, q2, q3):  sigma = {1, 1, r}")
for rr in (0.5, 0.86, 1.0, 1.23, 1.4):
    qq = np.array([0.0, 1.2, rr, 0.0])
    sv = np.linalg.svd(A.jacobian(qq)[:3, :3], compute_uv=False)
    w = A.manipulability(A.jacobian(qq)[:3, :3])
    print(f"  r = {rr:4.2f} m : sigma = {sv.round(3)}  w = {w:.3f}  kappa = {sv.max() / sv.min():.2f}")
print("  units: sigma = 1 is m/s per m/s (lift, extension); sigma = r is m/s per rad/s")
print("  (base).  Mixing units is a known limit of the scalar measure (RVC3 8.6.3).")

slots = A.pallet_slots()
task_pts = np.vstack([slots, A.PICK_CENTER])
kap = []
for p in task_pts:
    qq = A.ik(p, 0.0)
    sv = np.linalg.svd(A.jacobian(qq)[:3, :3], compute_uv=False)
    kap.append(sv.max() / sv.min())
kap = np.array(kap)
smin = np.hypot(task_pts[:, 0], task_pts[:, 1]).min()
print(f"\nAll task points: kappa in [{kap.min():.2f}, {kap.max():.2f}]  (R6 asks kappa <= 2.0),"
      f" smallest sigma_min = {min(smin, 1):.2f}")

# --- statics preview: tau = J^T F (dual of v = J q_dot) ------------------------
qp = A.ik(slots[-1], 0.0)
Jt = A.jacobian(qp)[:3]
F_box = np.array([0, 0, -A.PAYLOAD * A.G])            # box weight acts on the TCP
tau_hold = -Jt.T @ F_box                               # effort to balance it
F_push = 20.0 * np.array([-np.sin(qp[0]), np.cos(qp[0]), 0])  # 20 N tangential push
print(f"\nStatics at slot {slots[-1]} (r = {qp[2]:.2f} m):")
print(f"  hold the 5 kg box: tau = -J^T F = {tau_hold.round(2)} (N*m, N, N, N*m)"
      " -> only the lift carries the weight")
print(f"  20 N sideways push on the box: tau = {(-Jt.T @ F_push).round(2)}"
      f" -> base torque = r * 20 N = {qp[2] * 20:.1f} N*m")

# --- resolved-rate motion along a straight line (RVC3 8.2) ---------------------
p0 = np.r_[A.PICK_CENTER[:2], 1.30]
p1 = np.r_[slots[4][:2], 1.30]                        # far-left slot of layer 1
v = 0.5                                                # TCP speed [m/s]
L = np.linalg.norm(p1 - p0)
dt = 0.005
n = int(L / v / dt)
qc = A.ik(p0, 0.0)
hist_q, hist_qd, hist_r = [], [], []
for k in range(n):
    vd = v * (p1 - p0) / L
    Jv = A.jacobian(qc)[:3, :3]
    qd = np.r_[np.linalg.solve(Jv, vd), 0.0]          # q_dot = J^-1 v  (wrist fixed)
    qc = qc + qd * dt
    hist_q.append(qc.copy())
    hist_qd.append(qd)
    hist_r.append(qc[2])
hist_qd = np.array(hist_qd)
t_rr = np.arange(n) * dt
end_err = np.linalg.norm(A.fk(qc)[:3, 3] - p1)
print(f"\nResolved-rate straight line {p0[:2]} -> {p1[:2]} at 0.5 m/s:")
print(f"  min radius on the line {min(hist_r):.3f} m, peak base speed "
      f"{np.rad2deg(np.abs(hist_qd[:, 0]).max()):.1f} deg/s, end error {end_err * 1000:.2f} mm"
      " (Euler integration drift)")

A.save_results("05_jacobian", dict(err_closed=err_closed, err_numeric=err_num,
                                   det_task=detJa, r=r, kappa_task_min=kap.min(),
                                   kappa_task_max=kap.max(), tau_hold=tau_hold,
                                   rr_min_radius=min(hist_r),
                                   rr_peak_base_speed=np.abs(hist_qd[:, 0]).max(),
                                   rr_end_error=end_err))

# --- Figure -------------------------------------------------------------------
fig, axs = plt.subplots(1, 3, figsize=(17, 5.4))
ax = axs[0]
th = np.linspace(A.Q_MIN[0], A.Q_MAX[0], 200)
for rr in (A.Q_MIN[2], A.Q_MAX[2]):
    ax.plot(rr * np.cos(th), rr * np.sin(th), "k--", lw=0.8)
cmap = plt.get_cmap("viridis_r")
for rr in (0.55, 0.8, 1.05, 1.3):
    for ph in np.deg2rad(np.arange(-135, 136, 45)):
        qq = np.array([ph, 1.2, rr, 0])
        U, sv, _ = np.linalg.svd(A.jacobian(qq)[:2, [0, 2]])  # horizontal plane, q1 & q3
        ang = np.rad2deg(np.arctan2(U[1, 0], U[0, 0]))
        k = sv.max() / sv.min()
        e = Ellipse((rr * np.cos(ph), rr * np.sin(ph)), 2 * 0.1 * sv[0], 2 * 0.1 * sv[1],
                    angle=ang, fc=cmap(min((k - 1) / 1.0, 1)), ec="k", lw=0.5, alpha=0.8)
        ax.add_patch(e)
ax.scatter(slots[:, 0], slots[:, 1], marker="s", s=25, c="#8e5a1a", zorder=3, label="pallet")
ax.scatter(*A.PICK_CENTER[:2], marker="s", s=25, c="k", zorder=3, label="pick")
sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(1, 2))
fig.colorbar(sm, ax=ax, label=r"condition number $\kappa$", shrink=0.8)
ax.set_aspect("equal")
ax.set_xlim(-1.6, 1.6)
ax.set_ylim(-1.6, 1.6)
ax.legend(fontsize=8, loc="lower left")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.set_title("Velocity ellipses (horizontal plane) for\n"
             r"$\|\dot q\| \leq 1$: axes $\sigma = (1, r)$, round at $r = 1$ m")

ax = axs[1]
rr = np.linspace(0.0, 1.6, 200)
ax.plot(rr, rr, "b--", lw=3, alpha=0.6, label=r"$w = \sqrt{\det J J^T} = |\det J| = r$")
ax.plot(rr, np.minimum(rr, 1), label=r"$\sigma_{min}$")
ax.plot(rr, np.maximum(rr, 1) / np.maximum(np.minimum(rr, 1), 1e-3), label=r"$\kappa = \sigma_{max}/\sigma_{min}$")
ax.axvspan(0, A.Q_MIN[2], color="#c0392b", alpha=0.12, label="outside joint limits")
rt = np.hypot(task_pts[:, 0], task_pts[:, 1])
ax.axvspan(rt.min(), rt.max(), color="#27ae60", alpha=0.15, label="task radii")
ax.axhline(2.0, color="k", ls=":", lw=1)
ax.text(0.05, 2.05, "R6 limit", fontsize=8)
ax.set_ylim(0, 3)
ax.set_xlabel("radius r = q3 [m]")
ax.legend(fontsize=8)
ax.set_title("Manipulability and singularity (r = 0)\nalong the extension")

ax = axs[2]
ax.plot(t_rr, np.rad2deg(hist_qd[:, 0]), label=r"$\dot q_1$ base [deg/s]")
ax.plot(t_rr, 100 * hist_qd[:, 2], label=r"$\dot q_3$ extension [cm/s]")
ax.plot(t_rr, 100 * np.array(hist_r), "--", label="radius r [cm]")
ax.axhline(np.rad2deg(A.QD_MAX[0]), color="r", ls=":", lw=1)
ax.text(0.02, np.rad2deg(A.QD_MAX[0]) + 2, "base speed limit", color="r", fontsize=8)
ax.set_xlabel("time [s]")
ax.legend(fontsize=8)
ax.set_title("Resolved-rate straight line at 0.5 m/s\n"
             r"$\dot q = J^{-1} v$: base speed $= v_t / r$ grows when r is small")
fig.tight_layout()
A.savefig(fig, "05_jacobian.png")
