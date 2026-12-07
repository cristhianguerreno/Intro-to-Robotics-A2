"""
05_jacobian.py -- Lesson 6 (differential kinematics) and a first look at statics

  * geometric Jacobian, meaning of each column, check against finite differences
  * determinant and singularity
  * singular values, manipulability w = sqrt(det J J^T), velocity ellipses
  * force mapping tau = J^T F
Book: Corke RVC3 Ch. 8 (8.1, 8.3, 8.4).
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
print(f"  |J - finite differences of FK|        = {err_num:.1e}")

# --- rank, null space, determinant ----------------------------------------------
detJa = np.linalg.det(Ja)
print(f"\ndet J_task = {detJa:.4f} = -r = {-r:.4f}  -> singular only at r = 0 (on the column axis)")
print(f"  r = 0 is outside the limits (q3 >= {A.Q_MIN[2]} m): the arm can never reach its singularity.")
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

A.save_results("05_jacobian", dict(err_closed=err_closed, err_numeric=err_num,
                                   det_task=detJa, r=r, kappa_task_min=kap.min(),
                                   kappa_task_max=kap.max(), tau_hold=tau_hold))

# --- Figure -------------------------------------------------------------------
fig, axs = plt.subplots(1, 2, figsize=(13, 5.4))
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

fig.tight_layout()
A.savefig(fig, "05_jacobian.png")
