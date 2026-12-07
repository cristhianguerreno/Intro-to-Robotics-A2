"""
04_workspace.py -- Lessons 1 and 5 (workspace as the image of configuration space)

  W = p(Q) = {p(q) : q in Q}.  For the cylindrical arm the image is a hollow
  cylinder sector, so we can compare the exact set with the sampled one, check that
  every task point is inside (requirement R1) and justify the joint strokes.
Book: Corke RVC3 Sec. 2.4.9 (configuration space), 7.2.  Slides: Craig Ch. 4.2.
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A

np.set_printoptions(precision=3, suppress=True)
print("04  Workspace and stroke design")

# --- exact workspace (position only) -------------------------------------------
phi_rng = A.Q_MAX[0] - A.Q_MIN[0]
r_min, r_max = A.Q_MIN[2], A.Q_MAX[2]
z_min, z_max = A.Q_MIN[1] - A.L_TOOL, A.Q_MAX[1] - A.L_TOOL
V_exact = 0.5 * phi_rng * (r_max ** 2 - r_min ** 2) * (z_max - z_min)
print(f"\nExact TCP workspace: phi in [{np.rad2deg(A.Q_MIN[0]):.0f}, {np.rad2deg(A.Q_MAX[0]):.0f}] deg,"
      f" r in [{r_min:.2f}, {r_max:.2f}] m, z in [{z_min:.2f}, {z_max:.2f}] m")
print(f"  volume V = 1/2 * dphi * (r_max^2 - r_min^2) * dz = {V_exact:.3f} m^3")

# --- sampled workspace W = p(Q) -------------------------------------------------
rng = np.random.default_rng(0)
Qs = rng.uniform(A.Q_MIN, A.Q_MAX, size=(20000, 4))
P = np.array([A.fk(q)[:3, 3] for q in Qs])
# Monte-Carlo volume: fraction of a bounding box that maps back into Q
box_lo, box_hi = np.array([-r_max, -r_max, z_min]), np.array([r_max, r_max, z_max])
X = rng.uniform(box_lo, box_hi, size=(40000, 3))
inside = np.array([A.ik(x, 0.0, symmetry=1) is not None for x in X])
V_mc = inside.mean() * np.prod(box_hi - box_lo)
print(f"  Monte-Carlo volume (40000 samples, membership by IK) = {V_mc:.3f} m^3"
      f"  ({100 * (V_mc / V_exact - 1):+.1f} %)")
print("  note: uniform samples of Q are NOT uniform in W (density ~ 1/r), the sampled")
print("  picture is an approximation of the set, not a proof (Lesson 1).")

# --- restricted joint ranges restrict the workspace (Lessons 1 and 5) ----------
Q_MIN_r = A.Q_MIN.copy()
Q_MAX_r = A.Q_MAX.copy()
Q_MIN_r[0], Q_MAX_r[0] = np.deg2rad(-30), np.deg2rad(60)
Qr = rng.uniform(Q_MIN_r, Q_MAX_r, size=(6000, 4))
Pr = np.array([A.fk(q)[:3, 3] for q in Qr])

# --- task coverage (R1) and stroke design ---------------------------------------
slots = A.pallet_slots()
# carried box bottom (TCP - box/2) must be CLEARANCE above the highest box top
transfer_z = A.BOX_SIZE / 2 + max(slots[:, 2].max() + A.BOX_SIZE / 2,
                                  A.PICK_CENTER[2] + A.BOX_SIZE / 2) + A.CLEARANCE
task_pts = np.vstack([slots, A.PICK_CENTER,
                      np.c_[slots[:, :2], np.full(len(slots), transfer_z)],
                      np.r_[A.PICK_CENTER[:2], transfer_z]])
r_t = np.hypot(task_pts[:, 0], task_pts[:, 1])
phi_t = np.arctan2(task_pts[:, 1], task_pts[:, 0])
z_t = task_pts[:, 2]
reach = np.array([A.ik(p, 0.0) is not None for p in task_pts])
print(f"\nTask points (pick, 24 pallet slots and their transfer points): {len(task_pts)}")
print(f"  transfer height of the TCP (box bottom {A.CLEARANCE:.2f} m above the highest stack):"
      f" {transfer_z:.2f} m")
print(f"  reachable: {reach.sum()} / {len(task_pts)}  -> coverage {100 * reach.mean():.0f} %")

need = {
    "q1 base [deg]": (np.rad2deg(phi_t.min()), np.rad2deg(phi_t.max()),
                      np.rad2deg(A.Q_MIN[0]), np.rad2deg(A.Q_MAX[0])),
    "q2 lift [m]": (z_t.min() + A.L_TOOL, z_t.max() + A.L_TOOL, A.Q_MIN[1], A.Q_MAX[1]),
    "q3 extension [m]": (r_t.min(), r_t.max(), A.Q_MIN[2], A.Q_MAX[2]),
}
print("\nStroke design: required by the task vs chosen limits")
print(f"  {'joint':<18}{'required':>20}{'chosen':>22}{'margin':>16}")
rows = {}
for k, (a, b, lo, hi) in need.items():
    print(f"  {k:<18}{a:>9.2f} .. {b:<8.2f}{lo:>10.2f} .. {hi:<8.2f}"
          f"{a - lo:>7.2f} / {hi - b:<6.2f}")
    rows[k] = dict(required=[a, b], chosen=[lo, hi], margin=[a - lo, hi - b])
print("  margins leave room for: other pallet positions, a 4th layer approach, and the")
print("  gripper/beam not touching the column (q3_min = 0.50 m).")

A.save_results("04_workspace", dict(V_exact=V_exact, V_mc=V_mc, coverage=reach.mean(),
                                    n_task_points=len(task_pts), transfer_z=transfer_z,
                                    strokes=rows))

# --- Figure -------------------------------------------------------------------
fig, axs = plt.subplots(1, 3, figsize=(17, 5.4))
ax = axs[0]
ax.scatter(P[:, 0], P[:, 1], s=1, c="#3498db", alpha=0.15, label=r"$W = p(Q)$ (samples)")
ax.scatter(Pr[:, 0], Pr[:, 1], s=1, c="#e67e22", alpha=0.25,
           label=r"$p(Q_r)$, $q_1 \in [-30°, 60°]$")
ax.scatter(slots[:, 0], slots[:, 1], marker="s", s=60, c="#8e5a1a", label="pallet slots")
ax.scatter(*A.PICK_CENTER[:2], marker="s", s=60, c="k", label="pick (AGV deck)")
ax.set_aspect("equal")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.set_title("Top view: workspace and task points\n"
             r"restricting $Q_r \subset Q$ gives $p(Q_r) \subseteq p(Q)$")
lg = ax.legend(fontsize=8, loc="lower left")
for h in lg.legend_handles[:2]:
    h.set_sizes([20])
    h.set_alpha(1)

ax = axs[1]
rs = np.hypot(P[:, 0], P[:, 1])
ax.scatter(rs, P[:, 2], s=1, c="#3498db", alpha=0.15)
ax.add_patch(plt.Rectangle((r_min, z_min), r_max - r_min, z_max - z_min, fill=False,
                           ec="#2c3e50", lw=1.5, ls="--"))
ax.scatter(r_t, z_t, marker="s", s=40, c=np.where(reach, "#27ae60", "#c0392b"))
ax.axhline(transfer_z, color="#8e44ad", ls=":", lw=1.5)
ax.text(r_min + 0.02, transfer_z + 0.03, "transfer height", color="#8e44ad", fontsize=9)
for k in range(A.N_LAYERS + 1):
    ax.axhline(A.PALLET_TOP + k * A.BOX_SIZE, color="#c8a165", lw=0.6)
ax.axvline(0.15, color="k", lw=4, alpha=0.5)
ax.text(0.17, 1.55, "column", fontsize=8)
ax.set_xlim(0, 1.6)
ax.set_ylim(0, 1.7)
ax.set_xlabel("radius r [m]")
ax.set_ylabel("TCP height z [m]")
ax.set_title("Side view (r, z): the workspace is a rectangle\n"
             "green = task point reachable (R1)")

ax = axs[2]
ax.hist(rs, bins=40, density=True, color="#3498db", alpha=0.6, label="sampled from uniform q")
rr = np.linspace(r_min, r_max, 100)
ax.plot(rr, np.full_like(rr, 1 / (r_max - r_min)), "k--", label="density of q3 (uniform)")
ax.plot(rr, 2 * rr / (r_max ** 2 - r_min ** 2), "r-", label="uniform in area (~ r)")
ax.set_xlabel("r [m]")
ax.set_ylabel("density")
ax.set_title("Sampling Q uniformly does not sample W uniformly\n"
             f"V exact = {V_exact:.2f} m³, Monte-Carlo = {V_mc:.2f} m³")
ax.legend(fontsize=8)
fig.tight_layout()
A.savefig(fig, "04_workspace.png")
