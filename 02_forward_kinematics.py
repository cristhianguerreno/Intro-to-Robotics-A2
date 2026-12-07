"""
02_forward_kinematics.py -- Lesson 4

Forward kinematics f: Q -> SE(3) of the R-P-P-R arm with four independent model
languages (direct geometry, ETS, modified DH, POE), cross-checked numerically,
plus the base / flange / tool frame chain.
Book: Corke RVC3 Sec. 7.1, 7.5.3, 7.5.4.   Slides: Craig Ch. 3.
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A
import agv as V

np.set_printoptions(precision=4, suppress=True)
print("02  Forward kinematics")

# --- DH table -----------------------------------------------------------------
print("\nModified DH table  (i-1_T_i = Rx(alpha_i-1) Tx(a_i-1) Rz(theta_i) Tz(d_i))")
print(f"{'i':>2} {'type':>4} {'alpha_i-1':>10} {'a_i-1':>6} {'theta_i':>10} {'d_i':>6}")
for i, (al, a, th, d) in enumerate(A.MDH):
    t = A.JOINT_TYPES[i]
    ths = f"q{i+1}" if t == "R" else f"{np.rad2deg(th):.0f} deg"
    ds = f"q{i+1}" if t == "P" else f"{d:.2f}"
    print(f"{i+1:>2} {t:>4} {np.rad2deg(al):>7.0f} deg {a:>6.2f} {ths:>10} {ds:>6}")
print(f"tool: 4_T_TCP = Tz({A.L_TOOL:.2f} m)   (z4 points down)")

# --- the forward map in closed form ---------------------------------------------
print("\nClosed form (from the chain):")
print("  p = ( q3 cos q1 ,  q3 sin q1 ,  q2 - L_tool )")
print("  R = Rz(q1 + pi/2 - q4) Rx(pi)   -> tool yaw psi = q1 + pi/2 - q4")

# --- Backcheck: 4 representations of the same map ------------------------------
rng = np.random.default_rng(42)
N = 2000
err = {"direct": 0.0, "ETS": 0.0, "POE": 0.0}
rot_err = 0.0
for _ in range(N):
    q = rng.uniform(A.Q_MIN, A.Q_MAX)
    T = A.fk(q)
    err["direct"] = max(err["direct"], np.abs(T - A.fk_direct(q)).max())
    err["ETS"] = max(err["ETS"], np.abs(T - A.fk_ets(q)).max())
    err["POE"] = max(err["POE"], np.abs(T - A.fk_poe(q)).max())
    for Ti in A.link_transforms(q) + [T]:
        R = Ti[:3, :3]
        rot_err = max(rot_err, np.abs(R.T @ R - np.eye(3)).max(), abs(np.linalg.det(R) - 1))
print(f"\nBackcheck over {N} random configurations (max |T_DH - T_other|):")
for k, v in err.items():
    print(f"  DH vs {k:<6}: {v:.2e}")
print(f"  rotation checks R^T R = I, det R = 1 : max error {rot_err:.2e}")

# --- configuration checks (Lesson 4, concept 7) ---------------------------------
print("\nConfiguration checks")
q0 = np.array([0, 1.0, 1.0, 0])
for name, q in [("reference q=(0,1,1,0)", q0),
                ("one joint: q1 = 90 deg", q0 + [np.pi / 2, 0, 0, 0]),
                ("one joint: q2 + 0.3 m", q0 + [0, 0.3, 0, 0]),
                ("one joint: q3 + 0.3 m", q0 + [0, 0, 0.3, 0]),
                ("one joint: q4 = 90 deg", q0 + [0, 0, 0, np.pi / 2]),
                ("min limits", A.Q_MIN.copy()),
                ("max limits", A.Q_MAX.copy())]:
    x = A.task_x(q)
    print(f"  {name:<24} p = {x[:3]}   psi = {np.rad2deg(x[3]):7.1f} deg")
print("  -> q1 turns p about z, q2 only changes z, q3 only changes the radius,")
print("     q4 only changes the yaw (p fixed): the joints are decoupled.")

# --- base / flange / tool chain (Lesson 4, concept 6) -------------------------
T_WB = V.T_WB
q = A.ik(A.PICK_CENTER, 0.0)
T_BF = A.link_transforms(q)[-1]              # robot FK to the flange (wrist) {4}
for tool_name, L in [("parallel gripper", A.L_TOOL), ("suction cup (alt.)", 0.25)]:
    T_FE = A.transl(0, 0, L)
    T_WE = T_WB @ T_BF @ T_FE
    print(f"  W_T_E with {tool_name:<19}: TCP in world = {T_WE[:3, 3]}")
print("  -> changing the tool changes only F_T_E, not the DH model.")

A.save_results("02_fk", dict(max_err_direct=err["direct"], max_err_ets=err["ETS"],
                             max_err_poe=err["POE"], max_rotation_err=rot_err, samples=N))

# --- Figures ------------------------------------------------------------------
fig = plt.figure(figsize=(14, 6.2))
gs = fig.add_gridspec(1, 2, width_ratios=[1, 1])
ax = fig.add_subplot(gs[0], projection="3d")
qf = np.array([np.deg2rad(35), 1.45, 1.05, np.deg2rad(20)])
A.draw_arm(ax, qf, alpha=0.35)
Ts = A.link_transforms(qf)
A.draw_frame(ax, np.eye(4), 0.3, "{0}", lw=2)
off = [0.0, 0.08, 0.16, 0.0]
for i, T in enumerate(Ts):
    Tn = T.copy()
    Tn[:3, 3] += [0, 0, off[i]]  # small vertical shift so the frames do not overlap
    A.draw_frame(ax, Tn, 0.25, "{%d}" % (i + 1), lw=2)
A.draw_frame(ax, A.fk(qf), 0.2, "{TCP}", lw=2)
A.set_axes_equal(ax, ((-0.6, 1.4), (-0.4, 1.4), (0, 2.2)))
ax.view_init(22, -50)
ax.set_title("Frame assignment (modified DH) at q = (35°, 1.45 m, 1.05 m, 20°)\n"
             "x red, y green, z blue; {1}-{3} shifted up a little for clarity", fontsize=10)

ax = fig.add_subplot(gs[1], projection="3d")
A.draw_cell(ax)
poses = [("pick (AGV deck)", A.ik(A.PICK_CENTER, 0.0), "#2c3e50"),
         ("place, layer 1", A.ik(A.pallet_slots()[1], 0.0), "#16a085"),
         ("place, layer 3", A.ik(A.pallet_slots()[-1], 0.0), "#8e44ad")]
for name, qq, c in poses:
    A.draw_arm(ax, qq, color=c, alpha=0.85, lw=3, box=True)
    p = A.link_transforms(qq)[-1][:3, 3]
    ax.text(p[0], p[1], p[2] + 0.12, name, fontsize=9, color=c, weight="bold")
A.set_axes_equal(ax, ((-1.2, 1.6), (-0.6, 1.6), (0, 2.2)))
ax.view_init(30, -40)
ax.set_title("Forward kinematics at three task configurations (box in the gripper)", fontsize=10)
fig.subplots_adjust(wspace=0.02)
A.savefig(fig, "02_fk_frames.png")
