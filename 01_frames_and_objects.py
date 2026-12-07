"""
01_frames_and_objects.py -- Lessons 1, 2 and 3

Mathematical objects of the box-handling cell, coordinate frames, orientation
representations and rigid motions.

  Lesson 1: point vs coordinates, point vs free vector, q in Q, task variable x
  Lesson 2: R in SO(3), A_v = A_R_B B_v, composition order, axis-angle / Euler / quaternion
  Lesson 3: T in SE(3), homogeneous points and vectors, frame chains, inverse
Book: Corke RVC3 Ch. 2.   Slides: Craig Ch. 2.
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A
import agv as V

np.set_printoptions(precision=4, suppress=True)
print("01  Frames and mathematical objects of the cell")

# -----------------------------------------------------------------------------
# Frames of the cell.  {W}: world (corner of the cell), {B}: robot base = {0}
# -----------------------------------------------------------------------------
T_WB = V.T_WB                                          # robot base pose in the warehouse
psi_box = np.deg2rad(15.0)                             # box yaw seen by the camera
T_B_box = A.transl(*A.PICK_CENTER) @ A.trotz(psi_box)  # box on the AGV deck, in {B}

# Lesson 1 -- one physical point, two coordinate tuples ------------------------
p_B = A.PICK_CENTER                                    # B_p (box centre)
p_W = (T_WB @ np.r_[p_B, 1])[:3]                       # W_p = W_T_B B_p
p_B_back = (A.T_inv(T_WB) @ np.r_[p_W, 1])[:3]
print("\nLesson 1: the box centre is ONE point with two coordinate tuples")
print("  B_p =", p_B, "   W_p =", p_W, "   backcheck error =",
      np.abs(p_B_back - p_B).max())

# Lesson 1/3 -- point vs free vector (homogeneous coordinate 1 vs 0) ------------
corner_box = np.array([0.15, 0.15, 0.15, 1.0])         # a box corner: POINT  (w = 1)
edge_box = np.array([0.30, 0.0, 0.0, 0.0])             # a box edge:   VECTOR (w = 0)
corner_B, edge_B = T_B_box @ corner_box, T_B_box @ edge_box
corner_W, edge_W = T_WB @ corner_B, T_WB @ edge_B
print("\nLesson 3: point vs free vector under the same transform")
print("  corner (point)  B:", corner_B[:3], " W:", corner_W[:3])
print("  edge  (vector)  B:", edge_B[:3], " W:", edge_W[:3],
      " |edge| kept:", np.isclose(np.linalg.norm(edge_W), 0.30))

# Lesson 2 -- the grasp orientation and its representations --------------------
# The gripper approaches from above: z_tool points down, x_tool is the finger
# opening direction, aligned with one box face.
R_box_grasp = A.rotx(np.pi)                            # flip: z down
R_B_grasp = A.rotz(psi_box) @ R_box_grasp              # composition B <- box <- grasp
print("\nLesson 2: grasp orientation B_R_grasp =\n", R_B_grasp)
print("  in SO(3)?", A.is_rotation(R_B_grasp),
      "  columns = grasp axes expressed in {B}")
u, th = A.rot_to_axis_angle(R_B_grasp)
eul = A.rot_to_zyx(R_B_grasp)
qt = A.rot_to_quat(R_B_grasp)
R_from_aa = A.exp_so3(u, th)
R_from_eul = A.rotz(eul[0]) @ A.roty(eul[1]) @ A.rotx(eul[2])
w, v = qt[0], qt[1:]
R_from_q = (w * w - v @ v) * np.eye(3) + 2 * np.outer(v, v) + 2 * w * A.skew(v)
print("  axis-angle : u =", u, " theta =", np.rad2deg(th).round(2), "deg")
print("  ZYX Euler  : (yaw, pitch, roll) =", np.rad2deg(eul).round(2), "deg")
print("  quaternion :", qt)
err_rep = max(np.abs(R_from_aa - R_B_grasp).max(), np.abs(R_from_eul - R_B_grasp).max(),
              np.abs(R_from_q - R_B_grasp).max())
print("  all three rebuild the same R, max error =", err_rep)

# composition order matters (non-commutative)
R_wrong = R_box_grasp @ A.rotz(psi_box)
x_ok, x_wrong = R_B_grasp[:, 0], R_wrong[:, 0]
print("  Rz(psi) Rx(pi) gives finger axis", x_ok.round(3),
      "  Rx(pi) Rz(psi) gives", x_wrong.round(3),
      "-> yaw", np.rad2deg(np.arctan2(x_wrong[1], x_wrong[0])).round(1),
      "deg (wrong sign: the order follows the frame chain)")

# Lesson 3 -- frame chain and inverse -----------------------------------------
T_box_grasp = A.make_T(R_box_grasp, (0, 0, 0))          # grasp point = box centre
T_B_grasp = T_B_box @ T_box_grasp                      # B_T_grasp = B_T_box box_T_grasp
T_W_grasp = T_WB @ T_B_grasp                           # W_T_grasp = W_T_B B_T_grasp
inv_err = np.abs(A.T_inv(T_WB) - np.linalg.inv(T_WB)).max()
print("\nLesson 3: W_T_grasp = W_T_B B_T_box box_T_grasp =\n", T_W_grasp)
print("  inverse formula [R^T, -R^T p] vs numerical inverse, error =", inv_err)
print("  T T^-1 = I ?", np.allclose(T_WB @ A.T_inv(T_WB), np.eye(4)))

# square box -> 4 equivalent grasps (k * 90 deg); a 2-finger gripper also has
# a 180 deg symmetry.  This is why IK later returns a SET of wrist angles.
grasps = [T_B_box @ A.trotz(k * np.pi / 2) @ T_box_grasp for k in range(4)]

# Lesson 1 -- configuration q in Q and the task variable x ----------------------
q_pick = A.ik(A.PICK_CENTER, psi_box)
print("\nLesson 1: configuration q =", q_pick, "is ONE point of Q =",
      "[", A.Q_MIN.round(3), ",", A.Q_MAX.round(3), "] subset of R^4")
print("  task variable x = (p, psi) =", A.task_x(q_pick).round(4),
      " (p in {B}, psi in rad)")
print("  psi =", np.rad2deg(A.task_x(q_pick)[3]).round(1), "deg = 15 deg + k*90 deg:"
      " IK chose the grasp k that needs the smallest wrist motion")

A.save_results("01_frames", dict(
    p_B=p_B, p_W=p_W, point_backcheck_error=np.abs(p_B_back - p_B).max(),
    representations_error=err_rep, inverse_error=inv_err,
    R_is_rotation=A.is_rotation(R_B_grasp), q_pick=q_pick))

# -----------------------------------------------------------------------------
# Figure: the cell in 3D with frames, and a top view of the four grasps
# -----------------------------------------------------------------------------
fig = plt.figure(figsize=(14, 6.5))
gs = fig.add_gridspec(1, 2, width_ratios=[1.7, 1])
ax = fig.add_subplot(gs[0], projection="3d")
A.draw_cell(ax, stacked=A.pallet_slots()[:5])
A.draw_box(ax, A.PICK_CENTER, psi_box, alpha=0.5)
A.draw_arm(ax, q_pick, alpha=0.9)
T_BW = A.T_inv(T_WB)                                   # draw everything in {B}
A.draw_frame(ax, np.eye(4), 0.3, "{B}={0}", lw=2)
A.draw_frame(ax, A.transl(1.45, 0, A.DECK_TOP), 0.2, "{AGV}")
A.draw_frame(ax, A.transl(-0.6, 0.6, A.PALLET_TOP), 0.2, "{pallet}")
A.draw_frame(ax, T_B_grasp, 0.2, "{grasp}")
A.set_axes_equal(ax, ((-1.4, 1.8), (-0.8, 2.3), (0, 2.2)))
ax.view_init(26, -62)
ax.set_title("Cell frames in {B}: robot base, AGV, pallet, grasp\n({W} is the warehouse frame, origin outside this view)")

ax2 = fig.add_subplot(gs[1])
P = A.box_corners(A.PICK_CENTER, psi_box)[:4][[0, 1, 3, 2, 0]]
ax2.fill(P[:, 0], P[:, 1], color="#c8a165", alpha=0.4, label="box top (seen from above)")
cols = ["#d62728", "#9467bd", "#8c564b", "#e377c2"]
for k, Tg in enumerate(grasps):
    o, x = Tg[:3, 3], Tg[:3, 0] * 0.12
    ax2.annotate("", xy=(o[0] + x[0], o[1] + x[1]), xytext=(o[0], o[1]),
                 arrowprops=dict(arrowstyle="->", color=cols[k], lw=2))
    ax2.text(o[0] + 1.25 * x[0], o[1] + 1.25 * x[1], f"k={k}", color=cols[k], fontsize=9)
ax2.plot(*A.PICK_CENTER[:2], "k.")
ax2.set_aspect("equal")
ax2.set_xlim(0.65, 1.15)
ax2.set_ylim(-0.25, 0.25)
ax2.set_xlabel("x_B [m]")
ax2.set_ylabel("y_B [m]")
ax2.set_title("Square box: 4 equivalent grasps (finger axis x_grasp)\n"
              r"$^B T_{grasp,k} = {}^B T_{box}\,R_z(k\pi/2)\,R_x(\pi)$")
ax2.legend(loc="lower left", fontsize=8)
fig.subplots_adjust(wspace=0.05)
A.savefig(fig, "01_cell_frames.png")
