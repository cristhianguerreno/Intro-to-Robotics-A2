"""
03_inverse_kinematics.py -- Lesson 5 (inverse kinematics)

  * closed-form IK, derived from the forward kinematics
  * the IK gives a SET of solutions: two arm branches and four ways to hold a square box
  * joint limits keep the feasible solutions; the robot takes the one closest to its pose
  * backcheck FK(IK(x)) = x, and a target outside the workspace has no solution
Book: Corke RVC3 Sec. 7.2.   Slides: Craig Ch. 4 (solvability, multiple solutions).
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A

np.set_printoptions(precision=4, suppress=True)
print("03  Inverse kinematics")

print("""
From p = (q3 cos q1, q3 sin q1, q2 - L_tool) and psi = q1 + pi/2 - q4:
  r  = sqrt(x^2 + y^2)
  q1 = atan2(y, x)          , q3 = +r       (branch A)
  q1 = atan2(y, x) + pi     , q3 = -r       (branch B, arm pointing the other way)
  q2 = z + L_tool
  q4 = q1 + pi/2 - (psi + k * pi/2),  k = 0..3   (4 ways to hold a square box)
-> up to 2 x 4 = 8 solutions; the joint limits keep the feasible ones.""")

# --- 1. the solution set for one pallet slot -----------------------------------
slot = A.pallet_slots()[6]          # layer 1, far row, x = 0.15
psi = 0.0
q_now = A.ik(A.PICK_CENTER, 0.0)    # the robot comes from the pick point
sols = A.ik_all(slot, psi)
print(f"\nTarget slot p = {slot}, psi = 0.  All 8 candidates:")
for s in sols:
    ok = A.in_limits(s)
    bad = [A.JOINT_NAMES[i] for i in range(4) if s[i] < A.Q_MIN[i] - 1e-9 or s[i] > A.Q_MAX[i] + 1e-9]
    print(f"  q = ({np.rad2deg(s[0]):7.1f} deg, {s[1]:.3f} m, {s[2]:+.3f} m, "
          f"{np.rad2deg(s[3]):7.1f} deg)  {'feasible' if ok else 'violates ' + ', '.join(bad)}")
q_sel = A.ik(slot, psi, q_ref=q_now)
x_sel = A.task_x(q_sel)
print("  selected (smallest joint motion from the pick pose):", q_sel)
print("  FK backcheck: position error", np.abs(x_sel[:3] - slot).max(),
      "  yaw error modulo 90 deg", abs(A.wrap(4 * (x_sel[3] - psi)) / 4))

# --- 2. backcheck over the whole task and random targets ------------------------
rng = np.random.default_rng(3)
targets = [(p, 0.0) for p in A.pallet_slots()] + \
          [(A.PICK_CENTER, y) for y in np.linspace(-A.PICK_YAW_RANGE, A.PICK_YAW_RANGE, 9)]
err_task = 0.0
for p, y in targets:
    q = A.ik(p, y)
    assert q is not None, "a task target is not reachable!"
    dy = A.wrap(4 * (A.tool_yaw(q) - y)) / 4          # yaw error modulo the box symmetry
    err_task = max(err_task, np.abs(A.fk(q)[:3, 3] - p).max(), abs(dy))
err_rand = 0.0
n_rand = 5000
for _ in range(n_rand):
    x = A.task_x(rng.uniform(A.Q_MIN, A.Q_MAX))
    q = A.ik(x[:3], x[3], symmetry=1)
    err_rand = max(err_rand, np.abs(A.task_x(q)[:3] - x[:3]).max(),
                   abs(A.wrap(A.task_x(q)[3] - x[3])))
print(f"\nBackcheck FK(IK(x)) on the {len(targets)} task targets: max error {err_task:.1e}")
print(f"Backcheck FK(IK(x)) on {n_rand} random reachable targets: max error {err_rand:.1e}")

# --- 3. reachability ----------------------------------------------------------------
p_far = np.array([1.40, 0.80, 0.50])          # r = 1.61 m > q3_max = 1.40 m
print(f"\nTarget p = {p_far}: r = {np.hypot(*p_far[:2]):.2f} m > q3_max = {A.Q_MAX[2]} m"
      f" -> no feasible solution: {A.ik(p_far, 0.0) is None}  (check reachability before IK)")

A.save_results("03_ik", dict(err_task=err_task, err_random=err_rand, n_random=n_rand,
                             n_task_targets=len(targets), q_selected=q_sel))

# --- Figure -------------------------------------------------------------------
fig, axs = plt.subplots(1, 2, figsize=(12, 5.4))
th = np.linspace(A.Q_MIN[0], A.Q_MAX[0], 200)
for ax in axs:
    for rr in (A.Q_MIN[2], A.Q_MAX[2]):
        ax.plot(rr * np.cos(th), rr * np.sin(th), "k--", lw=0.8)
    ax.plot(0, 0, "ks", ms=8)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
ax = axs[0]
for s in sols[::4]:
    c = "#16a085" if A.in_limits(s) else "#c0392b"
    u = np.array([np.cos(s[0]), np.sin(s[0])])
    tail, head = (s[2] - A.BEAM_LENGTH) * u, s[2] * u
    ax.plot([tail[0], head[0]], [tail[1], head[1]], color=c, lw=4, alpha=0.7,
            label=("branch A: q3 = +r (feasible)" if A.in_limits(s)
                   else "branch B: q1 + 180°, q3 = -r (not feasible)"))
ax.plot(*slot[:2], "k*", ms=14, label="target slot")
ax.legend(fontsize=8, loc="lower left")
ax.set_title("Two arm branches for the same target (top view)")

ax = axs[1]
ax.plot(*p_far[:2], "rx", ms=12, mew=2, label="target outside W (no solution)")
for p in A.pallet_slots()[:8]:
    ax.plot(*p[:2], "s", color="#c8a165", ms=9)
ax.plot(*A.PICK_CENTER[:2], "s", color="#7f8c8d", ms=9, label="task points (all reachable)")
ax.legend(fontsize=8, loc="lower left")
ax.set_title(r"Reachability: $q_{3,min} \leq r \leq q_{3,max}$ (dashed)")
fig.tight_layout()
A.savefig(fig, "03_ik.png")
