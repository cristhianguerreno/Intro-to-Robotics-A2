"""
03_inverse_kinematics.py -- Lesson 5 (inverse kinematics)

  * closed-form IK  S(x_d) = {q in Q : f(q) = x_d}   (set-valued: arm branches x grasps)
  * feasibility filter (joint limits) and branch choice (smallest joint motion)
  * numerical IK with damped least squares, seeds, residual backcheck
  * reachability and nearest attainable target
Book: Corke RVC3 Sec. 7.2, 8.5.   Slides: Craig Ch. 4 (solvability, multiple solutions).
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A

np.set_printoptions(precision=4, suppress=True)
print("03  Inverse kinematics")

print("""
Closed form.  Given x_d = (x, y, z, psi):
  r  = sqrt(x^2 + y^2)
  q1 = atan2(y, x)          , q3 = +r       (branch A)
  q1 = atan2(y, x) + pi     , q3 = -r       (branch B, arm reversed)
  q2 = z + L_tool
  q4 = q1 + pi/2 - (psi + k * pi/2),  k = 0..3   (4 grasps of a square box)
-> up to 2 x 4 = 8 solutions; the joint limits keep the feasible subset.""")

# --- 1. the solution set for one pallet slot -----------------------------------
slot = A.pallet_slots()[6]          # layer 1, far row, x = 0.15
psi = 0.0
q_now = A.ik(A.PICK_CENTER, 0.0)    # robot comes from the AGV pick pose
sols = A.ik_all(slot, psi)
print(f"\nTarget slot p = {slot}, psi = 0.  All 8 candidates:")
for s in sols:
    ok = A.in_limits(s)
    bad = [A.JOINT_NAMES[i] for i in range(4) if s[i] < A.Q_MIN[i] - 1e-9 or s[i] > A.Q_MAX[i] + 1e-9]
    print(f"  q = ({np.rad2deg(s[0]):7.1f} deg, {s[1]:.3f} m, {s[2]:+.3f} m, "
          f"{np.rad2deg(s[3]):7.1f} deg)  {'feasible' if ok else 'violates ' + ', '.join(bad)}")
q_sel = A.ik(slot, psi, q_ref=q_now)
x_sel = A.task_x(q_sel)
print("  selected (closest to the current q):", q_sel,
      "\n  FK backcheck: position error", np.abs(x_sel[:3] - slot).max(),
      " yaw error modulo 90 deg", abs(A.wrap(4 * (x_sel[3] - psi)) / 4))

# --- 2. backcheck over the whole task and random targets ------------------------
rng = np.random.default_rng(3)
targets = [(p, 0.0) for p in A.pallet_slots()] + \
          [(A.PICK_CENTER, y) for y in np.linspace(-A.PICK_YAW_RANGE, A.PICK_YAW_RANGE, 9)]
err_task = 0.0
for p, y in targets:
    q = A.ik(p, y)
    assert q is not None, "a task target is not reachable!"
    T = A.fk(q)
    # yaw error modulo the 90 deg box symmetry
    dy = A.wrap(4 * (A.tool_yaw(q) - y)) / 4
    err_task = max(err_task, np.abs(T[:3, 3] - p).max(), abs(dy))
err_rand = 0.0
n_rand = 10000
for _ in range(n_rand):
    q_true = rng.uniform(A.Q_MIN, A.Q_MAX)
    x = A.task_x(q_true)
    q = A.ik(x[:3], x[3], symmetry=1)
    err_rand = max(err_rand, np.abs(A.task_x(q)[:3] - x[:3]).max(),
                   abs(A.wrap(A.task_x(q)[3] - x[3])))
print(f"\nBackcheck FK(IK(x)) on the {len(targets)} task targets: max error {err_task:.1e}")
print(f"Backcheck FK(IK(x)) on {n_rand} random reachable targets: max error {err_rand:.1e}")

# --- 3. numerical IK (damped least squares) from different seeds ----------------
x_d = np.r_[slot, psi]
seeds = {"seed near the solution": np.array([1.3, 1.0, 1.0, 0.0]),
         "seed at the pick pose": q_now,
         "seed behind the robot": np.array([-1.9, 1.0, 0.8, 0.0])}
dls = {}
print("\nNumerical IK (DLS, lambda = 0.05):")
for name, q0 in seeds.items():
    q, hist = A.ik_dls(x_d, q0)
    dls[name] = (q, hist)
    print(f"  {name:<27} -> q = {q}  iterations {len(hist):3d}  residual {hist[-1]:.1e}"
          f"  in limits: {A.in_limits(q)}")
print("  -> every converged q passes the FK residual test, but the seed decides the")
print("     branch: from behind the robot DLS finds q3 < 0 (branch B), which is not")
print("     feasible.  The robot therefore uses the closed form + limit filter.")

# --- 4. reachability and nearest attainable target ------------------------------
p_far = np.array([1.40, 0.80, 0.50])          # r = 1.61 m > q3_max = 1.40 m
print(f"\nUnreachable target p = {p_far} (r = {np.hypot(*p_far[:2]):.3f} m):",
      "closed-form feasible set is empty ->", A.ik(p_far, 0.0) is None)
q_near, resid = A.nearest_reachable(p_far)
print(f"  nearest attainable point {A.fk(q_near)[:3, 3]}  residual d = {resid:.4f} m"
      f"  (expected r - q3_max = {np.hypot(*p_far[:2]) - A.Q_MAX[2]:.4f} m)")

A.save_results("03_ik", dict(err_task=err_task, err_random=err_rand, n_random=n_rand,
                             n_task_targets=len(targets), q_selected=q_sel,
                             dls={k: dict(q=v[0], iters=len(v[1]), resid=v[1][-1],
                                          feasible=A.in_limits(v[0])) for k, v in dls.items()},
                             nearest_residual=resid))

# --- Figure -------------------------------------------------------------------
fig, axs = plt.subplots(1, 3, figsize=(16, 5.2))
ax = axs[0]
th = np.linspace(A.Q_MIN[0], A.Q_MAX[0], 200)
for rr in (A.Q_MIN[2], A.Q_MAX[2]):
    ax.plot(rr * np.cos(th), rr * np.sin(th), "k--", lw=0.8)
ax.fill_between([], [], [])
for s in sols[::4]:
    c = "#16a085" if A.in_limits(s) else "#c0392b"
    u = np.array([np.cos(s[0]), np.sin(s[0])])
    tail, head = (s[2] - A.BEAM_LENGTH) * u, s[2] * u
    ax.plot([tail[0], head[0]], [tail[1], head[1]], color=c, lw=4, alpha=0.7,
            label=("branch A: q3 = +r (feasible)" if A.in_limits(s)
                   else "branch B: q1 + pi, q3 = -r (q3 < q3_min)"))
    ax.plot(*head, "o", color=c)
ax.plot(*slot[:2], "k*", ms=14, label="target slot")
ax.plot(0, 0, "ks", ms=8)
ax.set_aspect("equal")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.legend(fontsize=8, loc="lower left")
ax.set_title("Two arm branches (top view)\nwrist point = end of the beam")

ax = axs[1]
for name, (q, hist) in dls.items():
    ax.semilogy(np.maximum(hist, 1e-16), "-o", ms=3,
                label=f"{name} ({'feasible' if A.in_limits(q) else 'NOT feasible'})")
ax.axhline(1e-10, color="k", ls=":", lw=1)
ax.set_xlabel("iteration k")
ax.set_ylabel(r"residual $\|x_d - x(q_k)\|$")
ax.legend(fontsize=8)
ax.set_title("Numerical IK (DLS): convergence from 3 seeds")

ax = axs[2]
for rr in (A.Q_MIN[2], A.Q_MAX[2]):
    ax.plot(rr * np.cos(th), rr * np.sin(th), "k--", lw=0.8)
ax.plot([A.Q_MIN[2] * np.cos(th[0]), A.Q_MAX[2] * np.cos(th[0])],
        [A.Q_MIN[2] * np.sin(th[0]), A.Q_MAX[2] * np.sin(th[0])], "k--", lw=0.8)
ax.plot([A.Q_MIN[2] * np.cos(th[-1]), A.Q_MAX[2] * np.cos(th[-1])],
        [A.Q_MIN[2] * np.sin(th[-1]), A.Q_MAX[2] * np.sin(th[-1])], "k--", lw=0.8)
pn = A.fk(q_near)[:3, 3]
ax.plot(*p_far[:2], "rx", ms=12, mew=2, label="desired (unreachable)")
ax.plot(*pn[:2], "go", ms=8, label=f"nearest attainable, d = {resid:.3f} m")
ax.plot([p_far[0], pn[0]], [p_far[1], pn[1]], "r:")
for p in A.pallet_slots()[:8]:
    ax.plot(*p[:2], "s", color="#c8a165", ms=9)
ax.plot(*A.PICK_CENTER[:2], "s", color="#7f8c8d", ms=9, label="task points")
ax.set_aspect("equal")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.legend(fontsize=8, loc="lower left")
ax.set_title(r"Reachability $p_d \in W$ and nearest target" + "\n" +
             r"$q^* = \arg\min_q \|p(q) - p_d\|$")
fig.tight_layout()
A.savefig(fig, "03_ik.png")
