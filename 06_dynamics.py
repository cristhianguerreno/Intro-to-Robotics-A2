"""
06_dynamics.py -- Lesson 7 (statics, mass properties and dynamics)

  * mass budget, centre of mass (affine average), inertia tensors (parallel axis)
  * M(q), C(q, q_dot), g(q) from the generic Jacobian formulas, checked against the
    closed-form Euler-Lagrange model of the R-P-P-R arm
  * forward dynamics energy check, base (anchor) wrench, gripper force
Book: Corke RVC3 Ch. 9 (9.2-9.3) and Sec. 3.2.  Slides: Craig Ch. 6.
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A

np.set_printoptions(precision=4, suppress=True)
print("06  Mass properties and dynamics")

# --- mass budget ------------------------------------------------------------------
print("\nMass budget (moving parts)")
for b in A.bodies(A.PAYLOAD):
    print(f"  {b['name']:<30} m = {b['m']:5.1f} kg   com (own frame) = {np.array(b['com'])}")
m_tot = sum(b["m"] for b in A.bodies(A.PAYLOAD))
print(f"  total with box: {m_tot:.1f} kg   (plus the fixed floor plate, not moving)")

q_ref = A.ik(A.pallet_slots()[-1], 0.0)
c, M_ = A.total_com(q_ref, A.PAYLOAD)
print(f"\nCentre of mass at the far-top slot pose: p_C = {c} (affine average of {len(A.bodies(A.PAYLOAD))} bodies)")

# parallel-axis example: beam inertia about the column axis
m3 = A.BODIES[2]["m"]
for q3 in (0.5, 1.4):
    d = q3 - A.BEAM_LENGTH / 2
    print(f"  beam about the column axis, q3 = {q3:.1f} m: I = mL^2/12 + m d^2 = "
          f"{m3 * A.BEAM_LENGTH ** 2 / 12:.2f} + {m3 * d ** 2:.2f} = {m3 * A.BEAM_LENGTH ** 2 / 12 + m3 * d ** 2:.2f} kg m^2")


# --- closed-form Euler-Lagrange model (A.dynamics_closed_form) ----------------------
closed_form = A.dynamics_closed_form


rng = np.random.default_rng(1)
e_M = e_C = e_g = 0.0
sym = pd = True
for _ in range(200):
    q = rng.uniform(A.Q_MIN, A.Q_MAX)
    qd = rng.uniform(-A.QD_MAX, A.QD_MAX)
    mp = rng.choice([0.0, A.PAYLOAD, A.PAYLOAD_MAX])
    M = A.mass_matrix(q, mp)
    Mc, Cqd_c, gc = closed_form(q, qd, mp)
    e_M = max(e_M, np.abs(M - Mc).max())
    e_C = max(e_C, np.abs(A.coriolis(q, qd, mp) @ qd - Cqd_c).max())
    e_g = max(e_g, np.abs(A.gravity(q, mp) - gc).max())
    sym &= np.allclose(M, M.T)
    pd &= bool(np.all(np.linalg.eigvalsh(M) > 0))
print("\nGeneric model vs hand-derived Euler-Lagrange model (200 random states):")
print(f"  max |M - M_lagrange| = {e_M:.1e},  |C qd - (C qd)_lagrange| = {e_C:.1e},"
      f"  |g - g_lagrange| = {e_g:.1e}")
print(f"  M symmetric: {sym},  M positive definite: {pd}")
print("""  Equations of motion (R-P-P-R arm):
    tau1 = M11(q3) q1dd - (I4+Ib) q4dd + 2 h(q3) q1d q3d          (Coriolis)
    f2   = (m2+m3+m4+mp) (q2dd + g)                                 (gravity only here)
    f3   = (m3+m4+mp) q3dd - h(q3) q1d^2                            (centrifugal)
    tau4 = (I4+Ib) (q4dd - q1dd)
  with h(q3) = m3 (q3 - L_beam/2) + (m4+mp) q3""")
print(f"  gravity vector g(q) = {A.gravity(q_ref, A.PAYLOAD)}  -> constant, only the lift")

# --- forward dynamics energy check ---------------------------------------------------
def rk4(q, qd, dt, mp):
    def f(x):
        return np.r_[x[4:], A.forward_dynamics(x[:4], x[4:], np.zeros(4), mp, friction=False)
                     + np.r_[0, 0, 0, 0]]
    x = np.r_[q, qd]
    k1 = f(x)
    k2 = f(x + dt / 2 * k1)
    k3 = f(x + dt / 2 * k2)
    k4 = f(x + dt * k3)
    x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x[:4], x[4:]


q, qd = np.array([0, 1.2, 0.9, 0]), np.array([1.0, 0.0, 0.0, 0.5])
dt, T_sim = 0.005, 3.0
E, tt, Q3 = [], [], []
for k in range(int(T_sim / dt)):
    E.append(A.kinetic_energy(q, qd, A.PAYLOAD) + A.potential_energy(q, A.PAYLOAD))
    tt.append(k * dt)
    Q3.append(q[2])
    q, qd = rk4(q, qd, dt, A.PAYLOAD)
E = np.array(E)
drift = np.abs(E - E[0]).max() / E[0]
print(f"\nUnforced, frictionless simulation (RK4, dt = {dt} s, {T_sim} s): relative energy drift "
      f"{drift:.1e}")
print(f"  the spinning arm slides out by centrifugal force: q3 {Q3[0]:.2f} -> {Q3[-1]:.2f} m"
      " (that is why the extension needs a brake / holding force)")

# --- base wrench (anchor bolts) ------------------------------------------------------
print("\nStatic overturning moment on the floor anchors (worst case: arm fully extended)")
m_col = A.BODIES[0]["m"]
for mp in (0.0, A.PAYLOAD, A.PAYLOAD_MAX):
    qq = np.array([0, A.Q_MAX[1], A.Q_MAX[2], 0])
    cc, mm = A.total_com(qq, mp)
    Mo = mm * A.G * np.hypot(cc[0], cc[1])
    print(f"  payload {mp:3.1f} kg: COM radius {np.hypot(cc[0], cc[1]):.3f} m, total weight "
          f"{mm * A.G:6.1f} N, moment {Mo:6.1f} N*m")
anchor_radius = 0.25
print(f"  with 4 bolts on a {2 * anchor_radius:.2f} m square pattern each bolt sees about "
      f"{Mo / (2 * anchor_radius):.0f} N extra tension: the floor anchoring is easy.")

# --- gripper force -------------------------------------------------------------------
mu, SF = 0.5, 2.0
a_max = A.QDD_MAX[1]
F_grip = A.PAYLOAD_MAX * (A.G + a_max) * SF / (2 * mu)
print(f"\nGripper: friction grasp with 2 fingers, mu = {mu}, safety factor {SF}:")
print(f"  N >= m (g + a_lift,max) SF / (2 mu) = {F_grip:.0f} N per finger for {A.PAYLOAD_MAX} kg")

A.save_results("06_dynamics", dict(err_M=e_M, err_C=e_C, err_g=e_g, M_symmetric=sym,
                                   M_posdef=pd, energy_drift=drift,
                                   lift_static_force_max=(sum(b["m"] for b in A.BODIES[1:])
                                                          + A.PAYLOAD_MAX) * A.G,
                                   overturning_moment=Mo, grip_force=F_grip,
                                   mass_total=m_tot))

# --- Figures -------------------------------------------------------------------------
fig, axs = plt.subplots(1, 3, figsize=(17, 5))
q3s = np.linspace(A.Q_MIN[2], A.Q_MAX[2], 60)
ax = axs[0]
for mp, ls in [(0.0, "-"), (A.PAYLOAD, "--"), (A.PAYLOAD_MAX, ":")]:
    M11 = [A.mass_matrix(np.array([0, 1.2, q3, 0]), mp)[0, 0] for q3 in q3s]
    ax.plot(q3s, M11, ls, label=f"payload {mp} kg")
ax.set_xlabel("extension q3 [m]")
ax.set_ylabel(r"$M_{11}(q)$  [kg m²]")
ax.set_title("Base inertia felt by the base motor\ngrows with q3² (parallel-axis term)")
ax.legend(fontsize=8)
ax2 = ax.twinx()
kap = [np.linalg.cond(A.mass_matrix(np.array([0, 1.2, q3, 0]), A.PAYLOAD)[:3, :3]) for q3 in q3s]
ax2.plot(q3s, kap, color="gray", alpha=0.6)
ax2.set_ylabel(r"$\kappa(M)$ (q1, q2, q3 block)", color="gray")

ax = axs[1]
ax.plot(tt, (E - E[0]) / E[0])
ax.set_xlabel("time [s]")
ax.set_ylabel(r"relative energy error $(E - E_0)/E_0$")
ax.set_title("Forward dynamics check: total energy\n(no torque, no friction) stays constant")

ax = axs[2]
qq = np.array([np.deg2rad(20), 1.5, 1.2, 0])
st = A.body_state(qq, A.PAYLOAD)
for b, cpos, _ in st:
    rr = np.hypot(cpos[0], cpos[1])
    ax.scatter(rr, cpos[2], s=b["m"] * 25, alpha=0.6, label=f"{b['name']} ({b['m']} kg)")
cc, _ = A.total_com(qq, A.PAYLOAD)
ax.plot(np.hypot(cc[0], cc[1]), cc[2], "k*", ms=16, label="total COM")
ax.axvline(0, color="k", lw=4, alpha=0.3)
ax.set_xlabel("radius from the column axis [m]")
ax.set_ylabel("z [m]")
ax.set_xlim(-0.4, 1.5)
ax.set_ylim(0, 2.2)
ax.legend(fontsize=7, loc="lower right", markerscale=0.5)
ax.set_title("Centre of mass as an affine average\n(marker size ~ mass)")
fig.tight_layout()
A.savefig(fig, "06_dynamics.png")
