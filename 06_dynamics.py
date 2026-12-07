"""
06_dynamics.py -- Lesson 7 (mass properties and dynamics), basic level

  * mass budget, centre of mass (weighted average), parallel-axis theorem
  * equations of motion of the R-P-P-R arm from Euler-Lagrange (short closed form)
  * checks: M symmetric and positive definite, g(q) = dU/dq
  * design numbers: lift force, gripper force
Book: Corke RVC3 Ch. 9 (9.2) and Sec. 3.2.   Slides: Craig Ch. 6.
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
print(f"  total with box: {m_tot:.1f} kg")

q_ref = A.ik(A.pallet_slots()[-1], 0.0)
c, _ = A.total_com(q_ref, A.PAYLOAD)
print(f"\nCentre of mass p_C = (1/M) sum m_i p_i at the far-top slot pose: {c}")

m3 = A.BODIES[2]["m"]
for q3 in (0.5, 1.4):
    d = q3 - A.BEAM_LENGTH / 2
    print(f"  beam inertia about the column axis, q3 = {q3:.1f} m: I = mL^2/12 + m d^2 = "
          f"{m3 * A.BEAM_LENGTH ** 2 / 12:.2f} + {m3 * d ** 2:.2f} = "
          f"{m3 * A.BEAM_LENGTH ** 2 / 12 + m3 * d ** 2:.2f} kg m^2   (parallel-axis theorem)")

# --- equations of motion ---------------------------------------------------------------
print("""
Euler-Lagrange, L = K - U  ->  M(q) qdd + C(q, qd) qd + g(q) = tau
    tau1 = M11(q3) q1dd - (I4+Ib) q4dd + 2 h(q3) q1d q3d          (Coriolis)
    f2   = (m2+m3+m4+mp) (q2dd + g)                                 (gravity only here)
    f3   = (m3+m4+mp) q3dd - h(q3) q1d^2                            (centrifugal)
    tau4 = (I4+Ib) (q4dd - q1dd)
  with M11 = I_column + I_carriage + I_beam(q3) + (m4+mp) q3^2 + I4 + Ib,
       h(q3) = m3 (q3 - L_beam/2) + (m4+mp) q3""")

rng = np.random.default_rng(1)
ok_sym = ok_pd = True
e_g = 0.0
for _ in range(200):
    q = rng.uniform(A.Q_MIN, A.Q_MAX)
    mp = rng.choice([0.0, A.PAYLOAD, A.PAYLOAD_MAX])
    M, _, g = A.dynamics_closed_form(q, np.zeros(4), mp)
    ok_sym &= bool(np.allclose(M, M.T))
    ok_pd &= bool(np.all(np.linalg.eigvalsh(M) > 0))
    # g(q) = dU/dq, with U = sum m_i g z_i (finite differences)
    h = 1e-6
    g_num = np.array([(A.potential_energy(q + h * e, mp) - A.potential_energy(q - h * e, mp)) / (2 * h)
                      for e in np.eye(4)])
    e_g = max(e_g, np.abs(g - g_num).max())
print(f"\nChecks on 200 random states: M symmetric {ok_sym}, M positive definite {ok_pd},"
      f" |g(q) - dU/dq| = {e_g:.1e}")
g5 = A.gravity(q_ref, A.PAYLOAD)
print(f"  g(q) with the 5 kg box = {g5.round(2)}  -> constant, only the lift holds weight")

# --- design numbers ---------------------------------------------------------------------
lift_static = A.gravity(q_ref, A.PAYLOAD_MAX)[1]
lift_dyn = lift_static * (1 + A.QDD_MAX[1] / A.G)
print(f"\nLift: holding force with 7.5 kg = {lift_static:.0f} N; while accelerating up at"
      f" {A.QDD_MAX[1]} m/s^2 = {lift_dyn:.0f} N")
mu, SF = 0.5, 2.0
F_grip = A.PAYLOAD_MAX * (A.G + A.QDD_MAX[1]) * SF / (2 * mu)
print(f"Gripper: N >= m (g + a_max) SF / (2 mu) = {F_grip:.0f} N per finger "
      f"(7.5 kg, mu = {mu}, safety factor {SF})")

A.save_results("06_dynamics", dict(M_symmetric=ok_sym, M_posdef=ok_pd, err_g=e_g,
                                   lift_static_force_max=lift_static, lift_dyn_force=lift_dyn,
                                   grip_force=F_grip, mass_total=m_tot))

# --- Figure ---------------------------------------------------------------------------
fig, axs = plt.subplots(1, 2, figsize=(12.5, 4.8))
q3s = np.linspace(A.Q_MIN[2], A.Q_MAX[2], 60)
ax = axs[0]
for mp, ls in [(0.0, "-"), (A.PAYLOAD, "--"), (A.PAYLOAD_MAX, ":")]:
    M11 = [A.dynamics_closed_form(np.array([0, 1.2, q3, 0]), np.zeros(4), mp)[0][0, 0] for q3 in q3s]
    ax.plot(q3s, M11, ls, label=f"box {mp} kg")
ax.set_xlabel("extension q3 [m]")
ax.set_ylabel(r"$M_{11}(q)$  [kg m²]")
ax.set_title("Inertia felt by the base motor grows with q3²")
ax.legend(fontsize=8)

ax = axs[1]
qq = np.array([np.deg2rad(20), 1.5, 1.2, 0])
for b, cpos, _ in A.body_state(qq, A.PAYLOAD):
    ax.scatter(np.hypot(cpos[0], cpos[1]), cpos[2], s=b["m"] * 25, alpha=0.6,
               label=f"{b['name']} ({b['m']} kg)")
cc, _ = A.total_com(qq, A.PAYLOAD)
ax.plot(np.hypot(cc[0], cc[1]), cc[2], "k*", ms=16, label="total centre of mass")
ax.axvline(0, color="k", lw=4, alpha=0.3)
ax.set_xlabel("radius from the column axis [m]")
ax.set_ylabel("z [m]")
ax.set_xlim(-0.2, 1.5)
ax.set_ylim(0, 2.2)
ax.legend(fontsize=7, loc="lower right", markerscale=0.4)
ax.set_title("Centre of mass = weighted average (marker size ~ mass)")
fig.tight_layout()
A.savefig(fig, "06_dynamics.png")
