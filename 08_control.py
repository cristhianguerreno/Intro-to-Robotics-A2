"""
08_control.py -- Lesson 9 (control), basic level.  Book: Corke RVC3 Sec. 9.1, 9.4.

The robot (plant) is simulated with its dynamics  M(q) qdd + C qd + g + B qd = tau,
with the real 5 kg box in the gripper while carrying.  Two controllers track the
pick-and-place cycle of 07_trajectory.py (digital, Ts = 1 ms):

  1. PD (independent joint control)       tau = Kp e + Kd e_dot
  2. PD + gravity compensation             tau = g(q) + Kp e + Kd e_dot

Requirement R8: TCP error when the box is released <= 10 mm.
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A

np.set_printoptions(precision=3, suppress=True)
print("08  Joint control (PD and PD + gravity compensation)")

Ts = 0.001
cyc = A.plan_cycle(9, pick_yaw=np.deg2rad(15), adaptive=True, dt=Ts)
t, q_ref, qd_ref = cyc["t"], cyc["q"], cyc["qd"]
carry = cyc["carry"]
rel = [s for s in cyc["segments"] if s["name"] == "release"][0]
k_rel = int(round(rel["t0"] / Ts))                   # instant the gripper opens

# gains: each joint behaves like a mass-spring-damper, critically damped (zeta = 1)
# with natural frequency wn:  Kp = m wn^2,  Kd = 2 zeta m wn   (m = joint inertia)
wn, zeta = 25.0, 1.0
m_joint = np.diag(A.dynamics_closed_form(np.array([0, 1.2, 1.0, 0]), np.zeros(4), 0.0)[0])
Kp = m_joint * wn ** 2
Kd = 2 * zeta * m_joint * wn
print(f"Gains (wn = {wn} rad/s, zeta = {zeta}): Kp = {Kp.round(1)}, Kd = {Kd.round(1)}")


def simulate(gravity_comp):
    q, qd = q_ref[0].copy(), np.zeros(4)
    Q, TAU = [], []
    for k in range(len(t)):
        mp = A.PAYLOAD if carry[k] else 0.0
        e = q_ref[k] - q
        e[[0, 3]] = A.wrap(e[[0, 3]])
        tau = Kp * e + Kd * (qd_ref[k] - qd)
        if gravity_comp:
            tau = tau + A.gravity(q, 0.0)            # model of the arm without the box
        tau = np.clip(tau, -A.TAU_PEAK, A.TAU_PEAK)  # actuator limit
        qdd = A.forward_dynamics(q, qd, tau, mp)     # plant
        qd = qd + Ts * qdd
        q = q + Ts * qd
        Q.append(q.copy())
        TAU.append(tau)
    return np.array(Q), np.array(TAU)


res = {}
for name, gc in [("PD", False), ("PD + gravity", True)]:
    Q, TAU = simulate(gc)
    e_tcp = np.array([np.linalg.norm(A.fk(a)[:3, 3] - A.fk(b)[:3, 3])
                      for a, b in zip(Q[::10], q_ref[::10])])
    e_rel = np.linalg.norm(A.fk(Q[k_rel])[:3, 3] - A.fk(q_ref[k_rel])[:3, 3])
    res[name] = dict(Q=Q, e_tcp=e_tcp, e_rel=e_rel, e_max=e_tcp.max(),
                     peak=np.abs(TAU).max(axis=0) / A.TAU_PEAK)
    print(f"\n{name}: TCP error max {1000 * e_tcp.max():.1f} mm, at release {1000 * e_rel:.1f} mm"
          f" -> R8 (<= 10 mm) {'PASS' if e_rel <= 0.010 else 'FAIL'};"
          f" peak |tau| / rating = {res[name]['peak'].round(2)}")
sag = A.gravity(q_ref[0], 0.0)[1] / Kp[1]
print(f"\n-> PD alone: the lift sags by g / Kp = {1000 * sag:.0f} mm (more with the box),"
      " because the error must create the force that holds the weight.")
print("   Gravity compensation gives that force from the model, so only the unknown box")
print("   weight is left for the feedback.  (Next step, not used here: computed torque.)")

A.save_results("08_control", {k: dict(e_release=v["e_rel"], e_max=v["e_max"]) for k, v in res.items()})

# --- Figure --------------------------------------------------------------------
fig, axs = plt.subplots(1, 2, figsize=(13, 4.6))
colors = {"PD": "#c0392b", "PD + gravity": "#2980b9"}
for k, v in res.items():
    axs[0].plot(t[::10], 1000 * v["e_tcp"], color=colors[k], label=k)
    axs[1].plot(t, 1000 * (v["Q"][:, 1] - q_ref[:, 1]), color=colors[k], label=k)
for s in cyc["segments"]:
    for ax in axs:
        ax.axvline(s["t0"], color="gray", lw=0.4)
axs[0].axvline(rel["t0"], color="k", ls="--", lw=1)
axs[0].text(rel["t0"] + 0.05, 1, "release", fontsize=8)
axs[0].axhline(10, color="k", ls=":", lw=1)
axs[0].set_xlabel("t [s]")
axs[0].set_ylabel("TCP position error [mm]")
axs[0].set_title("Gripper tracking error (R8: 10 mm at release)")
axs[0].legend(fontsize=8)
axs[1].set_xlabel("t [s]")
axs[1].set_ylabel("lift error q2 - q2_ref [mm]")
axs[1].set_title("Lift axis: PD sags by g/Kp, more with the box")
axs[1].legend(fontsize=8)
fig.tight_layout()
A.savefig(fig, "08_control.png")
