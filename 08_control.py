"""
08_control.py -- Book Ch. 9 (dynamics and control) + Lesson 9 (actuation, control, simulation)

The plant is the full nonlinear model  M(q) qdd + C qd + g + B qd = sat(tau)  with the
real box (5 kg) in the gripper while carrying.  Three digital controllers (Ts = 1 ms)
track the pick-and-place cycle of 07_trajectory.py:

  1. independent-joint PD                           tau = Kp e + Kd e_dot        (RVC3 9.1)
  2. PD + gravity compensation                      tau = g(q) + Kp e + Kd e_dot  (Lesson 9)
  3. computed torque (model does NOT know the box)  tau = M(qdd_d + Kd e_dot + Kp e) + C qd + g
                                                                                   (RVC3 9.4.2)
  4. computed torque whose model includes the nominal 5 kg box while carrying
Requirement R8: TCP error when the box is released <= 5 mm.
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A

np.set_printoptions(precision=3, suppress=True)
print("08  Joint control and simulation")

Ts = 0.001
cyc = A.plan_cycle(9, pick_yaw=np.deg2rad(15), adaptive=True, dt=Ts)
t, qd_ref, qdd_ref, q_ref = cyc["t"], cyc["qd"], cyc["qdd"], cyc["q"]
carry = cyc["carry"]
rel = [s for s in cyc["segments"] if s["name"] == "release"][0]
k_rel = int(round(rel["t0"] / Ts))                   # instant the gripper opens

# gains: critically damped 2nd-order error dynamics, wn = 25 rad/s, using a nominal
# (diagonal) inertia per joint  ->  Kp = m wn^2, Kd = 2 zeta m wn
wn, zeta = 25.0, 1.0
M_nom = np.diag(A.dynamics_closed_form(np.array([0, 1.2, 1.0, 0]), np.zeros(4), 0.0)[0])
Kp = M_nom * wn ** 2
Kd = 2 * zeta * M_nom * wn
print(f"Gains (wn = {wn} rad/s, zeta = {zeta}): Kp = {Kp.round(1)}, Kd = {Kd.round(1)}")

rng = np.random.default_rng(0)
ENC = np.array([1e-5, 1e-5, 1e-5, 1e-5])            # encoder resolution (rad or m)


def simulate(ctrl):
    q, qd = q_ref[0].copy(), np.zeros(4)
    q[1] -= A.gravity(q, 0)[1] / Kp[1] if ctrl == "PD" else 0.0  # start at its sag
    q_prev_meas = np.round(q / ENC) * ENC
    v_est = np.zeros(4)
    log_q, log_tau = [], []
    for k in range(len(t)):
        mp = A.PAYLOAD if carry[k] else 0.0
        # --- sensor: quantised encoders, filtered finite-difference velocity
        q_meas = np.round(q / ENC) * ENC
        v_raw = (q_meas - q_prev_meas) / Ts
        v_est = 0.7 * v_est + 0.3 * v_raw            # first-order low-pass filter
        q_prev_meas = q_meas
        e = q_ref[k] - q_meas
        e[[0, 3]] = A.wrap(e[[0, 3]])
        ed = qd_ref[k] - v_est
        # --- control law pi(e, z_hat)
        if ctrl == "PD":
            tau = Kp * e + Kd * ed
        elif ctrl == "PD + gravity":
            tau = A.gravity(q_meas, 0.0) + Kp * e + Kd * ed
        else:  # computed torque; the model knows the box only in the "+ box model" variant
            mp_model = A.PAYLOAD if (ctrl.endswith("box model") and carry[k]) else 0.0
            M, Cqd, g = A.dynamics_closed_form(q_meas, v_est, mp_model)
            tau = M @ (qdd_ref[k] + Kd / M_nom * ed + Kp / M_nom * e) + Cqd + g \
                + A.FRICTION_VISCOUS * v_est
        tau = np.clip(tau, -A.TAU_PEAK, A.TAU_PEAK)  # actuator saturation
        # --- plant (true model with the real box), semi-implicit Euler
        qdd = A.forward_dynamics_fast(q, qd, tau, mp)
        qd = qd + Ts * qdd
        q = q + Ts * qd
        log_q.append(q.copy())
        log_tau.append(tau)
    return np.array(log_q), np.array(log_tau)


res = {}
for ctrl in ["PD", "PD + gravity", "computed torque", "CT + box model"]:
    Q, TAU = simulate(ctrl)
    P = np.array([A.fk(q)[:3, 3] for q in Q[::10]])
    Pr = np.array([A.fk(q)[:3, 3] for q in q_ref[::10]])
    e_tcp = np.linalg.norm(P - Pr, axis=1)
    e_rel = np.linalg.norm(A.fk(Q[k_rel])[:3, 3] - A.fk(q_ref[k_rel])[:3, 3])
    rms = np.sqrt(np.mean((Q - q_ref) ** 2, axis=0))
    sat = np.mean(np.any(np.abs(TAU) >= A.TAU_PEAK - 1e-9, axis=1))
    res[ctrl] = dict(Q=Q, TAU=TAU, e_tcp=e_tcp, e_rel=e_rel, rms=rms,
                     e_max=e_tcp.max(), sat=sat)
    print(f"\n{ctrl}:")
    print(f"  RMS joint error = {rms.round(5)}  (rad, m, m, rad)")
    print(f"  TCP error: max {1000 * e_tcp.max():.1f} mm, RMS {1000 * np.sqrt(np.mean(e_tcp ** 2)):.1f} mm,"
          f" at release {1000 * e_rel:.2f} mm -> R8 (<= 5 mm) {'PASS' if e_rel <= 0.005 else 'FAIL'}")
    print(f"  time in saturation {100 * sat:.1f} %,  peak |tau| / rating = "
          f"{(np.abs(TAU).max(axis=0) / A.TAU_PEAK).round(2)}")
print("\n-> PD alone leaves a steady sag of the lift, e = g / Kp; gravity compensation removes it;")
print("   computed torque also cancels inertia and Coriolis, the remaining error comes from the")
print("   unknown 5 kg box (model mismatch), which the feedback corrects.  When the controller")
print("   also models the box (its nominal mass is known), the error drops further.")

A.save_results("08_control", {k: dict(e_release=v["e_rel"], e_max=v["e_max"], rms=v["rms"],
                                      saturation=v["sat"]) for k, v in res.items()})

# --- Figure --------------------------------------------------------------------
fig, axs = plt.subplots(1, 3, figsize=(17, 4.8))
tt = t[::10]
colors = {"PD": "#c0392b", "PD + gravity": "#2980b9", "computed torque": "#27ae60",
          "CT + box model": "#8e44ad"}
for k, v in res.items():
    axs[0].plot(tt, 1000 * v["e_tcp"], color=colors[k], label=k)
    axs[1].plot(t, 1000 * (v["Q"][:, 1] - q_ref[:, 1]), color=colors[k], label=k)
for s in cyc["segments"]:
    for ax in axs[:2]:
        ax.axvline(s["t0"], color="gray", lw=0.4)
axs[0].axvline(rel["t0"], color="k", ls="--", lw=1)
axs[0].text(rel["t0"] + 0.05, 50, "release", fontsize=8)
axs[0].axhline(5, color="k", ls=":", lw=1)
axs[0].set_yscale("log")
axs[0].set_ylim(1e-2, 1e2)
axs[0].set_xlim(0.05, t[-1])
axs[0].set_xlabel("t [s]")
axs[0].set_ylabel("TCP position error [mm]")
axs[0].set_title("Tracking error of the gripper (log scale)\nR8 limit 5 mm at release")
axs[0].legend(fontsize=8)
axs[1].set_xlabel("t [s]")
axs[1].set_ylabel("lift error q2 - q2_ref [mm]")
axs[1].set_title("Lift axis: PD sags by g/Kp, more with the box")
axs[1].legend(fontsize=8)
x = np.arange(4)
names = list(res)
axs[2].bar(x - 0.2, [1000 * res[n]["e_rel"] for n in names], 0.4, label="at release",
           color=[colors[n] for n in names])
axs[2].bar(x + 0.2, [1000 * res[n]["e_max"] for n in names], 0.4, label="max in cycle",
           color=[colors[n] for n in names], alpha=0.45)
axs[2].axhline(5, color="k", ls=":")
axs[2].set_yscale("log")
axs[2].set_xticks(x, [n.replace(" + ", "\n+ ") for n in names], fontsize=8)
axs[2].set_ylabel("TCP error [mm]")
axs[2].legend(fontsize=8)
axs[2].set_title("Summary (solid: at release, light: max)")
fig.tight_layout()
A.savefig(fig, "08_control.png")
