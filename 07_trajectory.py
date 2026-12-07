"""
07_trajectory.py -- Book Ch. 3 (Time and Motion) + Lesson 8 (trajectory generation)

  * 1D time laws: cubic, quintic, trapezoidal (LSPB)              RVC3 3.3.1
  * multi-axis, multi-segment pick-and-place cycle                RVC3 3.3.2-3.3.3
  * joint-space vs Cartesian (straight-line) transfer             RVC3 3.3.5, 7.3
  * spatial velocity / acceleration of the box and the inertial force the gripper
    must hold                                                      RVC3 3.1-3.2
  * feasibility: speed, acceleration and actuator effort (inverse dynamics, Ch. 9)
  * design iteration v1 (fixed transfer height) -> v2 (adaptive height), cycle time
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A

np.set_printoptions(precision=3, suppress=True)
print("07  Trajectories and the pick-and-place cycle")

# --- 1. one-dimensional time laws -------------------------------------------------
T = 2.0
t = np.linspace(0, T, 401)
tau = t / T
cubic = (3 * tau ** 2 - 2 * tau ** 3, (6 * tau - 6 * tau ** 2) / T, (6 - 12 * tau) / T ** 2)
quint = A.quintic(t, T)
# trapezoidal (LSPB) with cruise speed 1.5 / T
V = 1.5 / T
tb = T - 1 / V
lspb = np.where(t < tb, V / (2 * tb) * t ** 2,
                np.where(t <= T - tb, V * t - V * tb / 2,
                         1 - V / (2 * tb) * (T - t) ** 2))
lspb_v = np.where(t < tb, V / tb * t, np.where(t <= T - tb, V, V / tb * (T - t)))
lspb_a = np.where(t < tb, V / tb, np.where(t <= T - tb, 0.0, -V / tb))
print("\nTime laws s(t) from 0 to 1 in T = 2 s:")
for name, (s, sd, sdd) in [("cubic", cubic), ("quintic", quint), ("trapezoid", (lspb, lspb_v, lspb_a))]:
    print(f"  {name:<10} peak s_dot = {np.abs(sd).max() * T:.3f}/T, peak s_ddot = {np.abs(sdd).max() * T ** 2:.2f}/T^2,"
          f" start acceleration = {sdd[0] * T ** 2:.2f}/T^2")
print("  -> the quintic starts and stops with zero acceleration (no jerk step):")
print("     used for every segment.  Peak values give T_min = max(1.875 dq/v_max, sqrt(5.77 dq/a_max)).")

# --- 2. one full cycle (v2), feasibility ------------------------------------------------
cyc = A.plan_cycle(0, pick_yaw=np.deg2rad(15), adaptive=True)
ratio_v = np.abs(cyc["qd"]).max(axis=0) / A.QD_MAX
ratio_a = np.abs(cyc["qdd"]).max(axis=0) / A.QDD_MAX
print(f"\nCycle to slot 0 (v2): total {cyc['T']:.2f} s, transfer TCP height {cyc['transfer_z']:.2f} m")
for s in cyc["segments"]:
    print(f"  {s['name']:<14} t = {s['t0']:5.2f} s  duration {s['T']:.2f} s")
print(f"  peak |q_dot| / limit  = {ratio_v.round(3)}")
print(f"  peak |q_ddot| / limit = {ratio_a.round(3)}")

# --- 3. joint-space vs Cartesian transfer --------------------------------------------
qa, qc = cyc["q"][0], None
seg = [s for s in cyc["segments"] if s["name"] == "transfer"][0]
i0, i1 = int(round(seg["t0"] / 0.01)), int(round((seg["t0"] + seg["T"]) / 0.01))
Qj = cyc["q"][i0:i1 + 1]
Pj = np.array([A.fk(q)[:3, 3] for q in Qj])
p0, p1 = Pj[0], Pj[-1]
s_, sd_, _ = A.quintic(np.linspace(0, seg["T"], len(Qj)), seg["T"])
Pc = p0 + np.outer(s_, p1 - p0)                       # straight line, same time law
Qc = []
qprev = Qj[0]
for k, p in enumerate(Pc):
    yaw = A.tool_yaw(Qj[0]) + s_[k] * A.wrap(A.tool_yaw(Qj[-1]) - A.tool_yaw(Qj[0]))
    qn = A.ik(p, yaw, q_ref=qprev, symmetry=1)
    if qn is None:                                    # outside the limits: keep branch A
        qn = A.ik_all(p, yaw, symmetry=1)[0]
        qn[0] = qprev[0] + A.wrap(qn[0] - qprev[0])
    qprev = qn
    Qc.append(qprev)
Qc = np.array(Qc)
dtj = seg["T"] / (len(Qj) - 1)
qd_c = np.gradient(Qc, dtj, axis=0)
dev = np.max(np.linalg.norm(np.cross(Pj - p0, (p1 - p0) / np.linalg.norm(p1 - p0)), axis=1))
print(f"\nTransfer: joint-space path deviates up to {dev * 100:.1f} cm from the straight line.")
print(f"  Cartesian straight line in the same time: peak base speed "
      f"{np.rad2deg(np.abs(qd_c[:, 0]).max()):.1f} deg/s vs joint space "
      f"{np.rad2deg(np.abs(cyc['qd'][i0:i1, 0]).max()):.1f} deg/s")
r_line = np.hypot(Pc[:, 0], Pc[:, 1]).min()
print(f"  the straight line passes at r = {r_line:.2f} m from the column axis"
      f" ({'INSIDE' if r_line < A.Q_MIN[2] else 'outside'} the q3_min = {A.Q_MIN[2]} m limit)")
print("  -> joint space is used: no IK inside the move, all joints finish together, and")
print("     the TCP stays at the transfer height, so the arc is collision free.")

# --- 4. box acceleration and grip force (RVC3 3.2) ----------------------------------
dt = 0.01
P = np.array([A.fk(q)[:3, 3] for q in cyc["q"]])
acc = np.gradient(np.gradient(P, dt, axis=0), dt, axis=0)     # TCP = box COM
need = []
for a, c in zip(acc, cyc["carry"]):
    f = A.PAYLOAD_MAX * (a + np.array([0, 0, A.G]))           # force the fingers must apply
    need.append(np.linalg.norm(f) if c else 0.0)
need = np.array(need)
grip_cap = 2 * 0.5 * A.load_results("06_dynamics")["grip_force"]  # 2 fingers x mu x N
print(f"\nBox (7.5 kg) inertial + weight force on the fingers: peak {need.max():.0f} N,"
      f" friction capacity 2 mu N = {grip_cap:.0f} N -> safety factor {grip_cap / need.max():.2f}")

# --- 5. all 24 slots: v1 vs v2 cycle time and actuator efforts ----------------------
res = {}
for ver, adaptive in [("v1", False), ("v2", True)]:
    Ts, peaks, rms = [], [], []
    for i in range(len(A.pallet_slots())):
        c = A.plan_cycle(i, pick_yaw=A.PICK_YAW_RANGE * np.sin(i), adaptive=adaptive)
        tau = np.array([A.inverse_dynamics_fast(q, qd, qdd, A.PAYLOAD_MAX if cr else 0.0)
                        for q, qd, qdd, cr in zip(c["q"], c["qd"], c["qdd"], c["carry"])])
        Ts.append(c["T"])
        peaks.append(np.abs(tau).max(axis=0))
        rms.append(np.sqrt(np.mean(tau ** 2, axis=0)))
    res[ver] = dict(T=np.array(Ts), peak=np.max(peaks, axis=0), rms=np.max(rms, axis=0))
    print(f"\n{ver} ({'adaptive' if adaptive else 'fixed'} transfer height): mean cycle "
          f"{np.mean(Ts):.2f} s (min {np.min(Ts):.2f}, max {np.max(Ts):.2f}) -> "
          f"{3600 / np.mean(Ts):.0f} boxes/hour")
    print(f"  peak effort with 7.5 kg: base {res[ver]['peak'][0]:.1f} N*m, lift {res[ver]['peak'][1]:.0f} N,"
          f" extension {res[ver]['peak'][2]:.0f} N, wrist {res[ver]['peak'][3]:.2f} N*m")
    print(f"  ratio to actuator rating TAU_PEAK = {(res[ver]['peak'] / A.TAU_PEAK).round(2)}")

A.save_results("07_trajectory", dict(
    cycle_v1_mean=res["v1"]["T"].mean(), cycle_v2_mean=res["v2"]["T"].mean(),
    cycle_v1=res["v1"]["T"], cycle_v2=res["v2"]["T"],
    peak_effort_v2=res["v2"]["peak"], rms_effort_v2=res["v2"]["rms"],
    effort_ratio_v2=res["v2"]["peak"] / A.TAU_PEAK,
    effort_ratio_v1=res["v1"]["peak"] / A.TAU_PEAK,
    speed_ratio=ratio_v, acc_ratio=ratio_a, grip_safety=grip_cap / need.max(),
    joint_path_deviation=dev, line_min_radius=r_line))

# --- Figures ----------------------------------------------------------------------
fig, axs = plt.subplots(2, 3, figsize=(17, 9))
for name, (s, sd, sdd), c in [("cubic", cubic, "#1f77b4"), ("quintic", quint, "#d62728"),
                              ("trapezoid (LSPB)", (lspb, lspb_v, lspb_a), "#2ca02c")]:
    axs[0, 0].plot(t, s, color=c, label=name)
    axs[0, 1].plot(t, sd, color=c)
    axs[0, 2].plot(t, sdd, color=c)
axs[0, 0].set_title("Time law s(t)")
axs[0, 1].set_title(r"$\dot s(t)$  [1/s]")
axs[0, 2].set_title(r"$\ddot s(t)$  [1/s²]: quintic starts at 0 (no jump)")
axs[0, 0].legend()
for a in axs[0]:
    a.set_xlabel("t [s]")
    a.grid(alpha=0.3)

ax = axs[1, 0]
tt = cyc["t"]
labels = ["q1 base", "q2 lift", "q3 extension", "q4 wrist"]
for j in range(4):
    ax.plot(tt, cyc["qd"][:, j] / A.QD_MAX[j], label=labels[j])
for s in cyc["segments"]:
    ax.axvline(s["t0"], color="gray", lw=0.5)
    ax.text(s["t0"] + 0.03, 1.08, s["name"], rotation=90, fontsize=7, va="bottom")
ax.axhline(1, color="r", ls=":")
ax.axhline(-1, color="r", ls=":")
ax.set_ylim(-1.2, 1.9)
ax.set_xlabel("t [s]")
ax.set_ylabel(r"$\dot q_j / \dot q_{j,max}$")
ax.legend(fontsize=7, loc="lower right")
ax.set_title(f"One cycle (slot 0, v2): {cyc['T']:.1f} s, speeds within limits")

ax = axs[1, 1]
ax.plot(Pj[:, 0], Pj[:, 1], "-", lw=2, label="joint-space transfer (arc)")
ax.plot(Pc[:, 0], Pc[:, 1], "--", lw=2, label="Cartesian straight line")
sl = A.pallet_slots()
ax.scatter(sl[:8, 0], sl[:8, 1], marker="s", s=80, c="#c8a165", label="pallet slots")
ax.scatter(*A.PICK_CENTER[:2], marker="s", s=80, c="#7f8c8d", label="pick")
th = np.linspace(-0.3, 2.2, 100)
ax.plot(0.5 * np.cos(th), 0.5 * np.sin(th), "k:", lw=1, label="r = q3_min (column zone)")
ax.plot(0, 0, "ko")
ax.set_aspect("equal")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.legend(fontsize=8, loc="lower left")
ax.set_title("Transfer path, top view")

ax = axs[1, 2]
x = np.arange(len(res["v1"]["T"]))
ax.bar(x - 0.2, res["v1"]["T"], 0.4, label=f"v1 fixed height (mean {res['v1']['T'].mean():.1f} s)",
       color="#95a5a6")
ax.bar(x + 0.2, res["v2"]["T"], 0.4, label=f"v2 adaptive height (mean {res['v2']['T'].mean():.1f} s)",
       color="#27ae60")
ax.axhline(8.0, color="r", ls=":")
ax.text(0, 8.1, "R4: mean cycle <= 8 s", color="r", fontsize=8)
ax.set_xlabel("pallet slot (layer 1: 0-7, layer 2: 8-15, layer 3: 16-23)")
ax.set_ylabel("cycle time [s]")
ax.set_ylim(0, 11.5)
ax.legend(fontsize=8, loc="upper right")
ax.set_title("Design iteration: cycle time per slot")
fig.tight_layout()
A.savefig(fig, "07_trajectory.png")

fig, ax = plt.subplots(figsize=(7, 4))
names = ["base [N·m]", "lift [N]", "extension [N]", "wrist [N·m]"]
ax.bar(np.arange(4) - 0.2, res["v2"]["peak"] / A.TAU_PEAK, 0.4, label="peak / rating")
ax.bar(np.arange(4) + 0.2, res["v2"]["rms"] / A.TAU_PEAK, 0.4, label="RMS / rating")
for j in range(4):
    ax.text(j - 0.2, res["v2"]["peak"][j] / A.TAU_PEAK[j] + 0.02, f"{res['v2']['peak'][j]:.0f}",
            ha="center", fontsize=8)
ax.axhline(1, color="r", ls=":")
ax.set_xticks(range(4), [f"{n}\nrating {r:g}" for n, r in zip(names, A.TAU_PEAK)])
ax.set_ylabel("ratio")
ax.set_title("Actuator check over all 24 cycles (v2, 7.5 kg box)")
ax.legend(fontsize=8)
fig.tight_layout()
A.savefig(fig, "07_actuator_check.png")

# --- animation (GIF) of one cycle -------------------------------------------------
try:
    from matplotlib.animation import FuncAnimation, PillowWriter
    c = A.plan_cycle(9, pick_yaw=np.deg2rad(15), adaptive=True)
    idx = np.arange(0, len(c["q"]), 8)
    stacked = A.pallet_slots()[:9]
    fig = plt.figure(figsize=(6, 5))
    ax = fig.add_subplot(projection="3d")

    def frame(k):
        ax.cla()
        i = idx[k]
        A.draw_cell(ax, stacked=stacked)
        tnow = c["t"][i]
        rel = [s for s in c["segments"] if s["name"] == "release"][0]
        if tnow < c["segments"][2]["t0"]:            # box still on the deck
            A.draw_box(ax, A.PICK_CENTER, np.deg2rad(15), alpha=0.6)
        if tnow >= rel["t0"] + rel["T"]:             # box placed
            A.draw_box(ax, c["slot"], 0.0, alpha=0.6)
        A.draw_arm(ax, c["q"][i], box=bool(c["carry"][i]) and tnow < rel["t0"] + rel["T"],
                   lw=3)
        A.set_axes_equal(ax, ((-0.9, 1.6), (-0.6, 1.6), (0, 2.2)))
        ax.view_init(28, -55)
        ax.set_title(f"pick-and-place cycle, t = {tnow:4.1f} s", fontsize=10)
    anim = FuncAnimation(fig, frame, frames=len(idx))
    import os
    anim.save(os.path.join(A.FIG_DIR, "07_pick_and_place.gif"), writer=PillowWriter(fps=12),
              dpi=70)
    print("  figure  -> figures/07_pick_and_place.gif")
except Exception as e:  # animation is optional
    print("  (animation skipped:", e, ")")
