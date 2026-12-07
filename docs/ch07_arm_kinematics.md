# Chapter 7 – Robot arm kinematics (extra): FK, IK and workspace

*Book: Corke, RVC3 Ch. 7 (forward kinematics, DH and modified DH, products of exponentials,
inverse kinematics, trajectories). Lessons 4 and 5. Slides: Craig Ch. 3–4. Scripts:
[`02_forward_kinematics.py`](../02_forward_kinematics.py),
[`03_inverse_kinematics.py`](../03_inverse_kinematics.py), [`04_workspace.py`](../04_workspace.py).*

## 7.1 Forward kinematics (Lesson 4)

![fk](../figures/02_fk_frames.png)

**Modified DH table** (Craig convention, $^{i-1}T_i = R_x(\alpha_{i-1})\,T_x(a_{i-1})\,R_z(\theta_i)\,T_z(d_i)$):

| i | type | $\alpha_{i-1}$ | $a_{i-1}$ | $\theta_i$ | $d_i$ |
|---|---|---|---|---|---|
| 1 | R | 0 | 0 | **q1** | 0 |
| 2 | P | 0 | 0 | 90° | **q2** |
| 3 | P | 90° | 0 | 0 | **q3** |
| 4 | R | 90° | 0 | **q4** | 0 |

Tool: $^4T_{TCP} = T_z(0.40\text{ m})$, z4 points down. Closed form:

$$
p = \begin{bmatrix} q_3\cos q_1 \\ q_3 \sin q_1 \\ q_2 - L_{tool}\end{bmatrix},\qquad
R = R_z(\psi)\,R_x(\pi),\quad \psi = q_1 + \tfrac{\pi}{2} - q_4
$$

**Four model languages, one robot.** Direct geometry, ETS
($R_z(q_1)T_z(q_2)T_x(q_3)R_z(\tfrac{\pi}{2})R_x(\pi)R_z(q_4)T_z(L)$), modified DH and POE
($T = e^{[S_1]q_1}\cdots e^{[S_4]q_4}M$) agree within **2e-15** on 2000 random configurations,
and every rotation block passes $R^TR = I$, $\det R = 1$.

**Configuration checks:** q1 turns p around z, q2 changes only z, q3 changes only the radius, q4
changes only the yaw. The joints are decoupled, which is the main kinematic advantage of the
cylindrical layout. **Tool change** (gripper ↔ suction cup) changes only $^F T_E$, not the DH model.

## 7.2 Inverse kinematics (Lesson 5)

![ik](../figures/03_ik.png)

Closed form for $x_d = (x, y, z, \psi)$:

$$
r = \sqrt{x^2 + y^2},\quad
\begin{cases} q_1 = \operatorname{atan2}(y,x),\; q_3 = r & \text{(branch A)}\\
q_1 = \operatorname{atan2}(y,x)+\pi,\; q_3 = -r & \text{(branch B)}\end{cases},\quad
q_2 = z + L_{tool},\quad q_4 = q_1 + \tfrac{\pi}{2} - (\psi + k\tfrac{\pi}{2})
$$

* **Set-valued:** 2 arm branches × 4 grasps = 8 candidates. Branch B needs q3 < 0 and is
  rejected by the joint limits; among the feasible ones the robot takes the one closest to the
  current q (branch continuity).
* **Backcheck:** FK(IK(x)) = x within 9e-16 on 10 000 random targets and 4e-16 on all 33 task
  targets (R2 ✓).
* **Numerical IK (DLS):** $\Delta q = J^T(JJ^T + \lambda^2 I)^{-1}e$ converges in 6–9
  iterations, but from a seed behind the robot it converges to branch B (q3 < 0, not feasible).
  A residual check is not enough; the solution must also pass the feasibility filter.
* **Unreachable target** (r = 1.61 m): the feasible set is empty; the nearest attainable point
  (bounded optimization) has residual 0.2125 m = r − q3,max, as expected.

## 7.3 Workspace (Lessons 1 and 5)

![workspace](../figures/04_workspace.png)

$W = p(Q)$ is a hollow cylinder sector: φ ∈ [−150°, 150°], r ∈ [0.50, 1.40] m, z ∈ [0.20, 1.50] m,
$V = \tfrac12\Delta\varphi\,(r_{max}^2 - r_{min}^2)\,\Delta z = 5.82$ m³ (Monte-Carlo: 5.84 m³).
Restricting $Q_r \subset Q$ (e.g. q1 ∈ [−30°, 60°]) gives $p(Q_r) \subseteq p(Q)$.
Uniform samples of Q are **not** uniform in W (density ∝ 1/r).

**Stroke design (R1):**

| Joint | Required by the task | Chosen | Margin |
|---|---|---|---|
| q1 base | 0° … 118° | −150° … 150° | room for other pallet/dock positions |
| q2 lift | 0.70 … 1.70 m | 0.60 … 1.90 m | 0.10 / 0.20 m |
| q3 extension | 0.86 … 1.23 m | 0.50 … 1.40 m | 0.36 / 0.17 m (q3,min keeps the gripper off the column) |

All 50 task points (24 slots, the pick point and their transfer points) are reachable:
coverage **100 %** (R1 ✓).
