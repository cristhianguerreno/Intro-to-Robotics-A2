# Chapter 9 – Dynamics and control (extra)

*Book: Corke, RVC3 Ch. 9 (independent joint control, rigid-body equations of motion, forward
dynamics, computed-torque control). Lessons 7 and 9. Slides: Craig Ch. 10. Scripts:
[`06_dynamics.py`](../06_dynamics.py), [`08_control.py`](../08_control.py).*

## 9.1 Mass properties (Lesson 7)

| Body | Mass | Centre of mass (own frame) |
|---|---|---|
| column + turntable (Link 1) | 30 kg | 1.05 m up the axis |
| carriage (Link 2) | 10 kg | 0.10 m from the axis |
| arm beam (Link 3), 1.5 m | 8 kg | 0.75 m behind the wrist |
| wrist + gripper | 5 kg | 0.20 m below the wrist |
| box | 5 kg (7.5 kg check) | at the TCP |

Parallel-axis example: the beam about the column axis has
$I = mL^2/12 + md^2$ = 1.50 + 0.50 = 2.0 kg·m² at q3 = 0.5 m, and 1.50 + 3.38 = 4.9 kg·m² at q3 = 1.4 m.

## 9.2 Equations of motion

$$
M(q)\ddot q + C(q,\dot q)\dot q + g(q) + B\dot q = \tau
$$

The generic code builds $M = \sum m_i J_{v,i}^TJ_{v,i} + J_{\omega,i}^T I_i J_{\omega,i}$,
$C$ from the Christoffel symbols and $g = \partial U/\partial q$. The hand-derived Euler–Lagrange
model of this arm is short:

$$
\begin{aligned}
\tau_1 &= M_{11}(q_3)\,\ddot q_1 - (I_4 + I_b)\ddot q_4 + 2h(q_3)\,\dot q_1\dot q_3 && \text{(Coriolis)}\\
f_2 &= (m_2 + m_3 + m_4 + m_p)(\ddot q_2 + g) && \text{(the only gravity term)}\\
f_3 &= (m_3 + m_4 + m_p)\,\ddot q_3 - h(q_3)\,\dot q_1^2 && \text{(centrifugal)}\\
\tau_4 &= (I_4 + I_b)(\ddot q_4 - \ddot q_1)
\end{aligned}
\qquad h = m_3\,(q_3 - L_b/2) + (m_4 + m_p)\,q_3
$$

Both models agree (M: 7e-15, C q̇: 1e-8, g: 1e-14); M is symmetric and positive definite.
Forward dynamics (RK4, no torque, no friction) conserves energy to 6e-13. Without a brake the
spinning arm slides out by centrifugal force (q3: 0.90 → 2.41 m in 3 s), so the extension axis
needs a holding force.

![dynamics](../figures/06_dynamics.png)

**Design consequences:**

* gravity acts only on the lift: $g(q) = (0,\; 274.7\text{ N},\; 0,\; 0)$ with a 5 kg box, constant;
* the base inertia $M_{11}$ grows with $q_3^2$ (5 → 25 kg·m² with a 5 kg box, 3.7 → 15 kg·m² empty);
* gripper: $N \ge m(g + a_{max})\,SF/(2\mu) = 192$ N per finger for 7.5 kg (μ = 0.5, SF = 2);
* floor anchors: worst static overturning moment 233 N·m (≈ 465 N per bolt), easy.

**Actuator ratings** (checked over all 24 cycles with 7.5 kg, script 07):

| Axis | Rating | Peak needed | Ratio |
|---|---|---|---|
| base | 120 N·m | 85 N·m | 0.71 |
| lift | 500 N | 394 N | 0.79 |
| extension | 100 N | 67 N | 0.67 |
| wrist | 2 N·m | 0.94 N·m | 0.47 |

## 9.3 Control (Lesson 9, RVC3 9.1 and 9.4)

Plant: the full nonlinear model with the real 5 kg box, actuator saturation, quantised encoders
and filtered velocity. Controllers run at 1 kHz. Gains: critically damped, ωn = 25 rad/s,
$K_p = m\omega_n^2$, $K_d = 2\zeta m\omega_n$.

| Controller | Law | TCP error at release | Max error | R8 (≤ 5 mm) |
|---|---|---|---|---|
| PD | $K_pe + K_d\dot e$ | 22 mm | 23 mm | FAIL |
| PD + gravity compensation | $g(q) + K_pe + K_d\dot e$ | 6.2 mm | 7.6 mm | FAIL |
| computed torque (box unknown) | $M(\ddot q_d + K_d\dot e + K_pe) + C\dot q + g$ | **3.6 mm** | 5.0 mm | PASS |
| computed torque + box model | same, model includes 5 kg box | **0.4 mm** | 2.2 mm | PASS |

![control](../figures/08_control.png)

PD alone leaves a constant sag of the lift ($e = g/K_p$). Gravity compensation removes it, and
computed torque also cancels inertia and Coriolis coupling. The remaining error comes from the
box mass that the model does not know. When the box is modelled (it is known from the order
data), the error drops to 0.4 mm. No actuator saturates.
