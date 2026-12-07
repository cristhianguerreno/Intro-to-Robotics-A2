# Chapter 9 – Dynamics and control (extra, basic)

*Book: Corke, RVC3 Ch. 9 (independent joint control, rigid-body equations of motion).
Lessons 7 and 9. Scripts: [`06_dynamics.py`](../06_dynamics.py), [`08_control.py`](../08_control.py).*

## 9.1 Mass properties (Lesson 7)

| Body | Mass | Centre of mass (own frame) |
|---|---|---|
| column + turntable (Link 1) | 30 kg | 1.05 m up the axis |
| carriage (Link 2) | 10 kg | 0.10 m from the axis |
| arm beam (Link 3), 1.5 m | 8 kg | 0.75 m behind the wrist |
| wrist + gripper | 5 kg | 0.20 m below the wrist |
| box | 5 kg (7.5 kg check) | at the TCP |

The total centre of mass is the weighted average $p_C = \frac{1}{M}\sum m_i p_i$.
Parallel-axis theorem: the beam about the column axis has $I = mL^2/12 + md^2$ = 1.50 + 0.50 =
2.0 kg·m² at q3 = 0.5 m, and 1.50 + 3.38 = 4.9 kg·m² at q3 = 1.4 m.

## 9.2 Equations of motion (Euler–Lagrange)

With $L = K - U$, the arm obeys $M(q)\ddot q + C(q,\dot q)\dot q + g(q) = \tau$. For this arm
the equations are short:

$$
\begin{aligned}
\tau_1 &= M_{11}(q_3)\,\ddot q_1 - (I_4 + I_b)\ddot q_4 + 2h(q_3)\,\dot q_1\dot q_3 && \text{(Coriolis)}\\
f_2 &= (m_2 + m_3 + m_4 + m_p)(\ddot q_2 + g) && \text{(the only gravity term)}\\
f_3 &= (m_3 + m_4 + m_p)\,\ddot q_3 - h(q_3)\,\dot q_1^2 && \text{(centrifugal)}\\
\tau_4 &= (I_4 + I_b)(\ddot q_4 - \ddot q_1)
\end{aligned}
\qquad h = m_3\,(q_3 - L_b/2) + (m_4 + m_p)\,q_3
$$

with $M_{11} = I_{column} + I_{carriage} + I_{beam}(q_3) + (m_4 + m_p)q_3^2 + I_4 + I_b$.
Checks: M is symmetric and positive definite, and $g(q) = \partial U/\partial q$ (error 1e-7).

![dynamics](../figures/06_dynamics.png)

**Design consequences:**

* gravity acts only on the lift: $g(q) = (0,\; 274.7\text{ N},\; 0,\; 0)$ with a 5 kg box;
* the base inertia $M_{11}$ grows with $q_3^2$ (5 → 25 kg·m² with a 5 kg box);
* lift force with 7.5 kg: 299 N holding, 391 N accelerating up at 3 m/s²;
* gripper: $N \ge m(g + a_{max})\,SF/(2\mu) = 192$ N per finger (μ = 0.5, SF = 2).

**Actuator ratings** (checked over all 24 cycles with 7.5 kg in script 07):

| Axis | Rating | Peak needed | Ratio |
|---|---|---|---|
| base | 120 N·m | 85 N·m | 0.71 |
| lift | 500 N | 394 N | 0.79 |
| extension | 100 N | 67 N | 0.67 |
| wrist | 2 N·m | 0.94 N·m | 0.47 |

## 9.3 Control (Lesson 9)

The simulated robot uses the equations above, with the real 5 kg box in the gripper and the
actuator limits. Two simple controllers run at 1 kHz. Each joint is tuned like a critically
damped mass–spring–damper: $K_p = m\omega_n^2$, $K_d = 2\zeta m\omega_n$, with ωn = 25 rad/s
and ζ = 1.

| Controller | Law | TCP error at release | R8 (≤ 10 mm) |
|---|---|---|---|
| PD | $\tau = K_pe + K_d\dot e$ | 22 mm | FAIL |
| PD + gravity compensation | $\tau = g(q) + K_pe + K_d\dot e$ | **6.6 mm** | PASS |

![control](../figures/08_control.png)

With PD alone the lift sags by $e = g/K_p$ (16 mm, more with the box), because only the error
can create the force that holds the weight. Gravity compensation gives that force from the
model, so the feedback only has to handle the box weight it does not know. A further step
(not used here) would be computed-torque control, which also cancels inertia and Coriolis terms.
