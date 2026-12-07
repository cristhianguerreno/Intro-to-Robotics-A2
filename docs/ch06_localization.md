# Chapter 6 – Localization: knowing where the box is

*Book: Corke, RVC3 Ch. 6 (dead reckoning with odometry, EKF localization with a landmark map).
Script: [`11_agv_localization.py`](../11_agv_localization.py).*

![localization](../figures/11_agv_localization.png)

## 6.1 Why it matters for the arm

The docking controller drives the AGV's **estimated** pose to the dock. So the real box
position at the pick point is off by exactly the localization error. The gripper opens 0.36 m
for a 0.30 m box, so it can capture **±30 mm**. Requirement R12: 3σ position ≤ 30 mm and 3σ
heading ≤ 3°.

## 6.2 Dead reckoning (RVC3 6.1)

Wheel odometry gives an increment $(\delta_d, \delta_\theta)$ every step with noise covariance
$V$ that grows with the distance travelled. The pose estimate and its covariance are propagated with

$$
\hat x_{k+1} = \hat x_k + \begin{bmatrix}\delta_d\cos\hat\theta_k \\ \delta_d \sin\hat\theta_k \\ \delta_\theta\end{bmatrix},
\qquad
P_{k+1} = F_x P_k F_x^T + F_v V F_v^T .
$$

On the 31.6 s mission from shelf B, the uncertainty only grows: at the dock 3σ = **328 mm**
(actual error 158 mm). Odometry alone **fails** R12.

## 6.3 EKF with a landmark map (RVC3 6.2)

Eight reflectors on pillars have known positions. A range–bearing sensor (σ_r = 2 cm,
σ_b = 0.5°, range 6 m, 5 Hz) measures every visible landmark:

$$
z = \begin{bmatrix} \sqrt{\Delta x^2 + \Delta y^2} \\ \operatorname{atan2}(\Delta y, \Delta x) - \theta \end{bmatrix},
\qquad
K = P H^T (H P H^T + W)^{-1},\quad \hat x \leftarrow \hat x + K\nu,\quad P \leftarrow (I - KH)P .
$$

| Method | Error at the dock | 3σ x / y / heading | R12 |
|---|---|---|---|
| dead reckoning | 158 mm, 1.5° | 80 / 328 mm, 2.5° | FAIL |
| **EKF + landmarks** | **2.4 mm, 0.01°** | **4.1 / 5.3 mm, 0.17°** | **PASS** |

**Consistency check.** In 40 Monte-Carlo runs (different noise), the RMS dock error was 2.3 mm
and 100 % of the final errors were inside the filter's own 3σ ellipsoid. The covariance is
honest (not over-confident).

## 6.4 The arm uses the estimate

$$
^B\hat T_{box} = ({}^W T_B)^{-1}\;{}^W\hat T_{AGV}, \qquad q = \mathrm{IK}({}^B\hat p_{box}, \hat\psi_{box})
$$

The TCP ends 2.4 mm from the true box centre, far inside the ±30 mm capture range. This closes
the loop between the mobile part (Ch. 4–6) and the arm (Ch. 2, 7).

*Simplification:* the mission is simulated with the true pose in the controller, and the
estimation is evaluated on that trajectory. This is valid because the controller drives the
estimate to the goal, so the final real error equals the final estimation error.
