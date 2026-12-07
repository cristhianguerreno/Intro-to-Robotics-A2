# Chapter 4 – Mobile robot vehicle: the AGV that brings the boxes

*Book: Corke, RVC3 Ch. 4 (wheeled mobile robots, differentially-steered vehicle, moving to a
point / pose, nonholonomic systems). Script: [`09_agv_vehicle.py`](../09_agv_vehicle.py), model in
[`agv.py`](../agv.py).*

![docking](../figures/09_agv_docking.png)

## 4.1 Why a mobile robot in an arm project?

The arm is fixed to the floor, so the boxes must come to it. We feed it with an AGV
(differential drive, 1.1 × 0.6 m, deck height 0.75 m). The AGV must stop with the box exactly
on the arm's pick point; its final pose error becomes a box pose error for the arm.

## 4.2 Kinematic model (RVC3 4.1.2)

$$
\dot x = v\cos\theta,\qquad \dot y = v\sin\theta,\qquad \dot\theta = \omega
$$

$$
\omega_R = \frac{v + \omega W/2}{r},\qquad \omega_L = \frac{v - \omega W/2}{r}
\qquad (r = 0.10\text{ m},\; W = 0.50\text{ m})
$$

**Nonholonomic constraint (RVC3 4.3.1):** $\dot x \sin\theta - \dot y\cos\theta = 0$, the AGV cannot
move sideways. It has 3 configuration variables but only 2 inputs. It can reach any pose, but not
along any path, so parking needs a real controller.

Limits: v ≤ 1.0 m/s, ω ≤ 1.5 rad/s, wheel speed ≤ 13.8 rad/s. The function `clamp_cmd` scales
(v, ω) together so that the wheel limit holds without changing the path curvature.

## 4.3 Docking controller

**Moving to a point** (RVC3 4.1.1.1): $v = k_v d$, $\omega = k_h(\theta^* - \theta)$ reaches the
position but the final heading depends on where it started. From 5 start poses the heading error
was up to **50°**, and the AGV body swung into the fenced arm cell.

**Moving to a pose** (RVC3 4.1.1.4), polar coordinates

$$
\rho = \|p^* - p\|,\quad \alpha = \operatorname{atan2}(\Delta y, \Delta x) - \theta,\quad
\beta = -\theta - \alpha + \theta^*
$$

$$
v = k_\rho \rho,\qquad \omega = k_\alpha \alpha + k_\beta \beta,
\qquad k_\rho = 0.6,\; k_\alpha = 2.0,\; k_\beta = -0.6
$$

(stable for $k_\rho > 0$, $k_\beta < 0$, $k_\alpha - k_\rho > 0$).

| Controller | Max position error | Max heading error | R10 (≤ 5 mm, ≤ 1°) |
|---|---|---|---|
| moving to a point | 3.0 mm | 49.8° | FAIL |
| **moving to a pose** | **3.0 mm** | **0.3°** | **PASS** |

## 4.4 Link to the arm

After docking, the arm computes the box pose with the frame chain of Ch. 2:
$^B T_{box} = ({}^W T_B)^{-1}\,{}^W T_{AGV}$. With the pose controller the box arrives at
(0.903, 0, 0.9) m with yaw 0° (180° ≡ 0° for a square box), well inside the ±20° the wrist can
correct. The remaining question, *how well does the AGV know its own pose*, is Chapter 6.
