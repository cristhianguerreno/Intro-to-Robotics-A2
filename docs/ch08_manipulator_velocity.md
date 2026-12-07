# Chapter 8 – Manipulator velocity (extra, basic): Jacobian, singularity, forces

*Book: Corke, RVC3 Ch. 8 (manipulator Jacobian, singularities, manipulability, forces). Lesson 6. Script: [`05_jacobian.py`](../05_jacobian.py).*

![jacobian](../figures/05_jacobian.png)

## 8.1 Geometric Jacobian

With modified DH, joint i moves about $z_i$: revolute column $(z_i \times (p - o_i);\, z_i)$,
prismatic column $(z_i;\, 0)$.

$$
J(q) = \begin{bmatrix}
-r\sin q_1 & 0 & \cos q_1 & 0\\
\;\;r\cos q_1 & 0 & \sin q_1 & 0\\
0 & 1 & 0 & 0\\
0&0&0&0\\ 0&0&0&0\\
1 & 0 & 0 & -1
\end{bmatrix}, \qquad r = q_3
$$

Each column is the TCP motion of one joint at unit speed: base → tangent circle of speed r;
lift → straight up; extension → straight out; wrist → no TCP velocity (its axis passes through
the TCP), only yaw rate. Checked against finite differences of the FK (2e-9).

## 8.2 Singularity

$$
\det J_{task} = -r \quad\Rightarrow\quad \text{singular only at } r = 0
$$

r = 0 (TCP on the column axis) is outside the limits (q3 ≥ 0.50 m), so **the arm can never reach
its singularity**.

## 8.3 Manipulability (SVD)

For the position Jacobian (q1, q2, q3): $\sigma = \{1, 1, r\}$, $w = \sqrt{\det JJ^T} = r$,
$\kappa = \max(1,r)/\min(1,r)$. The velocity ellipse is a circle at **r = 1 m**. The task radii
are 0.86 … 1.23 m, so κ ∈ [1.04, 1.23] (R6: κ ≤ 2 ✓). The pallet was placed around r ≈ 1 m for
this reason. *Units caution (RVC3 8.6.3):* σ = 1 is m/s per m/s, σ = r is m/s per rad/s.

## 8.4 Forces (RVC3 8.4, duality)

$$
\tau = J^T F \qquad(\text{dual of } v = J\dot q)
$$

* holding the 5 kg box: τ = (0, **49.05 N**, 0, 0), only the lift carries the weight;
* a 20 N sideways push on the box: base torque = r · 20 N = 24.7 N·m.
