# Chapter 3 – Time and motion: the pick-and-place trajectory

*Book: Corke, RVC3 Ch. 3 (time-varying pose, accelerating bodies, smooth trajectories,
multi-axis and multi-segment trajectories, Cartesian motion). Lesson 8. Script:
[`07_trajectory.py`](../07_trajectory.py).*

![trajectory](../figures/07_trajectory.png)

![animation](../figures/07_pick_and_place.gif)

## 3.1 Path vs trajectory (Lesson 8)

A **path** $q(s)$, $s \in [0,1]$, says *where* the arm goes; a **time law** $s(t)$ says *when*.
Together they give the trajectory $q(t) = q(s(t))$ with

$$
\dot q = \frac{dq}{ds}\dot s, \qquad \ddot q = \frac{d^2q}{ds^2}\dot s^2 + \frac{dq}{ds}\ddot s .
$$

## 3.2 Choosing the time law (RVC3 3.3.1)

| Time law | peak $\dot s$ | peak $\ddot s$ | acceleration at start |
|---|---|---|---|
| cubic | 1.5/T | 6.0/T² | 6.0/T² (jump) |
| trapezoid (LSPB) | 1.5/T | 4.5/T² | 4.5/T² (jump) |
| **quintic** | 1.875/T | 5.77/T² | **0** |

$$
s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5,\quad \tau = t/T
$$

We use the **quintic**: it starts and stops with zero velocity *and* zero acceleration, so the
box is not jerked when the arm starts moving. For a joint move $\Delta q_j$, the shortest
duration that respects the limits is

$$
T_{min} = \max_j \left( \frac{1.875\,|\Delta q_j|}{\dot q_{j,max}},\;
\sqrt{\frac{5.77\,|\Delta q_j|}{\ddot q_{j,max}}} \right)
$$

and all joints use the same T, so they start and finish together (multi-axis, RVC3 3.3.2).

## 3.3 The cycle (multi-segment, RVC3 3.3.3)

hover over pick → down → grip (0.4 s) → lift → **transfer** → down → release (0.4 s) → up → return.

Vertical segments move only q2 (the cylindrical arm makes vertical lines trivial). The transfer
is a joint-space move at constant height.

**Joint space vs Cartesian (RVC3 3.3.5, 7.3).** A straight line from the pick point to slot 0
passes only 0.48 m from the column axis, which is *inside* the q3 ≥ 0.50 m limit, and it needs a
base speed of 193 °/s (limit 120 °/s). The joint-space transfer draws an arc (up to 45 cm from the
line), stays at the safe height, and needs no IK during the move. So we use joint space.

## 3.4 Accelerating bodies: will the box slip? (RVC3 3.2)

The box centre is the TCP. Its acceleration is obtained by differentiating $p(t) = f(q(t))$
twice. The fingers must supply $F = m(a + g)$. With the heaviest box (7.5 kg) the peak is 95 N,
and the friction capacity of the grasp is $2\mu N = 192$ N (μ = 0.5, N = 192 N per finger,
see Ch. 9), so the safety factor is **2.03 ≥ 2** (requirement R9 ✓).

## 3.5 Design iteration: cycle time (R4)

| Version | Transfer height | Mean cycle | Boxes / hour | R4 (≤ 8 s) |
|---|---|---|---|---|
| v1 | fixed 1.30 m (clears a full 3-layer pallet) | 8.40 s | 428 | FAIL |
| v2 | adaptive: clears only what is already stacked | **7.06 s** | **510** | PASS |

The adaptive height is computed by `transfer_height()`: the carried box bottom must be 0.10 m
above the highest stack on the pallet and above the AGV deck (R7).

## 3.6 Feasibility

All speeds and accelerations are within limits by construction (max ratio 1.00 and 0.95, R5).
The joint efforts along all 24 cycles (inverse dynamics, Ch. 9) are below the actuator ratings:

![actuators](../figures/07_actuator_check.png)
