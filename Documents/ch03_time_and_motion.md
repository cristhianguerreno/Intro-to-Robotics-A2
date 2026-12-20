# Chapter 3 – Time and motion: the pick-and-place trajectory

Goal of this chapter: move the box from the AGV to the pallet fast, smooth and without slipping.

> Code: [`07_trajectory.py`](../Codes/07_trajectory.py)

![trajectory](../figures/07_trajectory.png)

![animation](../figures/07_pick_and_place.gif)

## 1. Path vs trajectory

- A path p(s), with s ∈ [0, 1], says where the arm goes
- A time law s(t) says when

Together they give the trajectory q(t) = q(s(t)):

```
q̇ = (dq/ds) · ṡ
q̈ = (d²q/ds²) · ṡ² + (dq/ds) · s̈
```

## 2. Choosing the time law

| Time law | Peak ṡ | Peak s̈ | Acceleration at start |
|---|---|---|---|
| Cubic | 1.5 / T | 6.0 / T² | 6.0 / T² (jump) |
| Trapezoid (LSPB) | 1.5 / T | 4.5 / T² | 4.5 / T² (jump) |
| **Quintic** | 1.875 / T | 5.77 / T² | **0** |

```
s(τ) = 10τ³ − 15τ⁴ + 6τ⁵,     τ = t / T
```

We use the quintic. It starts and stops with zero velocity and zero acceleration, so the box is not jerked when the arm starts to move.

For a joint move Δq = q_end − q_start, the shortest duration that respects the limits is:

```
T_min = max over joints j of  max( 1.875 · |Δq_j| / q̇_j,max ,  √( 5.77 · |Δq_j| / q̈_j,max ) )
```

All joints use the same T, so they start and finish together.

## 3. The cycle

hover over pick → down → grip (0.4 s) → lift → **transfer** → down → release (0.4 s) → up → return

- Vertical segments move only q2 (the cylindrical arm makes vertical lines easy)
- The transfer is a joint-space move at constant height

Joint space vs Cartesian. A straight line from the pick point to slot 0:
- passes only 0.48 m from the column axis, which is inside the q3 ≥ 0.50 m limit
- needs a base speed of 193 °/s (the limit is 120 °/s)

The joint-space transfer draws an arc (up to 45 cm away from the line), stays at the safe height and needs no inverse kinematics during the move. So we use joint space.

## 4. Will the box slip?

The box centre is the TCP. Its acceleration comes from differentiating p(t) twice. The fingers must supply:

```
F = m · (a + g)
```

With the heaviest box (7.5 kg) the peak is 95 N. The friction capacity of the grasp is 2 · μ · N = 192 N (μ = 0.5, N = 192 N per finger, see Ch. 9). The safety factor is **2.03 ≥ 2** (requirement R9 ✓).

## 5. Design iteration: cycle time (R4)

| Version | Transfer height | Mean cycle | Boxes / hour | R4 (≤ 8 s) |
|---|---|---|---|---|
| v1 | Fixed 1.30 m (clears a full 3-layer pallet) | 8.40 s | 428 | Fails |
| v2 | Adaptive: clears only what is already stacked | **7.06 s** | **510** | Passes |

The adaptive height comes from `transfer_height()`. The bottom of the carried box must be 0.10 m above the highest stack on the pallet and above the AGV deck (R7).

## 6. Feasibility

All speeds and accelerations are within the limits by construction (max ratio 1.00 and 0.95, R5). The joint efforts over all 24 cycles (inverse dynamics, Ch. 9) stay below the actuator ratings:

![actuators](../figures/07_actuator_check.png)

## Summary
1. The path says where, the time law says when.
2. The quintic starts and stops with zero velocity and zero acceleration.
3. The transfer is in joint space: the straight line breaks the q3 limit and the speed limit.
4. The box does not slip: safety factor 2.03 with 7.5 kg.
5. The adaptive transfer height cuts the cycle from 8.40 s to 7.06 s (428 → 510 boxes/h).
