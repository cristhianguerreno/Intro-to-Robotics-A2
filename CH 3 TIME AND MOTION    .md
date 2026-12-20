# Chapter 3 – Time and motion: the pick-and-place trajectory
> Code: [`07_trajectory.py`](../07_trajectory.py)
![trajectory](../figures/07_trajectory.png)
![animation](../figures/07_pick_and_place.gif)
Goal of this chapter:** make the arm pick and place a box smoothly, without the box slipping and within the cycle-time requirement.

## 1. Path vs trajectory
- Path `q(s)`, with `s` from 0 to 1: *where* the arm goes.
-Time law `s(t)`: *when* it gets there.
-Trajectory = path + time law: `q(t) = q(s(t))`.

Speed and acceleration follow from the chain rule:
q̇  = (dq/ds) · ṡ
q̈  = (d²q/ds²) · ṡ² + (dq/ds) · s̈

## 2. Choosing the time law
| Time law | Peak speed ṡ | Peak accel. s̈ | Acceleration at start |

| Cubic | 1.5 / T | 6.0 / T² | 6.0 / T² (sudden jump) |
| Trapezoid (LSPB) | 1.5 / T | 4.5 / T² | 4.5 / T² (sudden jump) |
| **Quintic** | 1.875 / T | 5.77 / T² | **0** |

We use the quintic:
s(τ) = 10τ³ − 15τ⁴ + 6τ⁵,   with τ = t / T
It starts and stops with zero speed and zero acceleration, so the box is not jerked when the arm begins to move.

Minimum duration. For each joint `j` that moves `Δq_j`, the shortest time that respects its speed and acceleration limits is:

T_min = max over j of  [ 1.875·|Δq_j| / q̇_max_j ,  sqrt( 5.77·|Δq_j| / q̈_max_j ) ]

All joints use the same `T`, so they start and finish together.


## 3. The pick-and-place cycle
1. Hover over the pick point
2. Move down
3. Close the gripper (0.4 s)
4. Lift
5. Transfer to the place point
6. Move down
7. Open the gripper (0.4 s)
8. Move up
9. Return

Vertical moves only use joint q2 (the arm is cylindrical, so vertical lines are easy).

**Transfer: joint space or straight line?**
| Option | Problem |
| Straight line (Cartesian) | Passes 0.48 m from the column axis (inside the q3 ≥ 0.50 m limit) and needs 193 °/s at the base (limit is 120 °/s) |
| Joint space | Draws an arc (up to 45 cm from the line), stays at a safe height, needs no inverse kinematics during the move |

We use joint space.

## 4. Will the box slip?
The box center is the gripper point (TCP). Differentiating its position twice gives its acceleration. The fingers must provide:
F = m · (a + g)
With the heaviest box (7.5 kg):

- Peak force needed: 95 N
- Friction available: 2 · μ · N = 2 · 0.5 · 192 = 192 N
- Safety factor: 2.03  meets the requirement (≥ 2) 

## 5. Design iteration: cycle time
| Version | Transfer height | Mean cycle | Boxes / hour | Requirement R4 (≤ 8 s) |

| v1 | Fixed 1.30 m (clears a full 3-layer pallet) | 8.40 s | 428 | ❌ Fails |
| v2 | Adaptive: clears only what is already stacked | 7.06 s | 510 | ✅ Passes |

Why v2 is faster: v1 always lifts to the maximum height, even when the pallet is almost empty. 
In v2, `transfer_height()` keeps the bottom of the carried box 0.10 m above the highest stack and above the AGV deck (R7).

## 6. Feasibility
- All speeds and accelerations stay inside their limits by construction (max ratios 1.00 and 0.95, R5).
- Joint efforts over all 24 cycles (inverse dynamics, Ch. 9) stay below the actuator ratings:

![actuators](../figures/07_actuator_check.png)

## Summary
1. Separate the path (where) from the time law (when).
2. Use a quintic time law for smooth starts and stops.
3. Compute the minimum duration that respects speed and acceleration limits.
4. Move in joint space during the transfer to avoid the forbidden zone.
5. Check that the box does not slip (safety factor 2.03).
6. Use an adaptive transfer height to reduce the cycle from 8.40 s to 7.06 s.
