# Chapter 4 – Mobile robot vehicle: the AGV that brings the boxes
Goal of this chapter: make the AGV bring a box and park it exactly at the arm's pick point.
> Code: [`09_agv_vehicle.py`](../09_agv_vehicle.py) · model in [`agv.py`](../agv.py)
![docking](../figures/09_agv_docking.png)

## 1. Why a mobile robot?
The arm is fixed to the floor, so the boxes must come to it. An AGV (automated guided vehicle) brings them:
- Differential drive (two driven wheels)
- Size: 1.1 × 0.6 m
- Deck height: 0.75 m
The AGV must stop with the box on the pick point. Its final pose error becomes a box pose error for the arm.

## 2. Kinematic model
How the vehicle moves:
ẋ = v · cos(θ)
ẏ = v · sin(θ)
θ̇ = ω
How fast each wheel must turn (r = wheel radius, W = distance between wheels):
ω_R = (v + ω·W/2) / r
ω_L = (v − ω·W/2) / r         with r = 0.10 m, W = 0.50 m

To turn, one wheel goes faster than the other.

Nonholonomic constraint. The AGV cannot move sideways: ẋ · sin(θ) − ẏ · cos(θ) = 0

It has 3 configuration variables (x, y, θ) but only 2 inputs (v, ω). It can reach any pose, but not along any path. This is why parking needs a proper controller.
Limits
| Variable | Limit |
| Speed v | ≤ 1.0 m/s |
| Turn rate ω | ≤ 1.5 rad/s |
| Wheel speed | ≤ 13.8 rad/s |
The function `clamp_cmd` scales `v` and `ω` **together** to respect the wheel limit without changing the curvature of the path.

## 3. Docking controller

We compared two controllers.

a) Moving to a point
v = k_v · d
ω = k_h · (θ* − θ)

It reaches the position, but the final heading depends on where it started. From 5 different start poses the heading error reached
50°, and the AGV body swung into the fenced arm cell.

b) Moving to a pose
It uses polar coordinates:
ρ = distance to the goal
α = angle between the vehicle heading and the goal direction
β = remaining angle to reach the final heading

v = k_ρ · ρ
ω = k_α · α + k_β · β
k_ρ = 0.6,  k_α = 2.0,  k_β = −0.6

It is stable when k_ρ > 0, k_β < 0 and k_α − k_ρ > 0.

### Results
| Controller | Position error | Heading error | Requirement R10 (≤ 5 mm, ≤ 1°) |
| Moving to a point | 3.0 mm | 49.8° | Fails |
| Moving to a pose | 3.0 mm | 0.3° | Passes |

## 4. Link to the arm
After docking, the arm finds the box pose with the frame chain from Chapter 2

B_T_box = (W_T_B)⁻¹ · W_T_AGV

With the pose controller, the box arrives at (0.903, 0, 0.9) m with yaw 0° (180° is the same as 0° for a square box). This is well inside the ±20° that the wrist can correct.
What is still missing is how well the AGV knows its own pose. That is Chapter 6.

## Summary
1. The AGV brings the boxes because the arm cannot move.
2. It is nonholonomic: it cannot move sideways.
3. Moving to a point leaves the heading wrong (up to 50°).
4. Moving to a pose parks within 3 mm and 0.3°.
5. This accuracy is enough for the arm to grasp the box.
