# Chapters 4, 5 and 6 – The AGV that brings the boxes (basic level)

*Book: Corke, RVC3 Ch. 4 (mobile robot vehicles), Ch. 5 (navigation), Ch. 6 (localization).
Script: [`09_agv.py`](../09_agv.py), model in [`agv.py`](../agv.py).*

![agv](../figures/09_agv.png)

The arm is fixed to the floor, so the boxes must come to it. A small AGV (a cart with two
driven wheels) carries one box from the shelves and stops next to the arm, with the box on the
arm's pick point. The AGV is a separate robot: the arm is **not** mounted on it.

## Chapter 4 – Vehicle model

The AGV is a **differential-drive** vehicle (RVC3 4.1.2), with pose $(x, y, \theta)$:

$$
\dot x = v\cos\theta,\qquad \dot y = v\sin\theta,\qquad \dot\theta = \omega
$$

$$
\omega_R = \frac{v + \omega W/2}{r},\qquad \omega_L = \frac{v - \omega W/2}{r}
\qquad (r = 0.10\text{ m},\; W = 0.50\text{ m})
$$

* Example: v = 0.5 m/s, ω = 0.4 rad/s → wheels 6.0 and 4.0 rad/s.
* The AGV cannot move sideways: $\dot x\sin\theta - \dot y\cos\theta = 0$ (nonholonomic).
  To turn on the spot, both wheels spin in opposite directions.

**Controller: moving to a point** (RVC3 4.1.1.1). The speed is proportional to the distance and
the turn rate to the heading error:
$v = k_v\, d$, $\omega = k_h(\theta^* - \theta)$. The AGV drives from waypoint to waypoint. At
the last waypoint on the dock lane it stops, turns on the spot to face the arm, and drives
straight 1.5 m into the dock. Final error: **10 mm and 0.4°**.

## Chapter 5 – A simple path

* The warehouse is an **occupancy grid** (14 × 10 m, cells of 0.10 m): walls, two shelf rows,
  a wall stub and the fenced arm cell.
* Every obstacle is grown by the AGV radius (0.63 m), so the AGV can be planned as a point.
* **Distance transform** (RVC3 5.4.1): starting at the goal, every free cell gets its distance to
  the goal. From the start, the path always steps to the neighbour with the smallest distance.
* The 90-cell path (10.8 m) is reduced to 6 waypoints by joining points that can be connected
  by a straight free line.

The AGV drives the route in 30.5 s and never touches an obstacle (R10 ✓).

## Chapter 6 – Odometry: how well does the AGV know where it is?

The AGV estimates its pose by **dead reckoning** (RVC3 6.1): it adds up the small motions
measured by its wheel encoders. Each measurement has a small error (2 % of the distance), and
these errors add up, so the uncertainty grows with the distance driven.

| 30 runs with odometry noise | Mean error at the dock | Max error | Inside gripper range (±30 mm) |
|---|---|---|---|
| odometry only (11.8 m) | 26 mm | 72 mm | 67 % ✗ |
| odometry + marker at the dock | 8 mm | 20 mm | **100 %** ✓ |

The gripper opens 0.36 m for a 0.30 m box, so it can catch the box only within ±30 mm.
Odometry alone is not good enough. The simple fix: a **marker (landmark)** at the dock lane
corrects the AGV position (±5 mm) before the last 1.5 m, and then the error stays small
(R11 ✓). This is the basic idea of localization with landmarks in Ch. 6.

Finally the arm finds the box with the frame chain of Ch. 2:
$^B T_{box} = ({}^W T_B)^{-1}\,{}^W T_{AGV}$.
