# Chapter 6 – Localization: how well does the AGV know where it is?

Goal of this chapter: check if the AGV stops close enough for the gripper to catch the box.

> Code: [`09_agv.py`](../Codes/09_agv.py) · model in [`agv.py`](../Codes/agv.py)

![agv](../figures/09_agv.png)

In the figure, the right panel is this chapter: the position error of the box at the dock in 30 runs with odometry noise.

## 1. Dead reckoning

The AGV estimates its pose by adding up the small motions measured by its wheel encoders.
- Each measurement has a small error: 2 % of the distance
- The errors add up, so the uncertainty grows with the distance driven

## 2. What the gripper needs

The gripper opens 0.36 m for a 0.30 m box. So it can catch the box only if the position error is within ±30 mm.

## 3. Odometry vs odometry + marker

| 30 runs with odometry noise | Mean error at the dock | Max error | Inside gripper range (±30 mm) |
|---|---|---|---|
| Odometry only (11.8 m) | 26 mm | 72 mm | 67 % ✗ |
| Odometry + marker at the dock | 8 mm | 20 mm | **100 %** ✓ |

Odometry alone is not good enough. The simple fix is a marker (landmark) at the dock lane. It corrects the AGV position (±5 mm) before the last 1.5 m, and then the error stays small (R11 ✓).

This is the basic idea of localization with landmarks.

## 4. Link to the arm

The arm finds the box with the frame chain from Chapter 2, using the estimated AGV pose:

```
B_T_box = (W_T_B)⁻¹ · W_T_AGV
```

## Summary
1. Odometry adds up small errors, so the uncertainty grows with the distance driven.
2. The gripper catches the box only within ±30 mm.
3. Odometry only: 67 % of the boxes inside the range, max error 72 mm.
4. With a marker at the dock: 100 % inside, max error 20 mm (R11).
5. The estimated AGV pose gives the box pose for the arm.
