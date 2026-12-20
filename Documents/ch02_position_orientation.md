# Chapter 2 – Position and orientation: where is the box?

Goal of this chapter: describe where the box and the gripper are, in any frame, with numbers the computer can use.

> Code: [`01_frames_and_objects.py`](../Codes/01_frames_and_objects.py)

![frames](../figures/01_cell_frames.png)

## 1. Frames of the cell

| Frame | Meaning | Pose |
|---|---|---|
| {W} | Warehouse (world), corner of the building | – |
| {B} = {0} | Arm base on the floor, z up | `W_T_B = transl(4, 6, 0) · Rz(90°)` |
| {AGV} | Docked AGV, its deck carries the box | from the AGV localization (Ch. 6) |
| {box} | Box centre, z up, x along one face | `B_T_box = transl(0.9, 0, 0.9) · Rz(ψ_box)` |
| {grasp} | Where the TCP must be: z down, x = finger opening direction | `box_T_grasp = Rz(kπ/2) · Rx(π)` |

## 2. Point vs coordinates, point vs vector

The box centre is one physical point with two coordinate tuples:

```
B_p = (0.9, 0, 0.9) m
W_p = W_T_B · B_p = (4.0, 6.9, 0.9) m
```

Going back with the inverse gives B_p again, with an error below 1e-15.

In homogeneous coordinates a point has a 1 at the end and a free vector has a 0:

```
p̄ = [p; 1]        v̄ = [v; 0]
A_p̄ = A_T_B · B_p̄     (rotated and translated)
A_v̄ = A_T_B · B_v̄     (only rotated)
```

The script transforms a box corner (a point) and a box edge (a vector) with the same matrix. The corner moves with the frame origin. The edge keeps its length of 0.30 m.

## 3. Orientation: one rotation, many representations

The grasp orientation for a box with yaw ψ = 15° is R_grasp = Rz(ψ) · Rx(π).

| Representation | Value |
|---|---|
| Rotation matrix | columns = grasp axes in {B}: (cos 15°, sin 15°, 0), (sin 15°, −cos 15°, 0), (0, 0, −1) |
| Axis–angle | axis (0.991, 0.131, 0), θ = 180° |
| ZYX Euler (yaw, pitch, roll) | (15°, 0°, 180°) |
| Unit quaternion | (0, 0.991, 0.131, 0) |

All of them rebuild the same matrix (error 2e-16).

Euler angles are singular at pitch = ±90° (gimbal lock). Our grasp has pitch = 0°, so this never happens. It would be a representation singularity, not a robot singularity.

Order matters. Rz(ψ) · Rx(π) gives a finger axis at +15°. Rx(π) · Rz(ψ) gives −15°. The product must follow the frame chain B ← box ← grasp.

## 4. Pose and frame chains

```
W_T_grasp = W_T_B · B_T_box · box_T_grasp

T⁻¹ = [ Rᵀ  −Rᵀ·p ]
      [ 0    1     ]
```

The inverse formula matches `numpy.linalg.inv` exactly (error 0).

Box symmetry. A square box can be grasped in 4 ways, k = 0, 1, 2, 3 (and a two-finger gripper is also symmetric by 180°). This makes the inverse kinematics set-valued (Ch. 7): the robot picks the grasp k that needs the smallest wrist rotation.

## 5. Configuration space

A configuration q is one point of Q. The task needs x = (p, ψ): 4 numbers, the same as the number of joints. So the arm is neither redundant nor under-actuated for this task.

A general 6-DOF pose is not reachable, because the gripper always points down. This is exactly what box handling needs.

## Summary
1. One physical point has many coordinate tuples (B_p and W_p).
2. Points and free vectors transform differently (last coordinate 1 or 0).
3. One rotation has many representations, and the order of the product matters.
4. The frame chain is W_T_grasp = W_T_B · B_T_box · box_T_grasp.
5. The task needs 4 numbers (p, ψ), the same as the 4 joints.
