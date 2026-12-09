# Chapter 2 – Position and orientation
> Code: [`01_frames_and_objects.py`](../01_frames_and_objects.py)
![frames](../figures/01_cell_frames.png)

**Goal of this chapter:** describe, with math, where the box is and where the gripper must go to pick it up.

## 1. Coordinate frames of the cell
| Frame | What it is | Pose |
| {W} | World: a corner of the warehouse | — |
| {B} = {0} | Base of the robot arm (on the floor, z up) | W_T_B = transl(4, 6, 0) · Rz(90°) |
| {AGV} | The AGV (vehicle) that carries the box | from AGV localization (Ch. 6) |
| {box} | Center of the box | `B_T_box = transl(0.9, 0, 0.9) · Rz(ψ_box)` |
| {grasp} | Where the gripper (TCP) must be: z pointing down, x along the finger opening | `box_T_grasp = Rz(kπ/2) · Rx(π)` |

## 2. Points and vectors
The center of the box is one physical point, but it has different coordinates in each frame:
- In the robot base {B}: `(0.9, 0, 0.9)`
- In the world {W}: `(4.0, 6.9, 0.9)` m

We move between frames with a 4×4 transformation matrix `T`. To do this we add a fourth number (homogeneous coordinates):

- **Point** → `w = 1`  (it is rotated **and** translated)
- **Free vector** (like a box edge) → `w = 0`  (it is only **rotated**)
So when a frame moves, a box corner moves with it, but a box edge keeps its length (0.30 m).

## 3. Orientation
The same rotation can be written in several ways. For a box rotated ψ = 15°, the grasp orientation is `R = Rz(ψ) · Rx(π)`:

| Representation | Value |
| Rotation matrix | 3×3 matrix, with RᵀR = I and det R = 1 |
| Axis–angle | axis (0.991, 0.131, 0), angle 180° |
| Euler angles (ZYX) | yaw 15°, pitch 0°, roll 180° |
| Unit quaternion | `(0, 0.991, 0.131, 0)` |

All of them rebuild the same matrix.
Other matters:
Gimbal lock. Euler angles fail when pitch = ±90°. Our grasp has pitch = 0°, so this never happens. It is a problem of the representation not of the robot.
`Rz(ψ) · Rx(π)` puts the finger axis at +15°, but `Rx(π) · Rz(ψ)` puts it at −15°. We always multiply in the order of the frame chain.

## 4. Pose and frame chain: The pose of the gripper in the world is the product of the poses along the chain:

W_T_grasp = W_T_B · B_T_box · box_T_grasp

The inverse of a transformation is:

T⁻¹ = | Rᵀ  -Rᵀp |
      | 0     1  |

Box symmetry: A square box can be grasped in 4 ways (k = 0, 1, 2, 3). 
This means the inverse kinematics has several solutions. The robot chooses the one that needs the smallest wrist rotation.

## 5. Configuration space
The robot has 4 joints: `q = (q1, q2, q3, q4)`. Each joint has limits, so `q` lives in a limited region 
of the configuration space (two rotary joints and two joints with a linear range).
The task needs 4 numbers: the position `(x, y, z)` and the box angle `ψ`.
 4 joints = 4 task variables then the arm is not redundant and not under actuated for this task.

A general 6-DOF pose is **not** reachable, because the gripper always points down. That is fine becauseit is
exactly what we need to handle boxes.

## Summary
1. Define a frame for each object in the cell.
2. Use homogeneous transformations to move points and vectors between frames.
3. Choose a way to represent the grasp orientation.
4. Chain the poses to get the gripper pose in the world.
5. Check that 4 joints are enough for the task.
