# Chapter 2 – Representing position and orientation

*Book: Corke, RVC3 Ch. 2 (2D/3D orientation and pose, exponential map, configuration space).
Lessons 1, 2 and 3. Slides: Craig Ch. 2. Script: [`01_frames_and_objects.py`](../01_frames_and_objects.py).*

![frames](../figures/01_cell_frames.png)

## 2.1 Frames of the cell

| Frame | Meaning | Pose |
|---|---|---|
| {W} | warehouse (world), corner of the building | — |
| {B} = {0} | arm base on the floor, z up | $^W T_B = \mathrm{transl}(4, 6, 0)\,R_z(90°)$ |
| {AGV} | docked AGV, its deck carries the box | from the AGV localization (Ch. 6) |
| {box} | box centre, z up, x along one face | $^B T_{box} = \mathrm{transl}(0.9, 0, 0.9)\,R_z(\psi_{box})$ |
| {grasp} | where the TCP must be: z down, x = finger opening direction | $^{box}T_{grasp} = R_z(k\pi/2)\,R_x(\pi)$ |

## 2.2 Point vs coordinates, point vs free vector (Lessons 1 and 3)

The box centre is **one** physical point with two coordinate tuples:
$^B p = (0.9, 0, 0.9)$ and $^W p = {}^W T_B\,{}^B\bar p = (4.0, 6.9, 0.9)$ m (the inverse map gives back $^B p$ with an error below 1e-15).

In homogeneous coordinates a point has $w = 1$ and a free vector $w = 0$:

$$
\bar p = \begin{bmatrix} p \\ 1 \end{bmatrix}, \qquad \bar v = \begin{bmatrix} v \\ 0 \end{bmatrix}
\quad\Rightarrow\quad {}^A\bar p = {}^AT_B\,{}^B\bar p \text{ (rotated and translated)},\;
{}^A\bar v = {}^AT_B\,{}^B\bar v \text{ (only rotated)}.
$$

The script transforms a box *corner* (point) and a box *edge* (vector) with the same matrix:
the corner moves with the frame origin, the edge keeps its length 0.30 m.

## 2.3 Orientation: one rotation, many representations (Lesson 2)

The grasp orientation for a box with yaw ψ = 15° is $R = R_z(\psi)R_x(\pi) \in SO(3)$:

| Representation | Value |
|---|---|
| rotation matrix | columns = grasp axes in {B}; $R^TR = I$, $\det R = 1$ ✓ |
| axis–angle | $u = (0.991, 0.131, 0)$, θ = 180° |
| ZYX Euler (yaw, pitch, roll) | (15°, 0°, 180°) |
| unit quaternion | (0, 0.991, 0.131, 0) |

All three rebuild the same matrix (error 2e-16). Euler angles are singular at pitch = ±90°
(gimbal lock). Our grasp has pitch = 0°, so this never happens; it would be a *representation*
singularity, not a robot singularity.

**Order matters.** $R_z(\psi)R_x(\pi)$ gives a finger axis at +15°, while $R_x(\pi)R_z(\psi)$ gives
−15°. The product must follow the frame chain B ← box ← grasp.

## 2.4 Pose and frame chains (Lesson 3)

$$
^W T_{grasp} = {}^W T_B\;{}^B T_{box}\;{}^{box}T_{grasp},
\qquad
T^{-1} = \begin{bmatrix} R^T & -R^T p \\ 0 & 1\end{bmatrix}
$$

The inverse formula matches `numpy.linalg.inv` exactly (error 0).

**Box symmetry.** A square box can be grasped in 4 ways, $k = 0..3$ (and a two-finger gripper is
symmetric by 180°). This makes the IK *set-valued* (Ch. 7): the robot picks the grasp $k$ that
needs the smallest wrist rotation.

## 2.5 Configuration space (RVC3 2.4.9, Lesson 1)

$q = (q_1, q_2, q_3, q_4)$ is one point of $Q = [q_{min}, q_{max}] \subset S^1 \times \mathbb{R}^2 \times S^1$.
The task needs $x = (p, \psi) \in \mathbb{R}^3 \times S^1$: 4 numbers, the same as the number of
joints, so the arm is neither redundant nor under-actuated *for this task*. A general 6-DOF pose is
not reachable (the gripper always points down), which is exactly what box handling needs.
