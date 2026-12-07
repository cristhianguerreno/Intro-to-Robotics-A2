# Intro-to-Robotics-A2
# Robotic Arm – Box Handling System

![pick and place](figures/07_pick_and_place.gif)

## 1. Project Overview

This project involves the design, analysis, and implementation of a mechanical robotic arm capable of picking up, lifting, and relocating boxes from one position to another.

The robotic system features a floor-mounted base that remains fixed in position while allowing rotational movement around its vertical axis. The arm consists of three links connected through mechanical joints, providing the movement required to reach and manipulate objects. A gripper is mounted at the end of the arm to securely grasp and release boxes.

The main purpose of this project is to apply fundamental robotics concepts, including mechanical design, joint configurations, kinematics, workspace analysis, and robotic manipulation.

## 2. System Description

The robotic arm consists of the following main components:

- **Fixed Base:** Anchored to the floor, providing structural support and stability while allowing the arm to rotate around its vertical axis.
- **Link 1:** First structural segment of the robotic arm, connecting the base to the upper arm mechanism.
- **Link 2:** Intermediate segment that contributes to the arm's reach and positioning capabilities.
- **Link 3:** Final arm segment, connecting the main structure to the end-effector.
- **Gripper:** End-effector designed to grasp, hold, and release boxes during the manipulation process.

## 3. Degrees of Freedom (DOF)

The robotic arm uses rotational and linear movements to perform its tasks.

Its main movements include:
- Base rotation around the vertical axis.
- Vertical lifting and lowering of the arm.
- Arm extension and retraction for positioning.
- Gripper operation for grasping and releasing objects.

## 4. Project Objectives

- Design and understand the mechanical configuration of a robotic manipulator.
- Analyze the relationship between links, joints, and end-effector movement.
- Study forward and inverse kinematics.
- Determine the robot's reachable workspace.
- Understand how the robotic arm can manipulate and transport objects.
- Apply fundamental robotics principles to a practical box-handling application.

## 5. Documentation

### 5.1 The design in one page

The arm is a **cylindrical robot (R-P-P) with a wrist roll**. An **AGV** (mobile robot) brings
the boxes from the warehouse shelves to the arm, and the arm stacks them on a pallet
(3 layers × 8 boxes).

| Joint | Type | Variable | Component | Range | Rating |
|---|---|---|---|---|---|
| 1 | Revolute, vertical axis | q1 | Link 1 – rotating column (2.1 m) | ±150° | 120 N·m, 120 °/s |
| 2 | Prismatic, vertical | q2 | Link 2 – lift carriage | 0.60 … 1.90 m | 500 N, 1.0 m/s |
| 3 | Prismatic, horizontal | q3 | Link 3 – arm beam (1.5 m) | 0.50 … 1.40 m | 100 N, 1.0 m/s |
| 4 | Revolute, vertical axis | q4 | wrist + parallel gripper | ±180° | 2 N·m, 180 °/s |
| — | gripper fingers | open / close | 2 fingers, 0.36 m opening | — | 192 N per finger |

**Task:** cube boxes of 0.30 m and 5 kg (checked with 7.5 kg). The pick point is on the AGV deck
at 0.75 m, and the box can arrive with a yaw of up to ±20°. The pallet is 0.15 m high.

| Key result | Value |
|---|---|
| workspace | hollow cylinder sector, r 0.50–1.40 m, z 0.20–1.50 m, 5.82 m³, all 50 task points reachable |
| singularity | only at r = 0 (on the column axis), outside the joint limits |
| cycle time | 7.06 s mean (510 boxes/hour), after redesign v1 → v2 |
| placement error | 3.6 mm (computed torque), 0.4 mm with the box in the model |
| AGV docking | 3 mm / 0.3°, box position known to 5.3 mm (3σ) with an EKF |

**12 / 12 requirements pass.** See the [verification matrix](results/verification.md).

### 5.2 Book chapters → project

Textbook: **P. Corke, *Robotics, Vision and Control – Fundamental Algorithms in Python*, 3rd ed.,
Springer 2023.** Chapters 1–6 are required; chapters 7–9 are extras. Each chapter has a design
document in [`docs/`](docs) and a script that computes its numbers and figures.

| Book chapter | Lesson | What we design / verify | Script | Document |
|---|---|---|---|---|
| **1** Introduction | 1 | task, robot type, requirements, design method | — | [ch01](docs/ch01_introduction.md) |
| **2** Position & orientation | 1, 2, 3 | cell frames, SO(3)/SE(3), grasp orientation, frame chains | `01_frames_and_objects.py` | [ch02](docs/ch02_position_orientation.md) |
| **3** Time & motion | 8 | time laws, multi-segment pick-and-place, box inertial forces, cycle time | `07_trajectory.py` | [ch03](docs/ch03_time_and_motion.md) |
| **4** Mobile robot vehicles | — | AGV differential-drive model, docking controller | `09_agv_vehicle.py` | [ch04](docs/ch04_mobile_robot_vehicle.md) |
| **5** Navigation | — | occupancy grid, C-space inflation, distance transform, A*, path following | `10_agv_navigation.py` | [ch05](docs/ch05_navigation.md) |
| **6** Localization | — | odometry vs EKF with landmarks, box pose uncertainty for the grasp | `11_agv_localization.py` | [ch06](docs/ch06_localization.md) |
| 7 Arm kinematics *(extra)* | 4, 5 | DH / ETS / POE forward kinematics, IK branches, workspace, strokes | `02`, `03`, `04` | [ch07](docs/ch07_arm_kinematics.md) |
| 8 Manipulator velocity *(extra)* | 6 | Jacobian, singularity, manipulability, τ = Jᵀ F | `05_jacobian.py` | [ch08](docs/ch08_manipulator_velocity.md) |
| 9 Dynamics & control *(extra)* | 7, 9 | M, C, g, actuator sizing, PD / gravity comp. / computed torque | `06`, `08` | [ch09](docs/ch09_dynamics_control.md) |

### 5.3 Highlights

**Frames (Ch. 2).** $^W T_{grasp} = {}^W T_B\,{}^B T_{box}\,{}^{box}T_{grasp}$. A square box can be
grasped in 4 ways, so the IK has several valid wrist angles.
![frames](figures/01_cell_frames.png)

**Forward kinematics (Ch. 7).** Modified DH, ETS, POE and direct geometry agree within 2e-15:
$p = (q_3\cos q_1,\; q_3\sin q_1,\; q_2 - 0.40)$, gripper yaw $\psi = q_1 + \pi/2 - q_4$.
![fk](figures/02_fk_frames.png)

**Inverse kinematics and workspace (Ch. 7).** Closed form with 2 arm branches × 4 grasps, filtered
by the joint limits; FK(IK(x)) error 9e-16 on 10 000 targets. A DLS solver converges, but the seed
decides the branch.
![ik](figures/03_ik.png)
![workspace](figures/04_workspace.png)

**Jacobian (Ch. 8).** det J = −r: the only singularity is on the column axis, which the arm
cannot reach. The velocity ellipse is round at r = 1 m, so the pallet was placed around r ≈ 1 m
(κ ≤ 1.23).
![jacobian](figures/05_jacobian.png)

**Trajectory (Ch. 3).** Quintic segments at the speed/acceleration limits; the adaptive transfer
height cuts the cycle from 8.4 s to 7.1 s.
![trajectory](figures/07_trajectory.png)

**Dynamics and control (Ch. 9).** Gravity loads only the lift (275 N). Computed torque places the
box within 3.6 mm (PD alone: 22 mm).
![control](figures/08_control.png)

**The AGV (Ch. 4–6).** A pose controller docks within 3 mm / 0.3°, a distance-transform planner
finds collision-free routes from every shelf, and an EKF with 8 landmarks keeps the box position
uncertainty at 5 mm (odometry alone: 328 mm, too much for the gripper).
![docking](figures/09_agv_docking.png)
![navigation](figures/10_agv_navigation.png)
![localization](figures/11_agv_localization.png)

### 5.4 How to run

```bash
pip install -r requirements.txt
python run_all.py            # runs 01 ... 12, about 1 minute
python -m pytest -q          # 126 unit tests of the models
```

Each script can also be run alone (for example `python 03_inverse_kinematics.py`); it prints its
numbers, saves its figure to `figures/` and its results to `results/`.
`12_verification.py` collects all results into [`results/verification.md`](results/verification.md).

### 5.5 Repository structure

```
arm.py                      robot data and models: frames, DH/ETS/POE FK, IK, Jacobian,
                            dynamics, time laws, pick-and-place planner, drawing
agv.py                      AGV models: kinematics, controllers, map, planners, EKF
01_frames_and_objects.py    Ch. 2   (Lessons 1-3)
02_forward_kinematics.py    Ch. 7   (Lesson 4)
03_inverse_kinematics.py    Ch. 7   (Lesson 5)
04_workspace.py             Ch. 7   (Lessons 1, 5)
05_jacobian.py              Ch. 8   (Lesson 6)
06_dynamics.py              Ch. 9   (Lesson 7)
07_trajectory.py            Ch. 3   (Lesson 8)
08_control.py               Ch. 9   (Lesson 9)
09_agv_vehicle.py           Ch. 4
10_agv_navigation.py        Ch. 5
11_agv_localization.py      Ch. 6
12_verification.py          requirements R1-R12 and model checks
run_all.py                  runs everything
docs/                       one design document per book chapter
figures/  results/          generated figures and numbers
tests/                      unit tests (pytest)
```

### 5.6 References

- P. Corke, *Robotics, Vision and Control: Fundamental Algorithms in Python*, 3rd ed., Springer, 2023 (course textbook).
- J. J. Craig, *Introduction to Robotics: Mechanics and Control* (course slides, Ch. 2, 3, 4, 10).
- Introduction to Robotics course lessons 1–9 (mathematical objects, orientation, rigid motions, forward and inverse kinematics, differential kinematics, dynamics, trajectories, control).

## 6. Course and Alumni Information

**Course:** Introduction to Robotics  
**Project:** Robotic Arm – Box Handling System  
**Academic Year:** 2026
**Students:** Cristhian Guerreño, Bianca Garay, Tamara Id, Alma Segovia.
