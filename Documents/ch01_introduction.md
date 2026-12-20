# Chapter 1 – Introduction: what robot, for which task

Goal of this chapter: define the task, choose the type of robot, and fix the requirements we check in the rest of the project.

> Code: [`arm.py`](../arm.py) · workspace in [`04_workspace.py`](../04_workspace.py)

## 1. The task

Boxes leave the warehouse shelves on an AGV. The AGV docks next to our arm. The arm picks each box from the AGV deck and stacks it on a pallet: EUR pallet, 4 × 2 boxes per layer, 3 layers = 24 boxes.

| Item | Value |
|---|---|
| Box | cube 0.30 m, 5 kg (we also check +50 % = 7.5 kg) |
| Pick point (AGV deck) | box centre at (0.90, 0, 0.90) m in the arm base frame {B}, yaw ±20° |
| Pallet | 1.2 × 0.8 m, top at 0.15 m |
| Slots | box centres at x ∈ {−0.45, −0.15, 0.15, 0.45} m, y ∈ {0.85, 1.15} m, z ∈ {0.30, 0.60, 0.90} m |
| Clearance | the carried box stays 0.10 m above anything it passes |

## 2. Which robot?

The book separates two types:
- Manipulator arms: fixed base, bounded workspace
- Mobile robots: they move through the environment

We use both:
- The arm is a fixed-base serial manipulator (Ch. 2, 3, 7–9)
- The AGV is a simple wheeled mobile robot (Ch. 4–6, basic level). It is a separate robot, the arm is not mounted on it

The arm is a cylindrical robot (R-P-P) plus a wrist roll:

| Joint | Type | Variable | Moves | Range |
|---|---|---|---|---|
| 1 – base | Revolute, vertical axis | q1 | Link 1 (column) | ±150° |
| 2 – lift | Prismatic, vertical | q2 | Link 2 (carriage) | 0.60 … 1.90 m |
| 3 – extension | Prismatic, horizontal | q3 | Link 3 (arm beam) | 0.50 … 1.40 m |
| 4 – wrist | Revolute, vertical axis | q4 | Gripper | ±180° |
| Gripper | 2 parallel fingers | open / close | – | opening 0.36 m |

Why this layout? The brief asks for base rotation, vertical lifting and arm extension. A cylindrical arm gives exactly these three motions as independent joints. The box always stays level, and vertical moves (pick and place) need only one joint. The wrist is needed because the box arrives with a yaw angle (Chapter 2).

## 3. Mathematical objects

| Object | Symbol | In the code |
|---|---|---|
| Physical point (box centre) | P | – |
| Its coordinates in {B} | `B_p` | `PICK_CENTER` (NumPy array) |
| Configuration | q = (q1, q2, q3, q4) ∈ Q | `q` |
| Configuration space | Q = [q_min, q_max] ⊂ R⁴ | `Q_MIN`, `Q_MAX` |
| Task variable (position + gripper yaw) | x = (p, ψ) | `task_x(q)` |
| Forward map | f: Q → SE(3) | `fk(q)` |
| Workspace | W = p(Q) | sampled in `04_workspace.py` |

## 4. Design method

We follow the course method: observe → identify objects → formalize → implement → verify.

1. Turn the task into measurable requirements R1–R11 (see the [verification matrix](../results/verification.md))
2. Choose the design variables: joint types, strokes, link lengths, actuators
3. Model each part with the theory of one book chapter
4. Check every model with an independent test, and every requirement with a number
5. Redesign when a requirement fails (example: cycle time v1 → v2 in Chapter 3)

## Summary
1. An AGV brings the boxes and the arm stacks them on a pallet (24 boxes).
2. The arm is a cylindrical robot (R-P-P) plus a wrist roll. The AGV is a separate wheeled robot.
3. Four joints cover the task: base rotation, lift, extension and wrist yaw.
4. Every requirement R1–R11 has a number we can check.
5. If a requirement fails we redesign (cycle time in Chapter 3).
