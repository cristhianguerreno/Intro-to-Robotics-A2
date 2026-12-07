# Chapter 1 – Introduction: what kind of robot, and for which task

*Book: Corke, RVC3 Ch. 1 (Introduction). Lesson 1 (mathematical objects).*

## 1.1 The task

Boxes leave the warehouse shelves on a mobile robot (AGV). The AGV docks next to our arm. The
arm picks each box from the AGV deck and stacks it on a pallet (EUR pallet, 4 × 2 boxes per
layer, 3 layers = 24 boxes).

| Item | Value |
|---|---|
| Box | cube 0.30 m, nominal 5 kg (design check with +50 % = 7.5 kg) |
| Pick point (AGV deck) | box centre at (0.90, 0, 0.90) m in the arm base frame {B}, yaw ±20° |
| Pallet | 1.2 × 0.8 m, top at 0.15 m, box centres at x ∈ {−0.45, −0.15, 0.15, 0.45}, y ∈ {0.85, 1.15}, z ∈ {0.30, 0.60, 0.90} m |
| Clearance | the carried box stays 0.10 m above anything it passes |

## 1.2 Classifying the robot (RVC3 Ch. 1)

The book separates **manipulator arms** (fixed base, work in a bounded workspace) from **mobile
robots** (move through the environment). This project uses both:

* the **arm** is a fixed-base serial manipulator (Chapters 2, 3, 7–9), and
* the **AGV** that feeds it is a simple wheeled mobile robot (Chapters 4–6, basic level). It is a separate robot; the arm is not mounted on it.

The arm is a **cylindrical robot** (R-P-P) plus a wrist roll:

| Joint | Type | Variable | Moves | Range |
|---|---|---|---|---|
| 1 – base | Revolute, vertical axis | q1 | Link 1 (column) | ±150° |
| 2 – lift | Prismatic, vertical | q2 | Link 2 (carriage) | 0.60 … 1.90 m |
| 3 – extension | Prismatic, horizontal | q3 | Link 3 (arm beam) | 0.50 … 1.40 m |
| 4 – wrist | Revolute, vertical axis | q4 | gripper | ±180° |
| gripper | 2 parallel fingers | open / close | — | opening 0.36 m |

**Why this layout?** The project brief asks for base rotation, *vertical lifting* and *arm
extension*. A cylindrical arm gives exactly these three motions as independent joints, so the
box always stays level (no tilting) and vertical moves (pick / place) need only one joint.
The wrist joint is needed because the box arrives with a yaw angle (Chapter 2, Section 2.4).

## 1.3 Mathematical objects (Lesson 1)

| Object | Symbol | In the code |
|---|---|---|
| physical point (box centre) | P | — |
| its coordinates in frame {B} | $^B p_P$ | `PICK_CENTER` (NumPy array) |
| configuration | $q = (q_1, q_2, q_3, q_4) \in Q$ | `q` |
| configuration space | $Q = [q_{min}, q_{max}] \subset \mathbb{R}^4$ | `Q_MIN`, `Q_MAX` |
| task variable | $x = (p, \psi)$, position + gripper yaw | `task_x(q)` |
| forward map | $f: Q \to SE(3)$ | `fk(q)` |
| workspace | $W = p(Q)$ | sampled in `04_workspace.py` |

## 1.4 Design method

We follow the course method *observe → identify objects → formalize → implement → verify*:

1. task → measurable requirements R1–R11 (see the [verification matrix](../results/verification.md));
2. choose the design variables (joint types, strokes, link lengths, actuators);
3. model each part with the theory of one book chapter;
4. verify every model with an independent check, and every requirement with a number;
5. redesign when a requirement fails (example: cycle time v1 → v2 in Chapter 3).
