# Chapter 4 – Mobile robot vehicle: the AGV that brings the boxes

Goal of this chapter: make the AGV bring a box and park it at the arm's pick point.

> Code: [`09_agv.py`](../Codes/09_agv.py) · model in [`agv.py`](../Codes/agv.py)

![agv](../figures/09_agv.png)

In the figure, the middle panel is this chapter: speed v, turn rate ω and the two wheel speeds during the whole drive.

## 1. Why a mobile robot?

The arm is fixed to the floor, so the boxes must come to it. An AGV (automated guided vehicle) brings them:
- Differential drive (two driven wheels)
- Size: 1.1 × 0.6 m
- Deck height: 0.75 m

The AGV is a separate robot, the arm is not mounted on it. It must stop with the box on the pick point. Its final pose error becomes a box pose error for the arm.

## 2. Kinematic model

How the vehicle moves:

```
ẋ = v · cos(θ)
ẏ = v · sin(θ)
θ̇ = ω
```

How fast each wheel must turn (r = wheel radius, W = distance between wheels):

```
ω_R = (v + ω·W/2) / r
ω_L = (v − ω·W/2) / r         with r = 0.10 m, W = 0.50 m
```

Example: v = 0.5 m/s and ω = 0.4 rad/s give wheel speeds of 6.0 and 4.0 rad/s. To turn on the spot, the two wheels spin in opposite directions.

Nonholonomic constraint. The AGV cannot move sideways:

```
ẋ · sin(θ) − ẏ · cos(θ) = 0
```

It has 3 configuration variables (x, y, θ) but only 2 inputs (v, ω). It can reach any pose, but not along any path.

Limits:

| Variable | Limit |
|---|---|
| Speed v | ≤ 0.8 m/s |
| Turn rate ω | ≤ 1.5 rad/s |

## 3. Controller: moving to a point

The speed is proportional to the distance and the turn rate is proportional to the heading error:

```
v = k_v · d
ω = k_h · (θ* − θ)
k_v = 0.8,  k_h = 2.5
```

d is the distance to the waypoint and θ* is the direction towards it. The AGV slows down when it is not facing the waypoint.

The AGV drives from waypoint to waypoint. At the last waypoint on the dock lane it:
1. stops
2. turns on the spot to face the arm
3. drives straight 1.5 m into the dock

### Results

| Position error | Heading error | Requirement R10 (≤ 30 mm, ≤ 3°) |
|---|---|---|
| 10 mm | 0.4° | Passes |

## 4. Link to the arm

After docking, the arm finds the box pose with the frame chain from Chapter 2:

```
B_T_box = (W_T_B)⁻¹ · W_T_AGV
```

What is still missing is how well the AGV knows its own pose. That is Chapter 6.

## Summary
1. The AGV brings the boxes because the arm cannot move.
2. It is a differential-drive vehicle: the wheel speeds come from v and ω.
3. It is nonholonomic: it cannot move sideways.
4. It moves to a point between waypoints, then turns on the spot and drives 1.5 m straight into the dock.
5. The final error is 10 mm and 0.4°.
