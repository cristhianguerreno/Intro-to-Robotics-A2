# Chapter 5 – Navigation: from the shelves to the arm
Goal of this chapter: find a path for the AGV from each shelf to the arm, without hitting anything.
Code: [`10_agv_navigation.py`](../10_agv_navigation.py)
![navigation](../figures/10_agv_navigation.png)

## 1. The map

The warehouse (20 × 12 m) is an occupancy grid: each 0.10 m cell is either free or occupied. The map contains:
-Walls
-Three rows of shelves
-A charging station
=A packing table
-The fenced arm cell (arm + pallet)
The AGV docks in a free lane next to the fence.

## 2. Configuration space: inflating obstacles

The AGV has a size, so planning for it is harder than planning for a point. 
Our approach: Inflate every obstacle by the radius of the circle that contains the AGV (0.63 m).
So the AGV can be treated as a point. Any path through free cells keeps the whole vehicle away from obstacles.

After inflation, the occupied area grows from 18.6% to 61.6% of the map.
Pre-dock pose. The dock is closer than 0.63 m to the fence, so in the inflated map it looks occupied. 
The planner therefore stops at a pre-dock pose 1.7 m before the dock. 
The last 1.7 m are driven by the docking controller from Chapter 4.

## 3. Finding the path
We used 2 methods.

| Method | How it works | Best when |
|---|---|---|
| Distance transform (DT) | A "wave" starts at the goal. Every free cell stores its path distance to the dock. From any start, go downhill. | The goal is fixed (our case) |
| A* | Graph search guided by the straight-line distance to the goal | The goal changes often |

Both use 8 neighbors per cell (cost 1 for straight moves, √2 for diagonals).

### Results

| Start | DT path | A* path | A* cells expanded | DT cells | Smoothed path |
|---|---|---|---|---|---|
| Shelf A | 10.37 m | 10.37 m | 912 | 9206 | 9.81 m |
| Shelf B | 13.27 m | 13.27 m | 1260 | 9206 | 12.71 m |
| Shelf C | 13.58 m | 13.58 m | 1410 | 9206 | 13.07 m |

Both methods find the optimal path on the grid. 
The DT is computed once for the fixed dock and then serves every shelf, so it suits this application.
A* is cheaper when the goal changes often.

## 4. Executing the plan
Shorten the grid path with shortcuts, checked against the inflated map.
Follow it with pure pursuit, aiming at a point 0.8 m ahead on the path.
Dock with the pose controller from Chapter 4.

| Mission | Time | Final dock error | Collision-free (R11) |
|---|---|---|---|
| Shelf A | 28.0 s | 0.2 mm | Pass |
| Shelf B | 31.6 s | 0.2 mm | Pass |
| Shelf C | 32.1 s | 0.2 mm | Pass |

## 5. Capacity: is one AGV enough?
The arm needs about 7 s per box (≈ 8 boxes per minute).
Each AGV mission takes about 30 s each way, so one AGV delivers about 1 box per minute.

One AGV carrying one box at a time cannot keep the arm busy. Possible solutions (future work):
-The AGV carries several boxes per trip.
-Several AGVs share the dock.

## Summary
-Turn the warehouse into an occupancy grid.
-Inflate the obstacles so the AGV can be planned as a point.
-Find the path with a distance transform (fixed goal) or A* (changing goal).
-Smooth the path, follow it with pure pursuit, then dock.
A single AGV is the bottleneck of the cell.
