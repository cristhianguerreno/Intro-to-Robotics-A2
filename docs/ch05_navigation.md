# Chapter 5 – Navigation: from the shelves to the arm

*Book: Corke, RVC3 Ch. 5 (map-based navigation, graph search, occupancy grids, distance
transform, A*, planning in configuration space). Script:
[`10_agv_navigation.py`](../10_agv_navigation.py).*

![navigation](../figures/10_agv_navigation.png)

## 5.1 Map

The warehouse (20 × 12 m) is an **occupancy grid** with 0.10 m cells: walls, three shelf rows,
a charging station, a packing table and the fenced arm cell (arm + pallet). The AGV docks in a
free lane next to the fence.

## 5.2 Configuration space (RVC3 5.4, 5.6.5)

We grow every obstacle by the radius of the circle that contains the AGV (0.63 m). After this
*inflation* the AGV can be treated as a point in (x, y), and a planned path that stays in free
cells keeps the whole vehicle away from obstacles. The occupied area grows from 18.6 % to 61.6 %
of the map.

The planner stops at a **pre-dock pose** 1.7 m before the dock, because the dock itself is
closer than 0.63 m to the fence. The last 1.7 m are driven by the docking controller of Ch. 4.

## 5.3 Distance transform and A* (RVC3 5.4.1, 5.3, 5.7.1)

* **Distance transform:** a wave from the goal gives every free cell its path distance to the
  dock (8-connected, costs 1 and √2 cells). From *any* start the path is steepest descent.
* **A\*:** graph search with the Euclidean heuristic, for one start–goal pair.

| Start | DT path | A* path | A* cells expanded | DT cells | Smoothed path |
|---|---|---|---|---|---|
| shelf A | 10.37 m | 10.37 m | 912 | 9206 | 9.81 m |
| shelf B | 13.27 m | 13.27 m | 1260 | 9206 | 12.71 m |
| shelf C | 13.58 m | 13.58 m | 1410 | 9206 | 13.07 m |

Both are optimal on the grid. The DT is computed **once** for the fixed dock and then serves
every shelf, so it suits this application. A* is cheaper when the goal changes often.

## 5.4 Executing the plan

The grid path is shortened (shortcut smoothing, checked against the inflated map) and followed
with **pure pursuit** (look-ahead 0.8 m, RVC3 4.1.1.3), then the pose controller docks.

| Mission | Time | Final dock error | Footprint collision-free (R11) |
|---|---|---|---|
| shelf A | 28.0 s | 0.2 mm | ✓ |
| shelf B | 31.6 s | 0.2 mm | ✓ |
| shelf C | 32.1 s | 0.2 mm | ✓ |

With the arm cycle of 7 s and AGV missions of about 30 s each way, one AGV feeds the arm about
one box per minute. To keep the arm busy (≈ 8 boxes/min) the AGV should carry several boxes per
trip or several AGVs should share the dock (future work).
