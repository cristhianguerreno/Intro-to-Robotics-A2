# Chapter 5 – Navigation: a simple path

Goal of this chapter: find a path from the shelves to the dock lane that never touches an obstacle.

> Code: [`09_agv.py`](../Codes/09_agv.py) · model in [`agv.py`](../Codes/agv.py)

![agv](../figures/09_agv.png)

In the figure, the left panel is this chapter: the distance to the dock lane in colour, the grid path (dotted), the waypoints (white) and the driven path (red).

## 1. The map

The warehouse is an occupancy grid:
- Size: 14 × 10 m
- Cells: 0.10 m
- Obstacles: walls, two shelf rows, a wall stub and the fenced arm cell

## 2. Grow the obstacles

Every obstacle is grown by the AGV radius (0.63 m). After that the AGV can be planned as a point: if the point is in a free cell, the whole AGV fits.

## 3. Distance transform

Starting at the goal, every free cell gets its distance to the goal. From the start, the path always steps to the neighbour with the smallest distance.

One distance transform gives the path from any start. We need it from the shelves only, but it works the same from anywhere in the warehouse.

## 4. From path to waypoints

The path from the shelves to the dock lane has 90 cells (10.76 m). We reduce it to 6 waypoints (10.19 m), joining points that can be connected by a straight free line.

### Results

| Item | Value |
|---|---|
| Path (distance transform) | 90 cells, 10.76 m |
| Waypoints | 6 (10.19 m) |
| Driving time | 30.5 s |
| Touches an obstacle | Never (R10 ✓) |

## Summary
1. The map is an occupancy grid with 0.10 m cells.
2. Obstacles are grown by 0.63 m, so the AGV is planned as a point.
3. The distance transform gives the path from any start to the goal.
4. The 90-cell path (10.76 m) is reduced to 6 waypoints.
5. The AGV drives the route in 30.5 s and never touches an obstacle (R10).
