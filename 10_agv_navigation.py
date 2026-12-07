"""
10_agv_navigation.py -- Book Ch. 5 (Navigation)

Map-based navigation of the AGV from the storage shelves to the arm's dock:

  * occupancy-grid map of the warehouse, obstacle inflation (configuration space)  RVC3 5.4
  * distance-transform planner and A* (same optimal length, fewer expansions)     RVC3 5.4.1, 5.3, 5.7.1
  * path smoothing, pure-pursuit path following and the docking controller (Ch. 4)
  * requirement R11: the executed AGV footprint never touches an obstacle
"""

import numpy as np
import matplotlib.pyplot as plt
import arm as A
import agv as V

np.set_printoptions(precision=2, suppress=True)
print("10  AGV navigation (Ch. 5)")

grid, rects = V.make_map()
occ = V.inflate(grid, V.AGV_RADIUS)
print(f"Map {V.MAP_W} x {V.MAP_H} m, cell {V.CELL} m -> {grid.shape[1]} x {grid.shape[0]} cells,"
      f" occupied {100 * grid.mean():.1f} %, after inflation by the AGV radius "
      f"{V.AGV_RADIUS} m: {100 * occ.mean():.1f} %")
print("  inflating the obstacles turns the AGV into a point: planning happens in its"
      " configuration space (x, y) (RVC3 5.4, 5.6.5).")

goal = V.predock_pose()
D = V.distance_transform(occ, goal[:2])
print(f"\nDistance transform from the pre-dock pose {goal[:2]}: "
      f"{np.isfinite(D).sum()} free cells reached")

paths = {}
for name, s in V.START_POSES.items():
    P_dt = V.dt_path(D, s[:2])
    P_as, n_exp = V.astar(occ, s[:2], goal[:2])
    P_sm = V.smooth_path(P_dt, occ)
    paths[name] = dict(dt=P_dt, astar=P_as, smooth=P_sm, n_exp=n_exp)
    print(f"  {name}: DT path {V.path_length(P_dt):.2f} m, A* path {V.path_length(P_as):.2f} m"
          f" (A* expanded {n_exp} cells vs {np.isfinite(D).sum()} for the full DT),"
          f" smoothed {V.path_length(P_sm):.2f} m")
print("  -> the DT is computed once for the dock and then gives the path from ANY start;")
print("     A* is cheaper for one start-goal pair.  Both are optimal on the 8-connected grid.")


# --- mission simulation: pure pursuit to the pre-dock pose, then dock -------------
missions = {}
for name, s in V.START_POSES.items():
    X, t = V.run_mission(s, paths[name]["smooth"])
    clear = all(V.footprint_clear(xx, grid) for xx in X[::4])
    missions[name] = dict(X=X, T=t, clear=clear,
                          err=np.hypot(*(X[-1, :2] - V.dock_pose()[:2])))
    print(f"\nMission {name}: {t:.1f} s, final dock error {1000 * missions[name]['err']:.1f} mm,"
          f" footprint collision-free: {clear}")

A.save_results("10_agv_navigation", dict(
    path_len={k: V.path_length(v["smooth"]) for k, v in paths.items()},
    astar_expanded={k: v["n_exp"] for k, v in paths.items()},
    dt_cells=int(np.isfinite(D).sum()),
    mission_time={k: v["T"] for k, v in missions.items()},
    collision_free=all(v["clear"] for v in missions.values())))

# --- Figure ------------------------------------------------------------------------
fig, axs = plt.subplots(1, 2, figsize=(17, 6))
ext = [0, V.MAP_W, 0, V.MAP_H]
ax = axs[0]
Dm = np.ma.masked_invalid(D)
im = ax.imshow(Dm, origin="lower", extent=ext, cmap="viridis")
ax.imshow(np.ma.masked_where(~occ, occ), origin="lower", extent=ext, cmap="Greys", alpha=0.35,
          vmin=0, vmax=1.5)
ax.imshow(np.ma.masked_where(~grid, grid), origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=1)
fig.colorbar(im, ax=ax, label="distance to the dock [m]", shrink=0.75)
for name, p in paths.items():
    ax.plot(p["dt"][:, 0], p["dt"][:, 1], "w-", lw=1.5)
    ax.plot(*V.START_POSES[name][:2], "wo")
    ax.text(V.START_POSES[name][0] + 0.2, V.START_POSES[name][1] + 0.2, name, color="w", fontsize=9)
ax.plot(*goal[:2], "r*", ms=14)
ax.set_title("Distance transform (RVC3 5.4.1) over the inflated map\n"
             "dark grey = obstacles, light grey = inflation (C-space)")
ax.set_xlabel("x_W [m]")
ax.set_ylabel("y_W [m]")

ax = axs[1]
ax.imshow(np.ma.masked_where(~occ, occ), origin="lower", extent=ext, cmap="Greys", alpha=0.3,
          vmin=0, vmax=1.5)
ax.imshow(np.ma.masked_where(~grid, grid), origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=1)
cols = ["#e74c3c", "#2980b9", "#27ae60"]
for c, (name, p) in zip(cols, paths.items()):
    ax.plot(p["astar"][:, 0], p["astar"][:, 1], ":", color=c, lw=1, label=f"{name}: A* grid path")
    m = missions[name]["X"]
    ax.plot(m[:, 0], m[:, 1], "-", color=c, lw=2,
            label=f"{name}: driven ({missions[name]['T']:.0f} s)")
ax.scatter(V.LANDMARKS[:, 0], V.LANDMARKS[:, 1], marker="^", c="k", s=40, label="landmarks (Ch. 6)")
ax.plot(*V.ARM_BASE_W, "ko", ms=9)
ax.text(V.ARM_BASE_W[0] - 1.6, V.ARM_BASE_W[1] - 1.3, "arm cell", fontsize=9)
ax.set_xlim(0, V.MAP_W)
ax.set_ylim(0, V.MAP_H)
ax.set_aspect("equal")
ax.legend(fontsize=7, loc="upper right")
ax.set_title("A* paths and the executed missions\n(pure pursuit on the smoothed path, then docking)")
ax.set_xlabel("x_W [m]")
fig.tight_layout()
A.savefig(fig, "10_agv_navigation.png")
