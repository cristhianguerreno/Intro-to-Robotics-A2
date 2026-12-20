# Results

Numbers saved by the scripts in [`Codes`](../Codes), one `.json` file per script. The documents quote these values (cycle time, errors, safety factors).

| File | Script | Main contents |
|---|---|---|
| `01_frames.json` | `01_frames_and_objects.py` | Point and transform back-checks, pick configuration |
| `04_workspace.json` | `04_workspace.py` | Workspace volume, coverage of the task points, joint strokes |
| `06_dynamics.json` | `06_dynamics.py` | Gripper force, total mass, model checks |
| `07_trajectory.json` | `07_trajectory.py` | Cycle times v1 and v2, speed and effort ratios, grip safety factor |
| `09_agv.json` | `09_agv.py` | Route length, dock error, odometry error with and without marker |

`07_trajectory.py` reads `06_dynamics.json`, so `06_dynamics.py` has to run first.
