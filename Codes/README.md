# Codes

Python code of the project: the robot models and one script per book chapter. Each script prints its numbers and saves a figure in `figures/` and its results in `results/`.

| File | What it is | Book chapter |
|---|---|---|
| `arm.py` | Model of the arm: frames, kinematics, dynamics, trajectory planner, drawing | library |
| `agv.py` | Model of the AGV: kinematics, map, path planning, odometry | library |
| `01_frames_and_objects.py` | Cell frames, rotations and transforms | Ch. 2 |
| `04_workspace.py` | Reachable workspace and joint strokes | Ch. 1 |
| `06_dynamics.py` | Gripper force and dynamics (needed by `07`) | support |
| `07_trajectory.py` | Pick-and-place trajectory, cycle time, actuator check | Ch. 3 |
| `09_agv.py` | AGV driving, navigation and localization | Ch. 4, 5, 6 |
| `run_all.py` | Runs the five scripts above in order | – |
| `test_models.py` | 127 unit tests of the models (pytest) | – |
| `requirements.txt` | Python packages needed | – |

## How to run

```bash
pip install -r requirements.txt
python run_all.py
python -m pytest -q
```

In Spyder: press F5 on each script, running `06_dynamics.py` before `07_trajectory.py`.
