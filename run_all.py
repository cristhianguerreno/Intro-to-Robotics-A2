"""Run every script in order (figures -> figures/, numbers -> results/)."""

import glob
import os
import runpy
import sys
import time

import matplotlib

matplotlib.use("Agg")  # no windows, just files

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, here)
for script in sorted(glob.glob(os.path.join(here, "[0-9][0-9]_*.py"))):
    t0 = time.time()
    print("=" * 78)
    runpy.run_path(script, run_name="__main__")
    print(f"[{os.path.basename(script)} done in {time.time() - t0:.1f} s]")
