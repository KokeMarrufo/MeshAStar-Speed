"""
Build every Phase 2 control set and mesh info file (deterministic, no random numbers).

Main sets (DESIGN.md 2, step 0.25, omega factor 1.0, speed change on all primitives):
  data/speed_K{K}_control_set.txt, data/speed_K{K}_mesh_info.txt for K = 1, 2, 3, 4
RQ2 sweeps at K = 4 (DESIGN.md 7.7) and the step 0.5 sensitivity set (DESIGN.md 2.2), in data/sweeps/:
  Sweep A: omega factor 0.75 and 1.5              (factor 1.0 is the main K = 4 set)
  Sweep B: speed change only if L >= 6.5, L >= 8 (all primitives is the main K = 4 set). The middle level 6.5 was
           chosen after review_3 (it replaced L >= 5, which moved b only from 51.75 to 49.25), before any search
           run, by scripts/phase2_sweepB_levels.py: the threshold in 5, 5.5, ..., 8 whose b is closest to the
           midpoint of 51.75 and 36.875.
  Step 0.5: K = 2, 3, 4                           (K = 1 does not depend on the step)

Usage (from the project root): python3 "tools/Speed primitives/build_all.py"
"""

import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import speed_model as sm  # noqa: E402
import make_speed_control_set as gen  # noqa: E402
import number_configurations as num  # noqa: E402

DATA = os.path.join(sm.ROOT, "data")
SWEEPS = os.path.join(DATA, "sweeps")

# (name, K, step, omega_factor, change_min_length, folder)
SETS = [("speed_K%d" % K, K, 0.25, 1.0, 0.0, DATA) for K in (1, 2, 3, 4)] + [
    ("speed_K4_omega0.75", 4, 0.25, 0.75, 0.0, SWEEPS),
    ("speed_K4_omega1.5", 4, 0.25, 1.5, 0.0, SWEEPS),
    ("speed_K4_changeL6.5", 4, 0.25, 1.0, 6.5, SWEEPS),
    ("speed_K4_changeL8", 4, 0.25, 1.0, 8.0, SWEEPS),
    ("speed_K2_step0.5", 2, 0.5, 1.0, 0.0, SWEEPS),
    ("speed_K3_step0.5", 3, 0.5, 1.0, 0.0, SWEEPS),
    ("speed_K4_step0.5", 4, 0.5, 1.0, 0.0, SWEEPS),
]


def paths(name, folder):
    return (os.path.join(folder, name + "_control_set.txt"), os.path.join(folder, name + "_mesh_info.txt"))


def main():
    os.makedirs(SWEEPS, exist_ok=True)
    blocks = sm.load_base_blocks()
    for name, K, step, factor, minlen, folder in SETS:
        cs_path, mesh_path = paths(name, folder)
        t0 = time.time()
        prims, omega = gen.build(blocks, K, step, factor, minlen)
        gen.write(cs_path, prims, blocks, K, step, omega, minlen)
        b = num.number(cs_path, mesh_path)
        print("%-20s K=%d step=%-4r omega=%.4f minlen=%-3r primitives=%4d configurations=%4d max_dfs_depth=%4d (%.1f s)"
              % (name, K, step, omega, minlen, len(prims), b.next_id, b.max_depth, time.time() - t0))


if __name__ == "__main__":
    main()
