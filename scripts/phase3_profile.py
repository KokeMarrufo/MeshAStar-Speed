"""
Phase 3 (review_4 change 3): one cProfile of the Python planners, saved to results/phase3_profile.txt.

Instance: the STATUS.md example, maps/AR0304SR.map, start (340, 151, 3, v = 1), goal (350, 152, 15, any speed),
w = 1, h-scale 0.99, for K = 1 and K = 4, planners LBA* and MeshA* (LBA*-strong has the same structure as LBA*).
No random numbers. Profiling slows Python down, so the times here are larger than without the profiler.
These numbers describe where pure Python spends its time; they are NOT results about the algorithms
(DESIGN.md 13: Python runtimes are never reported as results). In C++ the relative weights differ.

Usage: .venv/bin/python scripts/phase3_profile.py   (or /usr/bin/python3)
"""

import cProfile
import io
import os
import pstats
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "tools", "Search Visualization"))
from run4d import load  # noqa: E402
from search4d_core import Problem  # noqa: E402
from Py_LBA4D import run_lba  # noqa: E402
from Py_Mesh4D import run_mesh  # noqa: E402

OUT = os.path.join(ROOT, "results", "phase3_profile.txt")
START, GOAL = (340, 151, 3, 1), (350, 152, 15, 0)


def main():
    lines = ["Phase 3 cProfile of the Python prototype (review_4 change 3)",
             "command: .venv/bin/python scripts/phase3_profile.py",
             f"instance: maps/AR0304SR.map, start {START}, goal {GOAL} (goal speed 0 = any), w = 1, h-scale 0.99",
             "Times are with the profiler on (slower than normal). For locating hot spots only; never a result.", ""]
    for K in (1, 4):
        grid, cs, mesh = load(os.path.join(ROOT, "maps", "AR0304SR.map"), K)
        for name, fn in (("lba", run_lba), ("mesh", run_mesh)):
            prob = Problem(grid, cs, START, GOAL, w=1.0, h_scale=0.99, mesh=mesh)
            pr = cProfile.Profile()
            pr.enable()
            r = fn(prob)
            pr.disable()
            st = pstats.Stats(pr)
            total = st.total_tt
            # cumulative time of a few functions of interest, by function name
            cum = {}
            for (fname, line, func), (cc, nc, tt, ct, callers) in st.stats.items():
                if func in ("heuristic", "should_prune", "expand", "push", "pop", "pop_best", "f32", "h_lattice", "_sift_up"):
                    key = f"{func} ({os.path.basename(fname)}:{line})"
                    cum[key] = (ct, nc)
            lines.append(f"=== K = {K}, {name}: cost {r['cost']!r}, expansions {r['expansions']}, checked cells "
                         f"{r['checked_cells']}, finals_entries_scanned {r['finals_entries_scanned']}; "
                         f"total profiled time {total:.3f} s")
            for key, (ct, nc) in sorted(cum.items(), key=lambda kv: -kv[1][0]):
                lines.append(f"  cumulative {ct:8.3f} s = {100 * ct / total:5.1f}% of total, {nc:9d} calls: {key}")
            buf = io.StringIO()
            pstats.Stats(pr, stream=buf).sort_stats("tottime").print_stats(8)
            top = [l for l in buf.getvalue().split("\n") if l.strip()]
            k = next(i for i, l in enumerate(top) if l.strip().startswith("ncalls"))
            lines.append("  top functions by own time (tottime):")
            lines += ["    " + l.replace(ROOT + "/", "") for l in top[k:k + 9]]
            lines.append("")
    with open(OUT, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
