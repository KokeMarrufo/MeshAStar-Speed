"""
Choose the middle level of Sweep B (review_3 required change 5), before any search run.

Sweep B (K = 4, step 0.25, omega factor 1.0): a speed change is allowed only on primitives with length L >= T.
The end levels are T = 0 (all, the main K = 4 set) and T = 8. The middle level is the T in 5, 5.5, ..., 8 whose mean
primitives per state b is closest to the midpoint of the two end levels. Ties: the smaller T.

Usage (from the project root): /usr/bin/python3 scripts/phase2_sweepB_levels.py > results/phase2_sweepB_levels.txt
"""
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "tools", "Speed primitives"))
import speed_model as sm  # noqa: E402
import make_speed_control_set as gen  # noqa: E402

blocks = sm.load_base_blocks()


def b_of(T):
    prims, _ = gen.build(blocks, 4, 0.25, 1.0, T)
    return len(prims) / 64


b_all, b_8 = b_of(0.0), b_of(8.0)
mid = (b_all + b_8) / 2
print("Sweep B, K = 4: b(all) = %.4f, b(L >= 8) = %.4f, midpoint = %.4f" % (b_all, b_8, mid))
cands = [5.0 + 0.5 * i for i in range(7)]
for T in cands:
    print("  T = %.1f: b = %.4f, distance to midpoint %.4f" % (T, b_of(T), abs(b_of(T) - mid)))
best = min(cands, key=lambda T: (abs(b_of(T) - mid), T))
print("chosen middle level: T = %.1f (b = %.4f)" % (best, b_of(best)))
