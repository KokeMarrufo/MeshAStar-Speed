"""
Phase 3, task 7: picture of one 4D search for K = 1 and K = 4 (LBA* and MeshA*).

Instance: the upstream demo instance of tools/Search Visualization/Interactive_Demo.ipynb
(maps/Berlin_2_256.map, crop rows 25..89, columns 50..149, start (16, 5, 0), goal (36, 60, 4)),
with start speed 1 and goal speed any, w = 1, h-scale 1.0. No random numbers.

The colours follow tools/Search Visualization/visualize.py (which cannot be imported here because it
needs IPython): grey = cells with an expanded state (CLOSED), magenta = cells with an expanded initial
extended cell (MeshA*), red = the returned path; here the path is coloured by speed level so the speed
changes are visible. Darker grey = more expanded states in that cell.

Usage: .venv/bin/python scripts/phase3_visualize.py   (needs matplotlib)
Writes images/phase3/search_K1_K4.png and images/phase3/search_K1_K4.txt (the numbers in the titles).
"""

import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "tools", "Search Visualization"))
from run4d import load  # noqa: E402
from search4d_core import Problem  # noqa: E402
from Py_LBA4D import run_lba  # noqa: E402
from Py_Mesh4D import run_mesh  # noqa: E402

OUT_DIR = os.path.join(ROOT, "images", "phase3")
SPEED_COLORS = ["#d62728", "#ff7f0e", "#2ca02c", "#1f77b4"]   # v = 1, 2, 3, 4


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    start, goal = (16, 5, 0, 1), (36, 60, 4, 0)
    fig, axes = plt.subplots(2, 2, figsize=(13, 7.5))
    notes = []
    for row, K in enumerate((1, 4)):
        grid, cs, mesh = load(os.path.join(ROOT, "maps", "Berlin_2_256.map"), K)
        grid = grid.crop(25, 50, 65, 100)
        for col, (name, fn) in enumerate((("LBA*", run_lba), ("MeshA*", run_mesh))):
            rec = []
            r = fn(Problem(grid, cs, start, goal, w=1.0, h_scale=1.0, mesh=mesh, record=rec))
            ax = axes[row][col]
            # obstacles (black) and expanded cells (grey levels by count)
            img = [[0.0] * grid.width for _ in range(grid.height)]
            for (i, j, layer, initial) in rec:
                img[i][j] += 1
            mx = max(max(rw) for rw in img) or 1
            rgb = []
            for i in range(grid.height):
                line = []
                for j in range(grid.width):
                    if not grid.is_free(i, j):
                        line.append((0.1, 0.1, 0.1))
                    elif img[i][j] > 0:
                        g = 0.85 - 0.55 * (img[i][j] / mx)
                        line.append((g, g, g))
                    else:
                        line.append((1.0, 1.0, 1.0))
                rgb.append(line)
            ax.imshow(rgb, origin="upper", interpolation="nearest")
            if name == "MeshA*":
                ini = {(i, j) for (i, j, layer, initial) in rec if initial}
                ax.scatter([j for i, j in ini], [i for i, j in ini], s=9, c="magenta", alpha=0.6, linewidths=0)
            # path, one segment per primitive, coloured by its start speed
            segs, cols = [], []
            for step in r["path"]:
                p = cs.prims[step["prim_id"]]
                i0, j0 = step["from"][0], step["from"][1]
                pts = [(j0 + x, i0 + y) for x, y in zip(p.xs, p.ys)]
                segs.append(pts)
                cols.append(SPEED_COLORS[p.v - 1])
            ax.add_collection(LineCollection(segs, colors=cols, linewidths=2.5))
            ax.plot(start[1], start[0], "go", ms=7)
            ax.plot(goal[1], goal[0], "r*", ms=11)
            speeds = [s["from"][3] for s in r["path"]] + ([r["path"][-1]["to"][3]] if r["path"] else [])
            title = (f"K = {K}, {name}: cost {r['cost']:.3f}, {r['num_prims']} prims, "
                     f"expansions {r['expansions']}, checked cells {r['checked_cells']}")
            ax.set_title(title, fontsize=9)
            ax.set_xticks([])
            ax.set_yticks([])
            notes.append(f"{title}; speed levels along the path: {' '.join(map(str, speeds))}")
    handles = [plt.Line2D([0], [0], color=c, lw=3, label=f"path at speed level v = {v + 1}")
               for v, c in enumerate(SPEED_COLORS)]
    handles.append(plt.Line2D([0], [0], color="0.5", lw=6, label="cells with expanded states (darker = more)"))
    handles.append(plt.Line2D([0], [0], color="magenta", marker="s", lw=0, alpha=0.5,
                              label="MeshA*: expanded initial cell"))
    fig.legend(handles=handles, loc="lower center", ncol=3, fontsize=9, frameon=False)
    fig.suptitle("Phase 3 Python prototype: one 4D search (Berlin_2_256 crop, start speed 1, goal any speed, w = 1)",
                 fontsize=11)
    fig.tight_layout(rect=(0, 0.08, 1, 0.96))
    out = os.path.join(OUT_DIR, "search_K1_K4.png")
    fig.savefig(out, dpi=130, bbox_inches="tight")
    with open(os.path.join(OUT_DIR, "search_K1_K4.txt"), "w") as f:
        f.write("command: .venv/bin/python scripts/phase3_visualize.py\n" + "\n".join(notes) + "\n")
    print("\n".join(notes))
    print("wrote", out)


if __name__ == "__main__":
    main()
