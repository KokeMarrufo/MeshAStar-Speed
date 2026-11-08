"""
run4d.py: command line for the Phase 3 Python planners (4D LBA*, LBA*-strong, MeshA*).

Example (K = 4, start at speed 1, goal any speed):
  .venv/bin/python "tools/Search Visualization/run4d.py" --map maps/AR0304SR.map --speeds 4 \
      --prim data/speed_K4_control_set.txt --mesh data/speed_K4_mesh_info.txt \
      --start "340 151 3 1" --goal "350 152 15 0" --planner all --weight 1 --h-scale 0.99

Without --speeds it is 2D mode: --start and --goal have 3 integers and the control set must have no
speed header (DESIGN.md 2.6 contract item 1). If --prim / --mesh are not given, the defaults are
data/speed_K{K}_control_set.txt and data/speed_K{K}_mesh_info.txt (2D mode: data/base_*.txt).

Output (stable, machine-readable): one JSON object per planner per line on stdout, keys as in
search4d_core.make_result (status, solved, cost, cost_f64, num_prims, path_prims, path, and the
counters of DESIGN.md 6.2 / 6.3). --no-path leaves out the "path" list (path_prims stays).
Exit code: 0 after a search (solved or not, also timeout); 2 for a bad file or bad argument.
Runs with /usr/bin/python3 or .venv/bin/python (standard library only).

Demo flags (optional; without them the output is exactly the JSON above):
  --pretty         print a human-readable report instead of JSON: header, one table column per planner,
                   a one-line verdict (costs equal? checked cells ratio vs MeshA*) and the path step by step.
  --plot FILE.png  also save a picture: the map crop around start and goal, one panel per planner, path
                   coloured by speed level, explored cells grey. Needs matplotlib (.venv/bin/python);
                   the drawing code is draw_search in scripts/phase3_visualize.py.
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)

from speed4d_io import MAX_K, SpeedFileError, parse_state, read_control_set, read_map, read_mesh_info  # noqa: E402
from search4d_core import Problem  # noqa: E402
from Py_LBA4D import run_lba, run_lba_strong  # noqa: E402
from Py_Mesh4D import run_mesh  # noqa: E402

PLANNERS = {"lba": run_lba, "lba_strong": run_lba_strong, "mesh": run_mesh}
ORDER = ("lba", "lba_strong", "mesh")
LABELS = {"lba": "LBA*", "lba_strong": "LBA*-strong", "mesh": "MeshA*"}
MAX_PATH_LINES = 30


def default_files(speeds):
    if speeds is None:
        return (os.path.join(ROOT, "data", "base_control_set.txt"), os.path.join(ROOT, "data", "base_mesh_info.txt"))
    return (os.path.join(ROOT, "data", f"speed_K{speeds}_control_set.txt"),
            os.path.join(ROOT, "data", f"speed_K{speeds}_mesh_info.txt"))


def load(map_path, speeds, prim_path=None, mesh_path=None, need_mesh=True):
    """Read and check all files. Raises SpeedFileError on any contract violation."""
    if speeds is not None and not (1 <= speeds <= MAX_K):
        raise SpeedFileError(f"--speeds {speeds} is not in 1..{MAX_K}")
    dp, dm = default_files(speeds)
    grid = read_map(map_path)
    cs = read_control_set(prim_path or dp, speeds)
    mesh = read_mesh_info(mesh_path or dm, cs) if need_mesh else None
    return grid, cs, mesh


def fmt_state(st):
    """(i, j, theta, v) -> "(i, j, theta, v)"; 2D states have 3 numbers."""
    return "(" + ", ".join(str(x) for x in st) + ")"


def pretty_report(args, cs, start, goal, results):
    """The --pretty text: header, comparison table, verdict, path steps. Plain text, stdlib only."""
    out = []
    K = cs.K if args.speeds is not None else None
    def state_txt(st, is_goal):
        if K is None:
            return f"i {st[0]}, j {st[1]}, heading {st[2]}"
        speed = "any" if (is_goal and st[3] == 0) else str(st[3])
        return f"i {st[0]}, j {st[1]}, heading {st[2]}, speed {speed}"
    out.append(f"Map:    {args.map}")
    out.append(f"K:      {K if K is not None else '2D mode (no speed)'}   (control set {os.path.relpath(cs.path, ROOT)})")
    out.append(f"Start:  {state_txt(start, False)}")
    out.append(f"Goal:   {state_txt(goal, True)}")
    out.append(f"w = {args.weight:g}, h-scale = {args.h_scale:g}, time limit = "
               f"{(str(args.time_limit) + ' s') if args.time_limit > 0 else 'none'}")
    out.append("")
    rows = [
        ("solved", lambda r: "yes" if r["solved"] else f"no ({r['status']})"),
        ("cost (travel time)" if K is not None else "cost (length)", lambda r: f"{r['cost']:.4f}" if r["solved"] else "-"),
        ("primitives in path", lambda r: str(r["num_prims"]) if r["solved"] else "-"),
        ("expansions", lambda r: str(r["expansions"])),
        ("generated nodes", lambda r: str(r["generated_nodes"])),
        ("checked cells", lambda r: str(r["checked_cells"])),
        ("peak OPEN size", lambda r: str(r["peak_open_size"])),
        ("search time (s)*", lambda r: f"{r['search_time_s']:.3f}"),
    ]
    names = [LABELS[n] for n, _ in results]
    cells = [[f(r) for _, r in results] for _, f in rows]
    w0 = max(len(label) for label, _ in rows)
    wc = [max(len(names[c]), *(len(cells[k][c]) for k in range(len(rows)))) for c in range(len(results))]
    out.append("  ".join([" " * w0] + [names[c].rjust(wc[c]) for c in range(len(results))]))
    out.append("  ".join(["-" * w0] + ["-" * wc[c] for c in range(len(results))]))
    for k, (label, _) in enumerate(rows):
        out.append("  ".join([label.ljust(w0)] + [cells[k][c].rjust(wc[c]) for c in range(len(results))]))
    out.append("* search time is Python, not a result (results come from the C++ build only).")
    out.append("")
    # verdict
    res = dict(results)
    solved = [r for _, r in results if r["solved"]]
    parts = []
    if len(results) > 1:
        if len(solved) == len(results):
            costs = {round(r["cost"], 6) for r in solved}
            parts.append("all costs are equal" if len(costs) == 1 else "costs are NOT equal")
        else:
            parts.append("not every planner solved it, so costs are not compared")
    m = res.get("mesh")
    if m is not None and m["checked_cells"] > 0:
        for n in ("lba", "lba_strong"):
            if n in res:
                parts.append(f"checked cells {LABELS[n]} / MeshA* = {res[n]['checked_cells'] / m['checked_cells']:.2f}x")
    if parts:
        out.append("Verdict: " + "; ".join(parts) + ".")
        out.append("")
    # path (the first solved planner; with all costs equal the paths have the same cost)
    first = next(((n, r) for n, r in results if r["solved"]), None)
    if first is None:
        out.append("Path: none found.")
    else:
        n, r = first
        path = r["path"]
        out.append(f"Path of {LABELS[n]} ({len(path)} primitives, cost {r['cost']:.4f}):")
        shown = path if len(path) <= MAX_PATH_LINES else path[:MAX_PATH_LINES - 1]
        wf = max(len(fmt_state(st["from"])) for st in path)
        wt = max(len(fmt_state(st["to"])) for st in path)
        for k, st in enumerate(shown, 1):
            out.append(f"  {k:3d}. {fmt_state(st['from']).ljust(wf)} -> {fmt_state(st['to']).ljust(wt)}"
                       f"  cost {st['cost']:.4f}")
        if len(shown) < len(path):
            out.append(f"  ... {len(path) - len(shown)} more primitives, last one ends at {fmt_state(path[-1]['to'])}")
        if K is not None:
            out.append("  (state = (i, j, heading, speed level); cost = travel time of the primitive)")
        else:
            out.append("  (state = (i, j, heading); cost = length of the primitive)")
    return "\n".join(out)


def plot_box(grid, start, goal, results, cs, margin=8):
    """Map crop (i0, j0, h, w) that holds start, goal and every path, plus a margin."""
    ii, jj = [start[0], goal[0]], [start[1], goal[1]]
    for _, r in results:
        for st in r.get("path", []):
            p = cs.prims[st["prim_id"]]
            for di, dj in p.trace:
                ii.append(st["from"][0] + di)
                jj.append(st["from"][1] + dj)
    i0, i1 = max(0, min(ii) - margin), min(grid.height - 1, max(ii) + margin)
    j0, j1 = max(0, min(jj) - margin), min(grid.width - 1, max(jj) + margin)
    return i0, j0, i1 - i0 + 1, j1 - j0 + 1


def save_plot(out_path, args, grid, cs, start, goal, results, records):
    """--plot: one panel per planner. Needs matplotlib; returns an error text or None."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return ("--plot needs matplotlib, which this Python does not have. "
                "Run with .venv/bin/python, or leave out --plot.")
    sys.path.insert(0, os.path.join(ROOT, "scripts"))
    from phase3_visualize import SPEED_COLORS, draw_search
    box = plot_box(grid, start, goal, results, cs)
    n = len(results)
    aspect = box[2] / box[3]
    panel_w = 6.5
    fig, axes = plt.subplots(1, n, figsize=(panel_w * n, panel_w * aspect + 2.0), squeeze=False)
    for ax, (name, r) in zip(axes[0], results):
        draw_search(ax, grid, cs, r.get("path", []), records[name], start, goal, show_initial=(name == "mesh"),
                    box=box, line_width=4, marker_scale=2.0)
        if r["solved"]:
            title = f"{LABELS[name]}\ncost {r['cost']:.4f}, checked cells {r['checked_cells']:,}"
        else:
            title = f"{LABELS[name]}\nnot solved ({r['status']}), checked cells {r['checked_cells']:,}"
        ax.set_title(title, fontsize=17)
        ax.set_xticks([])
        ax.set_yticks([])
    K = cs.K if args.speeds is not None else 1
    handles = [plt.Line2D([0], [0], color=SPEED_COLORS[v], lw=5, label=f"speed v = {v + 1}") for v in range(K)]
    handles.append(plt.Line2D([0], [0], color="green", marker="o", lw=0, ms=12, label="start"))
    handles.append(plt.Line2D([0], [0], color="red", marker="*", lw=0, ms=16, label="goal"))
    handles.append(plt.Line2D([0], [0], color="0.55", marker="s", lw=0, ms=14, label="explored cells (darker = more)"))
    if any(name == "mesh" for name, _ in results):
        handles.append(plt.Line2D([0], [0], color="magenta", marker="s", lw=0, ms=10, alpha=0.6,
                                  label="MeshA* initial cells"))
    fig.legend(handles=handles, loc="lower center", ncol=min(len(handles), 4 if n == 1 else 8),
               fontsize=14, frameon=False)
    goal_v = "any" if (args.speeds is not None and goal[3] == 0) else (goal[3] if args.speeds is not None else "")
    ktxt = f"K = {K}, " if args.speeds is not None else "2D, "
    sp = f", speed {start[3]}" if args.speeds is not None else ""
    gp = f", speed {goal_v}" if args.speeds is not None else ""
    fig.suptitle(f"{os.path.basename(args.map)}: {ktxt}start ({start[0]}, {start[1]}, heading {start[2]}{sp}), "
                 f"goal ({goal[0]}, {goal[1]}, heading {goal[2]}{gp}), w = {args.weight:g}, h-scale = {args.h_scale:g}",
                 fontsize=16)
    fig.tight_layout(rect=(0, 0.07 if n > 1 else 0.14, 1, 0.94))
    d = os.path.dirname(os.path.abspath(out_path))
    os.makedirs(d, exist_ok=True)
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description="Phase 3 Python 4D LBA* / LBA*-strong / MeshA*")
    ap.add_argument("--map", required=True)
    ap.add_argument("--speeds", type=int, default=None, help="K (1..4); omit for 2D mode")
    ap.add_argument("--prim", default=None, help="control set file")
    ap.add_argument("--mesh", default=None, help="mesh info file")
    ap.add_argument("--start", required=True, help='"i j theta v" (2D: "i j theta")')
    ap.add_argument("--goal", required=True, help='"i j theta v", v = 0 any speed (2D: "i j theta")')
    ap.add_argument("--planner", default="all", choices=["lba", "lba_strong", "mesh", "all"])
    ap.add_argument("--weight", type=float, default=1.0, help="w >= 1 (f = g + w h)")
    ap.add_argument("--h-scale", type=float, default=1.0, help="x in h = x d / s_K (0 = Dijkstra)")
    ap.add_argument("--time-limit", type=float, default=0.0, help="wall seconds per planner, 0 = none")
    ap.add_argument("--no-path", action="store_true", help="do not print the path list")
    ap.add_argument("--pretty", action="store_true", help="human-readable report instead of JSON")
    ap.add_argument("--plot", default=None, metavar="FILE.png", help="save a picture of the paths (needs matplotlib)")
    args = ap.parse_args(argv)

    try:
        # The cost bound of DESIGN.md 4.1 (cost <= w max(1, x / rho) C*) needs w >= 1, so smaller weights are refused.
        # Dijkstra is --h-scale 0, not --weight 0.
        if not args.weight >= 1.0 or not (0.0 <= args.h_scale <= 1.0):
            raise SpeedFileError("--weight must be >= 1 (DESIGN.md 4.1 needs w >= 1) and --h-scale must be in [0, 1]")
        planners = ORDER if args.planner == "all" else (args.planner,)
        grid, cs, mesh = load(args.map, args.speeds, args.prim, args.mesh, need_mesh="mesh" in planners)
        start = parse_state(args.start, args.speeds, "start")
        goal = parse_state(args.goal, args.speeds, "goal")
        problem_args = dict(w=args.weight, h_scale=args.h_scale, mesh=mesh, time_limit=args.time_limit)
        Problem(grid, cs, start, goal, **problem_args)   # checks start and goal once
    except (SpeedFileError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    if args.plot is not None:
        try:
            import matplotlib  # noqa: F401  (checked before the search, so no time is wasted)
        except ImportError:
            print("error: --plot needs matplotlib, which this Python does not have. "
                  "Run with .venv/bin/python, or leave out --plot.", file=sys.stderr)
            return 2

    results, records = [], {}
    for name in planners:
        # A fresh Problem per planner, so no cache is shared between planners.
        # record (the expanded cells) is only kept for --plot; it does not change the search.
        records[name] = [] if args.plot is not None else None
        res = PLANNERS[name](Problem(grid, cs, start, goal, record=records[name], **problem_args))
        res["map"] = args.map
        res["control_set"] = cs.path
        results.append((name, res))
        if args.pretty:
            continue
        out = dict(res)
        if args.no_path:
            out.pop("path")
        print(json.dumps(out, sort_keys=True))
        sys.stdout.flush()
    if args.pretty:
        print(pretty_report(args, cs, start, goal, results))
    if args.plot is not None:
        err = save_plot(args.plot, args, grid, cs, start, goal, results, records)
        if err:
            print(f"error: {err}", file=sys.stderr)
            return 2
        print(f"wrote {args.plot}", file=sys.stderr if not args.pretty else sys.stdout)
    return 0


if __name__ == "__main__":
    sys.exit(main())
