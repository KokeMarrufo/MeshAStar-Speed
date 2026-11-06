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

    for name in planners:
        # A fresh Problem per planner, so no cache is shared between planners.
        res = PLANNERS[name](Problem(grid, cs, start, goal, **problem_args))
        res["map"] = args.map
        res["control_set"] = cs.path
        if args.no_path:
            res.pop("path")
        print(json.dumps(res, sort_keys=True))
        sys.stdout.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
