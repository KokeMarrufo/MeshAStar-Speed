"""
path_check4d.py: independent check of a returned 4D path (helper for the Tester, DESIGN.md T8).

check_path(grid, cs, start, goal, path, reported_cost) returns a list of problems (empty list = valid):
  1. every primitive ID exists in the control set;
  2. continuity: the first primitive starts at the start state (cell, heading AND speed), and each next
     primitive starts where the previous one ended (end state = next start state, including speed);
     if the path items carry "from" / "to" states (run4d.py output), they must equal the recomputed ones;
  3. speed rule: the start and end speed of every primitive differ by at most 1;
  4. collision-free: every trace cell, shifted to the primitive's start cell, is inside the map and free;
  5. the last state is in the goal set (same cell and theta; same speed when the goal speed is fixed);
  6. the sum of the primitive costs (in double) equals the reported cost within rel_tol (1e-5, the
     float32 tolerance of DESIGN.md T7 / T8), if a cost is given.
It only uses the map and the control set, not the planners, so it does not share their bugs.

Command line: check every solved result printed by run4d.py.
  .venv/bin/python "tools/Search Visualization/run4d.py" ... > out.jsonl
  .venv/bin/python "tools/Search Visualization/path_check4d.py" out.jsonl
The map, control set and speeds are taken from each JSON line ("map", "control_set", "K"); they can be
overridden with --map / --prim / --speeds. Exit code 0 if every path is valid, 1 otherwise, 2 for bad files.
"""

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from speed4d_io import NUM_HEADINGS, SpeedFileError, read_control_set, read_map  # noqa: E402


def check_path(grid, cs, start, goal, path, reported_cost=None, rel_tol=1e-5):
    """
    start: (i, j, theta, v); goal: (i, j, theta, v_goal), v_goal = 0 means any speed.
    path: list of primitive IDs, or list of dicts with "prim_id" (and optionally "from", "to", "cost").
    """
    errors = []
    i, j = start[0], start[1]
    a = (start[3] - 1) * NUM_HEADINGS + start[2]
    total = []
    for step, item in enumerate(path):
        pid = item["prim_id"] if isinstance(item, dict) else item
        p = cs.prims.get(pid)
        if p is None:
            errors.append(f"step {step}: primitive {pid} is not in the control set")
            return errors
        state = [i, j, a % NUM_HEADINGS, a // NUM_HEADINGS + 1]
        if p.a != a:
            errors.append(f"step {step}: primitive {pid} starts at heading {p.theta} speed {p.v}, "
                          f"but the path is at heading {state[2]} speed {state[3]}")
        if abs(p.v2 - p.v) > 1:
            errors.append(f"step {step}: primitive {pid} changes speed from {p.v} to {p.v2} (more than 1)")
        for (ti, tj) in p.trace:
            if not grid.is_free(i + ti, j + tj):
                errors.append(f"step {step}: primitive {pid} at ({i}, {j}) hits cell ({i + ti}, {j + tj})")
                break
        ni, nj, na = i + p.di, j + p.dj, p.a2
        nstate = [ni, nj, na % NUM_HEADINGS, na // NUM_HEADINGS + 1]
        if isinstance(item, dict):
            if "from" in item and list(item["from"]) != state:
                errors.append(f"step {step}: listed start state {item['from']} != recomputed {state}")
            if "to" in item and list(item["to"]) != nstate:
                errors.append(f"step {step}: listed end state {item['to']} != recomputed {nstate}")
            if "cost" in item and item["cost"] != p.cost:
                errors.append(f"step {step}: listed cost {item['cost']} != file cost {p.cost}")
        total.append(p.cost)
        i, j, a = ni, nj, na
    theta, v = a % NUM_HEADINGS, a // NUM_HEADINGS + 1
    if (i, j, theta) != (goal[0], goal[1], goal[2]) or (goal[3] != 0 and v != goal[3]):
        errors.append(f"last state ({i}, {j}, {theta}, {v}) is not in the goal set {tuple(goal)}")
    if reported_cost is not None:
        s = math.fsum(total)
        if abs(s - reported_cost) > rel_tol * max(abs(s), 1e-12):
            errors.append(f"sum of primitive costs {s!r} != reported cost {reported_cost!r} (rel tol {rel_tol})")
    return errors


def main(argv=None):
    ap = argparse.ArgumentParser(description="check paths printed by run4d.py")
    ap.add_argument("results", help="file with JSON lines from run4d.py, or - for stdin")
    ap.add_argument("--map", default=None)
    ap.add_argument("--prim", default=None)
    ap.add_argument("--speeds", type=int, default=None)
    args = ap.parse_args(argv)
    f = sys.stdin if args.results == "-" else open(args.results)
    cache = {}
    bad = 0
    n = 0
    for line in f:
        line = line.strip()
        if not line:
            continue
        r = json.loads(line)
        if not r.get("solved"):
            print(f"{r.get('planner')}: not solved, nothing to check")
            continue
        mp = args.map or r["map"]
        prim = args.prim or r["control_set"]
        K = args.speeds if args.speeds is not None else r["K"]
        try:
            if (mp, prim, K) not in cache:
                # A file without header is a K = 1 file: read it in 2D mode.
                cs = read_control_set(prim, K)
                cache[(mp, prim, K)] = (read_map(mp), cs)
            grid, cs = cache[(mp, prim, K)]
        except SpeedFileError as e:
            print(f"error: {e}", file=sys.stderr)
            return 2
        path = r.get("path") or r["path_prims"]
        errs = check_path(grid, cs, r["start"], r["goal"], path, r["cost"])
        n += 1
        if errs:
            bad += 1
            print(f"{r['planner']}: INVALID path")
            for e in errs:
                print(f"  {e}")
        else:
            print(f"{r['planner']}: valid path, {len(path)} primitives, cost {r['cost']!r}")
    print(f"checked {n} paths, invalid {bad}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
