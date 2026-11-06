#!/usr/bin/env python3
"""Phase 0: small 2D baseline slice for MeshA*, LBA* and LazyLBA*.

How it works (plain summary):
- The upstream benchmark files in res/ (for example
  res/AR0304SR_base_mesh_info_base_control_set_w1_R0_A0.txt) list every test
  instance the paper used, with start and goal (i, j, theta).
  We read the instances from those files, so our sample uses the exact same
  start and goal headings as the paper.
- We pick a fixed, seeded random sample of test indices per map.
- For every sampled instance and every weight we call
  ./mesh_astar --mode single ... once. Single mode always runs all three
  planners (LazyLBA*, LBA*, MeshA*) on the same instance and writes one result
  file per planner. There is no CLI flag to choose the planner.
- We parse those result files and write one CSV row per
  instance x planner x weight. We also copy the upstream numbers for the same
  instance, weight and planner into extra columns, so they can be compared.

Usage (from the project root):
    python3 scripts/baseline_2d.py
Options: see --help. Defaults are the ones used for results/baseline_2d.csv.
"""

import argparse
import csv
import os
import random
import re
import subprocess
import sys
import time

PLANNERS = [("LazyLBA*", "LazyLBAstar"), ("LBA*", "LBAstar"), ("MeshA*", "MeshAstar")]


def upstream_file(map_name, w):
    # Upstream names use the C++ default float print: 1 -> "1", 2 -> "2", 1.1 -> "1.1".
    w_str = ("%g" % w)
    return os.path.join("res", "%s_base_mesh_info_base_control_set_w%s_R0_A0.txt" % (map_name, w_str))


def parse_upstream(path):
    """Return list of tests: each is dict(start, goal, algos={name: {...}})."""
    tests = []
    cur = None
    algo = None
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line.startswith("=== Test"):
                cur = {"start": None, "goal": None, "algos": {}}
                tests.append(cur)
            elif line.startswith("Start:"):
                cur["start"] = line.split(":", 1)[1].strip()
            elif line.startswith("Goal:"):
                cur["goal"] = line.split(":", 1)[1].strip()
            elif line.startswith("Algorithm:"):
                algo = line.split(":", 1)[1].strip()
                cur["algos"][algo] = {}
            elif line.startswith("result (solved, steps, cost):"):
                s, st, c = line.split(":", 1)[1].split()
                cur["algos"][algo].update(solved=int(s), steps=int(st), cost=float(c))
            elif line.startswith("number of checked cells:"):
                cur["algos"][algo]["checked"] = int(line.split(":", 1)[1])
            elif line.startswith("time in working:"):
                cur["algos"][algo]["time"] = float(line.split(":", 1)[1])
    return tests


def parse_result(path):
    """Parse one file written by SearchAlgorithm::dump_result_of_search."""
    out = {}
    pats = {
        "solved": r"Solved:\s*(\w+)",
        "expansions": r"Expansions \(Steps\):\s*(\d+)",
        "checked_cells": r"Collision Checks:\s*(\d+)",
        "search_time_s": r"Search Time \(s\):\s*([0-9.eE+-]+)",
        "total_time_s": r"Total Time \(s\):\s*([0-9.eE+-]+)",
        "path_cost": r"Path Cost:\s*([0-9.eE+-]+)",
        "path_length": r"Path Length \(m\):\s*([0-9.eE+-]+)",
        "aol": r"AOL Metric:\s*([0-9.eE+-]+|nan|-nan)",
    }
    with open(path) as f:
        txt = f.read()
    for k, p in pats.items():
        m = re.search(p, txt)
        out[k] = m.group(1) if m else ""
    out["solved"] = 1 if out["solved"] == "Yes" else 0
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--maps", nargs="+", default=["AR0304SR", "ht_0_hightown"])
    ap.add_argument("--weights", nargs="+", type=float, default=[1.0, 2.0])
    ap.add_argument("--per-map", type=int, default=20, help="instances sampled per map")
    ap.add_argument("--seed", type=int, default=8700)
    ap.add_argument("--timeout", type=float, default=120.0, help="seconds per mesh_astar call")
    ap.add_argument("--out", default="results/baseline_2d.csv")
    ap.add_argument("--raw-dir", default="results/baseline_2d_raw")
    ap.add_argument("--bin", default="./mesh_astar")
    args = ap.parse_args()

    os.makedirs(args.raw_dir, exist_ok=True)
    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)

    cols = ["map", "test_index", "start", "goal", "weight", "planner", "status", "solved",
            "total_time_s", "search_time_s", "path_cost", "path_length", "aol", "expansions",
            "checked_cells", "process_peak_rss_bytes", "process_wall_s",
            "upstream_solved", "upstream_steps", "upstream_cost", "upstream_checked_cells", "upstream_time_s"]

    t_all = time.time()
    n_rows = 0
    with open(args.out, "w", newline="") as fcsv:
        wr = csv.DictWriter(fcsv, fieldnames=cols)
        wr.writeheader()
        for map_name in args.maps:
            # Instances are identical across the upstream weight files (same seed), so use the first weight.
            base_tests = parse_upstream(upstream_file(map_name, args.weights[0]))
            rng = random.Random("%d:%s" % (args.seed, map_name))
            idxs = sorted(rng.sample(range(len(base_tests)), args.per_map))
            for w in args.weights:
                up_tests = parse_upstream(upstream_file(map_name, w))
                for ti in idxs:
                    t = base_tests[ti]
                    up = up_tests[ti] if ti < len(up_tests) else None
                    if up is not None:
                        assert up["start"] == t["start"] and up["goal"] == t["goal"], "instance mismatch"
                    prefix = os.path.join(args.raw_dir, "%s_t%d_w%g_" % (map_name, ti, w))
                    cmd = ["/usr/bin/time", "-l", args.bin, "--mode", "single",
                           "--map", "maps/%s.map" % map_name,
                           "--prim", "data/base_control_set.txt",
                           "--mesh", "data/base_mesh_info.txt",
                           "--start", t["start"], "--goal", t["goal"],
                           "--out-prefix", prefix, "--weight", "%g" % w]
                    t0 = time.time()
                    status = "ok"
                    rss = ""
                    try:
                        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                           universal_newlines=True, timeout=args.timeout)
                        m = re.search(r"(\d+)\s+maximum resident set size", p.stderr)
                        rss = m.group(1) if m else ""
                        if p.returncode != 0:
                            status = "error_rc%d" % p.returncode
                    except subprocess.TimeoutExpired:
                        status = "timeout"
                    wall = time.time() - t0
                    for name, clean in PLANNERS:
                        row = {c: "" for c in cols}
                        row.update(map=map_name, test_index=ti, start=t["start"], goal=t["goal"],
                                   weight="%g" % w, planner=name, status=status,
                                   process_peak_rss_bytes=rss, process_wall_s="%.3f" % wall)
                        rf = prefix + "result_" + clean + ".txt"
                        if status == "ok" and os.path.exists(rf):
                            row.update(parse_result(rf))
                        else:
                            row["solved"] = 0
                        if up is not None and name in up["algos"]:
                            u = up["algos"][name]
                            row.update(upstream_solved=u.get("solved", ""), upstream_steps=u.get("steps", ""),
                                       upstream_cost=u.get("cost", ""), upstream_checked_cells=u.get("checked", ""),
                                       upstream_time_s=u.get("time", ""))
                        wr.writerow(row)
                        n_rows += 1
                    fcsv.flush()
                    print("%s test %d w=%g status=%s wall=%.2fs" % (map_name, ti, w, status, wall), flush=True)
    print("rows=%d total_wall=%.1fs seed=%d" % (n_rows, time.time() - t_all, args.seed))


if __name__ == "__main__":
    sys.exit(main())
