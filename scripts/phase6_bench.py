#!/usr/bin/env python3
"""Phase 6 benchmark slice (docs/ITERATIONS.md).

One fixed, small slice of the Phase 5 grid, used for the baseline and for every Phase 6 iteration:
  8 instances (2 per paper map, taken from the Phase 5 N1 sample, no random numbers),
  K = 1, 2, 3, 4, w = 1, h-scale = 0.99 (the RQ1 exact optimal setting),
  one planner per process, interleaved repeats (rep is the outer loop).

Rule 9 of CLAUDE.md: per-run CPU time limit, a total time budget, one CSV row per run written at once,
and resume (rows already in the CSV are skipped).

Usage:
  /usr/bin/python3 scripts/phase6_bench.py --label baseline --binary phase6_bins/mesh_astar_baseline \
      --planners mesh,lba_strong --reps 3
  /usr/bin/python3 scripts/phase6_bench.py --label iter1 --opt finals --reps 3
Interleaved mode (the one used for the decisions, docs/ITERATIONS.md): every configuration runs back to back
on the same instance and K inside each repeat, so slow drift of the machine load hits all of them alike:
  /usr/bin/python3 scripts/phase6_bench.py --out interleaved --reps 4 \
      --config "baseline|phase6_bins/mesh_astar_baseline||mesh,lba_strong" \
      --config "none|phase6_bins/mesh_astar_phase6||mesh" --config "iter1|phase6_bins/mesh_astar_phase6|finals|mesh" ...
"""
import argparse
import csv
import json
import os
import subprocess
import sys
import tempfile
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

# (map, Phase 5 test id, stratum, start "i j theta v", goal "i j theta v"); from results/phase5_timing.csv
INSTANCES = [
    ("AR0304SR", 1604, 2, "276 401 0 1", "126 306 6 0"),
    ("AR0304SR", 2810, 3, "451 246 4 1", "226 354 0 0"),
    ("ht_0_hightown", 1665, 2, "171 263 3 1", "362 271 11 0"),
    ("ht_0_hightown", 2614, 3, "284 327 13 1", "155 73 8 0"),
    ("Moscow_0_512", 2057, 2, "482 240 1 1", "249 314 9 0"),
    ("Moscow_0_512", 4956, 4, "89 499 15 1", "472 10 3 0"),
    ("Labyrinth", 3061, 2, "686 394 11 1", "807 753 13 0"),
    ("Labyrinth", 4519, 2, "572 271 2 1", "334 753 8 0"),
]
KS = (4, 3, 2, 1)
W = 1.0
X = 0.99
TIME_LIMIT = 120.0  # CPU seconds per planner run
MEM_MB = 6144.0     # same memory budget as Phase 5

STATS_KEYS = ("status", "cost", "cost_f64", "num_prims", "expansions", "generated_nodes", "peak_open_size",
              "checked_cells", "closed_count", "closed_count_initial", "closed_count_noninitial",
              "heuristic_calls_noninitial", "finals_entries_scanned", "finals_entries_invalid", "direct_jumps",
              "pruned_successors", "prune_finals_scanned", "jump_finals_scanned", "corridor_skips",
              "search_time_s", "wall_time_s", "setup_time_s", "peak_rss_bytes", "bitset_bytes",
              "closed_set_bytes", "peak_live_nodes", "search_memory_bytes", "mem_estimate_end_bytes")
FIELDS = (["label", "opt", "map", "test", "stratum", "K", "planner", "rep", "rc", "process_wall_s", "loadavg_1m",
           "started"] + list(STATS_KEYS) + ["path_prims"])


def key_of(row):
    return (row["label"], row["map"], str(row["test"]), str(row["K"]), row["planner"], str(row["rep"]))


def run_one(binary, opt, inst, K, planner):
    m, test, stratum, start, goal = inst
    fd, stats = tempfile.mkstemp(prefix="p6_", suffix=".jsonl")
    os.close(fd)
    cmd = [binary, "--mode", "single", "--speeds", str(K), "--map", os.path.join(ROOT, "maps", m + ".map"),
           "--start", start, "--goal", goal, "--planner", planner, "--weight", repr(W), "--h-scale", repr(X),
           "--time-limit", repr(TIME_LIMIT), "--mem-limit-mb", repr(MEM_MB), "--stats-out", stats,
           "--out-prefix", "-"]
    if opt:
        cmd += ["--opt", opt]
    t0 = time.time()
    try:
        p = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                           universal_newlines=True, timeout=3 * TIME_LIMIT + 30)
        rc = p.returncode
        err = p.stderr
    except subprocess.TimeoutExpired:
        rc, err = -9, "wall timeout"
    wall = time.time() - t0
    js = {}
    try:
        with open(stats) as f:
            line = f.readline().strip()
            if line:
                js = json.loads(line)
    finally:
        os.remove(stats)
    if rc != 0 and not js:
        sys.stderr.write("run failed rc=%d: %s\n%s\n" % (rc, " ".join(cmd), err))
    return rc, wall, js


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", default="")
    ap.add_argument("--out", default="", help="CSV name results/phase6_<out>.csv (default: the label)")
    ap.add_argument("--config", action="append", default=[],
                    help="label|binary|opt|planners, repeatable; interleaved inside each instance")
    ap.add_argument("--binary", default=os.path.join(ROOT, "mesh_astar"))
    ap.add_argument("--opt", default="")
    ap.add_argument("--planners", default="mesh")
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--budget-min", type=float, default=30.0, help="total wall budget for this call")
    a = ap.parse_args()
    if a.config:
        configs = []
        for c in a.config:
            lab, binary, opt, pls = c.split("|")
            configs.append((lab, os.path.join(ROOT, binary), opt, [p for p in pls.split(",") if p]))
    else:
        configs = [(a.label, a.binary, a.opt, [p for p in a.planners.split(",") if p])]
    out = os.path.join(ROOT, "results", "phase6_%s.csv" % (a.out or a.label))
    done = set()
    if os.path.exists(out):
        with open(out) as f:
            for r in csv.DictReader(f):
                done.add(key_of(r))
    new = not os.path.exists(out)
    f = open(out, "a", newline="")
    wr = csv.DictWriter(f, fieldnames=FIELDS)
    if new:
        wr.writeheader()
        f.flush()
    t_start = time.time()
    n = 0
    for rep in range(1, a.reps + 1):
        for K in KS:
            for inst in INSTANCES:
              for (lab, binary, opt, planners) in configs:
                for pl in planners:
                    row = {"label": lab, "opt": opt, "map": inst[0], "test": inst[1], "stratum": inst[2],
                           "K": K, "planner": pl, "rep": rep}
                    if key_of(row) in done:
                        continue
                    if time.time() - t_start > 60.0 * a.budget_min:
                        print("budget reached, stopping (rerun the same command to resume)")
                        f.close()
                        return 1
                    row["loadavg_1m"] = "%.2f" % os.getloadavg()[0]
                    row["started"] = time.strftime("%Y-%m-%d %H:%M:%S")
                    rc, wall, js = run_one(binary, opt, inst, K, pl)
                    row["rc"] = rc
                    row["process_wall_s"] = "%.6f" % wall
                    for k in STATS_KEYS:
                        row[k] = js.get(k, "")
                    row["path_prims"] = " ".join(str(v) for v in js.get("path_prims", []))
                    wr.writerow(row)
                    f.flush()
                    n += 1
                    print("%s rep %d K %d %s %s: %s %.3fs cost %s" % (lab, rep, K, inst[0], pl, row["status"],
                                                                   float(row["search_time_s"] or -1), row["cost"]))
                    sys.stdout.flush()
    f.close()
    print("done, %d new rows in %.1f s -> %s" % (n, time.time() - t_start, out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
