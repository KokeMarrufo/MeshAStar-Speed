"""Tester's slow T7 runner (Phase 3, Python prototype). Standard library only.

    /usr/bin/python3 tests/run_t7.py [--workers 6] [--time-limit 120] [--K 1 2 3 4]

What it does, per K = 1..4 (instances from tests/tester4d_lib.make_t7_instances, seed 8704, Tester's own
generator; they are also written to tests/data/tester_phase3_t7_instances.csv):
  - 112 crop instances (64 x 64 crops of the 4 paper maps, random speeds, half with a fixed goal speed)
    and 120 short paper instances (upstream-solved w = 1 tests with upstream cost <= 30, start speed 1,
    goal any speed, the same instances for every K);
  - run4d.py --planner all at w = 1, --h-scale 0.99, with --time-limit per planner;
  - on a subset (5 crops + 5 paper instances per map = 40 per K): w = 1.1, 2, 5 at h-scale 0.99, and
    w = 1, 2 at h-scale 1.0 (bound check of DESIGN.md 4.1);
  - the Tester's own Dijkstra (tests/tester4d_lib.dijkstra, double costs) on 7 crops per map (28 per K);
  - every returned path is checked with the Tester's own checker (tests/tester4d_lib.check_path).
Output: results/tester_phase3_t7.csv (one row per instance, setting and planner) and
results/tester_phase3_t7_summary.txt. tests/test_phase3_t7.py reads the CSV and applies the pass rules.
"""

import argparse
import csv
import multiprocessing as mp
import os
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tester4d_lib as L  # noqa: E402

OUT_CSV = os.path.join(L.ROOT, "results", "tester_phase3_t7.csv")
OUT_SUM = os.path.join(L.ROOT, "results", "tester_phase3_t7_summary.txt")
INST_CSV = os.path.join(HERE, "data", "tester_phase3_t7_instances.csv")

MAIN = (1.0, 0.99)
EXTRA = ((1.1, 0.99), (2.0, 0.99), (5.0, 0.99), (1.0, 1.0), (2.0, 1.0))
FIELDS = ["K", "inst", "kind", "map", "i0", "j0", "start", "goal", "ref_cost", "w", "x", "planner", "rc", "status",
          "solved", "cost", "cost_f64", "num_prims", "expansions", "checked_cells", "generated_nodes",
          "heuristic_calls_initial", "heuristic_calls_noninitial", "finals_entries_scanned",
          "finals_entries_invalid", "direct_jumps", "direct_jump_cells_checked", "closed_count",
          "closed_count_initial", "closed_count_noninitial", "search_time_s", "path_ok", "f32_sum_equal",
          "path_errors", "wall_s"]
COUNTERS = FIELDS[FIELDS.index("expansions"):FIELDS.index("search_time_s") + 1]


def in_subset(inst, n_per_map):
    """First n instances of each kind per map (instance IDs end in the per-map index or test number)."""
    return inst["_rank"] < n_per_map


def base_row(inst, w, x, planner):
    return dict(K=inst["K"], inst=inst["id"], kind=inst["kind"], map=inst["map"], i0=inst["i0"], j0=inst["j0"],
                start=L.state_text(inst["start"]), goal=L.state_text(inst["goal"]), ref_cost=inst["ref_cost"],
                w=w, x=x, planner=planner)


def task(args):
    kind, inst, w, x, tl, tmpdir = args
    t0 = time.time()
    K = inst["K"]
    if kind == "dijkstra":
        g = L.instance_grid(inst)
        _, by_a = L.load_prims(K)
        c, n, _ = L.dijkstra(g, by_a, K, inst["start"], inst["goal"])
        r = base_row(inst, 1.0, 0.0, "tester_dijkstra")
        r.update(rc=0, status="solved" if c is not None else "no_path", solved=1 if c is not None else 0,
                 cost=repr(c) if c is not None else -1, closed_count=n, wall_s=round(time.time() - t0, 3))
        return [r]
    mpath = L.instance_map_file(inst, tmpdir)
    try:
        rc, out, err = L.run4d(mpath, K, inst["start"], inst["goal"], "all", w, x, tl, timeout=3 * tl + 120)
    except Exception as e:  # subprocess timeout: count as timeout of all planners
        rc, out, err = -1, [], repr(e)
    rows = []
    if rc != 0 or len(out) != 3:
        r = base_row(inst, w, x, "ALL")
        r.update(rc=rc, status="error" if rc not in (-1,) else "timeout", path_errors=err.strip()[-300:],
                 wall_s=round(time.time() - t0, 3))
        return [r]
    g = L.instance_grid(inst)
    by_id, _ = L.load_prims(K)
    for res in out:
        r = base_row(inst, w, x, res["planner"])
        r.update(rc=rc, status=res["status"], solved=res["solved"], cost=repr(res["cost"]),
                 cost_f64=repr(res["cost_f64"]), num_prims=res["num_prims"], wall_s=round(time.time() - t0, 3))
        for k in COUNTERS:
            r[k] = res.get(k, "MISSING")
        if res["solved"]:
            e = L.check_path(g, by_id, K, inst["start"], inst["goal"], res["path"], res["cost"], res["cost_f64"])
            r["path_ok"] = 0 if e else 1
            r["path_errors"] = " | ".join(e)[:300]
            r["f32_sum_equal"] = 1 if L.f32_path_sum(by_id, res["path"]) == res["cost"] else 0
        rows.append(r)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--time-limit", type=float, default=120.0)
    ap.add_argument("--K", type=int, nargs="+", default=[4, 3, 2, 1])
    args = ap.parse_args()
    t_start = time.time()
    tmpdir = tempfile.mkdtemp(prefix="tester_t7_")
    tasks = []
    all_inst = []
    for K in args.K:
        insts = L.make_t7_instances(K)
        rank = {}
        for inst in insts:
            key = (inst["kind"], inst["map"])
            inst["_rank"] = rank.get(key, 0)
            rank[key] = inst["_rank"] + 1
            L.instance_map_file(inst, tmpdir)  # write crops once, before the workers start
        all_inst += insts
        for inst in insts:
            tasks.append(("run", inst, MAIN[0], MAIN[1], args.time_limit, tmpdir))
        for inst in insts:
            if in_subset(inst, 5):
                for (w, x) in EXTRA:
                    tasks.append(("run", inst, w, x, args.time_limit, tmpdir))
            if inst["kind"] == "crop" and in_subset(inst, 7):
                tasks.append(("dijkstra", inst, 1.0, 0.0, 0, tmpdir))
    os.makedirs(os.path.dirname(INST_CSV), exist_ok=True)
    with open(INST_CSV, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["seed", "K", "inst", "kind", "map", "i0", "j0", "start", "goal", "ref_cost"])
        for i in all_inst:
            wr.writerow([L.SEED, i["K"], i["id"], i["kind"], i["map"], i["i0"], i["j0"], L.state_text(i["start"]),
                         L.state_text(i["goal"]), i["ref_cost"]])
    print("tasks: %d, workers %d, time limit %.0f s per planner" % (len(tasks), args.workers, args.time_limit),
          flush=True)
    rows = []
    with mp.Pool(args.workers) as pool:
        for n, rs in enumerate(pool.imap_unordered(task, tasks, chunksize=1)):
            rows += rs
            if (n + 1) % 100 == 0:
                print("  %d / %d done, %.0f s" % (n + 1, len(tasks), time.time() - t_start), flush=True)
    rows.sort(key=lambda r: (-int(r["K"]), r["inst"], float(r["w"]), float(r["x"]), r["planner"]))
    with open(OUT_CSV, "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=FIELDS)
        wr.writeheader()
        for r in rows:
            wr.writerow({k: r.get(k, "") for k in FIELDS})
    wall = time.time() - t_start
    lines = ["Tester T7 run (tests/run_t7.py), seed %d, workers %d, time limit %.0f s per planner, wall %.0f s"
             % (L.SEED, args.workers, args.time_limit, wall)]
    for K in sorted(args.K):
        main_rows = [r for r in rows if int(r["K"]) == K and float(r["w"]) == 1.0 and float(r["x"]) == 0.99
                     and r["planner"] != "tester_dijkstra"]
        insts = sorted(set(r["inst"] for r in main_rows))
        to = sorted(set(r["inst"] for r in main_rows if r["status"] in ("timeout", "error")))
        solved = sorted(set(r["inst"] for r in main_rows if r["planner"] == "mesh" and str(r["solved"]) == "1"))
        lines.append("K = %d: instances %d, timed out or error %d %s, counted %d, solved (MeshA*) %d"
                     % (K, len(insts), len(to), to, len(insts) - len(to), len(solved)))
    with open(OUT_SUM, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
