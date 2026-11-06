"""
Phase 3, task 5: Student self-check of the Python planners (T7-style, small sample). Not the Tester's T7.

Instances per K (K = 1..4), seed 8710 (new seed for this check only; T7 uses 8704 and is the Tester's):
  - 15 crop instances ("crop"): instance n uses map n mod 4 of the 4 paper maps; a 64 x 64 crop with a
    uniform corner; start and goal cells uniform over the free cells of the crop (different cells);
    theta uniform in 0..15; start speed uniform in 1..K; goal speed 0 (any) for even n, uniform in 1..K
    for odd n. Generator: random.Random("8710:crop:<K>").
  - 15 short paper instances ("paper"): map n mod 4; a test index uniform among the tests of the upstream
    w = 1 res/ file that upstream LBA* solved and whose scen distance (last column of scen line t // 3) is <= 30; start and goal
    (i, j, theta) copied from that res/ file; start speed uniform in 1..K; goal speed any.
    Generator: random.Random("8710:paper:<K>"). Labyrinth: only tests 0..10142 (complete ones, DESIGN 7.1).
  - 2 unsolvable instances ("ring"): a 32 x 32 empty map with a closed square ring of obstacles
    (1 cell thick, inner side 9) around the goal (walled goal) or around the start (start pocket);
    random.Random("8710:ring:<K>") for the free cell and headings.
Runs per instance (all planners in one worker, one after the other):
  w = 1, h-scale 0.99: lba, lba_strong, mesh   (the proved-optimal setting, DESIGN.md 1.4)
  w = 1, h-scale 1.0:  lba, mesh               (the paper's h)
  instances 0..4 of each kind: w = 2 and w = 5 at h-scale 1.0 (lba, mesh), and w = 2 at 0.99 (mesh)
Paper instances are limited to upstream-solved ones because an unsolvable paper instance makes Python search
the whole 512 x 512 x 16 K state space (a first run without this filter did not finish in 30 minutes with
4 workers); unsolvable cases are still covered by unsolvable crops and the rings. Each planner run has a
120 s wall time limit; timeouts are counted in the summary.
Every solved path is checked with path_check4d.check_path.
Pass rules (DESIGN.md 4.1, T7): at w = 1, h-scale 0.99 all three costs equal within 1e-5 relative;
at h-scale 1.0 the cost is <= 1.00672 C* (1 + 1e-5), C* = the 0.99 cost; for w > 1 the cost is
<= w max(1, x / 0.99333) C* (1 + 1e-5); ring instances: no planner solves them.

Runtime hygiene (review_4 change 2): per-run limit TIME_LIMIT, total --budget (default 3600 s), each instance is
written to the csv as soon as it finishes, and a rerun skips instances already in the csv (resume).

Usage: .venv/bin/python scripts/phase3_selfcheck.py [--workers 4] [--per-kind 15] [--budget 3600]
Writes results/phase3_selfcheck.csv, results/phase3_selfcheck_instances.csv and
results/phase3_selfcheck_summary.txt. Runtimes are wall times with --workers parallel processes.
"""

import argparse
import csv
import os
import random
import statistics
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
VIS = os.path.join(ROOT, "tools", "Search Visualization")
sys.path.insert(0, VIS)

from speed4d_io import GridMap, read_control_set, read_map, read_mesh_info  # noqa: E402
from search4d_core import Problem  # noqa: E402
from Py_LBA4D import run_lba, run_lba_strong  # noqa: E402
from Py_Mesh4D import run_mesh  # noqa: E402
from path_check4d import check_path  # noqa: E402

MAPS = ["AR0304SR", "ht_0_hightown", "Moscow_0_512", "Labyrinth"]
LABYRINTH_COMPLETE = 10143     # tests 0..10142 (DESIGN.md 7.1, B-002)
SEED = 8710
REL = 1e-5
INV_RHO = 1.00672              # 1 / rho, rounded up (DESIGN.md 4.1)
RHO = 0.99333
TIME_LIMIT = 120.0             # safety net per planner run (wall seconds); a timeout is recorded
FUNCS = {"lba": run_lba, "lba_strong": run_lba_strong, "mesh": run_mesh}

_cache = {}


def files(K):
    if K not in _cache:
        cs = read_control_set(os.path.join(ROOT, "data", f"speed_K{K}_control_set.txt"), K)
        mi = read_mesh_info(os.path.join(ROOT, "data", f"speed_K{K}_mesh_info.txt"), cs)
        _cache[K] = (cs, mi)
    return _cache[K]


_maps = {}


def get_map(name):
    if name not in _maps:
        _maps[name] = read_map(os.path.join(ROOT, "maps", f"{name}.map"))
    return _maps[name]


def read_res_tests(name):
    """(test index -> (start3, goal3)) from the upstream w = 1 res/ file."""
    path = os.path.join(ROOT, "res", f"{name}_base_mesh_info_base_control_set_w1_R0_A0.txt")
    tests = {}
    t = None
    s = None
    algo = None
    with open(path) as f:
        for line in f:
            if line.startswith("=== Test "):
                t = int(line.split()[2])
            elif line.startswith("Start:"):
                s = tuple(int(x) for x in line.split()[1:4])
            elif line.startswith("Goal:"):
                g = tuple(int(x) for x in line.split()[1:4])
            elif line.startswith("Algorithm:"):
                algo = line.split(":", 1)[1].strip()
            elif line.startswith("result (solved") and algo == "LBA*" and line.split(":")[1].split()[0] == "1":
                tests[t] = (s, g)      # keep only tests that upstream LBA* solved
    return tests


def read_scen_dist(name):
    with open(os.path.join(ROOT, "maps", f"{name}.map.scen")) as f:
        lines = f.read().split("\n")[1:]
    return [float(l.split("\t")[8]) for l in lines if l.strip()]


def make_instances(K, per_kind):
    inst = []
    # ---- crops ----
    rng = random.Random(f"{SEED}:crop:{K}")
    for n in range(per_kind):
        name = MAPS[n % 4]
        g = get_map(name)
        while True:
            i0 = rng.randrange(0, g.height - 64 + 1)
            j0 = rng.randrange(0, g.width - 64 + 1)
            crop = g.crop(i0, j0, 64, 64)
            free = [(i, j) for i in range(64) for j in range(64) if crop.is_free(i, j)]
            if len(free) >= 2:
                break
        s, t = rng.sample(free, 2)
        th_s, th_g = rng.randrange(16), rng.randrange(16)
        v_s = rng.randint(1, K)
        v_g = 0 if n % 2 == 0 else rng.randint(1, K)
        inst.append({"K": K, "kind": "crop", "n": n, "map": name, "crop": f"{i0} {j0} 64 64", "test": "",
                     "start": (s[0], s[1], th_s, v_s), "goal": (t[0], t[1], th_g, v_g)})
    # ---- short paper instances ----
    rng = random.Random(f"{SEED}:paper:{K}")
    for n in range(per_kind):
        name = MAPS[n % 4]
        tests = read_res_tests(name)
        dist = read_scen_dist(name)
        ok = sorted(t for t in tests if t // 3 < len(dist) and dist[t // 3] <= 30
                    and (name != "Labyrinth" or t < LABYRINTH_COMPLETE))
        t = rng.choice(ok)
        s3, g3 = tests[t]
        inst.append({"K": K, "kind": "paper", "n": n, "map": name, "crop": "", "test": t,
                     "start": s3 + (rng.randint(1, K),), "goal": g3 + (0,)})
    # ---- unsolvable rings on a 32 x 32 empty map ----
    rng = random.Random(f"{SEED}:ring:{K}")
    for n, which in enumerate(("walled_goal", "start_pocket")):
        c = (16, 16)
        o = (rng.randrange(0, 6), rng.randrange(0, 32))   # a cell outside the ring (rows 0..5)
        s, t = (o, c) if which == "walled_goal" else (c, o)
        inst.append({"K": K, "kind": "ring", "n": n, "map": which, "crop": "", "test": "",
                     "start": (s[0], s[1], rng.randrange(16), rng.randint(1, K)),
                     "goal": (t[0], t[1], rng.randrange(16), 0)})
    return inst


def ring_map(center):
    rows = [[False] * 32 for _ in range(32)]
    ci, cj = center
    for d in range(-5, 6):
        for (i, j) in ((ci - 5, cj + d), (ci + 5, cj + d), (ci + d, cj - 5), (ci + d, cj + 5)):
            rows[i][j] = True
    return GridMap(rows, "ring32")


def grid_of(inst):
    if inst["kind"] == "ring":
        return ring_map((16, 16))
    g = get_map(inst["map"])
    if inst["kind"] == "crop":
        i0, j0, h, w = (int(x) for x in inst["crop"].split())
        return g.crop(i0, j0, h, w)
    return g


def runs_for(inst):
    r = [(1.0, 0.99, "lba"), (1.0, 0.99, "lba_strong"), (1.0, 0.99, "mesh"), (1.0, 1.0, "lba"), (1.0, 1.0, "mesh")]
    if inst["n"] < 5 and inst["kind"] != "ring":
        r += [(2.0, 1.0, "lba"), (2.0, 1.0, "mesh"), (5.0, 1.0, "lba"), (5.0, 1.0, "mesh"), (2.0, 0.99, "mesh")]
    return r


def work(inst):
    K = inst["K"]
    cs, mi = files(K)
    grid = grid_of(inst)
    rows = []
    for (w, x, name) in runs_for(inst):
        p = Problem(grid, cs, inst["start"], inst["goal"], w=w, h_scale=x, mesh=mi, time_limit=TIME_LIMIT)
        r = FUNCS[name](p)
        valid = ""
        if r["solved"]:
            valid = int(not check_path(grid, cs, inst["start"], inst["goal"], r["path"], r["cost"]))
        rows.append({"K": K, "kind": inst["kind"], "n": inst["n"], "map": inst["map"], "weight": w, "h_scale": x,
                     "planner": name, "status": r["status"], "solved": r["solved"], "cost": repr(r["cost"]),
                     "num_prims": r["num_prims"], "path_valid": valid, "expansions": r["expansions"],
                     "checked_cells": r["checked_cells"], "generated_nodes": r["generated_nodes"],
                     "heuristic_calls_noninitial": r["heuristic_calls_noninitial"],
                     "finals_entries_scanned": r["finals_entries_scanned"], "direct_jumps": r["direct_jumps"],
                     "search_time_s": r["search_time_s"]})
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--per-kind", type=int, default=15)
    ap.add_argument("--K", type=int, nargs="*", default=[1, 2, 3, 4])
    ap.add_argument("--budget", type=float, default=3600.0, help="total wall seconds; then no new instance starts")
    args = ap.parse_args()
    t_all = time.perf_counter()
    insts = [i for K in args.K for i in make_instances(K, args.per_kind)]
    with open(os.path.join(ROOT, "results", "phase3_selfcheck_instances.csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["K", "kind", "n", "map", "crop_i0_j0_h_w", "res_test_index", "start", "goal", "seed"])
        for i in insts:
            wr.writerow([i["K"], i["kind"], i["n"], i["map"], i["crop"], i["test"], " ".join(map(str, i["start"])),
                         " ".join(map(str, i["goal"])), SEED])
    out_path = os.path.join(ROOT, "results", "phase3_selfcheck.csv")
    old = read_rows(out_path)                     # resume: instances already in the csv are skipped
    done = {(r["K"], r["kind"], r["n"]) for r in old}
    todo = [i for i in insts if (i["K"], i["kind"], i["n"]) not in done]
    f = open(out_path, "w", newline="")
    wr = csv.DictWriter(f, fieldnames=ROW_FIELDS)
    wr.writeheader()
    for r in old:
        wr.writerow(r)
    f.flush()
    skipped = 0
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        futs = [ex.submit(work, i) for i in todo]
        for fut in as_completed(futs):
            res = fut.result()
            for r in res:                          # incremental output: write as soon as an instance is done
                wr.writerow(r)
            f.flush()
            print(f"done K={res[0]['K']} {res[0]['kind']} {res[0]['n']} "
                  f"({', '.join(r['planner'] + ':' + str(r['search_time_s']) for r in res[:3])})", flush=True)
            if time.perf_counter() - t_all > args.budget:
                skipped = sum(1 for x in futs if x.cancel())   # not-started instances are dropped
    f.close()
    rows = read_rows(out_path)
    summarize(rows, args, time.perf_counter() - t_all, skipped)


ROW_FIELDS = ["K", "kind", "n", "map", "weight", "h_scale", "planner", "status", "solved", "cost", "num_prims",
              "path_valid", "expansions", "checked_cells", "generated_nodes", "heuristic_calls_noninitial",
              "finals_entries_scanned", "direct_jumps", "search_time_s"]
INT_FIELDS = ("K", "n", "solved", "num_prims", "expansions", "checked_cells", "generated_nodes",
              "heuristic_calls_noninitial", "finals_entries_scanned", "direct_jumps")


def read_rows(path):
    """Read the csv back with numbers as numbers (cost stays the repr text)."""
    if not os.path.exists(path):
        return []
    with open(path) as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k in INT_FIELDS:
            r[k] = int(r[k])
        for k in ("weight", "h_scale", "search_time_s"):
            r[k] = float(r[k])
        r["path_valid"] = int(r["path_valid"]) if r["path_valid"] != "" else ""
    return rows


def summarize(rows, args, wall, skipped=0):
    out = [f"Phase 3 self-check, seed {SEED}, {time.strftime('%Y-%m-%d')}",
           f"command: .venv/bin/python scripts/phase3_selfcheck.py --workers {args.workers} --per-kind {args.per_kind}"
           f" --K {' '.join(map(str, args.K))}",
           f"total wall time {wall:.1f} s with {args.workers} worker processes (this invocation; rows already in the csv "
           f"are kept, resume); data: results/phase3_selfcheck.csv",
           f"per-run time limit {TIME_LIMIT:g} s; instances not started because of the budget ({args.budget:g} s): {skipped}",
           "Python runtimes below are for sizing test runs only; they are never reported as results (DESIGN.md 13).", ""]
    by = {}
    for r in rows:
        by[(r["K"], r["kind"], r["n"], r["weight"], r["h_scale"], r["planner"])] = r
    for K in args.K:
        keys = sorted({(k[1], k[2]) for k in by if k[0] == K})
        n_inst = len(keys)
        solved_all = equal = flag_same = 0
        c1_equal = 0
        worst1 = 1.0
        bound_ok = bound_n = 0
        worst_w = {}
        ring_ok = ring_n = 0
        invalid = sum(1 for r in rows if r["K"] == K and r["path_valid"] == 0)
        timeouts = sum(1 for r in rows if r["K"] == K and r["status"] == "timeout")
        for (kind, n) in keys:
            get = lambda w, x, p: by.get((K, kind, n, w, x, p))  # noqa: E731
            base = [get(1.0, 0.99, p) for p in ("lba", "lba_strong", "mesh")]
            flags = {b["solved"] for b in base} | {get(1.0, 1.0, p)["solved"] for p in ("lba", "mesh")}
            flag_same += int(len(flags) == 1)
            if kind == "ring":
                ring_n += 1
                ring_ok += int(flags == {0})
            if all(b["solved"] for b in base):
                solved_all += 1
                cs_ = [float(b["cost"]) for b in base]
                cstar = cs_[0]
                equal += int(max(cs_) - min(cs_) <= REL * cstar)
                for p in ("lba", "mesh"):
                    c1 = float(get(1.0, 1.0, p)["cost"])
                    worst1 = max(worst1, c1 / cstar)
                    c1_equal += int(abs(c1 - cstar) <= REL * cstar)
                for w in (2.0, 5.0):
                    for x in (1.0, 0.99):
                        for p in ("lba", "mesh"):
                            r = get(w, x, p)
                            if r is None or not r["solved"]:
                                continue
                            # DESIGN.md 4.1: w C* for x <= rho, w x 1.00672 x C* for x = 1.0
                            bound = w * (INV_RHO if x > RHO else 1.0) * cstar
                            bound_n += 1
                            ratio = float(r["cost"]) / cstar
                            bound_ok += int(float(r["cost"]) <= bound * (1 + REL))
                            worst_w[(w, x, p)] = max(worst_w.get((w, x, p), 0.0), ratio)
        kt = [r["search_time_s"] for r in rows if r["K"] == K]
        out.append(f"K = {K}: max search time / limit {max(kt, default=0) / TIME_LIMIT:.3f}")
        out.append(f"K = {K}: {n_inst} instances ({sum(1 for k in keys if k[0] == 'crop')} crop, "
                   f"{sum(1 for k in keys if k[0] == 'paper')} paper, {ring_n} ring); timeouts {timeouts}")
        out.append(f"  same solved flag for all planners and both h-scales: {flag_same} / {n_inst}")
        out.append(f"  w = 1, h-scale 0.99: solved by all {solved_all}; LBA* = LBA*-strong = MeshA* cost "
                   f"(rel 1e-5): {equal} / {solved_all}")
        out.append(f"  w = 1, h-scale 1.0: cost equal to C* (0.99 cost) in {c1_equal} / {2 * solved_all} runs; "
                   f"worst cost / C* = {worst1:.6f} (bound 1.00672)")
        out.append(f"  w > 1: {bound_ok} / {bound_n} runs within w max(1, x / rho) C*; worst cost / C*: " +
                   ", ".join(f"w={w:g} x={x:g} {p}: {v:.4f}" for (w, x, p), v in sorted(worst_w.items())))
        out.append(f"  unsolvable rings: {ring_ok} / {ring_n} unsolved by every planner")
        out.append(f"  invalid paths (path_check4d): {invalid}")
        out.append("  search time per run (s), w = 1, h-scale 0.99, crop + paper instances: median / mean / max")
        for p in ("lba", "lba_strong", "mesh"):
            ts = [r["search_time_s"] for r in rows if r["K"] == K and r["planner"] == p and r["weight"] == 1.0
                  and r["h_scale"] == 0.99 and r["kind"] != "ring"]
            if ts:
                out.append(f"    {p:10s} {statistics.median(ts):8.3f} {statistics.mean(ts):8.3f} {max(ts):8.3f}")
        rr = [r for r in rows if r["K"] == K and r["kind"] == "ring" and r["h_scale"] == 0.99]
        if rr:
            out.append(f"    ring runs: max {max(r['search_time_s'] for r in rr):.3f} s; expansions until OPEN was empty: " +
                       ", ".join(f"{r['map']} {r['planner']} {r['expansions']}" for r in rr))
        out.append("")
    text = "\n".join(out)
    with open(os.path.join(ROOT, "results", "phase3_selfcheck_summary.txt"), "w") as f:
        f.write(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
