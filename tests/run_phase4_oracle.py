"""Tester's Phase 4 oracle run (review_4 required change 4, Tester part). Standard library only.

    /usr/bin/python3 tests/run_phase4_oracle.py --part cpp  [--workers 4] [--time-limit 60] [--budget 3600]
    /usr/bin/python3 tests/run_phase4_oracle.py --part dij  [--workers 5] [--dij-limit 600] [--budget 7200]
    /usr/bin/python3 tests/run_phase4_oracle.py --part summary

Instances: the 120 short paper instances of tests/tester4d_lib.make_t7_instances (seed 8704; 30 per paper map,
upstream-solved w = 1 tests with upstream cost <= 30, start speed 1, goal any speed), the same for K = 1..4.
  cpp: ./mesh_astar --speeds K --planner all (LazyLBA*, LBA*, LBA*-strong, MeshA*) at w = 1, h-scale 0.99 on all
       120 per K; on a sample (first 8 per map = 32 per K) also at (w, x) = (2, 0.99), (1, 1.0), (2, 1.0).
       Every returned path (path_prims of --stats-out) is checked with the Tester's own checker
       (tests/tester4d_lib.check_path) and the float32 sum of its primitive costs is compared with the cost.
  dij: the Tester's own Dijkstra (tests/tester4d_lib.dijkstra, double costs) on all 120 per K.
  summary: pass rules (results/tester_phase4_oracle_summary.txt):
     (a) the solved flag of every C++ planner equals the Dijkstra solved flag;
     (b) at w = 1, x = 0.99: |cost - Dijkstra| <= 1e-5 x Dijkstra for all four planners;
     (c) every path passes the checker, sum of double costs equals cost_f64 (1e-12) and the float32 sum equals
         the reported float32 cost exactly;
     (d) bound of DESIGN 4.1: cost <= w x max(1, x / 0.99333) x Dijkstra x (1 + 1e-5).
Rule 9: C++ CPU limit per planner (--time-limit) and a wall limit per process; Dijkstra wall limit per instance
(--dij-limit); total wall budget per part; one CSV line per finished task, flushed; resume (done tasks skipped).
C++ timing is not used for anything here; at most 4 C++ processes at once.
"""
import argparse
import concurrent.futures as cf
import csv
import json
import math
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tester4d_lib as L  # noqa: E402

CPP_CSV = os.path.join(L.ROOT, "results", "tester_phase4_oracle_cpp.csv")
DIJ_CSV = os.path.join(L.ROOT, "results", "tester_phase4_oracle_dijkstra.csv")
SUMMARY = os.path.join(L.ROOT, "results", "tester_phase4_oracle_summary.txt")
BIN = os.path.join(L.ROOT, "mesh_astar")
MAIN = (1.0, 0.99)
SAMPLE_SETTINGS = ((2.0, 0.99), (1.0, 1.0), (2.0, 1.0))
SAMPLE_PER_MAP = 8
PLANNERS = ("lazylba", "lba", "lba_strong", "mesh")
CPP_FIELDS = ["task", "K", "inst", "map", "start", "goal", "w", "x", "planner", "rc", "status", "solved", "cost",
              "cost_f64", "num_prims", "expansions", "checked_cells", "search_time_s", "path_ok", "f32_equal",
              "path_errors"]
DIJ_FIELDS = ["task", "K", "inst", "map", "start", "goal", "status", "cost", "closed", "wall_s"]


def instances():
    out = []
    for K in (1, 2, 3, 4):
        rank = {}
        for x in L.make_t7_instances(K):
            if x["kind"] != "paper":
                continue
            x["_rank"] = rank.get(x["map"], 0)
            rank[x["map"]] = x["_rank"] + 1
            out.append(x)
    return out


def done_tasks(path):
    if not os.path.exists(path):
        return set()
    return {r["task"] for r in csv.DictReader(open(path))}


def opener(path, fields):
    new = not os.path.exists(path)
    f = open(path, "a", newline="")
    w = csv.DictWriter(f, fieldnames=fields)
    if new:
        w.writeheader()
        f.flush()
    return f, w


def cpp_task(args):
    inst, w, x, tl = args
    K = inst["K"]
    task = "%s|%g|%g" % (inst["id"], w, x)
    tmp = tempfile.mkdtemp(prefix="t4o_")
    stats = os.path.join(tmp, "s.jsonl")
    cmd = [BIN, "--mode", "single", "--speeds", str(K), "--map", L.map_path(inst["map"]),
           "--prim", "data/speed_K%d_control_set.txt" % K, "--mesh", "data/speed_K%d_mesh_info.txt" % K,
           "--start", L.state_text(inst["start"]), "--goal", L.state_text(inst["goal"]), "--planner", "all",
           "--weight", repr(w), "--h-scale", repr(x), "--time-limit", repr(tl), "--stats-out", stats,
           "--out-prefix", "-"]
    base = dict(task=task, K=K, inst=inst["id"], map=inst["map"], start=L.state_text(inst["start"]),
                goal=L.state_text(inst["goal"]), w=w, x=x)
    try:
        p = subprocess.run(cmd, cwd=L.ROOT, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           timeout=4 * tl + 120)
        rc = p.returncode
    except subprocess.TimeoutExpired:
        return [dict(base, planner="all", rc=-9, status="killed")]
    rows = []
    js = [json.loads(ln) for ln in open(stats)] if os.path.exists(stats) else []
    os.remove(stats) if os.path.exists(stats) else None
    os.rmdir(tmp)
    by_id, _ = L.load_prims(K)
    grid = L.paper_map(inst["map"])
    for j in js:
        r = dict(base, planner=j["planner"], rc=rc, status=j["status"], solved=j["solved"], cost=repr(j["cost"]),
                 cost_f64=repr(j["cost_f64"]), num_prims=j["num_prims"], expansions=j["expansions"],
                 checked_cells=j["checked_cells"], search_time_s=j["search_time_s"])
        if j["solved"]:
            err = L.check_path(grid, by_id, K, inst["start"], inst["goal"], j["path_prims"],
                               reported_cost=j["cost"], cost_f64=j["cost_f64"])
            if len(j["path_prims"]) != j["num_prims"]:
                err.append("num_prims %d != path length %d" % (j["num_prims"], len(j["path_prims"])))
            r["path_ok"] = int(not err)
            r["f32_equal"] = int(L.f32_path_sum(by_id, j["path_prims"]) == j["cost"])
            r["path_errors"] = " | ".join(err)[:400]
        else:
            r["path_ok"] = int(j["path_prims"] == [] and j["cost"] == -1)
            r["f32_equal"] = ""
            r["path_errors"] = "" if r["path_ok"] else "unsolved but path or cost given"
        rows.append(r)
    if sorted(j["planner"] for j in js) != sorted(PLANNERS):
        rows.append(dict(base, planner="missing", rc=rc, status="missing_planner_lines"))
    return rows


def dij_task(args):
    inst, limit = args
    K = inst["K"]
    t0 = time.time()
    _, by_a = L.load_prims(K)
    cost, closed, _ = L.dijkstra(L.paper_map(inst["map"]), by_a, K, inst["start"], inst["goal"],
                                 deadline=t0 + limit)
    if cost == "timeout":
        st, cost = "timeout", ""
    elif cost is None:
        st, cost = "no_path", ""
    else:
        st, cost = "solved", repr(cost)
    return dict(task=inst["id"], K=K, inst=inst["id"], map=inst["map"], start=L.state_text(inst["start"]),
                goal=L.state_text(inst["goal"]), status=st, cost=cost, closed=closed,
                wall_s="%.2f" % (time.time() - t0))


def run_pool(ex, fn, todo, writer, f, budget, workers):
    t_start = time.time()
    it = iter(todo)
    futs = {}
    for _ in range(workers):
        nxt = next(it, None)
        if nxt is not None:
            futs[ex.submit(fn, nxt)] = nxt
    n = 0
    while futs:
        fin, _ = cf.wait(futs, return_when=cf.FIRST_COMPLETED)
        for fu in fin:
            futs.pop(fu)
            res = fu.result()
            for r in (res if isinstance(res, list) else [res]):
                writer.writerow(r)
            f.flush()
            n += 1
            if n % 20 == 0:
                print("done %d of %d (%.0f s)" % (n, len(todo), time.time() - t_start), flush=True)
            if time.time() - t_start < budget:
                nxt = next(it, None)
                if nxt is not None:
                    futs[ex.submit(fn, nxt)] = nxt
            else:
                print("budget reached; rerun to resume", flush=True)
    print("finished %d of %d tasks in %.0f s" % (n, len(todo), time.time() - t_start), flush=True)


def summary():
    dij = {r["inst"]: r for r in csv.DictReader(open(DIJ_CSV))} if os.path.exists(DIJ_CSV) else {}
    cpp = list(csv.DictReader(open(CPP_CSV))) if os.path.exists(CPP_CSV) else []
    lines = ["Tester Phase 4 oracle run (tests/run_phase4_oracle.py; seed 8704, 120 short paper instances per K)",
             "C++: ./mesh_astar --speeds K --planner all --stats-out, CPU limit 60 s per planner; "
             "Dijkstra: tests/tester4d_lib.dijkstra (double costs)", ""]
    worst_rel = 0.0
    for K in (1, 2, 3, 4):
        dk = [r for r in dij.values() if r["K"] == str(K)]
        lines.append("K = %d: Dijkstra runs %d (solved %d, no path %d, timeout %d), max closed states %s" % (
            K, len(dk), sum(r["status"] == "solved" for r in dk), sum(r["status"] == "no_path" for r in dk),
            sum(r["status"] == "timeout" for r in dk), max([int(r["closed"]) for r in dk] or [0])))
        for (w, x) in (MAIN,) + SAMPLE_SETTINGS:
            rows = [r for r in cpp if r["K"] == str(K) and float(r["w"]) == w and float(r["x"]) == x]
            bad_flag = bad_cost = bad_path = bad_f32 = bad_bound = timeouts = compared = 0
            worst_ratio = 0.0
            insts = set()
            for r in rows:
                insts.add(r["inst"])
                if r["status"] in ("timeout", "killed", "missing_planner_lines"):
                    timeouts += 1
                    continue
                d = dij.get(r["inst"])
                if d is None or d["status"] == "timeout":
                    continue
                compared += 1
                dsolved = d["status"] == "solved"
                if int(r["solved"]) != int(dsolved):
                    bad_flag += 1
                if r["path_ok"] != "1":
                    bad_path += 1
                if not dsolved or not int(r["solved"]):
                    continue
                if r["f32_equal"] != "1":
                    bad_f32 += 1
                c, dc = float(r["cost"]), float(d["cost"])
                ratio = c / dc
                worst_ratio = max(worst_ratio, ratio)
                if (w, x) == MAIN:
                    rel = abs(c - dc) / dc
                    worst_rel = max(worst_rel, rel)
                    if rel > 1e-5:
                        bad_cost += 1
                if c > w * max(1.0, x / L.RHO) * dc * (1 + 1e-5):
                    bad_bound += 1
            lines.append("  w = %g, x = %.2f: instances %d, planner rows %d, compared %d; solved flag differs %d; "
                         "cost != Dijkstra (1e-5) %s; bad paths %d; float32 sum != cost %d; bound broken %d "
                         "(bound %.5f, worst cost / Dijkstra %.6f); C++ timeouts %d" % (
                             w, x, len(insts), len(rows), compared, bad_flag,
                             bad_cost if (w, x) == MAIN else "n/a", bad_path, bad_f32, bad_bound,
                             w * max(1.0, x / L.RHO), worst_ratio, timeouts))
    paths = [r for r in cpp if r.get("solved") == "1"]
    lines.append("")
    lines.append("solved C++ paths checked with the Tester's checker: %d, valid %d" % (
        len(paths), sum(r["path_ok"] == "1" for r in paths)))
    lines.append("largest relative difference to Dijkstra at w = 1, x = 0.99: %.3g" % worst_rel)
    tl = [float(r["search_time_s"]) for r in cpp if r.get("search_time_s")]
    lines.append("max C++ search time %.4f s (limit 60 s CPU)" % (max(tl) if tl else 0.0))
    dw = [float(r["wall_s"]) for r in dij.values()]
    lines.append("max Dijkstra wall time %.1f s (limit 600 s)" % (max(dw) if dw else 0.0))
    open(SUMMARY, "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--part", choices=("cpp", "dij", "summary"), required=True)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--time-limit", type=float, default=60.0)
    ap.add_argument("--dij-limit", type=float, default=600.0)
    ap.add_argument("--budget", type=float, default=3600.0)
    a = ap.parse_args()
    if a.part == "summary":
        summary()
        return 0
    inst = instances()
    if a.part == "cpp":
        if a.workers > 4:
            sys.exit("at most 4 C++ workers")
        done = done_tasks(CPP_CSV)
        todo = []
        for x in inst:
            for (w, hs) in (MAIN,) + (SAMPLE_SETTINGS if x["_rank"] < SAMPLE_PER_MAP else ()):
                if "%s|%g|%g" % (x["id"], w, hs) not in done:
                    todo.append((x, w, hs, a.time_limit))
        f, wr = opener(CPP_CSV, CPP_FIELDS)
        print("C++ tasks: %d (done before %d)" % (len(todo), len(done)), flush=True)
        with cf.ThreadPoolExecutor(max_workers=a.workers) as ex:
            run_pool(ex, cpp_task, todo, wr, f, a.budget, a.workers)
    else:
        done = done_tasks(DIJ_CSV)
        todo = [(x, a.dij_limit) for x in inst if x["id"] not in done]
        todo.sort(key=lambda t: -t[0]["K"])  # long ones first
        f, wr = opener(DIJ_CSV, DIJ_FIELDS)
        print("Dijkstra tasks: %d (done before %d)" % (len(todo), len(done)), flush=True)
        with cf.ProcessPoolExecutor(max_workers=a.workers) as ex:
            run_pool(ex, dij_task, todo, wr, f, a.budget, a.workers)
    f.close()
    summary()
    return 0


if __name__ == "__main__":
    sys.exit(main())
