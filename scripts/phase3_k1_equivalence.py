"""
Phase 3, task 3: K = 1 equivalence of the 4D Python planners.

Instances: every (instance, weight) row of results/baseline_2d.csv (the Phase 0 C++ baseline: 40 paper
instances, 20 per map on AR0304SR and ht_0_hightown, sampled with seed 8700, w in {1, 2}). No new random
numbers are drawn here; the instance list and its seed come from results/baseline_2d_meta.txt.

Checks, per instance and planner:
  A. 4D Python with K = 1 (--speeds 1, data/speed_K1_* files, start speed 1, goal speed 0 = any) against
     the C++ baseline: solved flag, cost printed with 6 significant digits like the C++ result file,
     expansions, checked cells, and the primitive ID sequence (from results/baseline_2d_raw/).
     LBA* and LBA*-strong are compared with the C++ LBA* row, MeshA* with the C++ MeshA* row.
     (LBA*-strong is a new planner, so for it only solved, cost, expansions and path must match, and
     its checked cells must be <= LBA*'s.)
  B. 2D mode (no --speeds, data/base_* files, 3-integer states) on the same rows: must give the same
     JSON counters as A (the K = 1 files are byte-identical to the base files, DESIGN.md 12).
  C. Upstream Python tools/Search Visualization/Py_LBA.py and Py_Mesh.py (unchanged, need numpy, so
     this script must run with .venv/bin/python), w = 1 only (they have no weight), on the rows whose
     C++ LBA* expansions are <= --upstream-max-exp (they are slow). Only solved and cost are compared:
     they break ties with Python's heapq and use a different successor loop (Py_Mesh ignores CLOSED in
     h and has no direct jump), so their counters are not comparable. The cost is read without
     changing their files: the module's heapq is replaced by a thin wrapper that remembers the g of the
     last popped node, which is the goal node when run() returns True.

Runtime hygiene (review_4 change 2): every planner run has a wall time limit (--run-limit, default 600 s; the
upstream planners run in a child process that is stopped at the limit); no new row starts after --budget seconds
(default 3600); each row is written to the csv as soon as it finishes; on a rerun, rows already in the csv are
skipped (resume). A timed-out run is never counted as a match; the summary prints timeouts and max time / limit.

Usage: .venv/bin/python scripts/phase3_k1_equivalence.py [--upstream-max-exp 70000] [--run-limit 600] [--budget 3600]
Writes results/phase3_k1_equivalence.csv and results/phase3_k1_equivalence_summary.txt.
"""

import argparse
import csv
import heapq
import json
import multiprocessing as mp
import os
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
VIS = os.path.join(ROOT, "tools", "Search Visualization")
sys.path.insert(0, VIS)

from run4d import load  # noqa: E402
from search4d_core import Problem  # noqa: E402
from Py_LBA4D import run_lba, run_lba_strong  # noqa: E402
from Py_Mesh4D import run_mesh  # noqa: E402

CSV_IN = os.path.join(ROOT, "results", "baseline_2d.csv")
RAW = os.path.join(ROOT, "results", "baseline_2d_raw")
OUT = os.path.join(ROOT, "results", "phase3_k1_equivalence.csv")
SUMMARY = os.path.join(ROOT, "results", "phase3_k1_equivalence_summary.txt")
CPP_NAME = {"lba": "LBA*", "lba_strong": "LBA*", "mesh": "MeshA*"}
RAW_NAME = {"LBA*": "LBAstar", "MeshA*": "MeshAstar"}
COUNTERS = ("solved", "cost", "expansions", "checked_cells", "generated_nodes", "finals_entries_scanned",
            "direct_jumps", "path_prims")


def cpp_rows():
    rows = {}
    with open(CSV_IN) as f:
        for r in csv.DictReader(f):
            rows[(r["map"], int(r["test_index"]), float(r["weight"]), r["planner"])] = r
    return rows


def raw_path(mapname, t, w, planner):
    path = os.path.join(RAW, f"{mapname}_t{t}_w{int(w)}_result_{RAW_NAME[planner]}.txt")
    with open(path) as f:
        lines = f.read().split("\n")
    k = lines.index("Primitive Sequence (IDs):")
    return [int(x) for x in lines[k + 1].split()]


def cpp_cost_text(x):
    """The C++ result file prints the float cost with the default ostream precision (6 significant digits)."""
    return "%g" % x


# ---------------- upstream Python harness (check C) ----------------

class HeapSpy:
    """Stands in for the heapq module inside Py_LBA / Py_Mesh; remembers the last popped g."""

    def __init__(self, kind):
        self.kind = kind
        self.last_g = None
        self.pops = 0

    def heappush(self, h, item):
        heapq.heappush(h, item)

    def heappop(self, h):
        item = heapq.heappop(h)
        self.pops += 1
        # Py_LBA pushes (f, SearchNode); Py_Mesh pushes (f, g, type, i, j).
        self.last_g = item[1].g if self.kind == "lba" else item[1]
        return item


def _upstream_child(mapname, start, goal, kind, queue):
    """Runs ONE upstream planner (kind = "lba" or "mesh") in a child process and sends back its result."""
    sys.path.insert(0, os.path.join(ROOT, "tools", "common"))
    sys.path.insert(0, VIS)
    import Py_LBA
    import Py_Mesh
    from KC_structs import ControlSet, DiscreteState, Theta
    from KC_searching import Map
    theta = Theta()
    cs = ControlSet(theta).load_primitives(os.path.join(ROOT, "data", "base_control_set.txt"))
    with open(os.path.join(ROOT, "maps", f"{mapname}.map")) as f:
        task_map = Map().convert_string_to_cells(f.read())
    if kind == "lba":
        module, planner = Py_LBA, Py_LBA.VisualizableLBA(task_map, cs, theta)
    else:
        mi = Py_Mesh.MeshInfo(os.path.join(ROOT, "data", "base_mesh_info.txt"), cs)
        module, planner = Py_Mesh, Py_Mesh.VisualizableMesh(task_map, mi, cs, theta)
    spy = HeapSpy(kind)
    module.heapq = spy          # only inside this child process; the file on disk is not changed
    t0 = time.perf_counter()
    found = planner.run(DiscreteState(*start), DiscreteState(*goal))
    queue.put((1 if found else 0, float(spy.last_g) if found else -1.0, time.perf_counter() - t0))


def run_upstream(mapname, start, goal, limit):
    """
    Upstream Py_LBA and Py_Mesh have no time limit, so each one runs in its own process that is
    stopped after `limit` wall seconds. Returns {kind: (status, solved, cost, seconds)}.
    """
    out = {}
    ctx = mp.get_context("spawn")
    for kind in ("lba", "mesh"):
        q = ctx.Queue()
        proc = ctx.Process(target=_upstream_child, args=(mapname, start, goal, kind, q))
        t0 = time.perf_counter()
        proc.start()
        proc.join(limit)
        if proc.is_alive():
            proc.terminate()
            proc.join()
            out[kind] = ("timeout", "", "", round(time.perf_counter() - t0, 3))
        else:
            solved, cost, dt = q.get()
            out[kind] = ("solved" if solved else "no_path", solved, cost, round(dt, 3))
    return out


def load_done(path):
    """Resume: rows already in the output file (old rows without the new columns get them filled in)."""
    if not os.path.exists(path):
        return []
    with open(path) as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        if not r.get("py_status"):
            # rows from the first run (no time limit then): status follows from the solved flag
            r["py_status"] = "solved" if r["py_solved"] == "1" else "no_path"
            r["time_limit_s"] = "none"
        if r.get("upy_status") is None or (r.get("upy_status") == "" and r.get("upy_solved") not in ("", None)):
            r["upy_status"] = "" if r.get("upy_solved") in ("", None) else ("solved" if r["upy_solved"] == "1" else "no_path")
    return rows


FIELDS = ["map", "test_index", "weight", "planner", "cpp_planner", "time_limit_s", "py_status", "py_solved",
          "cpp_solved", "py_cost", "py_cost_6g", "cpp_cost", "py_expansions", "cpp_expansions", "py_checked_cells",
          "cpp_checked_cells", "py_time_s", "cpp_time_s", "solved_match", "cost_match", "expansions_match",
          "checked_match", "path_match", "mode2d_same", "upy_status", "upy_solved", "upy_cost", "upy_time_s",
          "upy_rel_diff", "upy_match"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--upstream-max-exp", type=int, default=70000,
                    help="run the upstream Python planners only if C++ LBA* expansions <= this (w = 1)")
    ap.add_argument("--max-exp", type=int, default=10 ** 9, help="skip rows whose C++ LBA* expansions are larger")
    ap.add_argument("--mode2d-max-exp", type=int, default=100000,
                    help="run check B (2D mode) only if C++ LBA* expansions <= this (it repeats the same search)")
    ap.add_argument("--run-limit", type=float, default=600.0, help="wall seconds per planner run (also upstream)")
    ap.add_argument("--budget", type=float, default=3600.0, help="total wall seconds; no new row starts after it")
    ap.add_argument("--out", default=OUT)
    args = ap.parse_args()

    cpp = cpp_rows()
    keys = sorted({(m, t, w) for (m, t, w, p) in cpp}, key=lambda k: (k[2], k[0], k[1]))
    old = load_done(args.out)
    done = {}
    for r in old:
        done.setdefault((r["map"], int(r["test_index"]), float(r["weight"])), set()).add(r["planner"])
    old = [r for r in old if len(done[(r["map"], int(r["test_index"]), float(r["weight"]))]) == 3]
    done = {k for k, v in done.items() if len(v) == 3}
    # Rewrite the file in the current format (incremental output from here on: one flush per row).
    f = open(args.out, "w", newline="")
    wr = csv.DictWriter(f, fieldnames=FIELDS, restval="")
    wr.writeheader()
    for r in old:
        wr.writerow({k: r.get(k, "") for k in FIELDS})
    f.flush()

    files = {}
    t_all = time.perf_counter()
    stopped_by_budget = []
    for (m, t, w) in keys:
        base = cpp[(m, t, w, "LBA*")]
        if int(base["expansions"]) > args.max_exp or (m, t, w) in done:
            continue
        if time.perf_counter() - t_all > args.budget:
            stopped_by_budget.append((m, t, w))
            continue
        start3 = [int(x) for x in base["start"].split()]
        goal3 = [int(x) for x in base["goal"].split()]
        if m not in files:
            mp_ = os.path.join(ROOT, "maps", f"{m}.map")
            files[m] = (load(mp_, 1), load(mp_, None))
        (g4, cs4, mesh4), (g2, cs2, mesh2) = files[m]
        res4, res2 = {}, {}
        lim = args.run_limit
        for name, fn in (("lba", run_lba), ("lba_strong", run_lba_strong), ("mesh", run_mesh)):
            res4[name] = fn(Problem(g4, cs4, tuple(start3 + [1]), tuple(goal3 + [0]), w=w, mesh=mesh4, time_limit=lim))
            if int(base["expansions"]) <= args.mode2d_max_exp:
                res2[name] = fn(Problem(g2, cs2, tuple(start3 + [1]), tuple(goal3 + [0]), w=w, mesh=mesh2, time_limit=lim))
        up = None
        if w == 1.0 and int(base["expansions"]) <= args.upstream_max_exp:
            up = run_upstream(m, start3, goal3, lim)
        for name in ("lba", "lba_strong", "mesh"):
            r = res4[name]
            c = cpp[(m, t, w, CPP_NAME[name])]
            timed_out = r["status"] == "timeout"
            row = {
                "map": m, "test_index": t, "weight": w, "planner": name, "cpp_planner": CPP_NAME[name],
                "time_limit_s": lim, "py_status": r["status"],
                "py_solved": r["solved"], "cpp_solved": int(c["solved"]),
                "py_cost": repr(r["cost"]), "py_cost_6g": cpp_cost_text(r["cost"]) if r["solved"] else "-1",
                "cpp_cost": c["path_cost"],
                "py_expansions": r["expansions"], "cpp_expansions": int(c["expansions"]),
                "py_checked_cells": r["checked_cells"], "cpp_checked_cells": int(c["checked_cells"]),
                "py_time_s": r["search_time_s"], "cpp_time_s": c["search_time_s"],
            }
            if timed_out:
                # A timed-out run is NOT compared and NOT counted as a match.
                for k in ("solved_match", "cost_match", "expansions_match", "checked_match", "path_match", "mode2d_same"):
                    row[k] = ""
            else:
                row["solved_match"] = int(row["py_solved"] == row["cpp_solved"])
                row["cost_match"] = int(row["py_cost_6g"] == c["path_cost"])
                row["expansions_match"] = int(row["py_expansions"] == row["cpp_expansions"])
                if name == "lba_strong":
                    row["checked_match"] = int(res4["lba"]["status"] != "timeout"
                                               and r["checked_cells"] <= res4["lba"]["checked_cells"])
                else:
                    row["checked_match"] = int(row["py_checked_cells"] == row["cpp_checked_cells"])
                row["path_match"] = int(r["path_prims"] == raw_path(m, t, w, CPP_NAME[name]))
                r2 = res2.get(name)
                row["mode2d_same"] = (int(all(r[k] == r2[k] for k in COUNTERS))
                                      if r2 is not None and r2["status"] != "timeout" else "")
            if up is not None and name in up:
                ust, us, uc, ut = up[name]
                row["upy_status"], row["upy_time_s"] = ust, ut
                if ust == "timeout" or timed_out:
                    row["upy_solved"] = us
                    row["upy_cost"] = uc
                    row["upy_rel_diff"] = row["upy_match"] = ""
                else:
                    rel = abs(uc - r["cost_f64"]) / max(1e-12, abs(r["cost_f64"])) if (us and r["solved"]) else 0.0
                    row["upy_solved"], row["upy_cost"] = us, repr(uc)
                    row["upy_rel_diff"] = "%.3g" % rel
                    row["upy_match"] = int(us == r["solved"] and rel <= 1e-5)
            wr.writerow({k: row.get(k, "") for k in FIELDS})
            f.flush()
            print(json.dumps(row), flush=True)
    f.close()
    write_summary(args, keys, time.perf_counter() - t_all, stopped_by_budget)


def write_summary(args, keys, wall, stopped_by_budget):
    with open(args.out) as f:
        rows = list(csv.DictReader(f))
    have = {(r["map"], int(r["test_index"]), float(r["weight"])) for r in rows}
    missing = [k for k in keys if k not in have]
    lines = [f"Phase 3 K = 1 equivalence, {time.strftime('%Y-%m-%d')}",
             "command: .venv/bin/python scripts/phase3_k1_equivalence.py "
             f"--upstream-max-exp {args.upstream_max_exp} --mode2d-max-exp {args.mode2d_max_exp} "
             f"--run-limit {args.run_limit:g} --budget {args.budget:g}"
             + (f" --max-exp {args.max_exp}" if args.max_exp < 10 ** 9 else ""),
             "instances: rows of results/baseline_2d.csv (seed 8700, see results/baseline_2d_meta.txt)",
             "resume: rows already in the csv are kept and skipped; rows with time_limit_s = none come from the first "
             "run (no limit, stopped by hand after about 100 minutes, raw log results/phase3_k1_equivalence_run.log)",
             f"this invocation: {wall:.1f} s wall",
             f"(instance, weight) pairs in the csv: {len(have)} of {len(keys)}"
             + (f"; missing: {', '.join(f'{m} {t} w={w:g}' for m, t, w in missing)}" if missing else ""),
             (f"not started because of the budget: {len(stopped_by_budget)}" if stopped_by_budget else
              "budget not reached"), ""]
    for name in ("lba", "lba_strong", "mesh"):
        rs = [r for r in rows if r["planner"] == name]
        ok = [r for r in rs if r["py_status"] != "timeout"]
        tos = [r for r in rs if r["py_status"] == "timeout"]
        lim_rows = [r for r in rs if r["time_limit_s"] not in ("", "none")]
        ratio = max((float(r["py_time_s"]) / float(r["time_limit_s"]) for r in lim_rows), default=None)
        m2 = [r for r in ok if r["mode2d_same"] != ""]

        def cnt(k):
            return sum(int(r[k]) for r in ok if r[k] != "")
        lines.append(f"{name} vs C++ {CPP_NAME[name]}: rows {len(rs)}, timeouts {len(tos)}"
                     + (f" ({', '.join(r['map'] + ' ' + r['test_index'] + ' w=' + r['weight'] for r in tos)})" if tos else "")
                     + (f", max time / limit {ratio:.3f}" if ratio is not None else "")
                     + f"; compared {len(ok)}: solved equal {cnt('solved_match')}, cost equal (6 digits) {cnt('cost_match')}, "
                     f"expansions equal {cnt('expansions_match')}, checked cells "
                     f"{'<= LBA*' if name == 'lba_strong' else 'equal'} {cnt('checked_match')}, path equal {cnt('path_match')}, "
                     f"2D mode identical {sum(int(r['mode2d_same']) for r in m2)} of {len(m2)} run")
        up = [r for r in rs if r["upy_status"] not in ("", None)]
        if up:
            uto = [r for r in up if r["upy_status"] == "timeout"]
            lines.append(f"  upstream Python ({'Py_Mesh' if name == 'mesh' else 'Py_LBA'}, w = 1): rows {len(up)}, "
                         f"timeouts {len(uto)}, solved and cost (rel 1e-5) equal "
                         f"{sum(int(r['upy_match']) for r in up if r['upy_match'] != '')}")
    summary = SUMMARY if os.path.abspath(args.out) == os.path.abspath(OUT) else args.out + ".summary.txt"
    with open(summary, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
