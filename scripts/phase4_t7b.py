#!/usr/bin/env python3
"""Phase 4, test T7b (DESIGN.md 10.1) and review_4 required change 4 (C++ side).

Three parts, each with a per-run limit, a total budget, an incremental CSV and resume (CLAUDE.md rule 9):

  --part tester   C++ against the Python prototype numbers already in results/tester_phase3_t7.csv
                  (the Tester's Phase 3 T7 run: 232 instances per K, w = 1 and h-scale 0.99, plus a subset
                  at w = 1.1, 2, 5 and h-scale 1.0). For every (instance, w, x) the C++ binary runs
                  --planner all and every counter that the CSV has must be equal (status, solved, float32 cost,
                  number of primitives, expansions, checked cells, generated nodes, heuristic calls, Finals
                  entries, direct jumps, closed counts). The Tester's own Dijkstra cost (double) is used as an
                  independent cost check of C++ (relative 1e-5). LazyLBA* (C++ only) is checked against LBA*.
  --part fresh    A bounded subset run fresh in BOTH languages now: per K and map the first 2 crop and the
                  first 2 paper instances of the T7 list, plus the first long instance (see --part long) of
                  every map and K. All counters of both sides are compared, including peak OPEN size, the
                  primitive sequence and the extra Finals counters. Python has a wall limit per planner; a
                  Python timeout is reported and that row is not compared.
  --part long     review_4 change 4: longer paper instances, C++ only: LBA*, LBA*-strong and MeshA* at w = 1,
                  h-scale 0.99, start speed 1, goal any speed, K = 1..4, the top bucket quartile (stratum 4) of
                  DESIGN.md 7.2 (draw "8700:<map>:4", N / 4 = 50 for N = 200), the first --per-map in draw
                  order, for all 4 paper maps. Pass rule: same solved flag, costs equal within 1e-5 relative.
                  Also checked: cost(K) <= cost(K - 1) (every K - 1 path is still allowed at K, DESIGN.md 7.2).

Usage (from the project root):
    /usr/bin/python3 scripts/phase4_t7b.py --part tester  [--workers 4] [--time-limit 60]  [--budget 3600]
    /usr/bin/python3 scripts/phase4_t7b.py --part fresh   [--workers 4] [--py-limit 300]   [--budget 7200]
    /usr/bin/python3 scripts/phase4_t7b.py --part long    [--workers 4] [--time-limit 600] [--budget 14400]
    /usr/bin/python3 scripts/phase4_t7b.py --part long_retry [--workers 4] [--time-limit 1800] [--budget 7200]
                  (reruns only the part-long runs that hit the limit, with a larger limit)
    /usr/bin/python3 scripts/phase4_t7b.py --part summary   (rewrites the summary from the three CSVs)
Outputs: results/phase4_t7b_{tester,fresh,long}.csv, results/phase4_t7b_summary.txt, results/phase4_t7b_long_instances.csv
Seeds: instances from tests/data/tester_phase3_t7_instances.csv (seed 8704, Tester) and the DESIGN.md 7.2 draw (seed 8700).
"""

import argparse
import csv
import json
import os
import statistics
import sys
import tempfile
import threading

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import phase4_lib as L  # noqa: E402

sys.path.insert(0, L.SV_DIR)
from speed4d_io import read_map  # noqa: E402

REL = 1e-5
TESTER_CSV = os.path.join(L.ROOT, "results", "tester_phase3_t7.csv")
T7_INST = os.path.join(L.ROOT, "tests", "data", "tester_phase3_t7_instances.csv")
OUT = {p: os.path.join(L.ROOT, "results", "phase4_t7b_%s.csv" % p) for p in ("tester", "fresh", "long", "long_retry")}
SUMMARY = os.path.join(L.ROOT, "results", "phase4_t7b_summary.txt")
LONG_INST = os.path.join(L.ROOT, "results", "phase4_t7b_long_instances.csv")
CROP = 64
# Counters that the Tester CSV has (the Python run4d output names).
TESTER_FIELDS = ("status", "solved", "num_prims", "expansions", "checked_cells", "generated_nodes",
                 "heuristic_calls_initial", "heuristic_calls_noninitial", "finals_entries_scanned",
                 "finals_entries_invalid", "direct_jumps", "direct_jump_cells_checked", "closed_count",
                 "closed_count_initial", "closed_count_noninitial")
PL3 = ("lba", "lba_strong", "mesh")


def rel_eq(a, b, tol=REL):
    return abs(a - b) <= tol * max(abs(a), abs(b), 1e-12)


def parse_state(t):
    return tuple(int(v) for v in t.split())


_maps = {}
_tmp = tempfile.mkdtemp(prefix="p4_t7b_")
_map_lock = threading.Lock()


def instance_map(kind, name, i0, j0):
    """Path of the map for an instance: the paper map, or a 64 x 64 crop written once to a temp dir
    (same crop as tests/tester4d_lib.crop: rows i0..i0+63, columns j0..j0+63)."""
    if kind != "crop":
        return os.path.join(L.ROOT, "maps", name + ".map")
    p = os.path.join(_tmp, "%s_%s_%s.map" % (name, i0, j0))
    with _map_lock:
        return _write_crop(p, name, i0, j0)


def _write_crop(p, name, i0, j0):
    if not os.path.exists(p):
        if name not in _maps:
            _maps[name] = read_map(os.path.join(L.ROOT, "maps", name + ".map"))
        txt = _maps[name].crop(int(i0), int(j0), CROP, CROP).to_map_text()
        tmpp = p + ".tmp%d" % os.getpid()
        with open(tmpp, "w") as f:
            f.write(txt)
        os.replace(tmpp, p)
    return p


# ----------------------------------------------------------------------------------------------
# part tester
# ----------------------------------------------------------------------------------------------

def load_tester_groups():
    groups = {}
    dij = {}
    with open(TESTER_CSV, newline="") as f:
        for r in csv.DictReader(f):
            if r["planner"] == "tester_dijkstra":
                dij[(r["K"], r["inst"])] = r
                continue
            k = (r["K"], r["inst"], r["w"], r["x"])
            groups.setdefault(k, {"meta": r, "py": {}})["py"][r["planner"]] = r
    return groups, dij


def part_tester(args, log):
    groups, dij = load_tester_groups()
    fields = ["K", "inst", "kind", "map", "w", "x", "planner", "rc", "time_limit", "cpp_status", "py_status",
              "cpp_cost", "py_cost", "cost_equal", "counters_equal", "mismatch", "dijkstra_cost", "dijkstra_ok",
              "lazylba_cost_equal", "cpp_search_time_s"] + ["cpp_" + f for f in TESTER_FIELDS[2:]]
    out = L.IncrementalCSV(OUT["tester"], fields, ["K", "inst", "w", "x", "planner"])
    tasks = [((k[0], k[1], k[2], k[3], "lba"), k) for k in sorted(groups)]

    def task(k):
        g = groups[k]
        m = g["meta"]
        mp = instance_map(m["kind"], m["map"], m["i0"], m["j0"])
        rc, res, err, wall = L.run_cpp_4d(mp, int(m["K"]), parse_state(m["start"]), parse_state(m["goal"]), "all",
                                         float(m["w"]), float(m["x"]), args.time_limit)
        d = dij.get((m["K"], m["inst"]))
        rows = []
        for pl in PL3:
            py = g["py"].get(pl)
            c = res.get(pl, {})
            row = dict(K=m["K"], inst=m["inst"], kind=m["kind"], map=m["map"], w=m["w"], x=m["x"], planner=pl, rc=rc,
                       time_limit=args.time_limit, cpp_status=c.get("status", "missing"),
                       py_status=py["status"] if py else "missing", cpp_cost=c.get("cost", ""),
                       py_cost=py["cost"] if py else "", cpp_search_time_s=c.get("search_time_s", ""))
            for f in TESTER_FIELDS[2:]:
                row["cpp_" + f] = c.get(f, "")
            mism = []
            if py is None or not c:
                mism.append("missing")
            else:
                for f in TESTER_FIELDS:
                    if str(c.get(f)) != str(py[f]):
                        mism.append(f)
                cost_eq = float(c["cost"]) == float(py["cost"])
                row["cost_equal"] = int(cost_eq)
                if not cost_eq:
                    mism.append("cost")
            row["counters_equal"] = int(not mism)
            row["mismatch"] = ";".join(mism)
            if d is not None and float(m["w"]) == 1.0 and float(m["x"]) == 0.99 and c:
                row["dijkstra_cost"] = d["cost"]
                if d["solved"] == "1" and c.get("solved") == 1:
                    row["dijkstra_ok"] = int(rel_eq(float(c["cost"]), float(d["cost"])))
                else:
                    row["dijkstra_ok"] = int(str(d["solved"]) == str(c.get("solved")))
            if pl == "lba" and "lazylba" in res and c:
                z = res["lazylba"]
                row["lazylba_cost_equal"] = int(z["solved"] == c["solved"] and
                                                (not c["solved"] or rel_eq(z["cost"], c["cost"])))
            rows.append(row)
        return rows

    L.run_batch(tasks, task, out, workers=args.workers, budget_s=args.budget, log=log)


# ----------------------------------------------------------------------------------------------
# long instances
# ----------------------------------------------------------------------------------------------

def long_instances(per_map):
    """Top bucket quartile (stratum 4) of DESIGN.md 7.2, first per_map in draw order, for every map."""
    rows = []
    for name in L.PAPER_MAPS:
        cuts, draw = L.phase5_stratum_draw(name, 4)
        for rank, d in enumerate(draw[:per_map]):
            rows.append(dict(map=name, rank=rank, test=d["test"], bucket=d["bucket"], q3=cuts[2],
                             start=L.state_text(d["start"] + (1,)), goal=L.state_text(d["goal"] + (0,)),
                             upstream_cost=d["upstream_cost"]))
    return rows


def write_long_instances(rows):
    with open(LONG_INST, "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)


def part_long(args, log):
    insts = long_instances(args.per_map)
    write_long_instances(insts)
    fields = ["map", "rank", "test", "bucket", "K", "planner", "start", "goal", "w", "x", "time_limit", "rc", "status",
              "solved", "cost", "num_prims", "expansions", "checked_cells", "generated_nodes", "search_time_s",
              "wall_s", "upstream_cost"]
    out = L.IncrementalCSV(OUT["long"], fields, ["map", "test", "K", "planner"])
    # Order: all maps and instances at K = 1 first, then K = 2, ... so a budget stop leaves complete low K.
    tasks = [((d["map"], d["test"], K, pl), (d, K, pl)) for K in (1, 2, 3, 4) for d in insts for pl in PL3]

    def task(a):
        d, K, pl = a
        rc, res, err, wall = L.run_cpp_4d(os.path.join(L.ROOT, "maps", d["map"] + ".map"), K, parse_state(d["start"]),
                                         parse_state(d["goal"]), pl, 1.0, 0.99, args.time_limit)
        c = res.get(pl, {})
        return [dict(map=d["map"], rank=d["rank"], test=d["test"], bucket=d["bucket"], K=K, planner=pl,
                     start=d["start"], goal=d["goal"], w=1.0, x=0.99, time_limit=args.time_limit, rc=rc,
                     status=c.get("status", "killed" if rc == -9 else "missing"), solved=c.get("solved", ""),
                     cost=c.get("cost", ""), num_prims=c.get("num_prims", ""), expansions=c.get("expansions", ""),
                     checked_cells=c.get("checked_cells", ""), generated_nodes=c.get("generated_nodes", ""),
                     search_time_s=c.get("search_time_s", ""), wall_s=round(wall, 3), upstream_cost=d["upstream_cost"])]

    L.run_batch(tasks, task, out, workers=args.workers, budget_s=args.budget, log=log)


def part_long_retry(args, log):
    """Rerun only the planner runs of part long that hit the CPU limit, once, with a larger limit (--time-limit).
    Same command otherwise. Rows go to results/phase4_t7b_long_retry.csv; the summary uses them in place of the
    timed-out rows and says so."""
    lg = read_csv(OUT["long"])
    todo = [r for r in lg if r["status"] in ("timeout", "killed")]
    fields = ["map", "rank", "test", "bucket", "K", "planner", "start", "goal", "w", "x", "time_limit", "rc", "status",
              "solved", "cost", "num_prims", "expansions", "checked_cells", "generated_nodes", "search_time_s",
              "wall_s", "upstream_cost"]
    out = L.IncrementalCSV(OUT["long_retry"], fields, ["map", "test", "K", "planner"])
    tasks = [((r["map"], r["test"], r["K"], r["planner"]), r) for r in todo]

    def task(r):
        K, pl = int(r["K"]), r["planner"]
        rc, res, err, wall = L.run_cpp_4d(os.path.join(L.ROOT, "maps", r["map"] + ".map"), K, parse_state(r["start"]),
                                         parse_state(r["goal"]), pl, 1.0, 0.99, args.time_limit)
        c = res.get(pl, {})
        row = dict(r)
        row.update(time_limit=args.time_limit, rc=rc, status=c.get("status", "killed" if rc == -9 else "missing"),
                   solved=c.get("solved", ""), cost=c.get("cost", ""), num_prims=c.get("num_prims", ""),
                   expansions=c.get("expansions", ""), checked_cells=c.get("checked_cells", ""),
                   generated_nodes=c.get("generated_nodes", ""), search_time_s=c.get("search_time_s", ""),
                   wall_s=round(wall, 3))
        return [row]

    L.run_batch(tasks, task, out, workers=args.workers, budget_s=args.budget, log=log)


# ----------------------------------------------------------------------------------------------
# part fresh
# ----------------------------------------------------------------------------------------------

def fresh_instances():
    """First 2 crop and first 2 paper instances per (K, map) of the T7 list, w = 1, x = 0.99, plus the first long
    instance of every (map, K)."""
    out = []
    count = {}
    with open(T7_INST, newline="") as f:
        for r in csv.DictReader(f):
            k = (r["K"], r["map"], r["kind"])
            count[k] = count.get(k, 0) + 1
            if count[k] <= 2:
                out.append(dict(set="t7", K=int(r["K"]), inst=r["inst"], kind=r["kind"], map=r["map"], i0=r["i0"],
                                j0=r["j0"], start=r["start"], goal=r["goal"]))
    for d in long_instances(1):
        for K in (1, 2, 3, 4):
            out.append(dict(set="long", K=K, inst="K%d_long_%s_t%d" % (K, d["map"], d["test"]), kind="paper",
                            map=d["map"], i0="", j0="", start=d["start"], goal=d["goal"]))
    return out


def part_fresh(args, log):
    insts = fresh_instances()
    fields = ["set", "K", "inst", "kind", "map", "planner", "py_limit", "cpp_limit", "py_rc", "cpp_rc", "py_status",
              "cpp_status", "compared", "all_equal", "mismatch", "cpp_cost", "py_cost", "cpp_path", "py_path",
              "cpp_search_time_s"] + ["cpp_" + c for c in L.COUNTERS] + ["py_" + c for c in L.COUNTERS]
    out = L.IncrementalCSV(OUT["fresh"], fields, ["inst", "planner"])
    tasks = [((d["inst"], "lba"), d) for d in insts]

    def task(d):
        mp = instance_map(d["kind"], d["map"], d["i0"], d["j0"])
        st, gl = parse_state(d["start"]), parse_state(d["goal"])
        crc, cres, _, _ = L.run_cpp_4d(mp, d["K"], st, gl, "all", 1.0, 0.99, args.time_limit)
        prc, pres, _, _ = L.run_py_4d(mp, d["K"], st, gl, "all", 1.0, 0.99, args.py_limit)
        rows = []
        for pl in PL3:
            c, p = cres.get(pl, {}), pres.get(pl, {})
            row = dict(set=d["set"], K=d["K"], inst=d["inst"], kind=d["kind"], map=d["map"], planner=pl,
                       py_limit=args.py_limit, cpp_limit=args.time_limit, py_rc=prc, cpp_rc=crc,
                       py_status=p.get("status", "killed" if prc == -9 else "missing"),
                       cpp_status=c.get("status", "missing"), cpp_cost=c.get("cost", ""), py_cost=p.get("cost", ""),
                       cpp_path=" ".join(str(v) for v in c.get("path_prims", [])),
                       py_path=" ".join(str(v) for v in p.get("path_prims", [])),
                       cpp_search_time_s=c.get("search_time_s", ""))
            for f in L.COUNTERS:
                row["cpp_" + f] = c.get(f, "")
                row["py_" + f] = p.get(f, "")
            compared = bool(c) and bool(p) and p.get("status") != "timeout" and c.get("status") != "timeout"
            row["compared"] = int(compared)
            mism = []
            if compared:
                for f in ("status", "solved", "num_prims", "path_prims") + L.COUNTERS:
                    if c.get(f) != p.get(f):
                        mism.append(f)
                if float(c["cost"]) != float(p["cost"]):
                    mism.append("cost")
            row["mismatch"] = ";".join(mism)
            row["all_equal"] = int(compared and not mism)
            rows.append(row)
        return rows

    L.run_batch(tasks, task, out, workers=args.workers, budget_s=args.budget, log=log)


# ----------------------------------------------------------------------------------------------
# summary
# ----------------------------------------------------------------------------------------------

def read_csv(p):
    if not os.path.exists(p):
        return []
    with open(p, newline="") as f:
        return list(csv.DictReader(f))


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def summary(args):
    L_ = ["Phase 4 T7b: C++ against the Python prototype, and C++ on longer paper instances (review_4 change 4)",
          "script: scripts/phase4_t7b.py; data: results/phase4_t7b_tester.csv, _fresh.csv, _long.csv; "
          "long instance list: results/phase4_t7b_long_instances.csv", ""]
    # tester part
    t = read_csv(OUT["tester"])
    if t:
        L_.append("Part 1 (tester): C++ --planner all against the Python numbers in results/tester_phase3_t7.csv")
        lim = fnum(t[0]["time_limit"]) or 0
        for (w, x) in sorted({(r["w"], r["x"]) for r in t}):
            for K in sorted({r["K"] for r in t}):
                rr = [r for r in t if r["w"] == w and r["x"] == x and r["K"] == K]
                if not rr:
                    continue
                eq = sum(int(r["counters_equal"]) for r in rr)
                L_.append("  w = %s, x = %s, K = %s: %4d of %4d planner rows equal in every compared field"
                          % (w, x, K, eq, len(rr)))
        bad = [r for r in t if r["counters_equal"] != "1"]
        for r in bad[:30]:
            L_.append("    MISMATCH %s w %s x %s %s: %s (C++ %s, Python %s)" % (r["inst"], r["w"], r["x"], r["planner"],
                                                                           r["mismatch"], r["cpp_status"], r["py_status"]))
        dk = [r for r in t if r["dijkstra_ok"] not in ("", None)]
        L_.append("  C++ cost against the Tester's Dijkstra (w = 1, x = 0.99, rel 1e-5): %d of %d planner rows agree"
                  % (sum(int(r["dijkstra_ok"]) for r in dk), len(dk)))
        lz = [r for r in t if r["lazylba_cost_equal"] not in ("", None)]
        L_.append("  C++ LazyLBA* solved flag and cost equal to C++ LBA* (rel 1e-5): %d of %d instances"
                  % (sum(int(r["lazylba_cost_equal"]) for r in lz), len(lz)))
        to = [r for r in t if r["cpp_status"] == "timeout"]
        st = [fnum(r["cpp_search_time_s"]) for r in t if fnum(r["cpp_search_time_s"]) is not None]
        L_.append("  C++ timeouts: %d; max C++ search time / limit = %.4f (limit %g s CPU)"
                  % (len(to), (max(st) / lim) if st and lim else 0, lim))
        L_.append("")
    # fresh part
    fr = read_csv(OUT["fresh"])
    if fr:
        L_.append("Part 2 (fresh): the same instance run now in C++ and in Python, every counter, cost and path compared")
        for s in ("t7", "long"):
            for K in sorted({r["K"] for r in fr}):
                rr = [r for r in fr if r["set"] == s and r["K"] == K]
                if not rr:
                    continue
                comp = [r for r in rr if r["compared"] == "1"]
                L_.append("  set %-4s K = %s: %2d planner rows, %2d compared (both finished), %2d equal in everything; "
                          "Python timeouts %d" % (s, K, len(rr), len(comp), sum(int(r["all_equal"]) for r in comp),
                                                 sum(1 for r in rr if r["py_status"] in ("timeout", "killed"))))
        for r in [r for r in fr if r["compared"] == "1" and r["all_equal"] != "1"][:30]:
            L_.append("    MISMATCH %s %s: %s" % (r["inst"], r["planner"], r["mismatch"]))
        plim = fnum(fr[0]["py_limit"]) or 0
        L_.append("  Python limit %g s wall per planner (the Python time is used only for this limit, never as a result)"
                  % plim)
        L_.append("")
    # long part (timed-out runs replaced by their retry with a larger limit, if there is one)
    lg = read_csv(OUT["long"])
    retry = {(r["map"], r["test"], r["K"], r["planner"]): r for r in read_csv(OUT["long_retry"])}
    if retry:
        n_to = sum(1 for r in lg if r["status"] in ("timeout", "killed"))
        rl = fnum(next(iter(retry.values()))["time_limit"]) or 0
        rs = [fnum(r["search_time_s"]) for r in retry.values() if fnum(r["search_time_s"]) is not None]
        L_.append("Part 3b (retry): the %d planner runs of part 3 that hit the limit were run once more with a CPU limit of "
                  "%g s: %d solved, %d timeouts again; max search time / retry limit = %.4f (results/phase4_t7b_long_retry.csv). "
                  "Part 3 below uses the retry rows in their place."
                  % (n_to, rl, sum(1 for r in retry.values() if r["status"] == "solved"),
                     sum(1 for r in retry.values() if r["status"] in ("timeout", "killed")), (max(rs) / rl) if rs and rl else 0))
        L_.append("")
        lg_first = lg
        lg = [retry.get((r["map"], r["test"], r["K"], r["planner"]), r) for r in lg]
    else:
        lg_first = lg
    if lg:
        lim = fnum(lg[0]["time_limit"]) or 0
        L_.append("Part 3 (long): C++ LBA*, LBA*-strong, MeshA*, w = 1, h-scale 0.99, top bucket quartile, start speed 1, "
                  "goal any speed (CPU limit %g s per planner run)" % lim)
        by = {}
        for r in lg:
            by.setdefault((r["map"], r["test"], r["K"]), {})[r["planner"]] = r
        for K in sorted({r["K"] for r in lg}):
            for name in L.PAPER_MAPS + ("all maps",):
                keys = [k for k in by if k[2] == K and (name == "all maps" or k[0] == name)]
                full = [k for k in keys if all(p in by[k] for p in PL3)]
                both = [k for k in full if all(by[k][p]["status"] != "timeout" and by[k][p]["status"] in ("solved", "no_path")
                                               for p in PL3)]
                solved_eq = [k for k in both if len({by[k][p]["solved"] for p in PL3}) == 1]
                cost_eq = [k for k in solved_eq if by[k]["lba"]["solved"] == "1" and
                           all(rel_eq(float(by[k][p]["cost"]), float(by[k]["lba"]["cost"])) for p in PL3)]
                n_solved = sum(1 for k in solved_eq if by[k]["lba"]["solved"] == "1")
                tos = sum(1 for k in keys for p in PL3 if p in by[k] and by[k][p]["status"] in ("timeout", "killed"))
                L_.append("  K = %s %-14s instances %2d (all 3 planners run: %2d), no timeout: %2d, same solved flag: %2d, "
                          "solved: %2d, all three costs equal: %2d, planner timeouts: %d"
                          % (K, name, len(keys), len(full), len(both), len(solved_eq), n_solved, len(cost_eq), tos))
        for k in sorted(by):
            ps = by[k]
            if all(p in ps for p in PL3) and all(ps[p]["status"] == "solved" for p in PL3):
                if not all(rel_eq(float(ps[p]["cost"]), float(ps["lba"]["cost"])) for p in PL3):
                    L_.append("    COST MISMATCH %s t%s K %s: %s" % (k[0], k[1], k[2], [ps[p]["cost"] for p in PL3]))
        # monotone in K
        viol, checked = [], 0
        for (m, tst, K), ps in by.items():
            prev = by.get((m, tst, str(int(K) - 1)))
            if prev and "lba" in ps and "lba" in prev and ps["lba"]["status"] == "solved" and prev["lba"]["status"] == "solved":
                checked += 1
                if float(ps["lba"]["cost"]) > float(prev["lba"]["cost"]) * (1 + REL):
                    viol.append((m, tst, K))
        L_.append("  cost(K) <= cost(K - 1) (LBA* cost, both solved): %d of %d pairs hold; violations: %s"
                  % (checked - len(viol), checked, viol[:10]))
        st = [fnum(r["search_time_s"]) for r in lg if fnum(r["search_time_s"]) is not None]
        st0 = [fnum(r["search_time_s"]) for r in lg_first if fnum(r["search_time_s"]) is not None]
        L_.append("  first pass (limit %g s): timeouts or kills %d of %d planner runs, max search time / limit = %.4f"
                  % (lim, sum(1 for r in lg_first if r["status"] in ("timeout", "killed")), len(lg_first),
                     (max(st0) / lim) if st0 and lim else 0))
        L_.append("  after the retry: timeouts or kills %d of %d planner runs"
                  % (sum(1 for r in lg if r["status"] in ("timeout", "killed")), len(lg)))
        # how long these instances are (counters, not times)
        for K in sorted({r["K"] for r in lg}):
            ex = sorted(int(r["expansions"]) for r in lg if r["K"] == K and r["planner"] == "lba" and r["status"] == "solved")
            npr = sorted(int(r["num_prims"]) for r in lg if r["K"] == K and r["planner"] == "lba" and r["status"] == "solved")
            if ex:
                L_.append("  K = %s, LBA* solved runs: median %d expansions (max %d), median %d primitives per path (max %d)"
                          % (K, statistics.median(ex), ex[-1], statistics.median(npr), npr[-1]))
    with open(SUMMARY, "w") as f:
        f.write("\n".join(L_) + "\n")
    print("\n".join(L_))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--part", required=True, choices=["tester", "fresh", "long", "long_retry", "summary"])
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--time-limit", type=float, default=None, help="C++ CPU seconds per planner run")
    ap.add_argument("--py-limit", type=float, default=300.0, help="Python wall seconds per planner (part fresh)")
    ap.add_argument("--budget", type=float, default=None, help="total wall seconds of this part")
    ap.add_argument("--per-map", type=int, default=20, help="long instances per map (part long)")
    args = ap.parse_args()
    os.chdir(L.ROOT)
    defaults = {"tester": (60.0, 3600.0), "fresh": (60.0, 7200.0), "long": (600.0, 14400.0), "long_retry": (1800.0, 7200.0), "summary": (0, 0)}
    if args.time_limit is None:
        args.time_limit = defaults[args.part][0]
    if args.budget is None:
        args.budget = defaults[args.part][1]
    if args.part != "summary":
        log = L.log_to(os.path.join(L.ROOT, "results", "phase4_t7b_%s_run.log" % args.part))
        log("part %s: time limit %g s, budget %g s, workers %d" % (args.part, args.time_limit, args.budget, args.workers))
        {"tester": part_tester, "fresh": part_fresh, "long": part_long, "long_retry": part_long_retry}[args.part](args, log)
    summary(args)


if __name__ == "__main__":
    main()
