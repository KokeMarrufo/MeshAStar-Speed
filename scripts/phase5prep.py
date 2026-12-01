#!/usr/bin/env python3
"""Phase 5 prep (review_5 required changes 1 to 4). Standard library only. Rules: DESIGN.md 7.8 (pre-registered).

Parts (one per --part):
  calib      timing calibration, rule P1: 40 instances x K in {1, 4} x 4 planners, condition A (1 worker) and
             B (4 workers), 3 repeats each in the order A, B, A, B, A, B.      -> results/phase5_timing_calibration.csv
  anchor     K = 1 anchor, rule P3: --speeds 1 (one planner per process) against the upstream 2D binary
             (git commit 12574ff), one process at a time, alternating, 3 repeats. -> results/phase5prep_k1_anchor.csv
  load       cheap tests of the two hypotheses for the 8 Phase 4 timeouts: one run alone, the same run under
             `taskpolicy -c background` (macOS keeps it on the efficiency cores), and one long Labyrinth K = 4
             LBA* run alone for its peak RSS.                                   -> results/phase5prep_load_test.csv
  pilot      pilot, rules P5 and P6: 10 instances per map, K = 1..4, w in {1, 2, 5}, 4 planners, 4 workers,
             260 s CPU limit (about 180 s alone).
                                                                                 -> results/phase5prep_pilot.csv
  hcheck     heuristic timer check, rule P4: 3 MeshA* K = 4 instances; normal build unprofiled (3 runs) and profiled,
             profiling build (S4D_PROF_BIN, -DS4D_PROFILE_NOINLINE) profiled and under macOS `sample` (1 ms).
                                                                                 -> results/phase5prep_heuristic_timer.csv
  summary    writes results/phase5_timing_calibration_summary.txt, results/phase5prep_k1_anchor_summary.txt,
             results/phase5prep_load_test_summary.txt, results/phase5prep_pilot_summary.txt from the CSV files.

Rule 9 (CLAUDE.md): every run has a CPU limit (--time-limit inside the C++ loop) and a wall-clock safety kill,
every part has a total budget (--budget), one CSV row is written per finished run, and a rerun of the same
command resumes (finished keys are skipped). Run timing parts under `caffeinate -i` with nothing else running.

Usage (project root): caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part calib --budget 5400
"""

import argparse
import csv
import json
import math
import os
import random
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import phase4_lib as L  # noqa: E402

RES = os.path.join(L.ROOT, "results")
PLANNERS = ("lazylba", "lba", "lba_strong", "mesh")
NAME = {"lazylba": "LazyLBA*", "lba": "LBA*", "lba_strong": "LBA*-strong", "mesh": "MeshA*"}
OUT = {
    "calib": os.path.join(RES, "phase5_timing_calibration.csv"),
    "anchor": os.path.join(RES, "phase5prep_k1_anchor.csv"),
    "load": os.path.join(RES, "phase5prep_load_test.csv"),
    "pilot": os.path.join(RES, "phase5prep_pilot.csv"),
    "hcheck": os.path.join(RES, "phase5prep_heuristic_timer.csv"),
}
PROF_BIN = os.environ.get("S4D_PROF_BIN", "")  # profiling build (-DS4D_PROFILE_NOINLINE), see part hcheck
STATS_FIELDS = ["status", "solved", "cost", "expansions", "checked_cells", "generated_nodes", "finals_entries_scanned",
                "search_time_s", "wall_time_s", "user_time_s", "sys_time_s", "peak_rss_bytes", "invol_ctx_switches",
                "vol_ctx_switches", "minor_faults", "major_faults", "mem_estimate_end_bytes", "setup_time_s",
                "load_time_s", "error"]
SHORT_S = 0.020   # DESIGN 7.8: runs below 20 ms are "short"
LOADED = 1.05     # DESIGN 7.8: wall / CPU above this = "loaded"


def mapfile(m):
    return os.path.join(L.ROOT, "maps", m + ".map")


def draw(m, stratum, n):
    """First n instances of the DESIGN 7.2 draw (seed "8700:<map>:<stratum>"), in draw order."""
    _, d = L.phase5_stratum_draw(m, stratum, 50)
    return d[:n]


def one_run(m, inst, K, planner, w, x, limit, mem_mb=0.0, prefix=()):
    """One planner in its own process. Returns a row dict with the stats fields."""
    start = tuple(inst["start"]) + (1,)
    goal = tuple(inst["goal"]) + (0,)
    extra = ["--mem-limit-mb", repr(float(mem_mb))] if mem_mb else []
    if prefix:  # e.g. taskpolicy; run_cpp_4d has no prefix option, so build the command here
        return run_prefixed(prefix, m, K, start, goal, planner, w, x, limit, extra)
    rc, out, err, wall = L.run_cpp_4d(mapfile(m), K, start, goal, planner=planner, w=w, x=x, time_limit=limit,
                                      extra=extra)
    return to_row(rc, out.get(planner), err, wall)


def run_prefixed(prefix, m, K, start, goal, planner, w, x, limit, extra):
    fd, stats = tempfile.mkstemp(prefix="p5_", suffix=".jsonl")
    os.close(fd)
    cmd = list(prefix) + [L.BIN, "--mode", "single", "--speeds", str(K), "--map", mapfile(m),
                          "--start", L.state_text(start), "--goal", L.state_text(goal), "--planner", planner,
                          "--weight", repr(float(w)), "--h-scale", repr(float(x)), "--time-limit", repr(float(limit)),
                          "--stats-out", stats, "--out-prefix", "-"] + extra
    t0 = time.time()
    try:
        p = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, universal_newlines=True,
                           timeout=6 * limit + 60, cwd=L.ROOT)
        rc, err = p.returncode, p.stderr
    except subprocess.TimeoutExpired:
        rc, err = -9, "killed by the wall-clock safety limit"
    wall = time.time() - t0
    d = None
    with open(stats) as f:
        for line in f:
            if line.strip():
                d = json.loads(line)
    os.remove(stats)
    return to_row(rc, d, err, wall)


def to_row(rc, d, err, wall):
    row = {"rc": rc, "proc_wall_s": "%.4f" % wall}
    if d is None:
        row["status"] = "killed" if rc == -9 else "no_stats"
        row["error"] = (err or "").strip()[:200]
        return row
    for k in STATS_FIELDS:
        row[k] = d.get(k, "")
    return row


def load_guarded_run(run, max_load=1.5, tries=3, wait_s=30.0, log=None):
    """SUPERSEDED on 2026-11-09 (B-015): the Phase 5 runner scripts/phase5_run.py uses the quiet-machine guard
    (other processes' CPU, DESIGN.md 7.9); this load-average version is kept only as the review_5b record.
    Timing-pass guard (DESIGN.md 7.9, review_5b blocker 3). run() does one timed planner run and returns a row
    dict. The 1-minute load average is read just before the run starts and stored in the row (loadavg_1m). A run
    that started above max_load is thrown away and run again (after waiting wait_s), up to `tries` starts; the row
    then says how many starts it took (load_retries) and, if the load never dropped, load_flag = 1. wall / CPU cannot
    detect this kind of load (results/phase5_timing_calibration_summary.txt), so the load average is the check."""
    for k in range(tries):
        la = os.getloadavg()[0]
        row = run()
        row.update(loadavg_1m="%.2f" % la, load_retries=k, load_flag=0)
        if la <= max_load:
            return row
        if log:
            log("timing run started at load average %.2f > %.2f: run again (%d of %d)" % (la, max_load, k + 1, tries))
        time.sleep(wait_s)
    row["load_flag"] = 1
    return row


def env_line():
    """Load average and power source at the start of a part (DESIGN 7.8: on power, nothing else running)."""
    la = os.getloadavg()
    try:
        batt = subprocess.run(["pmset", "-g", "batt"], stdout=subprocess.PIPE, universal_newlines=True).stdout
        power = "AC" if "AC Power" in batt else ("battery" if "Battery Power" in batt else "unknown")
    except OSError:
        power = "unknown"
    return "load average %.2f %.2f %.2f, power %s" % (la[0], la[1], la[2], power)


# ----------------------------------------------------------------------------------------------
# Part calib (rule P1)
# ----------------------------------------------------------------------------------------------

def calib_instances():
    out = []
    for m in L.PAPER_MAPS:
        for s, n in ((2, 4), (3, 3), (4, 3)):
            for d in draw(m, s, n):
                out.append((m, s, d))
    return out


CAL_FIELDS = ["cond", "rep", "map", "stratum", "test", "K", "planner", "rc", "proc_wall_s"] + STATS_FIELDS


def part_calib(args, log):
    out = L.IncrementalCSV(OUT["calib"], CAL_FIELDS, ["cond", "rep", "map", "test", "K", "planner"])
    insts = calib_instances()
    log("calib: %d instances; %s" % (len(insts), env_line()))
    t_all = time.time()
    for rep in (1, 2, 3):
        for cond, workers in (("A", 1), ("B", 4)):
            tasks = []
            for m, s, d in insts:
                for K in (1, 4):
                    tasks.append(((cond, rep, m, d["test"], K), (cond, rep, m, s, d, K)))
            # the batch key has 5 parts; a task writes 4 rows (one per planner), all keyed with the planner
            todo = [(k, a) for k, a in tasks
                    if any((str(k[0]), str(k[1]), k[2], str(k[3]), str(k[4]), p) not in out.done for p in PLANNERS)]
            left_budget = args.budget - (time.time() - t_all)
            if left_budget <= 0:
                log("calib: total budget reached; rerun to resume")
                return
            log("calib: rep %d cond %s (%d workers): %d tasks to run; %s" % (rep, cond, workers, len(todo), env_line()))

            def fn(a):
                cond_, rep_, m_, s_, d_, K_ = a
                rows = []
                for p in PLANNERS:  # four planners back to back on this worker
                    key = (cond_, str(rep_), m_, str(d_["test"]), str(K_), p)
                    if key in out.done:
                        continue
                    r = one_run(m_, d_, K_, p, 1.0, 1.0, args.limit)
                    r.update(cond=cond_, rep=rep_, map=m_, stratum=s_, test=d_["test"], K=K_, planner=p)
                    rows.append(r)
                return rows

            # run_batch skips by its own key; give it a key that is never in the CSV, our fn skips done planners
            L.run_batch([(("t",) + k, a) for k, a in todo], fn, out, workers, left_budget, log=log)


# ----------------------------------------------------------------------------------------------
# Part anchor (rule P3)
# ----------------------------------------------------------------------------------------------

ANC_FIELDS = ["pair", "map", "test_index", "weight", "rep", "binary", "planner", "rc", "search_time_s", "solved",
              "expansions", "checked_cells", "wall_time_s", "user_time_s", "sys_time_s", "minor_faults",
              "peak_rss_bytes"]


def part_anchor(args, log):
    import phase4_2d_regression as R
    tmp = tempfile.mkdtemp(prefix="p5_anchor_")
    ref = args.ref_bin or R.build_reference(os.path.join(tmp, "upstream"))
    log("anchor: reference binary %s (upstream commit %s); %s" % (ref, R.UPSTREAM_COMMIT, env_line()))
    pairs = []
    seen = set()
    with open(os.path.join(RES, "baseline_2d.csv"), newline="") as f:
        for r in csv.DictReader(f):
            k = (r["map"], r["test_index"], r["weight"])
            if k not in seen:
                seen.add(k)
                pairs.append(("%s_t%s_w%s" % k, r["map"], r["test_index"], r["start"], r["goal"], r["weight"]))
    pairs += [("readme_w1", "Labyrinth", "readme", "124 180 4", "631 742 0", "1"),
              ("readme_w8", "Labyrinth", "readme", "124 180 4", "631 742 0", "8")]
    out = L.IncrementalCSV(OUT["anchor"], ANC_FIELDS, ["pair", "rep", "binary", "planner"])
    clean = {"LazyLBA*": "LazyLBAstar", "LBA*": "LBAstar", "MeshA*": "MeshAstar"}
    four = {"LazyLBA*": "lazylba", "LBA*": "lba", "MeshA*": "mesh"}

    def fn(a):
        pair, m, t, s, g, w = a
        rows = []
        d = tempfile.mkdtemp(dir=tmp)
        for rep in (1, 2, 3):
            # new (4D, one planner per process), then ref (2D, all three in one process): alternating
            for name in ("LazyLBA*", "LBA*", "MeshA*"):
                if (pair, str(rep), "new", name) in out.done:
                    continue
                start = tuple(int(v) for v in s.split()) + (1,)
                goal = tuple(int(v) for v in g.split()) + (1,)
                rc, st, err, wall = L.run_cpp_4d(mapfile(m), 1, start, goal, planner=four[name], w=float(w), x=1.0,
                                                 time_limit=args.limit, prim="data/base_control_set.txt",
                                                 mesh="data/base_mesh_info.txt")
                dd = st.get(four[name], {})
                rows.append(dict(pair=pair, map=m, test_index=t, weight=w, rep=rep, binary="new", planner=name, rc=rc,
                                 search_time_s=dd.get("search_time_s", ""), solved=dd.get("solved", ""),
                                 expansions=dd.get("expansions", ""), checked_cells=dd.get("checked_cells", ""),
                                 wall_time_s=dd.get("wall_time_s", ""), user_time_s=dd.get("user_time_s", ""),
                                 sys_time_s=dd.get("sys_time_s", ""), minor_faults=dd.get("minor_faults", ""),
                                 peak_rss_bytes=dd.get("peak_rss_bytes", "")))
            if all((pair, str(rep), "ref", n) in out.done for n in clean):
                continue
            prefix = os.path.join(d, "ref%d_" % rep)
            rc, _ = R.run_2d(ref, m, s, g, w, prefix, 6 * args.limit + 60)
            for name, cl in clean.items():
                p = prefix + "result_%s.txt" % cl
                txt = open(p).read() if (rc == 0 and os.path.exists(p)) else ""
                mm = re.search(r"Search Time \(s\):\s*([0-9.eE+-]+)", txt)
                ex = re.search(r"Expansions \(Steps\):\s*(\d+)", txt)
                cc = re.search(r"Collision Checks:\s*(\d+)", txt)
                sv = re.search(r"Solved:\s*(\w+)", txt)
                rows.append(dict(pair=pair, map=m, test_index=t, weight=w, rep=rep, binary="ref", planner=name, rc=rc,
                                 search_time_s=mm.group(1) if mm else "", solved=(1 if sv and sv.group(1) == "Yes" else 0),
                                 expansions=ex.group(1) if ex else "", checked_cells=cc.group(1) if cc else ""))
        shutil.rmtree(d, ignore_errors=True)
        return rows

    tasks = [((p[0], "x"), p) for p in pairs]  # fn skips finished rows itself
    L.run_batch(tasks, fn, out, workers=1, budget_s=args.budget, log=log)
    shutil.rmtree(tmp, ignore_errors=True)


# ----------------------------------------------------------------------------------------------
# Part load (hypothesis test for the 8 Phase 4 timeouts)
# ----------------------------------------------------------------------------------------------

LOAD_FIELDS = ["case", "map", "test", "K", "planner", "condition", "rc", "proc_wall_s"] + STATS_FIELDS


def part_load(args, log):
    out = L.IncrementalCSV(OUT["load"], LOAD_FIELDS, ["case", "condition"])
    log("load: %s" % env_line())
    # case 1: a mid-size LBA* run (AR0304SR, the Professor's review_5 instance), alone and on efficiency cores
    ar = dict(test="review5", start=(402, 292, 0), goal=(93, 333, 15))
    cases = [("ar_lba_k4", "AR0304SR", ar, 4, "lba", "alone", ()),
             ("ar_lba_k4", "AR0304SR", ar, 4, "lba", "background_qos", ("taskpolicy", "-c", "background")),
             ("ar_lba_k4", "AR0304SR", ar, 4, "lba", "alone_again", ()),
             ("ar_mesh_k4", "AR0304SR", ar, 4, "mesh", "alone", ()),
             ("ar_mesh_k4", "AR0304SR", ar, 4, "mesh", "background_qos", ("taskpolicy", "-c", "background")),
             ("ar_mesh_k4", "AR0304SR", ar, 4, "mesh", "alone_again", ())]
    # case 2: the longest of the 8 Phase 4 first-pass timeouts, alone, for its peak RSS and CPU time
    retry = list(csv.DictReader(open(os.path.join(RES, "phase4_t7b_long_retry.csv"))))
    if retry:
        r = max(retry, key=lambda z: float(z.get("search_time_s") or 0))
        inst = dict(test=r["test"], start=tuple(int(v) for v in r["start"].split()[:3]),
                    goal=tuple(int(v) for v in r["goal"].split()[:3]))
        log("load: longest retry run: %s test %s K %s %s, retry CPU %s s" % (r["map"], r["test"], r["K"], r["planner"],
                                                                             r["search_time_s"]))
        cases.append(("long_retry", r["map"], inst, int(r["K"]), r["planner"], "alone", ()))
    for case, m, inst, K, p, cond, prefix in cases:
        if (case, cond) in out.done:
            continue
        lim = 600.0 if case == "long_retry" else 120.0
        x = 0.99  # the Phase 4 long instances and the review_5 runs used h-scale 0.99
        log("load: %s %s ..." % (case, cond))
        row = one_run(m, inst, K, p, 1.0, x, lim, prefix=prefix)
        row.update(case=case, map=m, test=inst["test"], K=K, planner=p, condition=cond)
        out.write([row])
        log("load: %s %s: status %s, CPU %s s, wall %s s, peak RSS %s" % (case, cond, row.get("status"),
            row.get("search_time_s"), row.get("wall_time_s"), row.get("peak_rss_bytes")))


# ----------------------------------------------------------------------------------------------
# Part pilot (rule P5)
# ----------------------------------------------------------------------------------------------

PIL_FIELDS = ["map", "stratum", "test", "K", "w", "planner", "rc", "proc_wall_s"] + STATS_FIELDS


def pilot_instances():
    out = []
    for m in L.PAPER_MAPS:
        for s, n in ((1, 2), (2, 2), (3, 3), (4, 3)):
            for d in draw(m, s, n):
                out.append((m, s, d))
    return out


def part_pilot(args, log):
    out = L.IncrementalCSV(OUT["pilot"], PIL_FIELDS, ["map", "test", "K", "w", "planner"])
    insts = pilot_instances()
    log("pilot: %d instances, limit %g s, %d workers, mem limit %g MiB; %s"
        % (len(insts), args.limit, args.workers, args.mem_mb, env_line()))
    tasks = []
    # expensive cells first (K = 4 then 3 ..., w = 1 first, stratum 4 first), so the budget is used where it matters
    for K in (4, 3, 2, 1):
        for w in (1.0, 2.0, 5.0):
            for m, s, d in sorted(insts, key=lambda z: -z[1]):
                tasks.append((("t", m, d["test"], K, w), (m, s, d, K, w)))

    def fn(a):
        m, s, d, K, w = a
        rows = []
        for p in PLANNERS:
            if (m, str(d["test"]), str(K), str(w), p) in out.done:
                continue
            r = one_run(m, d, K, p, w, 1.0, args.limit, mem_mb=args.mem_mb)
            r.update(map=m, stratum=s, test=d["test"], K=K, w=w, planner=p)
            rows.append(r)
        return rows

    todo = [t for t in tasks if any((t[1][0], str(t[1][2]["test"]), str(t[1][3]), str(t[1][4]), p) not in out.done
                                    for p in PLANNERS)]
    L.run_batch(todo, fn, out, args.workers, args.budget, log=log)


# ----------------------------------------------------------------------------------------------
# Part hcheck (rule P4)
# ----------------------------------------------------------------------------------------------

HC_FIELDS = ["case", "map", "test", "K", "planner", "binary", "mode", "rep", "status", "expansions", "search_time_s",
             "wall_time_s", "load_time_s", "setup_time_s", "heuristic_time_s", "prune_finals_time_s", "jump_finals_time_s",
             "heuristic_time_corr_s", "prune_finals_time_corr_s", "jump_finals_time_corr_s", "timed_total_corr_s",
             "wall_time_corr_s", "timer_empty_pair_ns", "timer_pair_cost_ns", "heuristic_timer_pairs", "prune_timer_pairs",
             "jump_timer_pairs", "heuristic_calls_initial", "heuristic_calls_noninitial", "finals_entries_scanned",
             "prune_finals_scanned", "jump_finals_scanned", "samples_total", "samples_heuristic", "samples_prune_scan",
             "samples_jump_scan", "samples_pop_best", "sample_file"]
HC_CASES = [  # (case, map, start (i, j, theta), goal (i, j, theta)); chosen in STATUS Phase 5 prep
    ("ar_review5", "AR0304SR", (402, 292, 0), (93, 333, 15)),
]


def hc_cmd(binary, m, K, start, goal, planner, stats, profile):
    cmd = [binary, "--mode", "single", "--speeds", str(K), "--map", mapfile(m), "--start", L.state_text(start + (1,)),
           "--goal", L.state_text(goal + (0,)), "--planner", planner, "--weight", "1.0", "--h-scale", "1.0",
           "--time-limit", "120", "--stats-out", stats, "--out-prefix", "-"]
    return cmd + (["--profile-heuristic"] if profile else [])


def read_stats(path):
    with open(path) as f:
        return json.loads(f.readline())


def parse_sample(path):
    txt = open(path).read()
    m = re.search(r"Call graph:\s*\n\s*(\d+) Thread", txt)
    total = int(m.group(1)) if m else 0
    top = {}
    sec = txt.split("Sort by top of stack", 1)
    if len(sec) == 2:
        for line in sec[1].splitlines()[1:]:
            mm = re.match(r"\s+(.*?)\s+\(in [^)]*\)\s+(\d+)\s*$", line)
            if not mm:
                if line.strip() == "" or line.startswith("Binary Images"):
                    break
                continue
            top[mm.group(1)] = top.get(mm.group(1), 0) + int(mm.group(2))

    def get(sub):
        return sum(v for k, v in top.items() if sub in k)
    return total, get("MeshPlanner::heuristic"), get("prune_scan"), get("jump_scan"), get("pop_best")


def part_hcheck(args, log):
    if not PROF_BIN or not os.path.exists(PROF_BIN):
        log("hcheck: set S4D_PROF_BIN to the profiling build (-DS4D_PROFILE_NOINLINE)")
        return
    out = L.IncrementalCSV(OUT["hcheck"], HC_FIELDS, ["case", "binary", "mode", "rep"])
    cases = list(HC_CASES)
    for spec in args.cases or []:
        c, m, st, gl = spec.split(":")
        cases.append((c, m, tuple(int(v) for v in st.split(",")), tuple(int(v) for v in gl.split(","))))
    log("hcheck: %d cases; %s" % (len(cases), env_line()))
    tmpd = tempfile.mkdtemp(prefix="p5_hc_")
    for case, m, st, gl in cases:
        plan = [("normal", "plain", r) for r in (1, 2, 3)] + [("normal", "profiled", 1), ("noinline", "plain", 1),
                                                              ("noinline", "profiled", 1), ("noinline", "sampled", 1)]
        for binary, mode, rep in plan:
            if (case, binary, mode, str(rep)) in out.done:
                continue
            exe = L.BIN if binary == "normal" else PROF_BIN
            stats = os.path.join(tmpd, "s.jsonl")
            cmd = hc_cmd(exe, m, 4, st, gl, "mesh", stats, mode == "profiled")
            row = dict(case=case, map=m, test="-", K=4, planner="mesh", binary=binary, mode=mode, rep=rep)
            if mode == "sampled":
                # start sampling after loading and setup (times from the plain run of the same build), so every
                # sample falls in the search (and the short reconstruction at the end)
                prev = [r for r in out.rows if r["case"] == case and r["binary"] == binary and r["mode"] == "plain"]
                delay = (float(prev[0]["load_time_s"]) + float(prev[0]["setup_time_s"]) + 0.10) if prev else 0.5
                sfile = os.path.join(RES, "phase5prep_sample_%s.txt" % case)
                p = subprocess.Popen(cmd, cwd=L.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                time.sleep(delay)
                subprocess.run(["sample", str(p.pid), "120", "1", "-mayDie", "-file", sfile],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=200)
                p.wait(timeout=200)
                tot, sh, sp, sj, spop = parse_sample(sfile)
                row.update(samples_total=tot, samples_heuristic=sh, samples_prune_scan=sp, samples_jump_scan=sj,
                           samples_pop_best=spop, sample_file=os.path.relpath(sfile, L.ROOT))
            else:
                subprocess.run(cmd, cwd=L.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=600)
            if os.path.exists(stats):
                d = read_stats(stats)
                for k in HC_FIELDS:
                    if k in d and k not in row:
                        row[k] = d[k]
                os.remove(stats)
            out.write([row])
            log("hcheck: %s %s %s %d: search %s s" % (case, binary, mode, rep, row.get("search_time_s")))
    shutil.rmtree(tmpd, ignore_errors=True)


def summary_hcheck():
    rows = list(csv.DictReader(open(OUT["hcheck"]))) if os.path.exists(OUT["hcheck"]) else []
    L_ = ["Phase 5 prep, heuristic and Finals timers (review_5 change 3, DESIGN.md 7.8 rule P4)",
          "command: S4D_PROF_BIN=<profiling build> caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part hcheck ...",
          "data: results/phase5prep_heuristic_timer.csv, sample files results/phase5prep_sample_<case>.txt",
          "normal = ./mesh_astar (Phase 5 prep build); noinline = same sources with -DS4D_PROFILE_NOINLINE -g (scratch build)",
          "one clock: steady_clock for the timers and for wall_time_s; shares = corrected time / wall_time_corr_s", ""]
    for case in sorted({r["case"] for r in rows}):
        rs = {(r["binary"], r["mode"], r["rep"]): r for r in rows if r["case"] == case}
        plain = [float(rs[("normal", "plain", str(k))]["search_time_s"]) for k in (1, 2, 3) if ("normal", "plain", str(k)) in rs]
        L_.append("case %s (%s, MeshA*, K = 4, w = 1, h-scale 1.0):" % (case, next(iter(rs.values()))["map"]))
        if plain:
            L_.append("  normal, plain: search CPU %s s, median %.4f" % (" ".join("%.4f" % v for v in plain), statistics.median(plain)))
        for b in ("normal", "noinline"):
            r = rs.get((b, "profiled", "1"))
            if not r:
                continue
            wc = float(r["wall_time_corr_s"])
            L_.append("  %-8s profiled: search CPU %.4f s, wall %.4f s, wall minus timer cost %.4f s; empty pair %.2f ns, "
                      "pair cost %.2f ns" % (b, float(r["search_time_s"]), float(r["wall_time_s"]), wc,
                                             float(r["timer_empty_pair_ns"]), float(r["timer_pair_cost_ns"])))
            for lab, raw, cor, n in (("heuristic()", "heuristic_time_s", "heuristic_time_corr_s", "heuristic_timer_pairs"),
                                     ("prune Finals loop", "prune_finals_time_s", "prune_finals_time_corr_s", "prune_timer_pairs"),
                                     ("jump Finals loop", "jump_finals_time_s", "jump_finals_time_corr_s", "jump_timer_pairs")):
                L_.append("      %-18s pairs %10s  raw %.4f s  corrected %.4f s  share of wall_time_corr %.4f"
                          % (lab, r[n], float(r[raw]), float(r[cor]), float(r[cor]) / wc if wc else 0))
            L_.append("      %-18s corrected %.4f s, share %.4f" % ("all three", float(r["timed_total_corr_s"]),
                                                                       float(r["timed_total_corr_s"]) / wc if wc else 0))
        np_ = rs.get(("noinline", "plain", "1"))
        if np_ and plain:
            L_.append("  noinline, plain: search CPU %.4f s (normal plain median %.4f s)" % (float(np_["search_time_s"]), statistics.median(plain)))
        sm = rs.get(("noinline", "sampled", "1"))
        if sm and sm.get("samples_total"):
            t = float(sm["samples_total"])
            L_.append("  noinline, sampled (`sample`, 1 ms, started after loading): %d samples; self samples share: heuristic %.4f, "
                      "prune_scan %.4f, jump_scan %.4f, all three %.4f; pop_best %.4f"
                      % (int(t), float(sm["samples_heuristic"]) / t, float(sm["samples_prune_scan"]) / t,
                         float(sm["samples_jump_scan"]) / t,
                         (float(sm["samples_heuristic"]) + float(sm["samples_prune_scan"]) + float(sm["samples_jump_scan"])) / t,
                         float(sm["samples_pop_best"]) / t))
        L_.append("")
    txt = "\n".join(L_) + "\n"
    open(os.path.join(RES, "phase5prep_heuristic_timer_summary.txt"), "w").write(txt)
    print(txt)


# ----------------------------------------------------------------------------------------------
# Summaries
# ----------------------------------------------------------------------------------------------

def fnum(v, default=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def q3(vals):
    vals = sorted(vals)
    if len(vals) >= 4:
        q = statistics.quantiles(vals, n=4)
        return q[0], statistics.median(vals), q[2]
    return vals[0], statistics.median(vals), vals[-1]


def boot_ci_median(vals, seed=8701, n=10000):
    rnd = random.Random(seed)
    k = len(vals)
    meds = sorted(statistics.median([vals[rnd.randrange(k)] for _ in range(k)]) for _ in range(n))
    return meds[int(0.025 * n)], meds[int(0.975 * n) - 1]


def summary_calib():
    rows = list(csv.DictReader(open(OUT["calib"]))) if os.path.exists(OUT["calib"]) else []
    L_ = ["Phase 5 prep, timing calibration (review_5 change 1, DESIGN.md 7.8 rule P1)",
          "command: caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part calib (limit 30 s CPU per run)",
          "data: results/phase5_timing_calibration.csv; A = 1 worker, B = 4 workers, 3 repeats each, order A B A B A B",
          "per planner run: median of its 3 CPU times (search_time_s); ratios only for runs solved in all 6 and A median >= 20 ms",
          ""]
    by = {}
    for r in rows:
        by.setdefault((r["map"], r["test"], r["K"], r["planner"]), {}).setdefault(r["cond"], []).append(r)
    L_.append("planner runs (instance, K, planner): %d; rows: %d (expected %d)" % (len(by), len(rows), 40 * 2 * 4 * 6))
    st = {}
    ok = {}
    for k, cd in by.items():
        a, b = cd.get("A", []), cd.get("B", [])
        good = len(a) == 3 and len(b) == 3 and all(z["status"] == "solved" for z in a + b)
        if not good:
            continue
        ta = statistics.median(float(z["search_time_s"]) for z in a)
        tb = statistics.median(float(z["search_time_s"]) for z in b)
        wa = statistics.median(float(z["wall_time_s"]) / max(1e-9, float(z["search_time_s"])) for z in a)
        wb = statistics.median(float(z["wall_time_s"]) / max(1e-9, float(z["search_time_s"])) for z in b)
        ra = max(int(z["peak_rss_bytes"]) for z in a)
        rb = max(int(z["peak_rss_bytes"]) for z in b)
        spread_a = (max(float(z["search_time_s"]) for z in a) - min(float(z["search_time_s"]) for z in a)) / ta if ta > 0 else 0
        ok[k] = (ta, tb, wa, wb, ra, rb, spread_a)
    nto = sum(1 for k, cd in by.items() if any(z["status"] != "solved" for zs in cd.values() for z in zs))
    L_.append("planner runs not solved in all 6 repetitions (timeout at 30 s or other): %d" % nto)
    L_.append("")
    L_.append("Per planner, median over runs of (median B / median A), runs with A median >= 20 ms:")
    for p in PLANNERS:
        v = [o[1] / o[0] for k, o in ok.items() if k[3] == p and o[0] >= SHORT_S]
        if not v:
            continue
        lo, md, hi = q3(v)
        wa = [o[2] for k, o in ok.items() if k[3] == p and o[0] >= SHORT_S]
        wb = [o[3] for k, o in ok.items() if k[3] == p and o[0] >= SHORT_S]
        L_.append("  %-11s n = %2d  B / A median %.4f (IQR %.4f to %.4f, min %.4f, max %.4f); wall / CPU median A %.4f, B %.4f; "
                  "max wall / CPU A %.4f, B %.4f" % (NAME[p], len(v), md, lo, hi, min(v), max(v), statistics.median(wa),
                                                     statistics.median(wb), max(wa), max(wb)))
    L_.append("")
    L_.append("Per planner, all runs (also < 20 ms): run-to-run spread in A, (max - min) / median of the 3 repeats:")
    for p in PLANNERS:
        for lab, cond in (("< 20 ms", lambda t: t < SHORT_S), (">= 20 ms", lambda t: t >= SHORT_S)):
            v = [o[6] for k, o in ok.items() if k[3] == p and cond(o[0])]
            if v:
                L_.append("  %-11s %-8s n = %2d  median spread %.4f, max %.4f" % (NAME[p], lab, len(v), statistics.median(v), max(v)))
    L_.append("")
    L_.append("Per (instance, K): r = t_MeshA* / t_baseline in A and in B; median over instances of r_B / r_A:")
    decision = {}
    for base in ("lba", "lba_strong", "lazylba"):
        v = []
        for k, o in ok.items():
            if k[3] != "mesh":
                continue
            kb = (k[0], k[1], k[2], base)
            if kb not in ok:
                continue
            ob = ok[kb]
            if o[0] < SHORT_S or ob[0] < SHORT_S:
                continue
            v.append(((o[1] / ob[1]) / (o[0] / ob[0]), k[2]))
        if not v:
            continue
        vals = [z[0] for z in v]
        lo, md, hi = q3(vals)
        ci = boot_ci_median(vals)
        decision[base] = md
        L_.append("  MeshA* / %-11s n = %2d  median r_B / r_A %.4f (IQR %.4f to %.4f, min %.4f, max %.4f), bootstrap 95%% CI %.4f to %.4f"
                  % (NAME[base], len(vals), md, lo, hi, min(vals), max(vals), ci[0], ci[1]))
        for K in ("1", "4"):
            vk = [z[0] for z in v if z[1] == K]
            if vk:
                L_.append("      K = %s: n = %2d  median %.4f" % (K, len(vk), statistics.median(vk)))
    L_.append("")
    L_.append("Peak RSS (max over the 3 repeats), per planner and K, max over instances (MiB):")
    for p in PLANNERS:
        for K in ("1", "4"):
            ra = [o[4] for k, o in ok.items() if k[3] == p and k[2] == K]
            rb = [o[5] for k, o in ok.items() if k[3] == p and k[2] == K]
            if ra:
                L_.append("  %-11s K = %s  A max %.1f, median %.1f; B max %.1f" % (NAME[p], K, max(ra) / 2**20,
                          statistics.median(ra) / 2**20, max(rb) / 2**20))
    L_.append("")
    fired = [b for b in ("lba", "lba_strong") if b in decision and not (0.97 <= decision[b] <= 1.03)]
    L_.append("Rule P1 (fixed before the run): the timing pass uses 1 worker if the median r_B / r_A of MeshA* / LBA* or "
              "MeshA* / LBA*-strong is outside [0.97, 1.03].")
    L_.append("  MeshA* / LBA* %s, MeshA* / LBA*-strong %s -> %s" % (
        "%.4f" % decision["lba"] if "lba" in decision else "n/a",
        "%.4f" % decision["lba_strong"] if "lba_strong" in decision else "n/a",
        ("rule FIRES: timing pass with 1 worker" if fired else "rule does not fire: 4 workers allowed for timing")))
    txt = "\n".join(L_) + "\n"
    open(os.path.join(RES, "phase5_timing_calibration_summary.txt"), "w").write(txt)
    print(txt)


def summary_anchor():
    rows = list(csv.DictReader(open(OUT["anchor"]))) if os.path.exists(OUT["anchor"]) else []
    L_ = ["Phase 5 prep, K = 1 anchor (review_5 change 2, DESIGN.md 7.8 rule P3)",
          "command: caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part anchor",
          "data: results/phase5prep_k1_anchor.csv. new = ./mesh_astar --speeds 1 (base files, one planner per process); "
          "ref = upstream 2D binary from git commit 12574ff (3 planners in one process)",
          "one process at a time, alternating new / ref, 3 repeats; per (pair, binary, planner) the median of 3 CPU times",
          ""]
    by = {}
    for r in rows:
        by.setdefault((r["pair"], r["planner"]), {}).setdefault(r["binary"], []).append(r)
    med = {}
    same = 0
    tot = 0
    for k, d in by.items():
        if len(d.get("new", [])) == 3 and len(d.get("ref", [])) == 3:
            tn = [float(z["search_time_s"]) for z in d["new"] if z["search_time_s"] not in ("", None)]
            tr = [float(z["search_time_s"]) for z in d["ref"] if z["search_time_s"] not in ("", None)]
            if len(tn) == 3 and len(tr) == 3:
                med[k] = (statistics.median(tn), statistics.median(tr), (max(tr) - min(tr)) / statistics.median(tr)
                          if statistics.median(tr) > 0 else 0.0)
            for zn in d["new"]:
                for zr in d["ref"][:1]:
                    tot += 1
                    same += int(str(zn["expansions"]) == str(zr["expansions"]) and str(zn["checked_cells"]) == str(zr["checked_cells"]))
    pairs = sorted({k[0] for k in med})
    L_.append("pairs with all 3 + 3 runs: %d; new rows with the same expansions and checked cells as ref: %d of %d" % (len(pairs), same, tot))
    L_.append("")
    L_.append("Per planner, median over pairs (ref median >= 20 ms) of new / ref:")
    for p in ("LazyLBA*", "LBA*", "MeshA*"):
        v = [med[(q, p)][0] / med[(q, p)][1] for q in pairs if (q, p) in med and med[(q, p)][1] >= SHORT_S]
        nz = [med[(q, p)][2] for q in pairs if (q, p) in med and med[(q, p)][1] >= SHORT_S]
        if v:
            lo, md, hi = q3(v)
            ci = boot_ci_median(v)
            L_.append("  %-9s n = %2d  new / ref median %.4f (IQR %.4f to %.4f, min %.4f, max %.4f), bootstrap 95%% CI %.4f to %.4f; "
                      "ref noise (max - min) / median: median %.4f" % (p, len(v), md, lo, hi, min(v), max(v), ci[0], ci[1],
                                                                      statistics.median(nz)))
    L_.append("")
    for base in ("LBA*", "LazyLBA*"):
        v = []
        for q in pairs:
            if (q, "MeshA*") in med and (q, base) in med:
                mn, mr, _ = med[(q, "MeshA*")]
                bn, br, _ = med[(q, base)]
                if min(mr, br) >= SHORT_S and mn > 0 and bn > 0:
                    v.append((mn / bn) / (mr / br))
        if v:
            lo, md, hi = q3(v)
            ci = boot_ci_median(v)
            differ = (ci[1] < 1 or ci[0] > 1) and abs(md - 1) > 0.03
            L_.append("q = (MeshA* / %s in new) / (same in ref): n = %d, median %.4f (IQR %.4f to %.4f, min %.4f, max %.4f), "
                      "bootstrap 95%% CI %.4f to %.4f -> %s" % (base, len(v), md, lo, hi, min(v), max(v), ci[0], ci[1],
                                                                "anchors DIFFER (rule P3)" if differ else "no difference by rule P3"))
    # time split of the new LBA* runs (user, system, page faults) next to MeshA*, for the profile step
    L_.append("")
    for p in ("LBA*", "MeshA*"):
        sy = [fnum(z["sys_time_s"], 0) / max(1e-9, fnum(z["search_time_s"], 0)) for (q, pp), d in by.items() if pp == p
              for z in d.get("new", []) if fnum(z["search_time_s"], 0) >= SHORT_S]
        if sy:
            L_.append("new %-7s system time / search time over runs >= 20 ms: median %.4f, max %.4f" % (p, statistics.median(sy), max(sy)))
    txt = "\n".join(L_) + "\n"
    open(os.path.join(RES, "phase5prep_k1_anchor_summary.txt"), "w").write(txt)
    print(txt)


def summary_load():
    rows = list(csv.DictReader(open(OUT["load"]))) if os.path.exists(OUT["load"]) else []
    L_ = ["Phase 5 prep, load test of the two hypotheses for the 8 Phase 4 timeouts (DESIGN.md 7.8, STATUS Phase 5 prep)",
          "command: caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part load; data: results/phase5prep_load_test.csv",
          "background_qos = `taskpolicy -c background` (macOS runs such a process on the efficiency cores)", ""]
    for r in rows:
        cpu = fnum(r.get("search_time_s"), 0)
        ex = fnum(r.get("expansions"), 0)
        L_.append("%-11s %-8s %-11s %-15s status %-7s CPU %8.3f s  wall %8.3f s  wall/CPU %.3f  expansions %9d  "
                  "expansions per CPU s %8.0f  peak RSS %7.1f MiB  invol cs %s  major faults %s"
                  % (r["case"], r["map"], r["planner"], r["condition"], r.get("status"), cpu, fnum(r.get("wall_time_s"), 0),
                     fnum(r.get("wall_time_s"), 0) / cpu if cpu else 0, int(ex), ex / cpu if cpu else 0,
                     fnum(r.get("peak_rss_bytes"), 0) / 2**20, r.get("invol_ctx_switches"), r.get("major_faults")))
    txt = "\n".join(L_) + "\n"
    open(os.path.join(RES, "phase5prep_load_test_summary.txt"), "w").write(txt)
    print(txt)


def calib_factors():
    """Per planner: median over calibration runs (solved in all 6, A median >= 20 ms) of median B / median A."""
    rows = list(csv.DictReader(open(OUT["calib"]))) if os.path.exists(OUT["calib"]) else []
    by = {}
    for r in rows:
        by.setdefault((r["map"], r["test"], r["K"], r["planner"]), {}).setdefault(r["cond"], []).append(r)
    f = {}
    for p in PLANNERS:
        v = []
        for k, cd in by.items():
            a, b = cd.get("A", []), cd.get("B", [])
            if k[3] != p or len(a) != 3 or len(b) != 3 or any(z["status"] != "solved" for z in a + b):
                continue
            ta = statistics.median(float(z["search_time_s"]) for z in a)
            if ta >= SHORT_S:
                v.append(statistics.median(float(z["search_time_s"]) for z in b) / ta)
        f[p] = statistics.median(v) if v else 1.0
    return f


def summary_pilot(limit_lo=60.0, limit_hi=180.0, budget_counter_h=8.0, budget_timing_h=16.0):
    rows = list(csv.DictReader(open(OUT["pilot"]))) if os.path.exists(OUT["pilot"]) else []
    fac = calib_factors()
    L_ = ["Phase 5 prep, pilot (review_5 change 4, DESIGN.md 7.8 rules P5 and P6)",
          "command: caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part pilot --workers 4 --limit 260",
          "data: results/phase5prep_pilot.csv; 10 instances per map (strata 1, 2: first 2 of the draw; strata 3, 4: first 3), "
          "K = 1..4, w in {1, 2, 5}, h-scale 1.0, four planners",
          "run with 4 workers (rule P6); est = 4-worker CPU time / calibration factor of the planner "
          "(%s)" % ", ".join("%s %.4f" % (NAME[p], fac[p]) for p in PLANNERS),
          "timeout at L = est > L, or not finished (timeout, memout, error) within the 260 s 4-worker limit", ""]
    cells = {}
    for r in rows:
        cells.setdefault((r["map"], r["K"], r["w"], r["planner"]), []).append(r)
    L_.append("planner runs: %d (expected %d); statuses: %s" % (len(rows), 40 * 4 * 3 * 4,
              ", ".join("%s %d" % (s_, sum(1 for r in rows if r["status"] == s_)) for s_ in sorted({r["status"] for r in rows}))))
    L_.append("")

    def est(r):
        """Estimated 1-worker CPU time; None if the run did not finish within the 4-worker limit."""
        if r["status"] not in ("solved", "no_path"):
            return None
        return fnum(r["search_time_s"], 0) / fac[r["planner"]]

    def capped(r, lim):
        e = est(r)
        return lim if (e is None or e > lim) else e

    def to(r, lim):
        e = est(r)
        return e is None or e > lim

    L_.append("%-14s %2s %4s %-11s %3s  %6s %6s  %9s %9s  %9s" % ("map", "K", "w", "planner", "n", "to@60", "to@180",
                                                                  "med est s", "max est s", "peak RSS"))
    over60, over180 = [], []
    for key in sorted(cells, key=lambda k: (k[0], int(k[1]), float(k[2]), PLANNERS.index(k[3]))):
        rs = cells[key]
        n = len(rs)
        t60 = sum(1 for r in rs if to(r, limit_lo))
        t180 = sum(1 for r in rs if to(r, limit_hi))
        es = [capped(r, 1e9) if est(r) is not None else float("inf") for r in rs]
        rss = max(fnum(r.get("peak_rss_bytes"), 0) for r in rs)
        L_.append("%-14s %2s %4s %-11s %3d  %6.2f %6.2f  %9.3f %9s  %7.1f MiB" % (key[0], key[1], key[2], NAME[key[3]], n,
                  t60 / n, t180 / n, statistics.median(es), ("%.3f" % max(es)) if max(es) < 1e9 else "> limit", rss / 2**20))
        if t60 / n > 0.10:
            over60.append(key)
        if t180 / n > 0.10:
            over180.append(key)
    L_.append("")
    L_.append("cells with more than 10%% timeouts: at 60 s %d, at 180 s %d (of %d cells)" % (len(over60), len(over180), len(cells)))
    for k in over60:
        L_.append("  > 10%% at 60 s: %-14s K = %s w = %s %-11s%s" % (k[0], k[1], k[2], NAME[k[3]], "  (also > 10% at 180 s)" if k in over180 else ""))
    L_.append("")
    rss_all = [fnum(r.get("peak_rss_bytes"), 0) for r in rows]
    if rss_all:
        big = max(rows, key=lambda r: fnum(r.get("peak_rss_bytes"), 0))
        L_.append("largest peak RSS of any pilot run: %.1f MiB (%s test %s K = %s w = %s %s, status %s); 4 workers x this = %.2f GiB "
                  "(budget 24 GiB)" % (max(rss_all) / 2**20, big["map"], big["test"], big["K"], big["w"], NAME[big["planner"]],
                                       big["status"], 4 * max(rss_all) / 2**30))
        L_.append("(the 260 s 4-worker limit is about 180 s alone, so this is the RSS at the 180 s limit; at 60 s it is lower)")
    L_.append("")
    L_.append("Projection for the Phase 5 main grid (4 maps x 4 K x 3 w x 4 planners), rule P6. Per (map, K, w, planner, "
              "stratum) the mean of the pilot estimate, a run that does not end counted at the cap, plus load and setup time:")
    L_.append("  counter pass: N per map, 4 workers, cap 1.5 L, wall = sum(time x factor) / 4")
    L_.append("  timing pass: n per stratum, 1 worker, cap L, 3 repeats, wall = 3 x sum(time)")
    for lim in (limit_lo, limit_hi):
        per_inst_c = 0.0   # counter-pass wall seconds per instance per stratum share
        per_inst_t = 0.0
        for key, rs in cells.items():
            by_s = {}
            for r in rs:
                by_s.setdefault(r["stratum"], []).append(r)
            for s_, v in by_s.items():
                over = statistics.mean(fnum(r.get("load_time_s"), 0) + fnum(r.get("setup_time_s"), 0) for r in v)
                c = statistics.mean(capped(r, 1.5 * lim) for r in v) + over
                t = statistics.mean(capped(r, lim) for r in v) + over
                per_inst_c += c * fac[key[3]] / 4.0   # one instance of this stratum, 4 workers
                per_inst_t += 3.0 * t                 # one instance of this stratum, 1 worker, 3 repeats
        # per_inst_* is the sum over the 4 strata of one instance each; N per map = 4 strata x N / 4
        for N in (200, 150, 100):
            ch = per_inst_c * (N / 4.0) / 3600
            L_.append("  limit %3.0f s: counter pass N = %3d per map: %.1f h%s" % (lim, N, ch, "  (fits 8 h)" if ch <= budget_counter_h else ""))
        for n in (50, 25, 13):
            th = per_inst_t * n / 3600
            L_.append("  limit %3.0f s: timing pass n = %2d per stratum (%3d per map): %.1f h%s" % (lim, n, 4 * n, th,
                      "  (fits 16 h)" if th <= budget_timing_h else ""))
    txt = "\n".join(L_) + "\n"
    open(os.path.join(RES, "phase5prep_pilot_summary.txt"), "w").write(txt)
    print(txt)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--part", required=True, choices=["calib", "anchor", "load", "pilot", "hcheck", "summary"])
    ap.add_argument("--cases", nargs="*", help="hcheck: extra cases name:map:i,j,theta:i,j,theta")
    ap.add_argument("--budget", type=float, default=3600.0, help="total wall seconds of this part")
    ap.add_argument("--limit", type=float, default=None, help="CPU seconds per planner run")
    ap.add_argument("--workers", type=int, default=4, help="pilot workers")
    ap.add_argument("--mem-mb", type=float, default=6144.0, help="pilot --mem-limit-mb per run")
    ap.add_argument("--timing-workers", type=int, default=None, help="summary: workers of the timing pass (rule P1)")
    ap.add_argument("--ref-bin", default=None)
    args = ap.parse_args()
    os.chdir(L.ROOT)
    if args.limit is None:
        args.limit = {"calib": 30.0, "anchor": 120.0, "load": 600.0, "pilot": 260.0, "hcheck": 120.0}.get(args.part, 60.0)
    if args.part == "summary":
        summary_calib()
        summary_anchor()
        summary_load()
        summary_pilot()
        summary_hcheck()
        return
    log = L.log_to(os.path.splitext(OUT[args.part])[0] + "_run.log")
    log("part %s: budget %g s, limit %g s" % (args.part, args.budget, args.limit))
    {"calib": part_calib, "anchor": part_anchor, "load": part_load, "pilot": part_pilot,
     "hcheck": part_hcheck}[args.part](args, log)


if __name__ == "__main__":
    main()
