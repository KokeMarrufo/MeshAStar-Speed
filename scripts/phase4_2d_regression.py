#!/usr/bin/env python3
"""Phase 4, test T1 (DESIGN.md 8 Level A): the Phase 4 binary in 2D mode (no --speeds) must give the
upstream results, and its 2D timing must stay within noise of the unchanged upstream code.

What it does:
1. Regression. For every (instance, weight) pair of results/baseline_2d.csv (80 pairs, 3 planners each)
   and for the README example (Labyrinth, w = 1 and w = 8), run ./mesh_astar --mode single exactly as in
   Phase 0 and compare every line of the three result files with the Phase 0 raw files
   (results/baseline_2d_raw/, results/phase1_readme_task/) except the three time lines.
2. Timing (A/B). A reference binary is built from the unchanged upstream sources (git commit 12574ff,
   `git archive`, same build command). For every baseline pair the new and the reference binary are run
   alternately (new, ref, new, ref, ...), --repeats times each, one process at a time (no parallel runs,
   so the timings are not disturbed). Per planner it reports the median over pairs of
   (median new search time / median reference search time), and the same ratio against the Phase 0
   times in results/baseline_2d.csv. Only pairs whose reference search time is >= --min-time count for
   the ratio (shorter runs are mostly clock() resolution noise); all pairs are in the CSV.

Rule 9: per-run wall limit (--run-limit, the 2D binary has no internal limit), total budget (--budget),
one CSV row per finished pair, resume (rerun the same command: finished pairs are skipped).

Usage (from the project root, after the Phase 4 build):
    /usr/bin/python3 scripts/phase4_2d_regression.py
Outputs: results/phase4_2d_regression.csv, results/phase4_2d_regression_summary.txt, ..._run.log
"""

import argparse
import csv
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import phase4_lib as L  # noqa: E402

PLANNERS = [("LazyLBA*", "LazyLBAstar"), ("LBA*", "LBAstar"), ("MeshA*", "MeshAstar")]
UPSTREAM_COMMIT = "12574ff"
BUILD = ["make", "mesh_astar", "OPT1=-O3 -flto -Wno-unused-function"]
README = [("readme_w1", "results/phase1_readme_task/w1", "1"), ("readme_w8", "results/phase1_readme_task/w8", "8")]
README_TASK = ("Labyrinth", "124 180 4", "631 742 0")


def build_reference(dst):
    """Build the unchanged upstream binary from git commit 12574ff into dst; returns its path."""
    os.makedirs(dst, exist_ok=True)
    arch = subprocess.run(["git", "archive", UPSTREAM_COMMIT, "src", "include", "Makefile"], cwd=L.ROOT,
                          stdout=subprocess.PIPE, check=True).stdout
    subprocess.run(["tar", "-x", "-C", dst], input=arch, check=True)
    subprocess.run(BUILD, cwd=dst, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    return os.path.join(dst, "mesh_astar")


def comparable_lines(path):
    """Result file lines without the three time lines."""
    with open(path) as f:
        return [ln.rstrip("\n") for ln in f if "Time (s)" not in ln]


def search_time(path):
    with open(path) as f:
        m = re.search(r"Search Time \(s\):\s*([0-9.eE+-]+)", f.read())
    return float(m.group(1))


def run_2d(binary, map_name, start, goal, w, prefix, limit):
    cmd = [binary, "--mode", "single", "--map", "maps/%s.map" % map_name, "--prim", "data/base_control_set.txt",
           "--mesh", "data/base_mesh_info.txt", "--start", start, "--goal", goal, "--out-prefix", prefix,
           "--weight", w]
    t0 = time.time()
    try:
        p = subprocess.run(cmd, cwd=L.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, timeout=limit,
                           universal_newlines=True)
        rc = p.returncode
    except subprocess.TimeoutExpired:
        rc = -9
    return rc, time.time() - t0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--baseline", default="results/baseline_2d.csv")
    ap.add_argument("--raw-dir", default="results/baseline_2d_raw")
    ap.add_argument("--out", default="results/phase4_2d_regression.csv")
    ap.add_argument("--summary", default="results/phase4_2d_regression_summary.txt")
    ap.add_argument("--repeats", type=int, default=3, help="timed runs per binary per pair")
    ap.add_argument("--run-limit", type=float, default=120.0, help="wall seconds per process")
    ap.add_argument("--budget", type=float, default=3600.0, help="total wall seconds")
    ap.add_argument("--min-time", type=float, default=0.01, help="pairs with ref search time below this are not in the ratio")
    ap.add_argument("--ref-bin", default=None, help="reference binary (default: build from git commit %s)" % UPSTREAM_COMMIT)
    args = ap.parse_args()
    os.chdir(L.ROOT)
    log = L.log_to(os.path.splitext(args.out)[0] + "_run.log")

    tmp = tempfile.mkdtemp(prefix="p4_2d_")
    ref = args.ref_bin or build_reference(os.path.join(tmp, "upstream"))
    log("reference binary: %s (upstream commit %s)" % (ref, UPSTREAM_COMMIT))

    pairs = []
    seen = set()
    with open(args.baseline, newline="") as f:
        for r in csv.DictReader(f):
            k = (r["map"], r["test_index"], r["weight"])
            if k not in seen:
                seen.add(k)
                pairs.append((r["map"], r["test_index"], r["start"], r["goal"], r["weight"]))
    tasks = [(("%s_t%s_w%s" % (m, t, w),), (m, t, s, g, w)) for m, t, s, g, w in pairs]
    tasks += [((name,), (README_TASK[0], name, README_TASK[1], README_TASK[2], w)) for name, _, w in README]

    fields = ["pair", "map", "test_index", "weight", "planner", "rc_new", "same_as_phase0", "diff_lines",
              "new_search_times", "ref_search_times", "new_median_s", "ref_median_s", "phase0_search_s"]
    out = L.IncrementalCSV(args.out, fields, ["pair", "planner"])
    phase0 = {}
    with open(args.baseline, newline="") as f:
        for r in csv.DictReader(f):
            phase0[("%s_t%s_w%s" % (r["map"], r["test_index"], r["weight"]), r["planner"])] = r["search_time_s"]

    def task(a):
        m, t, s, g, w = a
        is_readme = t.startswith("readme")
        pair = t if is_readme else "%s_t%s_w%s" % (m, t, w)
        d = tempfile.mkdtemp(dir=tmp)
        new_t = {n: [] for n, _ in PLANNERS}
        ref_t = {n: [] for n, _ in PLANNERS}
        rc_first = None
        same = {}
        reps = 1 if is_readme else args.repeats
        for rep in range(reps):
            for which, binary, store in (("new", L.BIN, new_t), ("ref", ref, ref_t)):
                prefix = os.path.join(d, "%s%d_" % (which, rep))
                rc, _ = run_2d(binary, m, s, g, w, prefix, args.run_limit)
                if which == "new" and rep == 0:
                    rc_first = rc
                    for name, clean in PLANNERS:
                        got = os.path.join(d, "new0_result_%s.txt" % clean)
                        if is_readme:
                            want = os.path.join(dict((n, p) for n, p, _ in README)[t], "result_%s.txt" % clean)
                        else:
                            want = os.path.join(args.raw_dir, "%s_result_%s.txt" % (pair, clean))
                        if rc != 0 or not os.path.exists(got):
                            same[name] = (0, "no output (rc %s)" % rc)
                        else:
                            a_l, b_l = comparable_lines(got), comparable_lines(want)
                            diff = [i for i in range(max(len(a_l), len(b_l)))
                                    if i >= len(a_l) or i >= len(b_l) or a_l[i] != b_l[i]]
                            same[name] = (1 if not diff else 0, ";".join(str(i) for i in diff[:10]))
                for name, clean in PLANNERS:
                    p = prefix + "result_%s.txt" % clean
                    if rc == 0 and os.path.exists(p):
                        store[name].append(search_time(p))
        shutil.rmtree(d, ignore_errors=True)
        rows = []
        for name, _ in PLANNERS:
            rows.append(dict(pair=pair, map=m, test_index=t, weight=w, planner=name, rc_new=rc_first,
                             same_as_phase0=same[name][0], diff_lines=same[name][1],
                             new_search_times=" ".join(repr(v) for v in new_t[name]),
                             ref_search_times=" ".join(repr(v) for v in ref_t[name]),
                             new_median_s=statistics.median(new_t[name]) if new_t[name] else "",
                             ref_median_s=statistics.median(ref_t[name]) if ref_t[name] else "",
                             phase0_search_s=phase0.get((pair, name), "")))
        return rows

    L.run_batch(tasks, task, out, workers=1, budget_s=args.budget, log=log)
    write_summary(out.rows, args, len(tasks))
    shutil.rmtree(tmp, ignore_errors=True)


def write_summary(rows, args, n_tasks):
    lines = ["Phase 4 2D regression (DESIGN.md 8 Level A, test T1) and 2D timing A/B",
             "command: /usr/bin/python3 scripts/phase4_2d_regression.py (repeats %d, run limit %g s, min time %g s)"
             % (args.repeats, args.run_limit, args.min_time),
             "data: results/phase4_2d_regression.csv; Phase 0 raw files: results/baseline_2d_raw/, results/phase1_readme_task/",
             "reference binary: unchanged upstream sources (git commit %s), same build command" % UPSTREAM_COMMIT, ""]
    pairs = sorted({r["pair"] for r in rows})
    lines.append("pairs done: %d of %d (each pair = 3 planner rows)" % (len(pairs), n_tasks))
    same = sum(int(r["same_as_phase0"]) for r in rows)
    lines.append("result files identical to Phase 0 (all lines except the time lines): %d of %d planner rows" % (same, len(rows)))
    bad = [r for r in rows if r["same_as_phase0"] != "1"]
    for r in bad:
        lines.append("  DIFFERENT: %s %s lines %s" % (r["pair"], r["planner"], r["diff_lines"]))
    lines.append("processes with a non-zero exit code: %d" % sum(1 for r in rows if str(r["rc_new"]) != "0"))
    lines.append("")
    lines.append("Timing: per pair the median of the repeated search times; ratio = new / reference (same session, alternating runs).")
    lines.append("Only pairs with reference median search time >= %g s are in the ratios." % args.min_time)
    for name, _ in PLANNERS:
        rr = [r for r in rows if r["planner"] == name and r["ref_median_s"] not in ("", None)
              and float(r["ref_median_s"]) >= args.min_time and float(r["new_median_s"] or 0) > 0]
        if not rr:
            continue
        ratios = sorted(float(r["new_median_s"]) / float(r["ref_median_s"]) for r in rr)
        p0 = sorted(float(r["new_median_s"]) / float(r["phase0_search_s"]) for r in rr if r["phase0_search_s"])
        q = statistics.quantiles(ratios, n=4) if len(ratios) >= 4 else [ratios[0], statistics.median(ratios), ratios[-1]]
        lines.append("  %-9s n = %2d  new / ref: median %.4f (IQR %.4f to %.4f, min %.4f, max %.4f)  sum new / sum ref = %.4f"
                     % (name, len(rr), statistics.median(ratios), q[0], q[2], ratios[0], ratios[-1],
                        sum(float(r["new_median_s"]) for r in rr) / sum(float(r["ref_median_s"]) for r in rr)))
        if p0:
            lines.append("  %-9s         new / Phase 0 (results/baseline_2d.csv): median %.4f" % ("", statistics.median(p0)))
    # run-to-run noise of the reference binary itself
    noise = []
    for r in rows:
        ts = [float(v) for v in r["ref_search_times"].split()] if r["ref_search_times"] else []
        if len(ts) >= 2 and statistics.median(ts) >= args.min_time:
            noise.append((max(ts) - min(ts)) / statistics.median(ts))
    if noise:
        lines.append("  noise: (max - min) / median of the reference repeats, median over rows %.4f, max %.4f"
                     % (statistics.median(noise), max(noise)))
    with open(args.summary, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
