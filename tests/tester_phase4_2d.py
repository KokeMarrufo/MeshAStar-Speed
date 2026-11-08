"""Tester's own Phase 4 runner for T1 (2D regression) and T2 (--speeds 1 equals 2D). Standard library only.

It does not use the Student's scripts/phase4_*.py. For every (instance, weight) pair of results/baseline_2d.csv and
the README example (Labyrinth, w = 1 and w = 8) it runs the current ./mesh_astar:
  2D:  --mode single without --speeds; all three result files must equal the Phase 0 raw files in every line
       except the time lines (lines containing "Time").
  K1a: --speeds 1 with data/base_* files; K1b: --speeds 1 with data/speed_K1_* files. For LazyLBA*, LBA* and MeshA*
       the metric lines Solved, Expansions (Steps), Collision Checks, Path Cost, Path Length (m), AOL Metric and the
       primitive sequence must equal the Phase 0 raw file. LBA*-strong: same Solved, Path Cost, Path Length and
       checked cells <= LBA* (DESIGN 7.6).

Rule 9: per-process wall limit (--timeout), total wall budget (--budget), one CSV line per finished task written at
once (results/tester_phase4_2d.csv), resume (finished tasks are skipped). At most --workers processes (default 4).

Usage: /usr/bin/python3 tests/tester_phase4_2d.py [--workers 4] [--timeout 300] [--budget 3600]
"""
import argparse
import concurrent.futures as cf
import csv
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(ROOT, "results", "tester_phase4_2d.csv")
SUMMARY = os.path.join(ROOT, "results", "tester_phase4_2d_summary.txt")
BIN = os.path.join(ROOT, "mesh_astar")
README_TASK = ("Labyrinth", "124 180 4", "631 742 0")
METRIC_KEYS = ("Solved:", "Expansions (Steps):", "Collision Checks:", "Path Cost:", "Path Length (m):", "AOL Metric:")
FILES = {"lazylba": "LazyLBAstar", "lba": "LBAstar", "mesh": "MeshAstar", "lba_strong": "LBAstrong"}
FIELDS = ["task", "map", "test_index", "weight", "variant", "rc", "status", "detail", "wall_s"]


def pairs():
    rows = list(csv.DictReader(open(os.path.join(ROOT, "results", "baseline_2d.csv"))))
    seen, out = set(), []
    for r in rows:
        key = (r["map"], r["test_index"], r["weight"])
        if key in seen:
            continue
        seen.add(key)
        raw = os.path.join(ROOT, "results", "baseline_2d_raw", "%s_t%s_w%s_" % key)
        out.append(dict(map=r["map"], test_index=r["test_index"], weight=r["weight"],
                        start=r["start"], goal=r["goal"], ref_prefix=raw))
    for w in ("1", "8"):
        out.append(dict(map=README_TASK[0], test_index="readme", weight=w, start=README_TASK[1],
                        goal=README_TASK[2],
                        ref_prefix=os.path.join(ROOT, "results", "phase1_readme_task", "w" + w, "")))
    return out


def metrics(path):
    """Metric lines and the primitive sequence of a result file (2D or 4D format)."""
    m, seq, after = {}, "", False
    for ln in open(path):
        s = ln.strip()
        for k in METRIC_KEYS:
            if s.startswith(k):
                m[k] = s[len(k):].strip()
        if after and s:
            seq = s
            after = False
        if s.startswith("Primitive Sequence"):
            after = True
    m["seq"] = seq
    return m


def no_time(path):
    return [ln for ln in open(path) if "Time" not in ln]


def run_task(p, variant, timeout):
    tmp = tempfile.mkdtemp(prefix="t4_2d_")
    t0 = time.time()
    try:
        prefix = os.path.join(tmp, "x_")
        if variant == "2d":
            cmd = [BIN, "--mode", "single", "--map", "maps/%s.map" % p["map"], "--prim", "data/base_control_set.txt",
                   "--mesh", "data/base_mesh_info.txt", "--start", p["start"], "--goal", p["goal"],
                   "--out-prefix", prefix, "--weight", p["weight"]]
        else:
            base = "base" if variant == "k1a" else "speed_K1"
            cmd = [BIN, "--mode", "single", "--speeds", "1", "--map", "maps/%s.map" % p["map"],
                   "--prim", "data/%s_control_set.txt" % base, "--mesh", "data/%s_mesh_info.txt" % base,
                   "--start", p["start"] + " 1", "--goal", p["goal"] + " 0",
                   "--out-prefix", prefix, "--weight", p["weight"]]
        try:
            r = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout)
            rc = r.returncode
        except subprocess.TimeoutExpired:
            return rc_row(p, variant, -9, "timeout", "wall limit", time.time() - t0)
        bad = []
        if rc != 0:
            bad.append("rc%d" % rc)
        for pl in ("lazylba", "lba", "mesh"):
            got = prefix + "result_%s.txt" % FILES[pl]
            ref = p["ref_prefix"] + "result_%s.txt" % FILES[pl]
            if not os.path.exists(got):
                bad.append("missing_" + pl)
                continue
            if variant == "2d":
                if no_time(got) != no_time(ref):
                    bad.append("diff_" + pl)
            else:
                if metrics(got) != metrics(ref):
                    bad.append("diff_" + pl)
        if variant != "2d":
            gs = prefix + "result_LBAstrong.txt"
            if not os.path.exists(gs):
                bad.append("missing_lba_strong")
            else:
                ms, ml = metrics(gs), metrics(p["ref_prefix"] + "result_LBAstar.txt")
                for k in ("Solved:", "Path Cost:", "Path Length (m):"):
                    if ms.get(k) != ml.get(k):
                        bad.append("strong_" + k.split()[0])
                if int(ms["Collision Checks:"]) > int(ml["Collision Checks:"]):
                    bad.append("strong_checked_more")
        return rc_row(p, variant, rc, "ok" if not bad else "FAIL", ";".join(bad), time.time() - t0)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def rc_row(p, variant, rc, status, detail, wall):
    return dict(task="%s|%s|%s|%s" % (p["map"], p["test_index"], p["weight"], variant), map=p["map"],
                test_index=p["test_index"], weight=p["weight"], variant=variant, rc=rc, status=status,
                detail=detail, wall_s="%.3f" % wall)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--timeout", type=float, default=300.0)
    ap.add_argument("--budget", type=float, default=3600.0)
    a = ap.parse_args()
    done = set()
    if os.path.exists(OUT):
        done = {r["task"] for r in csv.DictReader(open(OUT))}
    new = not os.path.exists(OUT)
    f = open(OUT, "a", newline="")
    wr = csv.DictWriter(f, fieldnames=FIELDS)
    if new:
        wr.writeheader()
        f.flush()
    todo = [(p, v) for v in ("2d", "k1a", "k1b") for p in pairs()
            if "%s|%s|%s|%s" % (p["map"], p["test_index"], p["weight"], v) not in done]
    t_start = time.time()
    print("tasks to run: %d (done before: %d)" % (len(todo), len(done)), flush=True)
    with cf.ThreadPoolExecutor(max_workers=a.workers) as ex:
        futs = {}
        it = iter(todo)
        for _ in range(a.workers):
            nxt = next(it, None)
            if nxt:
                futs[ex.submit(run_task, nxt[0], nxt[1], a.timeout)] = nxt
        while futs:
            fin, _ = cf.wait(futs, return_when=cf.FIRST_COMPLETED)
            for fu in fin:
                futs.pop(fu)
                row = fu.result()
                wr.writerow(row)
                f.flush()
                print(row["task"], row["status"], row["detail"], flush=True)
                if time.time() - t_start < a.budget:
                    nxt = next(it, None)
                    if nxt:
                        futs[ex.submit(run_task, nxt[0], nxt[1], a.timeout)] = nxt
    f.close()
    rows = list(csv.DictReader(open(OUT)))
    lines = ["Tester Phase 4: T1 (2D vs Phase 0 raw files) and T2 (--speeds 1 vs 2D), tests/tester_phase4_2d.py",
             "binary: ./mesh_astar built with make clean && make mesh_astar OPT1=\"-O3 -flto -Wno-unused-function\"",
             "pairs: 80 baseline (instance, weight) pairs of results/baseline_2d.csv + README task at w = 1 and w = 8"]
    for v, txt in (("2d", "2D, all lines except time lines, 3 result files"),
                   ("k1a", "--speeds 1, data/base_* files, metric lines + sequence (3 planners) + LBA*-strong rule"),
                   ("k1b", "--speeds 1, data/speed_K1_* files, same checks")):
        rv = [r for r in rows if r["variant"] == v]
        ok = sum(r["status"] == "ok" for r in rv)
        lines.append("%-4s %s: %d of %d pairs pass; timeouts %d" % (v, txt, ok, len(rv),
                                                                   sum(r["status"] == "timeout" for r in rv)))
        for r in rv:
            if r["status"] != "ok":
                lines.append("     FAIL %s %s" % (r["task"], r["detail"]))
    lines.append("max process wall time (s): %.3f (limit %.0f)" % (max(float(r["wall_s"]) for r in rows), a.timeout))
    open(SUMMARY, "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    sys.exit(main())
