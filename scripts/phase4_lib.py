#!/usr/bin/env python3
"""Phase 4: shared parts of the C++ batch runners (scripts/phase4_*.py). Standard library only.

What is here:
- run_cpp_4d(): one ./mesh_astar call in 4D mode (--speeds K) with a per-run CPU time limit
  (--time-limit, checked inside the C++ A* loop) and a wall-clock safety kill (status "killed").
  The counters come from --stats-out (one JSON line per planner).
- run_py_4d(): the same instance with the Phase 3 Python prototype (run4d.py), with its
  wall-clock --time-limit per planner and a safety kill.
- Batch: a bounded parallel loop with a total time budget, one CSV row written (and flushed) as soon
  as a run finishes, and resume (rows whose key is already in the CSV are skipped).
  This is CLAUDE.md rule 9 (review_4 change 2): per-run limit, total budget, incremental output, resume.
- paper_instances() and phase5_stratum_draw(): the paper instances of DESIGN.md 7.2 (upstream-solved
  w = 1 tests, start and goal copied from res/, bucket from the .scen file, 4 strata by bucket
  quartiles, seeded draw "8700:<map>:<stratum>"). Phase 5 must import these so the samples agree.

Python runtimes are never results (DESIGN.md 13 item 5); C++ times are only reported where a script
says so, and runs that are timed are not run in parallel.
"""

import csv
import json
import os
import random
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
BIN = os.path.join(ROOT, "mesh_astar")
PY = "/usr/bin/python3"
RUN4D = os.path.join(ROOT, "tools", "Search Visualization", "run4d.py")
SV_DIR = os.path.join(ROOT, "tools", "Search Visualization")
PAPER_MAPS = ("AR0304SR", "ht_0_hightown", "Moscow_0_512", "Labyrinth")
LABYRINTH_COMPLETE = 10143   # DESIGN.md 7.1 (B-002): only Tests 0..10142 of the Labyrinth w = 1 file

# Counters compared between C++ and the Python prototype (same names on both sides).
COUNTERS = ("expansions", "checked_cells", "generated_nodes", "peak_open_size", "closed_count",
            "closed_count_initial", "closed_count_noninitial", "heuristic_calls_initial",
            "heuristic_calls_noninitial", "finals_entries_scanned", "finals_entries_invalid", "direct_jumps",
            "direct_jump_cells_checked", "pruned_successors", "prune_finals_scanned", "jump_finals_scanned")


def state_text(s):
    return " ".join(str(v) for v in s)


# ----------------------------------------------------------------------------------------------
# One run
# ----------------------------------------------------------------------------------------------

def run_cpp_4d(map_path, K, start, goal, planner="all", w=1.0, x=1.0, time_limit=60.0, prim=None, mesh=None,
               extra=(), wall_timeout=None, binary=BIN):
    """Run ./mesh_astar in 4D mode. Returns (rc, {planner: stats dict}, stderr text, wall seconds).
    rc = -9 means the wall-clock safety kill fired (the C++ time limit should normally stop it first)."""
    fd, stats = tempfile.mkstemp(prefix="p4_", suffix=".jsonl")
    os.close(fd)
    cmd = [binary, "--mode", "single", "--speeds", str(K), "--map", map_path, "--start", state_text(start),
           "--goal", state_text(goal), "--planner", planner, "--weight", repr(float(w)), "--h-scale", repr(float(x)),
           "--time-limit", repr(float(time_limit)), "--stats-out", stats, "--out-prefix", "-"]
    if prim:
        cmd += ["--prim", prim]
    if mesh:
        cmd += ["--mesh", mesh]
    cmd += list(extra)
    if wall_timeout is None:
        n = 4 if planner == "all" else 1
        wall_timeout = n * (3 * time_limit + 30) if time_limit > 0 else None
    t0 = time.time()
    try:
        p = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, universal_newlines=True,
                           timeout=wall_timeout, cwd=ROOT)
        rc, err = p.returncode, p.stderr
    except subprocess.TimeoutExpired:
        rc, err = -9, "killed by the wall-clock safety limit"
    wall = time.time() - t0
    out = {}
    try:
        with open(stats) as f:
            for line in f:
                if line.strip():
                    d = json.loads(line)
                    out[d["planner"]] = d
    finally:
        os.remove(stats)
    return rc, out, err, wall


def run_py_4d(map_path, K, start, goal, planner="all", w=1.0, x=1.0, time_limit=120.0, wall_timeout=None):
    """Run the Phase 3 Python prototype. Returns (rc, {planner: result dict}, stderr, wall seconds)."""
    cmd = [PY, RUN4D, "--map", map_path, "--speeds", str(K), "--start", state_text(start), "--goal",
           state_text(goal), "--planner", planner, "--weight", repr(float(w)), "--h-scale", repr(float(x)),
           "--time-limit", repr(float(time_limit)), "--no-path"]
    if wall_timeout is None:
        n = 3 if planner == "all" else 1
        wall_timeout = n * (2 * time_limit + 60)
    t0 = time.time()
    try:
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True,
                           timeout=wall_timeout, cwd=ROOT)
        rc, txt, err = p.returncode, p.stdout, p.stderr
    except subprocess.TimeoutExpired:
        rc, txt, err = -9, "", "killed by the wall-clock safety limit"
    out = {}
    for line in txt.splitlines():
        if line.startswith("{"):
            d = json.loads(line)
            out[d["planner"]] = d
    return rc, out, err, time.time() - t0


# ----------------------------------------------------------------------------------------------
# Batch with budget, incremental CSV and resume
# ----------------------------------------------------------------------------------------------

class IncrementalCSV:
    """Append-only CSV. Rows already in the file (same key columns) are skipped on a rerun (resume)."""

    def __init__(self, path, fields, key_fields):
        self.path = path
        self.fields = list(fields)
        self.key_fields = list(key_fields)
        self.lock = threading.Lock()
        self.done = set()
        self.rows = []
        if os.path.exists(path) and os.path.getsize(path) > 0:
            with open(path, newline="") as f:
                for r in csv.DictReader(f):
                    self.rows.append(r)
                    self.done.add(self.key(r))
        else:
            os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
            with open(path, "w", newline="") as f:
                csv.DictWriter(f, fieldnames=self.fields).writeheader()

    def key(self, row):
        return tuple(str(row[k]) for k in self.key_fields)

    def write(self, rows):
        with self.lock:
            with open(self.path, "a", newline="") as f:
                wr = csv.DictWriter(f, fieldnames=self.fields, extrasaction="ignore")
                for r in rows:
                    wr.writerow({k: r.get(k, "") for k in self.fields})
                    self.done.add(self.key({k: r.get(k, "") for k in self.fields}))
                    self.rows.append({k: str(r.get(k, "")) for k in self.fields})
                f.flush()
                os.fsync(f.fileno())


def run_batch(tasks, fn, out, workers, budget_s, log=print):
    """tasks: list of (key tuple, args). fn(args) -> list of row dicts. Tasks whose key is already in the
    CSV are skipped. No new task starts after budget_s seconds of wall time. Returns (done, skipped, left)."""
    t0 = time.time()
    todo = [(k, a) for k, a in tasks if tuple(str(v) for v in k) not in out.done]
    skipped = len(tasks) - len(todo)
    log("batch: %d tasks, %d already done (resume), %d to run, %d workers, budget %.0f s"
        % (len(tasks), skipped, len(todo), workers, budget_s))
    done = 0
    it = iter(todo)
    running = set()
    stopped = False
    with ThreadPoolExecutor(max_workers=workers) as ex:
        while True:
            while not stopped and len(running) < workers:
                if time.time() - t0 > budget_s:
                    stopped = True
                    log("batch: total time budget reached, no new tasks are started")
                    break
                try:
                    k, a = next(it)
                except StopIteration:
                    stopped = True
                    break
                running.add(ex.submit(fn, a))
            if not running:
                break
            fin, running = wait(running, return_when=FIRST_COMPLETED)
            running = set(running)
            for f in fin:
                try:
                    out.write(f.result())
                except Exception as e:  # one broken task must not stop the batch; it stays "not done"
                    log("batch: a task failed: %r" % (e,))
                done += 1
                if done % 25 == 0:
                    log("batch: %d / %d done, %.0f s" % (done, len(todo), time.time() - t0))
    left = len(todo) - done
    log("batch: finished %d, left %d (rerun the same command to resume), %.0f s" % (done, left, time.time() - t0))
    return done, skipped, left


# ----------------------------------------------------------------------------------------------
# Paper instances (DESIGN.md 7.2)
# ----------------------------------------------------------------------------------------------

def upstream_w1_tests(name):
    """All tests of res/<map>_..._w1_R0_A0.txt: list of (test index, start (i,j,th), goal (i,j,th),
    solved by all three upstream planners, upstream MeshA* cost)."""
    path = os.path.join(ROOT, "res", "%s_base_mesh_info_base_control_set_w1_R0_A0.txt" % name)
    out = []
    cur = None
    with open(path) as f:
        for line in f:
            if line.startswith("=== Test"):
                if cur is not None:
                    out.append(cur)
                cur = [int(line.split()[2]), None, None, [], None]
            elif line.startswith("Start:"):
                cur[1] = tuple(int(v) for v in line.split()[1:4])
            elif line.startswith("Goal:"):
                cur[2] = tuple(int(v) for v in line.split()[1:4])
            elif line.startswith("result (solved, steps, cost):"):
                s, _, c = line.split(":")[1].split()
                cur[3].append(s == "1")
                if cur[4] is None:
                    cur[4] = float(c)
    if cur is not None:
        out.append(cur)
    return [(t, st, gl, len(sv) == 3 and all(sv), c) for t, st, gl, sv, c in out]


def scen_buckets(name):
    """Bucket (first column) of every .scen line, in file order (the version line is skipped)."""
    with open(os.path.join(ROOT, "maps", name + ".map.scen")) as f:
        f.readline()
        return [int(line.split()[0]) for line in f if line.strip()]


def paper_instances(name):
    """Upstream-solved w = 1 paper instances with their bucket: list of dicts (test, start, goal, bucket,
    upstream_cost). Test t comes from scen line t // 3 (3 heading samples per scen line, src/KC_testing.cpp:91)."""
    buckets = scen_buckets(name)
    out = []
    for t, st, gl, solved, cost in upstream_w1_tests(name):
        if name == "Labyrinth" and t >= LABYRINTH_COMPLETE:
            continue
        if not solved:
            continue
        out.append(dict(test=t, start=st, goal=gl, bucket=buckets[t // 3], upstream_cost=cost))
    return out


def strata(insts):
    """Split by the quartiles of the bucket (statistics.quantiles, n = 4, default method).
    stratum = 1 + number of cut points strictly below the bucket, so stratum 4 = bucket > Q3."""
    cuts = statistics.quantiles([d["bucket"] for d in insts], n=4)
    by = {1: [], 2: [], 3: [], 4: []}
    for d in insts:
        by[1 + sum(1 for c in cuts if d["bucket"] > c)].append(d)
    return cuts, by


def phase5_stratum_draw(name, stratum, n_per_stratum=50):
    """The draw of DESIGN.md 7.2 for one (map, stratum): random.Random("8700:<map>:<stratum>").sample of the
    stratum's instances (sorted by test index first), n_per_stratum = N / 4 = 50 for N = 200.
    Returned in draw order (Phase 5 sorts them afterwards)."""
    insts = paper_instances(name)
    cuts, by = strata(insts)
    pool = sorted(by[stratum], key=lambda d: d["test"])
    rnd = random.Random("8700:%s:%d" % (name, stratum))
    return cuts, rnd.sample(pool, min(n_per_stratum, len(pool)))


def max_ratio(values, limit):
    vals = [float(v) for v in values if v not in ("", None)]
    return (max(vals) / limit) if vals and limit > 0 else 0.0


def log_to(path):
    """A print-like function that also appends to a log file."""
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)

    def log(msg):
        line = time.strftime("%H:%M:%S ") + msg
        print(line)
        sys.stdout.flush()
        with open(path, "a") as f:
            f.write(line + "\n")
    return log
