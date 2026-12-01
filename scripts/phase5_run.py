#!/usr/bin/env python3
"""Phase 5 runner for the 14 h protocol (DESIGN.md 7.9, the user's decision of 2026-11-09). Standard library only.
How to use it: docs/PHASE5_RUNBOOK.md.

Two passes:
  --pass day    counter pass while the user works: parts D1 to D5, default 2 workers, `nice -n 10`, cap 360 s CPU.
                Counters are deterministic, so load and nice do not change them (results/phase5prep_nice_test.txt);
                times from this pass are never used.
  --pass night  unattended, idle machine, 1 worker, no nice: N0 reruns (every day-pass or timing run that did not
                finish: run again alone with cap 360 s), N1 timing pass (limit 180 s, 2 interleaved repeats plus a
                third when the two differ by more than 5% of their mean; load-average guard), N2 profiled sample.
Samples (all from the DESIGN 7.2 draw, scripts/phase4_lib.py phase5_stratum_draw, seed "8700:<map>:<stratum>", in
draw order, nested): counter sample = first 12 per stratum (48 per map); timing sample = first 8 (32 per map);
RQ1 at h-scale 0.99 = first 5; sweeps = first 6 (AR0304SR, ht_0_hightown); profiled = first 2. Extra correctness set:
5 per map, random.Random("8702:<map>"), K = 2..4, random start speed, random fixed goal speed.
Parts:
  D1 main grid (K 1..4, w 1, 2, 5, h-scale 1.0), all 4 planners, on the counter-only instances (draw 9 to 12)
  D2 main grid, LazyLBA* only, on the timing sample (the other three planners get their counters from N1)
  D3 RQ1: w = 1, h-scale 0.99, LBA*, LBA*-strong, MeshA*
  D4 sweeps A (omega x 0.75, x 1.5), B (L >= 6.5, L >= 8) at K = 4 and Control C (K = 1, h-scale 1 / 1.75), w = 1
  D5 extra correctness set, w = 1, h-scale 0.99
  N1 main grid, LBA*, LBA*-strong, MeshA*, timing sample; N2 w = 1, LBA* and MeshA*, --profile-heuristic
Rule 9: per-run CPU limit inside the C++ loop and a wall-clock kill; --max-hours (no new task after that many hours;
the night pass stops at a task boundary); a STOP file (results/phase5_STOP) stops new tasks too; one CSV row per
finished planner run, flushed at once; a rerun of the same command resumes (finished rows are skipped).
Outputs: results/phase5_counter.csv, results/phase5_timing.csv, results/phase5_profiled.csv, results/phase5_run.log.
Each row keeps the whole --stats-out JSON line in the column stats_json.
"""

import argparse
import csv
import json
import os
import random
import signal
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import phase4_lib as L  # noqa: E402

RES = os.path.join(L.ROOT, "results")
OUT = {"counter": os.path.join(RES, "phase5_counter.csv"), "timing": os.path.join(RES, "phase5_timing.csv"),
       "profiled": os.path.join(RES, "phase5_profiled.csv")}
STOP = os.path.join(RES, "phase5_STOP")
LOG = os.path.join(RES, "phase5_run.log")


def set_out_dir(d):
    """--out-dir (B-017): put the three CSVs, the STOP file and the log in d instead of results/ (default unchanged)."""
    global OUT, STOP, LOG
    d = os.path.abspath(d)
    os.makedirs(d, exist_ok=True)
    OUT = {k: os.path.join(d, os.path.basename(v)) for k, v in OUT.items()}
    STOP = os.path.join(d, "phase5_STOP")
    LOG = os.path.join(d, "phase5_run.log")
MAPS = L.PAPER_MAPS
ALL4 = ("lazylba", "lba", "lba_strong", "mesh")
CORE3 = ("lba", "lba_strong", "mesh")
CAP_DAY = 360.0      # 2 L
L_TIME = 180.0       # L
MEM_MB = 6144.0
NC, NT, NRQ1, NSW, NPROF, NCORR = 12, 8, 5, 6, 2, 5
X_CONTROL_C = 1.0 / 1.75
SWEEPS = [("A_omega0.75", "data/sweeps/speed_K4_omega0.75"), ("A_omega1.5", "data/sweeps/speed_K4_omega1.5"),
          ("B_changeL6.5", "data/sweeps/speed_K4_changeL6.5"), ("B_changeL8", "data/sweeps/speed_K4_changeL8")]
FIELDS = ["part", "set", "map", "stratum", "test", "K", "w", "x", "start", "goal", "planner", "rep", "pass", "rc",
          "status", "search_time_s", "wall_time_s", "nice", "loadavg_1m", "load_retries", "load_flag", "started",
          "stats_json"]
KEY = ["part", "set", "map", "test", "K", "w", "x", "planner", "rep"]
# Quiet-machine guard of the timing pass (DESIGN 7.9, B-015; replaces the review_5b "load average 1.5" rule):
OTHER_CORES_MAX = 1.0     # other processes' CPU use, in cores, over the last >= 1 s before the run ended
GUARD_WINDOW_S = 1.0
GUARD_TRIES = 3           # starts per timing run
GUARD_WAIT_S = 10.0       # wait between starts (not after the last one)
GUARD_BUDGET_S = 540.0    # reruns + waits per night session; after that runs are kept and flagged
CHILDREN = set()          # running mesh_astar processes, so SIGTERM can stop them (B-017)
TERMINATING = [False]     # set by SIGTERM: a run stopped this way writes no row (it is simply run again later)


# ------------------------------------------------------------------------------------------------
# Tasks
# ------------------------------------------------------------------------------------------------

def draw(m):
    """{stratum: first NC instances of the draw, in draw order}."""
    return {s: L.phase5_stratum_draw(m, s, 50)[1][:NC] for s in (1, 2, 3, 4)}


def corr_set(m):
    pool = sorted(L.paper_instances(m), key=lambda d: d["test"])
    rnd = random.Random("8702:%s" % m)
    out = []
    for d in sorted(rnd.sample(pool, NCORR), key=lambda d: d["test"]):
        for K in (2, 3, 4):
            out.append((d, K, rnd.randint(1, K), rnd.randint(1, K)))
    return out


def job(part, set_, m, s, d, K, w, x, planners, sv=1, gv=0, prim=None, mesh=None):
    return dict(part=part, set=set_, map=m, stratum=s, test=d["test"], K=K, w=w, x=x, planners=planners,
                start=tuple(d["start"]) + (sv,), goal=tuple(d["goal"]) + (gv,), prim=prim, mesh=mesh)


def day_jobs():
    jobs = []
    for m in MAPS:
        dr = draw(m)
        for s, insts in dr.items():
            for idx, d in enumerate(insts):
                for K in (4, 3, 2, 1):          # expensive first
                    for w in (1.0, 2.0, 5.0):
                        if idx >= NT:
                            jobs.append(job("D1", "main", m, s, d, K, w, 1.0, ALL4))
                        else:
                            jobs.append(job("D2", "main", m, s, d, K, w, 1.0, ("lazylba",)))
                    if idx < NRQ1:
                        jobs.append(job("D3", "rq1_x0.99", m, s, d, K, 1.0, 0.99, CORE3))
                if idx < NSW and m in ("AR0304SR", "ht_0_hightown"):
                    for name, base in SWEEPS:
                        jobs.append(job("D4", name, m, s, d, 4, 1.0, 1.0, ALL4, prim=base + "_control_set.txt",
                                        mesh=base + "_mesh_info.txt"))
                    jobs.append(job("D4", "C_control", m, s, d, 1, 1.0, X_CONTROL_C, ALL4))
        for d, K, sv, gv in corr_set(m):
            jobs.append(job("D5", "correctness", m, 0, d, K, 1.0, 0.99, ALL4, sv=sv, gv=gv))
    return jobs


def night_jobs():
    jobs = []
    for m in MAPS:
        for s, insts in draw(m).items():
            for d in insts[:NT]:
                for K in (4, 3, 2, 1):
                    for w in (1.0, 2.0, 5.0):
                        jobs.append(job("N1", "main", m, s, d, K, w, 1.0, CORE3))
            for d in insts[:NPROF]:
                for K in (4, 3, 2, 1):
                    jobs.append(job("N2", "profiled", m, s, d, K, 1.0, 1.0, ("lba", "mesh")))
    return jobs


# ------------------------------------------------------------------------------------------------
# One planner run
# ------------------------------------------------------------------------------------------------

def run_one(j, planner, limit, nice, profile=False):
    fd, stats = tempfile.mkstemp(prefix="p5r_", suffix=".jsonl")
    os.close(fd)
    cmd = ([] if not nice else ["nice", "-n", str(nice)]) + [
        L.BIN, "--mode", "single", "--speeds", str(j["K"]), "--map", os.path.join(L.ROOT, "maps", j["map"] + ".map"),
        "--start", L.state_text(j["start"]), "--goal", L.state_text(j["goal"]), "--planner", planner,
        "--weight", repr(float(j["w"])), "--h-scale", repr(float(j["x"])), "--time-limit", repr(float(limit)),
        "--mem-limit-mb", repr(MEM_MB), "--stats-out", stats, "--out-prefix", "-"]
    if j["prim"]:
        cmd += ["--prim", j["prim"], "--mesh", j["mesh"]]
    if profile:
        cmd.append("--profile-heuristic")
    la = os.getloadavg()[0]
    started = time.strftime("%Y-%m-%d %H:%M:%S")
    p = subprocess.Popen(cmd, cwd=L.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, universal_newlines=True)
    CHILDREN.add(p)
    try:
        p.communicate(timeout=3 * limit + 30)
        rc = p.returncode
    except subprocess.TimeoutExpired:
        p.kill()
        p.communicate()
        rc = -9
    finally:
        CHILDREN.discard(p)
    if TERMINATING[0]:
        if os.path.exists(stats):
            os.remove(stats)
        raise RuntimeError("runner stopped by SIGTERM; this run is not recorded")
    d = None
    if os.path.exists(stats):
        with open(stats) as f:
            for line in f:
                if line.strip():
                    d = json.loads(line)
        os.remove(stats)
    row = {k: j[k] for k in ("part", "set", "map", "stratum", "test", "K", "w", "x")}
    row.update(start=L.state_text(j["start"]), goal=L.state_text(j["goal"]), planner=planner, rc=rc, nice=nice,
               loadavg_1m="%.2f" % la, started=started, status=(d or {}).get("status", "killed" if rc == -9 else "no_stats"),
               search_time_s=(d or {}).get("search_time_s", ""), wall_time_s=(d or {}).get("wall_time_s", ""),
               stats_json=json.dumps(d, separators=(",", ":")) if d else "")
    return row


def ps_snapshot():
    """(time, {pid: (ppid, cumulative CPU seconds)}) from one `ps -A -o pid=,ppid=,time=` call (about 16 ms)."""
    txt = subprocess.run(["ps", "-A", "-o", "pid=,ppid=,time="], stdout=subprocess.PIPE, universal_newlines=True).stdout
    d = {}
    for line in txt.splitlines():
        f = line.split()
        if len(f) != 3:
            continue
        t, days = f[2], 0
        if "-" in t:
            dd, t = t.split("-", 1)
            days = int(dd)
        sec = 0.0
        try:
            for x in t.split(":"):
                sec = sec * 60 + float(x)
        except ValueError:
            continue
        d[int(f[0])] = (int(f[1]), sec + 86400 * days)
    return time.time(), d


def own_pids(d):
    """The runner and all its descendants (its mesh_astar children and the ps calls)."""
    mine = {os.getpid()}
    grew = True
    while grew:
        grew = False
        for pid, (pp, _) in d.items():
            if pp in mine and pid not in mine:
                mine.add(pid)
                grew = True
    return mine


def other_cores(s0, s1):
    """CPU used by other processes between two snapshots, in cores (sum of CPU-second deltas / wall seconds).
    The runner's own work is left out; a process that is new in s1 counts with all its CPU time (safe side)."""
    (t0, a), (t1, b) = s0, s1
    mine = own_pids(a) | own_pids(b)
    tot = sum(max(0.0, sec - a[pid][1]) if pid in a else sec for pid, (pp, sec) in b.items() if pid not in mine)
    return tot / max(1e-6, t1 - t0)


class Guard:
    """Quiet-machine guard of the timing pass (DESIGN 7.9, B-015). After each timing run it measures the other
    processes' CPU use over the last >= 1 s (rolling window of ps snapshots, so a short run is judged on the last
    second). A run with more than OTHER_CORES_MAX other cores is run again (up to GUARD_TRIES starts, GUARD_WAIT_S
    between starts, no wait after the last), while the session's guard budget (reruns + waits) lasts; otherwise the
    run is kept and flagged (load_flag = 1). The 1-minute load average is still recorded (loadavg_1m)."""

    def __init__(self):
        self.snaps = [ps_snapshot()]
        self.spent = 0.0
        self.reruns = self.flags = 0

    def measure(self):
        s1 = ps_snapshot()
        base = self.snaps[0]
        for s in self.snaps:
            if s1[0] - s[0] >= GUARD_WINDOW_S:
                base = s
        self.snaps = [s for s in self.snaps if s1[0] - s[0] <= 5 * GUARD_WINDOW_S] + [s1]
        return other_cores(base, s1), s1[0] - base[0]

    def run(self, j, planner, limit, log, profile=False):
        waited = 0.0
        for k in range(GUARD_TRIES):
            t0 = time.time()
            row = run_one(j, planner, limit, 0, profile)
            oc, win = self.measure()
            quiet = oc <= OTHER_CORES_MAX
            row.update(load_retries=k, load_flag=0 if quiet else 1)
            if row["stats_json"]:
                d = json.loads(row["stats_json"])
                d.update(runner_other_cores=round(oc, 4), runner_window_s=round(win, 3), runner_guard_wait_s=round(waited, 1))
                row["stats_json"] = json.dumps(d, separators=(",", ":"))
            if quiet:
                return row
            last = k == GUARD_TRIES - 1
            if last or self.spent >= GUARD_BUDGET_S:
                self.flags += 1
                log("timing run kept with load_flag 1 (other processes %.2f cores > %.2f): %s %s %s K=%s w=%s" % (
                    oc, OTHER_CORES_MAX, j["map"], j["test"], planner, j["K"], j["w"]))
                return row
            self.spent += time.time() - t0
            self.reruns += 1
            log("other processes used %.2f cores (> %.2f) during %s %s %s K=%s w=%s: run again" % (
                oc, OTHER_CORES_MAX, j["map"], j["test"], planner, j["K"], j["w"]))
            time.sleep(GUARD_WAIT_S)
            self.spent += GUARD_WAIT_S
            waited += GUARD_WAIT_S
        return row


# ------------------------------------------------------------------------------------------------
# CSV with resume
# ------------------------------------------------------------------------------------------------

class Out:
    def __init__(self, path):
        self.path, self.lock, self.rows = path, threading.Lock(), []
        if os.path.exists(path) and os.path.getsize(path) > 0:
            with open(path, newline="") as f:
                self.rows = list(csv.DictReader(f))
        self.done = {self.key(r) for r in self.rows}

    @staticmethod
    def key(r):
        return tuple(str(r[k]) for k in KEY)

    def write(self, row):
        with self.lock:
            new = not (os.path.exists(self.path) and os.path.getsize(self.path) > 0)
            with open(self.path, "a", newline="") as f:
                if new:
                    csv.DictWriter(f, fieldnames=FIELDS).writeheader()
                csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore").writerow({k: row.get(k, "") for k in FIELDS})
                f.flush()
                os.fsync(f.fileno())
            self.rows.append({k: str(row.get(k, "")) for k in FIELDS})
            self.done.add(self.key(row))


def rk(j, planner, rep, part=None):
    return tuple(str(v) for v in (part or j["part"], j["set"], j["map"], j["test"], j["K"], j["w"], j["x"], planner, rep))


# ------------------------------------------------------------------------------------------------
# Passes
# ------------------------------------------------------------------------------------------------

def make_log(to_file=True):
    def log(msg):
        line = time.strftime("%Y-%m-%d %H:%M:%S ") + msg
        print(line)
        sys.stdout.flush()
        if to_file:
            with open(LOG, "a") as f:
                f.write(line + "\n")
    return log


def stop_now(t0, max_h):
    return os.path.exists(STOP) or (max_h > 0 and time.time() - t0 > max_h * 3600)


def day_pass(args, log):
    out = Out(OUT["counter"])
    jobs = [j for j in day_jobs() if any(rk(j, p, 1) not in out.done for p in j["planners"])]
    log("day pass: %d tasks to run, %d workers, nice %d, cap %g s, max %g h" % (len(jobs), args.workers, args.nice,
                                                                                CAP_DAY, args.max_hours))
    if args.dry_run:
        return summary(log)
    t0 = time.time()

    def fn(j):
        for p in j["planners"]:
            if rk(j, p, 1) in out.done:
                continue
            row = run_one(j, p, CAP_DAY, args.nice)
            row.update(rep=1, **{"pass": "day"})
            out.write(row)

    run_pool(jobs, fn, args.workers, t0, args.max_hours, log)
    summary(log)


def night_pass(args, log):
    cnt, tim, prof = Out(OUT["counter"]), Out(OUT["timing"]), Out(OUT["profiled"])
    t0 = time.time()
    # N0: every day-pass run, and every first timing repeat, that did not finish: once more alone, cap 360 s
    unfinished = [r for r in cnt.rows if r["pass"] == "day" and r["status"] not in ("solved", "no_path")]
    unfinished += [r for r in tim.rows if r["rep"] == "1" and r["status"] not in ("solved", "no_path")]
    todo0 = []
    for r in unfinished:
        j = dict(part="N0", set=r["set"], map=r["map"], stratum=r["stratum"], test=r["test"], K=int(r["K"]),
                 w=float(r["w"]), x=float(r["x"]), start=tuple(int(v) for v in r["start"].split()),
                 goal=tuple(int(v) for v in r["goal"].split()), prim=None, mesh=None, planners=(r["planner"],))
        for name, base in SWEEPS:
            if r["set"] == name:
                j["prim"], j["mesh"] = base + "_control_set.txt", base + "_mesh_info.txt"
        j["origin"] = r["part"]
        if rk(j, r["planner"], 1) not in cnt.done:
            todo0.append(j)
    jobs = night_jobs()
    reps = {}
    for r in tim.rows:
        reps.setdefault(tuple(str(r[k]) for k in KEY[:-1]), {})[r["rep"]] = r

    def third_due(j, p):
        t = reps.get(rk(j, p, 0)[:-1], {})
        if "1" not in t or "2" not in t or "3" in t or not all(t[q]["status"] == "solved" for q in ("1", "2")):
            return False
        a, b = float(t["1"]["search_time_s"]), float(t["2"]["search_time_s"])
        return a + b > 0 and abs(a - b) / ((a + b) / 2) > 0.05

    n1 = [j for j in jobs if j["part"] == "N1" and any(rk(j, p, 2) not in tim.done or third_due(j, p)
                                                       for p in j["planners"])]
    # B-016: report jobs that a stop left incomplete (some repeats done, others or the third repeat missing)
    part = [j for j in n1 if any(rk(j, p, 1) in tim.done for p in j["planners"])]
    due = sum(1 for j in n1 for p in j["planners"] if third_due(j, p))
    if part:
        log("night pass: %d incomplete timing jobs from an earlier stop (%d third repeats due); they are finished first"
            % (len(part), due))
        n1 = part + [j for j in n1 if j not in part]
    n2 = [j for j in jobs if j["part"] == "N2" and any(rk(j, p, 1) not in prof.done for p in j["planners"])]
    log("night pass: N0 reruns %d, N1 timing tasks %d, N2 profiled tasks %d; 1 worker, max %g h" % (
        len(todo0), len(n1), len(n2), args.max_hours))
    if args.dry_run:
        return summary(log)
    for j in todo0:
        if stop_now(t0, args.max_hours):
            break
        row = run_one(j, j["planners"][0], CAP_DAY, 0)
        row.update(rep=1, set=j["set"], **{"pass": "rerun_alone_from_" + j["origin"]})
        row["part"] = "N0"
        cnt.write(row)
    guard = Guard()
    for j in n1 + n2:
        if stop_now(t0, args.max_hours):
            log("night pass: stop (max hours or STOP file); rerun the same command to resume")
            break
        if j["part"] == "N2":
            for p in j["planners"]:
                if rk(j, p, 1) not in prof.done:
                    row = guard.run(j, p, L_TIME, log, profile=True)
                    row.update(rep=1, **{"pass": "night"})
                    prof.write(row)
            continue
        # N1, option C: repeat 1 of all three planners, then repeat 2, then a third where they differ by > 5%
        for rep in (1, 2):
            for p in j["planners"]:
                if rk(j, p, rep) not in tim.done:
                    row = guard.run(j, p, L_TIME, log)
                    row.update(rep=rep, **{"pass": "night"})
                    tim.write(row)
                    reps.setdefault(rk(j, p, 0)[:-1], {})[str(rep)] = {k: str(v) for k, v in row.items()}
        for p in j["planners"]:
            if third_due(j, p):
                row = guard.run(j, p, L_TIME, log)
                row.update(rep=3, **{"pass": "night"})
                tim.write(row)
                reps.setdefault(rk(j, p, 0)[:-1], {})["3"] = {k: str(v) for k, v in row.items()}
    log("night pass guard: %d reruns, %d runs kept with load_flag 1, %.0f s of reruns and waits (budget %.0f s)"
        % (guard.reruns, guard.flags, guard.spent, GUARD_BUDGET_S))
    summary(log)


def run_pool(jobs, fn, workers, t0, max_h, log):
    it = iter(jobs)
    running = set()
    done = 0
    with ThreadPoolExecutor(max_workers=workers) as ex:
        while True:
            while len(running) < workers:
                if stop_now(t0, max_h):
                    break
                try:
                    j = next(it)
                except StopIteration:
                    break
                running.add(ex.submit(fn, j))
            if not running:
                break
            fin, running = wait(running, return_when=FIRST_COMPLETED)
            running = set(running)
            for f in fin:
                try:
                    f.result()
                except Exception as e:  # one broken task must not stop the pass; it stays "not done"
                    log("a task failed: %r" % (e,))
                done += 1
                if done % 25 == 0:
                    log("%d tasks done, %.2f h" % (done, (time.time() - t0) / 3600))
    if stop_now(t0, max_h):
        log("stopped: max hours or STOP file; rerun the same command to resume")
    log("tasks finished in this session: %d" % done)


def summary(log):
    """Progress: planner runs done against planned, per part."""
    planned = {}
    for j in day_jobs():
        planned[j["part"]] = planned.get(j["part"], 0) + len(j["planners"])
    for j in night_jobs():
        planned[j["part"]] = planned.get(j["part"], 0) + len(j["planners"]) * (2 if j["part"] == "N1" else 1)
    have = {}
    for path in OUT.values():
        if os.path.exists(path):
            for r in csv.DictReader(open(path, newline="")):
                if r["part"] == "N1" and r["rep"] == "3":
                    continue
                have[r["part"]] = have.get(r["part"], 0) + 1
    for p in sorted(planned):
        log("progress %s: %d of %d planner runs (N1 counts repeats 1 and 2)" % (p, have.get(p, 0), planned[p]))
    log("N0 reruns done: %d" % have.get("N0", 0))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pass", dest="pass_", required=True, choices=["day", "night", "status"])
    ap.add_argument("--workers", type=int, default=2, help="day pass workers (night pass always 1)")
    ap.add_argument("--nice", type=int, default=10, help="day pass nice value (night pass: none)")
    ap.add_argument("--max-hours", type=float, default=None, help="no new task after this many hours (day 10, night 6.5)")
    ap.add_argument("--dry-run", action="store_true", help="count the tasks and show progress; run nothing")
    ap.add_argument("--out-dir", default=None, help="folder for the CSVs, STOP file and log (default results/)")
    args = ap.parse_args()
    os.chdir(L.ROOT)
    if args.out_dir:
        set_out_dir(args.out_dir)

    def on_term(signum, frame):  # B-017: `kill <pid>` also stops the running mesh_astar children
        TERMINATING[0] = True
        for c in list(CHILDREN):
            try:
                c.kill()
            except OSError:
                pass
        raise SystemExit(143)
    signal.signal(signal.SIGTERM, on_term)
    log = make_log(to_file=not args.dry_run and args.pass_ != "status")
    if args.pass_ == "status":
        return summary(log)
    if args.max_hours is None:
        args.max_hours = 10.0 if args.pass_ == "day" else 6.5
    if os.path.exists(STOP):
        log("results/phase5_STOP exists: delete it to start (it tells the runner to stop)")
        return
    (day_pass if args.pass_ == "day" else night_pass)(args, log)


if __name__ == "__main__":
    main()
