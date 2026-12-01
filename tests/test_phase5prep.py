"""Tester's Phase 5 prep tests (review_5 changes 1 to 4): new C++ 4D features. Standard library only.

Covered:
  status "error": the S4D_TEST_MAX_COPIES test hook makes LBA*-strong throw; the process exits 3, still writes one
      strict-JSON stats line per planner (status error, a non-empty error field, solved 0, cost -1, empty path),
      and the other planners of the same process are not affected. The hook has no effect on the other planners.
  status "memout": --mem-limit-mb stops a planner at the first check (expansion 1024) when the estimate is above the
      limit; exit 0; deterministic; a large limit does not change any counter; bad values exit 2; 2D refuses it.
  New stats fields (user_time_s, sys_time_s, peak_rss_bytes, context switches, faults, setup_time_s, load_time_s,
      mem_limit_mb, mem_estimate_end_bytes, error) are present, finite and plausible; strict JSON (no nan, inf).
  --profile-heuristic: every counter is identical with and without it; timer pairs equal the calls; corrected
      times are <= raw, the total is the sum, wall_time_corr_s <= wall_time_s; no profile keys without the flag.
The Tester's long checks for this phase are tests/tester_phase5prep_recompute.py (raw CSV recomputation) and the
Phase 4 runners rerun on the new binary (results/tester_phase5prep_*); they are not rerun here.
Default suite: about 10 s for this file.
"""

import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tester4d_lib as L  # noqa: E402

ROOT = L.ROOT
BIN = os.path.join(ROOT, "mesh_astar")
DATA = os.path.join(ROOT, "data")
TMP = None
PLANNERS = ("lazylba", "lba", "lba_strong", "mesh")
NEW_FIELDS = ("user_time_s", "sys_time_s", "peak_rss_bytes", "invol_ctx_switches", "vol_ctx_switches", "minor_faults",
              "major_faults", "setup_time_s", "load_time_s", "mem_limit_mb", "mem_estimate_end_bytes", "error")
PROFILE_FIELDS = ("profile_clock", "timer_empty_pair_ns", "timer_pair_cost_ns", "heuristic_timer_pairs",
                  "prune_timer_pairs", "jump_timer_pairs", "prune_finals_time_s", "jump_finals_time_s",
                  "heuristic_time_corr_s", "prune_finals_time_corr_s", "jump_finals_time_corr_s", "timed_total_corr_s",
                  "wall_time_corr_s")
# fields that may differ between two runs of the same search (times and OS counters)
VOLATILE = {"peak_rss_bytes", "invol_ctx_switches", "vol_ctx_switches", "minor_faults", "major_faults",
            "profile_clock", "heuristic_timer_pairs", "prune_timer_pairs", "jump_timer_pairs"}


def setUpModule():
    global TMP
    TMP = tempfile.mkdtemp(prefix="tester_p5p_")
    if not os.path.exists(BIN):
        raise unittest.SkipTest("no ./mesh_astar; build it first")


def tearDownModule():
    shutil.rmtree(TMP, ignore_errors=True)


def strict(c):
    raise ValueError("non-finite constant %s" % c)


def run(K, map_path, start, goal, planner="all", extra=(), env=None, out_prefix="-"):
    """One 4D run; returns (exit code, list of strict-parsed JSON dicts, stdout, stderr)."""
    fd, stats = tempfile.mkstemp(suffix=".jsonl", dir=TMP)
    os.close(fd)
    os.remove(stats)
    e = dict(os.environ)
    e.pop("S4D_TEST_MAX_COPIES", None)
    e.update(env or {})
    args = [BIN, "--mode", "single", "--speeds", str(K), "--map", map_path,
            "--prim", os.path.join(DATA, "speed_K%d_control_set.txt" % K),
            "--mesh", os.path.join(DATA, "speed_K%d_mesh_info.txt" % K), "--start", start, "--goal", goal,
            "--planner", planner, "--h-scale", "1.0", "--time-limit", "60", "--stats-out", stats,
            "--out-prefix", out_prefix] + list(extra)
    p = subprocess.run(args, capture_output=True, text=True, cwd=ROOT, env=e, timeout=300)
    js = []
    if os.path.exists(stats):
        with open(stats) as f:
            js = [json.loads(ln, parse_constant=strict) for ln in f if ln.strip()]
        os.remove(stats)
    return p.returncode, js, p.stdout, p.stderr


def tmp_map(name, grid):
    p = os.path.join(TMP, name + ".map")
    L.write_map(p, grid)
    return p


def counters(j):
    return {k: v for k, v in j.items() if k not in VOLATILE and not k.endswith("_s") and not k.endswith("_ns")
            and k not in ("mem_limit_mb",) and k not in PROFILE_FIELDS}


class Phase5PrepCpp(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.small = tmp_map("p5_small", L.empty_grid(16, 16))
        cls.big = tmp_map("p5_big", L.empty_grid(64, 64))
        # a real map instance (AR0304SR, K = 2, short): enough work for timers and rusage
        cls.ar = os.path.join(ROOT, "maps", "AR0304SR.map")
        cls.ar_start, cls.ar_goal = "402 292 0 1", "93 333 15 0"
        cls.base = run(2, cls.big, "2 2 0 1", "60 60 0 0")

    # ---------------- status error ----------------
    def test_error_status_exit3_and_stats_lines(self):
        d = tempfile.mkdtemp(dir=TMP)
        rc, js, out, err = run(2, self.small, "1 1 0 1", "10 10 0 0", env={"S4D_TEST_MAX_COPIES": "1"},
                               out_prefix=d + "/r_")
        self.assertEqual(rc, 3, err[-300:])
        self.assertEqual([j["planner"] for j in js], list(PLANNERS))
        by = {j["planner"]: j for j in js}
        e = by["lba_strong"]
        self.assertEqual(e["status"], "error")
        self.assertIn("copies", e["error"])
        self.assertEqual((e["solved"], e["cost"], e["path_prims"]), (0, -1, []))
        self.assertIn("error in LBA*-strong", err)
        for p in ("lazylba", "lba", "mesh"):
            self.assertEqual(by[p]["status"], "solved", p)
            self.assertEqual(by[p]["error"], "", p)
        self.assertAlmostEqual(by["lba"]["cost"], by["mesh"]["cost"], delta=1e-4 * by["lba"]["cost"])
        self.assertEqual(len(os.listdir(d)), 4)  # result files still written, the error one says so
        with open(os.path.join(d, "r_result_LBAstrong.txt")) as f:
            self.assertIn("Status: error", f.read())

    def test_error_hook_zero_and_only_strong_affected(self):
        rc, js, out, err = run(2, self.small, "1 1 0 1", "10 10 0 0", planner="lba_strong",
                               env={"S4D_TEST_MAX_COPIES": "0"})
        self.assertEqual((rc, js[0]["status"]), (3, "error"))
        for p in ("lba", "lazylba", "mesh"):
            rc, js, out, err = run(2, self.small, "1 1 0 1", "10 10 0 0", planner=p, env={"S4D_TEST_MAX_COPIES": "1"})
            self.assertEqual((rc, js[0]["status"]), (0, "solved"), p)
        # values outside 0..7 are ignored (copy limit stays 8); the hook uses atoi, so "abc" counts as 0
        for v, want in (("8", (0, "solved")), ("-1", (0, "solved")), ("abc", (3, "error"))):
            rc, js, out, err = run(2, self.small, "1 1 0 1", "10 10 0 0", planner="lba_strong",
                                   env={"S4D_TEST_MAX_COPIES": v})
            self.assertEqual((rc, js[0]["status"]), want, v)

    # ---------------- status memout ----------------
    def test_memout_at_first_check_deterministic(self):
        res = [run(2, self.big, "2 2 0 1", "60 60 0 0", extra=["--mem-limit-mb", "0.001"]) for _ in range(2)]
        for rc, js, out, err in res:
            self.assertEqual(rc, 0, err[-300:])
            self.assertEqual(len(js), 4)
            for j in js:
                self.assertEqual(j["status"], "memout", j["planner"])
                self.assertEqual((j["solved"], j["cost"], j["path_prims"]), (0, -1, []))
                self.assertEqual(j["expansions"], 1024, j["planner"])  # first check of the limit
                self.assertGreater(j["mem_estimate_end_bytes"], 0.001 * 2**20)
                self.assertEqual(j["mem_limit_mb"], 0.001)
        self.assertEqual([counters(j) for j in res[0][1]], [counters(j) for j in res[1][1]])

    def test_large_mem_limit_changes_nothing(self):
        rc0, js0, _, _ = self.base
        rc, js, out, err = run(2, self.big, "2 2 0 1", "60 60 0 0", extra=["--mem-limit-mb", "100000"])
        self.assertEqual((rc0, rc), (0, 0))
        for a, b in zip(js0, js):
            self.assertEqual(a["status"], "solved")
            self.assertEqual(counters(a), counters(b), a["planner"])
            self.assertEqual((a["mem_limit_mb"], b["mem_limit_mb"]), (0, 100000))

    def test_mem_limit_bad_values_and_2d(self):
        for v in ("-1", "nan", "inf", "1e400", "abc", ""):
            rc, js, out, err = run(2, self.small, "1 1 0 1", "10 10 0 0", extra=["--mem-limit-mb", v])
            self.assertEqual(rc, 2, (v, err[-200:]))
            self.assertEqual(js, [], v)
        d = tempfile.mkdtemp(dir=TMP)
        p = subprocess.run([BIN, "--mode", "single", "--map", self.small, "--prim",
                            os.path.join(DATA, "base_control_set.txt"), "--mesh", os.path.join(DATA, "base_mesh_info.txt"),
                            "--start", "1 1 0", "--goal", "10 10 0", "--mem-limit-mb", "10", "--out-prefix", d + "/"],
                           capture_output=True, text=True, cwd=ROOT, timeout=60)
        self.assertEqual(p.returncode, 2)
        self.assertEqual(os.listdir(d), [])

    # ---------------- new stats fields ----------------
    def test_new_fields_present_and_plausible(self):
        rc, js, out, err = run(2, self.ar, self.ar_start, self.ar_goal, planner="mesh")
        rc2, js2, _, _ = run(2, self.ar, self.ar_start, self.ar_goal, planner="lba")
        self.assertEqual((rc, rc2), (0, 0))
        for j in js + js2 + self.base[1]:
            for k in NEW_FIELDS:
                self.assertIn(k, j)
            for k in NEW_FIELDS:
                if k != "error":
                    self.assertTrue(isinstance(j[k], (int, float)) and math.isfinite(j[k]), (k, j[k]))
                    self.assertGreaterEqual(j[k], 0, k)
            self.assertEqual(j["error"], "")
            self.assertGreater(j["peak_rss_bytes"], 2**20)   # bytes on macOS
            self.assertGreater(j["load_time_s"], 0)
            self.assertGreater(j["setup_time_s"], 0)
            self.assertGreater(j["mem_estimate_end_bytes"], j["bitset_bytes"] - 1)
            for k in PROFILE_FIELDS:
                self.assertNotIn(k, j)
        for j in js + js2:  # runs long enough for rusage: user + sys close to clock() time
            self.assertGreater(j["search_time_s"], 0.2)
            self.assertAlmostEqual(j["user_time_s"] + j["sys_time_s"], j["search_time_s"],
                                   delta=0.05 * j["search_time_s"] + 0.01)
            self.assertLess(j["wall_time_s"] / j["search_time_s"], 1.5)
            self.assertGreater(j["peak_rss_bytes"], j["bitset_bytes"])

    # ---------------- --profile-heuristic ----------------
    def test_profile_counters_identical_and_timers_consistent(self):
        for p in ("mesh", "lba"):
            rc, a, _, _ = run(2, self.ar, self.ar_start, self.ar_goal, planner=p)
            rc2, b, _, _ = run(2, self.ar, self.ar_start, self.ar_goal, planner=p, extra=["--profile-heuristic"])
            self.assertEqual((rc, rc2), (0, 0))
            a, b = a[0], b[0]
            self.assertEqual(counters(a), counters(b), p)
            self.assertEqual(a["heuristic_time_s"], -1)
            for k in PROFILE_FIELDS:
                self.assertIn(k, b)
            self.assertEqual(b["profile_clock"], "steady_clock")
            self.assertEqual(b["heuristic_timer_pairs"], b["heuristic_calls_initial"] + b["heuristic_calls_noninitial"])
            if p == "lba":
                self.assertEqual((b["prune_timer_pairs"], b["jump_timer_pairs"]), (0, 0))
            else:
                self.assertGreater(b["prune_timer_pairs"], 0)
                self.assertGreater(b["jump_timer_pairs"], 0)
                self.assertLessEqual(b["prune_timer_pairs"], b["prune_finals_scanned"] + b["generated_nodes"])
                self.assertLessEqual(b["jump_timer_pairs"], b["expansions"])
            self.assertTrue(0 < b["timer_empty_pair_ns"] <= b["timer_pair_cost_ns"] < 1000)
            for raw, corr in (("heuristic_time_s", "heuristic_time_corr_s"), ("prune_finals_time_s",
                              "prune_finals_time_corr_s"), ("jump_finals_time_s", "jump_finals_time_corr_s")):
                self.assertTrue(0 <= b[corr] <= b[raw] + 1e-12, (p, raw))
            tot = b["heuristic_time_corr_s"] + b["prune_finals_time_corr_s"] + b["jump_finals_time_corr_s"]
            self.assertAlmostEqual(b["timed_total_corr_s"], tot, delta=1e-9 + 1e-9 * tot)
            self.assertTrue(0 < b["wall_time_corr_s"] <= b["wall_time_s"])
            self.assertLess(b["timed_total_corr_s"], b["wall_time_corr_s"])


class LoadGuardedRun(unittest.TestCase):
    """scripts/phase5prep.load_guarded_run (review_5b blocker 3): a timing run started above the 1-minute load
    average limit is thrown away and run again; the row records the load, the retries and a flag."""

    def setUp(self):
        sys.path.insert(0, os.path.join(ROOT, "scripts"))
        import phase5prep as P
        self.P = P
        self._getload, self._sleep = P.os.getloadavg, P.time.sleep
        self.sleeps = []
        P.time.sleep = lambda s: self.sleeps.append(s)

    def tearDown(self):
        self.P.os.getloadavg, self.P.time.sleep = self._getload, self._sleep

    def guarded(self, loads, **kw):
        it = iter(loads)
        self.P.os.getloadavg = lambda: (next(it), 0.0, 0.0)
        calls = []

        def run():
            calls.append(1)
            return {"search_time_s": "1.0", "n": len(calls)}
        logs = []
        row = self.P.load_guarded_run(run, log=logs.append, **kw)
        return row, len(calls), logs

    def test_low_load_runs_once(self):
        row, n, logs = self.guarded([0.4])
        self.assertEqual((n, row["load_retries"], row["load_flag"], row["loadavg_1m"]), (1, 0, 0, "0.40"))
        self.assertEqual((self.sleeps, logs), ([], []))

    def test_limit_is_inclusive(self):
        row, n, _ = self.guarded([1.5])
        self.assertEqual((n, row["load_flag"]), (1, 0))

    def test_high_load_rerun_until_low(self):
        row, n, logs = self.guarded([3.0, 2.0, 1.0])
        self.assertEqual((n, row["n"], row["load_retries"], row["load_flag"], row["loadavg_1m"]), (3, 3, 2, 0, "1.00"))
        self.assertEqual(self.sleeps, [30.0, 30.0])
        self.assertEqual(len(logs), 2)

    def test_load_never_drops_flagged(self):
        row, n, logs = self.guarded([2.0, 2.5, 3.0], tries=3)
        self.assertEqual((n, row["load_retries"], row["load_flag"], row["loadavg_1m"]), (3, 2, 1, "3.00"))


if __name__ == "__main__":
    unittest.main()
