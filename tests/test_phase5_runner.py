"""Tester's tests of the Phase 5 runner scripts/phase5_run.py (DESIGN.md 7.9, 14 h protocol). Standard library only.

The runner has no output-directory option, so these tests patch its module globals (OUT, STOP, LOG) to a temporary
directory and replace its job lists by a few tiny jobs (AR0304SR, stratum 1, K <= 2): nothing is written to results/.
os.getloadavg and time.sleep are patched to test the load guard without waiting.
Covered: planned counts per part (D1 3072, D2 1536, D3 960, D4 960, D5 240, N1 9216, N2 256); samples nested in the
DESIGN 7.2 draw (counter 12, timing 8 per stratum; pilot and calibration instances inside the timing sample); day
pass rows, nice column, resume without duplicates; STOP file; day timeouts rerun alone at night (N0); N1 interleaved
repeats and the option C third repeat; quiet-machine guard (other processes' cores, B-015 fix) with its budget and
the exclusion of the runner's own processes; --out-dir; B-016 (third repeat after a stop between repeat 2 and 3).
Default suite: about 15 s for this file.
"""

import argparse
import collections
import csv
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import phase5_run as R  # noqa: E402
import phase4_lib as PL  # noqa: E402

DAY_ALL = R.day_jobs()
NIGHT_ALL = R.night_jobs()
KEY = R.KEY


def tiny_day():
    return [j for j in DAY_ALL if j["map"] == "AR0304SR" and j["stratum"] in (0, 1) and int(j["K"]) <= 2
            and float(j["w"]) in (1.0, 5.0)][:16]


def tiny_night():
    n1 = [j for j in NIGHT_ALL if j["part"] == "N1" and j["map"] == "AR0304SR" and j["stratum"] == 1
          and int(j["K"]) <= 2 and float(j["w"]) == 5.0][:3]
    n2 = [j for j in NIGHT_ALL if j["part"] == "N2" and j["map"] == "AR0304SR" and j["stratum"] == 1
          and int(j["K"]) <= 1][:1]
    return n1 + n2


def rows(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def keys(rs):
    return collections.Counter(tuple(r[k] for k in KEY) for r in rs)


class PlanCounts(unittest.TestCase):
    def test_counts_match_design_7_9(self):
        n = collections.Counter()
        for j in DAY_ALL:
            n[j["part"]] += len(j["planners"])
        for j in NIGHT_ALL:
            n[j["part"]] += len(j["planners"]) * (2 if j["part"] == "N1" else 1)
        self.assertEqual(dict(n), {"D1": 3072, "D2": 1536, "D3": 960, "D4": 960, "D5": 240, "N1": 9216, "N2": 256})

    def test_samples_nested_in_the_design_draw(self):
        cnt, tim = set(), set()
        for m in R.MAPS:
            for s, ins in R.draw(m).items():
                ref = PL.phase5_stratum_draw(m, s, 50)[1]
                self.assertEqual([d["test"] for d in ins], [d["test"] for d in ref[:12]])
                cnt |= {(m, s, d["test"]) for d in ins}
                tim |= {(m, s, d["test"]) for d in ins[:8]}
        n1 = {(j["map"], j["stratum"], j["test"]) for j in NIGHT_ALL if j["part"] == "N1"}
        d1 = {(j["map"], j["stratum"], j["test"]) for j in DAY_ALL if j["part"] == "D1"}
        self.assertEqual(n1, tim)
        self.assertFalse(d1 & n1)
        self.assertEqual(d1 | n1, cnt)
        for name in ("phase5prep_pilot.csv", "phase5_timing_calibration.csv"):
            got = {(r["map"], int(r["stratum"]), int(r["test"])) for r in rows(os.path.join(ROOT, "results", name))}
            if got:
                self.assertTrue(got <= tim, name)


class RunnerScratch(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="tester_p5run_")
        self.saved = (R.OUT, R.STOP, R.LOG, R.day_jobs, R.night_jobs, R.CAP_DAY, R.os.getloadavg, R.time.sleep,
                      R.Guard.measure, R.GUARD_BUDGET_S)
        R.OUT = {k: os.path.join(self.tmp, os.path.basename(v)) for k, v in R.OUT.items()}
        R.STOP = os.path.join(self.tmp, "phase5_STOP")
        R.LOG = os.path.join(self.tmp, "phase5_run.log")
        R.day_jobs, R.night_jobs = tiny_day, tiny_night
        self.load = [0.5]
        R.os.getloadavg = lambda: (self.load.pop(0) if len(self.load) > 1 else self.load[0], 0.0, 0.0)
        R.time.sleep = lambda s: None
        # the quiet-machine guard (B-015 fix): a fixed sequence of "other processes' cores", default quiet
        self.other = [0.0]
        R.Guard.measure = lambda g: (self.other.pop(0) if len(self.other) > 1 else self.other[0], 1.0)
        self.log = lambda msg: None

    def tearDown(self):
        (R.OUT, R.STOP, R.LOG, R.day_jobs, R.night_jobs, R.CAP_DAY, R.os.getloadavg, R.time.sleep,
         R.Guard.measure, R.GUARD_BUDGET_S) = self.saved
        shutil.rmtree(self.tmp, ignore_errors=True)

    def args(self, **kw):
        a = dict(workers=1, nice=10, max_hours=10.0, dry_run=False)
        a.update(kw)
        return argparse.Namespace(**a)

    def planned_day(self):
        return sum(len(j["planners"]) for j in tiny_day())

    def test_day_pass_rows_and_resume(self):
        R.day_pass(self.args(), self.log)
        rs = rows(R.OUT["counter"])
        self.assertEqual(len(rs), self.planned_day())
        self.assertEqual(max(keys(rs).values()), 1)
        self.assertEqual({r["nice"] for r in rs}, {"10"})
        self.assertEqual({r["pass"] for r in rs}, {"day"})
        self.assertTrue(all(r["stats_json"] for r in rs))
        # resume after losing the last rows: only the lost ones are run again
        with open(R.OUT["counter"], newline="") as f:
            lines = f.read().splitlines(True)
        with open(R.OUT["counter"], "w", newline="") as f:
            f.writelines(lines[:-5])
        R.day_pass(self.args(), self.log)
        rs2 = rows(R.OUT["counter"])
        self.assertEqual(len(rs2), self.planned_day())
        self.assertEqual(max(keys(rs2).values()), 1)

    def test_stop_file_starts_nothing(self):
        open(R.STOP, "w").close()
        R.day_pass(self.args(), self.log)
        self.assertEqual(rows(R.OUT["counter"]), [])

    def test_day_timeouts_rerun_alone_at_night(self):
        R.CAP_DAY = 0.002
        R.day_pass(self.args(), self.log)
        to = [r for r in rows(R.OUT["counter"]) if r["status"] == "timeout"]
        self.assertGreater(len(to), 0)
        R.CAP_DAY = 360.0
        R.night_pass(self.args(), self.log)
        rs = rows(R.OUT["counter"])
        n0 = [r for r in rs if r["part"] == "N0"]
        self.assertEqual(len(n0), len(to))
        self.assertEqual({r["status"] for r in n0}, {"solved"})
        self.assertEqual({r["nice"] for r in n0}, {"0"})
        self.assertEqual(sorted((r["set"], r["test"], r["K"], r["w"], r["x"], r["planner"]) for r in n0),
                         sorted((r["set"], r["test"], r["K"], r["w"], r["x"], r["planner"]) for r in to))
        # a second night does not rerun them again
        R.night_pass(self.args(), self.log)
        self.assertEqual(len([r for r in rows(R.OUT["counter"]) if r["part"] == "N0"]), len(to))

    def test_night_repeats_interleaved_and_third_rule(self):
        R.night_pass(self.args(), self.log)
        rs = rows(R.OUT["timing"])
        n1 = [j for j in tiny_night() if j["part"] == "N1"]
        self.assertEqual(sum(r["rep"] in ("1", "2") for r in rs), 2 * 3 * len(n1))
        self.assertEqual([(r["planner"], r["rep"]) for r in rs[:6]],
                         [(p, rep) for rep in ("1", "2") for p in R.CORE3])
        g = collections.defaultdict(dict)
        for r in rs:
            g[tuple(r[k] for k in KEY[:-1])][r["rep"]] = r
        for k, v in g.items():
            a, b = float(v["1"]["search_time_s"]), float(v["2"]["search_time_s"])
            self.assertEqual("3" in v, abs(a - b) / ((a + b) / 2) > 0.05, k)
        self.assertEqual(len(rows(R.OUT["profiled"])), 2)
        self.assertTrue(all("timed_total_corr_s" in r["stats_json"] for r in rows(R.OUT["profiled"])))

    def test_load_guard(self):
        """B-015 fix: a run with more than 1.0 other cores is run again (3 starts, 10 s waits, none after the
        last); a run that stays noisy is kept with load_flag 1; the guard values go into stats_json."""
        waits = []
        R.time.sleep = lambda s: waits.append(s)
        self.other = [2.0, 1.5, 0.3]          # first run: 2 noisy starts, then quiet
        R.night_pass(self.args(), self.log)
        rs = rows(R.OUT["timing"])
        self.assertEqual((rs[0]["load_retries"], rs[0]["load_flag"]), ("2", "0"))
        self.assertEqual(rs[1]["load_retries"], "0")
        self.assertEqual(waits, [10.0, 10.0])
        j = __import__("json").loads(rs[0]["stats_json"])
        self.assertEqual((j["runner_other_cores"], j["runner_guard_wait_s"]), (0.3, 20.0))
        self.assertEqual(len(rs), len({tuple(r[k] for k in KEY) for r in rs}))  # reruns write no extra rows

    def test_load_guard_always_noisy_and_budget(self):
        waits = []
        R.time.sleep = lambda s: waits.append(s)
        self.other = [5.0]                    # never quiet
        R.GUARD_BUDGET_S = 25.0               # room for about 2 waits in this session
        R.night_pass(self.args(), self.log)
        rs = rows(R.OUT["timing"]) + rows(R.OUT["profiled"])
        self.assertTrue(rs)
        self.assertEqual({r["load_flag"] for r in rs}, {"1"})
        self.assertLessEqual(sum(waits), 25.0 + 10.0)
        self.assertEqual(rs[-1]["load_retries"], "0")   # budget used up: kept at once, flagged

    def test_other_cores_excludes_the_runner_and_its_children(self):
        me = os.getpid()
        a = (100.0, {me: (1, 10.0), 50001: (me, 0.0), 50002: (50001, 1.0), 60001: (1, 3.0), 60002: (1, 7.0)})
        b = (102.0, {me: (1, 11.0), 50001: (me, 2.0), 50002: (50001, 4.0), 60001: (1, 4.0), 60003: (1, 0.6)})
        # others: 60001 +1.0, 60003 new 0.6 (counted whole); 60002 gone (ignored); mine: me, 50001, 50002
        self.assertAlmostEqual(R.other_cores(a, b), (1.0 + 0.6) / 2.0)
        self.assertEqual(R.own_pids(a[1]), {me, 50001, 50002})

    def test_out_dir_option(self):
        saved = (R.OUT, R.STOP, R.LOG)
        d = os.path.join(self.tmp, "od")
        R.set_out_dir(d)
        try:
            self.assertTrue(all(os.path.dirname(v) == d for v in R.OUT.values()))
            self.assertEqual((os.path.dirname(R.STOP), os.path.dirname(R.LOG)), (d, d))
        finally:
            R.OUT, R.STOP, R.LOG = saved

    def test_b016_third_repeat_after_stop_between_repeat_2_and_3(self):
        R.night_pass(self.args(), self.log)
        rs = rows(R.OUT["timing"])
        need = len([r for r in rs if r["rep"] == "3"])
        if need == 0:  # make one: write repeat 2 of the first run 20% slower than repeat 1
            for r in rs:
                if r["rep"] == "2":
                    r1 = [x for x in rs if x["rep"] == "1" and x["planner"] == r["planner"] and x["test"] == r["test"]
                          and x["K"] == r["K"] and x["w"] == r["w"]][0]
                    r["search_time_s"] = repr(1.2 * float(r1["search_time_s"]))
                    break
        kept = [r for r in rs if r["rep"] != "3"]
        with open(R.OUT["timing"], "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=R.FIELDS)
            w.writeheader()
            w.writerows(kept)
        R.night_pass(self.args(), self.log)
        self.assertGreaterEqual(len([r for r in rows(R.OUT["timing"]) if r["rep"] == "3"]), max(need, 1))


if __name__ == "__main__":
    unittest.main()
