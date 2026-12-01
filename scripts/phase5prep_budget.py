#!/usr/bin/env python3
"""Phase 5 prep: full wall-time budget of EVERY planned Phase 5 run (review_5b blocker 2). Standard library only.
No search is run here; it reads results/phase5prep_pilot.csv and results/phase5_timing_calibration.csv.

Per-run time model (the same as results/phase5prep_pilot_summary.txt, DESIGN.md 7.8 rule P6):
  est = pilot 4-worker CPU time / calibration factor of the planner (median B / A) + load_time_s + setup_time_s,
  averaged per (map, K, w, planner, stratum); strata are equal shares of the Phase 5 sample (N / 4 each).
  Counter pass (4 workers): time = min(est, cap) x factor / 4 per run, cap = 2 L = 360 s (DESIGN 7.9).
  1-worker parts: time = min(est, L) per run, L = 180 s.
Parts:
  1 main grid, counter pass: 4 maps x K 1..4 x w {1, 2, 5} x 4 planners, h-scale 1.0, N = 100 per map
  2 RQ1 at h-scale 0.99, w = 1, LBA*, LBA*-strong, MeshA*, N = 100 per map, counter pass
    (proxy: the h-scale 1.0, w = 1 pilot times; h at 0.99 is 1% weaker, so this is a slight underestimate)
  3 sweeps A (omega x 0.75, x 1.5), B (L >= 6.5, L >= 8) and Control C (K = 1, h-scale 0.5714), AR0304SR and
    ht_0_hightown, w {1, 2}, 4 planners, N = 100 per map, counter pass
    (proxy: the K = 4 pilot times of the same map, w, planner, stratum, for all five sets; for Control C this is a
    deliberate overestimate, since its graph is the K = 1 graph)
  4 extra correctness set of DESIGN 7.2: 20 per map, w = 1, h-scale 0.99, K = 2..4 (random start speed needs K >= 2),
    4 planners, counter pass (proxy: mean over strata of the w = 1 pilot times)
  5 profiled sample (rule P4): first n_p per stratum, K 1..4, w = 1, LBA* and MeshA*, 1 worker, 1 run, x 1.18
    (largest measured profiling overhead 17.6%, results/phase5prep_heuristic_timer_summary.txt)
  6 timing pass: first 13 per stratum (52 per map), main grid, 1 worker, cap L; repeats per option
Options:
  A: timing 3 repeats (LBA*, LBA*-strong, MeshA*), LazyLBA* 1; profiled sample 5 per stratum
  B: timing 2 repeats, LazyLBA* 1; profiled sample 5 per stratum
  C: timing 2 repeats plus a third when the first two differ by more than 5% of their mean (rate from the
     calibration, 1 worker), median of 3 then, else mean of 2; LazyLBA* 1; profiled sample 3 per stratum
Not included: reruns of timing runs started at a load average above 1.5 (unknown count) and the --planner all
anchor control (about 10 pairs x 3 repeats at K = 1, a few minutes).
Output: results/phase5prep_budget_summary.txt

Part 2 (2026-11-09, the user's 14 h decision, DESIGN.md 7.9): plan14() computes the reduced protocol, split into a
daytime counter pass (2 workers, nice; the 4-worker calibration factor is used as the slowdown estimate) and night
timing chunks (1 worker), and pilot_page() estimates the power of the RQ2 timing Page test from the pilot (4-worker
times, exploratory only) scaled to the planned number of blocks.
"""

import csv
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import phase5prep as P  # noqa: E402

L_LIM = 180.0
CAP_COUNTER = 2 * L_LIM
N_PER_STRATUM = 25      # N = 100 per map
N_TIMING = 13           # per stratum
PROF_OVERHEAD = 1.18
MAPS = ("AR0304SR", "ht_0_hightown", "Moscow_0_512", "Labyrinth")
PL = ("lazylba", "lba", "lba_strong", "mesh")


def third_repeat_rate():
    rows = list(csv.DictReader(open(P.OUT["calib"])))
    by = {}
    for r in rows:
        if r["cond"] == "A" and r["status"] == "solved":
            by.setdefault((r["map"], r["test"], r["K"], r["planner"]), {})[r["rep"]] = float(r["search_time_s"])
    n = hit = 0
    for v in by.values():
        if len(v) == 3 and statistics.median(v.values()) >= P.SHORT_S:
            n += 1
            a, b = v["1"], v["2"]
            hit += abs(a - b) / ((a + b) / 2) > 0.05
    return hit, n


def main():
    fac = P.calib_factors()
    rows = list(csv.DictReader(open(P.OUT["pilot"])))
    est = {}
    for r in rows:
        e = float(r["search_time_s"]) / fac[r["planner"]] + float(r["load_time_s"]) + float(r["setup_time_s"])
        est.setdefault((r["map"], r["K"], r["w"], r["planner"], r["stratum"]), []).append(e)

    def t1(m, K, w, p, s, cap=L_LIM):        # one 1-worker run, mean over the pilot instances of the cell
        return statistics.mean(min(e, cap) for e in est[(m, str(K), w, p, str(s))])

    def tc(m, K, w, p, s):                    # one counter-pass run, its share of 4-worker wall time
        return statistics.mean(min(e, CAP_COUNTER) for e in est[(m, str(K), w, p, str(s))]) * fac[p] / 4.0

    W = ("1.0", "2.0", "5.0")
    S = (1, 2, 3, 4)
    h = {}
    h["1 main grid, counter pass (N = 100 per map, 4 workers, cap 360 s)"] = N_PER_STRATUM * sum(
        tc(m, K, w, p, s) for m in MAPS for K in (1, 2, 3, 4) for w in W for p in PL for s in S)
    h["2 RQ1 h-scale 0.99, w = 1, 3 planners (counter pass)"] = N_PER_STRATUM * sum(
        tc(m, K, "1.0", p, s) for m in MAPS for K in (1, 2, 3, 4) for p in ("lba", "lba_strong", "mesh") for s in S)
    sweep_w = lambda ws: N_PER_STRATUM * sum(tc(m, 4, w, p, s) for m in ("AR0304SR", "ht_0_hightown")
                                             for w in ws for p in PL for s in S)
    h["3a sweeps A and B, 4 sets, w = 1, 2 (counter pass)"] = 4 * sweep_w(("1.0", "2.0"))
    h["3b Control C, w = 1, 2 (counter pass)"] = sweep_w(("1.0", "2.0"))
    h["4 extra correctness set, 20 per map, K = 2..4 (counter pass)"] = 20 * sum(
        statistics.mean(tc(m, K, "1.0", p, s) for s in S) for m in MAPS for K in (2, 3, 4) for p in PL)

    def prof(n_p):
        return n_p * PROF_OVERHEAD * sum(t1(m, K, "1.0", p, s) for m in MAPS for K in (1, 2, 3, 4)
                                         for p in ("lba", "mesh") for s in S)

    one_rep = {p: N_TIMING * sum(t1(m, K, w, p, s) for m in MAPS for K in (1, 2, 3, 4) for w in W for s in S) for p in PL}
    core = one_rep["lba"] + one_rep["lba_strong"] + one_rep["mesh"]
    hit, n = third_repeat_rate()
    rate = hit / n
    fixed = sum(h.values())
    opts = {
        "A": dict(timing=3 * core + one_rep["lazylba"], prof=prof(5),
                  text="timing 3 repeats (LazyLBA* 1), profiled sample 5 per stratum"),
        "B": dict(timing=2 * core + one_rep["lazylba"], prof=prof(5),
                  text="timing 2 repeats (LazyLBA* 1), profiled sample 5 per stratum"),
        "C": dict(timing=(2 + rate) * core + one_rep["lazylba"], prof=prof(3),
                  text="timing 2 repeats + adaptive third (rate %.4f), LazyLBA* 1, profiled sample 3 per stratum" % rate),
    }
    out = ["Phase 5 prep, full Phase 5 budget (review_5b blocker 2): every planned run",
           "command: /usr/bin/python3 scripts/phase5prep_budget.py; inputs: results/phase5prep_pilot.csv, "
           "results/phase5_timing_calibration.csv; model and proxies: docstring of the script",
           "limit L = 180 s (timing and profiled runs), counter-pass cap 2 L = 360 s at 4 workers, --mem-limit-mb 6144",
           "calibration factors (4 / 1 worker): " + ", ".join("%s %.4f" % (P.NAME[p], fac[p]) for p in PL),
           "third-repeat rate (1 worker, runs >= 20 ms, repeats 1 and 2 differ by > 5%% of their mean): %d of %d = %.4f"
           % (hit, n, rate), "",
           "Parts that are the same in every option (hours of wall time):"]
    for k, v in h.items():
        out.append("  %-66s %6.2f h" % (k, v / 3600))
    out.append("  %-66s %6.2f h" % ("sum", fixed / 3600))
    out.append("")
    out.append("Timing pass, one repeat, 13 per stratum (52 per map), 1 worker: " +
               ", ".join("%s %.2f h" % (P.NAME[p], one_rep[p] / 3600) for p in PL))
    out.append("Profiled sample, 1 worker: 5 per stratum %.2f h, 3 per stratum %.2f h, 2 per stratum %.2f h"
               % (prof(5) / 3600, prof(3) / 3600, prof(2) / 3600))
    out.append("")
    out.append("Totals (every planned run):")
    tot = {}
    for k, o in opts.items():
        tot[k] = fixed + o["timing"] + o["prof"]
        out.append("  option %s: %s: timing %.2f h + profiled %.2f h + other parts %.2f h = %.2f h"
                   % (k, o["text"], o["timing"] / 3600, o["prof"] / 3600, fixed / 3600, tot[k] / 3600))
    out.append("")
    # pre-registered cuts for option C (DESIGN 7.9), applied in order while the total is above 30 h
    c = tot["C"]
    cc_w2 = sweep_w(("2.0",))
    steps = [("cut 1: no sweep timing (already none in the plan)", 0.0),
             ("cut 2: profiled sample 3 -> 2 per stratum", prof(3) - prof(2)),
             ("cut 3: Control C at w = 1 only", cc_w2)]
    out.append("Option C with the pre-registered cuts (total after each cut if it were applied; they are applied in order "
               "only while the total is above 30 h, so with these numbers none is needed):")
    for name, saving in steps:
        c -= saving
        out.append("  %-52s total %.2f h" % (name, c / 3600))
    out.append("  N = 100 per map and n = 13 per stratum are never cut.")
    out.append("Option C without sweeps A, B and Control C (the 'why' part of RQ2 then missing): %.2f h"
               % ((tot["C"] - h["3a sweeps A and B, 4 sets, w = 1, 2 (counter pass)"]
                   - h["3b Control C, w = 1, 2 (counter pass)"]) / 3600))
    out.append("Not included: reruns of timing runs started at a 1-minute load average above 1.5, and the anchor "
               "--planner all control (minutes).")
    out += [""] + plan14(est, fac, rate) + [""] + pilot_page()
    txt = "\n".join(out) + "\n"
    open(os.path.join(P.RES, "phase5prep_budget_summary.txt"), "w").write(txt)
    print(txt)


PLAN14 = dict(nc=12, nt=8, rq1=5, sweep=6, sweep_w=("1.0",), corr=5, prof=2, day_workers=2, rerun_reserve_h=0.5)


def plan14(est, fac, rate, cfg=PLAN14):
    """The 14 h protocol (DESIGN 7.9). Counter sample nc per stratum; timing sample nt per stratum nested in it.
    The timing pass gives the counters of LBA*, LBA*-strong and MeshA* on the timing sample, so the day pass runs
    all four planners only on the nc - nt counter-only instances, plus LazyLBA* on the timing sample."""
    W = ("1.0", "2.0", "5.0")
    S = (1, 2, 3, 4)
    Ks = (1, 2, 3, 4)
    dw = cfg["day_workers"]

    def t1(m, K, w, p, s, cap=L_LIM):
        return statistics.mean(min(e, cap) for e in est[(m, str(K), w, p, str(s))])

    def td(m, K, w, p, s):    # one day-pass run, its share of wall time with dw workers (slowdown = 4-worker factor)
        return statistics.mean(min(e, CAP_COUNTER) for e in est[(m, str(K), w, p, str(s))]) * fac[p] / dw

    day = {}
    day["D1 main grid, 4 planners, %d counter-only instances per stratum" % (cfg["nc"] - cfg["nt"])] = (
        (cfg["nc"] - cfg["nt"]) * sum(td(m, K, w, p, s) for m in MAPS for K in Ks for w in W for p in PL for s in S))
    day["D2 main grid, LazyLBA* on the %d timing instances per stratum" % cfg["nt"]] = (
        cfg["nt"] * sum(td(m, K, w, "lazylba", s) for m in MAPS for K in Ks for w in W for s in S))
    day["D3 RQ1 h-scale 0.99, w = 1, 3 planners, %d per stratum" % cfg["rq1"]] = (
        cfg["rq1"] * sum(td(m, K, "1.0", p, s) for m in MAPS for K in Ks for p in ("lba", "lba_strong", "mesh") for s in S))
    sw = cfg["sweep"] * sum(td(m, 4, w, p, s) for m in ("AR0304SR", "ht_0_hightown") for w in cfg["sweep_w"]
                            for p in PL for s in S)
    day["D4 sweeps A, B (4 sets) and Control C, AR0304SR + ht, w = %s, %d per stratum" % ("/".join(cfg["sweep_w"]),
                                                                                         cfg["sweep"])] = 5 * sw
    day["D5 extra correctness set, %d per map, K = 2..4" % cfg["corr"]] = cfg["corr"] * sum(
        statistics.mean(td(m, K, "1.0", p, s) for s in S) for m in MAPS for K in (2, 3, 4) for p in PL)
    night = {}
    core = cfg["nt"] * sum(t1(m, K, w, p, s) for m in MAPS for K in Ks for w in W for p in ("lba", "lba_strong", "mesh")
                           for s in S)
    night["N1 timing pass, %d per stratum (%d per map), 3 planners, 2 repeats + adaptive third" % (cfg["nt"], 4 * cfg["nt"])] = (2 + rate) * core
    night["N2 profiled sample, %d per stratum, LBA* and MeshA*" % cfg["prof"]] = cfg["prof"] * PROF_OVERHEAD * sum(
        t1(m, K, "1.0", p, s) for m in MAPS for K in Ks for p in ("lba", "mesh") for s in S)
    night["N3 reserve: day-pass and timing timeouts run again alone (cap 360 s)"] = cfg["rerun_reserve_h"] * 3600
    # B-015 guard (DESIGN 7.9): one ps snapshot (0.016 s measured) per timing or profiled run, and the hard cap of
    # 540 s of guard reruns + waits per night session, 2 sessions
    n_runs = 4 * 4 * cfg["nt"] * 12 * 3 * (2 + rate) + 4 * 4 * cfg["prof"] * 4 * 2
    night["N4 quiet-machine guard: ps snapshots (%d runs x 0.016 s) + rerun/wait cap 2 x 540 s" % n_runs] = (
        n_runs * 0.016 + 2 * 540.0)
    o = ["14 h protocol (the user's decision, 2026-11-09; DESIGN 7.9). Counter sample %d per stratum (%d per map), timing "
         "sample %d per stratum (%d per map), nested; day pass with %d workers under nice, night pass 1 worker:"
         % (cfg["nc"], 4 * cfg["nc"], cfg["nt"], 4 * cfg["nt"], dw)]
    for lab, d in (("day (user at work, laptop in use)", day), ("night (unattended, idle machine)", night)):
        o.append("  %s:" % lab)
        for k, v in d.items():
            o.append("    %-86s %5.2f h" % (k, v / 3600))
        o.append("    %-86s %5.2f h" % ("sum", sum(d.values()) / 3600))
    tot = (sum(day.values()) + sum(night.values())) / 3600
    o.append("  total: %.2f h (day %.2f h + night %.2f h); target about 14 h, hard cap 15 h" % (
        tot, sum(day.values()) / 3600, sum(night.values()) / 3600))
    o.append("  (day hours assume the 4-worker calibration slowdown also for 2 niced workers next to the user's own work;"
             " if the user loads the machine more, the day pass takes longer in wall time but its results do not change)")
    return o


def pilot_page():
    """Page's L over K = 1..4 on per-instance log(t_MeshA* / t_baseline) in the pilot (10 blocks per map and w,
    4-worker times, exploratory), alternative: the ratio falls as K grows. z scaled by sqrt(n / 10)."""
    rows = list(csv.DictReader(open(P.OUT["pilot"])))
    t = {(r["map"], r["test"], r["w"], r["K"], r["planner"]): float(r["search_time_s"]) for r in rows if r["status"] == "solved"}
    out = ["RQ2 timing Page test, power estimate from the pilot (exploratory: 4-worker times, 10 blocks per (map, w)); "
           "z for 'speedup grows with K'; one-sided Holm over 24 tests needs z >= 2.87 at the first step, 1.645 at the last:"]
    k = 4
    for base in ("lba", "lba_strong"):
        for m in MAPS:
            for w in ("1.0", "2.0", "5.0"):
                tests = sorted({key[1] for key in t if key[0] == m and key[2] == w})
                Lsum, n = 0.0, 0
                for te in tests:
                    try:
                        lr = [math.log(t[(m, te, w, str(K), "mesh")] / t[(m, te, w, str(K), base)]) for K in (1, 2, 3, 4)]
                    except (KeyError, ValueError, ZeroDivisionError):
                        continue
                    # rank of -log r (larger speedup = higher rank), average ranks for ties
                    v = [-x for x in lr]
                    order = sorted(range(k), key=lambda i: v[i])
                    ranks = [0.0] * k
                    i = 0
                    while i < k:
                        j = i
                        while j + 1 < k and v[order[j + 1]] == v[order[i]]:
                            j += 1
                        for q in range(i, j + 1):
                            ranks[order[q]] = (i + j) / 2.0 + 1
                        i = j + 1
                    Lsum += sum((K + 1) * ranks[K] for K in range(k))
                    n += 1
                if n == 0:
                    continue
                mu = n * k * (k + 1) ** 2 / 4.0
                sd = math.sqrt(n * k * k * (k + 1) * (k * k - 1) / 144.0)
                z = (Lsum - mu) / sd
                z32 = z * math.sqrt(32.0 / n)
                z52 = z * math.sqrt(52.0 / n)
                flag = "" if z32 >= 2.87 else ("  at risk (may be 'not shown' at 32 blocks)" if z32 >= 1.645 else "  likely 'not shown' at 32 blocks")
                out.append("  vs %-11s %-14s w = %s: blocks %2d  z = %5.2f; scaled z at 32 blocks %5.2f, at 52 blocks %5.2f%s"
                           % (P.NAME[base], m, w[0], n, z, z32, z52, flag))
    return out


if __name__ == "__main__":
    main()
