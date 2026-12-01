#!/usr/bin/env python3
"""Phase 5 analysis (DESIGN.md 7.5, 7.7, 7.9; review_5b.md wording rules). Reads ONLY the three Phase 5 files:
results/phase5_counter.csv (day pass D1 to D5 and N0 reruns: counters, costs, memory; its times are never used),
results/phase5_timing.csv (night pass N1: the only source of times), results/phase5_profiled.csv (night pass N2:
timer shares only). Writes results/phase5_summary.json, results/phase5_summary.md and images/phase5/*.png.

Run (needs numpy, scipy, matplotlib; the project venv has them):
    .venv/bin/python scripts/phase5_analyze.py

Rules kept here (each traced to the docs):
- Day-pass times never appear (review_5b wording 6). Times come from N1 (search_time_s, CPU time); N2 gives shares.
- Rows with status error are left out of every time and memory statistic (BUGS.md B-014); ok / timeout / error /
  memout / killed counts are reported for each file.
- Time of one planner run (DESIGN 7.9 option C): median of 3 if a third repeat exists, else mean of repeats 1 and 2.
  load_flag sensitivity (review_5b addendum): the same with flagged repeats removed (median of the clean repeats if
  3, mean if 2, the value if 1, missing if 0); the Page test then uses complete blocks only.
- RQ2 decision (DESIGN 7.7): Page's L on per-instance log(t_MeshA* / t_baseline) over K = 1..4, alternative
  "speedup grows with K", one-sided, Holm over 24 (map, w, baseline) tests, normal p and a permutation p (labels
  permuted within blocks, 100000 draws, seed 8701). H1 supported for a cell only if Holm rejects AND the median
  speedup at K = 4 is larger than at K = 1. A cell that does not reject: "not shown at n = <blocks>".
- Bootstrap 95% interval of a median: 10000 resamples, seed 8701 (same percentile convention as phase5prep.py).
- Counters (mechanism evidence, never the decision): counter sample = D1 (4 planners) + N1 repeat 1 counters
  (LBA*, LBA*-strong, MeshA*) + D2 (LazyLBA*), 48 instances per map. LazyLBA*: counters only.
"""

import csv
import json
import math
import os
import statistics
import sys
from collections import Counter, defaultdict

import numpy as np
from scipy import stats as sst
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
RES = os.path.join(ROOT, "results")
IMG = os.path.join(ROOT, "images", "phase5")
MAPS = ("AR0304SR", "ht_0_hightown", "Moscow_0_512", "Labyrinth")
KS = (1, 2, 3, 4)
WS = ("1.0", "2.0", "5.0")
BASES = ("lba", "lba_strong")
NAME = {"lba": "LBA*", "lba_strong": "LBA*-strong", "mesh": "MeshA*", "lazylba": "LazyLBA*"}
B_K = {1: 24.00, 2: 44.25, 3: 50.00, 4: 51.75}          # DESIGN 1.6, results/phase1_primitive_stats_step0.25.txt
B_SWEEP = {"A_omega0.75": 42.625, "main_K4": 51.75, "A_omega1.5": 59.625, "B_changeL6.5": 43.25, "B_changeL8": 36.875}
BOUND_H10 = 1.00672                                       # DESIGN 4.1 proved bound at h-scale 1.0
REL = 1e-5
SHORT_S = 0.020
SEED = 8701
NBOOT = 10000
NPERM = 100000
OK = ("solved", "no_path")
SAMPLER_SHARE = {"Moscow_0_512 4262": 0.28, "AR0304SR review_5 instance": 0.44, "ht_0_hightown 3556": 0.41}  # DESIGN 7.9 P4


# ------------------------------------------------------------------------------------------------ helpers
def load(name):
    path = os.path.join(RES, name)
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            r["S"] = json.loads(r["stats_json"]) if r["stats_json"] else {}
            rows.append(r)
    return rows


def status_class(st):
    if st in OK:
        return "ok"
    if st in ("timeout", "error", "memout", "killed"):
        return st
    return "other"


def med(v):
    return float(statistics.median(v)) if len(v) else None


def q(v, p):
    return float(np.percentile(v, p)) if len(v) else None


def boot_ci(vals, seed=SEED, n=NBOOT):
    a = np.asarray(vals, float)
    k = len(a)
    if k == 0:
        return (None, None)
    rng = np.random.default_rng(seed)
    meds = np.sort(np.median(a[rng.integers(0, k, size=(n, k))], axis=1))
    return float(meds[int(0.025 * n)]), float(meds[int(0.975 * n) - 1])


def holm(pvals):
    m = len(pvals)
    order = sorted(range(m), key=lambda i: pvals[i])
    adj = [0.0] * m
    run = 0.0
    for rank, i in enumerate(order):
        run = max(run, min(1.0, (m - rank) * pvals[i]))
        adj[i] = run
    return adj


_PERMS = None


def _perms(k):
    import itertools
    return np.array(list(itertools.permutations(range(k))))


def page_test(blocks, perm=True, seed=SEED, nperm=NPERM):
    """blocks: list of length-k sequences, the value that the alternative predicts to INCREASE with the level index.
    Returns dict(n, L, z, p_norm (one-sided), p_perm)."""
    blocks = [list(b) for b in blocks]
    n = len(blocks)
    if n == 0:
        return dict(n=0, L=None, z=None, p_norm=None, p_perm=None)
    k = len(blocks[0])
    R = np.array([sst.rankdata(b) for b in blocks])        # average ranks for ties
    w = np.arange(1, k + 1)
    L = float((R * w).sum())
    mu = n * k * (k + 1) ** 2 / 4.0
    sd = math.sqrt(n * k * k * (k + 1) * (k * k - 1) / 144.0)
    z = (L - mu) / sd
    out = dict(n=n, L=L, z=z, p_norm=float(sst.norm.sf(z)), p_perm=None)
    if perm:
        P = _perms(k)                                        # all k! label orders
        Lb = np.array([[(R[b][p] * w).sum() for p in P] for b in range(n)])   # n x k!
        rng = np.random.default_rng(seed)
        cnt = 0
        chunk = 20000
        done = 0
        while done < nperm:
            m = min(chunk, nperm - done)
            idx = rng.integers(0, len(P), size=(m, n))
            Ls = Lb[np.arange(n)[None, :], idx].sum(axis=1)
            cnt += int((Ls >= L - 1e-9).sum())
            done += m
        out["p_perm"] = (cnt + 1) / (nperm + 1)
    return out


def bstar(N, d):
    """Effective branching factor (AIMA 3.6.1, DESIGN 1.8): N + 1 = 1 + b + ... + b^d, bisection to 1e-6."""
    if not N or not d or N <= 0 or d <= 0:
        return None
    if N <= d:
        return 1.0

    def total(b):
        if abs(b - 1.0) < 1e-12:
            return float(d)
        lg = d * math.log(b)
        if lg > 700:
            return float("inf")
        return b * (b ** d - 1.0) / (b - 1.0)
    lo, hi = 1.0, float(N)
    while hi - lo > 1e-6:
        mid = (lo + hi) / 2
        if total(mid) < N:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def rel(a, b):
    return abs(a - b) / max(abs(a), abs(b), 1e-12)


def fmt(x, nd=3):
    if x is None:
        return "n/a"
    if isinstance(x, float) and (math.isnan(x) or math.isinf(x)):
        return "n/a"
    return ("%." + str(nd) + "f") % x


def fmt_p(p):
    if p is None:
        return "n/a"
    return "%.2e" % p if p < 1e-3 else "%.4f" % p


def mb(x):
    return None if x is None else x / 2 ** 20


# ------------------------------------------------------------------------------------------------ load
def main():
    os.makedirs(IMG, exist_ok=True)
    cnt_rows = load("phase5_counter.csv")
    tim_rows = load("phase5_timing.csv")
    pro_rows = load("phase5_profiled.csv")
    J = {"sources": ["results/phase5_counter.csv", "results/phase5_timing.csv", "results/phase5_profiled.csv"],
         "seeds": {"bootstrap": SEED, "permutation": SEED, "instance_draw": 8700, "correctness_set": 8702}}
    md = []

    # ---------------------------------------------------------------- integrity
    integ = {}
    for nm, rows in (("counter", cnt_rows), ("timing", tim_rows), ("profiled", pro_rows)):
        sc = Counter(status_class(r["status"]) for r in rows)
        st = Counter(r["status"] for r in rows)
        parts = Counter(r["part"] for r in rows)
        d = dict(rows=len(rows), status_class=dict(sc), status=dict(st), parts=dict(parts),
                 empty_stats=sum(1 for r in rows if not r["S"]))
        if nm != "counter":
            d["load_flag_1_rows"] = sum(1 for r in rows if r["load_flag"] == "1")
            d["load_flag_0_rows"] = sum(1 for r in rows if r["load_flag"] == "0")
            d["load_retries"] = dict(Counter(r["load_retries"] for r in rows))
        integ[nm] = d
    # N1 structure: repeats per planner run, third-repeat rule, counter equality across repeats
    reps = defaultdict(dict)
    for r in tim_rows:
        reps[(r["map"], r["test"], int(r["K"]), r["w"], r["planner"])][r["rep"]] = r
    n_runs = len(reps)
    third_present = sum(1 for v in reps.values() if "3" in v)
    third_due = third_wrong = 0
    ctr_mismatch = 0
    for v in reps.values():
        if "1" in v and "2" in v and all(v[x]["status"] == "solved" for x in ("1", "2")):
            a, b = float(v["1"]["search_time_s"]), float(v["2"]["search_time_s"])
            due = a + b > 0 and abs(a - b) / ((a + b) / 2) > 0.05
            third_due += due
            third_wrong += (due != ("3" in v))
        keys = ("expansions", "generated_nodes", "checked_cells", "cost_f64", "search_memory_bytes")
        base = v["1"]["S"]
        for x in v.values():
            if any(x["S"].get(k) != base.get(k) for k in keys):
                ctr_mismatch += 1
                break
    integ["timing"]["planner_runs"] = n_runs
    integ["timing"]["third_repeats_present"] = third_present
    integ["timing"]["third_repeats_due_by_rule"] = third_due
    integ["timing"]["third_repeat_rule_mismatches"] = third_wrong
    integ["timing"]["planner_runs_with_counter_or_cost_change_across_repeats"] = ctr_mismatch
    flagged_runs = sum(1 for v in reps.values() if any(x["load_flag"] == "1" for x in v.values()))
    all_flag_runs = sum(1 for v in reps.values() if all(x["load_flag"] == "1" for x in v.values()))
    integ["timing"]["planner_runs_with_any_flagged_repeat"] = flagged_runs
    integ["timing"]["planner_runs_with_all_repeats_flagged"] = all_flag_runs
    J["integrity"] = integ

    # ---------------------------------------------------------------- times per planner run (N1 only)
    def run_time(v, clean):
        rr = [x for k, x in sorted(v.items()) if x["status"] == "solved" and (not clean or x["load_flag"] == "0")]
        t = [float(x["search_time_s"]) for x in rr]
        if not t:
            return None
        if len(t) >= 3:
            return float(statistics.median(t))
        return float(sum(t) / len(t))

    T = {False: {}, True: {}}
    tstatus = {}
    stratum = {}
    for key, v in reps.items():
        for clean in (False, True):
            T[clean][key] = run_time(v, clean)
        sts = [x["status"] for x in v.values()]
        tstatus[key] = "timeout" if sum(s == "timeout" for s in sts) >= 2 else ("error" if "error" in sts else sts[0])
        stratum[(key[0], key[1])] = v["1"]["stratum"]

    # timeout rates per (map, K, w, planner) from the timing pass
    trate = {}
    for m in MAPS:
        for K in KS:
            for w in WS:
                for p in ("lba", "lba_strong", "mesh"):
                    ks = [k for k in reps if k[0] == m and k[2] == K and k[3] == w and k[4] == p]
                    trate["%s|%d|%s|%s" % (m, K, w, p)] = dict(n=len(ks), timeouts=sum(tstatus[k] == "timeout" for k in ks),
                                                             errors=sum(tstatus[k] == "error" for k in ks))
    J["timing_timeout_rates"] = trate
    tot_to = sum(v["timeouts"] for v in trate.values())

    # ---------------------------------------------------------------- RQ2
    def rq2(clean):
        TT = T[clean]
        cells = []
        for base in BASES:
            for m in MAPS:
                for w in WS:
                    tests = sorted({k[1] for k in reps if k[0] == m and k[3] == w}, key=int)
                    blocks, ids = [], []
                    perK = {K: [] for K in KS}
                    shortK = {K: 0 for K in KS}
                    nonshortK = {K: [] for K in KS}
                    for te in tests:
                        lr = []
                        for K in KS:
                            a, b = TT.get((m, te, K, w, "mesh")), TT.get((m, te, K, w, base))
                            if a is None or b is None or a <= 0 or b <= 0:
                                lr = None
                                break
                            lr.append(math.log(a / b))
                        for K in KS:
                            a, b = TT.get((m, te, K, w, "mesh")), TT.get((m, te, K, w, base))
                            if a and b and a > 0 and b > 0:
                                perK[K].append(a / b)
                                if a < SHORT_S or b < SHORT_S:
                                    shortK[K] += 1
                                else:
                                    nonshortK[K].append(a / b)
                        if lr is not None:
                            blocks.append([-x for x in lr])   # -log r = log speedup, predicted to grow with K
                            ids.append(te)
                    pg = page_test(blocks)
                    # non-short complete blocks (secondary)
                    ns_blocks = []
                    for te in ids:
                        ok_ = True
                        vals = []
                        for K in KS:
                            a, b = TT[(m, te, K, w, "mesh")], TT[(m, te, K, w, base)]
                            if a < SHORT_S or b < SHORT_S:
                                ok_ = False
                            vals.append(-math.log(a / b))
                        if ok_:
                            ns_blocks.append(vals)
                    pg_ns = page_test(ns_blocks, perm=False)
                    # Spearman b(K) vs log r (secondary)
                    xs = [B_K[K] for _ in blocks for K in KS]
                    ys = [-v for bl in blocks for v in bl]
                    sp = sst.spearmanr(xs, ys) if len(xs) > 2 else None
                    kd = {}
                    for K in KS:
                        r = perK[K]
                        lo, hi = boot_ci(r)
                        mr = med(r)
                        kd[K] = dict(n=len(r), median_ratio=mr, iqr=[q(r, 25), q(r, 75)], ci95_ratio=[lo, hi],
                                     speedup=(1 / mr if mr else None),
                                     speedup_ci95=[(1 / hi if hi else None), (1 / lo if lo else None)],
                                     short_pairs=shortK[K], median_ratio_nonshort=med(nonshortK[K]),
                                     n_nonshort=len(nonshortK[K]),
                                     median_t_mesh=med([TT[(m, te, K, w, "mesh")] for te in tests if TT.get((m, te, K, w, "mesh"))]),
                                     median_t_base=med([TT[(m, te, K, w, base)] for te in tests if TT.get((m, te, K, w, base))]))
                    cells.append(dict(base=base, map=m, w=w, blocks=pg["n"], L=pg["L"], z=pg["z"], p_norm=pg["p_norm"],
                                      p_perm=pg["p_perm"], K=kd, page_nonshort=pg_ns,
                                      spearman_b_logr=(None if sp is None else dict(rho=float(sp[0]), p=float(sp[1])))))
        adj = holm([c["p_norm"] for c in cells])
        adjp = holm([c["p_perm"] for c in cells])
        for c, a, ap in zip(cells, adj, adjp):
            c["p_holm"] = a
            c["p_perm_holm"] = ap
            grow = c["K"][4]["speedup"] > c["K"][1]["speedup"]
            c["speedup_K4_gt_K1"] = grow
            c["holm_reject"] = a < 0.05
            c["H1"] = "supported" if (a < 0.05 and grow) else "not shown at n = %d" % c["blocks"]
        # Wilcoxon per (map, K, w), Holm over 48 per baseline (DESIGN 7.5)
        wil = []
        for base in BASES:
            fam = []
            for m in MAPS:
                for K in KS:
                    for w in WS:
                        d = []
                        for te in sorted({k[1] for k in reps if k[0] == m and k[3] == w}, key=int):
                            a, b = TT.get((m, te, K, w, "mesh")), TT.get((m, te, K, w, base))
                            if a and b and a > 0 and b > 0:
                                d.append(math.log(b) - math.log(a))
                        res = sst.wilcoxon(d, zero_method="wilcox", correction=False, alternative="two-sided", method="approx") if len(d) > 5 else None
                        fam.append(dict(base=base, map=m, K=K, w=w, n=len(d), median_log_speedup=med(d),
                                        p=(float(res.pvalue) if res is not None else None)))
            ad = holm([f["p"] if f["p"] is not None else 1.0 for f in fam])
            for f, a in zip(fam, ad):
                f["p_holm"] = a
            wil += fam
        return cells, wil

    cells_all, wil_all = rq2(False)
    cells_clean, wil_clean = rq2(True)
    J["rq2"] = dict(all_rows=cells_all, load_flag0_only=cells_clean, wilcoxon_all_rows=wil_all,
                    wilcoxon_load_flag0_only=wil_clean)

    # per-stratum descriptive table (w = 1, review_5b wording 4)
    strat = {}
    for base in BASES:
        for m in MAPS:
            for s in ("1", "2", "3", "4"):
                for K in KS:
                    r = [T[False][(m, te, K, "1.0", "mesh")] / T[False][(m, te, K, "1.0", base)]
                         for (mm, te), ss in stratum.items() if mm == m and ss == s
                         and T[False].get((m, te, K, "1.0", "mesh")) and T[False].get((m, te, K, "1.0", base))]
                    strat["%s|%s|%s|%d" % (base, m, s, K)] = dict(n=len(r), median_ratio=med(r))
    J["rq2_per_stratum_w1_descriptive"] = strat

    # ---------------------------------------------------------------- counter sample
    C = {}   # (map, test, K, w, planner) -> stats (x = 1.0, set main)
    for r in cnt_rows:
        if r["set"] == "main" and r["part"] in ("D1", "D2") and r["S"]:
            C[(r["map"], r["test"], int(r["K"]), r["w"], r["planner"])] = r["S"]
    for key, v in reps.items():
        if "1" in v and v["1"]["S"]:
            C.setdefault(key, v["1"]["S"])
    # N0 reruns replace a day row that did not finish (none expected)
    n0 = [r for r in cnt_rows if r["part"] == "N0"]
    J["n0_reruns"] = len(n0)
    insts = defaultdict(set)
    for (m, te, K, w, p) in C:
        insts[m].add(te)
    J["counter_sample_instances_per_map"] = {m: len(insts[m]) for m in MAPS}

    def cok(s):
        return s and s.get("status") in OK and s.get("status") != "error"

    # ---------------------------------------------------------------- RQ1
    rq1 = {}
    d3 = defaultdict(dict)
    for r in cnt_rows:
        if r["part"] == "D3":
            d3[(r["map"], r["test"], int(r["K"]))][r["planner"]] = r["S"]
    pairs = len(d3)
    differ = differ32 = solved_mismatch = 0
    maxrel = maxrel32 = 0.0
    for k, v in d3.items():
        sol = {p: s.get("status") for p, s in v.items()}
        if len(set(sol.values())) > 1:
            solved_mismatch += 1
        cs = [s["cost_f64"] for s in v.values() if s.get("status") == "solved"]
        cs32 = [s["cost"] for s in v.values() if s.get("status") == "solved"]
        mr = max(rel(a, b) for a in cs for b in cs) if cs else 0.0
        mr32 = max(rel(a, b) for a in cs32 for b in cs32) if cs32 else 0.0
        maxrel, maxrel32 = max(maxrel, mr), max(maxrel32, mr32)
        differ += mr > REL
        differ32 += mr32 > REL
    rq1["h099"] = dict(pairs=pairs, planners=sorted({p for v in d3.values() for p in v}),
                      pairs_per_map={m: sum(1 for k in d3 if k[0] == m) for m in MAPS},
                      pairs_cost_differ_rel_1e5=differ, pairs_cost_differ_float_cost=differ32,
                      max_rel_diff_cost_f64=maxrel, max_rel_diff_cost=maxrel32, solved_flag_mismatch=solved_mismatch)
    # D5 correctness set
    d5 = defaultdict(dict)
    for r in cnt_rows:
        if r["part"] == "D5":
            d5[(r["map"], r["test"], int(r["K"]), r["start"], r["goal"])][r["planner"]] = r["S"]
    d5_diff = d5_flag = 0
    d5_max = 0.0
    for v in d5.values():
        if len({s.get("status") for s in v.values()}) > 1:
            d5_flag += 1
        cs = [s["cost_f64"] for s in v.values() if s.get("status") == "solved"]
        mr = max(rel(a, b) for a in cs for b in cs) if cs else 0.0
        d5_max = max(d5_max, mr)
        d5_diff += mr > REL
    rq1["correctness_set"] = dict(cases=len(d5), no_path_cases=sum(1 for v in d5.values() if all(s.get("status") == "no_path" for s in v.values())),
                                  planners=sorted({p for v in d5.values() for p in v}), cost_differ=d5_diff,
                                  solved_flag_mismatch=d5_flag, max_rel_diff=d5_max)
    # h-scale 1.0, w = 1, against C* = the h-scale 0.99 cost
    cstar = {k: v["lba"]["cost_f64"] for k, v in d3.items() if v.get("lba", {}).get("status") == "solved"}
    h10 = {}
    overall_max = (0.0, None)
    for m in MAPS:
        for K in KS:
            ks = [k for k in cstar if k[0] == m and k[2] == K]
            cell = dict(n=len(ks))
            for p in ("lba", "lba_strong", "mesh", "lazylba"):
                rs = []
                for k in ks:
                    s = C.get((m, k[1], K, "1.0", p))
                    if cok(s) and s.get("status") == "solved":
                        rs.append((s["cost_f64"] / cstar[k], k[1]))
                above = sum(1 for x, _ in rs if x > 1 + REL)
                cell[p] = dict(n=len(rs), above_Cstar=above, frac_above=(above / len(rs) if rs else None),
                               max_ratio=(max(x for x, _ in rs) if rs else None))
                for x, te in rs:
                    if x > overall_max[0]:
                        overall_max = (x, "%s test %s K=%d %s" % (m, te, K, NAME[p]))
            # LBA* vs MeshA* cost differences on the full 48-per-map counter sample, w = 1
            dif = 0
            nn = 0
            for te in insts[m]:
                a, b = C.get((m, te, K, "1.0", "lba")), C.get((m, te, K, "1.0", "mesh"))
                if cok(a) and cok(b) and a.get("status") == "solved" and b.get("status") == "solved":
                    nn += 1
                    dif += rel(a["cost_f64"], b["cost_f64"]) > REL
            cell["lba_vs_mesh_counter_sample"] = dict(n=nn, differ=dif)
            h10["%s|%d" % (m, K)] = cell
    rq1["h10"] = h10
    rq1["h10_max_ratio_over_all"] = dict(ratio=overall_max[0], where=overall_max[1], bound=BOUND_H10,
                                         within_bound=overall_max[0] <= BOUND_H10 * (1 + REL))
    # costs at w > 1 relative to w = 1 (paper Table 2 style), counter sample
    wcost = {}
    for p in ("lba", "lba_strong", "mesh", "lazylba"):
        for K in KS:
            for w in ("2.0", "5.0"):
                rs = []
                for m in MAPS:
                    for te in insts[m]:
                        a, b = C.get((m, te, K, w, p)), C.get((m, te, K, "1.0", p))
                        if cok(a) and cok(b) and a.get("status") == "solved" and b.get("status") == "solved":
                            rs.append(a["cost_f64"] / b["cost_f64"])
                wcost["%s|%d|%s" % (p, K, w)] = dict(n=len(rs), median=med(rs), max=(max(rs) if rs else None))
    rq1["cost_w_over_w1"] = wcost
    J["rq1"] = rq1

    # ---------------------------------------------------------------- b* (counter sample, all w)
    trace_len = {}
    for K in KS:
        path = os.path.join(ROOT, "data", "speed_K%d_control_set.txt" % K)
        if not os.path.exists(path):
            continue
        tl = {}
        cur_id, n_tr, mode = None, 0, None
        with open(path) as f:
            for line in f:
                if line.startswith("prim ID is:"):
                    cur_id = int(line.split(":")[1])
                elif line.startswith("collision is:"):
                    mode, n_tr = "trace", 0
                elif line.startswith("---"):
                    mode = None
                elif line.startswith("prim end"):
                    tl[cur_id] = n_tr
                    mode = None
                elif mode == "trace" and line.strip():
                    n_tr += 1
        trace_len[K] = tl
    BS = {}
    for (m, te, K, w, p), s in C.items():
        if not cok(s) or s.get("status") != "solved":
            continue
        N = s.get("generated_nodes")
        d = s.get("num_prims")
        e = dict(prim=bstar(N, d))
        if p == "mesh" and K in trace_len and s.get("path_prims"):
            try:
                dc = sum(trace_len[K][pid] - 1 for pid in s["path_prims"])
                e["cell"] = bstar(N, dc)
            except KeyError:
                pass
        BS[(m, te, K, w, p)] = e
    bsum = {}
    for w in WS:
        for K in KS:
            for p in ("lba", "lba_strong", "lazylba", "mesh"):
                for m in MAPS + ("all",):
                    v = [e["prim"] for k, e in BS.items() if k[2] == K and k[3] == w and k[4] == p and (m == "all" or k[0] == m) and e["prim"]]
                    vc = [e["cell"] for k, e in BS.items() if k[2] == K and k[3] == w and k[4] == p and (m == "all" or k[0] == m) and e.get("cell")]
                    bsum["%s|%d|%s|%s" % (w, K, p, m)] = dict(n=len(v), median_bstar=med(v), iqr=[q(v, 25), q(v, 75)],
                                                            median_bstar_cell=med(vc), n_cell=len(vc))
    # tie b* to RQ2: Spearman between log(b*_LBA* / b*_MeshA*,prim) (counter) and log speedup vs LBA* (timing), w = 1
    xs, ys = [], []
    for (m, te, K, w, p), tt in T[False].items():
        if p != "mesh" or w != "1.0":
            continue
        tb = T[False].get((m, te, K, w, "lba"))
        e1, e2 = BS.get((m, te, K, w, "lba")), BS.get((m, te, K, w, "mesh"))
        if tb and tt and e1 and e2 and e1["prim"] and e2["prim"]:
            xs.append(math.log(e1["prim"] / e2["prim"]))
            ys.append(math.log(tb / tt))
    sp = sst.spearmanr(xs, ys)
    xs2, ys2 = [], []
    for (m, te, K, w, p), tt in T[False].items():
        if p != "mesh" or w != "1.0":
            continue
        tb = T[False].get((m, te, K, w, "lba"))
        e1 = BS.get((m, te, K, w, "lba"))
        if tb and tt and e1 and e1["prim"]:
            xs2.append(e1["prim"])
            ys2.append(math.log(tb / tt))
    sp2 = sst.spearmanr(xs2, ys2)
    # per-instance generated-node ratio (the counter inside b*) vs log speedup, and Page trend of the b* gap over K
    xs3, ys3 = [], []
    for (m, te, K, w, p), tt in T[False].items():
        if p != "mesh" or w != "1.0":
            continue
        tb = T[False].get((m, te, K, w, "lba"))
        a1, a2 = C.get((m, te, K, w, "lba")), C.get((m, te, K, w, "mesh"))
        if tb and tt and a1 and a2:
            xs3.append(math.log(a1["generated_nodes"] / a2["generated_nodes"]))
            ys3.append(math.log(tb / tt))
    sp3 = sst.spearmanr(xs3, ys3)
    gap_blocks, lba_blocks = [], []
    for m in MAPS:
        for te in sorted(insts[m], key=int):
            g, l = [], []
            for K in KS:
                e1, e2 = BS.get((m, te, K, "1.0", "lba")), BS.get((m, te, K, "1.0", "mesh"))
                if not (e1 and e2 and e1["prim"] and e2["prim"]):
                    g = None
                    break
                g.append(math.log(e1["prim"] / e2["prim"]))
                l.append(e1["prim"])
            if g:
                gap_blocks.append(g)
                lba_blocks.append(l)
    pg_gap = page_test(gap_blocks, perm=False)
    pg_lba = page_test(lba_blocks, perm=False)
    J["bstar"] = dict(summary=bsum, nominal_b=B_K, b_cell_available=bool(trace_len),
                      page_bstar_gap_grows_w1=dict(blocks=pg_gap["n"], z=pg_gap["z"], p=pg_gap["p_norm"]),
                      page_bstar_lba_grows_w1=dict(blocks=pg_lba["n"], z=pg_lba["z"], p=pg_lba["p_norm"]),
                      spearman_log_gen_ratio_vs_log_speedup_lba_w1=dict(n=len(xs3), rho=float(sp3[0]), p=float(sp3[1])),
                      spearman_logratio_bstar_vs_log_speedup_lba_w1=dict(n=len(xs), rho=float(sp[0]), p=float(sp[1])),
                      spearman_bstar_lba_vs_log_speedup_lba_w1=dict(n=len(xs2), rho=float(sp2[0]), p=float(sp2[1])))

    # ---------------------------------------------------------------- mechanism counters (counter sample)
    mech = []
    for base in ("lba", "lba_strong", "lazylba"):
        metrics = ("checked_cells",) if base == "lazylba" else ("checked_cells", "generated_nodes", "expansions")
        for metric in metrics:
            for m in MAPS:
                for w in WS:
                    blocks = []
                    perK = {K: [] for K in KS}
                    for te in sorted(insts[m], key=int):
                        vals = []
                        for K in KS:
                            a, b = C.get((m, te, K, w, "mesh")), C.get((m, te, K, w, base))
                            if not (cok(a) and cok(b)) or not a.get(metric) or not b.get(metric):
                                vals = None
                                break
                            vals.append(math.log(b[metric] / a[metric]))
                            perK[K].append(a[metric] / b[metric])
                        if vals:
                            blocks.append(vals)
                    pg = page_test(blocks, perm=False)
                    mech.append(dict(kind="ratio_mesh_over_base", base=base, metric=metric, map=m, w=w, blocks=pg["n"],
                                     z=pg["z"], p_norm=pg["p_norm"],
                                     median_ratio={K: med(perK[K]) for K in KS}))
    for metric in ("finals_entries_scanned", "prune_finals_scanned", "jump_finals_scanned", "heuristic_calls_noninitial"):
        for m in MAPS:
            for w in WS:
                blocks = []
                perK = {K: [] for K in KS}
                perexp = {K: [] for K in KS}
                for te in sorted(insts[m], key=int):
                    vals = []
                    for K in KS:
                        a = C.get((m, te, K, w, "mesh"))
                        if not cok(a):
                            vals = None
                            break
                        vals.append(math.log1p(a.get(metric, 0)))
                        perK[K].append(a.get(metric, 0))
                        if a.get("expansions"):
                            perexp[K].append(a.get(metric, 0) / a["expansions"])
                    if vals:
                        blocks.append(vals)
                pg = page_test(blocks, perm=False)
                mech.append(dict(kind="mesh_count_grows", base="mesh", metric=metric, map=m, w=w, blocks=pg["n"],
                                 z=pg["z"], p_norm=pg["p_norm"], median={K: med(perK[K]) for K in KS},
                                 median_per_expansion={K: med(perexp[K]) for K in KS}))
    J["mechanism_counters"] = mech

    # ---------------------------------------------------------------- sweeps A, B and Control C (counters, w = 1)
    SW = defaultdict(dict)
    for r in cnt_rows:
        if r["part"] == "D4":
            SW[(r["set"], r["map"], r["test"])][r["planner"]] = r["S"]
    sweep_tests = {m: sorted({k[2] for k in SW if k[1] == m}, key=int) for m in ("AR0304SR", "ht_0_hightown")}

    def level(setname, m, te, p):
        if setname == "main_K4":
            return C.get((m, te, 4, "1.0", p))
        if setname == "main_K1":
            return C.get((m, te, 1, "1.0", p))
        return SW.get((setname, m, te), {}).get(p)

    sweeps = {}
    designs = {"A": ["A_omega0.75", "main_K4", "A_omega1.5"], "B": ["B_changeL8", "B_changeL6.5", "main_K4"],
               "C": ["main_K1", "C_control", "main_K4"]}
    for sw, levels in designs.items():
        for m, tests in sweep_tests.items():
            res = dict(levels=levels, b=[B_SWEEP.get(l, B_K[1] if l in ("main_K1", "C_control") else None) for l in levels])
            st_counts = {l: dict(Counter((level(l, m, te, "mesh") or {}).get("status") for te in tests)) for l in levels}
            res["status_mesh"] = st_counts
            for base in ("lba", "lba_strong", "lazylba"):
                metrics = ("checked_cells",) if base == "lazylba" else ("checked_cells", "generated_nodes", "expansions")
                for metric in metrics:
                    blocks = []
                    perl = {l: [] for l in levels}
                    for te in tests:
                        vals = []
                        for l in levels:
                            a, b = level(l, m, te, "mesh"), level(l, m, te, base)
                            if not (a and b and a.get("status") == "solved" and b.get("status") == "solved"):
                                vals = None
                                break
                            vals.append(math.log(b[metric] / a[metric]))
                        if vals:
                            blocks.append(vals)
                            for l, v in zip(levels, vals):
                                perl[l].append(math.exp(-v))
                    pg = page_test(blocks, perm=False) if sw != "C" else dict(n=len(blocks), z=None, p_norm=None)
                    res["%s|%s" % (base, metric)] = dict(blocks=len(blocks), z=pg["z"], p_norm=pg["p_norm"],
                                                         median_ratio_mesh_over_base={l: med(perl[l]) for l in levels})
            # absolute search effort per planner (expansions and generated nodes), median over complete instances
            for p in ("lba", "lba_strong", "mesh", "lazylba"):
                for metric in ("expansions", "generated_nodes"):
                    vv = {l: [] for l in levels}
                    for te in tests:
                        ss = [level(l, m, te, p) for l in levels]
                        if all(s and s.get("status") == "solved" for s in ss):
                            for l, s in zip(levels, ss):
                                vv[l].append(s[metric])
                    res["abs|%s|%s" % (p, metric)] = {l: med(vv[l]) for l in levels}
            # C* change against main K = 4 (sweeps A, B), w = 1 costs of LBA*
            if sw in ("A", "B"):
                cc = {}
                for l in levels:
                    if l == "main_K4":
                        continue
                    rs = []
                    for te in tests:
                        a, b = level(l, m, te, "lba"), level("main_K4", m, te, "lba")
                        if a and b and a.get("status") == "solved" and b.get("status") == "solved":
                            rs.append(a["cost_f64"] / b["cost_f64"])
                    cc[l] = dict(n=len(rs), median=med(rs), differ=sum(1 for x in rs if abs(x - 1) > REL))
                    # ratios on the unchanged-C* subset
                    sub = []
                    for te in tests:
                        a, b = level(l, m, te, "lba"), level("main_K4", m, te, "lba")
                        a2, b2 = level(l, m, te, "mesh"), level("main_K4", m, te, "mesh")
                        if a and b and a2 and b2 and all(s.get("status") == "solved" for s in (a, b, a2, b2)) and abs(a["cost_f64"] / b["cost_f64"] - 1) <= REL:
                            sub.append(a2["generated_nodes"] / a["generated_nodes"])
                    cc[l]["unchanged_Cstar_median_gen_ratio_mesh_over_lba"] = med(sub)
                    cc[l]["unchanged_Cstar_n"] = len(sub)
                res["Cstar_change"] = cc
            sweeps["%s|%s" % (sw, m)] = res
    J["sweeps"] = sweeps

    # ---------------------------------------------------------------- N2 profiled shares
    prof = {}
    for p in ("lba", "mesh"):
        for K in KS:
            for m in MAPS + ("all",):
                rr = [r["S"] for r in pro_rows if r["planner"] == p and int(r["K"]) == K and (m == "all" or r["map"] == m)
                      and r["status"] != "error" and r["S"].get("wall_time_corr_s")]
                rrc = [s for s, r in zip(rr, [r for r in pro_rows if r["planner"] == p and int(r["K"]) == K and (m == "all" or r["map"] == m)
                       and r["status"] != "error" and r["S"].get("wall_time_corr_s")]) if r["load_flag"] == "0"]

                def shares(lst):
                    h = [s["heuristic_time_corr_s"] / s["wall_time_corr_s"] for s in lst]
                    pr = [s["prune_finals_time_corr_s"] / s["wall_time_corr_s"] for s in lst]
                    ju = [s["jump_finals_time_corr_s"] / s["wall_time_corr_s"] for s in lst]
                    tot = [s["timed_total_corr_s"] / s["wall_time_corr_s"] for s in lst]
                    return dict(n=len(lst), heuristic_median=med(h), prune_median=med(pr), jump_median=med(ju),
                                timed_total_median=med(tot), rest_median=(1 - med(tot) if tot else None),
                                heuristic_mean=(float(np.mean(h)) if h else None), prune_mean=(float(np.mean(pr)) if pr else None),
                                jump_mean=(float(np.mean(ju)) if ju else None), timed_total_mean=(float(np.mean(tot)) if tot else None),
                                timed_total_iqr=[q(tot, 25), q(tot, 75)])
                d = shares(rr)
                d["load_flag0_only"] = shares(rrc)
                prof["%s|%d|%s" % (p, K, m)] = d
    J["n2_profiled"] = prof

    # ---------------------------------------------------------------- RQ3 memory
    mem = {}
    for w in WS:
        for K in KS:
            for p in ("lba", "lba_strong", "lazylba", "mesh"):
                for m in MAPS + ("all",):
                    ss = [s for (mm, te, KK, ww, pp), s in C.items() if KK == K and ww == w and pp == p and (m == "all" or mm == m)
                          and s.get("status") != "error" and cok(s)]
                    smb = [s["search_memory_bytes"] for s in ss if s.get("search_memory_bytes") is not None]
                    ci8 = [s["closed_count_initial"] * 8 for s in ss if s.get("closed_count_initial") is not None]
                    rss = [s["peak_rss_bytes"] for s in ss if s.get("peak_rss_bytes")]
                    mem["%s|%d|%s|%s" % (w, K, p, m)] = dict(
                        n=len(ss), search_memory_median=med(smb), search_memory_max=(max(smb) if smb else None),
                        closed_initial_x8_median=med(ci8), peak_rss_median=med(rss), peak_rss_max=(max(rss) if rss else None),
                        bitset_bytes=sorted({s.get("bitset_bytes") for s in ss}) if m != "all" else None,
                        fixed_table_bytes=sorted({s.get("fixed_table_bytes") for s in ss}) if m != "all" else None)
    ratio_mem = {}
    for w in WS:
        for K in KS:
            for base in ("lba", "lba_strong", "lazylba"):
                for m in MAPS + ("all",):
                    rs = []
                    for (mm, te, KK, ww, pp), s in C.items():
                        if pp == "mesh" and KK == K and ww == w and (m == "all" or mm == m):
                            b = C.get((mm, te, KK, ww, base))
                            if cok(s) and cok(b) and b.get("search_memory_bytes"):
                                rs.append(s["search_memory_bytes"] / b["search_memory_bytes"])
                    ratio_mem["%s|%d|%s|%s" % (w, K, base, m)] = dict(n=len(rs), median=med(rs), ci95=list(boot_ci(rs)) if rs else None)
    # Page trend on log(search_memory MeshA* / LBA*) (descriptive): does MeshA*'s memory advantage grow with K?
    mem_page = {}
    for w in WS:
        for m in MAPS:
            blocks = []
            for te in sorted(insts[m], key=int):
                vals = []
                for K in KS:
                    a, b = C.get((m, te, K, w, "mesh")), C.get((m, te, K, w, "lba"))
                    if not (cok(a) and cok(b)):
                        vals = None
                        break
                    vals.append(math.log(b["search_memory_bytes"] / a["search_memory_bytes"]))
                if vals:
                    blocks.append(vals)
            pg = page_test(blocks, perm=False)
            mem_page["%s|%s" % (w, m)] = dict(blocks=pg["n"], z=pg["z"], p_norm=pg["p_norm"])
    # RSS sanity: Spearman(search_memory + bitset + fixed tables, peak RSS) over all counter-sample runs
    xs, ys = [], []
    for s in C.values():
        if cok(s) and s.get("peak_rss_bytes"):
            xs.append(s["search_memory_bytes"] + s["bitset_bytes"] + s["fixed_table_bytes"])
            ys.append(s["peak_rss_bytes"])
    sp = sst.spearmanr(xs, ys)
    # setup / load times: night pass N1 only
    setup = {}
    for K in KS:
        for p in ("lba", "lba_strong", "mesh"):
            for m in MAPS:
                v = [x["S"]["setup_time_s"] for x in tim_rows if int(x["K"]) == K and x["planner"] == p and x["map"] == m and x["status"] != "error"]
                lt = [x["S"]["load_time_s"] for x in tim_rows if int(x["K"]) == K and x["planner"] == p and x["map"] == m and x["status"] != "error"]
                setup["%d|%s|%s" % (K, p, m)] = dict(n=len(v), setup_median=med(v), load_median=med(lt))
    J["rq3"] = dict(per_planner=mem, ratio_mesh_over_base=ratio_mem, page_mem_saving_vs_lba=mem_page,
                    rss_check=dict(n=len(xs), spearman_rho=float(sp[0]), p=float(sp[1]), max_rss=max(ys),
                                   frac_rss_ge_estimate=sum(1 for a, b in zip(xs, ys) if b >= a) / len(xs)),
                    setup_load_night_only=setup)

    # ---------------------------------------------------------------- write JSON
    def clean_keys(o):
        if isinstance(o, dict):
            return {str(k): clean_keys(v) for k, v in o.items()}
        if isinstance(o, list):
            return [clean_keys(v) for v in o]
        if isinstance(o, (np.floating,)):
            return float(o)
        if isinstance(o, (np.integer,)):
            return int(o)
        if isinstance(o, (np.bool_,)):
            return bool(o)
        return o
    with open(os.path.join(RES, "phase5_summary.json"), "w") as f:
        json.dump(clean_keys(J), f, indent=1, sort_keys=False)

    # ---------------------------------------------------------------- figures
    figs = make_figures(J, cells_all, BS, prof, mem, ratio_mem, sweeps, mech)
    J["figures"] = figs
    with open(os.path.join(RES, "phase5_summary.json"), "w") as f:
        json.dump(clean_keys(J), f, indent=1, sort_keys=False)

    # ---------------------------------------------------------------- markdown
    write_md(J, cells_all, cells_clean, tot_to)
    print("wrote results/phase5_summary.json, results/phase5_summary.md and %d figures in images/phase5/" % len(figs))


# ------------------------------------------------------------------------------------------------ figures
COL = {"lba": "#1f77b4", "lba_strong": "#d62728", "mesh": "#2ca02c", "lazylba": "#9467bd"}


def make_figures(J, cells, BS, prof, mem, ratio_mem, sweeps, mech):
    out = []
    plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3})
    # 1. RQ2 speedup vs K
    fig, axs = plt.subplots(3, 4, figsize=(13, 8.5), sharex=True)
    for i, w in enumerate(WS):
        for j, m in enumerate(MAPS):
            ax = axs[i][j]
            for base in BASES:
                c = [x for x in cells if x["base"] == base and x["map"] == m and x["w"] == w][0]
                y = [c["K"][K]["speedup"] for K in KS]
                lo = [c["K"][K]["speedup_ci95"][0] for K in KS]
                hi = [c["K"][K]["speedup_ci95"][1] for K in KS]
                off = -0.06 if base == "lba" else 0.06
                ax.errorbar(np.array(KS) + off, y, yerr=[np.array(y) - np.array(lo), np.array(hi) - np.array(y)],
                            marker="o", capsize=3, color=COL[base], label="vs %s" % NAME[base])
            zs = [x for x in cells if x["map"] == m and x["w"] == w]
            ax.axhline(1.0, color="grey", lw=0.8, ls="--")
            ax.set_title("%s, w = %s\nPage z: %s" % (m, w[0], ", ".join("%.1f%s" % (x["z"], "" if x["H1"] == "supported" else " (not shown)") for x in zs)), fontsize=8)
            if i == 2:
                ax.set_xlabel("K (speed levels)")
            ax.set_xticks(KS)
    fig.suptitle("RQ2: MeshA* runtime speedup vs K (night pass N1, CPU time, 32 instances per map, 95% bootstrap CI of the median)\n"
                 "Page z listed as vs LBA*, vs LBA*-strong; '(not shown)' = H1 not supported at n = 32")
    fig.supylabel("MeshA* speedup = 1 / median(t_MeshA* / t_baseline)")
    h_, l_ = axs[0][0].get_legend_handles_labels()
    fig.legend(h_, l_, loc="upper left", bbox_to_anchor=(0.01, 0.995), ncol=1, fontsize=9)
    fig.tight_layout(rect=(0.01, 0, 1, 0.94))
    p = os.path.join(IMG, "rq2_speedup_vs_K.png")
    fig.savefig(p, dpi=150)
    plt.close(fig)
    out.append(p)

    # 2. b* vs K
    bs = J["bstar"]["summary"]
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.5))
    ax = axs[0]
    ax2 = ax.twinx()
    ax2.plot(KS, [B_K[K] for K in KS], "k--", marker="s", label="nominal b(K) (right axis)")
    ax2.set_ylabel("nominal b(K): primitives per state")
    ax2.set_ylim(0, 60)
    ax2.grid(False)
    for p_ in ("lba", "mesh"):
        ax.plot(KS, [bs["1.0|%d|%s|all" % (K, p_)]["median_bstar"] for K in KS], marker="o", color=COL[p_],
                label="b* %s (d = primitives on path), median" % NAME[p_])
        for m in MAPS:
            ax.plot(KS, [bs["1.0|%d|%s|%s" % (K, p_, m)]["median_bstar"] for K in KS], color=COL[p_], alpha=0.25, lw=0.8)
    if J["bstar"]["b_cell_available"]:
        ax.plot(KS, [bs["1.0|%d|mesh|all" % K]["median_bstar_cell"] for K in KS], marker="^", color=COL["mesh"], ls=":",
                label="b*_cell MeshA* (d = extended cells on path)")
    ax.set_xticks(KS)
    ax.set_xlabel("K")
    ax.set_ylabel("effective branching factor b* (left axis)")
    gz = J["bstar"]["page_bstar_lba_grows_w1"]["z"]
    ax.set_title("b* (AIMA 3.6.1) and nominal b(K), w = 1, counter sample\n(thin lines: per map; b* LBA* grows with K, Page z = %.1f)" % gz)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=7, loc="center right")
    ax = axs[1]
    for m in MAPS:
        c = [x for x in cells if x["base"] == "lba" and x["map"] == m and x["w"] == "1.0"][0]
        rb = [bs["1.0|%d|lba|%s" % (K, m)]["median_bstar"] / bs["1.0|%d|mesh|%s" % (K, m)]["median_bstar"] for K in KS]
        sp = [c["K"][K]["speedup"] for K in KS]
        ax.plot(rb, sp, marker="o", label=m)
        for K, x, y in zip(KS, rb, sp):
            ax.annotate("K=%d" % K, (x, y), fontsize=7, xytext=(3, 3), textcoords="offset points")
    gg = J["bstar"]["page_bstar_gap_grows_w1"]
    ax.set_xlabel("median b*(LBA*) / median b*_prim(MeshA*)  (counters)")
    ax.set_ylabel("median speedup vs LBA* (night-pass time)")
    ax.set_title("b* gap vs measured speedup per (map, K), w = 1\n(within-instance Page z for the gap growing with K = %.1f)" % gg["z"])
    ax.legend(fontsize=7)
    fig.tight_layout()
    p = os.path.join(IMG, "bstar_vs_K.png")
    fig.savefig(p, dpi=150)
    plt.close(fig)
    out.append(p)

    # 3. sweeps A / B / Control C mechanism
    fig, axs = plt.subplots(2, 3, figsize=(13, 7.5))
    titles = {"A": "Sweep A (geometries, K = 4)", "B": "Sweep B (speed copies only, K = 4)", "C": "Control C (heuristic only)"}
    lab = {"A_omega0.75": "omega x0.75\nb=42.6", "main_K4": "main K=4\nb=51.75", "A_omega1.5": "omega x1.5\nb=59.6",
           "B_changeL8": "L>=8\nb=36.9", "B_changeL6.5": "L>=6.5\nb=43.25", "main_K1": "K=1, h x1\nb=24",
           "C_control": "K=1, h x0.571\nb=24"}
    for col, sw in enumerate(("A", "B", "C")):
        for row, metric in enumerate(("generated_nodes", "checked_cells")):
            ax = axs[row][col]
            for m, ls in (("AR0304SR", "-"), ("ht_0_hightown", "--")):
                res = sweeps["%s|%s" % (sw, m)]
                lv = res["levels"]
                for base in (("lba",) if metric == "generated_nodes" else ("lba", "lba_strong")):
                    d = res["%s|%s" % (base, metric)]
                    y = [d["median_ratio_mesh_over_base"][l] for l in lv]
                    nm = "LBA* (= LBA*-strong)" if metric == "generated_nodes" else NAME[base]
                    ax.plot(range(len(lv)), y, marker="o", ls=ls, color=COL[base],
                            label="%s / %s, %s (n=%d)" % (NAME["mesh"], nm, m, d["blocks"]))
                if metric == "checked_cells":
                    d = res["lazylba|checked_cells"]
                    ax.plot(range(len(lv)), [d["median_ratio_mesh_over_base"][l] for l in lv], marker="x", ls=ls,
                            color=COL["lazylba"], label="MeshA* / LazyLBA*, %s" % m)
                ax.set_xticks(range(len(lv)))
                ax.set_xticklabels([lab[l] for l in lv], fontsize=7)
            ax.set_yscale("log")
            ax.set_ylabel("median %s ratio (MeshA* / baseline)" % metric)
            ax.set_title("%s: %s" % (titles[sw], metric), fontsize=9)
            ax.legend(fontsize=6)
    fig.suptitle("Sweeps A, B and Control C: counter ratios (day pass, w = 1 only, 24 instances per map, secondary; lower = MeshA* does less work)")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    p = os.path.join(IMG, "sweeps_mechanism.png")
    fig.savefig(p, dpi=150)
    plt.close(fig)
    out.append(p)

    # 4. RQ2 mechanism: time vs counters vs K (w = 1)
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.5), sharey=True)
    for ax, base in zip(axs, BASES):
        for m, ls in zip(MAPS, ("-", "--", ":", "-.")):
            c = [x for x in cells if x["base"] == base and x["map"] == m and x["w"] == "1.0"][0]
            ax.plot(KS, [c["K"][K]["median_ratio"] for K in KS], color="k", ls=ls, marker="o", label="time (N1, night pass)" if m == MAPS[0] else None)
            for metric, cc in (("generated_nodes", "#ff7f0e"), ("checked_cells", "#17becf"), ("expansions", "#8c564b")):
                d = [x for x in mech if x["kind"] == "ratio_mesh_over_base" and x["base"] == base and x["metric"] == metric and x["map"] == m and x["w"] == "1.0"][0]
                ax.plot(KS, [d["median_ratio"][K] for K in KS], color=cc, ls=ls, marker=".", label=("%s (counters)" % metric) if m == MAPS[0] else None)
        ax.set_yscale("log")
        ax.set_xticks(KS)
        ax.set_xlabel("K")
        ax.set_title("MeshA* / %s, w = 1 (line style = map: AR, ht, Moscow, Labyrinth)" % NAME[base], fontsize=9)
        ax.axhline(1, color="grey", lw=0.8)
        ax.legend(fontsize=7)
    axs[0].set_ylabel("median per-instance ratio (lower = MeshA* better)")
    fig.tight_layout()
    p = os.path.join(IMG, "rq2_time_vs_counters.png")
    fig.savefig(p, dpi=150)
    plt.close(fig)
    out.append(p)

    # 5. RQ3 memory
    fig, axs = plt.subplots(1, 3, figsize=(14, 4.5))
    ax = axs[0]
    for p_ in ("lba", "lazylba", "mesh"):
        ax.plot(KS, [mem["1.0|%d|%s|all" % (K, p_)]["search_memory_median"] / 2 ** 20 for K in KS], marker="o", color=COL[p_],
                label="LBA* (= LBA*-strong)" if p_ == "lba" else NAME[p_])
    ax.set_yscale("log")
    ax.set_xticks(KS)
    ax.set_xlabel("K")
    ax.set_ylabel("median search_memory_bytes (MiB, log)")
    ax.set_title("RQ3 claim: search_memory_bytes, w = 1\n(all maps, counter sample)")
    ax.legend(fontsize=7)
    ax = axs[1]
    for base in ("lba", "lba_strong", "lazylba"):
        for m, ls in zip(MAPS, ("-", "--", ":", "-.")):
            ax.plot(KS, [ratio_mem["1.0|%d|%s|%s" % (K, base, m)]["median"] for K in KS], color=COL[base], ls=ls, marker=".",
                    label=("MeshA* / %s" % NAME[base]) if m == MAPS[0] else None)
    ax.set_yscale("log")
    ax.set_xticks(KS)
    ax.set_xlabel("K")
    ax.set_ylabel("median per-instance ratio")
    ax.set_title("search_memory MeshA* / baseline, w = 1\n(line style = map)")
    ax.legend(fontsize=7)
    ax = axs[2]
    for p_ in ("lba", "lazylba", "mesh"):
        nm = "LBA* (~ LBA*-strong)" if p_ == "lba" else NAME[p_]
        ax.plot(KS, [mem["1.0|%d|%s|all" % (K, p_)]["peak_rss_median"] / 2 ** 20 for K in KS], marker="o", color=COL[p_], label=nm + " median")
        ax.plot(KS, [mem["1.0|%d|%s|all" % (K, p_)]["peak_rss_max"] / 2 ** 20 for K in KS], ls=":", color=COL[p_], label=nm + " max")
    ax.set_yscale("log")
    ax.set_xticks(KS)
    ax.set_xlabel("K")
    ax.set_ylabel("peak RSS (MiB, log)")
    ax.set_title("Sanity check: process peak RSS, w = 1\n(includes bitset and tables)")
    ax.legend(fontsize=6, ncol=2)
    fig.tight_layout()
    p = os.path.join(IMG, "rq3_memory_vs_K.png")
    fig.savefig(p, dpi=150)
    plt.close(fig)
    out.append(p)

    # 6. N2 profile breakdown
    fig, ax = plt.subplots(figsize=(9, 4.8))
    x = np.arange(len(KS))
    wdt = 0.36
    for off, p_ in ((-wdt / 2, "lba"), (wdt / 2, "mesh")):
        h = np.array([prof["%s|%d|all" % (p_, K)]["heuristic_mean"] for K in KS])
        pr = np.array([prof["%s|%d|all" % (p_, K)]["prune_mean"] for K in KS])
        ju = np.array([prof["%s|%d|all" % (p_, K)]["jump_mean"] for K in KS])
        rest = 1 - h - pr - ju
        ax.bar(x + off, h, wdt, color="#e377c2", edgecolor="white", label="heuristic() incl. Finals scan" if p_ == "lba" else None)
        ax.bar(x + off, pr, wdt, bottom=h, color="#ff7f0e", edgecolor="white", label="prune Finals loop" if p_ == "lba" else None)
        ax.bar(x + off, ju, wdt, bottom=h + pr, color="#bcbd22", edgecolor="white", label="direct-jump Finals loop" if p_ == "lba" else None)
        ax.bar(x + off, rest, wdt, bottom=h + pr + ju, color="#c7c7c7", edgecolor="white", label="rest: heap, successors, collision checks" if p_ == "lba" else None)
        for xi, t in zip(x + off, h + pr + ju):
            ax.text(xi, 1.01, "%s\n%.2f" % ("LBA*" if p_ == "lba" else "MeshA*", t), ha="center", fontsize=7)
    ax.set_xticks(x)
    ax.set_xticklabels(["K = %d" % K for K in KS])
    ax.set_ylim(0, 1.15)
    ax.set_ylabel("mean share of wall_time_corr_s (timer, lower bound)")
    ax.set_title("N2 profiled sample: where the time goes (w = 1, 8 instances per map, 32 per bar; number = timed share)")
    ax.legend(fontsize=7, loc="center right")
    fig.tight_layout()
    p = os.path.join(IMG, "n2_profile_breakdown.png")
    fig.savefig(p, dpi=150)
    plt.close(fig)
    out.append(p)
    return [os.path.relpath(p, ROOT) for p in out]


# ------------------------------------------------------------------------------------------------ markdown
def write_md(J, cells, cells_clean, tot_to):
    I = J["integrity"]
    L = []
    a = L.append
    a("# Phase 5 summary (generated by scripts/phase5_analyze.py; do not edit by hand)")
    a("")
    a("Sources: results/phase5_counter.csv, results/phase5_timing.csv, results/phase5_profiled.csv only (no pooling with")
    a("any phase5prep file, DESIGN 7.9). Every time below is night-pass CPU time (search_time_s) from part N1. Day-pass")
    a("times are never used. Counters are deterministic and come from the counter sample (D1 + N1 repeat 1 + D2,")
    a("48 instances per map). Seeds: bootstrap and permutation 8701, instance draw 8700, correctness set 8702.")
    a("")
    a("## 1. Data integrity")
    a("")
    a("| file | rows | ok (solved or no_path) | timeout | error | memout | killed | load_flag = 1 rows |")
    a("|---|---|---|---|---|---|---|---|")
    for nm in ("counter", "timing", "profiled"):
        d = I[nm]
        sc = d["status_class"]
        a("| phase5_%s.csv | %d | %d | %d | %d | %d | %d | %s |" % (nm, d["rows"], sc.get("ok", 0), sc.get("timeout", 0), sc.get("error", 0),
                                                              sc.get("memout", 0), sc.get("killed", 0), d.get("load_flag_1_rows", "n/a (day pass)")))
    a("")
    a("- Status detail: counter %s; timing %s; profiled %s." % (I["counter"]["status"], I["timing"]["status"], I["profiled"]["status"]))
    a("- The no_path rows are real: Sweep A at omega x 0.75 removes sharp curves, so 9 of its 48 instances have no path for")
    a("  every planner (all four agree), and 4 of 60 correctness-set cases (random start and goal speed) have no path for every planner.")
    a("- B-014: there are 0 rows with status error, so the rule \"leave error rows out of time and memory statistics\" removes")
    a("  nothing; the script applies it anyway. N0 reruns (day runs that did not finish): %d." % J["n0_reruns"])
    t = I["timing"]
    a("- N1: %d planner runs (128 instances x 4 K x 3 w x 3 planners), %d rows = 2 repeats each + %d third repeats." % (t["planner_runs"], t["rows"], t["third_repeats_present"]))
    a("  The 5%% rule asks for %d third repeats; mismatches between the rule and the file: %d." % (t["third_repeats_due_by_rule"], t["third_repeat_rule_mismatches"]))
    a("  Counters, cost and search_memory_bytes are identical across the repeats of every planner run (runs with a change: %d)." % t["planner_runs_with_counter_or_cost_change_across_repeats"])
    a("- load_flag = 1: %d of %d N1 rows (%.1f%%), %d of %d N2 rows. N1 planner runs with at least one flagged repeat: %d;"
      % (t["load_flag_1_rows"], t["rows"], 100.0 * t["load_flag_1_rows"] / t["rows"], I["profiled"]["load_flag_1_rows"], I["profiled"]["rows"], t["planner_runs_with_any_flagged_repeat"]))
    a("  with all repeats flagged (dropped in the clean view): %d. The 1.0-core threshold of the guard comes from scaling the" % t["planner_runs_with_all_repeats_flagged"])
    a("  calibration linearly and is an assumption, not a measured bound (review_5b addendum).")
    a("- Timeouts in the timing pass (2 of 3 repeats at 180 s): %d in all 144 (map, K, w, planner) cells, so the censored view" % tot_to)
    a("  of DESIGN 7.5 is identical to the solved-by-both view and no cell is marked.")
    a("")

    # RQ1
    r1 = J["rq1"]
    h = r1["h099"]
    a("## 2. RQ1: correctness (counter pass)")
    a("")
    a("- h-scale 0.99, w = 1 (theorem check, DESIGN 4.1 and 5): %d of %d (instance, K) pairs differ (relative 1e-5) across"
      % (h["pairs_cost_differ_rel_1e5"], h["pairs"]))
    a("  %s, on 20 instances per map. Largest relative difference %.2e (cost_f64), %.2e (float cost). Solved-flag mismatches: %d."
      % (", ".join(NAME[p] for p in h["planners"]), h["max_rel_diff_cost_f64"], h["max_rel_diff_cost"], h["solved_flag_mismatch"]))
    a("  This is a check of the theorem on a sample; the claim of optimality rests on the proof, not on the sample size.")
    cs = r1["correctness_set"]
    a("- Extra correctness set (random start and goal speed, h-scale 0.99, 4 planners incl. LazyLBA*): %d of %d cases differ in"
      % (cs["cost_differ"], cs["cases"]))
    a("  cost, %d solved-flag mismatches, %d cases with no path for all planners, largest relative difference %.2e." % (cs["solved_flag_mismatch"], cs["no_path_cases"], cs["max_rel_diff"]))
    mx = r1["h10_max_ratio_over_all"]
    a("- h-scale 1.0, w = 1 (no equality claim; C* = the h-scale 0.99 cost, 20 instances per map): largest cost / C* over all")
    a("  planners and cells = %.6f (%s), %s the proved bound %.5f." % (mx["ratio"], mx["where"], "inside" if mx["within_bound"] else "ABOVE (bug)", mx["bound"]))
    a("")
    a("| map | K | n | LBA* above C* | LBA*-strong above C* | MeshA* above C* | LazyLBA* above C* | max cost/C* (any planner) | LBA* vs MeshA* cost differ (48-instance sample) |")
    a("|---|---|---|---|---|---|---|---|---|")
    for m in MAPS:
        for K in KS:
            c = r1["h10"]["%s|%d" % (m, K)]
            mxr = max((c[p]["max_ratio"] or 0) for p in ("lba", "lba_strong", "mesh", "lazylba"))
            a("| %s | %d | %d | %d | %d | %d | %d | %.6f | %d of %d |" % (m, K, c["n"], c["lba"]["above_Cstar"], c["lba_strong"]["above_Cstar"],
                                                                 c["mesh"]["above_Cstar"], c["lazylba"]["above_Cstar"], mxr,
                                                                 c["lba_vs_mesh_counter_sample"]["differ"], c["lba_vs_mesh_counter_sample"]["n"]))
    a("")
    a("Cost at w > 1 relative to w = 1 (median, max over the counter sample, all maps):")
    a("")
    a("| planner | K | w = 2 median | w = 2 max | w = 5 median | w = 5 max |")
    a("|---|---|---|---|---|---|")
    for p in ("lba", "lba_strong", "mesh", "lazylba"):
        for K in KS:
            c2, c5 = r1["cost_w_over_w1"]["%s|%d|2.0" % (p, K)], r1["cost_w_over_w1"]["%s|%d|5.0" % (p, K)]
            a("| %s | %d | %s | %s | %s | %s |" % (NAME[p], K, fmt(c2["median"], 4), fmt(c2["max"], 4), fmt(c5["median"], 4), fmt(c5["max"], 4)))
    a("")

    # RQ2
    a("## 3. RQ2: speed (night pass N1 only; the decision)")
    a("")
    a("Page's L on per-instance log(t_MeshA* / t_baseline) over K = 1..4, one-sided (speedup grows with K), Holm over the")
    a("24 (map, w, baseline) tests. Speedup = 1 / median ratio; [95% bootstrap interval]. H1 is supported only if Holm")
    a("rejects AND the K = 4 speedup is larger than the K = 1 speedup.")
    a("")
    a("| baseline | map | w | blocks | speedup K=1 | K=2 | K=3 | K=4 | Page z | p (normal) | p (perm.) | Holm p | H1 |")
    a("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for c in cells:
        sp = ["%.2f [%.2f, %.2f]" % (c["K"][K]["speedup"], c["K"][K]["speedup_ci95"][0], c["K"][K]["speedup_ci95"][1]) for K in KS]
        a("| %s | %s | %s | %d | %s | %s | %s | %s | %.2f | %s | %s | %s | %s |" % (NAME[c["base"]], c["map"], c["w"][0], c["blocks"], sp[0], sp[1], sp[2], sp[3],
                                                                         c["z"], fmt_p(c["p_norm"]), fmt_p(c["p_perm"]), fmt_p(c["p_holm"]), c["H1"]))
    a("")
    nsup = sum(1 for c in cells if c["H1"] == "supported")
    a("H1 supported in %d of 24 cells (all rows)." % nsup)
    ns = [c for c in cells if c["H1"] != "supported"]
    if ns:
        a("Cells where H1 is not supported (report wording: \"not shown at n = 32\", never \"no effect\"):")
        for c in ns:
            a("- %s, %s, w = %s: median ratio per K %s, intervals %s; Holm p %s; K = 4 speedup larger than K = 1: %s."
              % (NAME[c["base"]], c["map"], c["w"][0], ", ".join("%.3f" % c["K"][K]["median_ratio"] for K in KS),
                 ", ".join("[%.3f, %.3f]" % tuple(c["K"][K]["ci95_ratio"]) for K in KS), fmt_p(c["p_holm"]), c["speedup_K4_gt_K1"]))
            if c["holm_reject"] and not c["speedup_K4_gt_K1"]:
                a("  (Page rejects after Holm, but the median speedup at K = 4 is not larger than at K = 1, so the pre-registered H1 rule is not met.)")
    a("")
    a("Secondary (reported, not used for the decision): Page z on the non-short blocks only (both planners >= 20 ms at all K),")
    a("short pairs per K, and Spearman rho between b(K) and log r.")
    a("")
    a("| baseline | map | w | non-short blocks | Page z (non-short) | short pairs K=1..4 | Spearman rho(b, log r) |")
    a("|---|---|---|---|---|---|---|")
    for c in cells:
        pn = c["page_nonshort"]
        a("| %s | %s | %s | %d | %s | %s | %s |" % (NAME[c["base"]], c["map"], c["w"][0], pn["n"], fmt(pn["z"], 2),
                                              "/".join(str(c["K"][K]["short_pairs"]) for K in KS), fmt(c["spearman_b_logr"]["rho"], 3)))
    a("")
    # Wilcoxon
    wl = J["rq2"]["wilcoxon_all_rows"]
    nrej = {b: sum(1 for x in wl if x["base"] == b and x["p_holm"] < 0.05) for b in BASES}
    a("Wilcoxon signed-rank per (map, K, w) cell on log t_base - log t_MeshA*, two-sided, Holm over 48 per baseline:")
    a("rejects in %d of 48 cells against LBA* and %d of 48 against LBA*-strong." % (nrej["lba"], nrej["lba_strong"]))
    nrej_list = [x for x in wl if x["p_holm"] >= 0.05]
    if nrej_list:
        a("Cells that do not reject: " + "; ".join("%s %s K=%d w=%s (median log speedup %.3f, Holm p %s)" % (NAME[x["base"]], x["map"], x["K"], x["w"][0], x["median_log_speedup"], fmt_p(x["p_holm"])) for x in nrej_list) + ".")
    a("")
    # sensitivity
    a("### load_flag sensitivity (all N1 rows vs load_flag = 0 repeats only)")
    a("")
    a("| baseline | map | w | blocks all / clean | z all / clean | Holm p all / clean | K=1 speedup all / clean | K=4 speedup all / clean | H1 same? |")
    a("|---|---|---|---|---|---|---|---|---|")
    changed = 0
    for c, d in zip(cells, cells_clean):
        same = (c["H1"] == "supported") == (d["H1"] == "supported")
        changed += not same
        a("| %s | %s | %s | %d / %d | %.2f / %.2f | %s / %s | %.3f / %.3f | %.3f / %.3f | %s |" % (
            NAME[c["base"]], c["map"], c["w"][0], c["blocks"], d["blocks"], c["z"], d["z"], fmt_p(c["p_holm"]), fmt_p(d["p_holm"]),
            c["K"][1]["speedup"], d["K"][1]["speedup"], c["K"][4]["speedup"], d["K"][4]["speedup"], "yes" if same else "NO"))
    a("")
    a("Decisions that change when flagged repeats are removed: %d of 24." % changed)
    a("")
    # per stratum
    a("### Per-stratum median ratio t_MeshA* / t_base at w = 1 (descriptive only, 8 instances per stratum, no test)")
    a("")
    a("| baseline | map | stratum | K=1 | K=2 | K=3 | K=4 |")
    a("|---|---|---|---|---|---|---|")
    st = J["rq2_per_stratum_w1_descriptive"]
    for b in BASES:
        for m in MAPS:
            for s in "1234":
                a("| %s | %s | %s | %s |" % (NAME[b], m, s, " | ".join(fmt(st["%s|%s|%s|%d" % (b, m, s, K)]["median_ratio"]) for K in KS)))
    a("")
    # median times
    a("### Median CPU times per cell (night pass, seconds; MeshA* / LBA* / LBA*-strong)")
    a("")
    a("| map | w | K=1 | K=2 | K=3 | K=4 |")
    a("|---|---|---|---|---|---|")
    for m in MAPS:
        for w in WS:
            c1 = [x for x in cells if x["base"] == "lba" and x["map"] == m and x["w"] == w][0]
            c2 = [x for x in cells if x["base"] == "lba_strong" and x["map"] == m and x["w"] == w][0]
            a("| %s | %s | %s |" % (m, w[0], " | ".join("%.4f / %.4f / %.4f" % (c1["K"][K]["median_t_mesh"], c1["K"][K]["median_t_base"], c2["K"][K]["median_t_base"]) for K in KS)))
    a("")

    # b*
    bs = J["bstar"]
    a("## 4. Effective branching factor b* (counters, w = 1, median over the counter sample)")
    a("")
    a("| K | nominal b(K) | b* LBA* | b* LBA*-strong | b* LazyLBA* | b*_prim MeshA* | b*_cell MeshA* | b* LBA* / b*_prim MeshA* |")
    a("|---|---|---|---|---|---|---|---|")
    for K in KS:
        g = lambda p: bs["summary"]["1.0|%d|%s|all" % (K, p)]["median_bstar"]
        a("| %d | %.2f | %s | %s | %s | %s | %s | %s |" % (K, B_K[K], fmt(g("lba"), 4), fmt(g("lba_strong"), 4), fmt(g("lazylba"), 4), fmt(g("mesh"), 4),
                                                  fmt(bs["summary"]["1.0|%d|mesh|all" % K]["median_bstar_cell"], 4), fmt(g("lba") / g("mesh"), 3)))
    a("")
    a("Per map (w = 1, b* LBA* / b*_prim MeshA*):")
    a("")
    a("| map | K=1 | K=2 | K=3 | K=4 |")
    a("|---|---|---|---|---|")
    for m in MAPS:
        a("| %s | %s |" % (m, " | ".join("%s / %s" % (fmt(bs["summary"]["1.0|%d|lba|%s" % (K, m)]["median_bstar"], 4), fmt(bs["summary"]["1.0|%d|mesh|%s" % (K, m)]["median_bstar"], 4)) for K in KS)))
    a("")
    s1, s2 = bs["spearman_logratio_bstar_vs_log_speedup_lba_w1"], bs["spearman_bstar_lba_vs_log_speedup_lba_w1"]
    a("Link to RQ2 (w = 1, per (instance, K), pooled over maps): Spearman rho between log(b*_LBA* / b*_prim MeshA*) and the")
    a("log time speedup vs LBA* = %.3f (n = %d, p = %s); between b*_LBA* and the log speedup = %.3f (p = %s)." % (s1["rho"], s1["n"], fmt_p(s1["p"]), s2["rho"], fmt_p(s2["p"])))
    g1, g2, s3 = bs["page_bstar_gap_grows_w1"], bs["page_bstar_lba_grows_w1"], bs["spearman_log_gen_ratio_vs_log_speedup_lba_w1"]
    a("Within-instance trend over K (Page, w = 1, %d blocks pooled over maps): b*_LBA* grows with K, z = %.2f (p = %s); the gap" % (g2["blocks"], g2["z"], fmt_p(g2["p"])))
    a("log(b*_LBA* / b*_prim MeshA*) grows with K, z = %.2f (p = %s). The pooled per-instance correlations above are confounded by" % (g1["z"], fmt_p(g1["p"])))
    a("solution depth d (short paths give a large b* and a small speedup), so the within-instance trend is the fair link.")
    a("The node count inside b* is moderately linked to time: Spearman rho between log(generated_nodes LBA* / MeshA*) and the log time")
    a("speedup vs LBA* = %.3f (n = %d, p = %s)." % (s3["rho"], s3["n"], fmt_p(s3["p"])))
    a("b*_prim uses d = primitives on the path; b*_cell uses d = sum over path primitives of (collision-trace cells - 1),")
    a("an approximation of the number of extended cells on the MeshA* path (no cell count is in --stats-out).")
    a("")

    # mechanism
    a("## 5. Mechanism counters (counter sample, 48 blocks per map; evidence for the why, never the decision)")
    a("")
    a("Page z for \"MeshA*'s saving grows with K\" on log(counter_base / counter_MeshA*) and median ratio MeshA* / base per K:")
    a("")
    a("| baseline | counter | map | w | z | median ratio K=1 / 2 / 3 / 4 |")
    a("|---|---|---|---|---|---|")
    for x in J["mechanism_counters"]:
        if x["kind"] != "ratio_mesh_over_base":
            continue
        a("| %s | %s | %s | %s | %s | %s |" % (NAME[x["base"]], x["metric"], x["map"], x["w"][0], fmt(x["z"], 2), " / ".join(fmt(x["median_ratio"][K], 4) for K in KS)))
    a("")
    a("MeshA* Finals work (Page z for growth with K on log(1 + count); median count per expansion K=1 / 2 / 3 / 4):")
    a("")
    a("| counter | map | w | z | per expansion K=1 / 2 / 3 / 4 |")
    a("|---|---|---|---|---|")
    for x in J["mechanism_counters"]:
        if x["kind"] != "mesh_count_grows":
            continue
        a("| %s | %s | %s | %s | %s |" % (x["metric"], x["map"], x["w"][0], fmt(x["z"], 2), " / ".join(fmt(x["median_per_expansion"][K], 3) for K in KS)))
    a("")
    a("LazyLBA*: counters only, no runtime claim (review_5b wording 5); the DESIGN 7.5 runtime line for LazyLBA* is replaced")
    a("by the checked-cells comparison above (paper Figure 5).")
    a("")

    # sweeps
    a("## 6. Sweeps A, B and Control C (w = 1 only, 24 instances per map, secondary; counters, day pass)")
    a("")
    a("They support the why of RQ2; they do not decide it. Levels are ordered by b; Page z is on log(base / MeshA*).")
    a("")
    a("| sweep | map | levels (b) | baseline | counter | complete blocks | z | median ratio MeshA*/base per level |")
    a("|---|---|---|---|---|---|---|---|")
    for key, res in J["sweeps"].items():
        sw, m = key.split("|")
        for base in ("lba", "lba_strong", "lazylba"):
            for metric in ("generated_nodes", "checked_cells", "expansions"):
                k2 = "%s|%s" % (base, metric)
                if k2 not in res:
                    continue
                d = res[k2]
                a("| %s | %s | %s | %s | %s | %d | %s | %s |" % (sw, m, ", ".join("%s (%s)" % (l, b) for l, b in zip(res["levels"], res["b"])), NAME[base], metric,
                                                          d["blocks"], fmt(d["z"], 2), " / ".join(fmt(d["median_ratio_mesh_over_base"][l], 4) for l in res["levels"])))
    a("")
    a("Absolute search effort (median generated nodes over complete instances; Control C isolates the heuristic):")
    a("")
    a("| sweep | map | planner | generated nodes per level |")
    a("|---|---|---|---|")
    for key, res in J["sweeps"].items():
        sw, m = key.split("|")
        for p in ("lba", "mesh"):
            d = res["abs|%s|generated_nodes" % p]
            a("| %s | %s | %s | %s |" % (sw, m, NAME[p], " / ".join("%s: %s" % (l, fmt(d[l], 0)) for l in res["levels"])))
    a("")
    a("C* change against main K = 4 (w = 1 LBA* costs):")
    a("")
    a("| sweep | map | set | n | median C*(set)/C*(K=4) | differ > 1e-5 | median gen. ratio MeshA*/LBA* on unchanged-C* subset (n) |")
    a("|---|---|---|---|---|---|---|")
    for key, res in J["sweeps"].items():
        if "Cstar_change" not in res:
            continue
        sw, m = key.split("|")
        for l, d in res["Cstar_change"].items():
            a("| %s | %s | %s | %d | %s | %d | %s (%d) |" % (sw, m, l, d["n"], fmt(d["median"], 5), d["differ"], fmt(d["unchanged_Cstar_median_gen_ratio_mesh_over_lba"], 4), d["unchanged_Cstar_n"]))
    a("")

    # N2
    a("## 7. N2 profiled sample (w = 1, 8 instances per map; timer shares are a lower bound)")
    a("")
    a("Share of wall_time_corr_s (steady_clock, same profiled run). The sampler on the prep noinline build gave 0.28, 0.44")
    a("and 0.41 for the same three functions on three K = 4 instances (DESIGN 7.9 P4), so the timer share is low by about")
    a("0.07 to 0.12. Profiled runs are never used as search times.")
    a("")
    a("| planner | K | n | heuristic (median) | prune Finals | jump Finals | timed total (median) [IQR] | rest = heap, successors, collision (1 - median total) | timed total, load_flag 0 only |")
    a("|---|---|---|---|---|---|---|---|---|")
    for p in ("lba", "mesh"):
        for K in KS:
            d = J["n2_profiled"]["%s|%d|all" % (p, K)]
            a("| %s | %d | %d | %s | %s | %s | %s [%s, %s] | %s | %s |" % (NAME[p], K, d["n"], fmt(d["heuristic_median"]), fmt(d["prune_median"]), fmt(d["jump_median"]),
                                                                fmt(d["timed_total_median"]), fmt(d["timed_total_iqr"][0]), fmt(d["timed_total_iqr"][1]),
                                                                fmt(d["rest_median"]), fmt(d["load_flag0_only"]["timed_total_median"])))
    a("")
    a("Per map, MeshA* timed total share K=1 / 2 / 3 / 4:")
    a("")
    for m in MAPS:
        a("- %s: %s" % (m, " / ".join(fmt(J["n2_profiled"]["mesh|%d|%s" % (K, m)]["timed_total_median"]) for K in KS)))
    a("")

    # RQ3
    r3 = J["rq3"]
    a("## 8. RQ3: memory (counter sample; search_memory_bytes is the claim, peak RSS the check)")
    a("")
    a("| w | K | LBA* | LBA*-strong | LazyLBA* | MeshA* | MeshA*/LBA* median ratio [95% CI] | MeshA* closed_initial x 8 |")
    a("|---|---|---|---|---|---|---|---|")
    for w in WS:
        for K in KS:
            g = lambda p: r3["per_planner"]["%s|%d|%s|all" % (w, K, p)]["search_memory_median"]
            rr = r3["ratio_mesh_over_base"]["%s|%d|lba|all" % (w, K)]
            a("| %s | %d | %.2f MiB | %.2f MiB | %.2f MiB | %.2f MiB | %.3f [%.3f, %.3f] | %.2f MiB |" % (
                w[0], K, mb(g("lba")), mb(g("lba_strong")), mb(g("lazylba")), mb(g("mesh")), rr["median"], rr["ci95"][0], rr["ci95"][1],
                mb(r3["per_planner"]["%s|%d|mesh|all" % (w, K)]["closed_initial_x8_median"])))
    a("")
    a("Per map, MeshA*/LBA* median search_memory ratio at w = 1 (K=1 / 2 / 3 / 4) and Page z for \"saving grows with K\":")
    a("")
    for m in MAPS:
        a("- %s: %s; z = %s" % (m, " / ".join(fmt(r3["ratio_mesh_over_base"]["1.0|%d|lba|%s" % (K, m)]["median"]) for K in KS), fmt(r3["page_mem_saving_vs_lba"]["1.0|%s" % m]["z"], 2)))
    a("")
    a("Peak RSS (process peak, MiB; median / max over the counter sample, w = 1), bitset_bytes and fixed_table_bytes (MiB) per map:")
    a("")
    a("| K | planner | peak RSS median | peak RSS max | bitset (AR / ht / Moscow / Lab) | fixed tables (AR / ht / Moscow / Lab) |")
    a("|---|---|---|---|---|---|")
    for K in KS:
        for p in ("lba", "lba_strong", "lazylba", "mesh"):
            d = r3["per_planner"]["1.0|%d|%s|all" % (K, p)]
            bit = " / ".join(",".join("%.1f" % mb(x) for x in r3["per_planner"]["1.0|%d|%s|%s" % (K, p, m)]["bitset_bytes"]) for m in MAPS)
            fx = " / ".join(",".join("%.2f" % mb(x) for x in r3["per_planner"]["1.0|%d|%s|%s" % (K, p, m)]["fixed_table_bytes"]) for m in MAPS)
            a("| %d | %s | %.1f | %.1f | %s | %s |" % (K, NAME[p], mb(d["peak_rss_median"]), mb(d["peak_rss_max"]), bit, fx))
    a("")
    rc = r3["rss_check"]
    a("RSS check: Spearman rho between (search_memory + bitset + fixed tables) and peak RSS = %.3f over %d runs; peak RSS >= that"
      % (rc["spearman_rho"], rc["n"]))
    a("estimate in %.1f%% of runs; largest peak RSS %.1f MiB. --mem-limit-mb is a soft safety stop (B-014), RSS is not bounded by it." % (100 * rc["frac_rss_ge_estimate"], mb(rc["max_rss"])))
    a("")
    a("Setup and load time (night pass N1 only, median seconds, all maps pooled per K is in the JSON); K = 4, per map, setup MeshA* / LBA*:")
    a("")
    for m in MAPS:
        s = r3["setup_load_night_only"]
        a("- %s: setup %s / %s s, load %s / %s s" % (m, fmt(s["4|mesh|%s" % m]["setup_median"], 4), fmt(s["4|lba|%s" % m]["setup_median"], 4),
                                                    fmt(s["4|mesh|%s" % m]["load_median"], 4), fmt(s["4|lba|%s" % m]["load_median"], 4)))
    a("")
    a("## 9. Deviations and limits to state in the report")
    a("")
    a("- The user's 14 h budget (decided 2026-11-09, before any Phase 5 run) cut option C: counter sample 100 -> 48 per map,")
    a("  timing sample 52 -> 32, RQ1 at 0.99 100 -> 20, sweeps 100 -> 24 per map and w = 2 dropped, correctness set 20 -> 5,")
    a("  profiled sample 3 -> 2 per stratum, no LazyLBA* timing. Pre-registered deviation, not a reaction to results.")
    a("- Rule P6 (post-hoc feasibility rule; see BUGS.md B-013 for exactly what was known when it was written), the RQ2 wording fix of")
    a("  review_5b (after the Professor saw the pilot), the 4-worker pilot scaled by a factor, the reduced profiled sample.")
    a("- LazyLBA*: counters only. Sweeps: w = 1 only, 24 instances per map, secondary. Per-stratum tables: descriptive.")
    a("- The \"21 of 24 cells\" figure in DESIGN 7.9 was a projection (estimate), not a result; the measured count is above.")
    a("- The anchor control with --planner all (review_5b, not a blocker) is not in the Phase 5 files and was not run here.")
    a("")
    a("Figures: " + ", ".join(J["figures"]))
    a("")
    txt = "\n".join(L)
    assert "\u2014" not in txt
    with open(os.path.join(RES, "phase5_summary.md"), "w") as f:
        f.write(txt)


if __name__ == "__main__":
    main()
