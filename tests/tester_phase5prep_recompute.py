"""Tester's independent recomputation of the Phase 5 prep numbers from the raw CSVs (standard library only).

It does not import scripts/phase5prep.py. It reads only the raw CSVs in results/ and the rules in DESIGN 7.8:
  calibration: results/phase5_timing_calibration.csv (rule P1)
  K = 1 anchor: results/phase5prep_k1_anchor.csv (rule P3), counters also checked against the Phase 0 raw files
  pilot:        results/phase5prep_pilot.csv (rules P5, P6), timeout rates, peak RSS, projection
Output: results/tester_phase5prep_recompute.txt
Usage: /usr/bin/python3 tests/tester_phase5prep_recompute.py
"""
import csv
import os
import random
import re
import statistics as st

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
RES = os.path.join(ROOT, "results")
SHORT = 0.020
OUT = []


def p(s=""):
    OUT.append(s)
    print(s)


def boot(vals, seed=12345, n=10000):
    rng = random.Random(seed)
    m = sorted(st.median([rng.choice(vals) for _ in vals]) for _ in range(n))
    return m[int(0.025 * n)], m[int(0.975 * n) - 1]


def calib():
    rows = list(csv.DictReader(open(os.path.join(RES, "phase5_timing_calibration.csv"))))
    p("== Calibration (rule P1): rows %d" % len(rows))
    g = {}
    for r in rows:
        g.setdefault((r["map"], r["test"], r["K"], r["planner"]), {}).setdefault(r["cond"], []).append(r)
    p("planner runs %d; reps per (run, cond) %s" % (len(g), sorted({len(v) for d in g.values() for v in d.values()})))
    med = {}
    for k, d in g.items():
        a, b = d.get("A", []), d.get("B", [])
        if len(a) == 3 and len(b) == 3 and all(z["status"] == "solved" for z in a + b):
            med[k] = (st.median(float(z["search_time_s"]) for z in a), st.median(float(z["search_time_s"]) for z in b))
    p("runs solved in all 6: %d (not: %d)" % (len(med), len(g) - len(med)))
    fac = {}
    for pl in ("lazylba", "lba", "lba_strong", "mesh"):
        v = [b / a for k, (a, b) in med.items() if k[3] == pl and a >= SHORT]
        fac[pl] = st.median(v)
        p("  %-10s n = %d  B/A median %.4f" % (pl, len(v), fac[pl]))
    # wall / CPU
    for c in ("A", "B"):
        wc = [float(r["wall_time_s"]) / float(r["search_time_s"]) for r in rows if r["cond"] == c and
              r["status"] == "solved" and float(r["search_time_s"]) >= SHORT]
        p("  wall/CPU cond %s median %.4f max %.4f" % (c, st.median(wc), max(wc)))
    for base in ("lba", "lba_strong", "lazylba"):
        v, vk = [], {"1": [], "4": []}
        for k in med:
            if k[3] != "mesh":
                continue
            kb = k[:3] + (base,)
            if kb not in med:
                continue
            (ma, mb), (ba, bb) = med[k], med[kb]
            if min(ma, ba) < SHORT:
                continue
            x = (mb / bb) / (ma / ba)
            v.append(x)
            vk[k[2]].append(x)
        ci = boot(v)
        p("  MeshA*/%-10s n = %d median r_B/r_A %.4f, 95%% CI %.4f to %.4f; K=1 n=%d %.4f; K=4 n=%d %.4f; rule fires %s" % (
            base, len(v), st.median(v), ci[0], ci[1], len(vk["1"]), st.median(vk["1"]), len(vk["4"]), st.median(vk["4"]),
            not (0.97 <= st.median(v) <= 1.03)))
    rss = max(int(r["peak_rss_bytes"]) for r in rows)
    p("  max peak RSS in calibration %.1f MiB" % (rss / 2**20))
    return fac


def phase0_counts(pair, planner):
    m = re.match(r"(.+)_t(\w+)_w(.+)$", pair)
    if pair.startswith("readme"):
        d = os.path.join(RES, "phase1_readme_task", "w" + pair[-1])
        pref = os.path.join(d, "")
    else:
        pref = os.path.join(RES, "baseline_2d_raw", "%s_t%s_w%s_" % (m.group(1), m.group(2), m.group(3)))
    f = pref + "result_%s.txt" % {"LazyLBA*": "LazyLBAstar", "LBA*": "LBAstar", "MeshA*": "MeshAstar"}[planner]
    t = open(f).read()
    return (re.search(r"Expansions \(Steps\):\s*(\d+)", t).group(1), re.search(r"Collision Checks:\s*(\d+)", t).group(1))


def anchor():
    rows = list(csv.DictReader(open(os.path.join(RES, "phase5prep_k1_anchor.csv"))))
    p("")
    p("== K = 1 anchor (rule P3): rows %d" % len(rows))
    g = {}
    for r in rows:
        g.setdefault((r["pair"], r["planner"]), {}).setdefault(r["binary"], []).append(r)
    same = tot = same0 = 0
    for (pair, pl), d in g.items():
        refs = {(z["expansions"], z["checked_cells"]) for z in d["ref"]}
        ref0 = phase0_counts(pair, pl)
        for z in d["new"]:
            tot += 1
            same += int(len(refs) == 1 and (z["expansions"], z["checked_cells"]) in refs)
            same0 += int((z["expansions"], z["checked_cells"]) == ref0)
    p("new rows equal to ALL ref rows (expansions, checked cells): %d of %d; equal to Phase 0 raw files: %d of %d" % (
        same, tot, same0, tot))
    med = {k: (st.median(float(z["search_time_s"]) for z in d["new"]), st.median(float(z["search_time_s"]) for z in d["ref"]))
           for k, d in g.items()}
    pairs = sorted({k[0] for k in med})
    for pl in ("LazyLBA*", "LBA*", "MeshA*"):
        v = [med[(q, pl)][0] / med[(q, pl)][1] for q in pairs if med[(q, pl)][1] >= SHORT]
        p("  %-9s n = %d new/ref median %.4f" % (pl, len(v), st.median(v)))
    v = []
    for q in pairs:
        (mn, mr), (bn, br) = med[(q, "MeshA*")], med[(q, "LBA*")]
        if min(mr, br) >= SHORT:
            v.append((mn / bn) / (mr / br))
    ci = boot(v)
    p("  q MeshA*/LBA*: n = %d median %.4f 95%% CI %.4f to %.4f" % (len(v), st.median(v), ci[0], ci[1]))
    # sensitivity: also require new medians >= 20 ms
    v2 = []
    for q in pairs:
        (mn, mr), (bn, br) = med[(q, "MeshA*")], med[(q, "LBA*")]
        if min(mr, br, mn, bn) >= SHORT:
            v2.append((mn / bn) / (mr / br))
    p("  q MeshA*/LBA* (also new medians >= 20 ms): n = %d median %.4f" % (len(v2), st.median(v2)))


def pilot(fac):
    rows = list(csv.DictReader(open(os.path.join(RES, "phase5prep_pilot.csv"))))
    p("")
    p("== Pilot (rules P5, P6): rows %d, statuses %s" % (len(rows), {s: sum(r["status"] == s for r in rows)
                                                              for s in {r["status"] for r in rows}}))
    keys = {(r["map"], r["test"], r["K"], r["w"], r["planner"]) for r in rows}
    p("distinct (map, test, K, w, planner): %d; instances per map %s" % (
        len(keys), {m: len({r["test"] for r in rows if r["map"] == m}) for m in sorted({r["map"] for r in rows})}))
    cells = {}
    for r in rows:
        cells.setdefault((r["map"], r["K"], r["w"], r["planner"]), []).append(r)

    def est(r):
        return float(r["search_time_s"]) / fac[r["planner"]] if r["status"] in ("solved", "no_path") else None

    o60 = [k for k, v in cells.items() if sum(1 for r in v if est(r) is None or est(r) > 60) / len(v) > 0.10]
    o180 = [k for k, v in cells.items() if sum(1 for r in v if est(r) is None or est(r) > 180) / len(v) > 0.10]
    raw60 = [k for k, v in cells.items() if sum(1 for r in v if float(r["search_time_s"]) > 60) / len(v) > 0.10]
    p("cells %d; > 10%% est timeouts at 60 s: %d %s" % (len(cells), len(o60), sorted(o60)))
    p("  > 10%% at 180 s: %d; (raw 4-worker times > 60 s: %d cells)" % (len(o180), len(raw60)))
    for k in sorted(o60):
        v = cells[k]
        p("    %s rate60 %.2f max est %.1f s" % (k, sum(1 for r in v if est(r) > 60) / len(v), max(est(r) for r in v)))
    mx = max(float(r["search_time_s"]) for r in rows)
    mxe = max(est(r) for r in rows)
    p("max 4-worker CPU %.1f s, max est 1-worker %.1f s" % (mx, mxe))
    rss = max(int(r["peak_rss_bytes"]) for r in rows)
    p("max peak RSS %.1f MiB; x4 = %.2f GiB" % (rss / 2**20, 4 * rss / 2**30))
    # projection (rule P6), my own code: per (map, K, w, planner, stratum) mean est time (capped) + load + setup
    for lim in (60.0, 180.0):
        cnt = 0.0
        tim = {"lazylba": 0.0, "lba": 0.0, "lba_strong": 0.0, "mesh": 0.0}
        grp = {}
        for r in rows:
            grp.setdefault((r["map"], r["K"], r["w"], r["planner"], r["stratum"]), []).append(r)
        for k, v in grp.items():
            ov = st.mean(float(r["load_time_s"]) + float(r["setup_time_s"]) for r in v)
            c = st.mean(min(est(r), 1.5 * lim) for r in v) + ov
            t = st.mean(min(est(r), lim) for r in v) + ov
            cnt += c * fac[k[3]] / 4.0
            tim[k[3]] += t
        # cnt, tim = seconds for one instance per (map, stratum)
        c100 = cnt * 25 / 3600.0
        t13_3 = 13 * 3 * (tim["lba"] + tim["lba_strong"] + tim["mesh"]) / 3600.0
        t13_lazy1 = 13 * tim["lazylba"] / 3600.0
        t13_all3 = 13 * 3 * sum(tim.values()) / 3600.0
        t13_2 = 13 * 2 * (tim["lba"] + tim["lba_strong"] + tim["mesh"]) / 3600.0
        p("limit %3.0f s: counter N=100/map %.2f h (N=200 %.2f h); timing n=13 3 reps all %.2f h; "
          "3 reps no lazy %.2f h + lazy 1 rep %.2f h = %.2f h; TOTAL option A %.2f h; option B (2 reps) %.2f h" % (
              lim, c100, 2 * c100, t13_all3, t13_3, t13_lazy1, t13_3 + t13_lazy1, c100 + t13_3 + t13_lazy1,
              c100 + t13_2 + t13_lazy1))
        w1 = sum(c * 0 for c in [])  # placeholder
    # share of w = 1 in the counter pass (to size the RQ1 h-scale 0.99 runs, not in the projection)
    grp = {}
    for r in rows:
        grp.setdefault((r["map"], r["K"], r["w"], r["planner"], r["stratum"]), []).append(r)
    tot = w1 = 0.0
    for k, v in grp.items():
        c = st.mean(min(est(r), 270.0) for r in v) * fac[k[3]] / 4.0
        tot += c
        if k[2] == "1.0":
            w1 += c
    p("counter pass share of w = 1 runs: %.3f (an extra h-scale 0.99 run at w = 1 adds about %.1f h at N = 100)" % (
        w1 / tot, w1 * 25 / 3600.0))


def main():
    fac = calib()
    anchor()
    pilot(fac)
    open(os.path.join(RES, "tester_phase5prep_recompute.txt"), "w").write(
        "Tester recomputation from raw CSVs (tests/tester_phase5prep_recompute.py)\n\n" + "\n".join(OUT) + "\n")


if __name__ == "__main__":
    main()
