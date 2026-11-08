#!/usr/bin/env python3
"""Phase 4, test T2 (DESIGN.md 8 Level B): C++ 4D mode with K = 1 must equal the 2D baseline.

For every (instance, weight) pair of results/baseline_2d.csv (80 pairs) and the README example
(Labyrinth, w = 1 and w = 8), run
    ./mesh_astar --mode single --speeds 1 --start "i j theta 1" --goal "i j theta 1" --planner all ...
with (a) data/base_control_set.txt + data/base_mesh_info.txt and (b) data/speed_K1_control_set.txt +
data/speed_K1_mesh_info.txt, and compare the 4D result files of LazyLBA*, LBA* and MeshA* with the Phase 0
2D raw files (results/baseline_2d_raw/, results/phase1_readme_task/): Solved, Expansions, Collision Checks,
Path Cost, Path Length, AOL and the primitive sequence must be the same text.
LBA*-strong (no 2D counterpart) is compared with the 2D LBA* file: same Solved, Path Cost, primitive
sequence and Expansions (at K = 1 there are no copies, so it pushes the same nodes in the same order),
and Collision Checks <= LBA*'s.

Rule 9: --time-limit per planner (C++ CPU limit), wall safety kill, --budget, incremental CSV, resume.
Usage: /usr/bin/python3 scripts/phase4_k1_equivalence.py [--workers 4]
Outputs: results/phase4_k1_equivalence.csv, results/phase4_k1_equivalence_summary.txt, ..._run.log
(Search times here come from parallel runs and are not used as timing results.)
"""

import argparse
import csv
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import phase4_lib as L  # noqa: E402

CLEAN = {"lazylba": "LazyLBAstar", "lba": "LBAstar", "mesh": "MeshAstar", "lba_strong": "LBAstrong"}
VARIANTS = {"a": ("data/base_control_set.txt", "data/base_mesh_info.txt"),
            "b": ("data/speed_K1_control_set.txt", "data/speed_K1_mesh_info.txt")}
README = {"readme_w1": ("results/phase1_readme_task/w1", "1"), "readme_w8": ("results/phase1_readme_task/w8", "8")}
README_TASK = ("Labyrinth", "124 180 4", "631 742 0")
KEYS = [("solved", r"Solved:\s*(.*)"), ("expansions", r"Expansions \(Steps\):\s*(.*)"),
        ("checked", r"Collision Checks:\s*(.*)"), ("cost", r"Path Cost:\s*(.*)"),
        ("length", r"Path Length \(m\):\s*(.*)"), ("aol", r"AOL Metric:\s*(.*)")]


def parse(path):
    with open(path) as f:
        txt = f.read()
    out = {}
    for k, p in KEYS:
        m = re.search(p, txt)
        out[k] = m.group(1).strip() if m else None
    out["prims"] = txt.split("Primitive Sequence (IDs):", 1)[1].strip() if "Primitive Sequence" in txt else None
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--baseline", default="results/baseline_2d.csv")
    ap.add_argument("--raw-dir", default="results/baseline_2d_raw")
    ap.add_argument("--out", default="results/phase4_k1_equivalence.csv")
    ap.add_argument("--summary", default="results/phase4_k1_equivalence_summary.txt")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--time-limit", type=float, default=120.0, help="CPU seconds per planner (C++ --time-limit)")
    ap.add_argument("--budget", type=float, default=3600.0, help="total wall seconds")
    args = ap.parse_args()
    os.chdir(L.ROOT)
    log = L.log_to(os.path.splitext(args.out)[0] + "_run.log")
    same_files = subprocess.run(["cmp", VARIANTS["a"][0], VARIANTS["b"][0]]).returncode == 0 and \
        subprocess.run(["cmp", VARIANTS["a"][1], VARIANTS["b"][1]]).returncode == 0
    log("variant (b) files byte-identical to (a): %s" % same_files)

    pairs, seen = [], set()
    with open(args.baseline, newline="") as f:
        for r in csv.DictReader(f):
            k = (r["map"], r["test_index"], r["weight"])
            if k not in seen:
                seen.add(k)
                pairs.append(("%s_t%s_w%s" % k, r["map"], r["start"], r["goal"], r["weight"],
                              os.path.join(args.raw_dir, "%s_t%s_w%s_" % k)))
    for name, (d, w) in README.items():
        pairs.append((name, README_TASK[0], README_TASK[1], README_TASK[2], w, d + "/"))
    tasks = [((p[0], v), (p, v)) for p in pairs for v in VARIANTS]

    fields = ["pair", "variant", "planner", "map", "start", "goal", "weight", "rc", "status", "time_limit",
              "solved", "expansions", "checked", "cost", "length", "aol", "num_prims",
              "ref_solved", "ref_expansions", "ref_checked", "ref_cost", "ref_length", "ref_aol",
              "eq_solved", "eq_expansions", "eq_checked", "eq_cost", "eq_length", "eq_aol", "eq_prims", "all_equal",
              "search_time_s"]
    out = L.IncrementalCSV(args.out, fields, ["pair", "variant", "planner"])
    tmp = tempfile.mkdtemp(prefix="p4_k1_")

    def task(a):
        (pair, m, s, g, w, raw_prefix), v = a
        prim, mesh = VARIANTS[v]
        d = tempfile.mkdtemp(dir=tmp)
        prefix = os.path.join(d, "k1_")
        st = [int(x) for x in s.split()] + [1]
        gl = [int(x) for x in g.split()] + [1]
        stats = os.path.join(d, "stats.jsonl")
        cmd = [L.BIN, "--mode", "single", "--speeds", "1", "--map", "maps/%s.map" % m, "--prim", prim, "--mesh", mesh,
               "--start", L.state_text(st), "--goal", L.state_text(gl), "--planner", "all", "--weight", w,
               "--time-limit", repr(args.time_limit), "--stats-out", stats, "--out-prefix", prefix]
        try:
            rc = subprocess.run(cmd, cwd=L.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                timeout=4 * (3 * args.time_limit + 30)).returncode
        except subprocess.TimeoutExpired:
            rc = -9
        import json
        js = {}
        if os.path.exists(stats):
            for line in open(stats):
                if line.strip():
                    dd = json.loads(line)
                    js[dd["planner"]] = dd
        rows = []
        for pl, clean in CLEAN.items():
            ref_name = "LBAstar" if pl == "lba_strong" else clean
            ref = parse(raw_prefix + "result_%s.txt" % ref_name)
            got_path = prefix + "result_%s.txt" % clean
            got = parse(got_path) if os.path.exists(got_path) else {k: None for k, _ in KEYS + [("prims", "")]}
            row = dict(pair=pair, variant=v, planner=pl, map=m, start=L.state_text(st), goal=L.state_text(gl), weight=w,
                       rc=rc, status=js.get(pl, {}).get("status", "missing"), time_limit=args.time_limit,
                       num_prims=js.get(pl, {}).get("num_prims", ""), search_time_s=js.get(pl, {}).get("search_time_s", ""))
            for k, _ in KEYS:
                row[k] = got[k]
                row["ref_" + k] = ref[k]
                row["eq_" + k] = int(got[k] == ref[k])
            row["eq_prims"] = int(got["prims"] == ref["prims"])
            if pl == "lba_strong":
                try:
                    row["eq_checked"] = int(int(got["checked"]) <= int(ref["checked"]))
                except (TypeError, ValueError):
                    row["eq_checked"] = 0
            row["all_equal"] = int(all(row["eq_" + k] for k, _ in KEYS) and row["eq_prims"])
            rows.append(row)
        shutil.rmtree(d, ignore_errors=True)
        return rows

    L.run_batch(tasks, task, out, workers=args.workers, budget_s=args.budget, log=log)
    shutil.rmtree(tmp, ignore_errors=True)
    summary(out.rows, args, len(tasks), same_files)


def summary(rows, args, n_tasks, same_files):
    lines = ["Phase 4 K = 1 equivalence (DESIGN.md 8 Level B, test T2): C++ --speeds 1 against the Phase 0 2D files",
             "command: /usr/bin/python3 scripts/phase4_k1_equivalence.py (time limit %g s CPU per planner, %d workers)"
             % (args.time_limit, args.workers),
             "data: results/phase4_k1_equivalence.csv; start 'i j theta 1', goal 'i j theta 1' (goal speed 1)",
             "variant a = data/base_* files, variant b = data/speed_K1_* files (byte-identical to a: %s)" % same_files,
             "compared text lines: Solved, Expansions, Collision Checks, Path Cost, Path Length, AOL, primitive sequence", ""]
    done = {(r["pair"], r["variant"]) for r in rows}
    lines.append("(pair, variant) runs done: %d of %d" % (len(done), n_tasks))
    for v in sorted(VARIANTS):
        for pl in ("lazylba", "lba", "mesh", "lba_strong"):
            rr = [r for r in rows if r["variant"] == v and r["planner"] == pl]
            if not rr:
                continue
            ok = sum(int(r["all_equal"]) for r in rr)
            what = "all lines equal to 2D" if pl != "lba_strong" else "equal to 2D LBA* (checked cells <=)"
            lines.append("  variant %s %-10s %3d of %3d rows: %s" % (v, pl, ok, len(rr), what))
            for r in rr:
                if r["all_equal"] != "1":
                    bad = [k for k, _ in KEYS if r["eq_" + k] != "1"] + ([] if r["eq_prims"] == "1" else ["prims"])
                    lines.append("    MISMATCH %s: %s" % (r["pair"], ",".join(bad)))
    to = [r for r in rows if r["status"] == "timeout"]
    t = [float(r["search_time_s"]) for r in rows if r["search_time_s"] not in ("", None)]
    lines.append("timeouts: %d; max search time / limit = %.4f" % (len(to), (max(t) / args.time_limit) if t else 0.0))
    st = [r for r in rows if r["planner"] == "lba_strong" and r["variant"] == "a" and r["checked"] and r["ref_checked"]]
    if st:
        tot = sum(int(r["checked"]) for r in st) / max(1, sum(int(r["ref_checked"]) for r in st))
        lines.append("LBA*-strong checked cells / LBA* checked cells, summed over variant a rows: %.4f" % tot)
    with open(args.summary, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
