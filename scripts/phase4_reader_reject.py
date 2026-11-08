#!/usr/bin/env python3
"""Phase 4: the C++ loader against the DESIGN.md 2.6 reader contract (T19 cases a to e, as in the Tester's
tests/test_phase3_prototype.py T19ReaderReject) and the CLI errors (T11, w < 1, h-scale, bad planner, 4D flags in
2D mode), plus one valid 4D and one valid 2D run. Every bad case must exit with code 2; the valid ones with 0.
Each run takes well under a second (12 x 12 map), so no time limit is needed beyond a 60 s safety kill.
Usage: /usr/bin/python3 scripts/phase4_reader_reject.py   ->  results/phase4_reader_reject.txt
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


def main():
    os.chdir(ROOT)
    S = tempfile.mkdtemp(prefix="p4_t19_")
    k2 = open("data/speed_K2_control_set.txt").read().split("\n")
    base = open("data/base_control_set.txt").read().split("\n")
    mesh2 = open("data/speed_K2_mesh_info.txt").read().split("\n")

    def drop_nth(lines, prefix, n):
        idx = [i for i, l in enumerate(lines) if l.startswith(prefix)]
        return lines[:idx[n]] + lines[idx[n] + 1:]

    def w(name, lines):
        p = os.path.join(S, name)
        open(p, "w").write("\n".join(lines))
        return p

    n_cost = sum(1 for l in k2 if l.startswith("cost is:"))
    F = {"a_first": w("a_first.txt", drop_nth(k2, "cost is:", 0)),
         "a_middle": w("a_middle.txt", drop_nth(k2, "cost is:", n_cost // 2)),
         "a_last": w("a_last.txt", drop_nth(k2, "cost is:", n_cost - 1))}
    gi = [i for i, l in enumerate(base) if l.startswith("goal state")][100]
    F["b"] = w("b.txt", base[:gi + 1] + ["goal speed: 1"] + base[gi + 1:])
    gi = [i for i, l in enumerate(base) if l.startswith("length is")][7]
    F["b_cost"] = w("b_cost.txt", base[:gi + 1] + ["cost is: 1.0"] + base[gi + 1:])
    F["x_ss"] = w("x_ss.txt", drop_nth(k2, "start speed:", 700))
    F["x_gs"] = w("x_gs.txt", drop_nth(k2, "goal speed:", 1))
    F["x_hdr"] = w("x_hdr.txt", drop_nth(k2, "speed values:", 0))
    F["e_init"] = w("e_init.txt", drop_nth(mesh2, "control-set-start with theta:", 17))
    F["e_goaltype"] = w("e_goaltype.txt", drop_nth(mesh2, "in goal type:", 5))
    mp = os.path.join(S, "empty.map")
    open(mp, "w").write("type octile\nheight 12\nwidth 12\nmap\n" + ("." * 12 + "\n") * 12)
    k2f, m2, k3m, bm = "data/speed_K2_control_set.txt", "data/speed_K2_mesh_info.txt", "data/speed_K3_mesh_info.txt", "data/base_mesh_info.txt"
    s4, g4, s3, g3 = "2 2 0 1", "9 9 0 0", "2 2 0", "9 9 0"
    k2a = ["--speeds", "2", "--prim", k2f, "--mesh", m2]
    STATS = os.path.join(S, "should_not_exist.jsonl")
    cases = [
        ("a_first (K=2, first cost is: removed)", 2, ["--speeds", "2", "--prim", F["a_first"], "--mesh", m2, "--start", s4, "--goal", g4]),
        ("a_middle", 2, ["--speeds", "2", "--prim", F["a_middle"], "--mesh", m2, "--start", s4, "--goal", g4]),
        ("a_last", 2, ["--speeds", "2", "--prim", F["a_last"], "--mesh", m2, "--start", s4, "--goal", g4]),
        ("b_2d (base + goal speed:, 2D mode)", 2, ["--prim", F["b"], "--mesh", bm, "--start", s3, "--goal", g3]),
        ("b_k1 (same file, --speeds 1)", 2, ["--speeds", "1", "--prim", F["b"], "--mesh", bm, "--start", s4, "--goal", g4]),
        ("b_cost (base + cost is:, 2D)", 2, ["--prim", F["b_cost"], "--mesh", bm, "--start", s3, "--goal", g3]),
        ("c (K=2 file, --speeds 3)", 2, ["--speeds", "3", "--prim", k2f, "--mesh", k3m, "--start", s4, "--goal", g4]),
        ("c_mesh (K=3 mesh with K=2 set)", 2, ["--speeds", "2", "--prim", k2f, "--mesh", k3m, "--start", s4, "--goal", g4]),
        ("d (header file, no --speeds)", 2, ["--prim", k2f, "--mesh", m2, "--start", s3, "--goal", g3]),
        ("e_init (one initial line removed)", 2, ["--speeds", "2", "--prim", k2f, "--mesh", F["e_init"], "--start", s4, "--goal", g4]),
        ("e_goaltype (one inverse line removed)", 2, ["--speeds", "2", "--prim", k2f, "--mesh", F["e_goaltype"], "--start", s4, "--goal", g4]),
        ("start speed: line removed", 2, ["--speeds", "2", "--prim", F["x_ss"], "--mesh", m2, "--start", s4, "--goal", g4]),
        ("goal speed: line removed", 2, ["--speeds", "2", "--prim", F["x_gs"], "--mesh", m2, "--start", s4, "--goal", g4]),
        ("speed values: header removed", 2, ["--speeds", "2", "--prim", F["x_hdr"], "--mesh", m2, "--start", s4, "--goal", g4]),
        ("--weight 0.5", 2, k2a + ["--start", s4, "--goal", g4, "--weight", "0.5"]),
        ("--h-scale 2", 2, k2a + ["--start", s4, "--goal", g4, "--h-scale", "2"]),
        ("3-integer start in 4D", 2, k2a + ["--start", s3, "--goal", g4]),
        ("start speed 3 with K=2", 2, k2a + ["--start", "2 2 0 3", "--goal", g4]),
        ("goal outside the map", 2, k2a + ["--start", s4, "--goal", "20 9 0 0"]),
        ("--planner foo", 2, k2a + ["--start", s4, "--goal", g4, "--planner", "foo"]),
        ("--speeds 5", 2, ["--speeds", "5", "--start", s4, "--goal", g4]),
        ("--h-scale in 2D mode", 2, ["--prim", "data/base_control_set.txt", "--mesh", bm, "--start", s3, "--goal", g3, "--h-scale", "0.99"]),
        # B-011: unknown options and leftover arguments in 4D mode (no stats file may be written)
        ("B-011 typo --timelimit", 2, k2a + ["--start", s4, "--goal", g4, "--timelimit", "5", "--stats-out", STATS]),
        ("B-011 typo --hscale", 2, k2a + ["--start", s4, "--goal", g4, "--hscale", "0.5", "--stats-out", STATS]),
        ("B-011 unknown --bogus", 2, k2a + ["--start", s4, "--goal", g4, "--bogus", "--stats-out", STATS]),
        ("B-011 leftover argument", 2, k2a + ["--start", s4, "--goal", g4, "extra", "--stats-out", STATS]),
        ("B-011 option without argument", 2, k2a + ["--start", s4, "--goal", g4, "--stats-out", STATS, "--time-limit"]),
        # B-012: values that are not finite after the cast to float
        ("B-012 --weight 1e40", 2, k2a + ["--start", s4, "--goal", g4, "--weight", "1e40", "--stats-out", STATS]),
        ("B-012 --weight inf", 2, k2a + ["--start", s4, "--goal", g4, "--weight", "inf", "--stats-out", STATS]),
        ("B-012 --weight nan", 2, k2a + ["--start", s4, "--goal", g4, "--weight", "nan", "--stats-out", STATS]),
        ("B-012 --time-limit 1e400", 2, k2a + ["--start", s4, "--goal", g4, "--time-limit", "1e400", "--stats-out", STATS]),
        ("2D unknown option (upstream: warn, go on)", 0, ["--prim", "data/base_control_set.txt", "--mesh", bm, "--start", s3, "--goal", g3, "--bogus", "--out-prefix", S + "/ok2d_bogus_"]),
        ("valid 4D run", 0, k2a + ["--start", s4, "--goal", g4, "--out-prefix", "-"]),
        ("valid 2D run", 0, ["--prim", "data/base_control_set.txt", "--mesh", bm, "--start", s3, "--goal", g3, "--out-prefix", S + "/ok2d_"]),
    ]
    lines = ["Phase 4: C++ reader contract (DESIGN.md 2.6) and CLI error cases; command: /usr/bin/python3 scripts/phase4_reader_reject.py",
             "map: empty 12 x 12; expected exit code in brackets", ""]
    ok = 0
    # valid 4D run whose stats file must hold only valid JSON (B-012: no inf or nan)
    import json
    for name, want, a in cases:
        p = subprocess.run(["./mesh_astar", "--mode", "single", "--map", mp] + a, capture_output=True, text=True, timeout=60)
        good = p.returncode == want
        note = ""
        if want == 2 and os.path.exists(STATS):   # a refused run must write no file
            good = False
            note = " (FILE WRITTEN)"
            os.remove(STATS)
        ok += good
        msg = " ".join(p.stderr.strip().replace(S + "/", "<tmp>/").split("\n"))
        lines.append("%-4s %-42s rc %d [%d]  %s" % ("OK" if good else "FAIL", name, p.returncode, want, (msg + note)[:170]))
    js = os.path.join(S, "valid.jsonl")
    subprocess.run(["./mesh_astar", "--mode", "single", "--map", mp] + k2a + ["--start", s4, "--goal", g4, "--planner", "all",
                    "--out-prefix", "-", "--stats-out", js], capture_output=True, timeout=60)
    try:
        rows = [json.loads(l, parse_constant=lambda c: (_ for _ in ()).throw(ValueError(c))) for l in open(js) if l.strip()]
        okj = len(rows) == 4
    except ValueError:
        okj = False
    ok += okj
    lines.append("%-4s %-42s strict JSON parse (no inf or nan) of a valid 4-planner stats file: %s" % ("OK" if okj else "FAIL", "B-012 stats JSON", okj))
    lines.append("")
    lines.append("%d of %d cases give the expected result" % (ok, len(cases) + 1))
    open("results/phase4_reader_reject.txt", "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    sys.exit(main())
