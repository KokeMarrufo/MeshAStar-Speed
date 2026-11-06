"""
Phase 2 counts for every generated control set and mesh info file.

Writes:
  results/phase2_counts.csv          one row per set (main K = 1..4, sweeps, step 0.5)
  results/phase2_counts_vs_phase1.txt  comparison with the Phase 1 estimates (DESIGN.md 1.6, 3.3, 6.2)

Usage (from the project root): /usr/bin/python3 scripts/phase2_counts.py
Standard library only. Reads only files; no random numbers.
"""

import csv
import hashlib
import os
import sys
from collections import defaultdict

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "tools", "Speed primitives"))
import build_all  # noqa: E402
import speed_model as sm  # noqa: E402

NUM_HEADINGS = 16
PHASE1_B = {1: 24.00, 2: 44.25, 3: 50.00, 4: 51.75}        # DESIGN.md 1.6
PHASE1_PRIMS = {1: 384, 2: 1416, 3: 2400, 4: 3312}         # DESIGN.md 1.6
BUNDLE_2D = 880                                            # DESIGN.md 3.3
MAPS = [("AR0304SR", 512, 512), ("ht_0_hightown", 514, 514), ("Moscow_0_512", 512, 512), ("Labyrinth", 1024, 768)]


def read_control_set(path):
    K = 1
    prims = []
    cur = None
    for line in open(path):
        s = line.rstrip("\n")
        if s.startswith("speed levels:"):
            K = int(s.split(": ")[1])
        elif s.startswith("===== prim description"):
            cur = {}
        elif s.startswith("start heading (number):"):
            cur["a"] = int(s.split(": ")[1])
        elif s.startswith("prim ID is:"):
            cur["id"] = int(s.split(": ")[1])
        elif s.startswith("prim end"):
            prims.append(cur)
    return K, prims


def read_mesh(path):
    init = {}
    succ = defaultdict(list)
    finals = defaultdict(list)
    sec = None
    cur = None
    for line in open(path):
        s = line.rstrip("\n")
        if s.startswith("control-set-start with theta:"):
            p = s.split()
            init[int(p[3])] = int(p[6])
        elif s.startswith("in goal type:"):
            continue
        elif s.startswith("start type is:"):
            sec, cur = "succ", int(s.split(": ")[1])
            succ[cur]
        elif s.startswith("final_thetas_of_type:"):
            sec, cur = "fin", int(s.split()[1])
            finals[cur]
        elif s.startswith("---"):
            sec = None
        elif sec == "succ":
            succ[cur].append(tuple(map(int, s.split())))
        elif sec == "fin":
            finals[cur].append(tuple(map(int, s.split())))
    return init, succ, finals


def bundles(init, succ):
    """Configurations reached from each initial configuration by regular steps only (prim_id = -1)."""
    out = {}
    for a, start in init.items():
        seen = {start}
        stack = [start]
        while stack:
            c = stack.pop()
            for di, dj, nxt, pid in succ[c]:
                if pid == -1 and nxt not in seen:
                    seen.add(nxt)
                    stack.append(nxt)
        out[a] = seen
    return out


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


BASE = sm.load_base_blocks()


def main():
    rows = []
    for name, K_set, step, factor, minlen, folder in build_all.SETS:
        cs_path, mesh_path = build_all.paths(name, folder)
        K, prims = read_control_set(cs_path)
        assert K == K_set
        L = NUM_HEADINGS * K
        per_a = defaultdict(int)
        geoms = defaultdict(set)
        for p in prims:
            per_a[p["a"]] += 1
            geoms[p["a"]].add(p["id"] % 1000)
        per_level = [sum(per_a[(v - 1) * NUM_HEADINGS + t] for t in range(NUM_HEADINGS)) / NUM_HEADINGS
                     for v in range(1, K + 1)]
        init, succ, finals = read_mesh(mesh_path)
        n_conf = len(succ)
        bnd = bundles(init, succ)
        owner = defaultdict(int)
        for s in bnd.values():
            for c in s:
                owner[c] += 1
        shared = sum(1 for c in owner if owner[c] > 1)
        conf_per_level = [sum(len(bnd[(v - 1) * NUM_HEADINGS + t]) for t in range(NUM_HEADINGS)) for v in range(1, K + 1)]
        # 4D bundle (theta, v) must be no larger than the 2D bundle of theta (DESIGN.md 3.3 claim)
        init2, succ2, _ = read_mesh(os.path.join(ROOT, "data", "base_mesh_info.txt"))
        b2 = bundles(init2, succ2)
        bundle_ok = all(len(bnd[a]) <= len(b2[a % NUM_HEADINGS]) for a in bnd)
        trans_rows = sum(len(v) for v in succ.values())
        trans_init_rows = sum(1 for v in succ.values() for r in v if r[3] >= 0)
        fin_rows = sum(len(v) for v in finals.values())
        # closest turning-rule margin over all (geometry, v, v') of this set (review_3: report it per sweep).
        # Pairs with max speed 1 are skipped when omega factor >= 1: they pass by construction (omega = s_1 x max kappa,
        # so the sharpest geometry sits exactly on the limit at speed 1).
        omega = factor * sm.omega_from_blocks(BASE)
        margin = min([abs(b["kappa"] * max(sm.speed(v, step), sm.speed(v2, step)) - omega) / omega
                     for b in BASE for v in range(1, K + 1) for v2 in (v - 1, v, v + 1)
                     if 1 <= v2 <= K and b["kappa"] > 0 and not (factor >= 1.0 and max(v, v2) == 1)] or [float("nan")])
        rows.append({
            "set": name, "K": K, "step": step, "omega_factor": factor, "change_min_length": minlen,
            "primitives": len(prims),
            "prims_per_state_mean": "%.4f" % (len(prims) / L),
            "prims_per_state_by_level": " ".join("%.2f" % x for x in per_level),
            "prims_per_state_min": min(per_a[a] for a in range(L)),
            "prims_per_state_max": max(per_a[a] for a in range(L)),
            "distinct_geometries_per_state_mean": "%.4f" % (sum(len(geoms[a]) for a in range(L)) / L),
            "configurations": n_conf,
            "initial_configurations": len(init),
            "bound_880K": BUNDLE_2D * K,
            "configurations_by_level": " ".join(map(str, conf_per_level)),
            "configs_in_more_than_one_bundle": shared,
            "bundle_le_2d_bundle": bundle_ok,
            "transition_rows": trans_rows,
            "transition_rows_initial_successor": trans_init_rows,
            "transition_rows_regular": trans_rows - trans_init_rows,
            "finals_rows": fin_rows,
            "max_finals_per_config": max(len(v) for v in finals.values()),
            "closest_turning_margin_pct": "n/a (K=1)" if margin != margin else "%.4f" % (100 * margin),
            "control_set_bytes": os.path.getsize(cs_path),
            "mesh_info_bytes": os.path.getsize(mesh_path),
            "control_set_file": os.path.relpath(cs_path, ROOT),
            "mesh_info_file": os.path.relpath(mesh_path, ROOT),
            "control_set_sha256": sha(cs_path),
            "mesh_info_sha256": sha(mesh_path),
        })
    out_csv = os.path.join(ROOT, "results", "phase2_counts.csv")
    with open(out_csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    main_rows = {r["K"]: r for r in rows if r["set"] == "speed_K%d" % r["K"]}
    lines = ["Phase 2 counts vs Phase 1 estimates (source: results/phase2_counts.csv)", ""]
    lines.append("K  primitives(P1 -> P2)  prims/state(P1 -> P2)  configs(bound 880K -> real, real/bound)")
    for K in (1, 2, 3, 4):
        r = main_rows[K]
        lines.append("%d  %5d -> %5d          %5.2f -> %s          %4d -> %4d  (%.4f)"
                     % (K, PHASE1_PRIMS[K], r["primitives"], PHASE1_B[K], r["prims_per_state_mean"],
                        r["bound_880K"], r["configurations"], r["configurations"] / r["bound_880K"]))
    lines.append("")
    lines.append("configurations per speed level (sum over the 16 headings of bundle sizes):")
    for K in (1, 2, 3, 4):
        lines.append("  K=%d: %s" % (K, main_rows[K]["configurations_by_level"]))
    lines.append("")
    lines.append("MeshA* closed bitset with the real counts, ceil(H x W x configs / 8) bytes (Phase 1 used the bound):")
    lines.append("map            HxW        K  bound_layers  bound_bytes  real_layers  real_bytes")
    for m, H, W in MAPS:
        for K in (1, 2, 3, 4):
            c = main_rows[K]["configurations"]
            lines.append("%-14s %4dx%-4d  %d  %12d  %11d  %11d  %10d"
                         % (m, H, W, K, BUNDLE_2D * K, -(-H * W * BUNDLE_2D * K // 8), c, -(-H * W * c // 8)))
    lines.append("")
    lines.append("MAX_CONFIGS today is 1800 (include/common.hpp:15): real counts above 1800: "
                 + ", ".join("K=%d (%d)" % (K, main_rows[K]["configurations"]) for K in (1, 2, 3, 4)
                             if main_rows[K]["configurations"] > 1800))
    lines.append("largest primitive ID (MAX_PRIM_ID must be larger):")
    for K in (1, 2, 3, 4):
        _, prims = read_control_set(os.path.join(ROOT, main_rows[K]["control_set_file"]))
        lines.append("  K=%d: %d" % (K, max(p["id"] for p in prims)))
    out_txt = os.path.join(ROOT, "results", "phase2_counts_vs_phase1.txt")
    with open(out_txt, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print("wrote", os.path.relpath(out_csv, ROOT), "and", os.path.relpath(out_txt, ROOT))


if __name__ == "__main__":
    main()
