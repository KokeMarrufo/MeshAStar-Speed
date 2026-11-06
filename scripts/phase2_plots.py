"""
Phase 2 figures (needs matplotlib: run with .venv/bin/python).

  images/phase2/primitives_heading{H}_K{K}.png  the 24 geometries of start heading H, one panel per speed level v.
      solid blue   = allowed for every end speed v' that exists at this level (no v + 1 at v = K)
      dashed orange = allowed only if the robot does not speed up (v' = v or v - 1); cut for v' = v + 1
      dotted grey   = cut by the turning rule for every v' (too sharp at speed s_v)
  images/phase2/counts_vs_K.png  primitives per state, number of configurations, and Finals size vs K (main sets),
      read from results/phase2_counts.csv
  images/phase2/sweeps_b_g.png   b and distinct geometries per state g for every K = 4 set (RQ2 sweeps, DESIGN.md 7.7)

Usage (from the project root): .venv/bin/python scripts/phase2_plots.py [heading ...]   (default heading 0 and 1)
"""

import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "tools", "Speed primitives"))
import speed_model as sm  # noqa: E402

OUT = os.path.join(ROOT, "images", "phase2")
BLUE, ORANGE, GREY = "#2a78d6", "#eb6834", "#9a9893"
STEP = 0.25


def classify(b, v, K, omega):
    ends = [v2 for v2 in (v - 1, v, v + 1) if 1 <= v2 <= K]
    ok = [sm.turning_ok(b["kappa"], v, v2, STEP, omega) for v2 in ends]
    if all(ok):
        return "all"
    if any(ok):
        return "noup"
    return "cut"


def plot_heading(blocks, omega, heading, K):
    geoms = [b for b in blocks if b["theta"] == heading]
    fig, axes = plt.subplots(1, K, figsize=(max(2.9 * K + 0.6, 4.6), 4.2), squeeze=False)
    for v in range(1, K + 1):
        ax = axes[0][v - 1]
        n_prims = 0
        counts = {"all": 0, "noup": 0, "cut": 0}
        for b in geoms:
            c = classify(b, v, K, omega)
            counts[c] += 1
            n_prims += sum(1 for v2 in (v - 1, v, v + 1)
                           if 1 <= v2 <= K and sm.turning_ok(b["kappa"], v, v2, STEP, omega))
            xs = [p[0] for p in b["pts"]]
            ys = [p[1] for p in b["pts"]]
            style = {"all": dict(color=BLUE, lw=1.6, ls="-", zorder=3),
                     "noup": dict(color=ORANGE, lw=1.6, ls="--", zorder=2),
                     "cut": dict(color=GREY, lw=1.0, ls=":", zorder=1)}[c]
            ax.plot(xs, ys, **style)
        ax.set_aspect("equal")
        ax.set_title("v = %d (s = %.2f): %d primitives\nkept %d, cut when speeding up %d, cut %d"
                     % (v, sm.speed(v, STEP), n_prims, counts["all"], counts["noup"], counts["cut"]), fontsize=8)
        ax.set_xlabel("j (cells)", fontsize=8)
        if v == 1:
            ax.set_ylabel("i (cells)", fontsize=8)
        ax.tick_params(labelsize=7)
        ax.grid(True, color="#e6e5e0", lw=0.5)
    handles = [plt.Line2D([], [], color=BLUE, lw=1.6, ls="-", label="allowed for every end speed that exists"),
               plt.Line2D([], [], color=ORANGE, lw=1.6, ls="--", label="cut only when speeding up"),
               plt.Line2D([], [], color=GREY, lw=1.0, ls=":", label="cut by the turning rule")]
    fig.suptitle("K = %d: the 24 geometries of heading %d at each speed level\nrule: max(s_v, s_v') x kappa <= %.4f"
                 % (K, heading, omega), fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.86))
    # legend below the axes (outside them), one column for narrow figures; bbox_inches="tight" keeps it in the PNG
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.03), ncol=3 if K >= 3 else 1,
               fontsize=8, frameon=False)
    path = os.path.join(OUT, "primitives_heading%d_K%d.png" % (heading, K))
    fig.savefig(path, dpi=150, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    return path


def plot_counts():
    rows = [r for r in csv.DictReader(open(os.path.join(ROOT, "results", "phase2_counts.csv")))
            if r["set"] == "speed_K%s" % r["K"]]
    Ks = [int(r["K"]) for r in rows]
    b = [float(r["prims_per_state_mean"]) for r in rows]
    g = [float(r["distinct_geometries_per_state_mean"]) for r in rows]
    conf = [int(r["configurations"]) for r in rows]
    bound = [int(r["bound_880K"]) for r in rows]
    fin = [int(r["finals_rows"]) for r in rows]
    finmax = [int(r["max_finals_per_config"]) for r in rows]
    fig, (a1, a2, a3) = plt.subplots(1, 3, figsize=(13.5, 3.8))
    w = 0.38
    a1.bar([k - w / 2 for k in Ks], b, w, color=BLUE, label="primitives per state (b)")
    a1.bar([k + w / 2 for k in Ks], g, w, color=ORANGE, label="distinct geometries per state")
    for k, x, y in zip(Ks, b, g):
        a1.text(k - w / 2, x + 0.8, "%.2f" % x, ha="center", fontsize=7)
        a1.text(k + w / 2, y + 0.8, "%.2f" % y, ha="center", fontsize=7)
    a1.set_xticks(Ks)
    a1.set_xlabel("K (speed levels)")
    a1.set_ylabel("mean per state (theta, v)")
    a1.set_title("Primitives per state", fontsize=10)
    a1.legend(fontsize=7, frameon=False, loc="upper left")
    a1.set_ylim(0, max(b) * 1.2)
    a2.bar(Ks, conf, 0.55, color=BLUE, label="configurations (real)")
    a2.plot(Ks, bound, "o", color="#0b0b0b", ms=8, label="Phase 1 bound 880 x K")
    for k, c in zip(Ks, conf):
        a2.text(k, c / 2, str(c), ha="center", fontsize=7, color="white")
    a2.set_xticks(Ks)
    a2.set_xlabel("K (speed levels)")
    a2.set_ylabel("number of configurations")
    a2.set_title("Mesh configurations", fontsize=10)
    a2.legend(fontsize=7, frameon=False, loc="upper left")
    a2.set_ylim(0, max(bound) * 1.15)
    a3.bar(Ks, fin, 0.55, color=BLUE, label="Finals rows (all configurations)")
    for k, f, m in zip(Ks, fin, finmax):
        a3.text(k, f + max(fin) * 0.02, "%d rows\nlongest list %d" % (f, m), ha="center", fontsize=7)
    a3.set_xticks(Ks)
    a3.set_xlabel("K (speed levels)")
    a3.set_ylabel("Finals rows in the mesh file")
    a3.set_title("Finals size (heuristic work per cell)", fontsize=10)
    a3.legend(fontsize=7, frameon=False, loc="upper left")
    a3.set_ylim(0, max(fin) * 1.3)
    for ax in (a1, a2, a3):
        ax.grid(True, axis="y", color="#e6e5e0", lw=0.5)
        ax.set_axisbelow(True)
        ax.tick_params(labelsize=8)
    fig.suptitle("Phase 2 counts (source: results/phase2_counts.csv)", fontsize=10)
    fig.tight_layout()
    path = os.path.join(OUT, "counts_vs_K.png")
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


def plot_sweeps():
    rows = [r for r in csv.DictReader(open(os.path.join(ROOT, "results", "phase2_counts.csv"))) if r["K"] == "4"]
    labels = {"speed_K4": "main\n(omega x1, all)", "speed_K4_omega0.75": "A: omega\nx0.75",
              "speed_K4_omega1.5": "A: omega\nx1.5", "speed_K4_changeL6.5": "B: change\nL >= 6.5",
              "speed_K4_changeL8": "B: change\nL >= 8", "speed_K4_step0.5": "step 0.5"}
    order = ["speed_K4_omega0.75", "speed_K4", "speed_K4_omega1.5", "speed_K4_changeL6.5", "speed_K4_changeL8",
             "speed_K4_step0.5"]
    by = {r["set"]: r for r in rows}
    xs = list(range(len(order)))
    b = [float(by[n]["prims_per_state_mean"]) for n in order]
    g = [float(by[n]["distinct_geometries_per_state_mean"]) for n in order]
    fig, ax = plt.subplots(figsize=(9, 3.8))
    w = 0.38
    ax.bar([x - w / 2 for x in xs], b, w, color=BLUE, label="primitives per state (b)")
    ax.bar([x + w / 2 for x in xs], g, w, color=ORANGE, label="distinct geometries per state (g)")
    for x, bb, gg in zip(xs, b, g):
        ax.text(x - w / 2, bb + 0.8, "%.2f" % bb, ha="center", fontsize=7)
        ax.text(x + w / 2, gg + 0.8, "%.2f" % gg, ha="center", fontsize=7)
    ax.set_xticks(xs)
    ax.set_xticklabels([labels[n] for n in order], fontsize=8)
    ax.set_ylabel("mean per state (theta, v)")
    ax.set_ylim(0, max(b) * 1.2)
    ax.set_title("K = 4 sets for RQ2: Sweep A moves b and g, Sweep B moves only b (source: results/phase2_counts.csv)",
                 fontsize=9)
    ax.legend(fontsize=7, frameon=False, loc="upper right")
    ax.grid(True, axis="y", color="#e6e5e0", lw=0.5)
    ax.set_axisbelow(True)
    fig.tight_layout()
    path = os.path.join(OUT, "sweeps_b_g.png")
    fig.savefig(path, dpi=150, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    return path


def main():
    os.makedirs(OUT, exist_ok=True)
    headings = [int(x) for x in sys.argv[1:]] or [0, 1]
    blocks = sm.load_base_blocks()
    omega = sm.omega_from_blocks(blocks)
    for h in headings:
        for K in (1, 2, 3, 4):
            print(os.path.relpath(plot_heading(blocks, omega, h, K), ROOT))
    print(os.path.relpath(plot_counts(), ROOT))
    print(os.path.relpath(plot_sweeps(), ROOT))


if __name__ == "__main__":
    main()
