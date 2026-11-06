"""
Build a speed-aware control set (states (i, j, theta, v)) from the 384 paper geometries (Phase 2).

Rules (DESIGN.md sections 2.1 to 2.5):
  speed levels    s_v = 1 + (v - 1) * step, v = 1..K (default step 0.25)
  speed change    a primitive goes from level v to level v' with |v' - v| <= 1 and 1 <= v' <= K
  turning rule    geometry g is allowed for (v, v') only if kappa_max(g) <= omega / max(s_v, s_v') + 1e-12,
                  omega = omega_factor x 0.5295 (0.5295 = largest kappa_max, so speed 1 allows every geometry)
  cost            travel time 2 L / (s_v + s_v'), written with Python repr (shortest exact text)
  headings        abstract heading a = (v - 1) * 16 + theta at the start, a' = (v' - 1) * 16 + theta' at the end
  IDs             id_4D = id_2D + 1000 * (3 (v - 1) + d), d = 0 same speed, 1 speed up, 2 slow down
  geometry        trajectory points, collision trace, length, turning and heading change lines are copied
                  byte for byte from data/base_control_set.txt
Sweep options (DESIGN.md 7.7): --omega-factor (Sweep A), --change-min-length (Sweep B: speed change only on
primitives with L >= this value).

File format: see DESIGN.md section 2.6. For K = 1 with the default rules the output is the base file itself
(byte-identical), because no new line is needed: a file without 'speed levels:' is a K = 1 file whose cost is
its length.

Order of primitives in the file: for v = 1..K, for each base primitive in file order, for v' = v, v + 1, v - 1.
This order fixes the order of primitives inside each heading list, which the numbering tool uses.

Usage (from the project root):
  python3 "tools/Speed primitives/make_speed_control_set.py" --K 4 --out data/speed_K4_control_set.txt
Standard library only.
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import speed_model as sm  # noqa: E402


def build(blocks, K, step=0.25, omega_factor=1.0, change_min_length=0.0):
    """Return (list of primitive dicts, omega). Each dict: base block, v, v2, a, a2, id, cost."""
    omega = omega_factor * sm.omega_from_blocks(blocks)
    out = []
    for v in range(1, K + 1):
        for b in blocks:
            for v2 in (v, v + 1, v - 1):
                if not (1 <= v2 <= K):
                    continue
                if v2 != v and b["L"] < change_min_length:
                    continue
                if not sm.turning_ok(b["kappa"], v, v2, step, omega):
                    continue
                out.append({
                    "base": b, "v": v, "v2": v2,
                    "a": sm.abstract_heading(b["theta"], v),
                    "a2": sm.abstract_heading(b["theta2"], v2),
                    "id": sm.prim_id_4d(b["id"], v, v2),
                    "cost": sm.travel_cost(b["L"], v, v2, step),
                })
    return out, omega


def is_plain_2d(prims, blocks, K):
    """True if the result is exactly the base set (K = 1 and nothing removed)."""
    return K == 1 and len(prims) == len(blocks)


def render_block(p):
    b = p["base"]
    res = []
    for line in b["lines"]:
        s = line.rstrip("\n")
        if s.startswith("start heading (number):"):
            res.append("start heading (number): %d\n" % p["a"])
            res.append("start speed: %d\n" % p["v"])
        elif s.startswith("goal state (i, j, heading num):"):
            res.append("goal state (i, j, heading num): %d %d %d\n" % (b["di"], b["dj"], p["a2"]))
            res.append("goal speed: %d\n" % p["v2"])
        elif s.startswith("length is:"):
            res.append(line)
            res.append("cost is: %r\n" % p["cost"])
        elif s.startswith("prim ID is:"):
            res.append("prim ID is: %d\n" % p["id"])
        else:
            res.append(line)
    return "".join(res)


def write(path, prims, blocks, K, step, omega, change_min_length):
    with open(path, "w") as f:
        if is_plain_2d(prims, blocks, K):
            for b in blocks:
                f.write("".join(b["lines"]))
            return
        f.write("speed levels: %d\n" % K)
        f.write("speed values: %s\n" % " ".join(repr(sm.speed(v, step)) for v in range(1, K + 1)))
        f.write("turning rule omega max: %r\n" % omega)
        f.write("speed change min length: %r\n" % float(change_min_length))
        for p in prims:
            f.write(render_block(p))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--K", type=int, required=True, help="number of speed levels (1..4)")
    ap.add_argument("--step", type=float, default=0.25, help="speed gap between levels (default 0.25)")
    ap.add_argument("--omega-factor", type=float, default=1.0, help="omega_max = factor x 0.5295 (default 1.0)")
    ap.add_argument("--change-min-length", type=float, default=0.0,
                    help="allow a speed change only on primitives with length >= this (default 0 = all)")
    ap.add_argument("--base", default=sm.BASE_CONTROL_SET, help="2D control set (default data/base_control_set.txt)")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    if not 1 <= args.K <= 4:
        sys.exit("K must be in 1..4")
    blocks = sm.load_base_blocks(args.base)
    prims, omega = build(blocks, args.K, args.step, args.omega_factor, args.change_min_length)
    write(args.out, prims, blocks, args.K, args.step, omega, args.change_min_length)
    print("K=%d step=%r omega=%r change_min_length=%r: %d primitives -> %s"
          % (args.K, args.step, omega, args.change_min_length, len(prims), args.out))


if __name__ == "__main__":
    main()
