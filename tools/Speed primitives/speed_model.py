"""
Speed model of DESIGN.md sections 2.1 to 2.5, in one place (Phase 2).

Only the Python standard library is used, so the tools run with /usr/bin/python3 too.

Contents:
  load_base_blocks(path)  read the 2D control set and keep every block as raw text lines
                          (so we can copy lines byte for byte) plus the parsed fields.
  speed(v, step)          s_v = 1 + (v - 1) * step
  turning_ok(...)         yaw-rate rule: kappa_max <= omega_max / max(s_v, s_v') + 1e-12
                          (the same expression and tolerance as scripts/phase1_primitive_stats.py)
  travel_cost(L, ...)     2 L / (s_v + s_v')
  abstract_heading(t, v)  a = (v - 1) * 16 + theta
  prim_id_4d(id2, v, v2)  id_2D + 1000 * p, p = 3 (v - 1) + d, d = 0 (same), 1 (up), 2 (down)

The curvature estimate kappa_max is imported from scripts/phase1_primitive_stats.py, so the numbers are
exactly the Phase 1 numbers (no second copy of the formula).
"""

import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
from phase1_primitive_stats import max_curvature  # noqa: E402

NUM_HEADINGS = 16
ID_STRIDE = 1000          # 2D IDs are 384..767 < 1000 (DESIGN.md 2.5)
TOL = 1e-12               # same tolerance as Phase 1
BASE_CONTROL_SET = os.path.join(ROOT, "data", "base_control_set.txt")
BASE_MESH_INFO = os.path.join(ROOT, "data", "base_mesh_info.txt")


def speed(v, step):
    """Speed value of level v (v = 1..K)."""
    return 1.0 + (v - 1) * step


def abstract_heading(theta, v):
    return (v - 1) * NUM_HEADINGS + theta


def split_abstract(a):
    """a -> (theta, v)."""
    return a % NUM_HEADINGS, a // NUM_HEADINGS + 1


def speed_pair_index(v, v2):
    """p = 3 (v - 1) + d, d = 0 if v2 == v, 1 if v2 == v + 1, 2 if v2 == v - 1."""
    d = {0: 0, 1: 1, -1: 2}[v2 - v]
    return 3 * (v - 1) + d


def prim_id_4d(id2, v, v2):
    return id2 + ID_STRIDE * speed_pair_index(v, v2)


def travel_cost(L, v, v2, step):
    """Travel time with constant acceleration: 2 L / (s_v + s_v')."""
    return 2.0 * L / (speed(v, step) + speed(v2, step))


def turning_ok(kappa, v, v2, step, omega):
    """Yaw-rate rule max(s_v, s_v') * kappa <= omega, written as in Phase 1."""
    return kappa <= omega / max(speed(v, step), speed(v2, step)) + TOL


def load_base_blocks(path=BASE_CONTROL_SET):
    """
    Read a control set file. Returns a list of dicts, one per primitive, in file order:
      lines: the raw lines of the block (with newline), from '===== prim description' to 'prim end'
      theta, di, dj, theta2, L (float), L_text, id, pts [(x, y)], trace [(i, j)], kappa
    Any text outside the blocks (there is none in the 2D files) is ignored.
    """
    blocks = []
    cur = None
    mode = None
    with open(path) as f:
        for line in f:
            s = line.rstrip("\n")
            if s.startswith("===== prim description: ====="):
                cur = {"lines": [line], "pts": [], "trace": []}
                mode = None
                continue
            if cur is None:
                continue
            cur["lines"].append(line)
            if mode == "pts":
                if s.startswith("---"):
                    mode = None
                else:
                    x, y = s.split()
                    cur["pts"].append((float(x), float(y)))
                continue
            if mode == "trace":
                if s.startswith("---"):
                    mode = None
                else:
                    i, j = s.split()
                    cur["trace"].append((int(i), int(j)))
                continue
            if s.startswith("start heading (number):"):
                cur["theta"] = int(s.split(": ")[1])
            elif s.startswith("goal state (i, j, heading num):"):
                di, dj, t2 = map(int, s.split(": ")[1].split())
                cur["di"], cur["dj"], cur["theta2"] = di, dj, t2
            elif s.startswith("length is:"):
                cur["L_text"] = s.split(": ")[1]
                cur["L"] = float(cur["L_text"])
            elif s.startswith("prim ID is:"):
                cur["id"] = int(s.split(": ")[1])
            elif s.startswith("trajectory is:"):
                mode = "pts"
            elif s.startswith("collision is:"):
                mode = "trace"
            elif s.startswith("prim end"):
                cur["kappa"] = max_curvature(cur["pts"])
                blocks.append(cur)
                cur = None
    return blocks


def omega_from_blocks(blocks):
    """omega_max = s_1 x (largest kappa_max) = 1.0 x max kappa (DESIGN.md 2.2)."""
    return 1.0 * max(b["kappa"] for b in blocks)
