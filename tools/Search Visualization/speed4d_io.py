"""
speed4d_io.py: readers for the Phase 3 Python prototype (4D LBA* and MeshA*).

Reads three kinds of files and checks them:
  read_map(path)                      MovingAI .map file, same character rules as the C++ loader
                                      (src/KC_searching.cpp:24-113).
  read_control_set(path, speeds)      control set file for any K, following the reader contract of
                                      DESIGN.md 2.6 exactly.
  read_mesh_info(path, control_set)   mesh info file (RECON.md section 2), with the contract checks of
                                      DESIGN.md 2.6 item 3.

Every violation raises SpeedFileError with a clear message. The command line scripts catch it, print
the message and exit with code 2 (contract item 5: nothing falls back to a default).

Only the Python standard library is used, so this runs with /usr/bin/python3 and with .venv/bin/python.
The upstream readers (tools/common/KC_structs.py, Py_Mesh.py MeshInfo) are not used here because they
need numpy, fold headings with "% 16" (which would mix speed levels) and do no checks.
"""

import math

NUM_HEADINGS = 16      # geometric headings (paper)
MAX_K = 4              # DESIGN.md 9: --speeds K with K in 1..4
MAX_PRIM_ID = 12000    # DESIGN.md 2.5: every 4D ID is < 12 x 1000
BLOCK_START = "===== prim description: ====="

# The four header lines of a K >= 2 file (DESIGN.md 2.6), in file order.
HEADER_KEYS = ("speed levels:", "speed values:", "turning rule omega max:", "speed change min length:")


class SpeedFileError(Exception):
    """Raised for any file that breaks the reader contract. The message says what and where."""


# ----------------------------------------------------------------------------------------------
# Map
# ----------------------------------------------------------------------------------------------

class GridMap:
    """
    Occupancy grid. i = row (0 at the top), j = column, like the C++ Map.
    free[i * width + j] is 1 for a free cell and 0 for a blocked cell.
    """

    def __init__(self, rows, name):
        self.name = name
        self.height = len(rows)
        self.width = len(rows[0]) if rows else 0
        self.free = bytearray(self.height * self.width)
        for i, row in enumerate(rows):
            base = i * self.width
            for j, blocked in enumerate(row):
                if not blocked:
                    self.free[base + j] = 1

    def in_bounds(self, i, j):
        return 0 <= i < self.height and 0 <= j < self.width

    def is_free(self, i, j):
        """Same as the C++ check_cell: inside the map AND traversable."""
        return 0 <= i < self.height and 0 <= j < self.width and self.free[i * self.width + j] == 1

    def crop(self, i0, j0, h, w):
        """A new map with rows i0..i0+h-1 and columns j0..j0+w-1 (used by the self-check scripts)."""
        if not (0 <= i0 and 0 <= j0 and h > 0 and w > 0 and i0 + h <= self.height and j0 + w <= self.width):
            raise SpeedFileError(f"crop {i0} {j0} {h} {w} is outside the map {self.height} x {self.width}")
        rows = []
        for i in range(i0, i0 + h):
            rows.append([self.free[i * self.width + j] == 0 for j in range(j0, j0 + w)])
        return GridMap(rows, f"{self.name} crop({i0},{j0},{h},{w})")

    def to_map_text(self):
        """MovingAI text of this map ('.' free, '@' blocked), so a crop can be given to the C++ binary."""
        lines = ["type octile", f"height {self.height}", f"width {self.width}", "map"]
        for i in range(self.height):
            base = i * self.width
            lines.append("".join("." if self.free[base + j] else "@" for j in range(self.width)))
        return "\n".join(lines) + "\n"


FREE_CHARS = set(".GS")       # C++ treats G and S as free
BLOCKED_CHARS = set("@OTW#")  # C++ treats these as obstacles


def read_map(path):
    """Read a MovingAI map exactly like src/KC_searching.cpp:24-113 (same header rule, same characters)."""
    try:
        with open(path, "r", newline="") as f:
            text = f.read()
    except OSError as e:
        raise SpeedFileError(f"cannot open map file {path}: {e}")
    lines = text.split("\n")
    idx = 0
    # Header: skip lines with height/width/type; stop after the line that contains "map".
    while idx < len(lines):
        line = lines[idx]
        idx += 1
        if "height" in line or "width" in line or "type" in line:
            continue
        if "map" in line:
            break
    rows = []
    for line in lines[idx:]:
        if line == "":
            continue
        row = []
        for c in line:
            if c in FREE_CHARS:
                row.append(False)
            elif c in BLOCKED_CHARS:
                row.append(True)
            elif c in "\r\n":
                continue
            else:
                raise SpeedFileError(f"{path}: unknown map symbol {c!r}")
        if rows and len(row) != len(rows[0]):
            raise SpeedFileError(f"{path}: map is not rectangular (row {len(rows)})")
        rows.append(row)
    if not rows or not rows[0]:
        raise SpeedFileError(f"{path}: map has no cells")
    return GridMap(rows, path)


# ----------------------------------------------------------------------------------------------
# Control set
# ----------------------------------------------------------------------------------------------

class Primitive4D:
    """
    One primitive of the 4D control set.
      a, a2      start and end abstract heading, a = (v - 1) x 16 + theta (DESIGN.md 3)
      di, dj     end cell relative to the start cell
      v, v2      start and end speed level (1..K)
      length     arc length (file line "length is:")
      cost       travel time 2 L / (s_v + s_v') (file line "cost is:"); for a K = 1 file without
                 header, cost = length (DESIGN.md 2.6)
      trace      collision trace, list of (i, j) offsets from the start cell, in order of travel
      xs, ys     sampled trajectory points (x = column, y = row offsets), only for drawing
      heading_change  "total heading change:" (for the AOL metric, not used by the search)
      geometry_id     2D geometry ID = id mod 1000 (DESIGN.md 2.5); copies of one curve share it
    """
    __slots__ = ("id", "a", "a2", "di", "dj", "v", "v2", "length", "cost", "trace", "xs", "ys",
                 "heading_change", "geometry_id")

    @property
    def theta(self):
        return self.a % NUM_HEADINGS

    @property
    def theta2(self):
        return self.a2 % NUM_HEADINGS


class ControlSet4D:
    """
    K            number of speed levels
    speeds       [s_1, ..., s_K]
    s_max        s_K (the top speed, used by the heuristic d / s_K)
    has_header   True if the file had the 4 header lines
    prims        dict id -> Primitive4D
    by_heading   list of 16 K lists, primitives in file order (same order as the C++ prims_by_heading)
    between      dict (a, di, dj, a2) -> id (the C++ prim_between_states map)
    """

    def __init__(self):
        self.path = None
        self.K = 1
        self.speeds = [1.0]
        self.s_max = 1.0
        self.omega_max = None
        self.change_min_length = None
        self.has_header = False
        self.prims = {}
        self.by_heading = []
        self.between = {}

    @property
    def num_layers(self):
        return NUM_HEADINGS * self.K


def _parse_int_list(text, n, where):
    parts = text.split()
    if len(parts) != n:
        raise SpeedFileError(f"{where}: expected {n} integers, got {text!r}")
    try:
        return [int(p) for p in parts]
    except ValueError:
        raise SpeedFileError(f"{where}: not an integer in {text!r}")


def _parse_float(text, where):
    try:
        x = float(text)
    except ValueError:
        raise SpeedFileError(f"{where}: not a number: {text!r}")
    if not math.isfinite(x):
        raise SpeedFileError(f"{where}: not a finite number: {text!r}")
    return x


def read_control_set(path, speeds=None):
    """
    Read a control set and apply the DESIGN.md 2.6 reader contract.

    speeds = None means 2D mode (no --speeds): the file must have no header (contract item 1).
    speeds = K means 4D mode: the header must say "speed levels: K"; a file without header is
    accepted only with K = 1.

    The header / no-header decision is made once per FILE, never per block:
      - no header: no block may have "start speed:", "goal speed:" or "cost is:", every heading is in
        0..15, and the reader uses v = v' = 1 and cost = length;
      - header: all four header lines, and every block has all three new lines, with
        start speed = a // 16 + 1 and goal speed = a' // 16 + 1.
    """
    try:
        with open(path, "r") as f:
            lines = f.read().split("\n")
    except OSError as e:
        raise SpeedFileError(f"cannot open control set file {path}: {e}")

    cs = ControlSet4D()
    cs.path = path

    # ---- header: everything before the first block ----
    idx = 0
    header = {}
    while idx < len(lines) and not lines[idx].startswith(BLOCK_START):
        line = lines[idx].rstrip("\r")
        idx += 1
        if line.strip() == "":
            continue
        key = next((k for k in HEADER_KEYS if line.startswith(k)), None)
        if key is None:
            raise SpeedFileError(f"{path}: line {idx}: unknown text before the first primitive: {line!r}")
        if key in header:
            raise SpeedFileError(f"{path}: line {idx}: header line {key!r} appears twice")
        header[key] = line[len(key):].strip()

    if header:
        missing = [k for k in HEADER_KEYS if k not in header]
        if missing:
            raise SpeedFileError(f"{path}: header is incomplete, missing {missing} (all four lines are required)")
        cs.has_header = True
        k_list = _parse_int_list(header["speed levels:"], 1, f"{path}: speed levels")
        cs.K = k_list[0]
        if not (1 <= cs.K <= MAX_K):
            raise SpeedFileError(f"{path}: speed levels {cs.K} is not in 1..{MAX_K}")
        vals = header["speed values:"].split()
        if len(vals) != cs.K:
            raise SpeedFileError(f"{path}: speed values has {len(vals)} numbers, expected K = {cs.K}")
        cs.speeds = [_parse_float(x, f"{path}: speed values") for x in vals]
        for a, b in zip(cs.speeds, cs.speeds[1:]):
            if not (b > a):
                raise SpeedFileError(f"{path}: speed values must be strictly increasing (s_K is the top speed)")
        if cs.speeds[0] <= 0:
            raise SpeedFileError(f"{path}: speed values must be > 0")
        cs.s_max = cs.speeds[-1]
        cs.omega_max = _parse_float(header["turning rule omega max:"], f"{path}: omega max")
        cs.change_min_length = _parse_float(header["speed change min length:"], f"{path}: speed change min length")

    # ---- contract item 1: --speeds must match the file ----
    if speeds is None:
        if cs.has_header:
            raise SpeedFileError(f"{path}: file has a speed header (speed levels: {cs.K}) but --speeds was not given "
                                 f"(2D mode needs a file without header)")
    else:
        if cs.has_header and speeds != cs.K:
            raise SpeedFileError(f"{path}: --speeds {speeds} does not match the file header 'speed levels: {cs.K}'")
        if not cs.has_header and speeds != 1:
            raise SpeedFileError(f"{path}: file has no speed header, so it is a K = 1 file, but --speeds {speeds} was given")

    L = cs.num_layers
    cs.by_heading = [[] for _ in range(L)]

    # ---- blocks ----
    cur = None
    block_line = 0
    while idx < len(lines):
        raw = lines[idx].rstrip("\r")
        idx += 1
        where = f"{path}: line {idx}"
        if raw.startswith(BLOCK_START):
            if cur is not None:
                raise SpeedFileError(f"{where}: new block starts before 'prim end' of the block at line {block_line}")
            cur = {}
            block_line = idx
            continue
        if raw.strip() == "":
            continue
        if cur is None:
            raise SpeedFileError(f"{where}: text outside a primitive block: {raw!r}")

        def put(field, value):
            if field in cur:
                raise SpeedFileError(f"{where}: field {field!r} appears twice in the block at line {block_line}")
            cur[field] = value

        if raw.startswith("start heading (number):"):
            put("a", _parse_int_list(raw.split(":", 1)[1], 1, where)[0])
        elif raw.startswith("start speed:"):
            put("v", _parse_int_list(raw.split(":", 1)[1], 1, where)[0])
        elif raw.startswith("goal state (i, j, heading num):"):
            put("goal", _parse_int_list(raw.split(":", 1)[1], 3, where))
        elif raw.startswith("goal speed:"):
            put("v2", _parse_int_list(raw.split(":", 1)[1], 1, where)[0])
        elif raw.startswith("length is:"):
            put("length", _parse_float(raw.split(":", 1)[1].strip(), where))
        elif raw.startswith("cost is:"):
            put("cost", _parse_float(raw.split(":", 1)[1].strip(), where))
        elif raw.startswith("turning on:"):
            put("turning", raw.split(":", 1)[1].strip())
        elif raw.startswith("total heading change:"):
            put("heading_change", _parse_float(raw.split(":", 1)[1].strip(), where))
        elif raw.startswith("prim ID is:"):
            put("id", _parse_int_list(raw.split(":", 1)[1], 1, where)[0])
        elif raw.startswith("trajectory is:") or raw.startswith("collision is:"):
            field = "traj" if raw.startswith("trajectory") else "trace"
            pts = []
            while True:
                if idx >= len(lines):
                    raise SpeedFileError(f"{where}: file ends inside a point list")
                row = lines[idx].rstrip("\r")
                idx += 1
                if row.startswith("---"):
                    break
                parts = row.split()
                if len(parts) != 2:
                    raise SpeedFileError(f"{path}: line {idx}: expected 2 numbers, got {row!r}")
                if field == "traj":
                    pts.append((_parse_float(parts[0], where), _parse_float(parts[1], where)))
                else:
                    pts.append(tuple(_parse_int_list(row, 2, f"{path}: line {idx}")))
            put(field, pts)
        elif raw.startswith("prim end"):
            _finish_block(cs, cur, f"{path}: block at line {block_line}")
            cur = None
        else:
            raise SpeedFileError(f"{where}: unknown line {raw!r}")

    if cur is not None:
        raise SpeedFileError(f"{path}: file ends inside the block at line {block_line} (no 'prim end')")
    if not cs.prims:
        raise SpeedFileError(f"{path}: no primitives")
    for a in range(L):
        if not cs.by_heading[a]:
            raise SpeedFileError(f"{path}: no primitive starts at abstract heading {a}")
    return cs


def _finish_block(cs, b, where):
    """Check one parsed block and add it to the control set."""
    for field in ("a", "goal", "length", "heading_change", "id", "traj", "trace"):
        if field not in b:
            raise SpeedFileError(f"{where}: missing field {field!r}")
    new_fields = [f for f in ("v", "v2", "cost") if f in b]
    L = cs.num_layers
    p = Primitive4D()
    p.id = b["id"]
    p.a = b["a"]
    p.di, p.dj, p.a2 = b["goal"]
    p.length = b["length"]
    if cs.has_header:
        if len(new_fields) != 3:
            missing = [name for f, name in (("v", "start speed:"), ("v2", "goal speed:"), ("cost", "cost is:")) if f not in b]
            raise SpeedFileError(f"{where}: header file, but the block misses {missing} (every block needs all three new lines)")
        p.v, p.v2, p.cost = b["v"], b["v2"], b["cost"]
    else:
        if new_fields:
            names = {"v": "start speed:", "v2": "goal speed:", "cost": "cost is:"}
            raise SpeedFileError(f"{where}: file without header, but the block has new speed lines "
                                 f"{[names[f] for f in new_fields]}")
        p.v, p.v2, p.cost = 1, 1, p.length
    if not (0 <= p.a < L and 0 <= p.a2 < L):
        raise SpeedFileError(f"{where}: heading {p.a} -> {p.a2} not in 0..{L - 1} (K = {cs.K})")
    if p.v != p.a // NUM_HEADINGS + 1 or p.v2 != p.a2 // NUM_HEADINGS + 1:
        raise SpeedFileError(f"{where}: speed lines (v = {p.v}, v' = {p.v2}) do not match the abstract headings {p.a}, {p.a2}")
    if not (0 <= p.id < MAX_PRIM_ID):
        raise SpeedFileError(f"{where}: primitive ID {p.id} not in 0..{MAX_PRIM_ID - 1}")
    if p.id in cs.prims:
        raise SpeedFileError(f"{where}: primitive ID {p.id} appears twice")
    if not (p.length > 0 and p.cost > 0):
        raise SpeedFileError(f"{where}: length and cost must be > 0 (got {p.length}, {p.cost})")
    trace = b["trace"]
    if len(trace) < 2 or trace[0] != (0, 0) or trace[-1] != (p.di, p.dj):
        raise SpeedFileError(f"{where}: collision trace must have >= 2 cells, start at (0, 0) and end at the goal shift")
    for (i1, j1), (i2, j2) in zip(trace, trace[1:]):
        if max(abs(i2 - i1), abs(j2 - j1)) != 1:
            raise SpeedFileError(f"{where}: collision trace is not a chain of 8-neighbour cells")
    key = (p.a, p.di, p.dj, p.a2)
    if key in cs.between:
        raise SpeedFileError(f"{where}: two primitives between the same states {key} (ids {cs.between[key]}, {p.id})")
    p.trace = trace
    # Trajectory file points are (x, y) = (column offset, row offset), as drawn by tools/common.
    p.xs = [pt[0] for pt in b["traj"]]
    p.ys = [pt[1] for pt in b["traj"]]
    p.heading_change = b["heading_change"]
    p.geometry_id = p.id % 1000
    cs.prims[p.id] = p
    cs.by_heading[p.a].append(p)
    cs.between[key] = p.id


# ----------------------------------------------------------------------------------------------
# Mesh info
# ----------------------------------------------------------------------------------------------

class MeshInfo4D:
    """
    num_configs        number of configurations (read from the file)
    initial_config     list of 16 K: abstract heading a -> configuration ID of Psi_a
    heading_of_config  list of num_configs: configuration ID -> a for initial ones, -1 otherwise
    successors[c]      list of (di, dj, next_config, prim_id), prim_id = -1 for a cost 0 move
    finals[c]          list of (ft, di, dj, k, prim_id): end abstract heading, remaining shift from this
                       cell to the end cell, current step k (0-based) along the trace, primitive ID
    """

    def __init__(self):
        self.path = None
        self.num_configs = 0
        self.initial_config = []
        self.heading_of_config = []
        self.successors = []
        self.finals = []


def read_mesh_info(path, cs):
    """Read a mesh info file and check it against the control set (DESIGN.md 2.6, contract item 3)."""
    try:
        with open(path, "r") as f:
            lines = [l.rstrip("\r") for l in f.read().split("\n")]
    except OSError as e:
        raise SpeedFileError(f"cannot open mesh info file {path}: {e}")

    L = cs.num_layers
    sec1 = {}       # a -> config
    sec2 = {}       # config -> a
    succ = {}
    fin = {}
    idx = 0
    while idx < len(lines):
        line = lines[idx]
        idx += 1
        where = f"{path}: line {idx}"
        if line.strip() == "":
            continue
        p = line.split()
        if line.startswith("control-set-start with theta:"):
            # control-set-start with theta: <a> has type: <id>
            if len(p) != 7:
                raise SpeedFileError(f"{where}: bad initial configuration line {line!r}")
            a, c = int(p[3]), int(p[6])
            if a in sec1:
                raise SpeedFileError(f"{where}: heading {a} has two initial configuration lines")
            sec1[a] = c
        elif line.startswith("in goal type:"):
            # in goal type: <id> ends (or equal starts) prims-in-theta: <a>
            if len(p) != 10:
                raise SpeedFileError(f"{where}: bad inverse map line {line!r}")
            c, a = int(p[3]), int(p[9])
            if c in sec2:
                raise SpeedFileError(f"{where}: configuration {c} has two inverse map lines")
            sec2[c] = a
        elif line.startswith("start type is:"):
            c = int(line.split(":", 1)[1])
            if c in succ:
                raise SpeedFileError(f"{where}: transition block of configuration {c} appears twice")
            rows = []
            while True:
                if idx >= len(lines):
                    raise SpeedFileError(f"{where}: file ends inside a transition block")
                row = lines[idx]
                idx += 1
                if row.startswith("---"):
                    break
                rows.append(tuple(_parse_int_list(row, 4, f"{path}: line {idx}")))
            succ[c] = rows
        elif line.startswith("final_thetas_of_type:"):
            c = int(p[1])
            if c in fin:
                raise SpeedFileError(f"{where}: Finals block of configuration {c} appears twice")
            rows = []
            while True:
                if idx >= len(lines):
                    raise SpeedFileError(f"{where}: file ends inside a Finals block")
                row = lines[idx]
                idx += 1
                if row.startswith("---"):
                    break
                rows.append(tuple(_parse_int_list(row, 5, f"{path}: line {idx}")))
            fin[c] = rows
        else:
            raise SpeedFileError(f"{where}: unknown line {line!r}")

    # ---- section 1 and 2: exactly 16 K initial configurations (contract item 3) ----
    if sorted(sec1) != list(range(L)):
        raise SpeedFileError(f"{path}: expected exactly {L} initial configuration lines (one per abstract heading "
                             f"0..{L - 1}, K = {cs.K}), found {len(sec1)}")
    if len(sec2) != L or any(sec1.get(a) != c for c, a in sec2.items()):
        raise SpeedFileError(f"{path}: the inverse map (section 2) does not match section 1")
    if len(set(sec1.values())) != L:
        raise SpeedFileError(f"{path}: two headings share one initial configuration")

    # ---- configurations: IDs must be exactly 0..N-1 in both tables ----
    n = len(succ)
    if sorted(succ) != list(range(n)) or sorted(fin) != list(range(n)):
        raise SpeedFileError(f"{path}: configuration IDs must be 0..N-1 with one transition block and one "
                             f"Finals block each (found {len(succ)} and {len(fin)} blocks)")
    mi = MeshInfo4D()
    mi.path = path
    mi.num_configs = n
    mi.initial_config = [sec1[a] for a in range(L)]
    mi.heading_of_config = [-1] * n
    for a, c in sec1.items():
        if not (0 <= c < n):
            raise SpeedFileError(f"{path}: initial configuration {c} of heading {a} is not < {n}")
        mi.heading_of_config[c] = a

    # ---- transition rows: next ID < N, prim IDs exist, initial successor exactly when prim >= 0 ----
    for c in range(n):
        for (di, dj, nxt, pid) in succ[c]:
            where = f"{path}: configuration {c}, row {di} {dj} {nxt} {pid}"
            if max(abs(di), abs(dj)) != 1:
                raise SpeedFileError(f"{where}: step is not to an 8-neighbour cell")
            if not (0 <= nxt < n):
                raise SpeedFileError(f"{where}: next configuration is not < {n}")
            if pid == -1:
                if mi.heading_of_config[nxt] >= 0:
                    raise SpeedFileError(f"{where}: prim_id -1 but the successor is an initial configuration")
            else:
                if pid not in cs.prims:
                    raise SpeedFileError(f"{where}: primitive {pid} is not in the control set")
                if mi.initial_config[cs.prims[pid].a2] != nxt:
                    raise SpeedFileError(f"{where}: next configuration is not the initial configuration of "
                                         f"the end heading of primitive {pid}")
        mi.successors.append(succ[c])

    # ---- Finals rows ----
    for c in range(n):
        rows = fin[c]
        a = mi.heading_of_config[c]
        where = f"{path}: Finals of configuration {c}"
        if a >= 0:
            if rows != [(a, 0, 0, 0, -1)]:
                raise SpeedFileError(f"{where}: an initial configuration must have the one row '{a} 0 0 0 -1'")
        else:
            if not rows:
                raise SpeedFileError(f"{where}: empty Finals list for a non-initial configuration")
            for (ft, di, dj, k, pid) in rows:
                if pid not in cs.prims:
                    raise SpeedFileError(f"{where}: primitive {pid} is not in the control set")
                pr = cs.prims[pid]
                # The entry says: primitive pid is at trace index k here, and its end cell is (di, dj) away.
                if ft != pr.a2 or not (1 <= k <= len(pr.trace) - 2):
                    raise SpeedFileError(f"{where}: row {ft} {di} {dj} {k} {pid} does not match primitive {pid}")
                ti, tj = pr.trace[k]
                if (di, dj) != (pr.di - ti, pr.dj - tj):
                    raise SpeedFileError(f"{where}: row {ft} {di} {dj} {k} {pid}: shift does not match the trace")
        mi.finals.append(rows)
    return mi


def parse_state(text, speeds, kind):
    """
    Parse a --start or --goal string.
    2D mode (speeds None): "i j theta", v = 1 (goal: any speed).
    4D mode: "i j theta v"; start v in 1..K; goal v in 0..K (0 = any speed).
    Returns (i, j, theta, v).
    """
    parts = text.split()
    n = 3 if speeds is None else 4
    if len(parts) != n:
        raise SpeedFileError(f"--{kind} needs {n} integers {'(i j theta)' if n == 3 else '(i j theta v)'}, got {text!r}")
    try:
        vals = [int(x) for x in parts]
    except ValueError:
        raise SpeedFileError(f"--{kind}: not an integer in {text!r}")
    if n == 3:
        vals.append(1 if kind == "start" else 0)
    i, j, theta, v = vals
    K = 1 if speeds is None else speeds
    if not (0 <= theta < NUM_HEADINGS):
        raise SpeedFileError(f"--{kind}: theta {theta} not in 0..15")
    low = 1 if kind == "start" else 0
    if not (low <= v <= K):
        raise SpeedFileError(f"--{kind}: speed {v} not in {low}..{K}")
    return i, j, theta, v
