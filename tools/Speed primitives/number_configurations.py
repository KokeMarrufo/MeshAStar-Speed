"""
Numbering of configurations and transition table for a speed-aware control set (Phase 2).

This is a copy of tools/Numbering configurations/run.py (paper Algorithms 1, 2 and 4), changed only where the
speed dimension needs it. The original run.py is not changed.

What is different from run.py, and why:
  1. Standard library only. run.py imports tools/common/KC_structs.py, which needs numpy and scipy only for
     the curve fitting and plotting parts. Here a small Primitive class keeps exactly the fields the numbering
     uses (start, goal, trace, U, id) and exactly the same __eq__ and __hash__ as KC_structs.Primitive:
     hash((start.i, start.j, start.theta, goal.i, goal.j, goal.theta)). Same hashes and the same insertion
     order give the same set iteration order, so the DFS visits configurations in the same order and the
     output file is byte-identical for the base set (checked: see DESIGN.md 3.2 and results/phase2_validate.txt).
  2. Number of headings = 16 x K abstract headings (a = (v - 1) * 16 + theta), read from the 'speed levels:'
     line of the control set (no such line = K = 1). run.py uses Theta().theta_amount = 16.
  3. The DFS can go deeper (it walks into initial successors of other bundles), so the recursion limit is
     raised. This does not change the visiting order. The largest depth reached is printed.
  4. Input and output file names come from the command line instead of being hardcoded.
Everything else (InitConf, GetSuccessors, NumberingDFS, MainProcedure, the 4 output sections and their order)
is the same code as run.py.

Usage (from the project root):
  python3 "tools/Speed primitives/number_configurations.py" data/speed_K4_control_set.txt data/speed_K4_mesh_info.txt
"""

import sys
from typing import Dict, Generator, List, Optional, Set, Tuple

sys.setrecursionlimit(20000)

NEW_LINES = ("start speed:", "goal speed:", "cost is:")
VALID_SHIFTS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


# ==============================================================================
# Minimal control set (replaces KC_structs.ControlSet / Primitive for this tool)
# ==============================================================================

class DiscreteState:
    def __init__(self, i: int, j: int, theta: int) -> None:
        self.i = i
        self.j = j
        self.theta = theta

    def __eq__(self, other: "DiscreteState") -> bool:
        return (self.i == other.i) and (self.j == other.j) and (self.theta == other.theta)

    def __hash__(self) -> int:
        return hash((self.i, self.j, self.theta))


class Primitive:
    def __init__(self, start: DiscreteState, goal: DiscreteState, trace: List[Tuple[int, int]], pid: int) -> None:
        self.start = start
        self.goal = goal
        self.collision_in_i = [c[0] for c in trace]
        self.collision_in_j = [c[1] for c in trace]
        self.U = len(trace)
        self.id = pid
        assert self.U >= 2, "Primitive collision trace must contain at least 2 cells."
        assert trace[0] == (start.i, start.j), "Collision trace must start at the primitive's origin."

    # Same as KC_structs.Primitive (tools/common/KC_structs.py)
    def __eq__(self, other: "Primitive") -> bool:
        return (self.start == other.start) and (self.goal == other.goal)

    def __hash__(self) -> int:
        return hash((self.start.i, self.start.j, self.start.theta, self.goal.i, self.goal.j, self.goal.theta))


class ControlSet:
    def __init__(self, theta_amount: int) -> None:
        self.theta_amount = theta_amount
        self.control_set: List[List[Primitive]] = [[] for _ in range(theta_amount)]

    def get_prims_heading(self, heading: int) -> List[Primitive]:
        heading %= self.theta_amount
        return self.control_set[heading]


def load_control_set(path: str) -> ControlSet:
    """Reads start heading, goal state, trace and ID of every primitive (same fields as KC_structs)."""
    K = 1
    header = False
    prims = []
    cur = None
    mode = None
    with open(path) as f:
        for line in f:
            s = line.rstrip("\n")
            if cur is None and s.startswith("speed levels:"):
                K = int(s.split(": ")[1])
                header = True
                continue
            if s.startswith("===== prim description: ====="):
                cur = {"trace": []}
                mode = None
                continue
            if cur is None:
                continue
            if mode == "pts":
                if s.startswith("---"):
                    mode = None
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
                cur["goal"] = tuple(map(int, s.split(": ")[1].split()))
            elif s.startswith("prim ID is:"):
                cur["id"] = int(s.split(": ")[1])
            elif s.startswith(NEW_LINES):
                cur.setdefault("new", set()).add(s.split(":")[0])
            elif s.startswith("trajectory is:"):
                mode = "pts"
            elif s.startswith("collision is:"):
                mode = "trace"
            elif s.startswith("prim end"):
                prims.append(cur)
                cur = None
    # Reader rule of DESIGN.md 2.6, decided once per file (B-009)
    for p in prims:
        new = p.get("new", set())
        if header and len(new) != 3:
            raise ValueError(f"{path}: prim {p['id']} misses one of start speed / goal speed / cost is (header file)")
        if not header and (new or p["theta"] >= 16 or p["goal"][2] >= 16):
            raise ValueError(f"{path}: prim {p['id']} has speed lines or heading >= 16 in a file without header")
    cs = ControlSet(16 * K)
    for p in prims:
        assert 0 <= p["theta"] < cs.theta_amount and 0 <= p["goal"][2] < cs.theta_amount
        prim = Primitive(DiscreteState(0, 0, p["theta"]), DiscreteState(*p["goal"]), p["trace"], p["id"])
        cs.control_set[p["theta"]].append(prim)
    return cs


# ==============================================================================
# From here on: the code of tools/Numbering configurations/run.py
# ==============================================================================

def step_shift(prim: Primitive, k: int) -> Tuple[int, int]:
    assert 0 <= k < prim.U - 1, "Cannot calculate shift from the last cell of the trace."
    di = prim.collision_in_i[k + 1] - prim.collision_in_i[k]
    dj = prim.collision_in_j[k + 1] - prim.collision_in_j[k]
    assert (di, dj) in VALID_SHIFTS, f"Invalid step shift: {(di, dj)}"
    return di, dj


class PrimsConfiguration:
    def __init__(self, control_set: ControlSet) -> None:
        self.control_set = control_set
        self.config_list: Set[Tuple[Primitive, int]] = set()

    def add_element(self, pair: Tuple[Primitive, int]) -> "PrimsConfiguration":
        prim, step = pair
        assert 0 <= step < prim.U, "Invalid primitive step index."
        self.config_list.add(pair)
        return self

    def __eq__(self, other: "PrimsConfiguration") -> bool:
        return self.config_list == other.config_list

    def __hash__(self) -> int:
        return hash(frozenset(self.config_list))

    def __iter__(self) -> Generator[Tuple[Primitive, int], None, None]:
        for each in self.config_list:
            yield each


def InitConf(l: int, control_set: ControlSet) -> PrimsConfiguration:
    """Algorithm 1."""
    conf = PrimsConfiguration(control_set)
    for prim in control_set.get_prims_heading(l):
        conf.add_element((prim, 0))
    return conf


class ExtendedCell:
    def __init__(self, i: int, j: int, conf: PrimsConfiguration) -> None:
        self.i = i
        self.j = j
        self.conf = conf


def GetSuccessors(u: ExtendedCell) -> List[Tuple[ExtendedCell, int]]:
    """Algorithm 2. Returns (successor cell, prim id or -1). (run.py also returns the cost, which is unused.)"""
    i, j, conf = u.i, u.j, u.conf
    control_set = conf.control_set
    confs_regular: Dict[Tuple[int, int], PrimsConfiguration] = dict()
    successors = []
    for (prim, k) in conf:
        di, dj = step_shift(prim, k)
        if k == prim.U - 2:
            psi_init = InitConf(prim.goal.theta, control_set)
            successors.append((ExtendedCell(i + di, j + dj, psi_init), prim.id))
        else:
            if (di, dj) not in confs_regular:
                confs_regular[(di, dj)] = PrimsConfiguration(control_set)
            confs_regular[(di, dj)].add_element((prim, k + 1))
    for (di, dj), psi_reg in confs_regular.items():
        successors.append((ExtendedCell(i + di, j + dj, psi_reg), -1))
    return successors


class MeshGraphBuilder:
    def __init__(self, control_set: ControlSet) -> None:
        self.control_set = control_set
        self.theta_amount = control_set.theta_amount
        self.ID_by_Conf: Dict[PrimsConfiguration, int] = dict()
        self.Conf_by_ID: Dict[int, PrimsConfiguration] = dict()
        self.next_id = 0
        self.TransTable: Dict[int, List[Tuple[int, int, int, int]]] = dict()
        self.depth = 0
        self.max_depth = 0

    def NumberingDFS(self, u: ExtendedCell) -> None:
        """Algorithm 4."""
        conf = u.conf
        if conf in self.ID_by_Conf:
            return
        self.depth += 1
        self.max_depth = max(self.max_depth, self.depth)
        curr_id = self.next_id
        self.next_id += 1
        self.ID_by_Conf[conf] = curr_id
        self.Conf_by_ID[curr_id] = conf
        self.TransTable[curr_id] = []
        for v, prim_id in GetSuccessors(u):
            self.NumberingDFS(v)
            target_id = self.ID_by_Conf[v.conf]
            self.TransTable[curr_id].append((target_id, v.i - u.i, v.j - u.j, prim_id))
        self.depth -= 1

    def MainProcedure(self) -> None:
        for theta in range(self.theta_amount):
            self.NumberingDFS(ExtendedCell(0, 0, InitConf(theta, self.control_set)))

    def start_theta(self, conf_id: int) -> Optional[int]:
        conf = self.Conf_by_ID[conf_id]
        starts = set()
        for (prim, k) in conf:
            if k != 0:
                return None
            starts.add(prim.start.theta % self.theta_amount)
        if len(starts) == 1:
            return list(starts)[0]
        return None

    def goal_theta(self, conf_id: int) -> Optional[List[int]]:
        theta = self.start_theta(conf_id)
        if theta is not None:
            return [theta]
        return None

    def get_final_thetas(self, conf_id: int) -> List[Tuple[int, int, int, int, int]]:
        result = set()
        conf = self.Conf_by_ID[conf_id]
        for (prim, k) in conf:
            if k == 0:
                result.add((prim.start.theta, 0, 0, 0, -1))
            else:
                di, dj = 0, 0
                for l in range(k, prim.U - 1):
                    a, b = step_shift(prim, l)
                    di += a
                    dj += b
                result.add((prim.goal.theta, di, dj, k, prim.id))
        return list(result)

    def save_graph_to_file(self, file_path: str) -> None:
        with open(file_path, "w") as f:
            cnt = 0
            for k in range(self.next_id):
                theta = self.start_theta(k)
                if theta is not None:
                    f.write(f"control-set-start with theta: {theta} has type: {k}\n")
                    cnt += 1
            assert cnt == self.theta_amount, f"Expected {self.theta_amount} start configurations, found {cnt}."
            cnt_goals = 0
            for k in range(self.next_id):
                thetas = self.goal_theta(k)
                if thetas is not None:
                    str_thetas = " ".join(map(str, thetas))
                    f.write(f"in goal type: {k} ends (or equal starts) prims-in-theta: {str_thetas}\n")
                    cnt_goals += 1
            assert cnt_goals == self.theta_amount, f"Expected {self.theta_amount} goal configurations, found {cnt_goals}."
            for k in range(self.next_id):
                f.write(f"start type is: {k}\n")
                for neighbor_id, di, dj, prim_id in self.TransTable[k]:
                    f.write(f"{di} {dj} {neighbor_id} {prim_id}\n")
                f.write("---\n")
            for k in range(self.next_id):
                f.write(f"final_thetas_of_type: {k} is (ft, di, dj, k, id):\n")
                for ft, di, dj, step_k, pid in self.get_final_thetas(k):
                    f.write(f"{ft} {di} {dj} {step_k} {pid}\n")
                f.write("---\n")


def number(control_set_path: str, mesh_path: str) -> MeshGraphBuilder:
    cs = load_control_set(control_set_path)
    builder = MeshGraphBuilder(cs)
    builder.MainProcedure()
    builder.save_graph_to_file(mesh_path)
    return builder


def main() -> None:
    if len(sys.argv) != 3:
        sys.exit("usage: number_configurations.py <control set file> <mesh info output file>")
    b = number(sys.argv[1], sys.argv[2])
    print(f"{sys.argv[1]}: {b.theta_amount} abstract headings, {b.next_id} configurations, "
          f"max DFS depth {b.max_depth} -> {sys.argv[2]}")


if __name__ == "__main__":
    main()
