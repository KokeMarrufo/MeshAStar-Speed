# RECON: how the MeshA* code works (Phase 1)

Author: Student. Date: 2026-11-06. Upstream commit 12574ff (results/env.txt).
All line numbers are for the unchanged upstream files in this folder. Paper text used:
media/2412.10320v2.pdf (arXiv v2, 7 Dec 2025, "extended version of the AAAI-26 paper", with the appendix).

## 0. MeshA* in plain words, with a tiny example

The problem: a car-like robot on a grid. A state is (i, j, theta): a cell and one of 16 headings.
A motion primitive is a short, smooth, precomputed move from one state to another. It has a cost (its length)
and a collision trace: the list of cells it sweeps. The base control set has 24 primitives per heading
(384 in total, data/base_control_set.txt).

LBA* (lattice-based A*) is plain A* on states. To expand a state it takes all 24 primitives of that heading,
checks every cell of every trace against the map, and pushes the end states into OPEN.

MeshA* searches cell by cell instead. Its search node is an extended cell u = (i, j, Psi): a cell plus the set Psi
of "which primitives are passing through this cell, and at which step of their trace" (paper Definition 1).
Many primitives start the same way, so for the first few cells they travel together in one node. A node is
split only when the primitives go to different neighbour cells. When a primitive reaches its last cell, it
creates an initial extended cell (Definition 2), which is just the lattice state (i, j, theta') again, and the
primitive cost is paid there (Definition 5). Moves inside a primitive cost 0.

Tiny example, heading 0 (from data/base_mesh_info.txt, configuration IDs are called "types" in the file):
- Config 0 is the initial configuration for theta = 0: all 24 primitives of heading 0 at step k = 0.
  Its transition table rows are `0 1 0 388` and `0 1 1 -1`. Meaning: one step to cell (i, j+1).
  The 1-cell straight primitive 388 ends there, so we get an initial successor (config 0 again, heading 0)
  with cost = length of 388 = 1.0. The other 23 primitives go on together into config 1 (cost 0).
- Config 1 has one row `0 1 2 -1`: the 23 primitives all move right again, into config 2.
- Config 2 has three rows: `0 1 3 -1`, `1 0 876 -1`, `-1 0 878 -1`. Here the bundle splits:
  19 primitives go straight (config 3), the left-turning ones go up (config 876), the right-turning ones go down (878).
- Now suppose the cell above is an obstacle. MeshA* checks that one cell once and drops config 876, which is
  all the left-turning primitives at once. LBA* would have checked the trace of each of those primitives on its own.
- The heuristic of config 3 (19 primitives inside) is the minimum over those 19 primitives of
  (cost of the primitive + Euclidean distance from its end cell to the goal) (Definition 7). So a primitive
  that goes the wrong way is "seen" as bad after 3 cells, not after the whole primitive.

Why it is still optimal: every path of primitives maps to a path of extended cells with the same cost and the
same cells (Theorem 2), and every path of extended cells between initial cells maps back to primitives with the
same cost (Theorem 3, Algorithm 3). So the best cost is the same in both graphs (Theorem 4).

## 1. Folder map

### src/ and include/ (C++17 planner, binary `mesh_astar`)

| File | What it does | Key items (file:line) |
|---|---|---|
| include/common.hpp | Global compile-time constants | NUM_HEADINGS 16 (:9), MAX_CONFIGS 1800 (:15), MAX_TESTS 10 (:18), MAX_MAP_WIDTH/HEIGHT 1200 (:22-23), MAX_PRIM_ID 1000 (:27) |
| include/rassert.hpp | Assertion macro. `#define DEBUG` is ON (:6), so asserts run in the release build too (small cost for every planner). | rassert (:11-14) |
| include/KC_heap.hpp, src/KC_heap.cpp | Memory pool MyHEAP for Vertex and SearchNode objects, handles are int indices (ptrVertex, ptrSearchNode). | MyHEAP() starts with N = 100000 (src/KC_heap.cpp:51-71, N at :57), resize() doubles (:73-90), new_Vertex (:112, :125), new_SearchNode (:139), delete_SearchNode also frees its Vertex (:160-167) |
| include/KC_structs.hpp, src/KC_structs.cpp | Vertex, Primitive, ControlSet, MeshInfo and their file loaders | Vertex union theta/config_id (hpp:38-43); ControlSet::load_primitives (cpp:84-171); check_theta (cpp:79-82); get_prim_between_states (cpp:177-182); cost() returns length (cpp:184-189); MeshInfo constructor (cpp:201-207); MeshInfo::load (cpp:214-303) |
| include/KC_searching.hpp, src/KC_searching.cpp | Map, SearchNode, NodeCompare, SearchTree (OPEN and CLOSED) | Map::read_file_to_cells (cpp:24-113); NodeCompare (cpp:150-157); SearchTree() allocates the closed bitset (cpp:163-178, size at :174-177); index_in_closed (cpp:180-205); add_to_closed (cpp:215-242); was_expanded (cpp:244-261); get_best_node_from_open (cpp:263-289) |
| include/KC_astar.hpp | Generic A* loop, templated on the "params" policy | add_start_node_to_open (:23-40), StepAstar (:42-102), AstarSearch (:104-131) |
| include/KC_search_params.hpp, src/KC_search_params.cpp | The two policies: StateLatticeParams (LBA*, LazyLBA*) and MeshGraphParams (MeshA*) | see section 4 |
| include/KC_algorithms.hpp, src/KC_algorithms.cpp | SearchAlgorithm wrapper: runs one planner, times it, rebuilds the path, writes the result file | metric_length (:19-30), metric_AOL (:32-47), reconstruct_path_lattice (:93-136), reconstruct_path_mesh = Algorithm 3 (:138-197), solve (:199-259), dump_result_of_search (:261-304) |
| src/KC_testing.cpp | main(), CLI, single mode, fork benchmark mode | hardcoded benchmark lists (:36-57), load_scenarios with seed 12345 (:64-99), parse_state_string 3 ints (:101-107), solve_single_instance (:113-174), run_test_suite (:180-241), run_fork_benchmark (:243-297), main / getopt (:317-374) |
| Makefile | g++ build; needs `OPT1="-O3 -flto -Wno-unused-function"` on Apple clang (STATUS.md Phase 0) | |

### data/

| File | Content |
|---|---|
| base_control_set.txt | 384 primitives (16 headings x 24), IDs 384 to 767. Used in the paper. |
| base_mesh_info.txt | Mesh graph for the base set: 880 configurations, 16 of them initial. |
| add_control_set.txt / add_mesh_info.txt | A smaller extra set: 112 primitives, 384 configurations. Not used in the paper experiments. |

The same files are also copied inside tools/Numbering configurations/ and tools/Generating control set/ (I checked that data/base_* and the tools copies are identical with `diff -q`).

### tools/ (Python, needs numpy and scipy, which are NOT installed on this Mac)

| Folder | Files | What they do |
|---|---|---|
| common | KC_structs.py | State, DiscreteState, ShortTrajectory (cubic curvature spiral k(s) = k0 + a s + b s^2 + c s^3, :76-240), Primitive (:243-305, hash = start and goal state), ControlSet (:308-455, `heading %= theta_amount` at :334), Theta (:457-532, 16 headings hardcoded at :463-464; headings 1, 3, ... are atan(1/2), atan(2), not multiples of 22.5 degrees) |
| common | KC_searching.py, KC_graphics.py | Python Map, SearchNode, SearchTreePQD and a generic astar(); plotting helpers |
| Generating control set | trajectory_optimization.py, create_prims_file.py, 3 notebooks | Newton method that bends a cubic spiral until it hits the target state (trajectory_optimization.py:69-116); writing primitives in the control set file format and making the 90/180/270 degree rotated copies (create_prims_file.py:41-138); base_control_set_generation.ipynb lists the 24 target states per heading class |
| Numbering configurations | run.py | Algorithms 1, 2, 4 of the paper: InitConf (:158-169), GetSuccessors (:187-246), NumberingDFS (:283-315), MainProcedure (:318-338), writes the mesh info file (:399-445). Runs on hardcoded file names in the current folder (:455-458). |
| Search Visualization | Py_LBA.py, Py_Mesh.py, visualize.py, Interactive_Demo.ipynb | Slow, readable Python LBA* and MeshA* with live drawing and GIF export. Good starting point for the Phase 3 prototype. |
| Experiment Process | metrics_and_plots.ipynb | Parses res/ benchmark files, pivots per map, makes the cost table and the runtime-ratio and checked-cells plots |
| Playground | wrapper.py, Analysis.ipynb | compile_and_run() calls make and the binary in single mode (:14-97), parse_result_file (:99-162), trajectory plotting |

## 2. Data file formats (exact fields)

### Control set file (parsed by src/KC_structs.cpp:84-171)
One block per primitive:
```
===== prim description: =====
start heading (number): <theta>                      (0..15, checked by check_theta)
goal state (i, j, heading num): <di> <dj> <theta'>   (end state relative to the start cell)
length is: <float>                                   (arc length, this is the cost)
turning on: <int>                                    (heading steps between start and end; ignored by C++)
total heading change: <float>                        (integral of |curvature|, used for the AOL metric)
prim ID is: <id>                                     (0 <= id < MAX_PRIM_ID)
trajectory is:
<x> <y>        (one line per sample, about every 0.1 cell; skipped by C++, used for plots)
---
collision is:
<i> <j>        (collision trace, in order of travel, relative to the start cell; first is 0 0)
---
prim end
```
On `prim end` the loader stores the primitive in prims_by_heading[theta], in list_all_prims[id], and in the map
prim_between_states[(theta, di, dj, theta')] = id (:156-166). In the base set all 384 keys are unique
(checked with awk in Phase 1), which is the paper's "at most one primitive between two states" rule.
Note: i is the row (y), j is the column (x).

### Mesh info file (parsed by src/KC_structs.cpp:214-303, written by run.py:399-445; "type" means configuration ID)
Four sections, in this order:
1. `control-set-start with theta: <theta> has type: <id>`: initial configuration for each heading (16 lines). Fills initial_config_by_theta.
2. `in goal type: <id> ends (or equal starts) prims-in-theta: <theta>`: the inverse map (16 lines). Fills theta_by_initial_config (-1 for non-initial).
3. Transition table, one block per configuration:
   `start type is: <id>`, then lines `<di> <dj> <next_id> <prim_id>`, then `---`.
   (di, dj) is the step to an 8-neighbour cell. prim_id >= 0 means "this primitive ends here, the successor is initial, cost = cost of prim_id". prim_id = -1 means a regular successor with cost 0.
4. Finals (Definition 6), one block per configuration:
   `final_thetas_of_type: <id> is (ft, di, dj, k, id):`, then lines `<ft> <di> <dj> <k> <prim_id>`, then `---`.
   For every primitive in the configuration: its final heading ft, the remaining shift (di, dj) from this cell to its end cell, its current step k (0-based), and its ID. For an initial configuration the block has one line `<theta> 0 0 0 -1`.

### Result files
Single mode writes `<prefix>result_{LazyLBAstar,LBAstar,MeshAstar}.txt` (src/KC_algorithms.cpp:261-304): parameters, start, finish, Solved, Expansions (Steps), Collision Checks, Search / Reconstruction / Total Time (s), Path Cost, Path Length, AOL, then the primitive ID sequence. Benchmark mode writes `res/<map>_<mesh>_<cs>_w<w>_R0_A0.txt` (format in STATUS.md Phase 0).

## 3. How a configuration is numbered and how the transition table works

Numbering (paper Appendix B, Algorithm 4 and Theorem 5; code run.py:283-338):
- For every heading theta (0..15) build the initial configuration Psi_theta = {(prim, 0) : prim starts at theta} (Algorithm 1) and put it at cell (0, 0).
- Run a depth-first search. The first time a configuration is seen it gets the next free number (0, 1, 2, ...). Then GetSuccessors (Algorithm 2) is called and the DFS goes into every successor.
- GetSuccessors groups the primitives of Psi by the direction of their next step. If a primitive is at its second-to-last cell (k == U - 2 with 0-based k, run.py:215), its next step ends it, so it gives an initial successor Psi_theta' with cost = its length. All other primitives with the same step (di, dj) form one regular successor configuration (cost 0).
- Because the mesh graph is the same everywhere on the grid (regularity), the successors only depend on Psi, not on (i, j). So each configuration needs to be analysed once, at (0, 0).
- Two configurations are equal if they hold exactly the same set of (primitive, k) pairs (run.py:141-150).
- Result for the base set: 880 configurations. I checked (scripts/phase1_primitive_stats.py, results/phase1_primitive_stats_step0.25.txt) that every non-initial configuration belongs to exactly one start heading's bundle: per bundle 52 (cardinal headings), 45 (odd headings), 78 (diagonal headings), sum 880, zero shared. This makes sense: a primitive starts at only one heading, and a regular successor only holds primitives of its parent.

Transition table: MeshInfo::successors[id] is a list of (di, dj, next_id, prim_id) (src/KC_structs.hpp:128). Successor generation in MeshA* is then a table lookup plus one cell check per row (src/KC_search_params.cpp:478-505). This is why MeshA* expansions are cheap.

## 4. How the three planners are implemented

All three use the same A* loop (include/KC_astar.hpp:104-131) and the same SearchTree.

### Common parts
- OPEN: `std::priority_queue<ptrSearchNode, vector<ptrSearchNode>, NodeCompare>` (include/KC_searching.hpp:73).
- Tie-breaking: NodeCompare is `return n1->f > n2->f;` (src/KC_searching.cpp:150-157). Only f is compared. There is no second key (no g, no insertion counter). So among nodes with equal f the pop order is whatever the standard library heap (push_heap / pop_heap) happens to produce. The C++ standard does not fix this order, and libc++ (Apple clang, our build) and libstdc++ (GCC, the paper's build) implement the sift steps differently. This is why our expansion counts can differ from the paper's res/ files while costs agree.
- Duplicates: no decrease-key. Every successor is pushed. When a node is popped, it is thrown away if its state is already in CLOSED (src/KC_searching.cpp:263-289). There is no reopening. With a consistent heuristic this is still optimal at w = 1 and bounded at w > 1 (paper "Empirical Evaluation", citing Chen and Sturtevant 2021).
- CLOSED: a bitset `fast_closed`, one bit per (i, j, layer). Allocated in the SearchTree constructor (src/KC_searching.cpp:174-177) with size MAX_MAP_HEIGHT x MAX_MAP_WIDTH x MAX_CONFIGS / 8 = 1200 x 1200 x 1800 / 8 = 324,000,000 bytes, for every search, for every planner (also LBA*, which only needs 16 layers). layer = theta for LBA*, config_id for MeshA*; both are read through the Vertex union field `config_id` (src/KC_searching.cpp:229, :277). Index = layer x 1200 x 1200 + i x 1200 + j (:198-204). This is the real cause of the ~330 MB peak RSS (bug B-001).
- Successors are checked against CLOSED when they are generated as well (was_expanded), so already-closed states are not even pushed.
- Expansion count "steps" = number of loop iterations of AstarSearch (one pop that passed the duplicate check, or one lazy-rejected pop chain).
- Time: clock() CPU time around AstarSearch only (src/KC_algorithms.cpp:220-226, :232-238). Building SearchTree (the 324 MB zero fill) happens in the params constructor, before the clock starts, so it is not timed. There is no time limit anywhere.
- Goal test (R = 0, A = 0 in all our runs): same cell and same heading (src/KC_search_params.cpp:96-105, :218-236). The goal test is done when a node is popped, not when it is generated (include/KC_astar.hpp:86).

### LBA* (StateLatticeParams, lazy = false)
- Node = (i, j, theta). Start = the start state (:92-94).
- get_successors (:107-143): for each primitive of heading theta: check the whole collision trace first (check_primitive, :128, counts every checked cell), then that the end cell is inside the map, then that the end state is not closed (:130-132). Note the order: the trace is checked even when the end state is already closed. Cost = control_set->cost(id) = length (:137).
- Heuristic: w x Euclidean distance from (i, j) to the goal cell (:145-151).
- Path rebuild: walk parent pointers and look up the primitive between each pair of states (src/KC_algorithms.cpp:93-136).

### LazyLBA* (same class, lazy = true)
- Successors are pushed without collision checking. When a node is popped, lazy_check_collision (:153-179) finds the primitive from parent to node with a std::map lookup and checks its trace; if it collides, the node is deleted and the next one is popped (include/KC_astar.hpp:64-81).
- Same expansions as LBA* in our baseline (STATUS.md), fewer checked cells, but more heap work.

### MeshA* (MeshGraphParams)
- Node = (i, j, config_id). Start = (i, j, initial_config_by_theta[theta]) (:205-216).
- Goal test: only initial cells can be goals; theta is recovered with theta_by_initial_config (:218-236).
- Parent pointers skip non-initial cells: a node's parent is always the last initial cell (mesh_set_parent, :238-260). Non-initial nodes are deleted right after expansion (mem_after_closed = false), so memory is like LBA* (paper Appendix B "Memory Consumption").
- get_successors (:406-506) has two parts:
  1. "Direct jump" (:419-474), only for non-initial nodes: count the endpoints in Finals(u) whose end cell is free and not closed. If none: dead end. If exactly one: check the rest of that primitive's trace (from step k) in one go and push the initial cell at its end directly, with the full primitive cost.
  2. Otherwise Algorithm 2 by table lookup (:476-505): for each row (di, dj, next, prim) check the one cell (i + di, j + dj), skip it if mesh_should_prune says so, cost = cost(prim) if prim >= 0 else 0.
- mesh_should_prune (:262-304): prune if the node is already closed; never prune other initial cells; prune a non-initial node if every endpoint in Finals(u) is blocked or closed (the paper's "terminal pruning rule", section "On The Efficiency Of MeshA*").
- Heuristic base_heuristic (:508-564) = Definition 7: for an initial cell, Euclidean distance to goal (:521-523). For a non-initial cell, min over Finals(u) of (cost(prim) + Euclidean distance from the end cell to goal), where an end cell that is blocked or already closed gets distance 1e9 (:550-555, so it is ignored unless all are bad). Then MeshGraphParams::heuristic multiplies the whole value by w (:566-568). So at w > 1 the primitive cost inside h is also multiplied by w (important for the w = 8 question, DESIGN.md section 11).
- A commented-out faster version ("corridor skipping", :306-404) skips nodes with one successor. Not used.
- Lazy mode is not supported (rassert at :412).

## 5. Where "16 headings" and other sizes are baked in

C++:
- include/common.hpp:9 NUM_HEADINGS 16; :15 MAX_CONFIGS 1800 (base set needs 880); :22-23 map limit 1200; :27 MAX_PRIM_ID 1000 (base IDs go up to 767).
- src/KC_structs.cpp:75 prims_by_heading has NUM_HEADINGS rows; :76 list_all_prims has MAX_PRIM_ID slots; :79-82 check_theta; :133 ID bound; :202-206 MeshInfo arrays sized MAX_CONFIGS and NUM_HEADINGS; :209-212 check_config_limit.
- src/KC_searching.cpp:174 bitset size; :193-196 and :252-254 index bounds.
- src/KC_search_params.cpp:21-29 angle_dist modulo NUM_HEADINGS; :86 and :198 assert A < NUM_HEADINGS.
- src/KC_testing.cpp:74 random start/goal headings in [0, NUM_HEADINGS - 1]; :101-107 states are 3 integers.
Python:
- tools/common/KC_structs.py:463-464 and :498-532 (Theta fixed at 16 angles, `% 16` everywhere); :325 and :334 ControlSet uses theta_amount and `heading %= theta_amount`.
- tools/Numbering configurations/run.py:328 loops over theta_amount headings; :353 `prim.start.theta % self.theta_amount`; :414 and :426 assert exactly theta_amount initial configurations.

## 6. Every place that must change for the speed dimension

Design idea (DESIGN.md section 3): use the paper's own trick from Appendix D ("Generalizations"): fold
(theta, v) into one "abstract heading" a = (v - 1) x 16 + theta, a in 0..16K - 1. With K = 1, a = theta, so all
2D IDs stay the same. Then most code only needs "16" replaced by "16 x K", plus the new cost and heuristic.

| # | Place | Change |
|---|---|---|
| 1 | include/common.hpp:9, :15, :27 | Keep NUM_HEADINGS = 16 as the number of geometric headings. Add a run-time number of layers = 16 x K. MAX_CONFIGS: read the real count from the mesh file (bound 880 x K, DESIGN.md 3.4). MAX_PRIM_ID: at least 12000 (ID scheme in DESIGN.md 2.5). |
| 2 | src/KC_structs.cpp:75, :79-82, :202-206 | Size prims_by_heading, initial_config_by_theta and the bounds checks with 16 x K. Size MeshInfo arrays from the file. |
| 3 | src/KC_structs.cpp:84-171, :184-189 | Parse a new optional line `cost is: <float>` (travel time). cost() returns it; if the line is missing (2D files) it returns length as today. Parse optional `start speed:` / `goal speed:` lines only for checks. |
| 4 | src/KC_searching.cpp:163-205 | Bitset sized from the real map height x width x number of layers (fixes the 324 MB issue; does not change search order). |
| 5 | src/KC_search_params.cpp:21-29, :96-105, :218-236 | Goal test on theta = a mod 16 and, if a goal speed is set, on v = a / 16 + 1. angle_dist only on the geometric part. |
| 6 | src/KC_search_params.cpp:145-151, :521-523, :554 | Heuristic = Euclidean distance / s_max (s_max = speed of level K). With K = 1, s_max = 1.0, so the value is bit-identical. |
| 7 | src/KC_search_params.cpp:545 | No code change (uses cost(), which becomes travel time), but it is where the 4D cost enters Definition 7. |
| 8 | include/KC_astar.hpp:104-131 | Optional time limit (check clock() every 1024 iterations, return "timeout"), and counters for peak OPEN size and peak live nodes. |
| 9 | src/KC_heap.cpp | Track peak number of live SearchNodes (for the memory metric). |
| 10 | src/KC_testing.cpp:101-107, :113-174, :317-374 | CLI: `--speeds K`, 4-integer states, `--planner`, `--time-limit`, `--stats-out` (DESIGN.md section 9). Default path (no new flags) unchanged. |
| 11 | src/KC_algorithms.cpp:261-304 | In 4D mode only, print start/finish as (i, j, theta, v) and the travel time. In 2D mode the file must stay byte-identical except time lines. |
| 12 | src/KC_testing.cpp:64-99 | Benchmark mode: not used for 4D (our scripts call single mode, one planner per process). Leave it as is. |
| 13 | tools/common/KC_structs.py, tools/Numbering configurations/run.py | They need numpy and scipy (not installed) and assume 16 headings. Phase 2 plan: new standalone, standard-library-only scripts in scripts/ that copy the run.py algorithm line by line but loop over 16 x K abstract headings. First test: on the base set they must reproduce data/base_mesh_info.txt. (Phase 2: done in tools/Speed primitives/ instead of scripts/, see section 7; the base and add mesh files are reproduced byte for byte.) |
| 14 | tools/Search Visualization/Py_LBA.py, Py_Mesh.py | Base for the Phase 3 Python prototype (needs numpy, or a numpy-free copy). |

## 7. Phase 2 additions: tools/Speed primitives/ (Student, 2026-11-06)

Why this folder: it is a data-generation tool like tools/Generating control set and tools/Numbering configurations,
so it sits next to them. The upstream folders are not changed. Analysis scripts stay in scripts/.

| File | What it does |
|---|---|
| speed_model.py | The speed rules of DESIGN.md 2.1 to 2.5 in one place (speeds, turning rule, cost, abstract heading, 4D ID). Reads the base control set as raw text blocks. kappa_max comes from scripts/phase1_primitive_stats.py. |
| make_speed_control_set.py | Writes one speed-aware control set (`--K`, `--step`, `--omega-factor`, `--change-min-length`, `--out`). Format: DESIGN.md 2.6. |
| number_configurations.py | Copy of run.py (Algorithms 1, 2, 4) without numpy, for 16 x K abstract headings; file names on the command line. Reproduces data/base_mesh_info.txt and data/add_mesh_info.txt byte for byte. |
| build_all.py | Builds all 11 sets: data/speed_K{1..4}_* and data/sweeps/* (DESIGN.md 12). |

All four use only the Python standard library. Related scripts: scripts/phase2_validate.py, scripts/phase2_counts.py,
scripts/phase2_plots.py (needs .venv for matplotlib).

## 8. Phase 3 additions: the Python prototype (Student, 2026-11-06)

New files next to the upstream ones in tools/Search Visualization/ (Py_LBA.py, Py_Mesh.py, visualize.py and
tools/common/ are not changed). All new planner files use only the standard library.

| File | What it does |
|---|---|
| speed4d_io.py | Readers with the DESIGN.md 2.6 contract: map (same characters and header rule as src/KC_searching.cpp:24-113), control set for any K, mesh info. Every violation raises SpeedFileError; the CLI exits with code 2. |
| search4d_core.py | Shared parts: float32 rounding f32(), a heap with the exact element moves of libc++ std::priority_queue, Node, SearchTree (OPEN, CLOSED as a set of keys layer x H x W + i x W + j), the A* loop (copy of include/KC_astar.hpp), counters (DESIGN.md 6.2, 6.3), path rebuild. |
| Py_LBA4D.py | run_lba (upstream successor loop, src/KC_search_params.cpp:107-143) and run_lba_strong (DESIGN.md 7.6). |
| Py_Mesh4D.py | run_mesh: the C++ MeshGraphParams logic (direct jump, table rows, mesh_should_prune, Definition 7 heuristic with the 1e9 rule, w times the whole h). |
| run4d.py | CLI, one JSON line per planner. Optional demo flags: --pretty (readable table, verdict and path steps instead of JSON, stdlib only) and --plot FILE.png (one panel per planner, needs matplotlib). |
| path_check4d.py | Independent path validator (T8): continuity with speed, speed rule, collision-free, goal set, cost sum. |

Why the prototype copies the C++ code and not the upstream Python: the upstream Py_Mesh.py is a simpler variant.
Its heuristic ignores CLOSED (only blocked endpoints are left out), it has no direct jump, it prunes the popped
node (after closing it) instead of the successor, and it relaxes g with a dictionary. Py_LBA.py checks the end
cell before the trace and also relaxes g. Both use Python's heapq, which breaks ties differently from libc++.
The DESIGN.md 4.1 proof is about the C++ code, and Phase 4 extends the C++ code, so the prototype follows the
C++ code line by line. The upstream Python planners are still used as an independent cost check
(results/phase3_k1_equivalence.csv, columns upy_*).

Demo use of run4d.py (for a class demo; the default JSON output is unchanged for scripts and tests):
```
/usr/bin/python3 "tools/Search Visualization/run4d.py" --map maps/Moscow_0_512.map --speeds 4 \
    --start "112 417 1 1" --goal "123 402 6 0" --planner all --h-scale 0.99 --time-limit 60 --pretty
.venv/bin/python "tools/Search Visualization/run4d.py" ... --pretty --plot images/demo/moscow_K4.png
```
--pretty and --plot can be combined. --plot without matplotlib stops with "error: --plot needs matplotlib" (exit 2).
With --plot the expanded cells are recorded (Problem(record=...)); this does not change the search or the counters.

## 9. Phase 4 additions: the C++ 4D mode (Student, 2026-11-06)

The upstream 2D code is unchanged except for two small places; all 4D code is in one new module.

| File | What changed or what it does |
|---|---|
| include/KC_speed4d.hpp, src/KC_speed4d.cpp (new) | 4D mode, a port of the Phase 3 prototype: readers with the DESIGN.md 2.6 contract (map without the 1200 limit, control set for any K, mesh info with configuration count and IDs read from the file, prim IDs < 12000), the search core (node pool, std::priority_queue ordered only by f like upstream NodeCompare, closed bitset sized H x W x layers), the A* loop of KC_astar.hpp with a CPU time limit checked every 1024 steps, LBA*, LBA*-strong, LazyLBA*, MeshA*, the counters of DESIGN.md 6.2 and 6.3, result files and --stats-out. Float32 order as DESIGN.md 13 item 1; FP contraction is switched off in this file only. |
| src/KC_testing.cpp | main(): new flags (--speeds, --planner, --time-limit, --h-scale, --stats-out, --profile-heuristic), dispatch to s4d::run_single_4d when --speeds is given, 4D-only flags refused in 2D mode (exit 2), and in 2D mode the reader-contract check s4d::check_2d_files before the upstream loaders. The 2D search path itself is not touched. Help text extended. |
| Makefile | obj/KC_speed4d.o and include/KC_speed4d.hpp added to the lists. Same build command. |
| scripts/phase4_lib.py | Batch helpers (per-run limit, budget, incremental CSV, resume), C++ and Python run wrappers, the DESIGN.md 7.2 paper-instance strata and draw (for Phase 5 too). |
| scripts/phase4_2d_regression.py | T1: 2D results against Phase 0 and A/B timing against the upstream binary built from git commit 12574ff. |
| scripts/phase4_k1_equivalence.py | T2: --speeds 1 against the Phase 0 2D files. |
| scripts/phase4_t7b.py | T7b: C++ against the Python prototype, and C++ on long paper instances. |
| scripts/phase4_reader_reject.py | T19 and T11 cases for the C++ loader and CLI. |

4D command line (see `./mesh_astar --help`):
```
./mesh_astar --mode single --speeds 4 --map maps/AR0304SR.map --start "340 151 3 1" --goal "350 152 15 0" \
    --planner mesh --weight 1 --h-scale 0.99 --time-limit 60 --stats-out res/x.jsonl --out-prefix res/x_
```
--prim and --mesh default to data/speed_K<K>_control_set.txt and data/speed_K<K>_mesh_info.txt. Goal speed 0 = any.
Exit code 0 after any search (solved, no path, timeout), 2 for a bad file or argument.
