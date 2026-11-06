# CLAUDE.md: COMP 8700 Final Project, MeshA* with Speed (x, y, theta, v)

## Context
Graduate final project for COMP 8700 Introduction to AI (University of Windsor, MAC, Fall 2026).
We extend MeshA* (Agranovskiy and Yakovlev, AAAI-26, https://github.com/PathPlanning/MeshAStar, MIT license)
from states (i, j, theta) to (i, j, theta, v), where v is a discrete speed level, and measure whether
MeshA*'s speedup over lattice-based A* (LBA*) grows with the number of primitives per state.
Textbook link: Russell and Norvig, AIMA 4th ed. (informed search, A*, admissible and consistent heuristics,
optimality, completeness, weighted A*, branching factor, planning).
The student may get an oral exam: every choice must be explainable. No black boxes.

## Roles (orchestrated by the main Claude session)
- Student: owns all code, experiments, figures, docs (except tests/ and docs/reviews/).
- Tester: owns tests/ and docs/BUGS.md. Never edits Student source code. Veto power on gates.
- Professor: writes docs/reviews/review_N.md only. Never edits code or other docs.

## Hard rules
1. NEVER break 2D mode. The original CLI (`--mode single ...` without `--speeds`) must give the same results as upstream.
2. NO EM DASH character (U+2014) in any file we write. Use a comma, colon, or parentheses. Check: `grep -rn $'\xe2\x80\x94' docs/ README.md CLAUDE.md` must print nothing.
3. Plain, simple English in all documents.
4. Never invent numbers. Every number in a doc must trace to a file in results/.
5. Fixed seeds. Record them in results/ alongside the data.
6. Do NOT git commit, push, or tag. The user makes all commits and tags (phase-0 ... phase-9) themselves. Leave changes uncommitted.
7. Keep upstream credit and the MIT license (LICENSE.txt).
8. Python runtimes are never results. Timing numbers for RQ2 and RQ3 come only from the C++ build.
9. Every long run needs a per-run time limit, a total time budget, incremental output and resume. No unbounded runs.

## Environment
macOS (Apple Silicon), g++ is Apple clang, Python 3.9.6 (/usr/bin/python3). No cmake, no pandoc yet.
Note: Makefile uses `-flto -fuse-linker-plugin` (GCC flags); check they work with Apple clang.

## Build and run
- Build (Apple clang needs this override; Makefile unchanged): `make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"`
- Help: `./mesh_astar --help`
- Single run (2D): `./mesh_astar --mode single --map maps/Labyrinth.map --prim data/base_control_set.txt --mesh data/base_mesh_info.txt --start "124 180 4" --goal "631 742 0" --out-prefix "./" --weight 8.0`
- Benchmark: configure lists at top of src/KC_testing.cpp, then `./mesh_astar --mode benchmark`
- Tests (no pytest installed; plain unittest): `/usr/bin/python3 -m unittest discover -s tests -v`

## Shared files (read before every task)
docs/STATUS.md, docs/DESIGN.md, docs/ITERATIONS.md, docs/BUGS.md, docs/FEEDBACK_LOG.md, docs/reviews/
