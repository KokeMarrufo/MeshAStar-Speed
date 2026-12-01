# How to run: MeshA\* with speed (COMP 8700 final project)

This guide rebuilds the program, runs single searches in 2D and 4D, runs the test suite, regenerates the control sets,
and reruns the Phase 5 experiments and the Phase 6 benchmark with their analysis scripts. Every command is run from the
project root (the folder that holds `Makefile`). The report is `docs/REPORT.md` (`docs/REPORT.pdf`).

## 1. Prerequisites

| what | version used | notes |
|---|---|---|
| macOS on Apple Silicon | macOS 26.6.2, Apple M3 Pro, 36 GiB RAM | any recent macOS or Linux should work |
| C++ compiler | Apple clang 17.0.0 (`g++` is Apple clang on macOS) | C++17 |
| make | GNU Make 3.81 | |
| Python | 3.9.6 at `/usr/bin/python3` | the tests, runners and generators use only the standard library |
| Python venv (only for plots and analysis) | numpy 2.0.2, scipy 1.13.1, matplotlib 3.9.4, typing_extensions 4.16.0 | pins in `requirements.txt` |

Create the venv once (only needed for `scripts/phase2_plots.py`, `scripts/phase5_analyze.py`, `scripts/phase6_analyze.py`):

```bash
/usr/bin/python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

The full environment record is in `results/env.txt`.

## 2. Build

Apple clang does not accept two GCC flags in the upstream Makefile (`-fuse-linker-plugin`, and `-Werror` turns an
unused-function warning into an error). Override `OPT1` on the command line; the Makefile itself is unchanged:

```bash
make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"
./mesh_astar --help
```

With GCC on Linux the plain upstream command `make mesh_astar` should also work.

## 3. Single searches

### 3.1 2D mode (unchanged upstream planner)

Without `--speeds` the program is the upstream 2D planner and gives the same results as upstream:

```bash
./mesh_astar --mode single --map maps/Labyrinth.map --prim data/base_control_set.txt \
  --mesh data/base_mesh_info.txt --start "124 180 4" --goal "631 742 0" --out-prefix "./" --weight 8.0
```

The 4D-only flags (`--speeds`, `--planner`, `--h-scale`, `--opt`, ...) are refused in 2D mode.

### 3.2 4D mode with speed (`--speeds K`)

States are `i j theta v`: start speed `v` in 1..K, goal speed in 0..K (0 = any speed). The default files are
`data/speed_K<K>_control_set.txt` and `data/speed_K<K>_mesh_info.txt`.

```bash
# all four planners (LazyLBA*, LBA*, LBA*-strong, MeshA*) on one AR0304SR task, K = 4, w = 1
./mesh_astar --mode single --speeds 4 --map maps/AR0304SR.map \
  --start "402 292 0 1" --goal "93 333 15 0" --planner all --out-prefix - --stats-out stats.jsonl

# only MeshA*, the paper heuristic (h-scale 1.0), weight 2, 180 s CPU limit
./mesh_astar --mode single --speeds 4 --map maps/AR0304SR.map \
  --start "402 292 0 1" --goal "93 333 15 0" --planner mesh --weight 2 --time-limit 180 --out-prefix -

# provably optimal setting used for RQ1 (h-scale 0.99), LBA*-strong only
./mesh_astar --mode single --speeds 2 --map maps/AR0304SR.map \
  --start "402 292 0 1" --goal "93 333 15 0" --planner lba_strong --h-scale 0.99 --out-prefix -
```

Main 4D options (full list: `./mesh_astar --help`):

| option | meaning |
|---|---|
| `--speeds K` | K in 1..4; the control set header must say `speed levels: K` |
| `--planner P` | `lba`, `lba_strong`, `lazylba`, `mesh` or `all` (default `all`) |
| `--weight w` | w >= 1 (default 1) |
| `--h-scale x` | h = x * d / s_K, x in [0, 1]; 1.0 = the paper heuristic (default), 0.99 = provably consistent, 0 = Dijkstra |
| `--time-limit s` | CPU seconds per planner (status `timeout`) |
| `--mem-limit-mb M` | soft safety stop on the search memory estimate (status `memout`); it does not bound real RSS (BUGS.md B-014) |
| `--stats-out FILE` | one JSON line per planner with every counter, time and memory field |
| `--opt LIST` | Phase 6 optimizations, see 3.3 |
| `--out-prefix -` | write no result files |

To search with a sweep set, pass its files, for example
`--prim data/sweeps/speed_K4_changeL8_control_set.txt --mesh data/sweeps/speed_K4_changeL8_mesh_info.txt`.

### 3.3 Phase 6 optimizations (`--opt`)

`--opt` is opt-in; without it the search is exactly the Phase 5 search.

```bash
# recommended for K >= 2: Finals grouping + corridor skipping + paged CLOSED set
./mesh_astar --mode single --speeds 4 --map maps/AR0304SR.map \
  --start "402 292 0 1" --goal "93 333 15 0" --planner mesh --opt finals,corridor,paged \
  --out-prefix - --stats-out stats_opt.jsonl

# recommended for K = 1 (no speed copies to group)
./mesh_astar --mode single --speeds 1 --map maps/AR0304SR.map \
  --start "402 292 0 1" --goal "93 333 15 0" --planner mesh --opt corridor,paged --out-prefix -
```

With `--opt` the stats line also has `opt`, `corridor_skips` and `closed_set_bytes`.

### 3.4 Python prototype and pictures

The Python prototype (slow, for checking and teaching) is in `tools/Search Visualization/`:

```bash
/usr/bin/python3 "tools/Search Visualization/run4d.py" --map maps/Moscow_0_512.map --speeds 1 \
  --start "112 417 1 1" --goal "123 402 6 0" --planner lba --h-scale 1.0 --no-path
```

(This is the h-scale 1.0 counterexample of the report, `results/phase3_hscale_case.txt`.)
`scripts/phase3_visualize.py` draws `images/phase3/search_K1_K4.png`.

## 4. Tests

The suite uses plain `unittest` (no pytest). It builds nothing; build first (Section 2).

```bash
/usr/bin/python3 -m unittest discover -s tests -v
```

Expected: `Ran 161 tests` and `OK` (about 4 minutes on the M3 Pro; 153 tests before Phase 6 plus 8 in
`tests/test_phase6_opt.py`). Logs of the last runs: `results/phase6_tests_before.log`, `results/phase6_tests_after.log`.

## 5. Regenerate the control sets, mesh files and Phase 2 figures

```bash
/usr/bin/python3 "tools/Speed primitives/build_all.py"        # all data/speed_K*_* and data/sweeps/* files
cmp data/speed_K1_control_set.txt data/base_control_set.txt && \
cmp data/speed_K1_mesh_info.txt data/base_mesh_info.txt && echo K1_IDENTICAL
/usr/bin/python3 scripts/phase2_counts.py                        # results/phase2_counts.csv
/usr/bin/python3 scripts/phase2_validate.py > results/phase2_validate.txt
.venv/bin/python scripts/phase2_plots.py                         # images/phase2/*.png
```

`tools/Speed primitives/number_configurations.py <control set> <out file>` numbers one control set (it reproduces the
upstream `data/base_mesh_info.txt` and `data/add_mesh_info.txt` byte for byte).

## 6. Phase 5 experiments (about 14.8 h of machine time)

Read `docs/PHASE5_RUNBOOK.md` first. In short: plug the Mac in, keep the lid open, and never run the day and night passes
at the same time.

```bash
# day pass: deterministic counters only, can run while the laptop is in use
caffeinate -s -i /usr/bin/python3 scripts/phase5_run.py --pass day --workers 2 --nice 10

# night pass: the timing pass, idle machine, 1 worker; stops by itself after 6.5 h, run again to resume
caffeinate -s -i /usr/bin/python3 scripts/phase5_run.py --pass night --max-hours 6.5

# progress, pause, resume
/usr/bin/python3 scripts/phase5_run.py --pass status
touch results/phase5_STOP       # gentle pause; rm results/phase5_STOP and rerun the same command to resume

# a dry run counts the tasks without running anything; --out-dir keeps a smoke run out of results/
/usr/bin/python3 scripts/phase5_run.py --pass night --dry-run
```

Outputs: `results/phase5_counter.csv` (day), `results/phase5_timing.csv` (night N1), `results/phase5_profiled.csv`
(night N2), `results/phase5_run.log`. Finished runs are never repeated, so a stopped pass resumes where it ended.

Analysis (reads only the three Phase 5 CSVs; a few minutes):

```bash
.venv/bin/python scripts/phase5_analyze.py
```

It writes `results/phase5_summary.md`, `results/phase5_summary.json` and the six figures in `images/phase5/`.

## 7. Phase 6 benchmark and analysis

The interleaved decision run needs the Phase 5 binary as the baseline (`phase6_bins/mesh_astar_baseline`) and the
Phase 6 build as `phase6_bins/mesh_astar_phase6`:

```bash
make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"
cp mesh_astar phase6_bins/mesh_astar_phase6
/usr/bin/python3 scripts/phase6_bench.py --out interleaved --reps 4 --budget-min 45 \
  --config "baseline|phase6_bins/mesh_astar_baseline||mesh,lba_strong" \
  --config "none|phase6_bins/mesh_astar_phase6||mesh" \
  --config "iter1|phase6_bins/mesh_astar_phase6|finals|mesh" \
  --config "iter2|phase6_bins/mesh_astar_phase6|finals,corridor|mesh" \
  --config "iter3|phase6_bins/mesh_astar_phase6|finals,corridor,paged|mesh"
.venv/bin/python scripts/phase6_analyze.py
```

Outputs: `results/phase6_interleaved.csv`, `results/phase6_summary.md` and `.json`, `images/phase6/*.png`
(about 22 minutes for the bench). The write-up is `docs/ITERATIONS.md`.

## 8. Rebuild the report PDF

`docs/REPORT.pdf` is rendered from `docs/REPORT.md` with pandoc and headless Google Chrome (the figure paths are relative
to `docs/`):

```bash
cd docs
pandoc REPORT.md -f commonmark_x+implicit_figures -s -o /tmp/report.html --css report.css --embed-resources --resource-path=. \
  --metadata pagetitle="MeshA* with Speed"
"/Applications/Google Chrome.app/Contents/MacOS/Google Chrome" --headless --disable-gpu \
  --no-pdf-header-footer --print-to-pdf=REPORT.pdf /tmp/report.html
```

## 9. Rules kept in this project

- 2D mode is never changed (Section 3.1).
- Timing numbers come only from the C++ build, never from Python; Phase 5 times come only from the night pass.
- Fixed seeds: 8700 (instances), 8701 (bootstrap and permutation), 8702 (correctness set).
- The em dash check from `CLAUDE.md` must print nothing: `grep -rn $'\xe2\x80\x94' docs/ README.md CLAUDE.md`.
