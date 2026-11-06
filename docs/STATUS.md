# STATUS

Current phase: Phase 4 (C++ port)
Current owner: Student (Phase 4; review_4 changes 1 to 3 done before coding, 4 and 5 planned for the Phase 4 gate, see FEEDBACK_LOG.md)
Open high-severity bugs: none
Latest Professor score: 74/100 projected (review_4.md, Phase 3 ACCEPTED)

## Phase checklist
- [x] Phase 0: Setup (gate passed 2026-11-06, review round 1) (clone, build, original example, small benchmark slice, results/baseline_2d.csv, results/env.txt)
- [x] Phase 1: Recon and design (docs/RECON.md, docs/DESIGN.md) (gate passed 2026-11-06)
- [x] Phase 2: Primitives (speed-aware control sets and mesh info, K = 1 to 4) (gate passed 2026-11-06)
- [x] Phase 3: Python prototype (4D LBA* and MeshA*) (gate passed 2026-11-06: Tester SIGN-OFF, Professor ACCEPTED, review round 1)
- [ ] Phase 4: C++ port
- [ ] Phase 5: Experiments
- [ ] Phase 6: Improvement iterations (3 to 6)
- [ ] Phase 7: Report (docs/REPORT.md, docs/REPORT.pdf)
- [ ] Phase 8: How-to-run guide (docs/HOW_TO_RUN.md)
- [ ] Phase 9: Final defense

## Gate log
(Each gate: Tester sign-off, Professor acceptance, review round count.)
- Phase 0, Tester: SIGN-OFF (2026-11-06). Clean build OK, src/ include/ Makefile unchanged, README example and baseline reproduce exactly (costs, solved, expansions, checked cells all deterministic), tests/test_phase0_baseline.py 13/13 pass. Open low bugs: B-001, B-002, B-003, B-004 (none block the gate).
- Phase 0, Professor: ACCEPTED (review_1.md)
- Phase 1, Tester: SIGN-OFF (2026-11-06). 25 RECON file:line claims checked (all correct, at most 1 line off), data formats and tie-breaking rule confirmed, all Phase 1 scripts rerun with identical output, README w = 1 rerun (1267.14 for all three, counters identical), paper citations (Def. 7, Thm 4, Table 2, App. C and D) match. Suite 41/41 pass (13 Phase 0 + 28 Phase 1). B-001 to B-004 closed (B-004 with a correction to my own text). New: B-005 Medium, B-006 Medium (test plan gaps and proof gaps, fix in DESIGN.md before the Phase 3 gate), B-007 Low, B-008 Low (upstream README em dashes, final gate).
- Phase 1, Professor: ACCEPTED (review_2.md, review round 1, projected 57/100). Gate passed 2026-11-06. Required changes 1 to 5 answered in DESIGN.md (FEEDBACK_LOG.md).
- Phase 2, Tester: SIGN-OFF (2026-11-06). Fresh build_all.py in a scratch copy (also with PYTHONHASHSEED=999): all 22 data files byte-identical to the repo and to the sha256 column of results/phase2_counts.csv; counts CSV, counts_vs_phase1 and validator output identical; all 9 plots identical; requirements.txt installs in a fresh venv. K = 1 files equal the base files; upstream run.py rebuilds base and add mesh files; upstream files unchanged (git diff). Independent checker (tests/phase2_reader.py, own parser, Menger curvature, own mesh numbering) finds 0 problems in all 11 sets: speed step, turning rule (closest geometry 2.4% from the threshold in the main sets, 0.06% in speed_K4_step0.5), exact cost, IDs, headings, traces, no missing copy, every transition row and Finals row recomputed. Suite 61/61 pass (41 + 20 Phase 2). B-005, B-006, B-007 closed. New: B-009 Low (K = 1 reader rule wording, stale DESIGN lines), B-010 Low (plot title and legend clipped or overlapping). Open: B-008 Low.
- Phase 2, Professor: ACCEPTED (review_3.md, review round 1, projected 67/100). Gate passed 2026-11-06. 4.1 proof accepted with fixes; required changes answered in DESIGN.md (FEEDBACK_LOG.md).
- Phase 2, Tester: final recheck OK (2026-11-06). B-009 and B-010 closed (reader rule per file, number_configurations.py rejects both bad files, validator C0; all 10 PNGs correct and byte-identical on regeneration). Fresh rebuild: all 22 files match phase2_counts.csv sha256; new speed_K4_changeL6.5 (2768 primitives, b = 43.25, 3384 configs) passes my independent checker with 0 problems; closest_turning_margin_pct agrees with my estimate (2.39 vs 2.39, 0.40 vs 0.39, 0.045 vs 0.056, 3.44 vs 3.44; x1.5 is the documented exact tie, kept by both estimators). Suite 61/61 OK, em dash grep clean. T19 reader reject tests listed in BUGS.md as open for the Phase 3 gate.
- Phase 3, Tester: SIGN-OFF (2026-11-06). Own tests (tests/tester4d_lib.py: own map reader, path checker, 4D Dijkstra, generator seed 8704). T7 (tests/run_t7.py, 6 workers, 1594 s wall): 232 instances per K (112 crops, 120 short paper), 0 timeouts, MeshA* = LBA* = LBA*-strong cost at w = 1, h-scale 0.99 on all, same solved flags; own Dijkstra agrees on 28 crops per K; 4395 paths valid with my checker; w = 1.1, 2, 5 and h-scale 1.0 bound holds (h-scale 1.0, w = 1: 0 of 270 non-optimal); paper cost never grows with K. K = 1 equals results/baseline_2d.csv (cost, expansions, checked cells, primitive sequence) on 30 (instance, w) rows and my own ./mesh_astar runs; libc++ heap copy pops in the same order as real libc++ on 120000 ops with ties. Unsolvable (walled goal, start pocket, blocked goal, wall split, K = 2 and 3 included): no path from all planners, each closing exactly the reachable states counted by my search. path_check4d.py rejects 15 kinds of broken paths. T19 5/5 rejected, exit 2. Suite 104 tests OK (1 skip: T7b waits for Phase 4 C++), 138 s; em dash grep clean. No new bugs. Open: B-008 Low.
- Phase 3, Professor: ACCEPTED (review_4.md, review round 1, projected 74/100). Gate passed 2026-11-06. Required changes 1 to 3 done before Phase 4 coding (FEEDBACK_LOG.md).

## Phase evidence
(Student pastes real command output here, per phase.)

### Phase 0: Setup (Student, 2026-11-06)

#### Build
Plain `make mesh_astar` fails on this Mac (g++ is Apple clang 17):
```
g++   -Wall -Werror -Wextra -O3 -flto -fuse-linker-plugin   -I include -c  src/KC_heap.cpp -o obj/KC_heap.o
clang++: error: optimization flag '-fuse-linker-plugin' is not supported [-Werror,-Wignored-optimization-argument]
```
After dropping that flag (`make mesh_astar OPT1="-O3 -flto"`) a second error appears:
```
src/KC_algorithms.cpp:77:20: error: unused function 'validate_primitive_transition' [-Werror,-Wunused-function]
```
(clang warns about an unused `static inline` function in a .cpp file, GCC does not.)

Fix used: override OPT1 on the make command line. No change to the Makefile, src/ or include/.
`-Werror -Wall -Wextra` stay on; only this one warning is turned off.
```
make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"
...
g++   -Wall -Werror -Wextra -O3 -flto -Wno-unused-function  -I include -c  src/KC_algorithms.cpp -o obj/KC_algorithms.o
g++   -Wall -Werror -Wextra -O3 -flto -Wno-unused-function  -I include -o mesh_astar obj/KC_heap.o obj/KC_searching.o obj/KC_structs.o obj/KC_testing.o obj/KC_search_params.o obj/KC_algorithms.o
EXIT 0
```
Everyone should build with this exact command on macOS. Environment details: results/env.txt.

#### Help and README single example
`./mesh_astar --help` prints the two modes (benchmark with hardcoded config, and single).
Single example, output files written to res/phase0/ (not the repo root):
```
./mesh_astar --mode single --map maps/Labyrinth.map --prim data/base_control_set.txt --mesh data/base_mesh_info.txt --start "124 180 4" --goal "631 742 0" --out-prefix "res/phase0/" --weight 8.0
Loading data...
Motion Primitives loaded successfully from data/base_control_set.txt
Mesh Configurations loaded successfully from data/base_mesh_info.txt
Task: 124,180,4 -> 631,742,0
Heuristic Weight: 8
Running LazyLBA*... Done. Solved: 1, Time: 4.5403s
Running LBA*... Done. Solved: 1, Time: 3.94811s
Running MeshA*... Done. Solved: 1, Time: 1.64707s
```
From res/phase0/result_*.txt (w = 8): LBA* and LazyLBA* cost 1501.56 with 1177044 expansions;
MeshA* cost 1604.46 with 4714515 expansions. Collision checks: LBA* 250214345, LazyLBA* 25733101, MeshA* 8334982.

Cross check with upstream: res/nb_lab_result_*.txt is the same task at w = 5. I reran it
(`--weight 5.0 --out-prefix "res/phase0/w5_check/"`) and diffed against upstream, ignoring time lines:
- LBA*: all metrics identical (expansions 1257649, checks 266831027, cost 1480.78). Only the order of some equal-cost primitives in the path differs.
- LazyLBA*: expansions and cost identical; collision checks 28071014 (ours) vs 28043076 (upstream).
- MeshA*: cost identical (1497.46); expansions 5002890 vs 5001436, checks 8924514 vs 8925441.
Reading: same optimal costs, small differences in counts, most likely from tie breaking between equal f values (different compiler and standard library). Not investigated further in Phase 0.

#### How single and benchmark modes work (src/KC_testing.cpp)
- `--mode single` always runs all three planners in this order: LazyLBA*, LBA*, MeshA*. There is no flag to pick one planner. It writes `<out-prefix>result_LazyLBAstar.txt`, `result_LBAstar.txt`, `result_MeshAstar.txt`.
- `--mode benchmark` uses the hardcoded lists at the top of KC_testing.cpp (now: Moscow_0_512, base_control_set, w = 1.0). It forks one child per map x control set x weight. Each child reads `maps/<map>.map.scen` and makes 3 instances per scen line: same (i, j) start and goal, headings drawn from std::mt19937 seeded with 12345. It runs at most MAX_TESTS instances (include/common.hpp, now 10) and writes `res/<map>_<mesh>_<cs>_w<w>_R0_A0.txt`.
- There is no time limit and no memory measure in the code. Goal tolerance is R = 0, A = 0.

#### Upstream res/ files (paper results, not overwritten)
- `res/<map>_base_mesh_info_base_control_set_w<w>_R0_A0.txt` for AR0304SR, AR0307SR, ht_0_hightown, Labyrinth, Moscow_0_512 and w in {1, 1.1, 2, 5, 10}. Format: `TOTAL_TESTS: N`, then per test `=== Test k ===`, `Start: i j theta`, `Goal: i j theta`, then one block per planner (MeshA*, LBA*, LazyLBA*): `result (solved, steps, cost)`, `metrics (length, AOL)`, `number of checked cells`, `time in working`.
- N is 3 x (scen lines) for AR0304SR (1340 scen lines, N = 4020), AR0307SR, ht_0_hightown and Moscow_0_512. So the paper ran with MAX_TESTS much larger than the current 10. [Corrected in Phase 1, B-002:] Labyrinth is the exception: it has 4440 scen entries, 3 x 4440 = 13320, but every Labyrinth file says `TOTAL_TESTS: 12000`, so the paper capped Labyrinth at MAX_TESTS = 12000.
- Labyrinth w = 1 is incomplete: header says 12000, the file has 10144 `=== Test` headers, and the last one (Test 10143) has only the MeshA* block (30430 `Algorithm:` blocks = 3 x 10143 + 1). So only Tests 0 to 10142 (10143 tests) are complete. The w = 1.1, 2, 5, 10 Labyrinth files are complete (12000 tests, 36000 blocks), and their first 10143 start/goal pairs are identical to the w = 1 file.
- `res/nb_*_result_*.txt` are single mode dumps (format of SearchAlgorithm::dump_result_of_search), probably made for the notebooks in tools/.

#### 2D baseline slice
Script: scripts/baseline_2d.py. It does not edit KC_testing.cpp. It takes the start and goal (with headings) of
sampled tests straight from the upstream w = 1 res files, so our instances are exactly the paper instances, and it
calls `--mode single` once per instance and weight. Upstream numbers for the same test are copied into extra columns.
Memory: `/usr/bin/time -l` peak RSS per process (all three planners together), about 330 MB even for tiny tasks,
so it is not useful per planner. [Corrected in Phase 1, B-001: the cause is not MyHEAP (it starts with only
100000 vertices and nodes, src/KC_heap.cpp:57). The cause is the closed bitset that every search allocates in
SearchTree (src/KC_searching.cpp:174-177): 1200 x 1200 x 1800 / 8 = 324,000,000 bytes, sized by MAX_MAP_HEIGHT,
MAX_MAP_WIDTH and MAX_CONFIGS from include/common.hpp. The plan for a real per-planner memory metric is in
docs/DESIGN.md section 6.]
```
/usr/bin/python3 scripts/baseline_2d.py
(defaults: --maps AR0304SR ht_0_hightown --weights 1 2 --per-map 20 --seed 8700 --timeout 120)
...
ht_0_hightown test 4179 w=2 status=ok wall=4.54s
rows=240 total_wall=94.6s seed=8700
```
Outputs: results/baseline_2d.csv (240 rows = 40 instances x 2 weights x 3 planners, plus header),
results/baseline_2d_meta.txt (seed, command, sampled indices), results/baseline_2d_run.log, results/baseline_2d_raw/ (240 raw result files).

Summary (computed from results/baseline_2d.csv):
```
rows 240 status {'ok': 240}
w=1 LBA*      n=40 solved=30 mean_time=0.4423s median_time=0.1334s mean_exp=149030 mean_checked=30565038
w=1 LazyLBA*  n=40 solved=30 mean_time=0.6840s median_time=0.1547s mean_exp=149031 mean_checked=4302962
w=1 MeshA*    n=40 solved=30 mean_time=0.3544s median_time=0.1200s mean_exp=941736 mean_checked=1872262
w=2 LBA*      n=40 solved=30 mean_time=0.1985s median_time=0.0042s mean_exp=79435 mean_checked=16009486
w=2 LazyLBA*  n=40 solved=30 mean_time=0.3162s median_time=0.0099s mean_exp=79435 mean_checked=2750634
w=2 MeshA*    n=40 solved=30 mean_time=0.1237s median_time=0.0064s mean_exp=347757 mean_checked=652492
w=1 median LBA*/MeshA* time ratio 1.12
w=2 median LBA*/MeshA* time ratio 1.19
```
[Added in Phase 1, B-004:] every number in the block above is over all 40 instances per planner and weight,
so it includes the 10 unsolved instances. These unsolved rows are not all tiny: 7 of them stop after 1 to 1420
expansions, but 3 of them (AR0304SR 3438, ht_0_hightown 3207 and 4179) search the whole reachable region
(up to 990461 LBA* expansions and several seconds) before the planner reports "no path". Solved-only numbers
(script scripts/baseline_2d_solved_only.py, output results/baseline_2d_summary_solved_only.txt):
```
w=1 LBA*      solved n=30 mean_time=0.3621s median_time=0.1783s mean_exp=127419 mean_checked=26338685
w=1 LazyLBA*  solved n=30 mean_time=0.5190s median_time=0.2284s mean_exp=127419 mean_checked=3256976
w=1 MeshA*    solved n=30 mean_time=0.2860s median_time=0.1538s mean_exp=780320 mean_checked=1554558
w=1 solved by both n=30, median of per-instance LBA*/MeshA* time ratio 1.11
w=2 LBA*      solved n=30 mean_time=0.0602s median_time=0.0118s mean_exp=34624 mean_checked=6931282
w=2 LazyLBA*  solved n=30 mean_time=0.0981s median_time=0.0197s mean_exp=34624 mean_checked=1185030
w=2 MeshA*    solved n=30 mean_time=0.0414s median_time=0.0129s mean_exp=134043 mean_checked=261466
w=2 solved by both n=30, median of per-instance LBA*/MeshA* time ratio 1.18
```
From Phase 1 on, all runtime and speedup statistics use solved rows only (see docs/DESIGN.md section 7).

Against upstream: path cost equal on 40/40 rows for every planner and weight, and solved flag equal on all 240 rows.
Expansions equal: w = 1: LBA* 29/40, LazyLBA* 29/40, MeshA* 6/40; w = 2: LBA* 39/40, LazyLBA* 39/40, MeshA* 12/40.
The 10 unsolved instances per planner and weight (2 on AR0304SR, 8 on ht_0_hightown) are also unsolved upstream.
Note for later phases: "same results as upstream" (CLAUDE.md rule 1) should be checked against our own 2D build
(this CSV and these raw files), not against the paper res/ files, because counts already differ slightly there.

### Phase 1: Recon and design (Student, 2026-11-06)

#### What I read
- All of src/ and include/ (line references in docs/RECON.md), Makefile, data/ file formats.
- tools/: common/KC_structs.py, Numbering configurations/run.py, Generating control set/*.py and the notebooks (code cells), Search Visualization, Playground, Experiment Process (outline).
- The paper: media/2412.10320v2.pdf (arXiv v2, the extended version with Appendices A to D), converted with pdftotext. I did not need the ojs.aaai.org page. Used: Definitions 1 to 7, Lemma 1, Theorems 2 to 5, Algorithms 1 to 4, Appendix B (numbering, transition table, memory), Appendix C (Tables 2 and 3), Appendix D (abstract heading for extra state variables). Also the poster and slides PDFs in media/.
- AIMA 4th edition PDF (../Books/) table of contents and Chapter 3 text, to check section numbers (3.1.1, 3.1.2, 3.3.3, 3.3.4, 3.4.2, 3.5.2, 3.5.4, 3.6.1, 11.2.1, 11.3, 26.5.1, 26.5.2).

#### Outputs
docs/RECON.md (code map), docs/DESIGN.md (4D design, waiting for Professor approval), docs/FEEDBACK_LOG.md (one row per review_1 change and per bug).
New read-only scripts and their outputs: scripts/phase1_primitive_stats.py -> results/phase1_primitive_stats_step{1.0,0.5,0.25}.txt;
scripts/phase1_memory_estimate.py -> results/phase1_memory_estimate.txt; scripts/phase1_upstream_runtime_summary.py -> results/phase1_upstream_runtime_summary.txt;
scripts/baseline_2d_solved_only.py -> results/baseline_2d_summary_solved_only.txt; README task at w = 1 -> results/phase1_readme_task/w1/ (w = 8 files copied from res/phase0/ to results/phase1_readme_task/w8/).
No change to src/, include/, Makefile, data/ or tools/.

#### Commands run (real output, shortened)
Python tools need numpy (they cannot run here):
```
$ /usr/bin/python3 -c "import numpy"
ModuleNotFoundError: No module named 'numpy'
$ /opt/homebrew/bin/python3.13 -c "import numpy, scipy"
ModuleNotFoundError: No module named 'numpy'
```
Primitive statistics for the chosen speed model (step 0.25):
```
$ /usr/bin/python3 scripts/phase1_primitive_stats.py 0.25 > results/phase1_primitive_stats_step0.25.txt
primitives with stored length < chord (straight line between cell centers): 28
min length/chord ratio: 0.99333
estimated max curvature over all primitives (1/cells): 0.5295
  K=1: mean per state 24.00, ... primitives in control set 384
  K=2: mean per state 44.25, ... primitives in control set 1416
  K=3: mean per state 50.00, ... primitives in control set 2400
  K=4: mean per state 51.75, ... primitives in control set 3312
configurations per bundle (theta: count): 0:52 1:45 2:78 3:45 4:52 ...
sum over bundles: 880  configurations in more than one bundle: 0
```
(step 1.0 gives 24.00, 36.75, 35.00, 30.00 and step 0.5 gives 24.00, 42.75, 45.00, 43.88: see DESIGN.md 2.2 for why I chose 0.25.)
Uniqueness of primitive keys and ID range in the base set:
```
$ awk '/start heading/{h=$4} /goal state/{g=$7" "$8" "$9} /prim end/{print h" "g}' data/base_control_set.txt | sort | uniq -d | wc -l
       0
$ awk '/prim ID/{print $4}' data/base_control_set.txt | sort -n | sed -n '1p;$p'
384
767
```
README task at w = 1 (optimal cost, for DESIGN.md section 11):
```
$ ./mesh_astar --mode single --map maps/Labyrinth.map --prim data/base_control_set.txt --mesh data/base_mesh_info.txt --start "124 180 4" --goal "631 742 0" --out-prefix "res/phase1/readme_w1/" --weight 1.0
Running LazyLBA*... Done. Solved: 1, Time: 12.9073s
Running LBA*... Done. Solved: 1, Time: 10.4869s
Running MeshA*... Done. Solved: 1, Time: 7.02668s
Path Cost: 1267.14 (all three planners); expansions LBA* 2434424, MeshA* 16727404
```
(files then moved to results/phase1_readme_task/w1/)
Labyrinth file check (B-002) and instance identity across weights:
```
$ grep -c "Algorithm:" res/Labyrinth_base_mesh_info_base_control_set_w1_R0_A0.txt
30430
w=1.1, 2, 5, 10: TOTAL_TESTS: 12000 tests=12000 algos=36000
Labyrinth w1/w2 instances identical (first 10143)
```
Upstream test counts (paper map choice): AR0304SR 4020, ht_0_hightown 4200, Moscow_0_512 5490, Labyrinth 12000 (sum 25710), AR0307SR 10140.
Phase 0 tests still pass after the doc fixes:
```
$ /usr/bin/python3 -m unittest discover -s tests
Ran 13 tests in 10.311s
OK
```
Em dash check (`grep -rn $'\xe2\x80\x94' docs/ CLAUDE.md scripts/ results/`): no output.

#### Open questions for the Professor (decisions in DESIGN.md that need approval)
1. Speed values 1.00 / 1.25 / 1.50 / 1.75 with the yaw-rate turning rule (DESIGN.md 2.1, 2.2).
2. Reusing the paper's 384 geometries for every speed (no new curve fitting) (2.4).
3. Start speed 1 and goal "any speed" for the main experiments; 200 instances per map with the pilot rule; w in {1, 2, 5} (7.2, 7.3).
4. The small changes on the 2D code path (right-sized bitset, new optional flags), guarded by test T1 (9).
5. numpy and scipy are missing: plan is standard-library-only scripts; the user may prefer to install them (R1).

### Phase 2: Primitives (Student, 2026-11-06)

Files: tools/Speed primitives/ (speed_model.py, make_speed_control_set.py, number_configurations.py, build_all.py),
scripts/phase2_counts.py, scripts/phase2_validate.py, scripts/phase2_plots.py, data/speed_K{1..4}_control_set.txt,
data/speed_K{1..4}_mesh_info.txt, data/sweeps/ (git-ignored, regenerated by build_all.py), images/phase2/,
results/phase2_*.txt, results/phase2_counts.csv, requirements.txt. Format and decisions: DESIGN.md 2.6, 3.2, 3.3, 7.7, 12.
Nothing in src/, include/, Makefile, data/base_*, data/add_* or the upstream tools/ folders was changed.

#### Python environment
```
$ /usr/bin/python3 -m venv .venv && .venv/bin/pip install numpy scipy matplotlib
Successfully installed ... matplotlib-3.9.4 numpy-2.0.2 ... scipy-1.13.1 ...
$ .venv/bin/pip install typing_extensions     (tools/common/KC_structs.py needs it on Python 3.9)
```
Pins: requirements.txt; versions also appended to results/env.txt. .venv/ is in .gitignore.

#### Build all control sets and mesh files
```
$ /usr/bin/python3 "tools/Speed primitives/build_all.py"      (log: results/phase2_build.log)
speed_K1             K=1 step=0.25 omega=0.5295 minlen=0.0 primitives= 384 configurations= 880 max_dfs_depth= 121
speed_K2             K=2 step=0.25 omega=0.5295 minlen=0.0 primitives=1416 configurations=1728 max_dfs_depth= 157
speed_K3             K=3 step=0.25 omega=0.5295 minlen=0.0 primitives=2400 configurations=2568 max_dfs_depth= 199
speed_K4             K=4 step=0.25 omega=0.5295 minlen=0.0 primitives=3312 configurations=3384 max_dfs_depth= 293
... (7 sweep sets, see the log)
```

#### K = 1 identity (the main check)
```
$ cmp data/speed_K1_control_set.txt data/base_control_set.txt && cmp data/speed_K1_mesh_info.txt data/base_mesh_info.txt && echo K1_IDENTICAL
K1_IDENTICAL
$ /usr/bin/python3 "tools/Speed primitives/number_configurations.py" data/add_control_set.txt /tmp/a.txt && cmp /tmp/a.txt data/add_mesh_info.txt
(no output from cmp: identical; same with .venv/bin/python)
```
The unchanged upstream run.py (with .venv) also reproduces both upstream mesh files: results/phase2_upstream_runpy_check.txt.

#### Counts (results/phase2_counts.csv, results/phase2_counts_vs_phase1.txt)
```
$ /usr/bin/python3 scripts/phase2_counts.py
K  primitives(P1 -> P2)  prims/state(P1 -> P2)  configs(bound 880K -> real, real/bound)
1    384 ->   384          24.00 -> 24.0000           880 ->  880  (1.0000)
2   1416 ->  1416          44.25 -> 44.2500          1760 -> 1728  (0.9818)
3   2400 ->  2400          50.00 -> 50.0000          2640 -> 2568  (0.9727)
4   3312 ->  3312          51.75 -> 51.7500          3520 -> 3384  (0.9614)
```
Transition rows 1248 / 3112 / 4920 / 6632, Finals rows 2864 / 10968 / 18928 / 26360, initial configurations
16 / 32 / 48 / 64, control set bytes 1095231 / 4250225 / 7309840 / 10162743,
mesh info bytes 121583 / 332890 / 543082 / 744943. Surprise: Finals rows grow 9.2x while configurations grow 3.85x (DESIGN.md 3.3).

#### Validator (results/phase2_validate.txt)
```
$ /usr/bin/python3 scripts/phase2_validate.py > results/phase2_validate.txt; echo EXIT $?
EXIT 0
$ grep -c "RESULT: PASS" results/phase2_validate.txt; tail -3 results/phase2_validate.txt
11
M4 speed_K1: numbering output identical with PYTHONHASHSEED=0 and 12345: True
M4 speed_K4: numbering output identical with PYTHONHASHSEED=0 and 12345: True
OVERALL: PASS
```
Negative test (by hand, not saved): a K = 2 copy with one cost text changed and one start speed changed gives
"RESULT: FAIL (4 problems)" (C2, C4, C7, C5 completeness).

#### Plots
```
$ .venv/bin/python scripts/phase2_plots.py
images/phase2/primitives_heading0_K1.png ... primitives_heading1_K4.png, images/phase2/counts_vs_K.png
```

#### Tests and em dash check
```
$ /usr/bin/python3 -m unittest discover -s tests
Ran 41 tests in 12.628s
OK
$ .venv/bin/python -m unittest discover -s tests
Ran 41 tests in 11.818s
OK
$ grep -rn $'\xe2\x80\x94' docs/ results/ scripts/ tools/ data/ CLAUDE.md requirements.txt .gitignore
(no output)
```

#### For the Tester: please check hard
1. K = 1 identity with your own cmp, and that it holds after a fresh `build_all.py` run (deterministic, PYTHONHASHSEED-independent).
2. The K = 1 format decision (DESIGN.md 2.6): K = 1 files have no `cost is:` / speed lines; T4 for K = 1 changes.
3. Turning rule tolerance: the rule is `kappa <= omega / max(s_v, s_v') + 1e-12`, the Phase 1 expression. A geometry near a threshold would flip with a different tolerance (R7).
4. Finals growth (26360 rows, lists up to 63 entries at K = 4) and the MAX_CONFIGS need (3512 for the largest sweep set) before Phase 4.
5. The validator itself (scripts/phase2_validate.py): an independent T4/T5 in tests/ would catch a shared mistake between generator and validator, since both use tools/Speed primitives/speed_model.py for the rules.

#### Phase 2 bug-fix round (B-009, B-010), Student, 2026-11-06
```
$ /usr/bin/python3 "tools/Speed primitives/build_all.py" > results/phase2_build.log   (same files: phase2_counts.csv byte-identical)
$ /usr/bin/python3 scripts/phase2_validate.py > results/phase2_validate.txt; echo EXIT $?
EXIT 0        (new check C0, reader rule of DESIGN.md 2.6; OVERALL: PASS)
$ .venv/bin/python scripts/phase2_plots.py     (9 PNGs regenerated, each viewed)
```
Details in FEEDBACK_LOG.md (B-009, B-010).

#### Phase 2 closing step (review_3 answers), Student, 2026-11-06
Data change: Sweep B middle level L >= 5 replaced by L >= 6.5 (rule fixed first, results/phase2_sweepB_levels.txt).
Removed: data/sweeps/speed_K4_changeL5_control_set.txt, data/sweeps/speed_K4_changeL5_mesh_info.txt.
Added: data/sweeps/speed_K4_changeL6.5_control_set.txt, data/sweeps/speed_K4_changeL6.5_mesh_info.txt.
All other data files unchanged (same sha256 in results/phase2_counts.csv). New csv column closest_turning_margin_pct.
```
$ /usr/bin/python3 scripts/phase2_sweepB_levels.py > results/phase2_sweepB_levels.txt
chosen middle level: T = 6.5 (b = 43.2500)
$ /usr/bin/python3 "tools/Speed primitives/build_all.py" > results/phase2_build.log
speed_K4_changeL6.5  K=4 step=0.25 omega=0.5295 minlen=6.5 primitives=2768 configurations=3384 ...
$ /usr/bin/python3 scripts/phase2_counts.py; /usr/bin/python3 scripts/phase2_validate.py > results/phase2_validate.txt
OVERALL: PASS
$ .venv/bin/python scripts/phase2_plots.py      (counts_vs_K.png now has a Finals panel; new sweeps_b_g.png)
```
Note for the Tester: tests/test_phase2_primitives.py SWEEPS still lists speed_K4_changeL5 (now skipped because the
files are gone) and does not list speed_K4_changeL6.5 (4, 0.25, 1.0, 6.5).

### Phase 3: Python prototype (Student, 2026-11-06)

Files (all new; upstream Py_LBA.py, Py_Mesh.py, visualize.py, tools/common/, src/, include/ unchanged, `git status` shows only new files):
tools/Search Visualization/speed4d_io.py (readers, DESIGN.md 2.6 contract), search4d_core.py (float32, libc++ heap, A* loop,
counters), Py_LBA4D.py (LBA*, LBA*-strong), Py_Mesh4D.py (MeshA*), run4d.py (CLI), path_check4d.py (path validator);
scripts/phase3_k1_equivalence.py, scripts/phase3_selfcheck.py, scripts/phase3_visualize.py; results/phase3_*; images/phase3/.
Planners and readers use only the standard library (run with /usr/bin/python3 or .venv/bin/python); the equivalence script
(upstream Py_LBA/Py_Mesh need numpy) and the plot need .venv/bin/python. Design notes: DESIGN.md 13, RECON.md 8.

#### How to run
```
$ .venv/bin/python "tools/Search Visualization/run4d.py" --map maps/AR0304SR.map --speeds 4 --start "340 151 3 1" --goal "350 152 15 0" --planner all --h-scale 0.99 --no-path
{"K": 4, "checked_cells": 10984395, "cost": 24.085067749023438, "expansions": 21349, ..., "planner": "lba", "solved": 1, "status": "solved", ...}
{"K": 4, "checked_cells": 3988867, "cost": 24.085067749023438, "expansions": 21349, ..., "planner": "lba_strong", ...}
{"K": 4, "checked_cells": 190611, "cost": 24.085067749023438, "expansions": 87856, "finals_entries_scanned": 2407935, ..., "planner": "mesh", ...}
(about 12 s wall for the three planners)
$ ... run4d.py ... > out.jsonl; .venv/bin/python "tools/Search Visualization/path_check4d.py" out.jsonl
checked 3 paths, invalid 0
```
One JSON line per planner: status (solved / no_path / timeout), solved, cost (float32 g, like C++), cost_f64, path_prims, path
(primitive ID with from/to states (i, j, theta, v) and cost), and the counters of DESIGN.md 6.2 / 6.3 (expansions, checked_cells,
generated_nodes, peak_open_size, closed_count[_initial/_noninitial], heuristic_calls_initial/_noninitial, finals_entries_scanned,
finals_entries_invalid, direct_jumps, direct_jump_cells_checked, plus extra prune_/jump_finals_scanned, pruned_successors).
Without --speeds: 2D mode (3-integer states, file must have no header). Bad file or argument: message on stderr, exit 2.
Flags: --weight w, --h-scale x, --time-limit S (wall seconds), --prim / --mesh (default data/speed_K{K}_*).

#### K = 1 equivalence (results/phase3_k1_equivalence_summary.txt, .csv, raw log results/phase3_k1_equivalence_run.log)
```
$ .venv/bin/python scripts/phase3_k1_equivalence.py      (stopped early on a time budget, 79 of 80 rows complete)
lba vs C++ LBA*: rows 79, solved equal 79, cost equal (6 digits) 79, expansions equal 79, checked cells equal 79, path equal 79, 2D mode identical 55 of 55 run
  upstream Python (Py_LBA, w = 1): rows 22, solved and cost (rel 1e-5) equal 22
lba_strong vs C++ LBA*: rows 79, ... expansions equal 79, checked cells <= LBA* 79, path equal 79
mesh vs C++ MeshA*: rows 79, solved equal 79, cost equal (6 digits) 79, expansions equal 79, checked cells equal 79, path equal 79, 2D mode identical 55 of 55 run
  upstream Python (Py_Mesh, w = 1): rows 22, solved and cost (rel 1e-5) equal 22
```
Instances: the rows of results/baseline_2d.csv (Phase 0, seed 8700), w = 1 and 2, with --speeds 1, start speed 1, goal speed any.
Limit, stated honestly: the full run took about 100 minutes and was stopped during its last row, ht_0_hightown 4179 at w = 2
(upstream unsolved, C++ LBA* 573922 expansions), so 79 of 80 rows are compared. The 2D-mode repeat (check B) ran only on rows with
C++ LBA* expansions <= 100000 (55 rows), and the upstream Python planners only at w = 1 on rows with <= 70000 (22 rows, they are slow).
The prototype reproduces the C++ counters exactly because it copies the libc++ heap moves and float32 rounding (DESIGN.md 13).
Largest row: AR0304SR 3438 (unsolved, C++ MeshA* 6809367 expansions), Python MeshA* 142 s.

#### Self-check, T7 style (results/phase3_selfcheck_summary.txt, .csv, instances in results/phase3_selfcheck_instances.csv)
```
$ .venv/bin/python scripts/phase3_selfcheck.py --workers 4 --per-kind 15       (seed 8710, 257 s wall)
K = 1: w = 1, h-scale 0.99: LBA* = LBA*-strong = MeshA* cost 24 / 24 solved; same solved flag 32 / 32; w > 1 bound 30 / 30; rings 2 / 2 unsolved; invalid paths 0
K = 2: equal 25 / 25; same flag 32 / 32; w > 1 bound 35 / 35; rings 2 / 2; invalid paths 0
K = 3: equal 25 / 25; same flag 32 / 32; w > 1 bound 45 / 45; rings 2 / 2; invalid paths 0
K = 4: equal 27 / 27; same flag 32 / 32; w > 1 bound 45 / 45; rings 2 / 2; invalid paths 0
```
Per K: 15 crops (64 x 64 of the 4 paper maps), 15 short paper instances (scen distance <= 30, upstream-solved only), 2 rings.
Bound checked: cost <= w C* (h-scale 0.99) and <= 1.00672 w C* (h-scale 1.0), C* = w = 1, h-scale 0.99 cost, tolerance 1e-5.
Finding: at h-scale 1.0 (the paper's h), 2 of 48 K = 1 runs are NOT optimal: Moscow_0_512, start 112 417 1 1, goal 123 402 6,
LBA* and MeshA* both 36.8924 against 36.8393 (Dijkstra and h-scale 0.99 agree), ratio 1.001443, inside the proved 1.00672
(results/phase3_hscale_case.txt). This is the 1.4 caveat seen on a real instance (DESIGN said "expected 0"). Both planners return
the same non-optimal cost, so RQ1 equality still held here; at K = 2, 3, 4 all h-scale 1.0 costs were equal to C*.
Weak spot: the walled-goal ring at K = 2 and K = 3 ended after 2 to 5 expansions (the start faces the map edge and no primitive fits),
so it tests little; K = 1 and K = 4 rings searched the whole region (LBA* 12681 / 47511, MeshA* 83552 / 316172 expansions).
A first self-check run that also drew upstream-unsolved paper instances did not finish in 30 minutes with 4 workers and was stopped
(FEEDBACK_LOG.md); the rerun above uses upstream-solved paper instances and a 120 s limit per run (0 timeouts).

#### Runtime per instance for sizing T7 (search time, s, w = 1, h-scale 0.99, crop + paper, 4 parallel workers; median / mean / max)
Rule (DESIGN.md 13 item 5): Python runtimes are never reported as results. This table is only for sizing test runs.
| K | LBA* | LBA*-strong | MeshA* |
|---|---|---|---|
| 1 | 0.029 / 0.185 / 2.112 | 0.030 / 0.172 / 1.782 | 0.028 / 0.193 / 2.385 |
| 2 | 0.123 / 0.739 / 6.708 | 0.104 / 0.613 / 5.508 | 0.066 / 0.585 / 7.269 |
| 3 | 0.735 / 2.507 / 17.084 | 0.608 / 2.031 / 13.597 | 0.422 / 1.612 / 11.648 |
| 4 | 1.817 / 3.286 / 19.469 | 1.320 / 2.644 / 16.106 | 1.011 / 1.847 / 11.466 |

For the 200-per-K T7: with the means above, three planners at one h-scale cost about 0.55 s (K = 1) to 7.8 s (K = 4) per
instance, so 200 K = 4 instances at h-scale 0.99 and 1.0 are roughly 200 x 2 x 7.8 s = 52 minutes on one process (about 13 minutes
with 4 workers). Unsolvable instances on full paper maps are the danger: they search the whole map (AR0304SR 3438 at K = 1 took
142 s for MeshA* alone and grows with K). Give the Python runs --time-limit and count timeouts, or use crops for unsolvable cases.

#### Reader contract (T19 cases, my own quick run through run4d.py, not the Tester's T19)
(a) K = 2 file without one `cost is:` line, (b) base file with one `goal speed:` line added, (c) K = 2 file with --speeds 3,
(d) header file without --speeds, (e) K = 2 mesh file without one initial configuration line, plus a 3-integer start with --speeds 2
and goal speed 3 with K = 2: all exit 2 with a message, for example
`error: ...: expected exactly 32 initial configuration lines (one per abstract heading 0..31, K = 2), found 31`.
All 14 real files (base, add, speed_K1..4, 7 sweeps) load without error.

#### Visualization
`.venv/bin/python scripts/phase3_visualize.py` -> images/phase3/search_K1_K4.png (numbers in images/phase3/search_K1_K4.txt):
upstream demo instance (Berlin_2_256 crop), K = 1 cost 61.259 and K = 4 cost 35.980 for both planners; the K = 4 path speeds up
1, 2, 3, 4 and stays at 4; LBA* checks 3414552 cells against MeshA* 62350 at K = 4.

#### Tests and em dash check
```
$ /usr/bin/python3 -m unittest discover -s tests
Ran 61 tests in 21.540s
OK
$ grep -rn $'\xe2\x80\x94' docs/ results/ scripts/ tools/ CLAUDE.md
(no output)
```

#### For the Tester: please attack
1. The libc++ heap copy (search4d_core.LibcxxHeap) and the float32 order: they are why counters match C++; T7b can now compare
   expansions (DESIGN.md 13). Phase 4 must use the same h_L order.
2. MeshA* details copied from C++: direct jump counts speed copies as separate endpoints; closing happens after successor generation;
   the start node is never pruned. A reading mistake here would still give equal costs but different counters in Phase 4.
3. Reader extra checks (DESIGN.md 13 item 3) and T19 against speed4d_io.py; also odd inputs: blocked start cell (accepted, like C++),
   start equal to goal, goal speed fixed and unreachable.
4. LBA*-strong grouping by id mod 1000 (it raises an error if two copies have different traces).
5. path_check4d.py on hand-broken paths (it is meant for T8).

#### Phase 3 closing step (review_4 answers), Student, 2026-11-06
```
$ .venv/bin/python scripts/phase3_k1_equivalence.py --run-limit 600 --budget 1800     (resume: only the 80th row ran, 156.7 s)
(instance, weight) pairs in the csv: 80 of 80
lba vs C++ LBA*: rows 80, timeouts 0, max time / limit 0.092; compared 80: solved equal 80, cost equal (6 digits) 80, expansions equal 80, checked cells equal 80, path equal 80, 2D mode identical 55 of 55 run
mesh vs C++ MeshA*: rows 80, timeouts 0, max time / limit 0.080; compared 80: ... all 80 equal
$ .venv/bin/python scripts/phase3_selfcheck.py --workers 4 --per-kind 15     (resume: all 128 instances already in the csv, csv unchanged)
K = 4: max search time / limit 0.162   (K = 1..3: 0.020, 0.062, 0.145)
$ .venv/bin/python scripts/phase3_profile.py      (results/phase3_profile.txt)
=== K = 4, mesh: ... total profiled time 4.275 s; heuristic (Py_Mesh4D.py:68) 61.7% of total
=== K = 4, lba: ... total profiled time 6.970 s; expand 82.2%, push 26.5%, pop_best 17.3%
$ /usr/bin/python3 "tools/Search Visualization/run4d.py" --map maps/AR0304SR.map --speeds 1 --start "340 151 3 1" --goal "350 152 15 0" --weight 0.5
error: --weight must be >= 1 (DESIGN.md 4.1 needs w >= 1) and --h-scale must be in [0, 1]      (exit 2)
```
The 80th row (ht_0_hightown 4179, w = 2, upstream unsolved) finished inside its 600 s limit and matches C++ in every field,
so the K = 1 equivalence is now complete (80 of 80). "max time / limit" counts only rows run with a limit (the 79 older rows
ran without one, column time_limit_s = none). Both comparison scripts now have a per-run limit, a total budget, incremental
output and resume (a 0.3 s / 15 s test on a scratch file showed timeouts, the budget stop and resume working).
DESIGN.md: stale text fixed (7.5, 10.1 T7 and T7b, 1.4, 11), RQ1 reporting pre-registered (7.5), section 13 items 5 to 8
(Python runtimes rule, profile, w >= 1, proof contract mapping with the Python column), "Oral exam notes, Phase 3".
images/phase3/search_K1_K4.png regenerated with clearer magenta markers. Asked the Tester (FEEDBACK_LOG.md) to add the same
runtime hygiene to tests/run_t7.py and to keep slow tests behind a flag.
Phase 4 next: C++ port following DESIGN 6, 9, 13; fill the C++ column of the contract table; LazyLBA* in T7.

