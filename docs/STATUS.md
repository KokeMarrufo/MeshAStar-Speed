# STATUS

Current phase: Phase 2 (Primitives), not started
Current owner: Student (Phase 2; also apply review_2.md changes, done in DESIGN.md, see FEEDBACK_LOG.md)
Open high-severity bugs: none
Latest Professor score: 57/100 projected (review_2.md, Phase 1 ACCEPTED)

## Phase checklist
- [x] Phase 0: Setup (gate passed 2026-11-06, review round 1) (clone, build, original example, small benchmark slice, results/baseline_2d.csv, results/env.txt)
- [x] Phase 1: Recon and design (docs/RECON.md, docs/DESIGN.md) (gate passed 2026-11-06)
- [ ] Phase 2: Primitives (speed-aware control sets and mesh info, K = 1 to 4)
- [ ] Phase 3: Python prototype (4D LBA* and MeshA*)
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
