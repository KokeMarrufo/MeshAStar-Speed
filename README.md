# MeshAStar-Speed: MeshA\* with speed, states (i, j, theta, v)

COMP 8700 Introduction to Artificial Intelligence, Fall 2026, University of Windsor. Final project by
Juan Jorge Marrufo Algarra.

This project extends **MeshA\*** (Agranovskiy and Yakovlev, AAAI-26), a motion-primitive path planner that runs standard
A\* on a graph of *extended cells*, from states (i, j, theta) to **(i, j, theta, v)**, where v is one of K = 1 to 4
discrete speed levels. It asks whether MeshA\*'s speedup over lattice-based A\* (LBA\*) grows as speed multiplies the
number of primitives per state, and answers with proofs, a C++ implementation inside the upstream code, and a
pre-registered experiment on the paper's four maps.

**Built on upstream work.** MeshA\*, the mesh graph, the numbering tools, the 2D control set, the maps and the 2D benchmark
instances come from [PathPlanning/MeshAStar](https://github.com/PathPlanning/MeshAStar) (MIT license, see
`LICENSE.txt`). The original upstream README is kept in [`docs/UPSTREAM_README.md`](docs/UPSTREAM_README.md). Please cite
the AAAI paper (citation below) for MeshA\* itself.

## Documents

| document | what it is |
|---|---|
| [`docs/REPORT.md`](docs/REPORT.md) / [`docs/REPORT.pdf`](docs/REPORT.pdf) | the final report (method, proofs, results, threats to validity) |
| [`docs/HOW_TO_RUN.md`](docs/HOW_TO_RUN.md) | step-by-step build, run, test and reproduction guide |
| [`docs/DESIGN.md`](docs/DESIGN.md) | full design, proofs (4.1 bounded-cost theorem, 5 optimality) and pre-registered protocol (7) |
| [`docs/ITERATIONS.md`](docs/ITERATIONS.md) | the three Phase 6 improvement iterations, with before and after numbers |
| [`docs/STATUS.md`](docs/STATUS.md) | phase checklist, gate log and evidence |
| [`docs/PHASE5_RUNBOOK.md`](docs/PHASE5_RUNBOOK.md) | how the Phase 5 day and night passes were run |
| [`docs/BUGS.md`](docs/BUGS.md), [`docs/FEEDBACK_LOG.md`](docs/FEEDBACK_LOG.md), [`docs/reviews/`](docs/reviews/) | Tester bug log, review answers, Professor reviews |

## What is new in this project

- **Speed model.** Speeds s_v = 1.00, 1.25, 1.50, 1.75; a yaw-rate turning rule max(s_v, s_v') x curvature <= 0.5295
  (sharp curves are removed at high speed); travel-time cost 2L / (s_v + s_v'). K = 1 is bit-identical to the paper.
- **Control sets** for K = 1 to 4 and five sweep sets (`tools/Speed primitives/`, `data/speed_K*`, `data/sweeps/`).
  Primitives per state grow 24.00, 44.25, 50.00, 51.75; Finals rows grow 9.2 times while configurations grow 3.85 times.
- **Theory.** The 4D problem reduces to the paper's setting through an abstract heading a = (v - 1) x 16 + theta (the
  paper's Appendix D idea), and a new invariant proof bounds the code's cost by w x max(1, x / 0.99333) x C\*, so MeshA\*
  is exactly optimal at h-scale 0.99 and within 1.00672 C\* at the paper's h-scale 1.0.
- **LBA\*-strong**, a stronger lattice baseline that checks each shared trace once.
- **C++ 4D mode** behind `--speeds K` (`src/KC_speed4d.cpp`, `include/KC_speed4d.hpp`); 2D mode is unchanged.
- **Phase 6 options** `--opt finals,corridor,paged` (opt-in; the default search is the Phase 5 search).

## Headline results

Phase 5 (16,428 result rows, 0 timeouts, 0 errors; times from the idle-machine night pass only):

- **RQ1, correctness.** 0 of 320 (instance, K) pairs differ in cost at h-scale 0.99 across LBA\*, LBA\*-strong and
  MeshA\*. At h-scale 1.0 the largest cost / C\* is 1.000158, inside the proved bound 1.00672.
- **RQ2, speed.** H1 (MeshA\*'s speedup grows with K) is supported in **23 of 24** (map, weight, baseline) cells (22 of 24
  without load-flagged runs). A cell that misses the pre-registered rule is reported as "not shown at n = 32", never as "no effect". At w = 1:

  | map | speedup vs LBA\*, K = 1 to K = 4 | speedup vs LBA\*-strong, K = 1 to K = 4 |
  |---|---|---|
  | AR0304SR | 1.43x to 3.74x | 1.39x to 3.45x |
  | ht_0_hightown | 1.20x to 2.96x | 1.18x to 2.79x |
  | Moscow_0_512 | 1.48x to 3.38x | 1.44x to 3.18x |
  | Labyrinth | 1.72x to 4.50x | 1.68x to 4.29x |

- **Why.** MeshA\* generates far fewer nodes as K grows (less heap work); against LBA\*-strong its collision-check saving
  stays flat. The b\* gap between LBA\* and MeshA\* grows with K (Page z = 21.70).
- **RQ3, memory.** MeshA\*'s search memory is 0.583 of LBA\*'s at K = 1 and 0.273 at K = 4.

Phase 6 (`--opt finals,corridor,paged`, interleaved 4-repeat benchmark, K = 4): MeshA\* **1.116x faster**, its speedup over
LBA\*-strong **3.13x to 3.46x**, peak RSS **215.8 to 117.4 MiB (-46%)**, and the Labyrinth closed set **317 MiB to 14 to
18 MiB**, with 0 cost changes. **161 of 161 tests pass.**

![MeshA\* speedup against K](images/phase5/rq2_speedup_vs_K.png)

## Quick start

```bash
# build (Apple clang needs this OPT1 override; the Makefile is unchanged)
make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"

# 2D mode, exactly as upstream
./mesh_astar --mode single --map maps/Labyrinth.map --prim data/base_control_set.txt \
  --mesh data/base_mesh_info.txt --start "124 180 4" --goal "631 742 0" --out-prefix "./" --weight 8.0

# 4D mode: K = 4 speed levels, start speed 1, goal any speed (0), all four planners
./mesh_astar --mode single --speeds 4 --map maps/AR0304SR.map \
  --start "402 292 0 1" --goal "93 333 15 0" --planner all --out-prefix - --stats-out stats.jsonl

# 4D MeshA* with the Phase 6 optimizations
./mesh_astar --mode single --speeds 4 --map maps/AR0304SR.map \
  --start "402 292 0 1" --goal "93 333 15 0" --planner mesh --opt finals,corridor,paged --out-prefix -

# tests (plain unittest, about 4 minutes)
/usr/bin/python3 -m unittest discover -s tests
```

Everything else (regenerating control sets, Phase 5 and Phase 6 runs, analysis, the PDF) is in
[`docs/HOW_TO_RUN.md`](docs/HOW_TO_RUN.md).

## Repository structure

```text
.
├── data/                     # control sets and mesh files: upstream base/add, speed_K1..K4, sweeps/
├── docs/                     # REPORT, HOW_TO_RUN, DESIGN, ITERATIONS, STATUS, BUGS, reviews, upstream README
├── images/                   # upstream figures; phase2/, phase3/, phase5/, phase6/ project figures
├── include/                  # C++ headers (KC_speed4d.hpp is new)
├── maps/                     # MovingAI maps and scenarios (upstream)
├── media/                    # upstream paper and AAAI materials
├── res/                      # upstream benchmark results (paper instances)
├── results/                  # every CSV, log and summary behind the numbers in the docs
├── scripts/                  # project scripts: Phase 1 to 6 runners and analysis
├── src/                      # C++ sources (KC_speed4d.cpp is new; KC_testing.cpp adds the 4D CLI)
├── tests/                    # 161 unittest tests (Tester-owned)
├── tools/                    # upstream Python tools + Speed primitives/ and the 4D prototype in Search Visualization/
├── Makefile                  # upstream build file (unchanged)
└── LICENSE.txt               # upstream MIT license
```

## Citation of the upstream work

Agranovskiy, M., & Yakovlev, K. (2026). MeshA\*: Efficient Path Planning with Motion Primitives. Proceedings of the AAAI
Conference on Artificial Intelligence, 40(43), 36785-36792. https://doi.org/10.1609/aaai.v40i43.41004

```bibtex
@article{Agranovskiy_Yakovlev_2026,
  title={MeshA*: Efficient Path Planning with Motion Primitives},
  author={Agranovskiy, Marat and Yakovlev, Konstantin},
  url={https://ojs.aaai.org/index.php/AAAI/article/view/41004},
  DOI={10.1609/aaai.v40i43.41004},
  journal={Proceedings of the AAAI Conference on Artificial Intelligence},
  month={Mar.},
  year={2026},
  number={43},
  volume={40},
  pages={36785-36792}
}
```

## License

MIT, as upstream (`LICENSE.txt`). The upstream copyright notice is kept unchanged.
