# Rubik's Cube solver — original two-phase implementation

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/mokoooo/makefun-rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/mokoooo/makefun-rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

Solves scrambled 3×3×3 cubes with a deterministic two-phase search. Each cube
gets the same allowance of 13,000,000 visited search nodes.

## How it works

The solver derives all face turns from 3D cubie positions and sticker normals.
It builds the coordinate move tables and the paired breadth-first pruning
tables at startup. Phase 1 uses slice membership paired with corner twist and
edge flip. Phase 2 pairs slice permutation with corner and UD-edge permutation.

- The search finds an initial solution by deepening the total-length bound
  from the phase-2 lower bound at a subgroup candidate. Every candidate then
  shares a target one move below the shortest solution found so far.
  A bounded phase-2 traversal lowers that target immediately on improvement,
  and later candidates inherit the lower target.
- The search interleaves all three phase-1 axes and both cube directions. It
  also tries starting states with a side quarter turn applied on the left.
  Appending that turn recovers a solution to the original state. These roots
  spend one move from the same total-length bound, and the final move count
  includes any merge or cancellation with the appended turn.
- At the phase junction, a subgroup turn at the end of a prefix can move into
  the suffix. The remaining prefix endings are side quarter turns. A same-face
  phase-2 half turn combines with one of these into the opposite quarter turn,
  which the prefix search already visits at the same depth. This keeps the
  shortened representative in the search.
- Phase 1 intersects precomputed move masks with the legal next moves before
  visiting children. A reverse BFS from the phase-2 subgroup also records
  which combinations of slice, corner twist, and edge flip can reach that
  subgroup within seven turns. The hashed bitsets retain every reachable
  state and can also admit extra states through collisions.
  These bitsets tighten root bounds and filter children with seven turns left.
  The pair masks handle the other DFS depths.
- The solver reconstructs corner and edge permutations only at subgroup
  candidates, reusing any shared prefix. Packed permutation ranking and
  typed-array queues keep startup costs low. Search choices and cutoffs depend
  only on the cube and the node allowance.

## Files

- `main.ts` reads `/input/<id>/cube.txt` and writes `/output/<id>/solution.txt`.
  Set `MAKEFUN_INPUT_DIR` and `MAKEFUN_OUTPUT_DIR` to override those directories.
- `solver.mjs` implements the solver in plain JavaScript with no dependencies.

## Run locally

```sh
MAKEFUN_INPUT_DIR=../../bench/sets/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Bench comparison

The harness ran each set twice with the 13,000,000-node allowance per cube.
The kit scorer evaluated the first run, and the harness compared both outputs.
The local runtime was Node 24.22.1. Node 22 was unavailable for execution in
this environment.

### Isolated A/B trials

Each variant below changed one search feature from `entry-revised`. All
seven sets produced byte-identical outputs across repeats for every variant.
Timing from these overlapping runs was affected by CPU contention.

| Variant | Practice | s1 | s2 | s3 | s4 | s5 | s6 | Mean | Δ mean |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `entry-revised` | 774,889 | 767,933 | 781,260 | 744,885 | 810,485 | 806,445 | 747,413 | 776,187 | — |
| Twist × flip with masks | 774,889 | 781,449 | 781,260 | 768,334 | 810,485 | 806,445 | 747,413 | 781,467 | +5,280 |
| Children by ascending maximum pair distance | 774,889 | 767,933 | 781,260 | 744,885 | 792,670 | 806,445 | 747,413 | 773,642 | −2,545 |
| Roots by ascending bound within each delay | 774,889 | 775,588 | 781,260 | 749,747 | 792,670 | 806,445 | 747,413 | 775,430 | −757 |

The ordering trials lowered the mean and were reverted. The twist × flip
table improved s1 and s3 and tied practice. Its exact child-check implementation
also scored 774,889 on practice with identical outputs across repeats.

Single-run practice profiles used one logical CPU. Startup measures a fresh
import, and the practice wall includes startup and output.

| Variant | Startup | Practice wall | Practice peak RSS | Practice score |
| --- | ---: | ---: | ---: | ---: |
| Twist × flip with masks | 2.92 s | 23.16 s | 159.5 MiB | 774,889 |
| Twist × flip with exact child checks | 1.93 s | 20.68 s | 134.3 MiB | 774,889 |
| Exact child checks plus ascending root bounds | 1.82 s | 19.48 s | 125.2 MiB | 779,124 |
| Solver 2 | 1.67 s | 17.89 s | 135.3 MiB | 779,124 |

The final filter tied the combined variant on practice with a shorter
measured wall time. Its seven-set mean was 2,321 points higher than the
standalone twist × flip mask variant.

The folded three-coordinate distance table raised practice to 823,193
in one scored run. It had already used 49.55 CPU seconds after eight
completed cubes, past the local timing target. Depth-indexed bitsets reduced
storage. On practice i004 and i007, checking the bitsets at every eligible
depth used 5.46 and 5.02 CPU seconds per cube. Restricting the check to children
with seven turns left
reduced that pilot to 2.52 and 2.04 seconds and shortened i004 from 20 to 19
moves. The final version uses that single lookup depth.

Removing the head start for roots without a tail scored 753,847 on practice
in a single run. A longer head start and a per-root cap were screened on
four practice cubes. Each produced one solution a move longer than the
baseline, and the cap also shortened another by one move.

### Final comparison

The baseline and final benchmarks ran serially, pinned to one logical CPU.
Moves are totals across the ten cubes in each set. Wall time includes
startup and I/O and shows the slower of the two runs.

| Set | Entry-revised score | Solver 2 score | Entry-revised moves | Solver 2 moves | Entry-revised worst wall | Solver 2 worst wall | Repeat outputs for both entries |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| practice | 774,889 | 779,124 | 175 | 174 | 11.73 s | 19.16 s | IDENTICAL |
| s1 | 767,933 | 781,449 | 174 | 172 | 11.15 s | 19.05 s | IDENTICAL |
| s2 | 781,260 | 787,738 | 177 | 176 | 11.93 s | 18.78 s | IDENTICAL |
| s3 | 744,885 | 768,334 | 183 | 179 | 11.94 s | 19.81 s | IDENTICAL |
| s4 | 810,485 | 810,485 | 172 | 172 | 13.00 s | 18.63 s | IDENTICAL |
| s5 | 806,445 | 806,445 | 174 | 174 | 10.52 s | 20.62 s | IDENTICAL |
| s6 | 747,413 | 752,944 | 185 | 184 | 10.76 s | 19.92 s | IDENTICAL |
| s7 | 818,325 | 836,140 | 168 | 165 | 10.66 s | 18.87 s | IDENTICAL |
| s8 | 780,559 | 819,914 | 180 | 174 | 10.56 s | 19.93 s | IDENTICAL |

The practice + s1–s6 mean rose from **776,187 to 783,788** (+7,601).
Practice gained 4,235 points. The mean across drawn sets s1–s6 rose
from 776,404 to 784,566, and the mean across s1–s8 rose from
782,163 to 795,431. The kit scorer accepted all 90 solutions.

```sh
bash bench/bench.sh "$PWD/improve/entry-solver2" solver2
bash bench/bench.sh "$PWD/improve/entry-solver2" solver2x s7 s8
```
