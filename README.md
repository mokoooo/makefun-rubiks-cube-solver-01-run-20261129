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
  visiting children. It reconstructs corner and edge permutations only at
  subgroup candidates, reusing any shared prefix. Packed permutation ranking
  and typed-array queues keep startup costs low. Search choices and cutoffs
  depend only on the cube and the node allowance.

## Files

- `main.ts` reads `/input/<id>/cube.txt` and writes `/output/<id>/solution.txt`.
  Set `MAKEFUN_INPUT_DIR` and `MAKEFUN_OUTPUT_DIR` to override those directories.
- `solver.mjs` implements the solver in plain JavaScript with no dependencies.

## Run locally

```sh
MAKEFUN_INPUT_DIR=../bench/sets/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Bench comparison

The harness ran twice per set with each run pinned to one logical CPU. Wall
times include startup and I/O and show the slower of the two runs. The baseline
was rerun for timing because its archived score log lacked wall measurements.
The available local runtime was Node 24.22.1. Node 22 verification remains
outstanding.

| Set | Current score | Current avg moves | Current worst wall | Revised score | Revised avg moves | Revised worst wall |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Practice | 653,831 | 19.7 | 14.24 s | 774,889 | 17.5 | 13.68 s |
| s1 | 656,599 | 19.5 | 9.86 s | 767,933 | 17.4 | 14.41 s |
| s2 | 660,940 | 19.9 | 9.64 s | 781,260 | 17.7 | 17.56 s |
| s3 | 693,819 | 19.2 | 13.23 s | 744,885 | 18.3 | 19.62 s |
| s4 | 668,147 | 19.7 | 11.28 s | 810,485 | 17.2 | 11.04 s |
| s5 | 684,536 | 19.5 | 14.09 s | 806,445 | 17.4 | 10.41 s |
| s6 | 661,535 | 20.1 | 11.32 s | 747,413 | 18.5 | 10.65 s |
| Overall | 668,486 | 19.66 | 14.24 s | 776,187 | 17.71 | 19.62 s |

The overall scores are the harness's integer means. Both entries produced
byte-identical outputs across repeats on every set. The independent scorer
replayed all 70 revised solutions successfully. Peak child RSS for the revised
bench was about 122 MiB.
