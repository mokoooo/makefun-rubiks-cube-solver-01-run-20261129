# Rubik's Cube solver — original two-phase implementation

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/mokoooo/makefun-rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/mokoooo/makefun-rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

Solves each scrambled 3x3x3 cube as short as the node budget allows (aiming for
well under the 22-move first-solution length of the house baseline), inside one
60-second wall budget for the whole set of 10 cubes, deterministically.

## How it works

Kociemba's two-phase algorithm, implemented from scratch in `solver.mjs`:

- The cube is a cubie model (corner/edge permutation and orientation).
- All six face turns are **derived at startup from 3D geometry**: cubie positions
  and sticker normals are rotated by rotation matrices, and the corner-twist and
  edge-flip changes follow from the rotated normals. No move table is copied
  from anywhere.
- Phase 1 coordinates are twist (3^7), flip (2^11) and UD-slice (C(12,4)); phase 2
  coordinates are corner permutation (8!), UD-edge permutation (8!) and slice
  permutation (4!). All pruning tables (including the combined slice+twist and
  slice+flip tables) are generated at startup by breadth-first search.
- Search is Kociemba's two-phase search: the outer loop iterates the phase-1
  depth, phase 2 is tried only at goal states at exactly that depth with its own
  depth increasing from its heuristic lower bound, and the best solution found so
  far is kept while the node budget remains. It is budgeted by **node count
  only** — never the wall clock, never randomness — so two runs write identical
  bytes. Per cube the allowance is 10,000,000 nodes (about 1 second per cube on
  one CPU here, ~10 seconds for the whole set).

## Files

- `main.ts` — I/O: reads `/input/<id>/cube.txt`, writes `/output/<id>/solution.txt`
  (env vars `MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` override the directories).
- `solver.mjs` — the solver. Plain JavaScript, Node standard library only.

## Run locally

```
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```
