// Entry for rubiks-cube-solver-01: an original two-phase solver (see solver.mjs).
// Reads /input/<id>/cube.txt (or MAKEFUN_INPUT_DIR) and writes one solution per
// instance to /output/<id>/solution.txt (or MAKEFUN_OUTPUT_DIR). The solver budgets
// by node count only — no clock, no randomness — so two executions write identical
// bytes. Node 22 runs this file as-is: it is plain JavaScript in a .ts file.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { MOVE_NAMES, solveCube } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
// Give every cube the same expanded-node allowance across all search roots.
const NODES_PER_CUBE = 10_000_000;
for (const id of readdirSync(I).sort()) {
  try {
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const res = solveCube(facelets, NODES_PER_CUBE);
    const text = res ? res.moves.map((m) => MOVE_NAMES[m]).join(' ') + '\n' : '\n';
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), text);
  } catch {
    // One bad cube must never zero the rest of the set: write a valid-format,
    // 0-point answer for this cube and continue with the next one.
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), '\n');
  }
}
