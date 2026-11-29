// solver.mjs — an original implementation of Kociemba's two-phase algorithm for the
// 3x3x3 Rubik's Cube, written from scratch for this entry.
//
// Design notes (all tables are derived here, at startup, from 3D geometry — nothing is
// copied from any other solver):
//   * Cube state is cubie-level: corner permutation/orientation (8 cubies) and edge
//     permutation/orientation (12 cubies).
//   * The six face turns are derived by rotating cubie positions and sticker normals
//     with 3x3 rotation matrices; corner twist and edge flip deltas follow from the
//     rotated sticker normals, so no move table is hand-written.
//   * Coordinates: phase 1 uses twist (3^7), flip (2^11) and UD-slice (C(12,4));
//     phase 2 uses corner permutation (8!), UD-edge permutation (8!) and slice
//     permutation (4!). Pruning tables are generated at startup by breadth-first
//     search over those coordinates (singles plus the combined slice+twist and
//     slice+flip tables for phase 1).
//   * Search is Kociemba's two-phase search: the outer loop iterates the phase-1
//     depth, phase 2 is tried only at goal states at exactly that depth with its
//     own depth increasing from its heuristic lower bound, and the best solution
//     found so far is kept. It is budgeted by **node count only** — never the
//     wall clock, never randomness — so two runs write identical bytes.

// ---------------------------------------------------------------------------
// 3D geometry. Axes: x = R+, y = U+, z = F+.
// ---------------------------------------------------------------------------
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
]; // URF UFL ULB UBR DFR DLF DBL DRB
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
]; // UR UF UL UB DR DF DL DB FR FL BL BR

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const norm = (a) => {
  const l = Math.sqrt(dot(a, a));
  return [a[0] / l, a[1] / l, a[2] / l];
};

// Rotate vector v by +/-90 degrees about axis a (0=x, 1=y, 2=z); dir=+1 is +90 deg
// by the right-hand rule, dir=-1 is -90 deg.
function rotVec(v, axis, dir) {
  const [x, y, z] = v;
  if (axis === 0) return dir === 1 ? [x, -z, y] : [x, z, -y];
  if (axis === 1) return dir === 1 ? [z, y, -x] : [-z, y, x];
  return dir === 1 ? [-y, x, z] : [y, -x, z];
}

// The six faces, in U R F D L B order. `dir` is the rotation that is clockwise as
// seen looking at the face from outside it.
const FACES = [
  { name: 'U', axis: 1, layer: 1, dir: -1 },
  { name: 'R', axis: 0, layer: 1, dir: -1 },
  { name: 'F', axis: 2, layer: 1, dir: -1 },
  { name: 'D', axis: 1, layer: -1, dir: 1 },
  { name: 'L', axis: 0, layer: -1, dir: 1 },
  { name: 'B', axis: 2, layer: -1, dir: 1 },
];
const FACE_AXIS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

// For each corner, the clockwise order of its three face axes as seen from outside
// the cube (looking at the corner head-on). Computed from the geometry, not written
// by hand: sort the three axis vectors by polar angle around the corner diagonal,
// decreasing angle = clockwise in the view from outside.
const CORNER_AXIS_ORDER = CORNER_POS.map((p) => {
  const d = norm(p);
  const e1 = norm(cross(d, [0, 1, 0]));
  const e2 = cross(d, e1);
  const axes = [0, 1, 2]
    .filter((a) => p[a] !== 0)
    .map((a) => {
      const v = [0, 0, 0];
      v[a] = p[a];
      return { a, th: Math.atan2(dot(v, e2), dot(v, e1)) };
    });
  axes.sort((m, n) => n.th - m.th);
  return axes.map((o) => o.a);
});

const axisOf = (n) => (n[0] !== 0 ? 0 : n[1] !== 0 ? 1 : 2);

// Twist of a corner at position ci whose U/D-coloured sticker currently points
// along unit vector n: 0 when it is on a U/D face, else its index in the clockwise
// order of the corner's faces starting from the U/D face.
function twistAt(ci, n) {
  const order = CORNER_AXIS_ORDER[ci];
  const yIdx = order.indexOf(1);
  const nIdx = order.indexOf(axisOf(n));
  return (nIdx - yIdx + 3) % 3;
}

// Flip of an edge at position ei whose primary sticker (U/D colour for UD edges,
// F/B colour for slice edges) points along n: 0 when it is on the position's
// reference face (U/D for UD-layer edges, F/B for slice edges), else 1.
function flipAt(ei, n) {
  const p = EDGE_POS[ei];
  const refAxis = p[1] !== 0 ? 1 : 2;
  return axisOf(n) === refAxis ? 0 : 1;
}

// Derive the six base face turns as cubie tables. A table is in
// "new[i] = old[perm[i]], orientation (old[perm[i]] + del[i]) % mod" form.
function deriveBaseMoves() {
  const out = [];
  for (const f of FACES) {
    const cp = new Array(8);
    const co = new Array(8);
    const ep = new Array(12);
    const eo = new Array(12);
    for (let i = 0; i < 8; i++) {
      const p = CORNER_POS[i];
      if (p[f.axis] === f.layer) {
        const np = rotVec(p, f.axis, f.dir);
        const j = CORNER_POS.findIndex((q) => q[0] === np[0] && q[1] === np[1] && q[2] === np[2]);
        const udNormal = [0, Math.sign(p[1]), 0];
        const nUd = rotVec(udNormal, f.axis, f.dir);
        cp[j] = i;
        co[j] = twistAt(j, nUd);
      } else {
        cp[i] = i;
        co[i] = 0;
      }
    }
    for (let i = 0; i < 12; i++) {
      const p = EDGE_POS[i];
      if (p[f.axis] === f.layer) {
        const np = rotVec(p, f.axis, f.dir);
        const j = EDGE_POS.findIndex((q) => q[0] === np[0] && q[1] === np[1] && q[2] === np[2]);
        // Primary sticker normal: U/D colour for UD edges, F/B colour for slice edges.
        const prim = p[1] !== 0 ? [0, Math.sign(p[1]), 0] : [0, 0, Math.sign(p[2])];
        const nPrim = rotVec(prim, f.axis, f.dir);
        ep[j] = i;
        eo[j] = flipAt(j, nPrim);
      } else {
        ep[i] = i;
        eo[i] = 0;
      }
    }
    out.push({ cp, co, ep, eo });
  }
  return out;
}

// Compose two moves (apply A, then B) in the same table form.
function composeMove(A, B, mod) {
  const n = A.perm.length;
  const perm = new Array(n);
  const del = new Array(n);
  for (let i = 0; i < n; i++) {
    perm[i] = A.perm[B.perm[i]];
    del[i] = (A.del[B.perm[i]] + B.del[i]) % mod;
  }
  return { perm, del };
}

// All 18 moves, index = face * 3 + power (0 = quarter clockwise, 1 = half, 2 = counter).
const BASE = deriveBaseMoves();
const CUBE_MOVES = [];
for (let f = 0; f < 6; f++) {
  const b = BASE[f];
  const c1 = { cp: b.cp, co: b.co, ep: b.ep, eo: b.eo };
  const c2 = {
    cp: composeMove({ perm: b.cp, del: b.co }, { perm: b.cp, del: b.co }, 3).perm,
    co: composeMove({ perm: b.cp, del: b.co }, { perm: b.cp, del: b.co }, 3).del,
    ep: composeMove({ perm: b.ep, del: b.eo }, { perm: b.ep, del: b.eo }, 2).perm,
    eo: composeMove({ perm: b.ep, del: b.eo }, { perm: b.ep, del: b.eo }, 2).del,
  };
  const c2c = {
    cp: composeMove({ perm: c2.cp, del: c2.co }, { perm: b.cp, del: b.co }, 3).perm,
    co: composeMove({ perm: c2.cp, del: c2.co }, { perm: b.cp, del: b.co }, 3).del,
    ep: composeMove({ perm: c2.ep, del: c2.eo }, { perm: b.ep, del: b.eo }, 2).perm,
    eo: composeMove({ perm: c2.ep, del: c2.eo }, { perm: b.ep, del: b.eo }, 2).del,
  };
  CUBE_MOVES.push(c1, c2, c2c);
}
export const MOVE_FACE = [];
export const MOVE_NAMES = [];
for (let f = 0; f < 6; f++) {
  for (let v = 0; v < 3; v++) {
    MOVE_FACE.push(f);
    MOVE_NAMES.push(FACES[f].name + (v === 0 ? '' : v === 1 ? '2' : "'"));
  }
}
const OPP_FACE = [3, 4, 5, 0, 1, 2];
// Phase 2 moves: U U2 U' D D2 D' R2 L2 F2 B2.
const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// ---------------------------------------------------------------------------
// Facelet string <-> cubie state. Facelet order is Kociemba's: faces U R F D L B,
// nine facelets each, row by row as the face is seen from outside with U up.
// ---------------------------------------------------------------------------
const fidx = (face, n) => 'URFDLB'.indexOf(face) * 9 + (n - 1);
const CORNER_FACELET = [
  [fidx('U', 9), fidx('R', 1), fidx('F', 3)],
  [fidx('U', 7), fidx('F', 1), fidx('L', 3)],
  [fidx('U', 1), fidx('L', 1), fidx('B', 3)],
  [fidx('U', 3), fidx('B', 1), fidx('R', 3)],
  [fidx('D', 3), fidx('F', 9), fidx('R', 7)],
  [fidx('D', 1), fidx('L', 9), fidx('F', 7)],
  [fidx('D', 7), fidx('B', 9), fidx('L', 7)],
  [fidx('D', 9), fidx('R', 9), fidx('B', 7)],
];
const EDGE_FACELET = [
  [fidx('U', 6), fidx('R', 2)], [fidx('U', 8), fidx('F', 2)],
  [fidx('U', 4), fidx('L', 2)], [fidx('U', 2), fidx('B', 2)],
  [fidx('D', 6), fidx('R', 8)], [fidx('D', 2), fidx('F', 8)],
  [fidx('D', 4), fidx('L', 8)], [fidx('D', 8), fidx('B', 8)],
  [fidx('F', 6), fidx('R', 4)], [fidx('F', 4), fidx('L', 6)],
  [fidx('B', 6), fidx('L', 4)], [fidx('B', 4), fidx('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
const sortedKey = (s) => [...s].sort().join('');
const CORNER_MAP = new Map(CORNER_COLOR.map((c, i) => [sortedKey(c), i]));
const EDGE_MAP = new Map(EDGE_COLOR.map((c, i) => [sortedKey(c), i]));

export function parseFacelets(s) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELET[i].map((j) => s[j]);
    cp[i] = CORNER_MAP.get(sortedKey(fl.join('')));
    const k = fl.findIndex((c) => c === 'U' || c === 'D');
    co[i] = twistAt(i, FACE_AXIS[Math.floor(CORNER_FACELET[i][k] / 9)]);
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELET[i].map((j) => s[j]);
    ep[i] = EDGE_MAP.get(sortedKey(fl.join('')));
    const prim = fl.find((c) => c === 'U' || c === 'D') ?? fl.find((c) => c === 'F' || c === 'B');
    const k = fl.indexOf(prim);
    eo[i] = flipAt(i, FACE_AXIS[Math.floor(EDGE_FACELET[i][k] / 9)]);
  }
  return { cp, co, ep, eo };
}

// Render a cubie state back to a facelet string (used for testing, not by the solver).
export function renderFacelets(st) {
  const out = new Array(54).fill('?');
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = 'URFDLB'[f]; // centres never move
  for (let i = 0; i < 8; i++) {
    const colors = CORNER_COLOR[st.cp[i]];
    const udIdx = [...colors].findIndex((c) => c === 'U' || c === 'D');
    // Colours of this cubie in clockwise order from its U/D face at its home position.
    const homeOrder = CORNER_AXIS_ORDER[st.cp[i]];
    const homeFaces = homeOrder.map((a) => (a === 1 ? (CORNER_POS[st.cp[i]][1] > 0 ? 'U' : 'D')
      : a === 0 ? (CORNER_POS[st.cp[i]][0] > 0 ? 'R' : 'L')
      : (CORNER_POS[st.cp[i]][2] > 0 ? 'F' : 'B')));
    const ordered = [colors[udIdx]];
    for (const f of homeFaces) {
      if (f !== colors[udIdx]) ordered.push(colors[[...colors].indexOf(f)]);
    }
    for (let k = 0; k < 3; k++) {
      out[CORNER_FACELET[i][(st.co[i] + k) % 3]] = ordered[k];
    }
  }
  for (let i = 0; i < 12; i++) {
    const colors = EDGE_COLOR[st.ep[i]];
    // Primary colour is a property of the cubie: U/D if it has one, else F/B.
    let primIdx = [...colors].findIndex((c) => c === 'U' || c === 'D');
    if (primIdx < 0) primIdx = [...colors].findIndex((c) => c === 'F' || c === 'B');
    const prim = colors[primIdx];
    const other = colors[1 - primIdx];
    out[EDGE_FACELET[i][st.eo[i] === 0 ? 0 : 1]] = prim;
    out[EDGE_FACELET[i][st.eo[i] === 0 ? 1 : 0]] = other;
  }
  return out.join('');
}

export function applyMovesToState(st, moves) {
  const cp = [...st.cp];
  const co = [...st.co];
  const ep = [...st.ep];
  const eo = [...st.eo];
  for (const m of moves) {
    const cm = CUBE_MOVES[m];
    const cp2 = new Array(8);
    const co2 = new Array(8);
    const ep2 = new Array(12);
    const eo2 = new Array(12);
    for (let i = 0; i < 8; i++) { cp2[i] = cp[cm.cp[i]]; co2[i] = (co[cm.cp[i]] + cm.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { ep2[i] = ep[cm.ep[i]]; eo2[i] = (eo[cm.ep[i]] + cm.eo[i]) % 2; }
    for (let i = 0; i < 8; i++) { cp[i] = cp2[i]; co[i] = co2[i]; }
    for (let i = 0; i < 12; i++) { ep[i] = ep2[i]; eo[i] = eo2[i]; }
  }
  return { cp, co, ep, eo };
}

export function faceletsAfterMoves(facelets, moves) {
  return renderFacelets(applyMovesToState(parseFacelets(facelets), moves));
}

// ---------------------------------------------------------------------------
// Coordinates, combinatorics, and coordinate move tables.
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const BINOM = Array.from({ length: 13 }, () => new Array(13).fill(0));
for (let n = 0; n <= 12; n++) {
  BINOM[n][0] = 1;
  for (let k = 1; k <= n; k++) BINOM[n][k] = BINOM[n - 1][k - 1] + BINOM[n - 1][k];
}

function permRank(p) {
  let r = 0;
  for (let i = 0; i < p.length; i++) {
    let c = 0;
    for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) c++;
    r += c * FACT[p.length - 1 - i];
  }
  return r;
}
function nextPerm(p) {
  let i = p.length - 2;
  while (i >= 0 && p[i] > p[i + 1]) i--;
  if (i < 0) return false;
  let j = p.length - 1;
  while (p[j] < p[i]) j--;
  [p[i], p[j]] = [p[j], p[i]];
  for (let a = i + 1, b = p.length - 1; a < b; a++, b--) [p[a], p[b]] = [p[b], p[a]];
  return true;
}

const twistCoord = (co) => {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
};
const flipCoord = (eo) => {
  let t = 0;
  for (let i = 10; i >= 0; i--) t = t * 2 + eo[i];
  return t;
};
const sliceCoord = (ep) => {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return BINOM[pos[0]][1] + BINOM[pos[1]][2] + BINOM[pos[2]][3] + BINOM[pos[3]][4];
};
function sliceDecode(idx, out) {
  let r = idx;
  for (let k = 3; k >= 0; k--) {
    let p = k;
    while (p + 1 <= 11 && BINOM[p + 1][k + 1] <= r) p++;
    out[k] = p;
    r -= BINOM[p][k + 1];
  }
  return out;
}
const IDENTITY_EP = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const SOLVED_SLICE = sliceCoord(IDENTITY_EP);

// Coordinate move tables: twistMove[2187*18], flipMove[2048*18], sliceMove[495*18].
const twistMove = new Uint16Array(2187 * 18);
const flipMove = new Uint16Array(2048 * 18);
const sliceMove = new Uint16Array(495 * 18);
{
  const co = new Array(8);
  for (let t = 0; t < 2187; t++) {
    let x = t;
    let s = 0;
    for (let i = 0; i < 7; i++) { co[i] = x % 3; s += co[i]; x = Math.floor(x / 3); }
    co[7] = (3 - (s % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const cm = CUBE_MOVES[m];
      let nt = 0;
      let mult = 1;
      for (let i = 0; i < 7; i++) { nt += ((co[cm.cp[i]] + cm.co[i]) % 3) * mult; mult *= 3; }
      twistMove[t * 18 + m] = nt;
    }
  }
  const eo = new Array(12);
  for (let t = 0; t < 2048; t++) {
    let x = t;
    let s = 0;
    for (let i = 0; i < 11; i++) { eo[i] = x % 2; s += eo[i]; x = Math.floor(x / 2); }
    eo[11] = s % 2;
    for (let m = 0; m < 18; m++) {
      const cm = CUBE_MOVES[m];
      let nt = 0;
      let mult = 1;
      for (let i = 0; i < 11; i++) { nt += ((eo[cm.ep[i]] + cm.eo[i]) % 2) * mult; mult *= 2; }
      flipMove[t * 18 + m] = nt;
    }
  }
  const pos = new Array(4);
  const ep = new Array(12);
  for (let t = 0; t < 495; t++) {
    sliceDecode(t, pos);
    let u = 0;
    for (let i = 0; i < 12; i++) {
      if (pos.includes(i)) ep[i] = 8 + pos.indexOf(i);
      else ep[i] = u++;
    }
    for (let m = 0; m < 18; m++) {
      const cm = CUBE_MOVES[m];
      const npos = [];
      for (let i = 0; i < 12; i++) if (ep[cm.ep[i]] >= 8) npos.push(i);
      sliceMove[t * 18 + m] = BINOM[npos[0]][1] + BINOM[npos[1]][2] + BINOM[npos[2]][3] + BINOM[npos[3]][4];
    }
  }
}

// Phase-2 coordinate move tables (10 moves each): corner permutation, UD-edge
// permutation, slice permutation.
const cpMove2 = new Uint16Array(40320 * 10);
const epMove2 = new Uint16Array(40320 * 10);
const spMove2 = new Uint16Array(24 * 10);
{
  const p = [0, 1, 2, 3, 4, 5, 6, 7];
  const q = new Array(8);
  for (let rank = 0; rank < 40320; rank++) {
    for (let k = 0; k < 10; k++) {
      const cm = CUBE_MOVES[P2[k]];
      for (let i = 0; i < 8; i++) q[i] = p[cm.cp[i]];
      cpMove2[rank * 10 + k] = permRank(q);
    }
    nextPerm(p);
  }
  const ep = new Array(12);
  const qe = new Array(8);
  p[0] = 0; p[1] = 1; p[2] = 2; p[3] = 3; p[4] = 4; p[5] = 5; p[6] = 6; p[7] = 7;
  for (let rank = 0; rank < 40320; rank++) {
    // p is the UD-edge permutation at UD positions 0..7; slice edges in place.
    for (let i = 0; i < 8; i++) ep[i] = p[i];
    for (let i = 8; i < 12; i++) ep[i] = i;
    for (let k = 0; k < 10; k++) {
      const cm = CUBE_MOVES[P2[k]];
      for (let i = 0; i < 8; i++) qe[i] = ep[cm.ep[i]];
      epMove2[rank * 10 + k] = permRank(qe);
    }
    nextPerm(p);
  }
  const p4 = [0, 1, 2, 3];
  const q4 = new Array(4);
  for (let rank = 0; rank < 24; rank++) {
    for (let i = 0; i < 8; i++) ep[i] = i;
    for (let i = 8; i < 12; i++) ep[i] = 8 + p4[i - 8];
    for (let k = 0; k < 10; k++) {
      const cm = CUBE_MOVES[P2[k]];
      for (let i = 0; i < 4; i++) q4[i] = ep[cm.ep[8 + i]] - 8;
      spMove2[rank * 10 + k] = permRank(q4);
    }
    nextPerm(p4);
  }
}

// ---------------------------------------------------------------------------
// Pruning tables (breadth-first search from the solved coordinate).
// A value of -1 means unreachable (never visited by the search, so harmless);
// otherwise the value is the exact distance to solved for that coordinate alone.
// ---------------------------------------------------------------------------
function bfsPrune(size, moveTable, numMoves, root) {
  const prun = new Int8Array(size).fill(-1);
  prun[root] = 0;
  let frontier = [root];
  let depth = 0;
  while (frontier.length > 0) {
    depth++;
    const next = [];
    for (const s of frontier) {
      for (let m = 0; m < numMoves; m++) {
        const t = moveTable[s * numMoves + m];
        if (prun[t] < 0) {
          prun[t] = depth;
          next.push(t);
        }
      }
    }
    frontier = next;
  }
  return prun;
}

const twistPrun = bfsPrune(2187, twistMove, 18, 0);
const flipPrun = bfsPrune(2048, flipMove, 18, 0);
const slicePrun = bfsPrune(495, sliceMove, 18, SOLVED_SLICE);

// Combined slice+twist and slice+flip tables (the strong phase-1 heuristic).
function bfsSlicePair(coordSize, coordMove) {
  const n = 495 * coordSize;
  const prun = new Int8Array(n).fill(-1);
  const root = SOLVED_SLICE * coordSize;
  prun[root] = 0;
  let frontier = [root];
  let depth = 0;
  while (frontier.length > 0) {
    depth++;
    const next = [];
    for (const s of frontier) {
      const sl = Math.floor(s / coordSize);
      const c = s % coordSize;
      for (let m = 0; m < 18; m++) {
        const t = sliceMove[sl * 18 + m] * coordSize + coordMove[c * 18 + m];
        if (prun[t] < 0) {
          prun[t] = depth;
          next.push(t);
        }
      }
    }
    frontier = next;
  }
  return prun;
}
const sliceTwistPrun = bfsSlicePair(2187, twistMove);
const sliceFlipPrun = bfsSlicePair(2048, flipMove);

const cornerPrun = bfsPrune(40320, cpMove2, 10, 0);
const edgePrun = bfsPrune(40320, epMove2, 10, 0);
const slicePermPrun = bfsPrune(24, spMove2, 10, 0);

// Combined phase-2 pruning tables (slice permutation x corner / UD-edge
// permutation): the strong phase-2 heuristic. A failed phase-2 attempt is far
// cheaper with these than with the three single coordinates alone.
function bfsSlicePair2(coordSize, coordMove) {
  const n = 24 * coordSize;
  const prun = new Int8Array(n).fill(-1);
  prun[0] = 0;
  let frontier = [0];
  let depth = 0;
  while (frontier.length > 0) {
    depth++;
    const next = [];
    for (const s of frontier) {
      const sp = Math.floor(s / coordSize);
      const c = s % coordSize;
      for (let k = 0; k < 10; k++) {
        const t = spMove2[sp * 10 + k] * coordSize + coordMove[c * 10 + k];
        if (prun[t] < 0) {
          prun[t] = depth;
          next.push(t);
        }
      }
    }
    frontier = next;
  }
  return prun;
}
const sliceCornerPrun = bfsSlicePair2(40320, cpMove2);
const sliceEdgePrun = bfsSlicePair2(40320, epMove2);
const dist2 = (cp, ep, sp) => Math.max(
  cornerPrun[cp], edgePrun[ep], slicePermPrun[sp],
  sliceCornerPrun[sp * 40320 + cp], sliceEdgePrun[sp * 40320 + ep],
);

// ---------------------------------------------------------------------------
// Search. Node-counted only: no clock, no randomness, fully deterministic.
//
// Structure (Kociemba's two-phase search): the outer loop iterates the phase-1
// depth d1 from 0 upward; phase 1 is searched to exactly depth d1, and only at
// a phase-1 goal state at exactly that depth is phase 2 tried, with its own
// depth d2 increasing from its heuristic lower bound while d1 + d2 stays under
// the best solution found so far. The first solution found is recorded, and the
// search keeps going (within the node budget) for a strictly shorter one.
// ---------------------------------------------------------------------------
let totalNodes = 0;
let nodeLimit = 0;
let best = null; // best move list found in the current searchOnce call
let bestLen = 0;
let stopSearch = false;
const ABORT = Symbol('node-budget-exceeded');
function tick() {
  if (++totalNodes > nodeLimit) throw ABORT;
}
const P2_SET = new Set(P2);

// Per-depth scratch cubie arrays for the phase-1 search (avoids allocation per node).
const CP_STACK = [];
const EP_STACK = [];
for (let d = 0; d <= 30; d++) {
  CP_STACK.push(new Array(8));
  EP_STACK.push(new Array(12));
}
const path = [];

// Phase-2 DFS: exactly `togo` moves remain; succeeds only when the cube is
// solved with no moves left (the caller iterates togo from the lower bound).
function dfs2(cp, ep, sp, togo, lastMove) {
  tick();
  if (togo === 0) return cp === 0 && ep === 0 && sp === 0;
  const h = dist2(cp, ep, sp);
  if (h > togo) return false;
  for (let k = 0; k < 10; k++) {
    const m = P2[k];
    const f = MOVE_FACE[m];
    if (lastMove >= 0 && f === MOVE_FACE[lastMove]) continue;
    if (lastMove >= 0 && f === OPP_FACE[MOVE_FACE[lastMove]] && m < lastMove) continue;
    path.push(m);
    if (dfs2(cpMove2[cp * 10 + k], epMove2[ep * 10 + k], spMove2[sp * 10 + k], togo - 1, m)) return true;
    path.pop();
  }
  return false;
}

function startPhase2(d1) {
  const cpA = CP_STACK[d1];
  const epA = EP_STACK[d1];
  const cpC = permRank(cpA);
  const ud = new Array(8);
  for (let i = 0; i < 8; i++) ud[i] = epA[i];
  const epC = permRank(ud);
  const spA = new Array(4);
  for (let i = 0; i < 4; i++) spA[i] = epA[8 + i] - 8;
  const spC = permRank(spA);
  const d2min = dist2(cpC, epC, spC);
  const last = d1 === 0 ? -1 : path[d1 - 1];
  for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
    if (dfs2(cpC, epC, spC, d2, last)) {
      best = path.slice(0, d1 + d2);
      bestLen = d1 + d2;
      // dfs2 leaves its moves in the shared path on success; drop them again
      // so the path holds only the phase-1 prefix while phase 1 keeps exploring.
      path.length = d1;
      return;
    }
    if (stopSearch) return;
  }
}

// Phase-1 DFS to exactly `togo` more moves.
function phase1(depth, togo, tw, fl, sl, lastMove) {
  tick();
  if (togo === 0) {
    // Only a goal state at exactly this depth starts phase 2, and only when the
    // phase-1 prefix does not end in a phase-2 move (that decomposition is
    // covered by a shorter prefix with the move in phase 2).
    if (tw === 0 && fl === 0 && sl === SOLVED_SLICE && (depth === 0 || !P2_SET.has(path[depth - 1]))) {
      startPhase2(depth);
    }
    return;
  }
  const h1 = Math.max(sliceTwistPrun[sl * 2187 + tw], sliceFlipPrun[sl * 2048 + fl]);
  if (h1 > togo) return;
  const cpA = CP_STACK[depth];
  const epA = EP_STACK[depth];
  const cpB = CP_STACK[depth + 1];
  const epB = EP_STACK[depth + 1];
  for (let m = 0; m < 18; m++) {
    const f = MOVE_FACE[m];
    if (lastMove >= 0 && f === MOVE_FACE[lastMove]) continue;
    if (lastMove >= 0 && f === OPP_FACE[MOVE_FACE[lastMove]] && m < lastMove) continue;
    const cm = CUBE_MOVES[m];
    for (let i = 0; i < 8; i++) cpB[i] = cpA[cm.cp[i]];
    for (let i = 0; i < 12; i++) epB[i] = epA[cm.ep[i]];
    path.push(m);
    phase1(depth + 1, togo - 1, twistMove[tw * 18 + m], flipMove[fl * 18 + m], sliceMove[sl * 18 + m], m);
    path.pop();
    if (stopSearch) return;
  }
}

// Search for the best solution of at most maxTotal moves within `allowance`
// nodes. Returns { moves, nodes } (moves is the best found; null when nothing
// was found before the allowance ran out).
function searchOnce(state, maxTotal, allowance) {
  const startNodes = totalNodes;
  nodeLimit = totalNodes + allowance;
  const tw = twistCoord(state.co);
  const fl = flipCoord(state.eo);
  const sl = sliceCoord(state.ep);
  for (let i = 0; i < 8; i++) CP_STACK[0][i] = state.cp[i];
  for (let i = 0; i < 12; i++) EP_STACK[0][i] = state.ep[i];
  best = null;
  bestLen = maxTotal + 1;
  stopSearch = false;
  path.length = 0;
  try {
    for (let d1 = 0; d1 < bestLen && !stopSearch; d1++) {
      phase1(0, d1, tw, fl, sl, -1);
    }
  } catch (e) {
    if (e !== ABORT) throw e;
    stopSearch = true;
  }
  if (!best) return null;
  return { moves: best, nodes: totalNodes - startNodes };
}

export function nodesUsed() {
  return totalNodes;
}

// Solve one cube within the node allowance.
export function solveCube(facelets, allowance) {
  const startNodes = totalNodes;
  const state = parseFacelets(facelets);
  const res = searchOnce(state, 22, allowance);
  if (!res) return null;
  return { moves: res.moves, nodes: totalNodes - startNodes };
}

// Debug exports (not used by the entry itself).
export const DEBUG = {
  twistCoord, flipCoord, sliceCoord, twistMove, flipMove, sliceMove,
  twistPrun, flipPrun, slicePrun, sliceTwistPrun, sliceFlipPrun,
  cornerPrun, edgePrun, slicePermPrun, SOLVED_SLICE,
  cpMove2, epMove2, spMove2, CUBE_MOVES, P2,
};
