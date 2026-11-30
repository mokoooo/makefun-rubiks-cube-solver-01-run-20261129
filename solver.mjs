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
//   * Search visits phase-1 goal states on each axis, in both directions. Phase 2
//     shares a decreasing total-length bound across candidates. An expanded-node
//     limit makes the search deterministic.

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
const ALL_MOVES = 18;
const ALL_MOVE_MASK = (1 << ALL_MOVES) - 1;
const OUTSIDE_P2_MASK = ALL_MOVE_MASK ^ P2.reduce((mask, m) => mask | (1 << m), 0);
const NO_MOVE = ALL_MOVES;
const TAIL_CHOICES = [NO_MOVE, ...MOVE_FACE.map((_, move) => move)
  .filter((move) => (OUTSIDE_P2_MASK & (1 << move)) !== 0)];
const INVERSE_MOVE = MOVE_FACE.map((f, m) => f * 3 + 2 - (m % 3));

// Consecutive turns of one face combine. Opposite faces commute, so order
// adjacent opposite turns by face number to visit each sequence once.
const NEXT_MASK = [...MOVE_FACE, -1].map((face) =>
  MOVE_FACE.reduce((mask, next, m) =>
    next === face || (next === OPP_FACE[face] && next < face) ? mask : mask | (1 << m), 0));
const NEXT_P2_MASK = NEXT_MASK.map((mask) =>
  P2.reduce((result, m, k) => result | (((mask >> m) & 1) << k), 0));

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

// Cycle the three coordinate axes with a proper rotation. Rotating the sticker
// positions and relabeling the colors together keeps the solved cube fixed.
const AXIS_ROTATIONS = (() => {
  const rotate = ([x, y, z]) => [z, x, y];
  const same = (a, b) => a.every((x, i) => x === b[i]);
  const face = FACE_AXIS.map((n) => FACE_AXIS.findIndex((axis) => same(rotate(n), axis)));
  const sticker = new Array(54);
  for (let f = 0; f < 6; f++) sticker[f * 9 + 4] = face[f] * 9 + 4;
  for (const [positions, facelets] of [[CORNER_POS, CORNER_FACELET], [EDGE_POS, EDGE_FACELET]]) {
    for (let i = 0; i < positions.length; i++) {
      const target = positions.findIndex((pos) => same(rotate(positions[i]), pos));
      for (const from of facelets[i]) {
        const toFace = face[Math.floor(from / 9)];
        sticker[from] = facelets[target].find((to) => Math.floor(to / 9) === toFace);
      }
    }
  }
  return { face, sticker };
})();

function rotateFacelets(facelets) {
  const rotated = new Array(54);
  for (let i = 0; i < 54; i++) {
    const color = 'URFDLB'.indexOf(facelets[i]);
    rotated[AXIS_ROTATIONS.sticker[i]] = 'URFDLB'[AXIS_ROTATIONS.face[color]];
  }
  return rotated.join('');
}

function invertState({ cp, co, ep, eo }) {
  const inverse = { cp: [], co: [], ep: [], eo: [] };
  for (let i = 0; i < 8; i++) {
    inverse.cp[cp[i]] = i;
    inverse.co[cp[i]] = (3 - co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inverse.ep[ep[i]] = i;
    inverse.eo[ep[i]] = eo[i];
  }
  return inverse;
}

// Apply a turn on the left of a cubie state. A solution to the resulting
// state solves the original cube when the same turn is appended at the end.
function prependTurn(state, move) {
  const turn = CUBE_MOVES[move];
  return {
    cp: state.cp.map((cubie) => turn.cp[cubie]),
    co: state.co.map((ori, i) => (ori + turn.co[state.cp[i]]) % 3),
    ep: state.ep.map((cubie) => turn.ep[cubie]),
    eo: state.eo.map((ori, i) => (ori + turn.eo[state.ep[i]]) % 2),
  };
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

const POPCOUNT = new Uint8Array(256);
for (let i = 1; i < POPCOUNT.length; i++) POPCOUNT[i] = POPCOUNT[i >> 1] + (i & 1);

function permRank(perm, offset, size) {
  let rank = 0;
  let available = (1 << size) - 1;
  for (let i = 0; i < size - 1; i++) {
    const bit = 1 << (perm[offset + i] - offset);
    rank += POPCOUNT[available & (bit - 1)] * FACT[size - 1 - i];
    available ^= bit;
  }
  return rank;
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
      cpMove2[rank * 10 + k] = permRank(q, 0, 8);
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
      epMove2[rank * 10 + k] = permRank(qe, 0, 8);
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
      spMove2[rank * 10 + k] = permRank(q4, 0, 4);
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

// Combined coordinate tables for phase-1 and phase-2 pruning.
function bfsPair(firstMove, secondMove, numMoves, secondSize, root) {
  const size = firstMove.length / numMoves * secondSize;
  const pruning = new Int8Array(size).fill(-1);
  const queue = new Uint32Array(size);
  pruning[root] = 0;
  queue[0] = root;
  let end = 1;
  for (let i = 0; i < end; i++) {
    const state = queue[i];
    const firstRow = Math.floor(state / secondSize) * numMoves;
    const secondRow = (state % secondSize) * numMoves;
    const nextDistance = pruning[state] + 1;
    for (let m = 0; m < numMoves; m++) {
      const child = firstMove[firstRow + m] * secondSize + secondMove[secondRow + m];
      if (pruning[child] >= 0) continue;
      pruning[child] = nextDistance;
      queue[end++] = child;
    }
  }
  return pruning;
}

const sliceTwistPrun = bfsPair(sliceMove, twistMove, ALL_MOVES, 2187, SOLVED_SLICE * 2187);
const sliceFlipPrun = bfsPair(sliceMove, flipMove, ALL_MOVES, 2048, SOLVED_SLICE * 2048);
const twistFlipPrun = bfsPair(twistMove, flipMove, ALL_MOVES, 2048, 0);

const cornerPrun = bfsPrune(40320, cpMove2, 10, 0);
const edgePrun = bfsPrune(40320, epMove2, 10, 0);
const slicePermPrun = bfsPrune(24, spMove2, 10, 0);

// Generate approximate membership sets for the phase-1 states that can
// reach the subgroup within each depth. A collision can admit an extra state
// but can never reject a reachable one. The smaller sets tighten shallow
// root bounds. Only the depth-seven set is queried inside the DFS.
const NEAR_DEPTH = 7;
const PHASE1_SLICE_STRIDE = 2187 * 2048;

// Zero is reserved for an empty bucket in the BFS's visited set.
function phase1StateKey(sl, tw, fl) {
  return sl * PHASE1_SLICE_STRIDE + tw * 2048 + fl + 1;
}

function phase1StateHash(key) {
  return key ^ (key >>> 16);
}

function buildPhase1Reachability() {
  const reachable = [5, 7, 10, 13, 17, 20, 24, 26]
    .map((bits) => new Uint32Array(1 << (bits - 5)));
  const keys = new Uint32Array(1 << 21);
  // Only states in layers 0 through 6 need to be expanded.
  const queue = new Uint32Array(keys.length);
  let end = 0;

  function enqueue(key, hash) {
    const mask = keys.length - 1;
    let slot = hash & mask;
    while (keys[slot] !== 0) {
      if (keys[slot] === key) return false;
      slot = (slot + 1) & mask;
    }
    keys[slot] = key;
    queue[end++] = key;
    return true;
  }

  function mark(hash, depth) {
    for (let d = depth; d <= NEAR_DEPTH; d++) {
      const layer = reachable[d];
      layer[(hash >>> 5) & (layer.length - 1)] |= 1 << (hash & 31);
    }
  }

  const solved = phase1StateKey(SOLVED_SLICE, 0, 0);
  enqueue(solved, phase1StateHash(solved));
  mark(phase1StateHash(solved), 0);

  for (let head = 0, depth = 1; depth <= NEAR_DEPTH; depth++) {
    const layerEnd = end;
    for (; head < layerEnd; head++) {
      const state = queue[head] - 1;
      const sliceRow = Math.floor(state / PHASE1_SLICE_STRIDE) * ALL_MOVES;
      const twistRow = ((state >>> 11) % 2187) * ALL_MOVES;
      const flipRow = (state & 2047) * ALL_MOVES;
      for (let move = 0; move < ALL_MOVES; move++) {
        const key = phase1StateKey(sliceMove[sliceRow + move],
          twistMove[twistRow + move], flipMove[flipRow + move]);
        const hash = phase1StateHash(key);
        if (depth === NEAR_DEPTH || enqueue(key, hash)) mark(hash, depth);
      }
    }
  }

  return reachable;
}

const phase1Reachable = buildPhase1Reachability();

function phase1CanReach(layer, hash) {
  return (layer[(hash >>> 5) & (layer.length - 1)] & (1 << (hash & 31))) !== 0;
}

// Combined phase-2 pruning tables (slice permutation x corner / UD-edge
// permutation): the strong phase-2 heuristic. A failed phase-2 attempt is far
// cheaper with these than with the three single coordinates alone.
const sliceCornerPrun = bfsPair(spMove2, cpMove2, P2.length, 40320, 0);
const sliceEdgePrun = bfsPair(spMove2, epMove2, P2.length, 40320, 0);

// Each phase-1 distance changes by at most one under a turn. For a tight
// bound, the move must decrease the distance. With one spare turn, it may
// also leave the distance unchanged. Cache these decisions by coordinate so
// the search can intersect the masks before descending into any child.
function phase1Masks(firstMove, secondMove, secondSize, pruning) {
  const decrease = new Uint32Array(pruning.length);
  const increase = new Uint32Array(pruning.length);
  const nextFirst = Int32Array.from(firstMove, (value) => value * secondSize);
  const firstSize = firstMove.length / ALL_MOVES;
  for (let first = 0; first < firstSize; first++) {
    for (let second = 0; second < secondSize; second++) {
      const index = first * secondSize + second;
      const distance = pruning[index];
      let down = 0;
      let up = 0;
      for (let m = 0; m < ALL_MOVES; m++) {
        const child = nextFirst[first * ALL_MOVES + m] + secondMove[second * ALL_MOVES + m];
        const next = pruning[child];
        if (next < distance) down |= 1 << m;
        if (next > distance) up |= 1 << m;
      }
      decrease[index] = down | (distance << ALL_MOVES);
      increase[index] = up;
    }
  }
  return { decrease, increase };
}

const sliceTwistMasks = phase1Masks(sliceMove, twistMove, 2187, sliceTwistPrun);
const sliceFlipMasks = phase1Masks(sliceMove, flipMove, 2048, sliceFlipPrun);

// ---------------------------------------------------------------------------
// Search. Each visited DFS node costs one unit. Masks reject infeasible
// phase-1 children before visiting them. Deepen by total length to get an
// initial solution. After a solution of length L, each candidate gets one
// phase-2 DFS under the shared bound L - 1. A finished candidate never needs
// to be revisited because any later bound is tighter still.
// ---------------------------------------------------------------------------
const MAX_LENGTH = 22;
const ABORT = Symbol('node-budget-exceeded');
let totalNodes = 0;

class Search {
  constructor(allowance) {
    this.remaining = allowance;
    this.best = null;
    this.bestLength = MAX_LENGTH + 1;
    this.path = new Int8Array(MAX_LENGTH);
    this.cachedPath = new Int8Array(MAX_LENGTH);
    this.corners = Array.from({ length: MAX_LENGTH + 1 }, () => new Uint8Array(8));
    this.edges = Array.from({ length: MAX_LENGTH + 1 }, () => new Uint8Array(12));
  }

  phase2(cp, ep, sp, depth, last) {
    if (this.remaining === 0) throw ABORT;
    this.remaining--;
    if (cp === 0 && ep === 0 && sp === 0) {
      this.best = Array.from(this.path.subarray(0, depth));
      if (this.root.tail !== NO_MOVE) {
        const tail = this.root.tail;
        if (MOVE_FACE[last] === MOVE_FACE[tail]) {
          const power = ((last % 3) + (tail % 3) + 2) % 4;
          this.best.pop();
          if (power !== 0) this.best.push(MOVE_FACE[tail] * 3 + power - 1);
        } else {
          this.best.push(tail);
        }
      }
      this.bestLength = this.best.length;
      this.bestRoot = this.root;
      return;
    }
    let moves = NEXT_P2_MASK[last];
    const cornerRow = cp * 10;
    const edgeRow = ep * 10;
    const sliceRow = sp * 10;
    while (moves !== 0) {
      const suffixLimit = this.bestLength - depth - this.tailCost - 2;
      if (suffixLimit < 0) return;
      const bit = moves & -moves;
      moves ^= bit;
      const k = 31 - Math.clz32(bit);
      const nextSlice = spMove2[sliceRow + k];
      const nextCorner = cpMove2[cornerRow + k];
      const pruneRow = nextSlice * 40320;
      if (sliceCornerPrun[pruneRow + nextCorner] > suffixLimit) continue;
      const nextEdge = epMove2[edgeRow + k];
      if (sliceEdgePrun[pruneRow + nextEdge] > suffixLimit) continue;
      const move = P2[k];
      this.path[depth] = move;
      this.phase2(nextCorner, nextEdge, nextSlice, depth + 1, move);
    }
  }

  startPhase2(depth, last) {
    // Rebuild permutations only for subgroup candidates, reusing the prefix
    // they share with the previous candidate on this root.
    let i = 0;
    while (i < depth && this.cachedPath[i] === this.path[i]) i++;
    for (; i < depth; i++) {
      const move = this.path[i];
      const { cp, ep } = CUBE_MOVES[move];
      this.cachedPath[i] = move;
      const corners = this.corners[i];
      const edges = this.edges[i];
      const nextCorners = this.corners[i + 1];
      const nextEdges = this.edges[i + 1];
      for (let j = 0; j < 8; j++) nextCorners[j] = corners[cp[j]];
      for (let j = 0; j < 12; j++) nextEdges[j] = edges[ep[j]];
    }
    if (depth < MAX_LENGTH) this.cachedPath[depth] = -1;
    const sp = permRank(this.edges[depth], 8, 4);
    const cp = permRank(this.corners[depth], 0, 8);
    const prefixLength = depth + this.tailCost;
    const suffixLimit = this.bestLength - prefixLength - 1;
    const cornerBound = sliceCornerPrun[sp * 40320 + cp];
    if (cornerBound > suffixLimit) return;
    const ep = permRank(this.edges[depth], 0, 8);
    const edgeBound = sliceEdgePrun[sp * 40320 + ep];
    if (edgeBound > suffixLimit) return;
    if (!this.best) {
      const lower = prefixLength + Math.max(cornerBound, edgeBound);
      for (let target = lower; target < MAX_LENGTH; target++) {
        this.bestLength = target + 1;
        this.phase2(cp, ep, sp, depth, last);
        if (this.best) return;
      }
      this.bestLength = MAX_LENGTH + 1;
    }
    this.phase2(cp, ep, sp, depth, last);
  }

  phase1(depth, togo, tw, fl, sl, last) {
    if (this.remaining === 0) throw ABORT;
    this.remaining--;
    if (depth + togo + this.tailCost >= this.bestLength) return;
    const twistFlipBound = twistFlipPrun[tw * 2048 + fl];
    if (twistFlipBound > togo) return;
    if (togo === 0) {
      this.startPhase2(depth, last);
      return;
    }
    const twIndex = sl * 2187 + tw;
    const flIndex = sl * 2048 + fl;
    let moves = NEXT_MASK[last];
    const twistData = sliceTwistMasks.decrease[twIndex];
    const twistSlack = togo - (twistData >>> ALL_MOVES);
    if (twistSlack === 0) moves &= twistData;
    if (twistSlack === 1) moves &= ~sliceTwistMasks.increase[twIndex];
    const flipData = sliceFlipMasks.decrease[flIndex];
    const flipSlack = togo - (flipData >>> ALL_MOVES);
    if (flipSlack === 0) moves &= flipData;
    if (flipSlack === 1) moves &= ~sliceFlipMasks.increase[flIndex];

    // A subgroup move at the end belongs in phase 2. The remaining possible
    // last moves are side-face quarter turns. A same-face phase-2 half turn
    // merges into the other quarter turn, which this loop already visits.
    if (togo === 1) moves &= OUTSIDE_P2_MASK;
    const twistRow = tw * ALL_MOVES;
    const flipRow = fl * ALL_MOVES;
    const sliceRow = sl * ALL_MOVES;
    // Apply the reverse-BFS filter when a child has seven turns left.
    if (togo === NEAR_DEPTH + 1) {
      const reachable = phase1Reachable[NEAR_DEPTH];
      for (let candidates = moves; candidates !== 0; candidates &= candidates - 1) {
        const bit = candidates & -candidates;
        const move = 31 - Math.clz32(bit);
        const key = phase1StateKey(sliceMove[sliceRow + move],
          twistMove[twistRow + move], flipMove[flipRow + move]);
        if (!phase1CanReach(reachable, phase1StateHash(key))) moves ^= bit;
      }
    }
    // A turn can increase the bound by at most one. With two spare turns,
    // every child fits within the one-fewer turn available to it.
    const childTogo = togo - 1;
    const checkTwistFlip = twistFlipBound >= childTogo;
    while (moves !== 0) {
      const bit = moves & -moves;
      moves ^= bit;
      const move = 31 - Math.clz32(bit);
      const nextTwist = twistMove[twistRow + move];
      const nextFlip = flipMove[flipRow + move];
      if (checkTwistFlip && twistFlipPrun[nextTwist * 2048 + nextFlip] > childTogo) continue;
      this.path[depth] = move;
      this.phase1(depth + 1, childTogo, nextTwist, nextFlip, sliceMove[sliceRow + move], move);
    }
  }

  run(roots) {
    const minDepth = Math.min(...roots.map(({ bound, delay }) => bound + delay));
    // Interleave all orientations, directions, and tails. Give the unshifted
    // roots a two-level head start because there are fewer of them.
    for (let level = minDepth; level <= this.bestLength; level++) {
      for (const root of roots) {
        const depth = level - root.delay;
        if (root.bound > depth || depth + root.tailCost >= this.bestLength) continue;
        this.root = root;
        this.tailCost = root.tailCost;
        this.corners[0].set(root.state.cp);
        this.edges[0].set(root.state.ep);
        this.cachedPath.fill(-1);
        this.phase1(0, depth, root.tw, root.fl, root.sl, NO_MOVE);
      }
    }
  }
}

export function nodesUsed() {
  return totalNodes;
}

export function solveCube(facelets, allowance) {
  const roots = [];
  let moveBack = MOVE_FACE.map((_, move) => move);
  for (let axis = 0; axis < 3; axis++) {
    const state = parseFacelets(facelets);
    for (const inverted of [false, true]) {
      const original = inverted ? invertState(state) : state;
      for (const tail of TAIL_CHOICES) {
        const root = tail === NO_MOVE ? original : prependTurn(original, tail);
        const tw = twistCoord(root.co);
        const fl = flipCoord(root.eo);
        const sl = sliceCoord(root.ep);
        let bound = Math.max(sliceTwistPrun[sl * 2187 + tw], sliceFlipPrun[sl * 2048 + fl],
          twistFlipPrun[tw * 2048 + fl]);
        const hash = phase1StateHash(phase1StateKey(sl, tw, fl));
        while (bound <= NEAR_DEPTH && !phase1CanReach(phase1Reachable[bound], hash)) bound++;
        const tailCost = Number(tail !== NO_MOVE);
        roots.push({ state: root, tw, fl, sl, bound, moveBack, inverted, tail, tailCost,
          delay: 2 * tailCost });
      }
    }
    facelets = rotateFacelets(facelets);
    moveBack = moveBack.map((_, move) => {
      const previousFace = AXIS_ROTATIONS.face.indexOf(MOVE_FACE[move]);
      return moveBack[previousFace * 3 + (move % 3)];
    });
  }
  roots.sort((a, b) => a.delay - b.delay);
  const search = new Search(allowance);
  try {
    search.run(roots);
  } catch (error) {
    if (error !== ABORT) throw error;
  }
  const nodes = allowance - search.remaining;
  totalNodes += nodes;
  if (!search.best) return null;
  const { moveBack: originalMoves, inverted } = search.bestRoot;
  const moves = inverted ? search.best.reverse().map((move) => originalMoves[INVERSE_MOVE[move]])
    : search.best.map((move) => originalMoves[move]);
  return { moves, nodes };
}

// Debug exports (not used by the entry itself).
export const DEBUG = {
  twistCoord, flipCoord, sliceCoord, twistMove, flipMove, sliceMove,
  twistPrun, flipPrun, slicePrun, sliceTwistPrun, sliceFlipPrun,
  cornerPrun, edgePrun, slicePermPrun, SOLVED_SLICE,
  cpMove2, epMove2, spMove2, CUBE_MOVES, P2,
};
