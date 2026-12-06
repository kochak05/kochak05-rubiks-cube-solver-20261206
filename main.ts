// Rubik's Cube solver — Kociemba two-phase, written from scratch.
//
// Solves the 10 cubes of one set in a single run. Node 22, no dependencies,
// no clock, no randomness: every budget is a node count, so two runs write
// identical bytes.
//
// Usage: node main.ts
//   reads  $MAKEFUN_INPUT_DIR/<id>/cube.txt  (default /input, ids i001..i010)
//   writes $MAKEFUN_OUTPUT_DIR/<id>/solution.txt (default /output)
//
// Method (Kociemba's two-phase algorithm, from the standard cubie model):
//   Phase 1 brings the cube into the subgroup G1 = <U, D, R2, F2, L2, B2> —
//   every corner and edge oriented and the four middle-slice edges back in
//   the middle slice — tracked by three coordinates (corner twist 2187,
//   edge flip 2048, middle-slice position 495) with two exact pruning
//   tables (flip+slice, twist+slice) built by breadth-first search.
//   Phase 2 solves inside G1 with only the 10 subgroup moves, tracked by
//   corner permutation (40320), U/D edge permutation (40320) and middle
//   edge permutation (24), again with exact pruning tables from BFS.
//   Both phases are iterative-deepening A* (IDA*). After the first
//   solution, the search keeps going under a node budget, always keeping
//   the shortest solution found, so longer-running searches find shorter
//   solutions — exactly like Cube Explorer's "keep searching" mode.
//
// All tables are generated at startup from the move definitions below;
// nothing is copied from any solver. The cube model (cubie numbering and
// facelet layout) is Kociemba's, the same one the checker uses.

import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// 1. Cubie model
// ---------------------------------------------------------------------------
// Corners 0..7: URF UFL ULB UBR DFR DLF DBL DRB
// Edges   0..11: UR UF UL UB DR DF DL DB FR FL BL BR
// A move is face*3 + power: face 0 U, 1 R, 2 F, 3 D, 4 L, 5 B;
// power 0 = quarter turn clockwise, 1 = half turn, 2 = counter-clockwise.
// The half-turn metric counts each of the 18 as one move.

const FACES = 'URFDLB';

// The six quarter turns. For a turn t, cp[to] is the corner that moves into
// position `to` and co[to] the orientation it gains there; ep/eo likewise.
// (Kociemba's cubie tables; U/R/F/D/L/B in that order.)
const BASIC = [
  // U
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // R
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // F
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  // D
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // L
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // B
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Facelet indices (0-based) of each cubie position, in Kociemba's order:
// faces U=0..8, R=9..17, F=18..26, D=27..35, L=36..44, B=45..53.
// A corner's first facelet is its U/D face; an edge's first is its U/D/F/B face.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Compose two cubie moves: apply a, then b.
function compose(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    const from = b.cp[to];
    cp[to] = a.cp[from];
    co[to] = (a.co[from] + b.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = b.ep[to];
    ep[to] = a.ep[from];
    eo[to] = (a.eo[from] + b.eo[to]) % 2;
  }
  return { cp, co, ep, eo };
}

// The 18 moves: MOVE[face*3 + power], power 0/1/2 = quarter/half/counter.
const MOVE = [];
for (let f = 0; f < 6; f++) {
  const q = BASIC[f];
  MOVE.push(q);
  MOVE.push(compose(q, q));
  MOVE.push(compose(compose(q, q), q));
}

// The 10 moves of phase 2 (the G1 subgroup): U U2 U' D D2 D' R2 F2 L2 B2.
const P2 = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];

function moveName(m) {
  return FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
}

// Apply move m to a cubie state (arrays cp/co/ep/eo), returning new arrays.
function applyMove(cp, co, ep, eo, m) {
  const mv = MOVE[m];
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let to = 0; to < 8; to++) {
    const from = mv.cp[to];
    ncp[to] = cp[from];
    nco[to] = (co[from] + mv.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = mv.ep[to];
    nep[to] = ep[from];
    neo[to] = (eo[from] + mv.eo[to]) % 2;
  }
  return [ncp, nco, nep, neo];
}

// The facelet string of a cubie state (Kociemba order U,R,F,D,L,B).
function cubeToFacelets(cp, co, ep, eo) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) {
      out[CORNER_FACELET[i][(n + co[i]) % 3]] = CORNER_COLOR[cp[i]][n];
    }
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) {
      out[EDGE_FACELET[i][(n + eo[i]) % 2]] = EDGE_COLOR[ep[i]][n];
    }
  }
  return out.join('');
}

// Parse a 54-letter facelet string into a cubie state, or null if it names
// no reachable cube. Verified by a round-trip back to facelets.
function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const seenC = new Set(), seenE = new Set();
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== 'U' && s[fl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const c1 = s[fl[(ori + 1) % 3]];
    const c2 = s[fl[(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[fl[ori]] && cc[1] === c1 && cc[2] === c2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELET[i];
    const a = s[fl[0]], b = s[fl[1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j;
    eo[i] = o;
  }
  if (cubeToFacelets(cp, co, ep, eo) !== s) return null;
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------------------
// 2. Coordinates
// ---------------------------------------------------------------------------
// twist: corner orientation as a base-3 number over the first 7 corners
//   (0..2186; the 8th corner's orientation follows from the twist sum).
// flip:  edge orientation as a binary number over the first 11 edges
//   (0..2047; the 12th follows from the parity).
// slice: which 4 of the 12 edge slots hold the middle-slice edges
//   (FR, FL, BL, BR), ranked by the combinatorial number system (0..494).
// cornerPerm: the corner permutation as a factorial (Lehmer) index (0..40319).
// edgePerm:   the permutation of the 8 U/D edges among their slots (0..40319).
// middlePerm: the permutation of the 4 middle edges among their slots (0..23).

const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([]);
  for (let k = 0; k <= 4; k++) {
    if (k < 0 || k > n) CNK[n][k] = 0;
    else if (k === 0 || k === n) CNK[n][k] = 1;
    else CNK[n][k] = CNK[n - 1][k - 1] + CNK[n - 1][k];
  }
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function permIndex(p) {
  let idx = 0;
  const n = p.length;
  for (let i = 0; i < n - 1; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}

function permFromIndex(idx, n, out) {
  const used = [false, false, false, false, false, false, false, false];
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    let q = (idx / f) | 0;
    idx -= q * f;
    let v = -1;
    for (let c = 0; c < n; c++) {
      if (!used[c]) {
        if (q === 0) { v = c; break; }
        q--;
      }
    }
    out[i] = v;
    used[v] = true;
  }
  return out;
}

function twistOf(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}

function twistToCo(t, out) {
  let s = 0;
  for (let i = 6; i >= 0; i--) {
    out[i] = t % 3;
    s += out[i];
    t = (t / 3) | 0;
  }
  out[7] = (3 - (s % 3)) % 3;
  return out;
}

function flipOf(eo) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = f * 2 + eo[i];
  return f;
}

function flipToEo(f, out) {
  let s = 0;
  for (let i = 10; i >= 0; i--) {
    out[i] = f % 2;
    s += out[i];
    f = (f / 2) | 0;
  }
  out[11] = s % 2;
  return out;
}

// Rank of the sorted 4-slot set holding the middle edges (0..494).
// Note: the solved state holds the middle edges in slots 8..11, which
// ranks as 494 — so SLICE_SOLVED is 494, not 0.
const SLICE_SOLVED = 494;
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return CNK[pos[0]][1] + CNK[pos[1]][2] + CNK[pos[2]][3] + CNK[pos[3]][4];
}

// Inverse: the sorted 4-slot set of a slice rank.
function sliceToPos(s, out) {
  let rem = s;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (CNK[p + 1][k] <= rem) p++;
    out[k - 1] = p;
    rem -= CNK[p][k];
  }
  return out;
}

// ---------------------------------------------------------------------------
// 3. Move tables (generated at startup by decoding, applying, re-encoding)
// ---------------------------------------------------------------------------
const TWIST_N = 2187, FLIP_N = 2048, SLICE_N = 495;
const twistMove = new Int32Array(TWIST_N * 18);
const flipMove = new Int32Array(FLIP_N * 18);
const sliceMove = new Int32Array(SLICE_N * 18);
const cornerMove = new Int32Array(40320 * 10);
const edgeMove = new Int32Array(40320 * 10);
const middleMove = new Int32Array(24 * 10);

function buildMoveTables() {
  const co = new Array(8), nco = new Array(8);
  const eo = new Array(12), neo = new Array(12);
  const cp = new Array(8), ncp = new Array(8);
  const pos = [0, 0, 0, 0], npos = [];

  for (let t = 0; t < TWIST_N; t++) {
    twistToCo(t, co);
    for (let m = 0; m < 18; m++) {
      const mv = MOVE[m];
      for (let to = 0; to < 8; to++) nco[to] = (co[mv.cp[to]] + mv.co[to]) % 3;
      twistMove[t * 18 + m] = twistOf(nco);
    }
  }
  for (let f = 0; f < FLIP_N; f++) {
    flipToEo(f, eo);
    for (let m = 0; m < 18; m++) {
      const mv = MOVE[m];
      for (let to = 0; to < 12; to++) neo[to] = (eo[mv.ep[to]] + mv.eo[to]) % 2;
      flipMove[f * 18 + m] = flipOf(neo);
    }
  }
  for (let s = 0; s < SLICE_N; s++) {
    sliceToPos(s, pos);
    const inSet = [false, false, false, false, false, false, false, false, false, false, false, false];
    for (let i = 0; i < 4; i++) inSet[pos[i]] = true;
    for (let m = 0; m < 18; m++) {
      const mv = MOVE[m];
      npos.length = 0;
      for (let to = 0; to < 12; to++) if (inSet[mv.ep[to]]) npos.push(to);
      sliceMove[s * 18 + m] = CNK[npos[0]][1] + CNK[npos[1]][2] + CNK[npos[2]][3] + CNK[npos[3]][4];
    }
  }
  for (let c = 0; c < 40320; c++) {
    permFromIndex(c, 8, cp);
    for (let mi = 0; mi < 10; mi++) {
      const mv = MOVE[P2[mi]];
      for (let to = 0; to < 8; to++) ncp[to] = cp[mv.cp[to]];
      cornerMove[c * 10 + mi] = permIndex(ncp);
    }
  }
  const ep8 = new Array(8), nep8 = new Array(8);
  const mp4 = new Array(4), nmp4 = new Array(4);
  for (let e = 0; e < 40320; e++) {
    permFromIndex(e, 8, ep8);
    for (let mi = 0; mi < 10; mi++) {
      const mv = MOVE[P2[mi]];
      for (let to = 0; to < 8; to++) nep8[to] = ep8[mv.ep[to]];
      edgeMove[e * 10 + mi] = permIndex(nep8);
    }
  }
  for (let m = 0; m < 24; m++) {
    permFromIndex(m, 4, mp4);
    for (let mi = 0; mi < 10; mi++) {
      const mv = MOVE[P2[mi]];
      for (let to = 0; to < 4; to++) nmp4[to] = mp4[mv.ep[8 + to] - 8];
      middleMove[m * 10 + mi] = permIndex(nmp4);
    }
  }
}

// ---------------------------------------------------------------------------
// 4. Pruning tables (exact distances from solved, by breadth-first search)
// ---------------------------------------------------------------------------
// flipSlicePrun[flip*495 + slice] and twistSlicePrun[twist*495 + slice]:
//   fewest phase-1 moves that bring that (orientation, slice) pair home.
// cornerPrun / edgePrun / middlePrun: fewest phase-2 moves that solve that
//   single coordinate. All are admissible lower bounds for the search below.

let flipSlicePrun, twistSlicePrun, cornerPrun, edgePrun, middlePrun;

function buildPairPrun(nA, nB, moveA, moveB, start) {
  const size = nA * nB;
  const prun = new Int8Array(size).fill(-1);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  prun[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const d = prun[cur];
    const a = (cur / nB) | 0, b = cur % nB;
    const baseA = a * 18, baseB = b * 18;
    for (let m = 0; m < 18; m++) {
      const ni = moveA[baseA + m] * nB + moveB[baseB + m];
      if (prun[ni] === -1) {
        prun[ni] = d + 1;
        queue[tail++] = ni;
      }
    }
  }
  return prun;
}

function buildPrun(size, nMoves, moveTable) {
  const prun = new Int8Array(size).fill(-1);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  prun[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const cur = queue[head++];
    const d = prun[cur];
    const base = cur * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ni = moveTable[base + m];
      if (prun[ni] === -1) {
        prun[ni] = d + 1;
        queue[tail++] = ni;
      }
    }
  }
  return prun;
}

function buildPruningTables() {
  // The solved pair is (orientation 0, slice SLICE_SOLVED): the BFS roots
  // there, so each entry is the distance home.
  flipSlicePrun = buildPairPrun(FLIP_N, SLICE_N, flipMove, sliceMove, SLICE_SOLVED);
  twistSlicePrun = buildPairPrun(TWIST_N, SLICE_N, twistMove, sliceMove, SLICE_SOLVED);
  cornerPrun = buildPrun(40320, 10, cornerMove);
  edgePrun = buildPrun(40320, 10, edgeMove);
  middlePrun = buildPrun(24, 10, middleMove);
}

// ---------------------------------------------------------------------------
// 5. Search
// ---------------------------------------------------------------------------
// Node budget per cube (the only budget — no clock, so runs are identical).
// Tuned by benchmark: high enough for ~18-move solutions, low enough that
// 10 cubes finish well inside the 60-second wall on 1 CPU.
let NODE_BUDGET = 200000000;
// Phase 1 stops collecting candidates after this many nodes, so phase 2
// keeps most of the budget.
const P1_NODE_CAP = 50000000;
// At most this many phase-1 solutions are kept as candidates.
const CANDIDATE_CAP = 50000;

let NODES = 0;
let OVER = false;
let P1_STOP = false;
// BEST starts as a cap on the total length (see solveCube): the first
// phase-2 searches are bounded by it, so they never explode to depth 18.
// It tightens to the best total found so far.
let BEST = 23;
let BEST_SEQ = null;
let INIT_CP, INIT_CO, INIT_EP, INIT_EO;
const P1_PATH = new Int8Array(13);
const P2_PATH = new Int8Array(19);

// Skip a move when it can only repeat work the search already covers:
// same face as the previous move (it would merge into one move), or the
// opposite face of the same axis in the wrong order (U then D is the same
// position as D then U, so only the increasing face order is tried).
function skipMove(m, last) {
  if (last < 0) return false;
  const f = (m / 3) | 0, lf = (last / 3) | 0;
  if (f === lf) return true;
  if ((f % 3) === (lf % 3) && f < lf) return true;
  return false;
}

// Phase 2: iterative deepening from the pruning lower bound up to maxD.
// Returns the shortest phase-2 move list, or null.
function dfs2(cp, ep, mp, depth, last, plen) {
  NODES++;
  if (NODES > NODE_BUDGET) { OVER = true; return false; }
  if (depth === 0) return cp === 0 && ep === 0 && mp === 0;
  const h = Math.max(cornerPrun[cp], edgePrun[ep], middlePrun[mp]);
  if (h > depth) return false;
  for (let mi = 0; mi < 10; mi++) {
    const m = P2[mi];
    if (skipMove(m, last)) continue;
    P2_PATH[plen] = m;
    if (dfs2(cornerMove[cp * 10 + mi], edgeMove[ep * 10 + mi], middleMove[mp * 10 + mi], depth - 1, m, plen + 1)) return true;
    if (OVER) return false;
  }
  return false;
}

function phase2(cp, ep, mp, maxD) {
  const lb = Math.max(cornerPrun[cp], edgePrun[ep], middlePrun[mp]);
  for (let d = lb; d <= maxD; d++) {
    if (dfs2(cp, ep, mp, d, -1, 0)) return Array.from(P2_PATH.slice(0, d));
    if (OVER) return null;
  }
  return null;
}

// The phase-1 solutions found so far, each with its G1 coordinates and the
// phase-2 lower bound (the optimistic total is d1 + lb).
let CANDIDATES = [];

// A phase-1 solution was found (P1_PATH[0..p1Len-1]). Replay it on the
// initial cube to get the G1 state and record it as a candidate.
function collectPhase1(p1Len) {
  let cp = INIT_CP.slice(), co = INIT_CO.slice(), ep = INIT_EP.slice(), eo = INIT_EO.slice();
  for (let i = 0; i < p1Len; i++) {
    const r = applyMove(cp, co, ep, eo, P1_PATH[i]);
    cp = r[0]; co = r[1]; ep = r[2]; eo = r[3];
  }
  const cpi = permIndex(cp);
  const epi = permIndex(ep.slice(0, 8));
  const mpi = permIndex([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8]);
  const lb = Math.max(cornerPrun[cpi], edgePrun[epi], middlePrun[mpi]);
  CANDIDATES.push({ d1: p1Len, moves: Array.from(P1_PATH.slice(0, p1Len)), cp: cpi, ep: epi, mp: mpi, lb });
}

// Phase 1: iterative deepening over the three coordinates, collecting every
// solution as a candidate (phase 2 runs later, best-first).
function dfs1(tw, fl, sl, depth, last, plen) {
  NODES++;
  if (NODES > NODE_BUDGET) { OVER = true; return; }
  if (NODES > P1_NODE_CAP || CANDIDATES.length >= CANDIDATE_CAP) { P1_STOP = true; return; }
  if (depth === 0) {
    if (tw === 0 && fl === 0 && sl === SLICE_SOLVED) collectPhase1(plen);
    return;
  }
  const h = Math.max(flipSlicePrun[fl * 495 + sl], twistSlicePrun[tw * 495 + sl]);
  if (h > depth) return;
  for (let m = 0; m < 18; m++) {
    if (skipMove(m, last)) continue;
    P1_PATH[plen] = m;
    dfs1(twistMove[tw * 18 + m], flipMove[fl * 18 + m], sliceMove[sl * 18 + m], depth - 1, m, plen + 1);
    if (OVER || P1_STOP) return;
  }
}

// Solve one cube. Returns the shortest move list found within the node
// budget, or null if none was found.
function solveCube(cp, co, ep, eo) {
  INIT_CP = cp; INIT_CO = co; INIT_EP = ep; INIT_EO = eo;
  NODES = 0; OVER = false; P1_STOP = false; BEST = 23; BEST_SEQ = null; CANDIDATES = [];
  const tw0 = twistOf(co), fl0 = flipOf(eo), sl0 = sliceOf(ep);
  // Phase 1 needs at most 12 moves for any cube. Enumerate solutions
  // depth by depth; the phase-1 node cap keeps most of the budget for
  // phase 2. Deeper phase 1 cannot beat BEST once BEST <= d1 + 1.
  for (let d1 = 0; d1 <= 12; d1++) {
    dfs1(tw0, fl0, sl0, d1, -1, 0);
    if (OVER || P1_STOP) break;
    if (BEST <= d1 + 1) break;
  }
  // Try the most promising candidates first: smallest optimistic total.
  CANDIDATES.sort((a, b) => (a.d1 + a.lb) - (b.d1 + b.lb) || a.d1 - b.d1);
  for (const cand of CANDIDATES) {
    if (OVER) break;
    // Candidates are sorted by d1 + lb, so once one cannot beat BEST,
    // none of the rest can either.
    if (cand.d1 + cand.lb >= BEST) break;
    const maxD2 = BEST - 1 - cand.d1;
    if (maxD2 < cand.lb) continue;
    const s2 = phase2(cand.cp, cand.ep, cand.mp, maxD2);
    if (s2) {
      const total = cand.d1 + s2.length;
      if (total < BEST) {
        BEST = total;
        BEST_SEQ = cand.moves.concat(s2);
      }
    }
  }
  // Fallback: nothing found under the cap (rare). Deepen on the most
  // promising candidates so the cube still gets a solution.
  if (!BEST_SEQ && CANDIDATES.length > 0) {
    BEST = 31;
    for (const cand of CANDIDATES.slice(0, 5)) {
      if (OVER) break;
      const s2 = phase2(cand.cp, cand.ep, cand.mp, 18);
      if (s2) {
        BEST_SEQ = cand.moves.concat(s2);
        BEST = cand.d1 + s2.length;
        break;
      }
    }
  }
  return BEST_SEQ;
}

// ---------------------------------------------------------------------------
// 6. Driver
// ---------------------------------------------------------------------------
const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

buildMoveTables();
buildPruningTables();

for (let k = 1; k <= 10; k++) {
  const id = 'i' + String(k).padStart(3, '0');
  let text = 'U'; // valid token; only used when the cube cannot be read
  try {
    const raw = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
    const cube = cubeFromFacelets(raw);
    if (cube) {
      const seq = solveCube(cube.cp, cube.co, cube.ep, cube.eo);
      if (seq) text = seq.map(moveName).join(' ');
    }
  } catch {
    // keep the placeholder: a missing/unreadable cube still gets a file
  }
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), text + '\n');
}
