// Near-optimal 3x3x3 solver: Kociemba two-phase search run exhaustively under a shrinking length bound, over the six
// views of each cube (3 axis rotations x inverse). Deterministic: effort is counted in search nodes, never the clock.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const f9 = (face: string, n: number) => 9 * FACES.indexOf(face) + n - 1;
const CF = [[f9('U', 9), f9('R', 1), f9('F', 3)], [f9('U', 7), f9('F', 1), f9('L', 3)], [f9('U', 1), f9('L', 1), f9('B', 3)], [f9('U', 3), f9('B', 1), f9('R', 3)],
  [f9('D', 3), f9('F', 9), f9('R', 7)], [f9('D', 1), f9('L', 9), f9('F', 7)], [f9('D', 7), f9('B', 9), f9('L', 7)], [f9('D', 9), f9('R', 9), f9('B', 7)]];
const EF = [[f9('U', 6), f9('R', 2)], [f9('U', 8), f9('F', 2)], [f9('U', 4), f9('L', 2)], [f9('U', 2), f9('B', 2)], [f9('D', 6), f9('R', 8)], [f9('D', 2), f9('F', 8)],
  [f9('D', 4), f9('L', 8)], [f9('D', 8), f9('B', 8)], [f9('F', 6), f9('R', 4)], [f9('F', 4), f9('L', 6)], [f9('B', 6), f9('L', 4)], [f9('B', 4), f9('R', 6)]];
const CC = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EC = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Face turns U R F D L B as cubie moves (same model as the checker): new[to] = old[m.p[to]], orientation + m.o[to].
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
type Cubie = { cp: number[]; co: number[]; ep: number[]; eo: number[] };
const mul = (a: Cubie, b: Cubie): Cubie => {
  const r: Cubie = { cp: [], co: [], ep: [], eo: [] };
  for (let t = 0; t < 8; t++) { r.cp[t] = a.cp[b.cp[t]]; r.co[t] = (a.co[b.cp[t]] + b.co[t]) % 3; }
  for (let t = 0; t < 12; t++) { r.ep[t] = a.ep[b.ep[t]]; r.eo[t] = (a.eo[b.ep[t]] + b.eo[t]) % 2; }
  return r;
};
const ID: Cubie = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: new Array(8).fill(0), ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: new Array(12).fill(0) };
const MOVES: Cubie[] = []; // 18 moves: face*3 + (0 quarter, 1 half, 2 counter-quarter)
for (let f = 0; f < 6; f++) { let c = ID; for (let k = 0; k < 3; k++) { c = mul(c, BASIC[f]); MOVES.push(c); } }
const MCP = new Uint8Array(18 * 8), MEP = new Uint8Array(18 * 12);
for (let m = 0; m < 18; m++) { for (let i = 0; i < 8; i++) MCP[m * 8 + i] = MOVES[m].cp[i]; for (let i = 0; i < 12; i++) MEP[m * 12 + i] = MOVES[m].ep[i]; }
const moveName = (m: number) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

function fromFacelets(s: string): Cubie | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  const c: Cubie = { cp: [], co: [], ep: [], eo: [] };
  const seen = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let o = 0;
    while (o < 3 && s[CF[i][o]] !== 'U' && s[CF[i][o]] !== 'D') o++;
    if (o === 3) return null;
    const j = CC.findIndex((cc) => cc[0] === s[CF[i][o]] && cc[1] === s[CF[i][(o + 1) % 3]] && cc[2] === s[CF[i][(o + 2) % 3]]);
    if (j < 0 || seen.has(j)) return null;
    seen.add(j); c.cp[i] = j; c.co[i] = o;
  }
  seen.clear();
  for (let i = 0; i < 12; i++) {
    const a = s[EF[i][0]], b = s[EF[i][1]];
    let j = EC.findIndex((e) => e[0] === a && e[1] === b), o = 0;
    if (j < 0) { j = EC.findIndex((e) => e[0] === b && e[1] === a); o = 1; }
    if (j < 0 || seen.has(j)) return null;
    seen.add(j); c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}
const invert = (c: Cubie): Cubie => {
  const r: Cubie = { cp: [], co: [], ep: [], eo: [] };
  for (let i = 0; i < 8; i++) { r.cp[c.cp[i]] = i; r.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { r.ep[c.ep[i]] = i; r.eo[c.ep[i]] = c.eo[i]; }
  return r;
};

// ---- whole-cube rotation (about the URF-DBL diagonal) acting on facelet strings: U->R->F->U, D->L->B->D ----
const FACE_ROT = [1, 2, 0, 4, 5, 3]; // face index -> rotated face index
const faceletPos = (f: number, i: number, j: number) => [[j - 1, 1, i - 1], [1, 1 - i, 1 - j], [j - 1, 1 - i, 1], [j - 1, -1, 1 - i], [-1, 1 - i, j - 1], [1 - j, 1 - i, -1]][f];
const ROT_PERM: number[] = []; // facelet p -> facelet index it lands on
{
  const key = (f: number, p: number[]) => `${f}:${p.join(',')}`;
  const where = new Map<string, number>();
  for (let f = 0; f < 6; f++) for (let k = 0; k < 9; k++) where.set(key(f, faceletPos(f, (k / 3) | 0, k % 3)), 9 * f + k);
  for (let f = 0; f < 6; f++) for (let k = 0; k < 9; k++) {
    const [x, y, z] = faceletPos(f, (k / 3) | 0, k % 3);
    ROT_PERM[9 * f + k] = where.get(key(FACE_ROT[f], [y, z, x]))!;
  }
}
const rotateFacelets = (s: string) => { const t: string[] = []; for (let p = 0; p < 54; p++) t[ROT_PERM[p]] = FACES[FACE_ROT[FACES.indexOf(s[p])]]; return t.join(''); };

// ---- coordinates ----
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function rankPerm(a: ArrayLike<number>, n: number, off: number): number {
  let r = 0;
  for (let i = 0; i < n - 1; i++) { let c = 0; for (let j = i + 1; j < n; j++) if (a[j + off] < a[i + off]) c++; r += c * FACT[n - 1 - i]; }
  return r;
}
function unrankPerm(r: number, n: number, out: number[]): void {
  const pool: number[] = [];
  for (let i = 0; i < n; i++) pool.push(i);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const c = (r / f) | 0; r -= c * f; out[i] = pool.splice(c, 1)[0]; }
}
// UD-slice positions: which 4 of the 12 edge positions hold the slice edges (FR FL BL BR = 8..11): 495 combinations.
const MASK_OF: number[] = [], IDX_OF = new Int16Array(4096).fill(-1);
for (let mk = 0; mk < 4096; mk++) { let b = 0; for (let i = 0; i < 12; i++) b += (mk >> i) & 1; if (b === 4) { IDX_OF[mk] = MASK_OF.length; MASK_OF.push(mk); } }
const SLICE_SOLVED = IDX_OF[0xf00];

const TWM = new Uint16Array(2187 * 18), FLM = new Uint16Array(2048 * 18), SLM = new Uint16Array(495 * 18);
for (let x = 0; x < 2187; x++) {
  const co = [0, 0, 0, 0, 0, 0, 0, 0]; let s = x, sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = s % 3; s = (s / 3) | 0; sum += co[i]; }
  co[7] = (3 - (sum % 3)) % 3;
  for (let m = 0; m < 18; m++) { let r = 0, p = 1; for (let t = 0; t < 7; t++) { r += ((co[MOVES[m].cp[t]] + MOVES[m].co[t]) % 3) * p; p *= 3; } TWM[x * 18 + m] = r; }
}
for (let x = 0; x < 2048; x++) {
  const eo: number[] = []; let sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = (x >> i) & 1; sum += eo[i]; }
  eo[11] = sum & 1;
  for (let m = 0; m < 18; m++) { let r = 0; for (let t = 0; t < 11; t++) r |= ((eo[MOVES[m].ep[t]] ^ MOVES[m].eo[t]) & 1) << t; FLM[x * 18 + m] = r; }
}
for (let x = 0; x < 495; x++) for (let m = 0; m < 18; m++) {
  let mk = 0;
  for (let t = 0; t < 12; t++) if ((MASK_OF[x] >> MOVES[m].ep[t]) & 1) mk |= 1 << t;
  SLM[x * 18 + m] = IDX_OF[mk];
}
// Phase 2 (moves of <U,D,R2,F2,L2,B2>): corner permutation, UD-edge permutation (positions 0..7), slice-edge permutation.
const HM = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];
const CM = new Uint16Array(40320 * 10), UM = new Uint16Array(40320 * 10), SM = new Uint8Array(24 * 10);
{
  const a: number[] = [], b: number[] = [];
  for (let x = 0; x < 40320; x++) {
    unrankPerm(x, 8, a);
    for (let j = 0; j < 10; j++) {
      const m = HM[j]; for (let t = 0; t < 8; t++) b[t] = a[MOVES[m].cp[t]];
      CM[x * 10 + j] = rankPerm(b, 8, 0);
      for (let t = 0; t < 8; t++) b[t] = a[MOVES[m].ep[t]];
      UM[x * 10 + j] = rankPerm(b, 8, 0);
    }
  }
  for (let x = 0; x < 24; x++) {
    unrankPerm(x, 4, a);
    for (let j = 0; j < 10; j++) { const m = HM[j]; for (let t = 0; t < 4; t++) b[t] = a[MOVES[m].ep[t + 8] - 8]; SM[x * 10 + j] = rankPerm(b, 4, 0); }
  }
}
// Pruning tables: exact distance of a coordinate pair to solved (BFS); the heuristic is the max of two tables.
function bfs(na: number, nb: number, ma: Uint16Array | Uint8Array, mb: Uint16Array | Uint8Array, nm: number, startA: number, startB: number): Uint8Array {
  const d = new Uint8Array(na * nb).fill(255);
  let cur: number[] = [startA * nb + startB]; d[cur[0]] = 0;
  for (let dep = 0; cur.length; dep++) {
    const nxt: number[] = [];
    for (const s of cur) {
      const a = (s / nb) | 0, b = s - a * nb;
      for (let m = 0; m < nm; m++) { const t = ma[a * nm + m] * nb + mb[b * nm + m]; if (d[t] === 255) { d[t] = dep + 1; nxt.push(t); } }
    }
    cur = nxt;
  }
  return d;
}
const P1A = bfs(2187, 495, TWM, SLM, 18, 0, SLICE_SOLVED);
const P1B = bfs(2048, 495, FLM, SLM, 18, 0, SLICE_SOLVED);
const P1C = bfs(2187, 2048, TWM, FLM, 18, 0, 0);
const P2A = bfs(40320, 24, CM, SM, 10, 0, 0);
const P2B = bfs(40320, 24, UM, SM, 10, 0, 0);


// Exact phase-1 distance for every (twist, flip, slice) within D_NEAR moves of the goal, in an open-addressing hash.
const D_NEAR = 7;
const FBITS = [0, 0, 0, 19, 21, 23, 25, 28];
const FILT: Uint32Array[] = FBITS.map((b) => new Uint32Array(b ? 1 << (b - 5) : 1));
{ // the exact table lives only in this block, so it can be freed once the filters are built
const HBITS = 25, HMASK = (1 << HBITS) - 1;
const EMPTY = 0xffffffff, HK = new Uint32Array(1 << HBITS).fill(EMPTY), HV = new Uint8Array(1 << HBITS);
const hslot = (k: number) => Math.imul(k, -1640531535) >>> (32 - HBITS);
{
  const enc = (t: number, f: number, s: number) => (t * 2048 + f) * 495 + s;
  const ins = (k: number, d: number) => { let i = hslot(k); for (;;) { const q = HK[i]; if (q === k) return false; if (q === EMPTY) { HK[i] = k; HV[i] = d; return true; } i = (i + 1) & HMASK; } };
  ins(enc(0, 0, SLICE_SOLVED), 0);
  for (let d = 0; d < D_NEAR; d++) { // each layer is found by scanning the table for entries of depth d
    for (let i = 0; i <= HMASK; i++) {
      if (HV[i] !== d || HK[i] === EMPTY) continue;
      const k = HK[i], sl = k % 495, t = (k - sl) / 495, fl = t & 2047, tw = t >> 11;
      for (let m = 0; m < 18; m++) ins(enc(TWM[tw * 18 + m], FLM[fl * 18 + m], SLM[sl * 18 + m]), d + 1);
    }
  }
}

// Compact per-depth filters of the table (bit set <=> some state with distance <= r hashes there): one cache line per test.
for (let i = 0; i <= HMASK; i++) {
  if (HK[i] === EMPTY) continue;
  const d = HV[i];
  for (let r = Math.max(d, 3); r <= D_NEAR; r++) { const h = Math.imul(HK[i], -1640531535) >>> (32 - FBITS[r]); FILT[r][h >>> 5] |= 1 << (h & 31); }
}
}
// ---- search ----
const SKIP = new Uint8Array(7 * 18); // SKIP[lastFace(0..5, 6 = none)*18 + m]: same face, or opposite face already done in the other order
for (let lf = 0; lf < 7; lf++) for (let m = 0; m < 18; m++) { const fc = (m / 3) | 0; SKIP[lf * 18 + m] = lf < 6 && (fc === lf || fc + 3 === lf) ? 1 : 0; }
const IS_H = new Uint8Array(18); for (const m of HM) IS_H[m] = 1;
const HF = HM.map((m) => (m / 3) | 0);

let nodes = 0, maxNodes = 0, aborted = false, curL = 0;
let rootTw = 0, rootFl = 0, rootSl = 0;
const rootCp = new Uint8Array(8), rootEp = new Uint8Array(12);
const p1 = new Int8Array(40), p2 = new Int8Array(40), solMoves: number[] = [];
const sa = new Uint8Array(8), sb = new Uint8Array(8), ea = new Uint8Array(12), eb = new Uint8Array(12);

function dfs2(c: number, u: number, s: number, rem: number, lf: number, depth: number): boolean {
  if (rem === 0) return c === 0 && u === 0 && s === 0;
  if (++nodes > maxNodes) { aborted = true; return false; }
  const r1 = rem - 1;
  for (let j = 0; j < 10; j++) {
    if (SKIP[lf * 18 + HM[j]]) continue;
    const nc = CM[c * 10 + j], ns = SM[s * 10 + j], nu = UM[u * 10 + j];
    if (P2A[nc * 24 + ns] > r1 || P2B[nu * 24 + ns] > r1) continue;
    p2[depth] = HM[j];
    if (dfs2(nc, nu, ns, r1, HF[j], depth + 1)) return true;
    if (aborted) return false;
  }
  return false;
}
let p2calls = 0, p2pass = 0;
function startPhase2(d1: number): boolean {
  p2calls++;
  let cp = sa, cpo = sb, ep = ea, epo = eb;
  cp.set(rootCp); ep.set(rootEp);
  for (let k = 0; k < d1; k++) {
    const m = p1[k];
    for (let t = 0; t < 8; t++) cpo[t] = cp[MCP[m * 8 + t]];
    for (let t = 0; t < 12; t++) epo[t] = ep[MEP[m * 12 + t]];
    let q: Uint8Array = cp; cp = cpo; cpo = q; q = ep; ep = epo; epo = q;
  }
  const c = rankPerm(cp, 8, 0), u = rankPerm(ep, 8, 0), s = rankPerm(ep, 4, 8); // slice edges 8..11 rank by relative order
  const h = Math.max(P2A[c * 24 + s], P2B[u * 24 + s]);
  const maxD2 = curL - d1;
  if (h <= maxD2) p2pass++;
  const lf = d1 > 0 ? (p1[d1 - 1] / 3) | 0 : 6;
  for (let d2 = h; d2 <= maxD2; d2++) {
    if (dfs2(c, u, s, d2, lf, 0)) {
      solMoves.length = 0;
      for (let k = 0; k < d1; k++) solMoves.push(p1[k]);
      for (let k = 0; k < d2; k++) solMoves.push(p2[k]);
      return true;
    }
    if (aborted) return false;
  }
  return false;
}
function dfs1(tw: number, fl: number, sl: number, rem: number, lf: number, depth: number): boolean {
  if (rem === 0) {
    if (tw !== 0 || fl !== 0 || sl !== SLICE_SOLVED) return false;
    if (depth > 0 && IS_H[p1[depth - 1]]) return false; // would have been found with a shorter phase 1
    return startPhase2(depth);
  }
  if (++nodes > maxNodes) { aborted = true; return false; }
  const r1 = rem - 1;
  for (let m = 0; m < 18; m++) {
    if (SKIP[lf * 18 + m]) continue;
    const nt = TWM[tw * 18 + m], ns = SLM[sl * 18 + m];
    if (P1A[nt * 495 + ns] > r1) continue;
    const nf = FLM[fl * 18 + m];
    if (P1B[nf * 495 + ns] > r1 || P1C[nt * 2048 + nf] > r1) continue;
    if (r1 <= 7 && r1 >= 3) { const h = Math.imul((nt * 2048 + nf) * 495 + ns, -1640531535) >>> (32 - FBITS[r1]); if (((FILT[r1][h >>> 5] >>> (h & 31)) & 1) === 0) continue; }
    p1[depth] = m;
    if (dfs1(nt, nf, ns, r1, (m / 3) | 0, depth + 1)) return true;
    if (aborted) return false;
  }
  return false;
}
function toCoords(c: Cubie) {
  let tw = 0, fl = 0, mk = 0;
  for (let i = 6; i >= 0; i--) tw = tw * 3 + c.co[i];
  for (let i = 10; i >= 0; i--) fl = fl * 2 + c.eo[i];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) mk |= 1 << i;
  rootCp.set(c.cp); rootEp.set(c.ep);
  rootTw = tw; rootFl = fl; rootSl = IDX_OF[mk];
}
/** Shortest-first search for a solution of at most L moves; null when none within `budget` nodes. */
function search(c: Cubie, L: number, budget: number): number[] | null {
  toCoords(c);
  curL = L; maxNodes = nodes + budget; aborted = false;
  for (let d1 = Math.max(P1A[rootTw * 495 + rootSl], P1B[rootFl * 495 + rootSl]); d1 <= L; d1++) {
    const n0 = nodes, c0 = p2calls, q0 = p2pass;
    const ok = dfs1(rootTw, rootFl, rootSl, d1, 6, 0);
    if (process.env.BENCH_DEBUG) console.error(`L=${L} d1=${d1} nodes=${nodes - n0} p1sols=${p2calls - c0} p2pass=${p2pass - q0}`);
    if (ok) return solMoves.slice();
    if (aborted) return null;
  }
  return null;
}

// ---- views of a cube: rotation r (0..2) and inverse flag ----
const invMoves = (ms: number[]) => ms.slice().reverse().map((m) => ((m / 3) | 0) * 3 + (2 - (m % 3)));
const unrot = (ms: number[], r: number) => ms.map((m) => { let f = (m / 3) | 0; for (let k = 0; k < (3 - r) % 3; k++) f = FACE_ROT[f]; return f * 3 + (m % 3); });
const replaySolves = (c: Cubie, ms: number[]) => { let x = c; for (const m of ms) x = mul(x, MOVES[m]); return x.cp.every((v, i) => v === i && x.co[i] === 0) && x.ep.every((v, i) => v === i && x.eo[i] === 0); };

const TOTAL_NODES = 18e6; // total search nodes for the whole set: about 24 s on the dev machine, 60 s allowed
const GOOD_ENOUGH = 14; // par is never below 14, so no shorter answer scores more

function solveCube(facelets: string, budget: number): { moves: number[]; used: number } {
  const start = nodes;
  const root = fromFacelets(facelets);
  if (!root) return { moves: [], used: 0 };
  const views: Cubie[] = [];
  let s = facelets;
  for (let r = 0; r < 3; r++, s = rotateFacelets(s)) { const c = fromFacelets(s)!; views.push(c, invert(c)); }
  const back = (v: number, ms: number[]) => unrot(v & 1 ? invMoves(ms) : ms, v >> 1);
  let best: number[] | null = null;
  let first: number[] | null = null;
  for (const L of [20, 22, 24, 30]) { first = search(views[0], L, Infinity); if (first) break; }
  if (first) best = back(0, first);
  let bud = 4000;
  while (best && best.length > GOOD_ENOUGH && nodes - start < budget) {
    for (let v = 0; v < 6 && best.length > GOOD_ENOUGH; v++) {
      const left = budget - (nodes - start);
      if (left <= 0) break;
      const sol = search(views[v], best.length - 1, Math.min(bud, left));
      if (sol) { const cand = back(v, sol); if (cand.length < best.length && replaySolves(root, cand)) best = cand; }
    }
    bud *= 2;
  }
  return { moves: best && replaySolves(root, best) ? best : [], used: nodes - start };
}

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input', O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const ids = readdirSync(I).sort();
let pool = TOTAL_NODES;
ids.forEach((id, k) => {
  const text = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const { moves, used } = solveCube(text, Math.floor(pool / (ids.length - k)));
  pool -= used;
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
  if (process.env.BENCH_LOG) console.error(id, moves.length, used);
});
