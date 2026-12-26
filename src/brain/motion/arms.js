// Ways for an arm to get from one posture to another. Every generator returns a list of postures; timing.js then drives it as fast as the motors allow.
// They know the robot's own body and the points its cameras measured. Nothing about tasks, rooms or things.
import { BODY } from '../grasp.js';
import { Limb, names, pack, unpack } from './limbs.js';
import { clamp, rotationError, solve } from '../math.js';

const len = a => Math.hypot(...a), mixR = (A, B, k) => { const e = rotationError(B, A), t = Math.hypot(...e); if (t < 1e-6) return B; const c = [0, 1, 2].reduce((s, i) => s + A[i] * B[i] + A[3 + i] * B[3 + i] + A[6 + i] * B[6 + i], 0), a = Math.acos(clamp((c - 1) / 2, -1, 1)) * k, [x, y, z] = e.map(v => v / t), S = Math.sin(a), C = Math.cos(a), T = 1 - C, Q = [T * x * x + C, T * x * y - S * z, T * x * z + S * y, T * x * y + S * z, T * y * y + C, T * y * z - S * x, T * x * z - S * y, T * y * z + S * x, T * z * z + C]; return [0, 1, 2].flatMap(i => [0, 1, 2].map(j => Q[3 * i] * A[j] + Q[3 * i + 1] * A[3 + j] + Q[3 * i + 2] * A[6 + j])); };
/** Everything a generator may need for one stretch of arm motion. */
export class Stretch {
  constructor(arm, side, { hand = [], others = [], without = [], clear = .05, level = false, field = undefined } = {}) {
    Object.assign(this, { arm, side, others, clear, level }); this.limb = (arm.limbs_ ??= {})[side] ??= new Limb(arm, side); this.limb.stand(arm.base(), arm.zero, hand); this.D = names(side); this.lo = this.D.map(n => n === 'LIFT' ? 0 : n === 'Yaw_Joint' ? 0 : arm.J[n].lo + .03); this.hi = this.D.map(n => n === 'LIFT' ? .42 : n === 'Yaw_Joint' ? .75 : arm.J[n].hi - .03);
    this.own = Math.max(0, clear - .015); /* it knows its own body exactly: that needs less distance than what the cameras measured */ this.fast = others.filter(o => o.stays); others = others.filter(o => !o.stays); this.others = this.limb.bodyward(others, pack(side, arm.cmd)); this.V = this.D.map(n => arm.limit(n).v); this.field = field !== undefined ? field : arm.space?.field(arm.base(), without) ?? null;
  }
  /** Room of every ball of the arm at posture v: to what the cameras saw, and to the other arm. */
  rooms(v, g = null) {
    const L = this.limb; L.pose(v); const T = L.F[L.trunk], E = T.R; return L.balls.map((b, i) => { const x = L.ball(b), d = g ? [0, 0, 0] : null; let r = this.field ? this.field(...x, d) - b.r : 9, self = false;
      if (this.others.length) { const u = x[0] - T.P[0], w = x[1] - T.P[1], z = x[2] - T.P[2], X = E[0] * u + E[3] * w + E[6] * z, Y = E[1] * u + E[4] * w + E[7] * z, Z = E[2] * u + E[5] * w + E[8] * z; let near = r - this.own, o = null; for (const e of this.others) { const l = Math.sqrt((X - e.p[0]) ** 2 + (Y - e.p[1]) ** 2 + (Z - e.p[2]) ** 2) - e.r - b.r; if (l < near) { near = l; o = e; } } if (o) { r = near + this.own; self = true; if (g) { const e = [X - o.p[0], Y - o.p[1], Z - o.p[2]], l = len(e) || 1e-6; for (let k = 0; k < 3; k++) d[k] = (E[3 * k] * e[0] + E[3 * k + 1] * e[1] + E[3 * k + 2] * e[2]) / l; } } }
      for (const e of this.fast) { const u = x[0] - e.p[0], w = x[1] - e.p[1], z = x[2] - e.p[2], l = Math.sqrt(u * u + w * w + z * z), k = l - e.r - b.r + this.clear - this.own - .015; if (k < r) { r = k; self = false; if (g) { d[0] = u / l; d[1] = w / l; d[2] = z / l; } } }
      if (g) { g[i] = d; d.self = self; } return r; });
  }
  /** Room asked for along the way: less near both ends, where the hand has to be close to things. */
  wanted(a, b, m, n) { const A = this.rooms(a), hA = this.limb.hand.p, B = this.rooms(b), hB = this.limb.hand.p, L = Math.max(.02, len(hA.map((v, i) => v - hB[i]))); return k => A.map((r, i) => Math.min(m, Math.min(r, m) + 1.2 * L * k / n, Math.min(B[i], m) + 1.2 * L * (1 - k / n))); }
  /** Smallest room minus what was asked for, over a whole way. */
  spare(Q) { if (!this.field && !this.others.length && !this.fast.length) return 9; const n = Q.length - 1, w = this.wanted(Q[0], Q[n], this.clear, n), step = Math.max(1, n / 40 | 0); let s = 9; for (let k = step; k < n; k += step) { const W = w(k); this.rooms(Q[k]).forEach((r, i) => { s = Math.min(s, r - W[i]); }); } return s; }
  /** Smallest room between this arm and the rest of the robot, the other hand's load included, over a whole way. */
  apart(Q) { if (!this.others.length && !this.fast.length) return 9; const f = this.field; this.field = null; let s = 9; try { for (let k = 0; k < Q.length; k += Math.max(1, Q.length / 24 | 0)) s = Math.min(s, ...this.rooms(Q[k])); s = Math.min(s, ...this.rooms(Q[Q.length - 1])); } finally { this.field = f; } return s; }
  /**
   * How unlike a relaxed human arm a posture is; 0 is best. People let the elbow hang below the line from shoulder to hand and a little outward,
   * keep it under the shoulder, bend the wrist little, stay away from the ends of their joints and do not twist the body for a near thing.
   */
  strain(v) {
    const L = this.limb, H = L.pose(v), S = L.F[L.upper].P, E = L.F[L.elbow].P, W = L.F[L.wrist].P, T = L.F[L.trunk].R, m = this.side === 'left' ? 1 : -1, u = W.map((x, i) => x - S[i]), l = len(u) || 1e-6, a = u.map(x => x / l), e = E.map((x, i) => x - S[i]), k = e[0] * a[0] + e[1] * a[1] + e[2] * a[2], o = e.map((x, i) => x - k * a[i]), w = len(o);
    const out = [m * T[1], m * T[4], m * T[7]], want = [out[0] * .4, out[1] * .4, out[2] * .4 - 1], along = want[0] * a[0] + want[1] * a[1] + want[2] * a[2], d = want.map((x, i) => x - along * a[i]), n = len(d) || 1e-6;
    let s = 1.2 * Math.min(1, w / .1) * (1 - (o[0] * d[0] + o[1] * d[1] + o[2] * d[2]) / (w * n + 1e-6)) + 12 * Math.max(0, E[2] - S[2] + .04) ** 2 / .01 * .1;
    for (let c = 3; c < 10; c++) { const x = Math.abs((v[c] - (this.lo[c] + this.hi[c]) / 2) / ((this.hi[c] - this.lo[c]) / 2)); s += 6 * Math.max(0, x - .7) ** 2; }
    return s + .1 * v[7] ** 2 + .3 * (v[8] ** 2 + v[9] ** 2) + .5 * v[1] ** 2 + v[2] ** 2;
  }
  /** Same hand, better arm: swing the elbow (and body) until the posture is relaxed and keeps clear of the other arm and of what the cameras saw. */
  relax(v, p, R, rounds = 12) {
    const fixed = this.limb.fixed, cost = x => { let s = this.strain(x); this.rooms(x).forEach((r, i) => { const near = i < fixed ? .02 : .03, h = near - r; if (h > 0 && (i < fixed || this.nearSelf(i))) s += 400 * h * h + 4 * h; }); return s; };
    let best = cost(v), step = .5; for (let n = 0; n < rounds && step > .03; n++) { const g = v.map((_, c) => { if (c < 3 && this.still) return 0; const x = [...v]; x[c] += .02; return (cost(x) - best) / .02; }), l = Math.max(.3, len(g)), lead = v.map((x, c) => clamp(x - g[c] / l * step * (c ? 4 : .4), this.lo[c], this.hi[c])), q = follow(this, v, p, R, lead); if (this.still && q) for (let c = 0; c < 3; c++) if (Math.abs(q[c] - v[c]) > .02) { step /= 2; } if (!q) { step /= 2; continue; } const h = this.limb.pose(q); if (len(h.p.map((x, i) => x - p[i])) > .002 || len(rotationError(R, h.R)) > .03) { step /= 2; continue; } const c = cost(q); if (c < best - 1e-3) { v = q; best = c; step *= 1.2; } else step /= 2; }
    return { v, cost: best };
  }
  /** Is ball i closer to the robot itself than to anything the cameras saw? */
  nearSelf() { return this.others.length + this.fast.length > 0; }
  /** Largest tilt away from the turn that leads straight from the first to the last posture. */
  tilt(Q) { this.limb.pose(Q[0]); const A = this.limb.hand.R; this.limb.pose(Q[Q.length - 1]); const B = this.limb.hand.R; let t = 0; for (let k = 1; k < Q.length - 1; k += Math.max(1, Q.length / 12 | 0)) { this.limb.pose(Q[k]); t = Math.max(t, len(rotationError(mixR(A, B, k / (Q.length - 1)), this.limb.hand.R))); } return t; }
}
/** Fill in between a few postures, evenly fine: no motor and no hand moves far from one row to the next. */
export function fine(S, Q, pinned = null) {
  const out = [Q[0]]; for (let i = 1; i < Q.length; i++) { S.limb.pose(Q[i - 1]); const a = S.limb.hand.p; S.limb.pose(Q[i]); const d = len(S.limb.hand.p.map((v, k) => v - a[k])), n = Math.max(2, Math.ceil(Math.max(d / .008, ...Q[i].map((v, k) => Math.abs(v - Q[i - 1][k]) / (k ? .03 : .004))))); for (let k = 1; k <= n; k++) out.push(Q[i].map((v, c) => Q[i - 1][c] + (v - Q[i - 1][c]) * k / n)); pinned?.push(out.length - 1); } return out;
}
/** A soft curve through a few postures. */
const curve = (P, n) => { const m = P.length - 1, out = []; for (let i = 0; i <= n; i++) { const u = i / n * m, k = Math.min(m - 1, u | 0), t = u - k, a = P[Math.max(0, k - 1)], b = P[k], c = P[k + 1], d = P[Math.min(m, k + 2)]; out.push(b.map((_, j) => .5 * (2 * b[j] + (c[j] - a[j]) * t + (2 * a[j] - 5 * b[j] + 4 * c[j] - d[j]) * t * t + (3 * b[j] - a[j] - 3 * c[j] + d[j]) * t * t * t))); } return out; };

/** Straight in the motors: the quickest way when nothing stands in it. */
export const direct = (S, a, b) => [a, b];
/** Hand on a straight line in space, turning evenly. For the last bit towards a thing, and for level loads. */
export function line(S, a, b) {
  const L = S.limb, A = { ...L.pose(a) }, B = { ...L.pose(b) }, n = Math.max(2, Math.ceil(Math.max(len(A.p.map((v, i) => v - B.p[i])) / .02, len(rotationError(B.R, A.R)) / .1))), out = [a]; let v = a;
  for (let k = 1; k < n; k++) { const p = A.p.map((x, i) => x + (B.p[i] - x) * k / n), R = mixR(A.R, B.R, k / n), lead = a.map((x, i) => x + (b[i] - x) * k / n); v = follow(S, v.map((x, i) => x + (lead[i] - x) * .5), p, R, lead); if (!v) return null; out.push(v); } out.push(b); return out;
}
/** Posture closest to `lead` whose hand is at p, R. */
function follow(S, v, p, R, lead) {
  const L = S.limb, w = S.V.map(x => x * x), J = [...Array(6)].map(() => new Float64Array(10)); v = [...v];
  for (let it = 0; it < 12; it++) { const h = L.pose(v), r = rotationError(R, h.R), e = [...p.map((x, i) => x - h.p[i]), ...r.map(x => .25 * x)]; if (it && Math.hypot(e[0], e[1], e[2]) < 2e-4 && Math.hypot(...r) < 2e-3) return v; if (it === 11) return Math.hypot(e[0], e[1], e[2]) < .004 ? v : null;
    for (let i = 0; i < 3; i++) L.along(h.p, L.last, [+(i === 0), +(i === 1), +(i === 2)], J[i]); for (let c = 0; c < 10; c++) { const s = L.spin(c); for (let i = 0; i < 3; i++) J[3 + i][c] = .25 * s[i]; }
    const pull = v.map((x, c) => .15 * (lead[c] - x)), A = J.map((a, i) => J.map((b, k) => a.reduce((s, x, c) => s + x * b[c] * w[c], i === k ? 1e-4 : 0))), y = solve(A, e.map((x, i) => x - J[i].reduce((s, j, c) => s + j * pull[c], 0)));
    for (let c = 0; c < 10; c++) v[c] = clamp(v[c] + clamp(pull[c] + w[c] * J.reduce((s, j, i) => s + j[c] * y[i], 0), -.3, .3), S.lo[c], S.hi[c]); }
  return v;
}
/** Bend a way until it is short, soft and keeps its distance: every posture on it is improved at once (Gauss-Newton on the whole way). */
export function optimal(S, a, b, seed = [a, b], { rounds = 14, soft = 1 } = {}) {
  const n = 18, L = S.limb, X = curve(seed, n + 1), D = 10, N = n * D, W = S.V.map(v => 1 / v), want = S.wanted(a, b, S.clear + .01, n + 1), bw = 3 * D; L.pose(a); const RA = L.hand.R; L.pose(b); const RB = L.hand.R; let damp = .02, last = Infinity;
  const cost = () => { let s = 0; for (let k = 0; k <= n; k++) for (let c = 0; c < D; c++) s += (W[c] * (X[k + 1][c] - X[k][c])) ** 2 * .6 * n; for (let k = 1; k <= n; k++) { for (let c = 0; c < D; c++) s += soft * (W[c] * (X[k - 1][c] - 2 * X[k][c] + X[k + 1][c])) ** 2 * n * n * .06; const Z = want(k); S.rooms(X[k]).forEach((r, i) => { const h = Z[i] - r; if (h > 0) s += 900 * h * h; }); if (S.level) s += 2 * rotationError(mixR(RA, RB, k / (n + 1)), L.hand.R).reduce((q, v) => q + v * v, 0); } return s; };
  last = cost();
  for (let it = 0; it < rounds; it++) {
    const H = new Float64Array(N * (bw + 1)), G = new Float64Array(N), add = (i, j, v) => { if (j > i) return; H[i * (bw + 1) + i - j] += v; };
    for (let k = 0; k <= n; k++) for (let c = 0; c < D; c++) { const w = W[c] ** 2 * .6 * n, d = X[k + 1][c] - X[k][c], i = (k - 1) * D + c, j = k * D + c; if (k > 0) { G[i] -= w * d; add(i, i, w); } if (k < n) { G[j] += w * d; add(j, j, w); } if (k > 0 && k < n) add(j, i, -w); }
    for (let k = 1; k <= n; k++) { for (let c = 0; c < D; c++) { const w = soft * W[c] ** 2 * n * n * .06, r = X[k - 1][c] - 2 * X[k][c] + X[k + 1][c], T = [[k - 1, 1], [k, -2], [k + 1, 1]].filter(e => e[0] > 0 && e[0] <= n); for (const [p, u] of T) { G[(p - 1) * D + c] += w * u * r; for (const [q, v] of T) add((p - 1) * D + c, (q - 1) * D + c, w * u * v); } }
      const Z = want(k), g = [], room = S.rooms(X[k], g), J = new Float64Array(D), o = (k - 1) * D; room.forEach((r, i) => { const h = Z[i] - r; if (h <= 0) return; const l = len(g[i]); if (l < 1e-6) return; L.along(L.ball(L.balls[i]), L.balls[i].i, g[i].map(v => v / l), J); if (g[i].self) J[0] = J[1] = J[2] = 0; /* its own body moves along with waist and lift */ for (let c = 0; c < D; c++) { G[o + c] -= 900 * h * J[c]; for (let e = 0; e <= c; e++) add(o + c, o + e, 900 * J[c] * J[e]); } });
      if (S.level) { const e = rotationError(mixR(RA, RB, k / (n + 1)), L.hand.R), s = [...Array(D).keys()].map(c => L.spin(c)); for (let c = 0; c < D; c++) { G[o + c] -= 2 * (e[0] * s[c][0] + e[1] * s[c][1] + e[2] * s[c][2]); for (let d = 0; d <= c; d++) add(o + c, o + d, 2 * (s[c][0] * s[d][0] + s[c][1] * s[d][1] + s[c][2] * s[d][2])); } } }
    const old = X.map(x => [...x]); let ok = false;
    for (let t = 0; t < 4 && !ok; t++) { const F = Float64Array.from(H), y = Float64Array.from(G, v => -v); for (let i = 0; i < N; i++) F[i * (bw + 1)] += damp * (1 + W[i % D] ** 2 * n); // banded Cholesky
      const at = (i, j) => i * (bw + 1) + i - j; for (let i = 0; i < N; i++) for (let j = Math.max(0, i - bw); j <= i; j++) { let s = F[at(i, j)]; for (let k = Math.max(0, i - bw, j - bw); k < j; k++) s -= F[at(i, k)] * F[at(j, k)]; F[at(i, j)] = i === j ? Math.sqrt(Math.max(1e-12, s)) : s / F[at(j, j)]; }
      for (let i = 0; i < N; i++) { let s = y[i]; for (let k = Math.max(0, i - bw); k < i; k++) s -= F[at(i, k)] * y[k]; y[i] = s / F[at(i, i)]; } for (let i = N - 1; i >= 0; i--) { let s = y[i]; for (let k = i + 1; k <= Math.min(N - 1, i + bw); k++) s -= F[at(k, i)] * y[k]; y[i] = s / F[at(i, i)]; }
      for (let k = 1; k <= n; k++) for (let c = 0; c < D; c++) X[k][c] = clamp(old[k][c] + clamp(y[(k - 1) * D + c], -.35, .35), S.lo[c], S.hi[c]); const v = cost(); if (v < last) { ok = true; damp = Math.max(1e-4, damp / 4); const gain = last - v; last = v; if (gain < 1e-3 * v) it = rounds; } else { damp *= 8; for (let k = 1; k <= n; k++) X[k] = [...old[k]]; } }
    if (!ok) break;
  }
  return X;
}
/** Feel the way from both ends through free postures (two growing trees), then pull it short. Slower, but finds ways around large things. */
export function explore(S, a, b, { tries = 1500, seed = 1 } = {}) {
  let s = seed; const rnd = () => { s = (s * 1664525 + 1013904223) >>> 0; return s / 2 ** 32; }, W = S.V.map(v => 1 / v), dist = (p, q) => Math.sqrt(p.reduce((t, v, i) => t + (W[i] * (v - q[i])) ** 2, 0)), base = Math.min(.5 * S.clear, ...S.rooms(a), ...S.rooms(b)) - .002, free = v => Math.min(...S.rooms(v)) > base, step = .12;
  const clear = (p, q) => { const n = Math.ceil(dist(p, q) / .05); for (let i = 1; i <= n; i++) if (!free(p.map((v, k) => v + (q[k] - v) * i / n))) return false; return true; };
  if (clear(a, b)) return [a, b]; let T = [{ v: a, p: -1 }], U = [{ v: b, p: -1 }], turned = false; const lo = S.lo.map((v, i) => Math.max(v, Math.min(a[i], b[i]) - (i ? 1 : .2))), hi = S.hi.map((v, i) => Math.min(v, Math.max(a[i], b[i]) + (i ? 1 : .2)));
  const grow = (G, to) => { let k = 0, d = 1e9; G.forEach((n, i) => { const e = dist(n.v, to); if (e < d) { d = e; k = i; } }); for (let m = 0; m < 40; m++) { const u = Math.min(1, step / d), v = G[k].v.map((x, i) => x + (to[i] - x) * u); if (!free(v)) return m ? k : -1; G.push({ v, p: k }); k = G.length - 1; if (u === 1) return k; d = dist(v, to); } return k; };
  for (let t = 0; t < tries; t++) { const r = lo.map((v, i) => v + (hi[i] - v) * rnd()), i = grow(T, r); if (i >= 0) { const j = grow(U, T[i].v); if (j >= 0 && dist(U[j].v, T[i].v) < 1e-6) { let P = []; for (let k = i; k >= 0; k = T[k].p) P.unshift(T[k].v); for (let k = U[j].p; k >= 0; k = U[k].p) P.push(U[k].v); if (turned) P.reverse(); for (let m = 0; m < 80 && P.length > 2; m++) { const x = rnd() * (P.length - 2) | 0, y = x + 2 + (rnd() * (P.length - x - 2) | 0); if (clear(P[x], P[y])) P.splice(x + 1, y - x - 1); } return P; } } [T, U] = [U, T]; turned = !turned; }
  return null;
}
/** Postures to start the optimiser from: over, beside, and closer to the body. Offsets come from the arm's own reach. */
export function seeds(S, a, b) {
  const L = S.limb, A = { ...L.pose(a) }, B = { ...L.pose(b) }, u = S.arm.base().yaw, back = [-Math.cos(u), -Math.sin(u), 0], out = [Math.sin(u) * (S.side === 'left' ? -1 : 1), Math.cos(u) * (S.side === 'left' ? 1 : -1), 0], mid = a.map((v, i) => (v + b[i]) / 2), P = [];
  for (const o of [[0, 0, .14], [0, 0, .28], back.map(v => .16 * v), out.map(v => .16 * v), back.map((v, i) => .14 * v + [0, 0, .18][i])]) { const p = A.p.map((v, i) => (v + B.p[i]) / 2 + o[i]), v = follow(S, mid, p, mixR(A.R, B.R, .5), mid); if (v) P.push([a, v, b]); } return P;
}
export { pack, unpack };
