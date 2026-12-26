import { wrap } from './math.js';
/**
 * Where am I? Upright surfaces (furniture fronts, walls, frames) seen by the head camera, kept in height bands, and matched against each new view.
 * Built only from distances measured in the robot's own pictures. Loose things at worktop height are left out, because they get moved.
 */
const C = .04, N = 300, O = N / 2, FAR = .4, BANDS = [[.07, .45], [.45, .88], [1.18, 1.5], [1.5, 1.9], [1.9, 2.7]];
const band = z => BANDS.findIndex(b => z >= b[0] && z < b[1]);
export class Walls {
  constructor() { const all = T => BANDS.map(() => new T(N * N)); this.hit = all(Uint16Array); this.sx = all(Float32Array); this.sy = all(Float32Array); this.who = all(Int32Array); this.nx = all(Float32Array); this.ny = all(Float32Array); this.near = BANDS.map(() => new Float32Array(N * N).fill(FAR)); this.seen = 0; }
  clear() { for (const a of [this.hit, this.sx, this.sy]) for (const h of a) h.fill(0); this.seen = 0; return this; }
  /** V: points [x, y, z, ...] on upright surfaces, already in map coordinates. later: only surfaces not known yet are added, so that small errors never smear the known ones. o: far points from here are left out, they are less exact. */
  add(V, later = false, o = null) {
    const n = BANDS.map(() => new Map()); for (let i = 0; i < V.length; i += 3) { const b = band(V[i + 2]), x = Math.round(V[i] / C) + O, y = Math.round(V[i + 1] / C) + O; if (b < 0 || x < 3 || y < 3 || x >= N - 3 || y >= N - 3) continue; const k = y * N + x; if (later && this.near[b][k] < .075) continue; if (o && Math.hypot(V[i] - o.x, V[i + 1] - o.y) > 2.6) continue; const m = n[b].get(k); if (m) { m[0]++; m[1] += V[i]; m[2] += V[i + 1]; } else n[b].set(k, [1, V[i], V[i + 1]]); }
    n.forEach((m, b) => { for (const [k, c] of m) if (c[0] > 2 && this.hit[b][k] < 60000) { this.hit[b][k] += c[0]; this.sx[b][k] += c[1]; this.sy[b][k] += c[2]; } }); this.seen++; this.spread();
  }
  /** For every cell the nearest upright surface, by two sweeps; and for every surface cell the direction it faces. */
  spread() {
    const a = C, d = C * Math.SQRT2; this.hit.forEach((H, b) => {
      const D = this.near[b], W = this.who[b], X = this.sx[b], Y = this.sy[b], NX = this.nx[b], NY = this.ny[b]; let any = false;
      for (let i = 0; i < N * N; i++) if (H[i] > 4) { D[i] = 0; W[i] = i; any = true; let m = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0; const x0 = X[i] / H[i], y0 = Y[i] / H[i]; for (let v = -2; v <= 2; v++) for (let u = -2; u <= 2; u++) { const k = i + v * N + u, h = H[k]; if (!(h > 2)) continue; const w = Math.min(h, 40), p = X[k] / h - x0, q = Y[k] / h - y0; m += w; x += w * p; y += w * q; xx += w * p * p; xy += w * p * q; yy += w * q * q; } x /= m; y /= m; const t = .5 * Math.atan2(2 * (xy / m - x * y), xx / m - x * x - yy / m + y * y); NX[i] = -Math.sin(t); NY[i] = Math.cos(t); } else { D[i] = FAR; W[i] = -1; }
      if (!any) return; const see = (k, j, e) => { if (D[j] + e < D[k]) { D[k] = D[j] + e; W[k] = W[j]; } };
      for (let y = 1; y < N - 1; y++) for (let x = 1; x < N - 1; x++) { const k = y * N + x; see(k, k - 1, a); see(k, k - N, a); see(k, k - N - 1, d); see(k, k - N + 1, d); }
      for (let y = N - 2; y > 0; y--) for (let x = N - 2; x > 0; x--) { const k = y * N + x; see(k, k + 1, a); see(k, k + N, a); see(k, k + N + 1, d); see(k, k + N - 1, d); }
    });
  }
  /** Lay the points exactly onto the surfaces nearest to them, step by step; the wheels hold what the surfaces leave open (as along a plain wall). */
  settle(S, o, b, sd, sa) {
    let { x, y, yaw } = b; for (let t = 0; t < 14; t++) {
      const gate = Math.max(.07, .2 * .78 ** t), c = Math.cos(yaw), s = Math.sin(yaw), A = [1 / sd, 0, 0, 1 / sd, 0, 1 / sa], B = [-x / sd, -y / sd, -yaw / sa];
      for (const p of S) {
        const rx = p[0] * c - p[1] * s, ry = p[0] * s + p[1] * c, X = o.x + x + rx, Y = o.y + y + ry, i = Math.round(X / C) + O, j = Math.round(Y / C) + O; if (i < 0 || j < 0 || i >= N || j >= N) continue; const L = p[2], k = this.who[L][j * N + i]; if (k < 0 || this.near[L][j * N + i] >= FAR) continue; const h = this.hit[L][k], dx = X - this.sx[L][k] / h, dy = Y - this.sy[L][k] / h; if (dx * dx + dy * dy > gate * gate * 1.5) continue;
        const n0 = this.nx[L][k], n1 = this.ny[L][k], e = n0 * dx + n1 * dy; if (Math.abs(e) > gate) continue; const g = p[6], w = 1 / (g * g * (1 + (e / (2 * g)) ** 2)), n2 = -n0 * ry + n1 * rx; A[0] += w * n0 * n0; A[1] += w * n0 * n1; A[2] += w * n0 * n2; A[3] += w * n1 * n1; A[4] += w * n1 * n2; A[5] += w * n2 * n2; B[0] -= w * n0 * e; B[1] -= w * n1 * e; B[2] -= w * n2 * e; }
      const [a, f, g, q, r, u] = A, det = a * (q * u - r * r) - f * (f * u - r * g) + g * (f * r - q * g); if (!(Math.abs(det) > 1e-9)) break; const X = (B[0] * (q * u - r * r) - f * (B[1] * u - r * B[2]) + g * (B[1] * r - q * B[2])) / det, Y = (a * (B[1] * u - r * B[2]) - B[0] * (f * u - r * g) + g * (f * B[2] - B[1] * g)) / det, Z = (a * (q * B[2] - B[1] * r) - f * (f * B[2] - B[1] * g) + B[0] * (f * r - q * g)) / det;
      x += X; y += Y; yaw += Z; if (Math.abs(X) + Math.abs(Y) + Math.abs(Z) < 2e-4 && t > 8) break; }
    return { x, y, yaw };
  }
  /** Shift { x, y, yaw } that lays the new view onto the known surfaces, with the share of points that agree; null when unsure. */
  fit(V, o, reach = null, rolled = { d: 1, w: 3 }) {
    // never look further than the wheels can have miscounted since the last sure look
    reach ??= { d: Math.min(.35, .035 + .05 * rolled.d + .014 * rolled.w), a: Math.min(.2, .025 + .015 * rolled.d + .032 * rolled.w) };
    // the wheels are believed as long as the picture does not clearly say otherwise
    const sd = (.014 + .012 * rolled.d) ** 2, sa = (.012 + .008 * rolled.w) ** 2;
    // the two lenses measure far things less exactly: more tolerance with distance
    const Q = []; for (let i = 0; i < V.length; i += 3) { const b = band(V[i + 2]), u = V[i] - o.x, v = V[i + 1] - o.y, r = Math.hypot(u, v); if (b >= 0 && r < 4.2) Q.push([u, v, b, 1 / (1 + r * r / 4), 1 / (1 + .1 * r * r) ** 2, .045 + .008 * r * r, .015 + .005 * r * r]); } if (Q.length < 150) return null;
    const some = n => { const s = Math.max(1, Q.length / n), out = []; for (let i = 0; i < Q.length; i += s) out.push(Q[Math.floor(i)]); return out; }, few = some(350), many = some(1600);
    const score = (S, w, x, y, a, trust = .04) => { const c = Math.cos(a), s = Math.sin(a), q = 1 / (w * w); let v = 0, t = 0; for (const p of S) { const X = Math.round((o.x + x + p[0] * c - p[1] * s) / C) + O, Y = Math.round((o.y + y + p[0] * s + p[1] * c) / C) + O; t += p[3]; if (X < 0 || Y < 0 || X >= N || Y >= N) continue; const d = this.near[p[2]][Y * N + X]; v += p[3] * Math.exp(-d * d * q * p[4]); } return v / t - trust * (1 - Math.exp(-.5 * ((x * x + y * y) / sd + a * a / sa))) - .02 * (x * x + y * y) / (reach.d * reach.d); };
    const peaks = [], nd = Math.ceil(reach.d / .08), na = Math.ceil(reach.a / .04), lot = nd > 6 ? some(160) : few; for (let i = -na; i <= na; i++) for (let j = -nd; j <= nd; j++) for (let k = -nd; k <= nd; k++) { const a = i / na * reach.a, x = j / nd * reach.d, y = k / nd * reach.d; peaks.push({ x, y, yaw: a, v: score(lot, .11, x, y, a) }); }
    peaks.sort((p, q) => q.v - p.v); let best = null; const tops = [];
    for (const p of peaks.slice(0, nd > 6 ? 12 : 5)) { let b = { ...p, v: score(many, .06, p.x, p.y, p.yaw) }; b = this.settle(many, o, b, sd, sa); b.v = score(many, .045, b.x, b.y, b.yaw); tops.push(b); if (!best || b.v > best.v) best = b; }
    const rival = Math.max(-1, ...tops.filter(p => Math.hypot(p.x - best.x, p.y - best.y) > .07 || Math.abs(p.yaw - best.yaw) > .06).map(p => p.v)); // another place that fits about as well: cannot tell
    // judged only by points that fall near something known: a view may also show places never seen before
    const judge = c => { const k = Math.cos(c.yaw), q = Math.sin(c.yaw); let known = 0, good = 0, all = 0; for (const p of many) { const X = Math.round((o.x + c.x + p[0] * k - p[1] * q) / C) + O, Y = Math.round((o.y + c.y + p[0] * q + p[1] * k) / C) + O; all += p[3]; if (X < 0 || Y < 0 || X >= N || Y >= N) continue; const d = this.near[p[2]][Y * N + X]; if (d < .2) { known += p[3]; if (d < p[5]) good += p[3]; } } return { agree: known ? good / known : 0, known: known / all }; };
    const b = judge(best), was = judge({ x: 0, y: 0, yaw: 0 }), far = Math.hypot(best.x, best.y) / .08 + Math.abs(best.yaw) / .05; Object.assign(best, b, { before: was.agree * was.known, yaw: wrap(best.yaw) });
    // the further the wheels must have been wrong, the clearer the match has to be
    this.last = { ...best, was, far, rival }; if (best.v - rival < .025 || Math.hypot(best.x, best.y) > 1.3 * reach.d + .01 || Math.abs(best.yaw) > 1.3 * reach.a) return null; if (reach.a > .3) return b.known > .6 && b.agree > .8 && best.v - rival > .06 && was.agree < .62 && b.agree > was.agree + .22 && b.agree * b.known > best.before - .02 ? best : null; // a wide search must fit well, and in one place only
    if (far < 2 && b.known > .6 && b.agree > .85) return best;
    return b.known > .4 && b.agree > .5 + .08 * Math.min(4, far) && b.agree * b.known > best.before + (far > 1 ? .04 * Math.min(5, far) : -.02) ? best : null;
  }
}
