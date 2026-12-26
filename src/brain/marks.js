import { wrap } from './math.js';
/** Landmarks: small distinct spots in the head picture whose distance the two lenses measure. The robot remembers them and recognises them later, which tells it to a few millimetres where it is. Built from camera pictures only. */
const BITS = 256, PAIRS = (() => { let s = 12345; const r = () => (s = (s * 48271) % 2147483647) / 2147483647, g = () => { let v; do v = Math.sqrt(-2 * Math.log(r() + 1e-9)) * Math.cos(2 * Math.PI * r()) * .42; while (Math.abs(v) > 1); return v; }; return Float32Array.from({ length: BITS * 4 }, g); })();
const pop = v => { v -= (v >>> 1) & 0x55555555; v = (v & 0x33333333) + ((v >>> 2) & 0x33333333); return (((v + (v >>> 4)) & 0x0f0f0f0f) * 0x01010101) >>> 24; };

/** g: brightness picture, w x h; d: its disparity in pixels; reach: focal length in the same pixels times lens gap. Returns { uv, disp, desc }: at most two spots per 32 pixel square. */
export function spots(g, w, h, d, reach) {
  // running sums make box averages of any size cheap
  const S = new Float64Array((w + 1) * (h + 1)); for (let y = 0; y < h; y++) { let row = 0; for (let x = 0; x < w; x++) { row += g[y * w + x]; S[(y + 1) * (w + 1) + x + 1] = S[y * (w + 1) + x + 1] + row; } }
  const mean = (x, y, r) => { const x0 = Math.max(0, x - r), y0 = Math.max(0, y - r), x1 = Math.min(w, x + r + 1), y1 = Math.min(h, y + r + 1), W = w + 1; return (S[y1 * W + x1] - S[y0 * W + x1] - S[y1 * W + x0] + S[y0 * W + x0]) / ((x1 - x0) * (y1 - y0)); };
  const A = new Float32Array(w * h), B = new Float32Array(w * h), C = new Float32Array(w * h); for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) { const k = y * w + x, u = g[k + 1] - g[k - 1], v = g[k + w] - g[k - w]; A[k] = u * u; B[k] = u * v; C[k] = v * v; }
  const box = F => { const T = new Float32Array(w * h), R = 2; for (let y = 0; y < h; y++) { let s = 0; for (let x = 0; x < w; x++) { s += F[y * w + x]; if (x >= 5) s -= F[y * w + x - 5]; if (x >= 4) T[y * w + x - R] = s; } } for (let x = 0; x < w; x++) { let s = 0; for (let y = 0; y < h; y++) { s += T[y * w + x]; if (y >= 5) s -= T[(y - 5) * w + x]; if (y >= 4) F[(y - R) * w + x] = s; } } };
  box(A); box(B); box(C); const E = new Float32Array(w * h); for (let k = 0; k < w * h; k++) { const a = A[k], c = C[k], b = B[k]; E[k] = (a + c) / 2 - Math.sqrt((a - c) * (a - c) / 4 + b * b); }
  const uv = [], disp = [], desc = [], G = 32, M = 12; for (let Y = M; Y < h - M; Y += G) for (let X = 64; X < w - M; X += G) {
    const top = []; for (let y = Y; y < Math.min(h - M, Y + G); y++) for (let x = X; x < Math.min(w - M, X + G); x++) { const k = y * w + x, e = E[k]; if (e < 90 || d[k] < 3 || e < E[k - 1] || e < E[k + 1] || e < E[k - w] || e <= E[k + w]) continue; top.push([e, x, y]); }
    top.sort((a, b) => b[0] - a[0]); const got = []; for (const [, x, y] of top) { if (got.length === 2) break; if (got.some(q => Math.hypot(q[0] - x, q[1] - y) < 9)) continue; const k = y * w + x, q = d[k]; let n = 0; for (const j of [-3 * w, 3 * w, -3, 3]) if (Math.abs(d[k + j] - q) < .6) n++; if (n < 2) continue; // at the edge of a thing the distance is not sure
      const Z = reach / q, r = Math.min(34, Math.max(9, 30 / Z)), s = Math.max(1, Math.round(r / 7)), D = new Uint32Array(8); // the same patch of the real thing, near or far
      for (let b = 0; b < BITS; b++) if (mean(Math.round(Math.min(w - 1, Math.max(0, x + r * PAIRS[4 * b]))), Math.round(Math.min(h - 1, Math.max(0, y + r * PAIRS[4 * b + 1]))), s) < mean(Math.round(Math.min(w - 1, Math.max(0, x + r * PAIRS[4 * b + 2]))), Math.round(Math.min(h - 1, Math.max(0, y + r * PAIRS[4 * b + 3]))), s)) D[b >> 5] |= 1 << (b & 31);
      got.push([x, y]); uv.push(x, y); disp.push(q); desc.push(...D); } }
  return { uv: Float32Array.from(uv), disp: Float32Array.from(disp), desc: Uint32Array.from(desc) };
}

/** Remembered views. Spots: { P: [x, y, z, ...] in map coordinates, desc, eye: [x, y] of the lens }. */
export class Marks {
  constructor() { this.views = []; }
  /** How far a view is from another one: over 1 means they share little. */
  apart(a, b) { return Math.hypot(a.x - b.x, a.y - b.y) / .45 + Math.abs(wrap(a.yaw - b.yaw)) / .5; }
  add(s, b) { if (s.P.length < 90 || this.views.some(v => this.apart(v, b) < 1)) return false; this.views.push({ x: b.x, y: b.y, yaw: b.yaw, P: Float32Array.from(s.P), desc: s.desc, eye: [...s.eye] }); if (this.views.length > 160) this.views.shift(); return true; }
  /** Shift { x, y, yaw } around o that lays the spots s, seen from the believed base pose o, onto the remembered ones; null when unsure. reach: how wrong the belief may be, in metres and radians. */
  fit(s, o, reach = { d: .5, a: .5 }, most = 4) {
    this.last = null; const near = this.views.map(v => [v, Math.hypot(v.x - o.x, v.y - o.y) / 1.2 + Math.abs(wrap(v.yaw - o.yaw)) / .9]).filter(v => this.all || v[1] < 1.7).sort((a, b) => a[1] - b[1]).slice(0, most).map(v => v[0]); if (!near.length) return null;
    const n = s.P.length / 3, pairs = [], P = s.P, D = s.desc;
    for (const v of near) { const m = v.P.length / 3, Q = v.P, F = v.desc, fore = new Int32Array(n).fill(-1), dist = new Uint8Array(n).fill(255), back = new Int32Array(m).fill(-1), away = new Uint8Array(m).fill(255), next = new Uint8Array(n).fill(255);
      for (let i = 0; i < n; i++) { const x = P[3 * i], y = P[3 * i + 1], z = P[3 * i + 2], swing = reach.d + reach.a * Math.hypot(x - o.x, y - o.y); for (let j = 0; j < m; j++) { const dz = Q[3 * j + 2] - z; if (dz > .09 || dz < -.09) continue; const dx = Q[3 * j] - x, dy = Q[3 * j + 1] - y; if (dx * dx + dy * dy > swing * swing) continue; let h = 0; for (let k = 0; k < 8 && h < 80; k++) h += pop(D[8 * i + k] ^ F[8 * j + k]); if (h < dist[i]) { next[i] = dist[i]; dist[i] = h; fore[i] = j; } else if (h < next[i]) next[i] = h; if (h < away[j]) { away[j] = h; back[j] = i; } } }
      for (let i = 0; i < n; i++) { const j = fore[i]; if (j < 0 || back[j] !== i || dist[i] > 62 || dist[i] > .86 * next[i]) continue; pairs.push(this.pair(P[3 * i] - o.x, P[3 * i + 1] - o.y, Q[3 * j] - o.x, Q[3 * j + 1] - o.y, s.eye[0] - o.x, s.eye[1] - o.y, v.eye[0] - o.x, v.eye[1] - o.y)); } }
    this.last = { pairs: pairs.length, n: 0 }; if (pairs.length < 10) return null;
    // try many pairs of spots, keep the motion most others agree with
    let best = null, top = 0; const off = (p, t) => { const c = Math.cos(t.yaw), k = Math.sin(t.yaw), u = t.x + p.a * c - p.b * k - p.u, v = t.y + p.a * k + p.b * c - p.v; return p.xx * u * u + 2 * p.xy * u * v + p.yy * v * v; }; let seed = 7; const rnd = m => { seed = (seed * 48271) % 2147483647; return seed % m; };
    for (let k = 0; k < 400; k++) { const p = pairs[rnd(pairs.length)], q = pairs[rnd(pairs.length)], a = p.a - q.a, b = p.b - q.b, u = p.u - q.u, v = p.v - q.v, l = Math.hypot(a, b), m = Math.hypot(u, v); if (l < .35 || Math.abs(l - m) > .08 + .04 * l) continue; const yaw = wrap(Math.atan2(v, u) - Math.atan2(b, a)); if (Math.abs(yaw) > reach.a) continue; const c = Math.cos(yaw), e = Math.sin(yaw), t = { yaw, x: (p.u + q.u) / 2 - ((p.a + q.a) * c - (p.b + q.b) * e) / 2, y: (p.v + q.v) / 2 - ((p.a + q.a) * e + (p.b + q.b) * c) / 2 }; if (Math.hypot(t.x, t.y) > reach.d) continue; let w = 0; for (const r of pairs) { const f = off(r, t); if (f < 16) w += 1 - f / 16; } if (w > top) { top = w; best = t; } }
    if (!best) return null; let t = best, inn = 0;
    for (let k = 0; k < 12; k++) { const A = [0, 0, 0, 0, 0, 0], G = [0, 0, 0], c = Math.cos(t.yaw), e = Math.sin(t.yaw); inn = 0; for (const p of pairs) { const f = off(p, t); if (f > 25) continue; if (f < 9) inn++; const w = 1 / (1 + f / 4), rx = p.a * c - p.b * e, ry = p.a * e + p.b * c, u = t.x + rx - p.u, v = t.y + ry - p.v, X = w * p.xx, Y = w * p.xy, Z = w * p.yy, jx = -ry, jy = rx; // columns of the slope: (1,0), (0,1), (jx,jy)
        A[0] += X; A[1] += Y; A[2] += X * jx + Y * jy; A[3] += Z; A[4] += Y * jx + Z * jy; A[5] += X * jx * jx + 2 * Y * jx * jy + Z * jy * jy; const gx = X * u + Y * v, gy = Y * u + Z * v; G[0] -= gx; G[1] -= gy; G[2] -= gx * jx + gy * jy; }
      const [a, f, g, q, r, u] = A, det = a * (q * u - r * r) - f * (f * u - r * g) + g * (f * r - q * g); if (!(Math.abs(det) > 1e-6)) return null;
      const dx = (G[0] * (q * u - r * r) - f * (G[1] * u - r * G[2]) + g * (G[1] * r - q * G[2])) / det, dy = (a * (G[1] * u - r * G[2]) - G[0] * (f * u - r * g) + g * (f * G[2] - G[1] * g)) / det, da = (a * (q * G[2] - G[1] * r) - f * (f * G[2] - G[1] * g) + G[0] * (f * r - q * g)) / det;
      t = { x: t.x + dx, y: t.y + dy, yaw: wrap(t.yaw + da) }; }
    this.last = { ...t, pairs: pairs.length, n: inn }; if (inn < 20 || inn < .22 * pairs.length || Math.hypot(t.x, t.y) > reach.d || Math.abs(t.yaw) > reach.a) return null;
    return { ...t, n: inn, agree: Math.min(1, .8 + inn / 400), known: 1 };
  }
  /** Lost: compare with every remembered view, one at a time. */
  find(s, o) { let best = null; for (const v of this.views) { const one = new Marks(); one.views = [v]; one.all = true; const f = one.fit(s, o, { d: 9, a: 3.2 }); if (f && f.n >= 30 && f.n > (best?.n || 0)) best = f; } return best; }
  /** Two sightings of one spot, with how exact each is: distance along the line of sight is much less sure than direction. */
  pair(a, b, u, v, ex, ey, fx, fy) {
    let xx = 0, xy = 0, yy = 0; for (const [x, y] of [[a - ex, b - ey], [u - fx, v - fy]]) { const r = Math.hypot(x, y) + 1e-6, c = x / r, s = y / r, l = (.004 + .004 * r) ** 2, d = (.006 + .014 * r * r) ** 2; xx += d * c * c + l * s * s; xy += (d - l) * c * s; yy += d * s * s + l * c * c; }
    const D = xx * yy - xy * xy; return { a, b, u, v, xx: yy / D, xy: -xy / D, yy: xx / D };
  }
}
