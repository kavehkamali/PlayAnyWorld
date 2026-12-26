// What stands around the robot, as its own head cameras measured it: a cloud of small cubes. Knows nothing of what the things are.
const C = .025, key = (i, j, k) => (i + 1024) * 4194304 + (j + 1024) * 2048 + (k + 1024);
export class Space {
  constructor() { this.cells = new Map(); this.version = 0; this.look = 0; }
  clear() { this.cells.clear(); this.version++; }
  /** Add measured points [x,y,z,...]. through(x,y,z) says whether the newest picture looks right through a place; then nothing is there any more. */
  add(P, through = null) {
    this.look++; const n = new Map(); for (let i = 0; i < P.length; i += 3) { if (P[i + 2] < .06) continue; const k = key(Math.round(P[i] / C), Math.round(P[i + 1] / C), Math.round(P[i + 2] / C)), e = n.get(k); if (e) e.n++; else n.set(k, { n: 1, x: Math.round(P[i] / C) * C, y: Math.round(P[i + 1] / C) * C, z: Math.round(P[i + 2] / C) * C }); }
    if (through) for (const [k, e] of this.cells) if (!n.has(k) && through(e.x, e.y, e.z)) this.cells.delete(k);
    for (const [k, e] of n) { const o = this.cells.get(k); if (o) o.n += e.n; else this.cells.set(k, e); } this.version++;
  }
  /** Is a ball free there: nothing measured inside it, and the level below it seen by the cameras, so that no hidden wall or edge can be in the way? */
  open(x, y, z, r, level) {
    const a = Math.round(x / C), b = Math.round(y / C), n = Math.ceil((r + C / 2) / C); for (let i = -n; i <= n; i++) for (let j = -n; j <= n; j++) for (let k = Math.floor((z - r) / C); k <= Math.ceil((z + r) / C); k++) { if (k * C < level + .8 * C) continue; const e = this.cells.get(key(a + i, b + j, k)); if (e && e.n > 2 && Math.hypot(e.x - x, e.y - y, e.z - z) < r + C / 2) return false; }
    const l = Math.round(level / C); for (let i = -1; i <= 1; i++) for (let j = -1; j <= 1; j++) for (let k = -1; k <= 1; k++) if (this.cells.get(key(a + i, b + j, l + k))) return true; return false;
  }
  /** Nothing stands here any more: it was taken. */
  forget(p, r) { for (const [k, e] of this.cells) if (Math.hypot(e.x - p[0], e.y - p[1], e.z - p[2]) < r) this.cells.delete(k); this.version++; }
  /** The cameras found that the robot stood a little elsewhere: what it measured moves along. */
  shift(o, c) { const k = Math.cos(c.yaw), s = Math.sin(c.yaw), P = []; if (Math.hypot(c.x, c.y) < .004 && Math.abs(c.yaw) < .004) return; const old = [...this.cells.values()]; this.cells.clear(); for (const e of old) { const u = e.x - o.x, v = e.y - o.y, x = o.x + c.x + u * k - v * s, y = o.y + c.y + u * s + v * k, a = [x, y, e.z].map(q => Math.round(q / C)); this.cells.set(key(...a), { n: e.n, x: a[0] * C, y: a[1] * C, z: e.z }); } this.version++; }
  /** Distance to the nearest thing, for places around the robot. without: places to leave out, each { p, r }, such as what is held or about to be taken. */
  field(b, without = []) {
    const n = 60, H = 48, x0 = Math.round(b.x / C) * C - n * C / 2 + .35 * Math.cos(b.yaw), y0 = Math.round(b.y / C) * C - n * C / 2 + .35 * Math.sin(b.yaw), z0 = .45, N = n * n * H, F = new Float32Array(N).fill(400); let any = 0;
    for (const e of this.cells.values()) { if (e.n < 3) continue; const i = Math.round((e.x - x0) / C), j = Math.round((e.y - y0) / C), k = Math.round((e.z - z0) / C); if (i < 0 || j < 0 || k < 0 || i >= n || j >= n || k >= H || without.some(o => Math.hypot(e.x - o.p[0], e.y - o.p[1], e.z - o.p[2]) < o.r)) continue; F[(k * n + j) * n + i] = 0; any++; }
    if (!any) return null;
    const line = (o, st, L) => { const f = new Float32Array(L), v = new Int32Array(L), z = new Float32Array(L + 1); for (let q = 0; q < L; q++) f[q] = F[o + q * st]; let k = 0; v[0] = 0; z[0] = -1e9; z[1] = 1e9; for (let q = 1; q < L; q++) { let s; for (;;) { s = (f[q] + q * q - f[v[k]] - v[k] * v[k]) / (2 * q - 2 * v[k]); if (s > z[k] || !k) break; k--; } if (s <= z[k]) { v[0] = q; k = 0; z[0] = -1e9; z[1] = 1e9; } else { k++; v[k] = q; z[k] = s; z[k + 1] = 1e9; } } k = 0; for (let q = 0; q < L; q++) { while (z[k + 1] < q) k++; F[o + q * st] = (q - v[k]) ** 2 + f[v[k]]; } };
    for (let k = 0; k < H; k++) { for (let j = 0; j < n; j++) line((k * n + j) * n, 1, n); for (let i = 0; i < n; i++) line(k * n * n + i, n, n); } for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) line(j * n + i, n * n, H);
    for (let i = 0; i < N; i++) F[i] = Math.sqrt(F[i]) * C - C / 2;
    /** Distance at a place, and in g the direction away from the nearest thing. */
    return (x, y, z, g = null) => { const u = (x - x0) / C, v = (y - y0) / C, w = (z - z0) / C; if (u < 0 || v < 0 || w < 0 || u >= n - 1 || v >= n - 1 || w >= H - 1) return 9; const i = u | 0, j = v | 0, k = w | 0, a = u - i, b = v - j, c = w - k, o = (k * n + j) * n + i, f = (p, q, r) => F[o + p + q * n + r * n * n];
      const e = [f(0, 0, 0), f(1, 0, 0), f(0, 1, 0), f(1, 1, 0), f(0, 0, 1), f(1, 0, 1), f(0, 1, 1), f(1, 1, 1)], m = (p, q, r) => p + (q - p) * r, x1 = m(e[0], e[1], a), x2 = m(e[2], e[3], a), x3 = m(e[4], e[5], a), x4 = m(e[6], e[7], a), y1 = m(x1, x2, b), y2 = m(x3, x4, b);
      if (g) { g[0] = m(m(e[1] - e[0], e[3] - e[2], b), m(e[5] - e[4], e[7] - e[6], b), c) / C; g[1] = m(x2 - x1, x4 - x3, c) / C; g[2] = (y2 - y1) / C; } return m(y1, y2, c); };
  }
}
