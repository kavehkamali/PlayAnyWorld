// A small flow-matching model that proposes ways for the arm around things: it starts from noise and lets it flow into a way in a few steps.
// It learned from the live optimiser among random boxes (tools/flow). It sees two postures and a coarse picture of the space around the body, nothing else.
import { KNOTS, mirror, picture } from './scene_code.js';
const silu = v => { for (let i = 0; i < v.length; i++) v[i] = v[i] / (1 + Math.exp(-v[i])); return v; };
export class Flow {
  constructor(buffer) { const F = new Float32Array(buffer); let o = 0; const take = n => F.subarray(o, o += n), layer = (i, n) => ({ i, n, W: take(i * n), b: take(n) }); this.mu = take(20); this.sd = take(20); this.sc = take(50); this.see = layer(960, 128); this.a = layer(214, 384); this.b = layer(384, 384); this.c = layer(384, 384); this.d = layer(384, 50); if (o !== F.length) throw Error('Unexpected model size'); let s = 1; this.rnd = () => { s = (s * 1664525 + 1013904223) >>> 0; return (s + .5) / 2 ** 32; }; }
  lin({ i: I, n, W, b }, x) { const y = new Float32Array(n); for (let r = 0; r < n; r++) { let s = b[r]; const o = r * I; for (let c = 0; c < I; c++) s += W[o + c] * x[c]; y[r] = s; } return y; }
  /** The picture is mostly empty: add up only the filled places. */
  sight(G) { const { i: I, n, W, b } = this.see, on = []; for (let c = 0; c < I; c++) if (G[c]) on.push(c); const y = new Float32Array(n); for (let r = 0; r < n; r++) { let s = b[r]; for (const c of on) s += W[r * I + c]; y[r] = s; } return silu(y); }
  /** Several different ways from a to b: lists of postures. */
  ways(S, a, b, { many = 3, steps = 6 } = {}) {
    const side = S.side, A = mirror(a, side), B = mirror(b, side), q = this.sight(picture(S.arm.space.cells.values(), S.arm.base(), side)), p = [...A, ...B].map((v, i) => (v - this.mu[i]) / this.sd[i]), out = [];
    for (let k = 0; k < many; k++) { const x = Float32Array.from({ length: 50 }, () => Math.sqrt(-2 * Math.log(this.rnd())) * Math.cos(2 * Math.PI * this.rnd()) * (k ? .8 : .3)), u = new Float32Array(214);
      for (let s = 0; s < steps; s++) { const t = s / steps; u.set(x); u.set(p, 50); u.set(q, 70); for (let f = 1; f <= 8; f++) { u[197 + f] = Math.sin(t * f * 1.5708); u[205 + f] = Math.cos(t * f * 1.5708); } const h = silu(this.lin(this.a, u)); let g = silu(this.lin(this.b, h)); for (let i = 0; i < 384; i++) h[i] += g[i]; g = silu(this.lin(this.c, h)); for (let i = 0; i < 384; i++) h[i] += g[i]; const v = this.lin(this.d, h); for (let i = 0; i < 50; i++) x[i] += v[i] / steps; }
      const W = [a]; for (let j = 1; j <= KNOTS; j++) { const e = mirror(Array.from({ length: 10 }, (_, i) => x[(j - 1) * 10 + i] * this.sc[(j - 1) * 10 + i]), side); W.push(a.map((v, i) => Math.min(S.hi[i], Math.max(S.lo[i], v + (b[i] - v) * j / (KNOTS + 1) + e[i])))); } W.push(b); out.push(W); }
    return out;
  }
}
