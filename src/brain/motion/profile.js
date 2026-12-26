// Timing for any motion: given the way through space, the quickest speed along it that every motor can follow, without jolts.
import { TICK } from '../controller.js';

const size = a => Math.sqrt(a.reduce((s, v) => s + v * v, 0));
/**
 * Q: places along the way (rows, evenly fine). vmax, amax: limits per column. caps: optional top speed per place, in rows per second.
 * ease: seconds over which a change of force is spread. Returns sample(t) -> row number (not whole), and the total time T.
 */
export function timing(Q, vmax, amax, { caps = null, ease = .1 } = {}) {
  if (Q.length < 2) return { T: 0, at: () => 0 }; if (Q.length < 12) { const m = Math.ceil(12 / (Q.length - 1)), fineQ = []; for (let i = 0; i <= (Q.length - 1) * m; i++) fineQ.push(row(Q, i / m)); const P = timing(fineQ, vmax, amax, { caps: caps && fineQ.map((_, i) => m * Math.min(caps[Math.floor(i / m)], caps[Math.ceil(i / m)])), ease }); return { T: P.T, at: t => P.at(t) / m }; } // a very short way still needs places to speed up and slow down
  const M = Q.length, D = Q[0].length;
  const d1 = Q.map((q, i) => q.map((_, k) => (Q[Math.min(M - 1, i + 1)][k] - Q[Math.max(0, i - 1)][k]) / (Math.min(M - 1, i + 1) - Math.max(0, i - 1)))), d2 = Q.map((q, i) => i && i < M - 1 ? q.map((v, k) => Q[i + 1][k] - 2 * v + Q[i - 1][k]) : q.map(() => 0));
  const x = new Float64Array(M), top = i => { let s = 1e4; for (let k = 0; k < D; k++) { const a = Math.abs(d1[i][k]), b = Math.abs(d2[i][k]); if (a > 1e-9) s = Math.min(s, vmax[k] / a); if (b > 1e-9) s = Math.min(s, Math.sqrt(.7 * amax[k] / b)); } return caps ? Math.min(s, caps[i]) : s; };
  const push = (i, v) => { let a = 1e9; for (let k = 0; k < D; k++) { const g = Math.abs(d1[i][k]); if (g > 1e-9) a = Math.min(a, Math.max(.15 * amax[k], amax[k] - Math.abs(d2[i][k]) * v) / g); } return Math.min(a, 1e6); };
  for (let i = 0; i < M; i++) x[i] = top(i) ** 2; x[0] = x[M - 1] = 0;
  for (let i = 1; i < M; i++) x[i] = Math.min(x[i], x[i - 1] + 2 * push(i - 1, x[i - 1])); for (let i = M - 2; i >= 0; i--) x[i] = Math.min(x[i], x[i + 1] + 2 * push(i + 1, x[i + 1]));
  const at = [0]; for (let i = 1; i < M; i++) at.push(at[i - 1] + 2 / Math.max(1e-6, Math.sqrt(x[i]) + Math.sqrt(x[i - 1])));
  // speed over time, spread twice over a short time: force then changes gradually, while the way itself stays exactly the same
  const h = TICK / 5, n = Math.ceil(at[M - 1] / h) + 1, S = new Float64Array(n + 1); let j = 0; for (let i = 0; i <= n; i++) { const t = Math.min(at[M - 1], i * h); while (j < M - 2 && at[j + 1] < t) j++; const u = t - at[j], v = Math.sqrt(x[j]), a = (x[j + 1] - x[j]) / 2; S[i] = Math.min(j + 1, j + v * u + a * u * u / 2); }
  let V = new Float64Array(n); for (let i = 0; i < n; i++) V[i] = S[i + 1] - S[i];
  for (const w of [ease, .6 * ease]) { const m = Math.max(1, Math.round(w / h)), out = new Float64Array(V.length + m); let sum = 0; for (let i = 0; i < out.length; i++) { sum += (V[i] || 0) - (i >= m ? V[i - m] || 0 : 0); out[i] = sum / m; } V = out; }
  const way = new Float64Array(V.length + 1); for (let i = 0; i < V.length; i++) way[i + 1] = way[i] + V[i]; const total = way[V.length] || 1; for (let i = 0; i < way.length; i++) way[i] *= (M - 1) / total;
  return { T: V.length * h, at: t => { const u = Math.max(0, Math.min(V.length, t / h)), i = Math.min(V.length - 1, u | 0); return way[i] + (way[i + 1] - way[i]) * (u - i); } };
}
/** Row of Q at a place that is not whole. */
export const row = (Q, u) => { const i = Math.max(0, Math.min(Q.length - 2, u | 0)), k = u - i; return Q.length < 2 ? Q[0] : Q[i].map((v, a) => v + (Q[i + 1][a] - v) * k); };
/** Round the corners of a way: every place becomes the average of its neighbours, over a reach that shrinks to nothing at both ends and at places that must be met exactly. */
export function round(Q, reach, fixed = []) {
  const M = Q.length, pins = [0, M - 1, ...fixed]; let P = Q;
  for (let pass = 0; pass < 2; pass++) { const D = Q[0].length, sum = [new Float64Array(D)]; for (const q of P) sum.push(sum[sum.length - 1].map((v, k) => v + q[k])); P = P.map((q, i) => { const w = Math.min(typeof reach === 'number' ? reach : reach[i], ...pins.map(p => Math.abs(p - i))) | 0; return w ? q.map((_, k) => (sum[i + w + 1][k] - sum[i - w][k]) / (2 * w + 1)) : q; }); }
  return P;
}
export { size };
