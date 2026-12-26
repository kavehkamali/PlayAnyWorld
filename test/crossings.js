/** Counts mesh edges that pierce a triangle, within and between towels. Plain geometry, written apart from the solver so that it can judge it. */
export function crossings(cloths) {
  const T = [], E = [], g = .02, grid = new Map(), P = v => { const [c, k] = v, x = cloths[c].x; return [x[3 * k], x[3 * k + 1], x[3 * k + 2]]; }, sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  cloths.forEach(({ nx, ny }, c) => { for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) { const a = j * nx + i, b = a + 1, d = a + nx, e = d + 1, I = i < nx - 1, J = j < ny - 1; if (I) E.push([c, a, b]); if (J) E.push([c, a, d]); if (I && J) { const odd = (i + j) & 1; E.push(odd ? [c, a, e] : [c, b, d]); T.push(...(odd ? [[c, a, b, e], [c, a, e, d]] : [[c, a, b, d], [c, b, e, d]])); } } });
  const cells = (pts, f) => { const lo = [0, 1, 2].map(k => Math.floor(Math.min(...pts.map(p => p[k])) / g)), hi = [0, 1, 2].map(k => Math.floor(Math.max(...pts.map(p => p[k])) / g)); for (let i = lo[0]; i <= hi[0]; i++) for (let j = lo[1]; j <= hi[1]; j++) for (let k = lo[2]; k <= hi[2]; k++) f(`${i},${j},${k}`); };
  T.forEach((t, q) => cells([1, 2, 3].map(k => P([t[0], t[k]])), h => { let l = grid.get(h); if (!l) grid.set(h, l = []); l.push(q); }));
  let own = 0, between = 0;
  for (const [c, a, b] of E) { const p = P([c, a]), q = P([c, b]), seen = new Set(); cells([p, q], h => { for (const t of grid.get(h) ?? []) seen.add(t); });
    for (const k of seen) { const [e, i, j, l] = T[k]; if (e === c && (a === i || a === j || a === l || b === i || b === j || b === l)) continue; const A = P([e, i]), u = sub(P([e, j]), A), v = sub(P([e, l]), A), n = cross(u, v), s = dot(sub(p, A), n), r = dot(sub(q, A), n); if (s * r >= 0) continue; const f = s / (s - r), h = sub([0, 1, 2].map(m => p[m] + (q[m] - p[m]) * f), A), N = dot(n, n), V = dot(cross(h, v), n) / N, W = dot(cross(u, h), n) / N; if (V >= 0 && W >= 0 && V + W <= 1) { if (e === c) own++; else between++; } } }
  return { own, between, all: own + between };
}
