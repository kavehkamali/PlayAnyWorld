/** Outline of a flat thing (cutlery, a plate, a spoon) lying on a level surface. Its height is too small for the two lenses, but its colour
 * stands out: the picture is laid onto the measured surface and everything that differs from the surface around it belongs to the thing.
 * colour(p) gives [r, g, b] of the picture at a point in space, or null where that place is hidden. */
export function outline(colour, seed, z, { half = .22, step = .003 } = {}) {
  const n = Math.round(2 * half / step) + 1, m = n * n, F = [0, 1, 2].map(() => new Float32Array(m)), ok = new Uint8Array(m), X = i => seed[0] - half + (i % n) * step, Y = i => seed[1] - half + ((i / n) | 0) * step; let seen = 0;
  for (let i = 0; i < m; i++) { const c = colour([X(i), Y(i), z]); if (!c) continue; const s = c[0] + c[1] + c[2] + .012; ok[i] = 1; seen++; F[0][i] = c[0] / s; F[1][i] = c[1] / s; F[2][i] = .35 * Math.log(s); }
  if (seen < m * .3) return null;
  // the surface: a smooth change of colour across the patch, fitted again and again without what stands out
  const R = F.map(() => new Float32Array(m)), sd = [0, 0, 0], use = ok.slice();
  for (let round = 0; round < 5; round++) {
    F.forEach((f, c) => {
      let S = new Float64Array(9), B = new Float64Array(3); for (let i = 0; i < m; i += 3) { if (!use[i]) continue; const v = [1, X(i) - seed[0], Y(i) - seed[1]]; for (let a = 0; a < 3; a++) { B[a] += v[a] * f[i]; for (let b = 0; b < 3; b++) S[3 * a + b] += v[a] * v[b]; } }
      const k = solve(S, B); if (!k) return; const r = []; for (let i = 0; i < m; i++) if (ok[i]) { R[c][i] = f[i] - k[0] - k[1] * (X(i) - seed[0]) - k[2] * (Y(i) - seed[1]); if (use[i] && i % 5 === 0) r.push(Math.abs(R[c][i])); } r.sort((a, b) => a - b); sd[c] = Math.max(c < 2 ? .006 : .02, 1.48 * (r[r.length >> 1] || 0)); });
    for (let i = 0; i < m; i++) use[i] = ok[i] && R.every((r, c) => Math.abs(r[i]) < 2.6 * sd[c]) ? 1 : 0;
  }
  const tone = i => Math.max(Math.abs(R[0][i]) / sd[0], Math.abs(R[1][i]) / sd[1]), light = i => R[2][i] / sd[2], out = new Uint8Array(m);
  for (let i = 0; i < m; i++) if (ok[i] && (tone(i) > 4 || Math.abs(light(i)) > 4)) out[i] = 1;
  const part = (mask, from, gap) => { const S = new Uint8Array(m), q = [from], L = []; S[from] = 1; while (q.length) { const i = q.pop(); if (mask[i]) L.push(i); const x = i % n, y = (i / n) | 0; for (let u = -gap; u <= gap; u++) for (let v = -gap; v <= gap; v++) { const a = x + u, b = y + v; if (a < 0 || b < 0 || a >= n || b >= n) continue; const k = b * n + a; if (!S[k] && mask[k]) { S[k] = 1; q.push(k); } } } return L; };
  const start = mask => { let best = -1, d = .014; for (let i = 0; i < m; i++) if (mask[i]) { const e = Math.hypot(X(i) - seed[0], Y(i) - seed[1]); if (e < d) { d = e; best = i; } } return best; };
  let s = start(out); if (s < 0) return null; let L = part(out, s, 2);
  // a shadow is the same surface, only darker
  const lit = new Uint8Array(m); for (const i of L) if (!(tone(i) < 3.5 && light(i) < 0 && R[2][i] > -.55)) lit[i] = 1; const s2 = start(lit); if (s2 >= 0) { const K = part(lit, s2, 2); if (K.length > .25 * L.length && K.length > 20) L = K; }
  const runs = L => L.some(i => i % n < 2 || i % n > n - 3 || i < 2 * n || i >= m - 2 * n);
  if (runs(L)) { // it touches a vein or line of the surface. Where the outline leaves the patch there is surely vein: keep what looks more like the seed than like that
    const mid = I => R.map((r, c) => { const v = I.map(i => r[i] / sd[c]).sort((a, b) => a - b); return v[v.length >> 1]; }), own = mid(L.filter(i => Math.hypot(X(i) - X(s), Y(i) - Y(s)) < .008)), rim = i => Math.min(i % n, n - 1 - i % n, (i / n) | 0, n - 1 - ((i / n) | 0));
    const vein = mid(L.filter(i => rim(i) < 14)), far = (i, q) => Math.hypot(...R.map((r, c) => r[i] / sd[c] - q[c])), same = new Uint8Array(m); if (Math.hypot(...own.map((v, c) => v - vein[c])) < 5) return null;
    for (const i of L) if (far(i, own) < .9 * far(i, vein)) same[i] = 1;
    // veins are finer than cutlery: drop what is only one or two cells wide
    const thick = new Uint8Array(m); for (const i of L) if (same[i]) { let k = 0; for (const d of [0, 1, -1, n, -n, n + 1, n - 1, -n + 1, -n - 1]) k += same[i + d] || 0; if (k > 5) thick[i] = 1; }
    const s3 = start(thick); if (s3 < 0) return null; L = part(thick, s3, 2); }
  if (L.length * step * step < 1.5e-4 || runs(L)) return null; // too small, or reaching out of the patch: a pattern, not a thing
  const strong = L.reduce((a, i) => a + Math.max(tone(i), Math.abs(light(i))), 0) / L.length; return { points: L.map(i => [X(i), Y(i)]), strong, area: L.length * step * step };
}
function solve(S, B) { const a = [...S], b = [...B]; for (let i = 0; i < 3; i++) { let p = i; for (let r = i + 1; r < 3; r++) if (Math.abs(a[3 * r + i]) > Math.abs(a[3 * p + i])) p = r; if (Math.abs(a[3 * p + i]) < 1e-12) return null; if (p !== i) { for (let c = 0; c < 3; c++) [a[3 * i + c], a[3 * p + c]] = [a[3 * p + c], a[3 * i + c]]; [b[i], b[p]] = [b[p], b[i]]; } for (let r = 0; r < 3; r++) if (r !== i) { const f = a[3 * r + i] / a[3 * i + i]; for (let c = i; c < 3; c++) a[3 * r + c] -= f * a[3 * i + c]; b[r] -= f * b[i]; } } return b.map((v, i) => v / a[4 * i]); }
/** Smallest box around points on a surface: centre, direction of the long side, length and width. */
export function box(P) {
  let best = null; for (let k = 0; k < 60; k++) { const a = k * Math.PI / 60, c = Math.cos(a), s = Math.sin(a), u = P.map(p => p[0] * c + p[1] * s).sort((x, y) => x - y), v = P.map(p => p[1] * c - p[0] * s).sort((x, y) => x - y), q = Math.floor(P.length * .01), U = [u[q], u[u.length - 1 - q]], V = [v[q], v[v.length - 1 - q]], A = (U[1] - U[0]) * (V[1] - V[0]); if (!best || A < best.A) { const mu = (U[0] + U[1]) / 2, mv = (V[0] + V[1]) / 2, l = U[1] - U[0], w = V[1] - V[0]; best = { A, center: [mu * c - mv * s, mu * s + mv * c], yaw: l >= w ? a : a + Math.PI / 2, length: Math.max(l, w), across: Math.min(l, w) }; } }
  best.yaw = Math.atan(Math.tan(best.yaw)); return best;
}
