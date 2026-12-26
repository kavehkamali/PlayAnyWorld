// Ways for the base to get from one place to another. A way is a list of poses { x, y, yaw, d } (d: 1 forwards, -1 backwards, 0 turning on the spot).
// Knows the robot's wheels and the floor map its cameras made. Nothing about rooms or tasks.
import { wrap } from '../math.js';
import { timing } from './profile.js';

const STEP = .01, HALF = .2322; // rows are a centimetre of wheel travel apart; half of the distance between the wheels
export const spin = (b, yaw) => { const e = wrap(yaw - b.yaw), n = Math.ceil(Math.abs(e) * HALF / STEP); return [...Array(n + 1).keys()].map(i => ({ x: b.x, y: b.y, yaw: b.yaw + e * i / Math.max(1, n), d: 0 })); };
/** Points turned into poses that look along the way. */
const facing = (P, d) => P.map((p, i) => { const a = P[Math.max(0, i - 1)], b = P[Math.min(P.length - 1, i + 1)]; return { x: p.x, y: p.y, yaw: Math.atan2(b.y - a.y, b.x - a.x) + (d < 0 ? Math.PI : 0), d }; });
const even = P => { const L = [0]; for (let i = 1; i < P.length; i++) L.push(L[i - 1] + Math.hypot(P[i].x - P[i - 1].x, P[i].y - P[i - 1].y)); const T = L[L.length - 1], n = Math.max(1, Math.ceil(T / STEP)); let j = 0; return [...Array(n + 1).keys()].map(i => { const s = T * i / n; while (j < P.length - 2 && L[j + 1] < s) j++; const k = (s - L[j]) / Math.max(1e-9, L[j + 1] - L[j]); return { x: P[j].x + (P[j + 1].x - P[j].x) * k, y: P[j].y + (P[j + 1].y - P[j].y) * k }; }); };
/** Straight along the heading to the point nearest to (x, y), drifting gently over to it when it lies a little to the side. */
export function straight(b, x, y, d) { const c = Math.cos(b.yaw), s = Math.sin(b.yaw), f = (x - b.x) * c + (y - b.y) * s, l0 = -(x - b.x) * s + (y - b.y) * c, l = Math.max(-.2 * Math.abs(f), Math.min(.2 * Math.abs(f), l0)), n = Math.max(2, Math.ceil(Math.abs(f) / STEP)); return facing([...Array(n + 1).keys()].map(i => { const u = i / n, v = u * u * (3 - 2 * u); return { x: b.x + f * u * c - l * v * s, y: b.y + f * u * s + l * v * c }; }), d); }
/** Curve through points, leaving along angle h0 and arriving along h1 (null: wherever the curve goes by itself). */
function curve(P, h0, h1, k) {
  const m = P.length - 1, seg = i => Math.hypot(P[i + 1].x - P[i].x, P[i + 1].y - P[i].y), T = P.map((p, i) => { if (i && i < m) { const a = P[i - 1], b = P[i + 1], u = seg(i - 1), v = seg(i), n = Math.hypot(b.x - a.x, b.y - a.y) || 1; return { x: (b.x - a.x) / n * Math.min(u, v), y: (b.y - a.y) / n * Math.min(u, v) }; } const h = i ? h1 : h0, L = k * (i ? seg(m - 1) : seg(0)); if (h !== null) return { x: L * Math.cos(h), y: L * Math.sin(h) }; const q = i ? P[m - 1] : P[1], g = i ? -1 : 1; return { x: g * (q.x - p.x), y: g * (q.y - p.y) }; }), out = [];
  for (let i = 0; i < m; i++) { const n = Math.max(8, Math.ceil(seg(i) / .03)); for (let j = i ? 1 : 0; j <= n; j++) { const t = j / n, a = 2 * t ** 3 - 3 * t * t + 1, b = t ** 3 - 2 * t * t + t, c = -2 * t ** 3 + 3 * t * t, e = t ** 3 - t * t; out.push({ x: a * P[i].x + b * T[i].x + c * P[i + 1].x + e * T[i + 1].x, y: a * P[i].y + b * T[i].y + c * P[i + 1].y + e * T[i + 1].y }); } } return even(out);
}
/**
 * One flowing move from pose A to pose B: the turn at the start runs into the roll, and the roll into the turn at the end. blend: how much of each turn happens while rolling (0..1).
 * The heading in between and the distance are solved so that the robot ends exactly at B. Returns null when no such move exists.
 */
export function sweep(A, B, d, blend, lim) {
  const flip = d < 0 ? Math.PI : 0, a0 = A.yaw + flip, a1 = B.yaw + flip, N = 240, soft = u => { u = Math.max(0, Math.min(1, u)); return u * u * u * (10 - 15 * u + 6 * u * u); };
  const run = (h, L, keep) => { const s0 = wrap(h - a0), s1 = wrap(a1 - h), t0 = Math.max(.4, 2.2 * Math.sqrt(Math.abs(s0) / lim.wa), 1.9 * Math.abs(s0) / lim.w), t1 = Math.max(.4, 2.2 * Math.sqrt(Math.abs(s1) / lim.wa), 1.9 * Math.abs(s1) / lim.w), tr = Math.max(.5, 1.9 * L / lim.v, 2.4 * Math.sqrt(L / lim.a)), r0 = (1 - blend) * t0, e1 = r0 + tr - blend * t1, T = Math.max(e1 + t1, r0 + tr); if (e1 < blend * t0 * .5) return null;
    let x = A.x, y = A.y, was = 0; const out = keep ? [{ x, y, yaw: A.yaw, d }] : null; let last = { x, y, h: a0 }; for (let i = 1; i <= N; i++) { const t = T * i / N, m = T * (i - .5) / N, g = a0 + s0 * soft(m / t0) + s1 * soft((m - e1) / t1), s = L * soft((t - r0) / tr); x += (s - was) * Math.cos(g); y += (s - was) * Math.sin(g); was = s; if (keep) { const q = a0 + s0 * soft(t / t0) + s1 * soft((t - e1) / t1); if (i === N || Math.hypot(x - last.x, y - last.y) + HALF * Math.abs(q - last.h) >= STEP / 3) { out.push({ x, y, yaw: q - flip, d }); last = { x, y, h: q }; } } }
    return keep ? out : [x - B.x, y - B.y]; };
  let h = Math.atan2(B.y - A.y, B.x - A.x), L = Math.hypot(B.x - A.x, B.y - A.y); if (L < .15) return null;
  for (let k = 0; k < 12; k++) { const e = run(h, L); if (!e) return null; if (Math.hypot(...e) < 5e-4) return run(h, L, true); const p = run(h + 1e-3, L), q = run(h, L + 1e-3); if (!p || !q) return null; const a = (p[0] - e[0]) / 1e-3, b = (q[0] - e[0]) / 1e-3, c = (p[1] - e[1]) / 1e-3, f = (q[1] - e[1]) / 1e-3, D = a * f - b * c; if (Math.abs(D) < 1e-4) return null; h -= Math.max(-.4, Math.min(.4, (f * e[0] - b * e[1]) / D)); L -= Math.max(-.3, Math.min(.3, (a * e[1] - c * e[0]) / D)); if (L < .1) return null; }
  return null;
}
/** Rows made evenly fine in wheel travel, and small kinks where pieces meet smoothed away. Both ends stay exactly as they are. */
function smooth(W) {
  const L = [0]; for (let i = 1; i < W.length; i++) L.push(L[i - 1] + Math.hypot(W[i].x - W[i - 1].x, W[i].y - W[i - 1].y) + HALF * Math.abs(wrap(W[i].yaw - W[i - 1].yaw))); const T = L[L.length - 1], n = Math.max(12, Math.ceil(T / STEP)); let j = 0;
  return [...Array(n + 1).keys()].map(i => { const s = T * i / n; while (j < W.length - 2 && L[j + 1] < s) j++; const k = Math.min(1, (s - L[j]) / Math.max(1e-9, L[j + 1] - L[j])), a = W[j], b = W[j + 1]; return { x: a.x + (b.x - a.x) * k, y: a.y + (b.y - a.y) * k, yaw: a.yaw + wrap(b.yaw - a.yaw) * k, d: b.d }; }).map((p, i, R) => { const w = Math.min(5, i, R.length - 1 - i); let e = 0; for (let k = -w; k <= w; k++) e += wrap(R[i + k].yaw - p.yaw); return { ...p, yaw: p.yaw + e / (2 * w + 1) }; });
}
/** Bends of a route made round, as wide as the legs allow. */
function rounded(P, most) { const out = [P[0]]; for (let i = 1; i < P.length - 1; i++) { const a = P[i - 1], p = P[i], b = P[i + 1], u = Math.hypot(a.x - p.x, a.y - p.y), v = Math.hypot(b.x - p.x, b.y - p.y), r = Math.min(most, u * .48, v * .48), A = { x: p.x + (a.x - p.x) * r / u, y: p.y + (a.y - p.y) * r / u }, B = { x: p.x + (b.x - p.x) * r / v, y: p.y + (b.y - p.y) * r / v }; const m = Math.max(8, Math.ceil(2 * r / (STEP / 4))); for (let k = 0; k <= m; k++) { const t = k / m, w = 1 - t; out.push({ x: w * w * A.x + 2 * w * t * p.x + t * t * B.x, y: w * w * A.y + 2 * w * t * p.y + t * t * B.y }); } } out.push(P[P.length - 1]); return out; }
/** A whole route in one flow: sweeps at both ends, round bends between them. */
function flowing(P, S, E, d, blend, lim, reach = .5) {
  if (P.length < 3) { const W = sweep(S, E, d, blend, lim); return W && [smooth(W)]; } const flip = d < 0 ? Math.PI : 0, R = facing(even(rounded(P, .45)), d), n = R.length, k = Math.min(Math.round(reach / STEP), n * .45 | 0), i0 = k, i1 = n - 1 - k; // where the sweeps hand over to the route
  const a = sweep(S, R[i0], d, blend, lim), b = sweep(R[i1], E, d, blend, lim); return a && b && [smooth(join([a, R.slice(i0, i1 + 1), b]))];
}
/** How fast: wheels, turning, sideways pull and narrow lanes all have their say. */
export function pace(W, lim, map = null, ease = .12) {
  let l = 0, r = 0, a = 0; const rows = [], caps = []; W.forEach((p, i) => { let c = 1e4; if (i) { const q = W[i - 1], w = wrap(p.yaw - q.yaw), s = p.d * Math.hypot(p.x - q.x, p.y - q.y), g = Math.abs(s); l += s - w * HALF; r += s + w * HALF; a += w; if (g > 1e-6) { c = Math.min(lim.v, Math.sqrt(lim.side * g / Math.max(1e-6, Math.abs(w)))) / g; if (map) c = Math.min(c, (.22 + 4 * Math.max(0, map.room(p.x, p.y) - .36)) / g); } } rows.push([l, r, a]); caps.push(c); });
  return timing(rows, [lim.v, lim.v, lim.w], [lim.a, lim.a, lim.wa], { caps, ease });
}
const join = parts => parts.filter(p => p.length > 1).flatMap((p, i) => i ? p.slice(1) : p);
/** What one full stop is worth, in seconds: a way that flows may take this much longer for every stop it saves. */
const STOP = .6;
/** How often a way changes between rolling and turning on the spot, or its direction: the wheels come to rest each time. */
const stops = W => { let n = 0; for (let i = 2; i < W.length; i++) if (W[i].d !== W[i - 1].d) n++; return n; };
/** All sensible ways that follow the map's route; the best mix of quick and flowing wins. The route itself, with turns on the spot, is always among them, and with plain it is the only one. */
export function choose(map, from, to, steps, lim, plain = false) {
  const mid = steps.findIndex(s => s.path), before = mid < 0 ? steps : steps.slice(0, mid).filter(s => s.turn === undefined), after = mid < 0 ? [] : steps.slice(mid + 1).filter(s => s.turn === undefined); let at = { ...from }; const head = [], add = (list, W) => { if (W.length > 1) { list.push(W); at = W[W.length - 1]; } };
  for (const s of before) add(head, s.turn !== undefined ? spin(at, s.turn) : straight(at, s.x, s.y, s.reverse ? -1 : 1)); const S = { ...at }; if (mid < 0) { add(head, spin(at, to.yaw)); const way = join(head), T = pace(way, lim, map); return { way, T, kind: 'straight', tried: [{ kind: 'straight', s: T.T, stops: stops(way), ok: true, way }] }; }
  const P = steps[mid].path, E = { ...P[P.length - 1], yaw: to.yaw }, tail = after.length ? [straight(E, to.x, to.y, after[0].reverse ? -1 : 1)] : [], ok = W => { for (let i = 0; i < W.length; i += 3) { const p = W[i]; if (!map.turnable(p.x, p.y) && !map.fits(p, .012)) return false; } return true; }; let best = null; const tried = [];
  const consider = (W, kind, sure) => { const way = join([...head, ...W, ...tail]), T = pace(way, lim, map), n = stops(way), cost = T.T + STOP * n, fits = sure || ok(join(W)); tried.push({ kind, s: T.T, stops: n, ok: fits, way }); if (fits && (!best || cost < best.cost)) best = { way, T, kind, cost }; };
  for (const d of [1, -1]) { const flip = d < 0 ? Math.PI : 0;
    { const parts = []; at = S; for (let i = 1; i < P.length; i++) { const h = Math.atan2(P[i].y - P[i - 1].y, P[i].x - P[i - 1].x) + flip; add(parts, spin(at, h)); add(parts, facing(even([P[i - 1], P[i]]), d)); } add(parts, spin(at, to.yaw)); consider(parts, d < 0 ? 'corners back' : 'corners', true); if (plain) break; }
    for (const reach of P.length < 3 ? [0] : [.35, .6, .9]) for (const blend of [1, .75, .5]) { const W = flowing(P, S, E, d, blend, lim, reach); if (W) consider(W, `sweep${d < 0 ? ' back' : ''}`); }
    for (const first of [false, true]) for (const last of [false, true]) for (const k of [.6, 1, 1.5]) { if (first && last && k !== 1) continue; const W = smooth(facing(curve(P, first ? null : S.yaw + flip, last ? null : to.yaw + flip, k), d)), n = W.length - 1; if (!first) W[0].yaw = S.yaw; if (!last) W[n].yaw = to.yaw; consider([first ? spin(S, W[0].yaw) : [], W, last ? spin(W[n], to.yaw) : []], `curve${d < 0 ? ' back' : ''}${first ? ' turn-first' : ''}${last ? ' turn-last' : ''}`); }
  }
  return { ...best, tried };
}
