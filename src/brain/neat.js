import { SkillError } from './controller.js';
import { clamp } from './math.js';
import { fingertips, glide, pose, reach, squeeze, state as at, thickness } from './fold.js';
/**
 * Folding any flat cloth along any line. Brain code: works from what the head camera outlines and from motor feedback only.
 *
 *   const sheet = yield* measure(r, look);          // outline, table height and cloth thickness, by eye and by touch
 *   yield* fold(r, sheet, halves(sheet));           // one fold; of the lines and sides offered, the most promising is taken
 *
 * look() is called with the hands out of the cloth's way or holding it up. It returns the outline, a list of [x, y] in the robot's frame in
 * order around the cloth, or { outline, table, z }: also the outline of the table top and its rough height, where the camera sees them.
 *
 * Nothing about cloth, table or room is written down here. Every way to do a fold gets an estimated chance of success: each margin (cloth under
 * the fingertips, reach, room between the hands) divided by the robot's own error, times the share of the moving cloth that is really held.
 * The best is tried, checked by feel and by eye, and marked down when it fails, so that the next best comes up by itself.
 */
// The robot: fingertip radius, widest and narrowest useful opening, hand as a bar (ahead of and behind the fingertips, how far its middle lies to the outside, half width), flattest palm, steepest palm, finger length below the palm,
// how far the body stands out in front of the wheels' centre, and what finger and thumb stand apart at most when they close on nothing (12.5 mm),
// and the finger torque of a full grip (the motors are driven to .3 N m; less means a flat sheet that will slip instead of a gathered ridge).
const ROBOT = { tip: .0098, wide: .056, bar: [.10, .24, .029, .04], level: .2, steep: 1.5, finger: .10, front: .10, speed: .55, empty: .0165, firm: .25 };
// What the robot gets wrong, one standard deviation: a corner seen by the camera, a fingertip position, a joint solution at rest, a felt height, a finger opening.
const ERR = { see: .0058, move: .003, felt: .001, open: .0006 };
const FEEL = .006; // N m, finger motor change that is a touch and not noise
const SIDES = ['left', 'right'];
const add = (a, b, k = 1) => [a[0] + b[0] * k, a[1] + b[1] * k], sub = (a, b) => [a[0] - b[0], a[1] - b[1]], dot = (a, b) => a[0] * b[0] + a[1] * b[1], unit = v => { const l = Math.hypot(...v) || 1; return [v[0] / l, v[1] / l]; }, turned = (v, a) => [v[0] * Math.cos(a) - v[1] * Math.sin(a), v[0] * Math.sin(a) + v[1] * Math.cos(a)], perp = v => [-v[1], v[0]];
const state = (p, z, heading, gap = ROBOT.wide, tilt = ROBOT.level, time) => Object.assign([p[0], p[1], z, heading, tilt, gap, 0], { time });
const place = (r, f, l) => { const b = r.base(); return add([b.x, b.y], turned([f, l], b.yaw)); };
/** Chance that a margin holds when the error has this spread (normal distribution). */
const chance = (margin, spread) => { const x = margin / spread, t = 1 / (1 + .2316419 * Math.abs(x)), p = Math.exp(-x * x / 2) * .3989423 * t * (.3193815 + t * (-.3565638 + t * (1.781478 + t * (-1.821256 + t * 1.330274)))); return x > 0 ? 1 - p : p; };

// ---------- flat shapes: lists of points, counter-clockwise ----------
const area = P => P.reduce((s, a, i) => { const b = P[(i + 1) % P.length]; return s + a[0] * b[1] - a[1] * b[0]; }, 0) / 2;
const ccw = P => (area(P) < 0 ? [...P].reverse() : P);
const inside = (P, q) => { let c = false; P.forEach((a, i) => { const b = P[(i + 1) % P.length]; if ((a[1] > q[1]) !== (b[1] > q[1]) && q[0] < (b[0] - a[0]) * (q[1] - a[1]) / (b[1] - a[1]) + a[0]) c = !c; }); return c; };
const toEdge = (a, b, q) => { const u = sub(b, a), t = clamp(dot(sub(q, a), u) / (dot(u, u) || 1), 0, 1); return Math.hypot(...sub(q, add(a, u, t))); };
const middle = P => { const A = area(P); let x = 0, y = 0; P.forEach((a, i) => { const b = P[(i + 1) % P.length], k = a[0] * b[1] - a[1] * b[0]; x += (a[0] + b[0]) * k; y += (a[1] + b[1]) * k; }); return [x / 6 / A, y / 6 / A]; };
const hull = pts => { const L = [...pts].sort((a, b) => a[0] - b[0] || a[1] - b[1]), half = Q => { const H = []; for (const p of Q) { while (H.length > 1 && (H.at(-1)[0] - H.at(-2)[0]) * (p[1] - H.at(-2)[1]) - (H.at(-1)[1] - H.at(-2)[1]) * (p[0] - H.at(-2)[0]) <= 1e-9) H.pop(); H.push(p); } H.pop(); return H; }; return [...half(L), ...half(L.reverse())]; };
/** Distance from a line { p, d } to the left of its direction. */
const side = (line, q) => dot(sub(q, line.p), perp(line.d));
const mirror = (line, q) => add(q, perp(line.d), -2 * side(line, q));
/** The part of a layer on the left of a line. A layer is { P: points, crease: per edge, whether the cloth goes on there around a bend }. */
function cut(L, line) {
  const P = [], crease = [], n = L.P.length;
  for (let i = 0; i < n; i++) { const a = L.P[i], b = L.P[(i + 1) % n], x = side(line, a), y = side(line, b), c = add(a, sub(b, a), x / ((x - y) || 1)); if (x > 0) { P.push(a); crease.push(L.crease[i]); if (y <= 0) { P.push(c); crease.push(true); } } else if (y > 0) { P.push(c); crease.push(L.crease[i]); } }
  return P.length > 2 && Math.abs(area(P)) > 1e-5 ? { P, crease } : null;
}
const flip = line => ({ p: line.p, d: [-line.d[0], -line.d[1]] });
const over = (L, line) => { const P = L.P.map(q => mirror(line, q)).reverse(), c = [...L.crease].reverse(); return { P, crease: [...c.slice(1), c[0]] }; };

// ---------- fold lines, from the measured outline ----------
/** The narrowest box around an outline: its middle and its two directions with lengths. */
export function box(P) {
  let best = null; const H = hull(P); H.forEach((a, i) => { const u = unit(sub(H[(i + 1) % H.length], a)), v = perp(u), s = H.map(q => dot(q, u)), t = H.map(q => dot(q, v)), lo = [Math.min(...s), Math.min(...t)], hi = [Math.max(...s), Math.max(...t)], A = (hi[0] - lo[0]) * (hi[1] - lo[1]); if (!best || A < best.A) best = { A, c: add([u[0] * (lo[0] + hi[0]) / 2, u[1] * (lo[0] + hi[0]) / 2], v, (lo[1] + hi[1]) / 2), axes: [{ d: u, l: hi[0] - lo[0] }, { d: v, l: hi[1] - lo[1] }] }; }); return best;
}
/** Lines at a share of the length along each direction of the cloth: { along: 'long' | 'short' | direction, at: .5 }. A line runs square to `along`. */
export function lineAt(sheet, along, share = .5) { const b = box(sheet.outline), A = [...b.axes].sort((x, y) => y.l - x.l), a = along === 'long' ? A[0] : along === 'short' ? A[1] : A.reduce((x, y) => (Math.abs(dot(y.d, along)) > Math.abs(dot(x.d, along)) ? y : x)); const d = Array.isArray(along) && dot(a.d, along) < 0 ? a.d.map(v => -v) : a.d; return { p: add(b.c, d, (share - .5) * a.l), d: perp(d) }; }
/** All lines through the middle, square to the sides: halving either way. */
export const halves = sheet => [lineAt(sheet, 'long'), lineAt(sheet, 'short')];

// ---------- looking and touching ----------
const see = look => { const k = look(), o = Array.isArray(k) ? { outline: k } : k; return { ...o, outline: ccw(o.outline.map(p => [p[0], p[1]])) }; };
/** Hands apart and up, beside the cloth as the robot sees it. */
export function* aside(r, sheet = null) {
  const z = (sheet?.floor ?? Math.max(...SIDES.map(s => at(r, s)?.[2] ?? 0)) - .1) + .2, y = r.base().yaw, w = Math.max(.26, ...(sheet ? sheet.outline.map(p => Math.abs(turned(sub(p, [r.base().x, r.base().y]), -y)[1]) + ROBOT.bar[2]) : [])), l = Math.min(w, .34);
  yield* glide(r, { left: [state(place(r, .26, l), z, y)], right: [state(place(r, .26, -l), z, y)] }, { settle: 0 });
}
const torque = (r, s) => ['index_0', 'index_1', 'thumb_0', 'thumb_1', 'thumb_2'].map(f => r.m[`${s}_hand_${f}_joint`].torque);
/** Lower open hands until the finger motors feel something. spots: { side: [x, y] }, z where to start being careful. Returns the heights felt. */
function* touch(r, spots, z, deep = .12) {
  const y = r.base().yaw, S = Object.keys(spots), felt = {}; yield* glide(r, Object.fromEntries(S.map(s => [s, [state(spots[s], z, y)]])), { settle: .1, arrive: .3 });
  const rest = Object.fromEntries(S.map(s => [s, torque(r, s)])), go = z0 => Object.fromEntries(S.filter(s => felt[s] === undefined).map(s => [s, [state(spots[s], z0, y)]]));
  for (let d = .006; d < deep && S.some(s => felt[s] === undefined); d += .006) for (const _ of glide(r, go(z - d), { settle: 0 })) { for (const s of S) if (felt[s] === undefined && torque(r, s).some((v, i) => Math.abs(v - rest[s][i]) > FEEL)) felt[s] = fingertips(r, s)[2]; yield; }
  yield* glide(r, Object.fromEntries(S.map(s => [s, [state(spots[s], (felt[s] ?? z) + .04, y)]])), { settle: 0 }); return felt;
}
const reaches = (r, goals, q = r.cmd, n = 40) => reach(r, Object.fromEntries(Object.entries(goals).map(([s, v]) => [s, pose(s, v)])), q, n);
/** Look at a flat cloth and touch it and the bare table beside it, both at once: gives the height of the table and the thickness of the cloth. */
export function* measure(r, look) {
  yield* aside(r); const k = see(look), P = k.outline, b = r.base(), z0 = (k.z ?? Math.min(...SIDES.map(s => at(r, s)[2]))) + .03, c = middle(P), free = ROBOT.wide / 2 + ROBOT.tip + 3 * ERR.see, bare = [];
  P.forEach((a, i) => { const e = P[(i + 1) % P.length], out = perp(unit(sub(e, a))).map(v => -v); for (const t of [.2, .5, .8]) { const q = add(add(a, sub(e, a), t), out, free); if (!inside(P, q) && (!k.table || (inside(k.table, q) && k.table.every((u, j) => toEdge(u, k.table[(j + 1) % k.table.length], q) > free)))) bare.push(q); } });
  let best = null; for (const q of bare) for (const s of SIDES) for (const t of [.25, .5, .75]) { const o = s === 'left' ? 'right' : 'left', m = add(q, sub(c, q), t + .2); if (!inside(P, m) || P.some((a, i) => toEdge(a, P[(i + 1) % P.length], m) < free / 2)) continue; const goal = { [s]: state(q, z0, b.yaw), [o]: state(m, z0, b.yaw) }, v = chance(.01 - reaches(r, goal, r.cmd, 15).miss, ERR.move) * chance(s === 'left' ? apart(q, b.yaw, m, b.yaw) : apart(m, b.yaw, q, b.yaw), ERR.move); if (!best || v > best.v) best = { v, s, o, q, m }; }
  if (!best || best.v < .05) throw new SkillError('There is no bare spot of the table beside the cloth that both hands can reach together with it.');
  const f = yield* touch(r, { [best.s]: best.q, [best.o]: best.m }, z0); if (f[best.s] === undefined || f[best.o] === undefined) throw new SkillError('The fingers did not feel the table or the cloth.');
  return { look, ...k, floor: f[best.s], thick: Math.max(f[best.o] - f[best.s], 2 * ERR.felt), layers: [{ P, crease: P.map(() => false) }], loose: 0, failed: [], log: [] };
}

// ---------- choosing ----------
const crossing = (a, b, c, d) => { const o = (p, q, r) => Math.sign((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])); return o(a, b, c) !== o(a, b, d) && o(c, d, a) !== o(c, d, b); };
/** Room between the left hand at p and the right hand at q, seen as bars along their headings a and b. */
function apart(p, a, q, b) { const [fwd, back, out, w] = ROBOT.bar, bar = (p, h, m) => { const H = [Math.cos(h), Math.sin(h)], c = add(p, perp(H), m * out); return [add(c, H, fwd), add(c, H, -back)]; }, e = bar(p, a, 1), f = bar(q, b, -1); if (crossing(...e, ...f)) return -w; return Math.min(toEdge(...e, f[0]), toEdge(...e, f[1]), toEdge(...f, e[0]), toEdge(...f, e[1])) - 2 * w; }
/** Chance that both fingertips of a closed hand stand on every layer meant to be taken. Open edges below others are known less well. */
function covered(sheet, L, p, h, gap) { let c = 1; const H = [Math.cos(h), Math.sin(h)]; for (const l of L) { let m = 9; for (const k of [-1, 1]) { const q = add(p, H, k * gap / 2), i = inside(l.P, q) ? 1 : -1; l.P.forEach((a, j) => { m = Math.min(m, i * toEdge(a, l.P[(j + 1) % l.P.length], q) / Math.hypot(ERR.see, ERR.move, l.crease[j] ? 0 : sheet.loose)); }); } c *= chance(m, 1); } return c; }
/** Share of the moving part that the hands lead: what lies outside the hands or beyond them follows loosely, and half of that ends up in the wrong place. */
function led(line, pts, A, B) { let s = 0; const a = dot(A, line.d), b = dot(B, line.d), x = side(line, A), y = side(line, B); for (const q of pts) { const u = dot(q, line.d), t = (u - a) / ((b - a) || 1e-6); if (t < 0 || t > 1 || side(line, q) > x + (y - x) * t) s++; } return 1 - s / pts.length / 2; }
const grid = (P, n = 14) => { const x = P.map(p => p[0]), y = P.map(p => p[1]), a = Math.min(...x), b = Math.max(...x), c = Math.min(...y), d = Math.max(...y), G = []; for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) { const q = [a + (b - a) * (i + .5) / n, c + (d - c) * (j + .5) / n]; if (inside(P, q)) G.push(q); } return G; };
/** Earlier failures count against ways that are alike: same place, same heading, same pressure. */
const doubt = (sheet, p, h, press) => sheet.failed.reduce((v, f) => v * (1 - f.w * Math.exp(-(Math.hypot(...sub(p, f.p)) ** 2) / (2 * (3 * ERR.see) ** 2) - (Math.atan2(Math.sin(h - f.h), Math.cos(h - f.h)) / .5) ** 2 / 2 - ((press - f.press) / ERR.felt) ** 2 / 2)), 1);
/** All ways to fold along the given lines from the given stance, best first; the first few are checked on the robot's own arm model. */
export function choose(r, sheet, lines, { ahead = 0, checks = 60, keep = null } = {}) {
  const yaw = r.base().yaw, step = [Math.cos(yaw) * ahead, Math.sin(yaw) * ahead], shut = () => 2 * ROBOT.tip, all = [];
  for (const base of lines) for (const line of base.only ? [base] : [base, flip(base)]) {
    const M = sheet.layers.map(l => cut(l, line)).filter(Boolean); if (!M.length) continue; const P = hull(M.flatMap(l => l.P)), pts = grid(P), n = perp(line.d).map(v => -v), G = [], deep = Math.max(...P.map(q => side(line, q))), c = middle(P);
    // grip points: all along the free edges, a little further in step by step
    P.forEach((a, i) => { const b = P[(i + 1) % P.length], l = Math.hypot(...sub(b, a)), u = unit(sub(b, a)), into = perp(u); if (Math.max(side(line, a), side(line, b)) < ERR.see) return; const N = Math.max(2, Math.ceil(l / .025)); for (let k = 0; k <= N; k++) for (const d of [.016, .024, .034, .046]) { const p = add(add(a, u, clamp(l * k / N, Math.min(d, l / 2), l - Math.min(d, l / 2))), into, d), D = side(line, p); if (D < deep / 2) continue; const L = M.filter(q => inside(q.P, p)); if (!L.length) continue; for (const w of [0, Math.PI]) for (const t of [0, .35, -.35, .7, -.7, 1.05, -1.05]) { const h0 = Math.atan2(into[1], into[0]) + w + t, rel = Math.atan2(Math.sin(h0 - yaw), Math.cos(h0 - yaw)), h = yaw + rel; if (Math.abs(rel) > 1.9) continue; const press = [1, 0, 2].map(e => e * ERR.felt).map((e, j) => [e, (1 - .03 * j) * doubt(sheet, p, h, e)]).reduce((x, y) => (y[1] > x[1] ? y : x)); const v = covered(sheet, M, p, h, shut(L.length)) * press[1]; if (v > .2) G.push({ p, h, v, D, n: L.length, press: press[0], u: dot(p, line.d) }); } } });
    G.sort((x, y) => y.v - x.v); const seen = new Map(), few = G.filter(g => { const k = `${g.p.map(v => Math.round(v / .02))}`, c = seen.get(k) ?? []; if (c.length > 3 || c.some(h => Math.abs(h - g.h) < .3)) return false; c.push(g.h); seen.set(k, c); return true; }).slice(0, 160); for (const g of few) { g.end = add(g.p, n, 2 * g.D); g.half = add(g.p, n, g.D); }
    const own = s => (keep ? (keep.s === s ? [Object.assign(keep.g, { v: 1 })] : few) : few); for (const a of own('left')) for (const b of own('right')) { if (Math.abs(b.u - a.u) < .02 || a.v * b.v < .1) continue; const A0 = apart(a.p, a.h, b.p, b.h); if (A0 < 0) continue; const room = Math.min(A0, apart(a.half, a.h, b.half, b.h), apart(a.end, a.h, b.end, b.h)); const v = a.v * b.v * chance(room, 2 * ERR.move); if (v > .1) all.push({ v, a, b, line, n, pts, M, P, c }); }
  }
  // the costly parts only for the ways that can still win
  all.sort((x, y) => y.v - x.v); for (const w of all) w.v0 = w.v; const short = []; let floorV = 0; for (const w of all) { if (w.v <= floorV) break; w.v *= led(w.line, w.pts, w.a.p, w.b.p); short.push(w); if (short.length % 400 === 0) { short.sort((x, y) => y.v - x.v); floorV = short[Math.min(150, short.length - 1)].v * 1; } } short.sort((x, y) => y.v - x.v);
  let n = 0, top = 0; const found = [], arm = new Map();
  const alone = (g, s, nn) => { const k = [s, g.p, g.h, nn].join(); if (!arm.has(k)) { const e = add(g.p, nn, 2 * g.D), q = p => sub(p, step), z = sheet.floor + .01; arm.set(k, chance(.012 - Math.max(reaches(r, { [s]: state(q(g.p), z, g.h) }, r.cmd, 25).miss, reaches(r, { [s]: state(q(e), z, g.h) }, r.cmd, 25).miss), ERR.move)); } return arm.get(k); };
  for (const w of short) { if (w.v <= top || n >= checks || arm.size > 260) break; const l = w.a, m = w.b, v1 = w.v * Math.min(alone(l, 'left', w.n), alone(m, 'right', w.n)); if (v1 <= top || v1 < .05) continue; n++;
    const hold = { left: l, right: m }; for (const lean of [1.5, 1.1, .7, ROBOT.level]) { // steep fingers keep the palm off the loose rim that lands under it
      const rim = Math.max(...SIDES.map(s => { const g = hold[s], along = Math.max(0, dot([Math.cos(g.h), Math.sin(g.h)], w.n)); return along * (Math.max(...w.pts.map(q => side(w.line, q))) - g.D); })), palm = chance(ROBOT.finger * Math.sin(lean) + ROBOT.tip - rim, ERR.see), t = rehearse(r, sheet, w, hold, lean, step), v = v1 * palm * chance(.01 - t.miss, ERR.move) * chance(.02 - t.restless, ERR.move); found.push({ ...w, v, hold, lean, ahead, miss: t.miss }); top = Math.max(top, v * .9); }
  }
  // the whole way there and over, with the speed limits of the joints: the best one that the arms can really follow
  found.sort((x, y) => y.v - x.v); let best = null; const bad = []; let runs = 0; for (const w of found) { if ((best && w.v <= best.v) || runs++ > 7) break; if (bad.some(b => SIDES.every(s => Math.abs(b.hold[s].h - w.hold[s].h) < .3 && Math.hypot(...sub(b.hold[s].p, w.hold[s].p)) < .05))) { runs--; continue; } w.lag = follow(r, sheet, w, step); { const c = chance(.03 - w.lag, 2 * ERR.move); w.v *= c; if (c < .5) bad.push(w); } if (!best || w.v > best.v) best = w; }
  sheet.why = `${all.length} pairs, ${short.length} short, ${n} tried, best alone ${Math.max(0, ...arm.values()).toFixed(2)} of ${arm.size}, found ${found.slice(0, 4).map(w => `${w.v.toFixed(2)} lag ${(w.lag ?? 9).toFixed(3)} miss ${w.miss.toFixed(3)} h ${SIDES.map(s => (w.hold[s].h - yaw).toFixed(1))}`).join('; ')}`;
  return best;
}
/** Run a fold on the arm model step by step, joints limited to the speed they are driven at: the largest distance between hand and path. */
function follow(r, sheet, w, step) {
  const dt = .06, from = {}, K = {}, T = []; let q = { ...(r.cmd) }, worst = 0; for (const s of SIDES) { const g = w.hold[s], z = sheet.floor, P = (k, h, t) => state(sub(add(g.p, w.n, k), step), z + h, g.h, .03, t), a = at(r, s); from[s] = state(sub(place(r, .26, s === 'left' ? .3 : -.3), [0, 0]), z + .2, r.base().yaw); from[s] = a ?? from[s]; K[s] = [from[s], P(0, .07, ROBOT.level), P(0, .005, ROBOT.level), P(.3 * g.D, .7 * g.D, ROBOT.level), P(g.D, g.D, (ROBOT.level + w.lean) / 2), P(1.7 * g.D, .7 * g.D, w.lean), P(2 * g.D, .01, w.lean), P(2 * g.D + .03, .02, w.lean), P(2 * g.D + .04, .07, w.lean)]; }
  for (let k = 0; k < K.left.length - 1; k++) { const t = Math.max(.2, ...SIDES.map(s => Math.max(1.35 * Math.hypot(...[0, 1, 2].map(i => K[s][k + 1][i] - K[s][k][i])) / ROBOT.speed, .7 * Math.abs(K[s][k + 1][3] - K[s][k][3]), .7 * Math.abs(K[s][k + 1][4] - K[s][k][4])))), N = Math.ceil(t / dt);
    for (let i = 1; i <= N; i++) { const goal = Object.fromEntries(SIDES.map(s => [s, K[s][k].map((v, j) => v + (K[s][k + 1][j] - v) * i / N)])), a = reaches(r, goal, q, 4).q; for (const j in a) if (!j.includes('hand') && !j.includes('Wheel')) { const m = (j.startsWith('LZ') ? .004 : .06) * dt / .02; q[j] += clamp(a[j] - q[j], -m, m); } worst = Math.max(worst, reaches(r, goal, q, 0).miss); } }
  return worst;
}
/** Go through a fold on the arm model: how far the hands miss, and how restless the joints stay where they should stand still. */
function rehearse(r, sheet, w, hold, lean, step = [0, 0]) {
  let q = { ...r.cmd }, miss = 0, restless = 0; const z = sheet.floor;
  for (const [f, h, t] of [[0, .07, ROBOT.level], [0, .005, ROBOT.level], [1, 1, (ROBOT.level + lean) / 2], [2, .01, lean], [2, .07, lean, .03]]) { const goal = Object.fromEntries(SIDES.map(s => { const g = hold[s]; return [s, state(sub(add(g.p, w.n, f * g.D + (f && h === .07 ? .03 : 0)), step), z + (h === 1 ? g.D : h), g.h, .03, t)]; })); q = reaches(r, goal, q, 25).q; const a = reaches(r, goal, q, 3); miss = Math.max(miss, a.miss); for (const k in a.q) if (!k.includes('hand') && !k.includes('Wheel')) restless = Math.max(restless, Math.abs(a.q[k] - q[k])); q = a.q; }
  return { miss, restless };
}

// ---------- doing ----------
const letGo = function* (r, S, n = null, rim = {}) { // open while moving on over the loose rim, so that it is laid outwards
  yield* glide(r, Object.fromEntries(S.map(s => { const a = at(r, s), P = (k, z, g, t) => state(n ? add(a, n, k) : a, a[2] + z, a[3], g, a[4], t), d = n ? rim[s] ?? 0 : 0; return [s, [P(d * .35, .001, a[5] + .022, .14), P(d, .01, a[5] + .035, .22), P(d + (n ? .02 : 0), .07, ROBOT.wide)]]; })), { settle: 0 });
};
/** Pinch all layers under both hands. The thumb stays where it is, the index finger slides in and gathers the cloth. */
function* nip(r, sheet, hold, S = SIDES) {
  const  G = () => 2 * ROBOT.tip, P = (s, z, gap, time) => { const g = hold[s]; return state(add(g.p, [Math.cos(g.h), Math.sin(g.h)], (gap - G(s)) / 2), sheet.floor + z, g.h, gap, ROBOT.level, time); }, both = f => Object.fromEntries(S.map(s => [s, f(s)])), low = s => hold[s].press;
  yield* glide(r, both(s => [P(s, .07, ROBOT.wide), P(s, hold[s].n * sheet.thick + .006, ROBOT.wide, .3)]));
  const trim = {}, g = both(() => ROBOT.wide), full = {}; yield* glide(r, both(s => [P(s, low(s), ROBOT.wide, .35)]), { trim, settle: .04 });
  // close until the finger motors feel the gathered cloth, then only a little further: closing on would squeeze it out again
  while (S.some(s => !full[s] && g[s] > G())) { for (const s of S) if (!full[s]) g[s] = Math.max(G(), g[s] - .005); yield* glide(r, both(s => [P(s, low(s), g[s], .16)]), { trim, settle: 0 }); for (const s of S) if (squeeze(r, s) > FEEL * 18) full[s] = true; }
  yield* glide(r, both(s => [P(s, low(s), g[s] - .003, .1), P(s, low(s) + .012, g[s] - .003, .2)]), { settle: .1 });
  (sheet.feel ??= []).push(S.map(s => s[0] + hold[s].n + "=" + [g[s] * 1000, thickness(r, s) * 1000, squeeze(r, s)].map(v => +v.toFixed(2)).join('/')).join(' '));
  return S.filter(s => thickness(r, s) < ROBOT.empty || squeeze(r, s) < ROBOT.firm);
}
/** Fold a sheet along one of the given lines { p, d }: the part on one side goes over onto the other. `only` on a line fixes that the left side moves. */
export function* fold(r, sheet, lines, { tries = 6 } = {}) {
  const make = typeof lines === 'function' ? lines : () => lines; sheet.failed = []; let moved = false, last = 'No way to reach both ends of the cloth.';
  for (let k = 0; k < tries; k++) {
    if (moved) { yield* aside(r, sheet); Object.assign(sheet, resee(sheet)); } moved = false; if (sheet.failed.length > 3) moved = true; // hardly anything moves in a weak pinch, so not every one needs a new look
    let w = choose(r, sheet, make(sheet));
    if (!w || w.v < .8) { const y = r.base().yaw, f = [Math.cos(y), Math.sin(y)], edge = Math.min(...(sheet.table ?? sheet.outline).map(p => dot(sub(p, [r.base().x, r.base().y]), f))), room = edge - ROBOT.front; for (const a of [room / 2, room]) if (a > .015) { const t = choose(r, sheet, make(sheet), { ahead: a }); if (t && (!w || t.v > w.v + .02)) w = t; } }
    if (!w || w.v < .02) break;
    if (w.ahead) { const b = r.base(); yield* aside(r, sheet); yield* r.line(b.x + Math.cos(b.yaw) * w.ahead, b.y + Math.sin(b.yaw) * w.ahead); SIDES.forEach(s => { const a = at(r, s), p = fingertips(r, s); a[0] = p[0]; a[1] = p[1]; }); }
    sheet.log.push({ v: +w.v.toFixed(2), lag: +w.lag.toFixed(3), D: SIDES.map(s => w.hold[s].D.toFixed(2)).join('/'), h: SIDES.map(s => (w.hold[s].h - r.base().yaw).toFixed(1)).join('/'), ahead: +(w.ahead || 0).toFixed(3), lean: w.lean, p: SIDES.map(s => sub(w.hold[s].p, [r.base().x, r.base().y]).map(v => v.toFixed(2))).join(' '), rim: SIDES.map(s => (Math.max(...w.pts.map(q => side(w.line, q))) - w.hold[s].D).toFixed(3)).join('/'), n: SIDES.map(s => w.hold[s].n).join('/'), press: SIDES.map(s => w.hold[s].press).join('/') });
    const fail = (S, why) => { for (const s of S) { const g = w.hold[s]; sheet.failed.push({ p: g.p, h: g.h, press: g.press, w: .6 }); } sheet.log.at(-1).fail = why; last = why; };
    let missed = yield* nip(r, sheet, w.hold); const S2 = s => (s === 'left' ? 'right' : 'left');
    // one hand holds, the other does not: keep the good grip and find the other hand its next best place
    for (let n = 0; missed.length === 1 && n < tries; n++) { const s = missed[0]; fail(missed, `The ${s} hand did not get hold of the cloth.`); yield* letGo(r, missed); const t = choose(r, sheet, [{ ...w.line, only: true }], { keep: { s: S2(s), g: w.hold[S2(s)] }, checks: 25 }); if (!t || t.v < .05) break; w = { ...t, ahead: 0 }; sheet.log.push({ v: +w.v.toFixed(2), again: s, h: (w.hold[s].h - r.base().yaw).toFixed(1), n: w.hold[s].n }); missed = yield* nip(r, sheet, w.hold, missed); }
    if (missed.length) { if (!sheet.log.at(-1).fail) fail(missed, `The ${missed.join(' and ')} hand did not get hold of the cloth.`); yield* letGo(r, SIDES); continue; }
    // swing up around the fold line; stop shortly after the start and look whether every layer came along
    const g0 = Object.fromEntries(SIDES.map(s => [s, at(r, s)[5]])), h1 = Math.max(...SIDES.map(s => w.hold[s].D)), arc = (s, a, lift = 0, tilt = ROBOT.level, more = 0, t) => { const g = w.hold[s]; return state(add(g.p, w.n, g.D * (1 - Math.cos(a)) + more), sheet.floor + Math.max(.012, g.D * Math.sin(a)) + lift, g.h, g0[s], tilt, t); };
    const peek = Math.acos(clamp(1 - 5 * ERR.see / h1, -1, 1)); yield* glide(r, Object.fromEntries(SIDES.map(s => [s, [arc(s, peek)]])), { speed: ROBOT.speed, settle: .1 });
    const now = see(sheet.look).outline, rimOf = s => { const g = w.hold[s]; let d = 0; while (inside(w.P, add(g.p, w.n, -d - .002)) && d < .2) d += .002; return d; };
    const lost = s => thickness(r, s) < ROBOT.empty || squeeze(r, s) < ROBOT.firm; sheet.feel.push('up ' + SIDES.map(s => [thickness(r, s) * 1000, squeeze(r, s)].map(v => +v.toFixed(2)).join('/')).join(' '));
    const stay = SIDES.filter(s => lost(s) || w.hold[s].n > 1 && rimOf(s) > 0 && inside(now, add(w.hold[s].p, w.n, -rimOf(s) + 1.5 * ERR.see))); if (stay.length) { fail(stay, `Cloth stayed behind under the ${stay.join(' and ')} hand.`); moved = true; yield* glide(r, Object.fromEntries(SIDES.map(s => [s, [arc(s, 0)]])), { settle: 0 }); yield* letGo(r, SIDES); continue; }
    // gathering the cloth pulled the rest along a little: land where the other part lies now
    const top = O => Math.max(...O.map(q => dot(q, w.n))), pulled = clamp(top(now) - top(sheet.outline), -.04, .04), under = sheet.layers.filter(l => cut(l, flip(w.line))).length, land = (under + Math.max(...SIDES.map(s => w.hold[s].n)) / 2) * sheet.thick, A = [.8, 1.2, 1.6, 2, 2.4, 2.75].filter(a => a > peek + .2);
    const path = Object.fromEntries(SIDES.map(s => [s, [...A.map(a => arc(s, a, land * a / Math.PI, ROBOT.level + (w.lean - ROBOT.level) * clamp(a / 2.2, 0, 1), pulled * a / Math.PI)), Object.assign(arc(s, Math.PI, 0, w.lean, pulled, .28), { 2: sheet.floor + land })]]));
    yield* glide(r, path, { speed: ROBOT.speed }); sheet.feel.push('down ' + SIDES.map(s => [thickness(r, s) * 1000, squeeze(r, s)].map(v => +v.toFixed(2)).join('/')).join(' ')); yield* letGo(r, SIDES, w.n, Object.fromEntries(SIDES.map(s => [s, Math.min(rimOf(s), .05)]))); yield* aside(r, sheet);
    // what lies there now: the layers as planned, moved to where the camera sees the cloth; what does not fit is how loose the open edges are
    const L = sheet.layers.flatMap(l => { const m = cut(l, w.line), b = cut(l, flip(w.line)); return [b, m && over(m, w.line)].filter(Boolean); }), k2 = see(sheet.look), want = hull(L.flatMap(l => l.P)), d = sub(middle(k2.outline), middle(want)); for (const l of L) l.P = l.P.map(q => add(q, d));
    const off = Math.sqrt(k2.outline.reduce((t, q) => t + Math.min(...want.map(p => Math.hypot(...sub(q, add(p, d))))) ** 2, 0) / k2.outline.length), real = Math.sqrt(Math.max(0, off * off - 2 * ERR.see ** 2)); Object.assign(sheet, k2, { layers: L, loose: real, crease: w.line.d }); sheet.log.at(-1).off = +off.toFixed(3); return sheet;
  }
  throw new SkillError(`The fold was not made. ${last}`);
}
/** Look again after a failed try: the cloth may have moved. */
function resee(sheet) { const k = see(sheet.look), d = sub(middle(k.outline), middle(hull(sheet.layers.flatMap(l => l.P)))); return sheet.layers.length === 1 ? { ...k, layers: [{ P: k.outline, crease: k.outline.map(() => false) }] } : { ...k, layers: sheet.layers.map(l => ({ ...l, P: l.P.map(q => add(q, d)) })) }; }

// ---------- lists of folds ----------
/** In half both ways. */
export function* foldQuarter(r, look, { onHalf = () => {}, info = {} } = {}) {
  const sheet = info.sheet = yield* measure(r, look); yield* fold(r, sheet, halves); onHalf(); const u = sheet.crease; yield* fold(r, sheet, s => [lineAt(s, u)]); return sheet;
}
