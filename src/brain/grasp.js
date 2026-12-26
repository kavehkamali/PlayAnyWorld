// One planner for every thing: from the measured shape alone, propose many fingertip grips and keep the one most likely to work.
// The only fixed numbers are properties of the robot (BODY). There are no object types, sizes, places or preference weights here:
// each grip gets an estimated chance of success, the product of "margin divided by the robot's own error" for everything that could go wrong.
import { handRotation } from './math.js';

export const BODY = {
  tip: .0098,        // radius of a fingertip, m
  mid: -.012,        // where the tips meet, along the palm, m
  deep: .014,        // how far the tips reach below the palm line, m
  see: .006,         // error of a position measured with the head cameras, m
  seeZ: .002,        // error of a measured height, m
  move: .003,        // error of the arm at its target, m
  grip: .9,          // friction of the rubber fingertips
  force: 6,          // force of one fingertip at its working torque, N
  stiff: 1.6,        // a finger motor pushes with this torque per radian it is held away from its target, N m
  stop: .03,         // the base may stop this far from where it was sent, m
  lag: .045,         // the arm trails its target by less than this when nothing blocks it, m
  press: .006,       // how far each finger is told to go past the touch, so that its motor keeps pressing, m
  fabric: -.002,     // closed on nothing, the round tips slide past each other and their motors read an overlap of 7 mm or more; above this something is between them, m
  feel: .0005,       // smallest change of the gap between the fingertips that the finger motors show clearly, m
  meet: .001,        // tips closer than this touch, m
  hem: .002,         // tips closer than this hold at most a thin edge, which slips, m
  caught: .0035,     // after a light pinch, tips closer than this have only just caught something, m
  shell: .04,        // the covers of the arms stand out from the inner parts of the plan by up to this, m
  limb: .085,        // thickest radius of the upper arm and forearm, m
  clear: .1,         // gap this robot keeps when its hand travels over things, m
};
const ERR = Math.hypot(BODY.see, BODY.move), ERRZ = Math.hypot(BODY.seeZ, BODY.move);
/** Logarithm of the chance that a margin with that error (standard deviation) is not used up. */
const sure = (margin, err) => { const x = margin / err; return x < -6 ? -20 - x * x / 2 : Math.log(1 / (1 + Math.exp(-1.7 * x))); };

/** Height of the measured thing over a fine grid, and of everything measured around it. */
export function solid(o, cell = .003) {
  const half = (o.long ? o.long.length : o.width) / 2, n = 2 * Math.ceil((half + .13) / cell) + 1, H = new Float32Array(n * n).fill(-9), O = new Float32Array(n * n).fill(-9), c = (n - 1) / 2;
  const yaw = o.long?.yaw ?? 0, C = Math.cos(yaw), S = Math.sin(yaw);
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
    const x = (i - c) * cell, y = (j - c) * cell, d = Math.hypot(x, y); let h = -9;
    if (o.hollow) { if (d <= half) h = d > half - 1.5 * cell ? o.top : o.floor ?? o.bottom; }
    else if (o.long) { if (Math.abs(x * C + y * S) <= half && Math.abs(y * C - x * S) <= o.width / 2) h = o.top; }
    else if (d <= half) h = o.top;
    H[i * n + j] = h;
  }
  if (o.points?.length > 20) { // the seen surface itself; what the cameras cannot see is taken as the mirror image of what they can
    const P = new Float32Array(n * n).fill(-9), put = (i, j, z) => { if (i >= 0 && j >= 0 && i < n && j < n && z > P[i * n + j]) P[i * n + j] = z; };
    for (const p of o.points) put(Math.round((p[0] - o.x) / cell + c), Math.round((p[1] - o.y) / cell + c), p[2]);
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
      const near = (a, b) => { const v = []; for (let r = 0; r <= 2 && v.length < 1; r++) for (let x = -r; x <= r; x++) for (let y = -r; y <= r; y++) { if (Math.max(Math.abs(x), Math.abs(y)) !== r) continue; const q = P[(a + x) * n + b + y]; if (q > -8) v.push(q); } return v.length ? v.sort((x, y) => x - y)[v.length >> 1] : null; };
      const h = near(i, j) ?? near(n - 1 - i, n - 1 - j); H[i * n + j] = h === null ? -9 : Math.max(o.bottom, h); }
  }
  for (const a of o.around || []) { const i = Math.round((a[0] - o.x) / cell + c), j = Math.round((a[1] - o.y) / cell + c); if (i >= 0 && j >= 0 && i < n && j < n) O[i * n + j] = Math.max(O[i * n + j], a[2]); }
  const at = (F, x, y) => { const i = Math.round(x / cell + c), j = Math.round(y / cell + c); return i < 0 || j < 0 || i >= n || j >= n ? -9 : F[i * n + j]; };
  const wide = (F, r) => { const k = Math.round(r * .9 / cell), D = new Float32Array(n * n).fill(-9), offs = []; for (let a = -k; a <= k; a++) for (let b = -k; b <= k; b++) if (a * a + b * b <= k * k + .5) offs.push([a, b]);
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) { const h = F[i * n + j]; if (h < -8) continue; for (const [a, b] of offs) { const x = i + a, y = j + b; if (x >= 0 && y >= 0 && x < n && y < n && D[x * n + y] < h) D[x * n + y] = h; } } return D; };
  const maps = new Map(), get = r => { const k = Math.round(r * .9 / cell); let m = maps.get(k); if (!m) maps.set(k, m = [wide(H, r), wide(O, r)]); return m; };
  /** Does a sphere run into the thing (which 0) or its neighbours (which 1)? */
  const hit = (which, x, y, z, r) => { const i = Math.round((x - o.x) / cell + c), j = Math.round((y - o.y) / cell + c); if (i < 0 || j < 0 || i >= n || j >= n) return false; const k = i * n + j; return get(r)[which][k] > z || (which ? O : H)[k] > z - r; };
  return { cell, half, hit, own: (x, y) => at(H, x, y), other: (x, y) => at(O, x, y) };
}

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], len = a => Math.hypot(a[0], a[1], a[2]), unit = a => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const turn = (R, v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];
const ANGLE = (a, b) => Math.acos(Math.max(-1, Math.min(1, dot(a, b))));

/** Can the thumb balance the fingers? contacts: { p, n } with n the direction in which the finger pushes, along the surface normal. Angle to spare, rad. */
function balance(thumb, rest) {
  const cone = Math.atan(BODY.grip); let most = -Math.PI;
  for (let k = 0; k <= (rest.length > 1 ? 4 : 0); k++) { // the thumb pushes against a point between the fingers
    const q = rest.length > 1 ? k / 4 : 1, v = [0, 1, 2].map(i => q * rest[0].p[i] + (1 - q) * (rest[1] || rest[0]).p[i]), d = unit(sub(v, thumb.p)), back = d.map(x => -x);
    most = Math.max(most, cone - Math.max(ANGLE(thumb.n, d), q > 0 ? ANGLE(rest[0].n, back) : 0, q < 1 ? ANGLE(rest[1].n, back) : 0)); }
  return most;
}

/** Ways this hand can close, from its own finger geometry: spheres of every link in the hand frame for each step from open to closed. */
function laws(arm, side) {
  arm.laws ??= {}; if (arm.laws[side]) return arm.laws[side]; const K = 14, out = [];
  for (const kind of ['two', 'one', 'curl']) { const steps = [], one = kind === 'one', wide = kind === 'curl' ? 0 : arm.opening(side, one);
    for (let k = 0; k < K; k++) { const f = k / (K - 1), h = BODY.tip + (wide - BODY.tip) * (1 - f), t = { one, mid: BODY.mid, deep: BODY.deep, thumb: 0, a: BODY.mid - h, b: BODY.mid + h }; if (kind === 'two') Object.assign(t, arm.thumbOut(side, t)); steps.push({ h, t, S: arm.spheres(side, kind === 'curl' ? arm.closing(side, f) : arm.tips(side, t.a, t.b, t)) }); }
    // where thumb and fingers come together
    const tip = (S, c) => { const q = S.filter(s => s.c === c); return q[q.length - 1].p; }, mid = S => { const a = tip(S, 'thumb'), b = tip(S, 'index'), c = one ? b : tip(S, 'middle'); return [0, 1, 2].map(i => (a[i] + (b[i] + c[i]) / 2) / 2); };
    out.push({ kind, one, steps, centres: (kind === 'curl' ? [.35, .6, .85] : [1]).map(f => mid(steps[Math.round(f * (K - 1))].S)) }); }
  return arm.laws[side] = out;
}

/** Where the tips of thumb and index finger meet, in the hand frame. */
export const meeting = (arm, side) => laws(arm, side).find(l => l.kind === 'one').centres[0];

/** The grip with the best chance for this hand: any way of closing, any direction, judged by the same margins. */
export function best(arm, side, o, { failed = [] } = {}) {
  const S = solid(o), B = BODY, m = side === 'right' ? -1 : 1, tall = o.top - o.bottom, found = [], yaw0 = arm.base().yaw;
  const inside = (x, y, z) => { const h = S.own(x - o.x, y - o.y); return h > z && z > o.bottom - .001; };
  const hits = (c, r, which) => S.hit(which, c[0], c[1], c[2], r) && (which || c[2] + r > o.bottom);
  const normal = (c, r) => { const n = [0, 0, 0], R = r + S.cell * 1.5; for (let i = -1; i <= 1; i++) for (let j = -1; j <= 1; j++) for (let k = -1; k <= 1; k++) { const l = Math.hypot(i, j, k); if (l && inside(c[0] + i / l * R, c[1] + j / l * R, c[2] + k / l * R)) { n[0] += i / l; n[1] += j / l; n[2] += k / l; } } return len(n) ? unit(n) : null; };
  // places on the thing where the grip may close
  const grid = Math.max(2 * S.cell, S.half / 4), spots = []; for (let x = -S.half; x <= S.half + 1e-6; x += grid) for (let y = -S.half; y <= S.half + 1e-6; y += grid) { let h = -9; for (let i = -1; i <= 1; i++) for (let j = -1; j <= 1; j++) h = Math.max(h, S.own(x + i * grid / 3, y + j * grid / 3)); if (h > -8) for (const z of new Set([Math.max(B.tip, tall - B.tip), Math.max(B.tip, tall * .67), Math.max(B.tip, tall * .4), B.tip])) if (o.bottom + z < h + B.tip) spots.push([o.x + x, o.y + y, o.bottom + z]); }
  /** Close the hand at p, R, shifted by d, and judge what the fingers meet. */
  const judge = (law, R, W, p, d = [0, 0]) => {
    const at = c => [p[0] + d[0] + c[0], p[1] + d[1] + c[1], p[2] + c[2]], met = {}; let first = 0, from = 0;
    const clear = S => { for (const s of S) { const c = at(s.w); if (c[2] - s.r < o.bottom - BODY.seeZ || hits(c, s.r, 0) || hits(c, s.r, 1)) return false; } return true; };
    while (from < W.length - 2 && !clear(W[from])) from++; if (from >= W.length - 2) return null; // open only as wide as there is room
    for (let k = from + 1; k < W.length; k++) for (const s of W[k]) { if (s.c === 'palm' || met[s.c]) continue; const c = at(s.w); if (law.one && s.c === 'middle') continue; if (c[2] - s.r < o.bottom - BODY.seeZ) return null; /* a finger that meets the support cannot close */ if (hits(c, s.r, 0)) { met[s.c] = { p: c, n: normal(c, s.r), k, r: s.r }; first ||= k; } }
    if (!met.thumb || !(met.index || met.middle)) return null; const rest = [met.index, met.middle].filter(Boolean); if ([met.thumb, ...rest].some(c => !c.n)) return null;
    // the finger that touches first pushes the thing until the other side meets it: how far
    const path = (c, a, b) => { const q = W[a].filter(s => s.c === c), z = W[b].filter(s => s.c === c), e = q.length - 1; return len(sub(q[e].w, z[e].w)); }, t = met.thumb.k, f = Math.min(...rest.map(q => q.k)), push = t < f ? path('thumb', t, f) : path(met.index ? 'index' : 'middle', f, t);
    return { push, spare: balance(met.thumb, rest), first, from, room: first - from, met, rest };
  };
  const pose = (law, w, tilt, roll) => { const R = handRotation(w, tilt, m * roll), W = law.steps.map(k => k.S.map(s => ({ w: turn(R, s.p), r: s.r, c: s.c }))); return { law, w, tilt, roll, R, W, low: Math.max(...W.map(q => Math.min(...q.map(s => s.w[2] - s.r)))) }; };
  const test = (P, p) => { if (p[2] + P.low < o.bottom - BODY.seeZ) return null; const j = judge(P.law, P.R, P.W, p); if (!j) return null; const f = { ...P, p, j, rough: j.spare + .02 * Math.min(j.room, 6) - j.push / B.tip * .1 }; if (j.spare > -.3) found.push(f); return f; };
  // a coarse look at every direction, then finer steps around the most promising ones
  for (const law of laws(arm, side)) for (let k = 0; k < 8; k++) { const w = yaw0 + k * Math.PI / 4; if (Math.cos(w - yaw0) < -.4) continue;
    for (const [tilt, roll] of law.kind === 'curl' ? [0, .5, 1].flatMap(q => [0, .8, 1.57].map(r => [q, r])) : [[0, 1.57], [.4, 1.57]]) { const P = pose(law, w, tilt, roll); for (const c of law.centres) { const v = turn(P.R, c); for (const q of spots) test(P, sub(q, v)); } } }
  for (const size of [1, .5]) { found.sort((a, b) => b.rough - a.rough); const seeds = [], n = {}; for (const f of found) { if ((n[f.law.kind] = (n[f.law.kind] || 0) + 1) <= 14) seeds.push(f); if (seeds.length >= 42) break; }
    for (const f of seeds) for (const [a, b, c] of [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]]) { if (c && f.law.kind !== 'curl') continue; const P = pose(f.law, f.w + a * .4 * size, Math.max(0, f.tilt + b * .3 * size), Math.max(0, Math.min(1.57, f.roll + c * .4 * size))), mid = f.j.rest.reduce((v, q) => v.map((x, i) => x + q.p[i] / f.j.rest.length / 2), f.j.met.thumb.p.map(x => x / 2)), at = turn(f.R, [1, 0, 0]);
      for (const c of f.law.centres) { const v = turn(P.R, c); for (const u of [-1, 0, 1]) test(P, sub(mid.map((x, i) => x + (i < 2 ? u * ERR * at[i] : 0)), v)); } } }
  found.sort((a, b) => b.rough - a.rough); let top = null, looked = 0; const mass = [o.x, o.y];
  for (const f of found.slice(0, 300)) { const { law, R, W, p } = f; let c = 0, n = 0;
    for (const d of [[0, 0], [ERR, 0], [-ERR, 0], [0, ERR], [0, -ERR]]) { const j = judge(law, R, W, p, d); n += j ? 1 / (1 + Math.exp(-1.7 * j.spare / .15)) : 0; } c = Math.log(Math.max(1e-6, n / 5)); // the hand may be off by its own error to any side
    const all = [f.j.met.thumb, ...f.j.rest], mid = all.reduce((a, q) => a.map((x, i) => x + q.p[i] / all.length), [0, 0, 0]), wide = f.j.rest.length > 1 ? len(sub(f.j.rest[0].p, f.j.rest[1].p)) / 2 : 0, arm1 = Math.hypot(mid[0] - mass[0], mid[1] - mass[1]) + ERR;
    c += sure(Math.log((wide + B.tip) / arm1), 1); // the weight is unknown: even the heaviest thing the fingers can hold should not turn in them, so take it close to its middle
    c += sure(2 * B.tip - f.j.push, ERR); // pushed further than a fingertip is wide, a loose thing turns or rolls away
    c += sure(Math.min(...all.map(q => o.top - (q.p[2] - q.r))) - ERRZ, ERRZ);
    if (B.odds) c += Math.log(B.odds[law.kind] ?? .5) - Math.log(Math.max(...Object.values(B.odds))); // how often this way of closing held in training
    for (const g of failed) c += sure(len(sub(p, g.at)) + B.tip * Math.acos(Math.max(-1, Math.min(1, dot([R[0], R[3], R[6]], [g.R[0], g.R[3], g.R[6]])))) - 2 * B.tip, ERR);
    if (top && c <= top.chance) continue; if (looked++ > 80) break;
    const e = arm.ik(side, p, R, arm.cmd, 150); if (e.ep > 4 * ERR || arm.armHits(side, e.q, o.around, ERR)) continue; c += sure(ERR - e.ep, B.move) - .5 * (e.er / .1) ** 2 - .6 * arm.strain(side, e.q); /* a twisted arm has little left to correct with */ if (top && c <= top.chance) continue;
    // the way in: straight down, or along the palm when something is above; whichever is free
    let way = null; for (const v of [[0, 0, 1], [-R[0], -R[3], -R[6]], unit([-R[0], -R[3], 1])]) { const far = v[2] > .5 ? tall + 3 * B.tip : B.clear; let ok = true; for (let t = .01; t <= far && ok; t += .01) for (const s of W[f.j.from]) { const q = [p[0] + s.w[0] + v[0] * t, p[1] + s.w[1] + v[1] * t, p[2] + s.w[2] + v[2] * t]; if (hits(q, s.r, 0) || hits(q, s.r, 1) || q[2] - s.r < o.bottom - BODY.seeZ) { ok = false; break; } } if (!ok) continue; const up = p.map((x, i) => x + v[i] * far), free = q => W[f.j.from].every(s => { const c = [q[0] + s.w[0], q[1] + s.w[1], q[2] + s.w[2]]; return c[2] - s.r > o.bottom && !hits(c, s.r, 0) && !hits(c, s.r, 1); });
      // then up, until the hand can come from the body to there above everything
      const b = arm.base(), D = Math.hypot(up[0] - b.x, up[1] - b.y), to = [(b.x - up[0]) / D, (b.y - up[1]) / D]; let high = null; for (let z = 0; z < 3 * B.clear && !high; z += .01) { const q = [up[0], up[1], up[2] + z]; if (!free(q)) break; let open = true; for (let k = .01; k < D && open; k += .01) open = free([q[0] + to[0] * k, q[1] + to[1] * k, q[2]]); if (open) high = [q[0], q[1], q[2] + ERRZ]; }
      if (!high) continue; const u = arm.ik(side, up, R, e.q, 150), g = arm.ik(side, high, R, u.q, 150); if (arm.armHits(side, u.q, o.around, ERR) || arm.armHits(side, g.q, o.around, ERR)) continue; const x = sure(2 * ERR - u.ep, ERR) + sure(BODY.clear / 2 - g.ep, ERR); if (!way || x > way.x) way = { x, up, high }; }
    if (!way) continue; c += way.x; if (!top || c > top.chance) { const s = law.steps[f.j.from];
      top = { kind: law.kind, t: law.kind === 'curl' ? null : { ...s.t, z: f.p[2] }, open: law.kind === 'curl' ? arm.closing(side, f.j.from / (law.steps.length - 1)) : arm.tips(side, s.t.a, s.t.b, s.t), from: f.j.from, R, at: p, up: way.up, high: way.high, chance: c, w: f.w, tilt: f.tilt, roll: f.roll, spare: f.j.spare, z: mid[2] }; } }
  return top && { ...top, looked: found.length };
}

/** Where and from which direction to pinch cloth: its seen surface tells where fingertips can dip in side by side while palm and arm stay clear of everything else. */
export function pinch(arm, side, o, { failed = [] } = {}) {
  const B = BODY, m = side === 'right' ? -1 : 1, yaw0 = arm.base().yaw, near = o.points.filter(p => Math.hypot(p[0] - o.x, p[1] - o.y) < B.clear), step = Math.max(1, Math.floor(near.length / 24)), spots = [[o.x, o.y, o.z], ...near.filter((_, i) => i % step === 0)], found = [], coarse = (P, k) => { const S = new Map(); for (const p of P) S.set(p.map(v => Math.round(v / k)).join(), p); return [...S.values()]; }, other = coarse(o.around, .016), own = coarse(o.points, .016);
  for (const law of laws(arm, side)) { if (law.kind === 'curl') continue; const end = law.steps[law.steps.length - 1].S.filter(q => q.out > 0), meet = Math.min(...end.filter(q => q.c === 'thumb').flatMap(a => end.filter(b => b.c === 'index' || (!law.one && b.c === 'middle')).map(b => len(sub(a.p, b.p)) - a.r - b.r))); if (meet > B.meet) continue; // the thumb has to meet a fingertip, not slip in between two
    for (const f of [.45, .7]) { const s = law.steps[Math.round((1 - f) * (law.steps.length - 1))], shut = law.steps[law.steps.length - 1];
      for (let k = 0; k < 12; k++) { const w = yaw0 + k * Math.PI / 6; if (Math.cos(w - yaw0) < -.4) continue; for (const tilt of [0, .3, .6, .9]) for (const roll of [1.57, 1.1]) {
        const R = handRotation(w, tilt, m * roll), S = s.S.map(q => ({ v: turn(R, q.p), r: q.r, c: q.c, tip: q.out > 0 })), c = turn(R, law.centres[0]), T = S.filter(q => q.tip), foot = n => Math.min(...T.filter(q => n.includes(q.c)).map(q => q.v[2] - q.r)), a = foot(['thumb']), b = foot(law.one ? ['index'] : ['index', 'middle']), low = Math.max(a, b), rest = Math.min(...S.filter(q => !q.tip).map(q => q.v[2] - q.r));
        const uneven = Math.abs(a - b) / B.tip, high = Math.max(0, low + 2 * B.tip - rest) / B.tip; if (uneven > 2 || high > 2) continue; // both sides have to dip in, and before the rest of the hand
        for (const q of spots) { const p = [q[0] - c[0], q[1] - c[1], q[2] - low - B.deep], hit = (P, only) => { let n = 0; for (const x of P) { const d0 = Math.hypot(x[0] - p[0], x[1] - p[1]); if (d0 > .2) continue; for (const e of S) { if (only && e.tip) continue; const d = Math.hypot(x[0] - p[0] - e.v[0], x[1] - p[1] - e.v[1]); if (d < e.r + ERR && x[2] > p[2] + e.v[2] - e.r) { n++; break; } } } return n; };
          let v = uneven + high + .3 * Math.hypot(q[0] - o.x, q[1] - o.y) / B.tip; for (const g of failed) v += Math.max(0, 3 - len(sub(p, g.at)) / B.tip); if (v > 12) continue; v += 1.5 * hit(other) + .3 * hit(own, true); found.push({ v, R, at: p, t: { ...s.t }, open: arm.tips(side, s.t.a, s.t.b, s.t), kind: law.kind, w, tilt }); } } } } }
  found.sort((x, y) => x.v - y.v); let top = null; for (const f of found.slice(0, 160)) { if (top && f.v >= top.v) break; const e = arm.ik(side, f.at, f.R, arm.cmd, 150), up = [f.at[0], f.at[1], Math.max(f.at[2], ...other.filter(q => Math.hypot(q[0] - f.at[0], q[1] - f.at[1]) < .2).map(q => q[2])) + B.clear]; if (e.ep > ERR) continue; const deeper = arm.ik(side, [f.at[0], f.at[1], f.at[2] - B.tip], f.R, e.q, 150); if (deeper.ep > ERR) continue; const u = arm.ik(side, up, f.R, e.q, 150); if (u.ep > B.clear / 2) continue; const v = f.v + e.ep / ERR + 5 * e.er + u.ep / ERR + (arm.armHits(side, e.q, o.around, ERR) ? 6 : 0); if (!top || v < top.v) top = { ...f, v, up }; }
  return top;
}
