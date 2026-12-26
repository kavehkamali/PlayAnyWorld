import { SkillError } from './controller.js';
import { clamp, rotationError, solve } from './math.js';
/**
 * Cloth handling. Brain code: works from points measured by the head camera and from motor feedback only.
 * All points are in the robot's own frame, metres. Cloth is held only by friction between index finger and thumb.
 *
 * A hand is described by where its fingertips meet and how it stands there: [x, y, z, heading, tilt, gap].
 * z is the height of the fingertip undersides, heading the direction the fingers point, tilt how far the palm leans down from flat,
 * gap the distance between the fingertip centres. Every motion is one smooth curve through such states, for both hands together.
 */
const DT = .02, LEVEL = .2, AHEAD = .008, SIDE = .0285, TIP = .0098;
/** Thumb turned to face the index finger, tips level: [gap, depth below the grasp centre, index_0, index_1, thumb_0, thumb_1, thumb_2]. */
const PATH = [[0.08,0.025,0.915,0.236,-0.997,0.055,0.92], [0.068,0.027,0.997,0.218,-0.857,0.157,0.78], [0.056,0.029,1.167,0.012,-0.744,0.294,0.577], [0.046,0.029,1.101,0.273,-0.671,0.389,0.465], [0.038,0.03,1.201,0.161,-0.619,0.566,0.155], [0.032,0.029,1.135,0.374,-0.588,0.618,0.111], [0.028,0.028,1.102,0.492,-0.57,0.619,0.159], [0.024,0.027,1.083,0.583,-0.552,0.632,0.181], [0.021,0.026,1.065,0.659,-0.54,0.627,0.233]];
const PRESS = .02, FULL = .3, WIDE = .056, LAYER = .0048, shut = layers => 2 * TIP + (layers < 2 ? .7 : 1.02) * LAYER * layers / (layers < 2 ? 1 : 2);
const ARM = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist_roll', 'wrist_pitch', 'wrist_yaw'], SIDES = ['left', 'right'];
const TIPS = ['index_0', 'index_1', 'thumb_0', 'thumb_1', 'thumb_2'];
const memory = new WeakMap(), mem = r => { if (!memory.has(r)) memory.set(r, { at: {}, table: null }); return memory.get(r); };
/** Forget everything felt so far (after moving to another table). */
export const forget = r => memory.delete(r);
export const tableHeight = r => mem(r).table;
/** The last commanded state of a hand: [x, y, z, heading, tilt, gap, roll]. */
export const state = (r, side) => mem(r).at[side];

// ---------- the hand ----------
function row(gap) { let k = 0; while (k < PATH.length - 2 && gap < PATH[k + 1][0]) k++; const a = PATH[k], b = PATH[k + 1], t = clamp((gap - a[0]) / (b[0] - a[0]), 0, 1); return a.map((q, i) => q + (b[i] - q) * t); }
/** Finger motor targets for a gap. The middle finger stays up out of the way. */
export function fingers(r, side, gap) {
  // below the gap where the tips meet, the motors press: joint offsets that give a pure force along the line between the tips (from the hand's own levers)
  const v = row(gap), N = Math.max(0, PATH[PATH.length - 1][0] - gap) * 200; [.052, .0245, .0174, .041, .0184].forEach((k, i) => { v[i + 2] += k * N; }); const q = { [`${side}_hand_thumb_0_joint`]: v[4], [`${side}_hand_middle_0_joint`]: 0, [`${side}_hand_middle_1_joint`]: 0 };
  for (const [f, w] of [['index_0', v[2]], ['index_1', v[3]], ['thumb_1', v[5]], ['thumb_2', v[6]]]) { const g = r.fingerRange(side, f); q[g.n] = Math.sign(g.close) * w; }
  return q;
}
/** Hand rotation: fingers along heading, leaning down by tilt; roll 0 has the palm down, roll 90 degrees has it facing the other hand. */
export function palmDown(side, heading, tilt = LEVEL, roll = 0) {
  const H = [Math.cos(heading), Math.sin(heading)], c = Math.cos(tilt), s = Math.sin(tilt), m = side === 'right' ? 1 : -1, k = Math.cos(roll), l = Math.sin(roll), x = [c * H[0], c * H[1], -s];
  const y = [(-s * H[0] * k - m * H[1] * l) * m, (-s * H[1] * k + m * H[0] * l) * m, -c * k * m], z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]];
  return [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]];
}
/** Where the meeting point of the fingertips lies in the hand. */
function meet(side, gap) { const d = row(gap)[1], m = side === 'right' ? 1 : -1, c = Math.cos(LEVEL), s = Math.sin(LEVEL); return [-AHEAD * c + d * s, m * (AHEAD * s + d * c), SIDE]; }
/** Hand centre and rotation for a state. */
export function pose(side, [x, y, z, heading, tilt, gap, roll = 0]) { const R = palmDown(side, heading, tilt, roll), o = meet(side, gap), P = [x, y, z + TIP]; return { R, p: P.map((v, i) => v - R[3 * i] * o[0] - R[3 * i + 1] * o[1] - R[3 * i + 2] * o[2]) }; }
/** Where the fingertips meet now, by the motors. */
export function fingertips(r, side, gap = mem(r).at[side]?.[5] ?? WIDE) { const h = r.handPose(side), o = meet(side, gap); return [0, 1, 2].map(i => h.p[i] + h.R[3 * i] * o[0] + h.R[3 * i + 1] * o[1] + h.R[3 * i + 2] * o[2] - (i === 2 ? TIP : 0)); }
/** Distance between the two fingertips now, from the finger angles: about .020 when they touch each other, more with cloth in between. */
export function thickness(r, side) {
  const { mj, model, me } = r, tip = f => { const j = r.id('mjOBJ_JOINT', `${side}_hand_${f}_joint`), b = model.jnt_bodyid[j]; for (let g = model.ngeom - 1; g >= 0; g--) if (model.geom_bodyid[g] === b && model.geom_type[g] === mj.mjtGeom.mjGEOM_CAPSULE.value) { const l = model.geom_size[3 * g + 1]; let best = null, far = -1; for (const e of [-1, 1]) { const p = [0, 1, 2].map(i => me.geom_xpos[3 * g + i] + e * l * me.geom_xmat[9 * g + 3 * i + 2]), d = Math.hypot(...p.map((v, i) => v - me.xpos[3 * b + i])); if (d > far) { far = d; best = p; } } return best; } };
  const a = tip('index_1'), b = tip('thumb_2'); return a && b ? Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) : NaN;
}
const load = (r, side) => TIPS.map(f => r.m[`${side}_hand_${f}_joint`].torque);

// ---------- both arms and the waist as one ----------
/** Joint targets that bring both hands to their goals together, starting from q. */
export function reach(r, goals, q, iters = 3) {
  const { mj, model, ghost, J } = r, nv = model.nv, names = [...ARM.map(a => `left_${a}_joint`), ...ARM.map(a => `right_${a}_joint`), 'LIFT', 'Yaw_Joint', 'torso_Joint'], one = [1, .8, .7, 1, .8, .8, .8], w = [...one, ...one, .3, .2, .15];
  const rest = { ...r.restArm('left'), ...r.restArm('right') }, sides = SIDES.filter(s => goals[s]), n = 6 * sides.length; q = { ...q }; ghost.qpos.set(r.me.qpos); let worst = 1;
  for (let it = 0; it <= iters; it++) {
    for (const k in J) if (!k.includes('Wheel')) ghost.qpos[J[k].q] = q[k]; mj.mj_kinematics(model, ghost); mj.mj_comPos(model, ghost);
    const e = []; worst = 0; for (const s of sides) { const h = r.handPose(s, ghost), t = rotationError(goals[s].R, h.R), d = goals[s].p.map((v, i) => v - h.p[i]); worst = Math.max(worst, Math.hypot(...d)); e.push(...d, ...t.map(v => v * .2)); }
    if (it === iters) break;
    const col = names.map(() => new Float64Array(n));
    sides.forEach((s, k) => { mj.mj_jacSite(model, ghost, r.jacp, r.jacr, r.sites[s]); const jp = r.jacp.GetView(), jr = r.jacr.GetView(); names.forEach((name, m) => { if (m < 14 && (m < 7) !== (s === 'left')) return; const dofs = name === 'LIFT' ? [J.LZ_mt_Joint.v, J.LZ_it_Joint.v] : [J[name].v]; for (const v of dofs) for (let i = 0; i < 3; i++) { col[m][6 * k + i] += jp[i * nv + v] / dofs.length; col[m][6 * k + i + 3] += .2 * jr[i * nv + v] / dofs.length; } }); });
    const A = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, k) => col.reduce((s, c, m) => s + c[i] * c[k] * w[m], i === k ? 2e-4 : 0)));
    const pull = names.map((k, m) => k === 'LIFT' ? 0 : m > 14 ? -.05 * q[k] : .04 * w[m] * (rest[k] - q[k])), y = solve(A, e.map((v, i) => clamp(v, -.05, .05) - col.reduce((s, c, m) => s + c[i] * pull[m], 0)));
    names.forEach((k, m) => { const d = clamp(pull[m] + w[m] * col[m].reduce((s, c, i) => s + c * y[i], 0), -.25, .25); if (k === 'LIFT') { const v = clamp(q.LZ_mt_Joint + q.LZ_it_Joint + d, 0, .42); q.LZ_mt_Joint = q.LZ_it_Joint = v / 2; } else { const j = J[k]; q[k] = clamp(q[k] + d, k === 'Yaw_Joint' ? 0 : j.lo + .03, k === 'Yaw_Joint' ? .75 : j.hi - .03); } });
  }
  return { q, miss: worst };
}
/** One 20 ms step toward the given states. */
function drive(r, now, trim = {}) {
  const M = mem(r), goals = {}; for (const s of SIDES) { const v = now[s] ?? M.at[s]; if (!v) continue; M.at[s] = v; goals[s] = pose(s, trim[s] ? v.map((x, i) => i < 3 ? x + trim[s][i] : x) : v); }
  const { q } = reach(r, goals, r.cmd); for (const k in q) { if (k.includes('Wheel') || k.includes('hand')) continue; const lim = k.startsWith('LZ') ? .004 : .06; r.cmd[k] += clamp(q[k] - r.cmd[k], -lim, lim); }
  // the finger motors are soft springs: whatever holds a finger back is made up for until it stands where it should
  for (const s of SIDES) if (M.at[s]) { const f = fingers(r, s, M.at[s][5]), add = ((M.add ??= {})[s] ??= {}), full = M.at[s][5] < .022 && squeeze(r, s) > FULL; for (const n in f) { const e = PRESS * (f[n] - r.m[n].pos), a = add[n] ?? 0; add[n] = full && e * r.m[n].torque > 0 ? a : clamp(a + e, -.6, .6); r.cmd[n] = f[n] + add[n]; } }
}
/**
 * Glide both hands through states without stopping in between. path: { left: [state, ...], right: [state, ...] } with equal lengths.
 * Speed in m/s at the fingertips. Each state may carry .time, the least seconds for getting there.
 */
export function* glide(r, path, { speed = .55, turn = 2.2, settle = .06, trim = null, arrive = 0 } = {}) {
  const M = mem(r), sides = SIDES.filter(s => path[s]), n = path[sides[0]].length, K = {}, T = [];
  for (const s of sides) K[s] = [M.at[s] ?? path[s][0], ...path[s]].map(v => v.length > 6 ? v : Object.assign([...v, 0], { time: v.time }));
  for (let k = 0; k < n; k++) T.push(Math.max(.16, ...sides.map(s => { const a = K[s][k], b = K[s][k + 1], d = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]); return Math.max((n === 1 ? 1.75 : 1.35) * d / speed, 1.5 * Math.abs(b[3] - a[3]) / turn, 1.5 * Math.abs(b[4] - a[4]) / turn, 1.5 * Math.abs(b[6] - a[6]) / turn, Math.abs(b[5] - a[5]) / .09, b.time ?? 0); })));
  const vel = {}; for (const s of sides) vel[s] = K[s].map((v, k) => v.map((_, i) => { if (k === 0 || k === n) return 0; const a = (K[s][k][i] - K[s][k - 1][i]) / T[k - 1], b = (K[s][k + 1][i] - K[s][k][i]) / T[k]; return a * b <= 0 ? 0 : (a * T[k] + b * T[k - 1]) / (T[k] + T[k - 1]); }));
  let t = 0; const total = T.reduce((a, b) => a + b);
  while (t < total + settle) {
    t += DT; let k = 0, u = Math.min(t, total); while (k < n - 1 && u > T[k]) u -= T[k++]; const h = T[k], x = Math.min(1, u / h), now = {};
    // fifth-order piece: position and speed match at both ends, no acceleration there, so nothing jerks
    const x3 = x * x * x, a = 10 * x3 - 15 * x3 * x + 6 * x3 * x * x, b = x - 6 * x3 + 8 * x3 * x - 3 * x3 * x * x, c = -4 * x3 + 7 * x3 * x - 3 * x3 * x * x;
    for (const s of sides) now[s] = K[s][k].map((v, i) => v + (K[s][k + 1][i] - v) * a + (vel[s][k][i] * b + vel[s][k + 1][i] * c) * h);
    if (trim) for (const s of sides) { const real = fingertips(r, s), want = M.at[s] ?? now[s], g = (trim[s] ??= [0, 0, 0]); for (let i = 0; i < 3; i++) g[i] = clamp(g[i] + .1 * (want[i] - real[i]), -.014, .014); }
    drive(r, now, trim || {}); yield;
  }
  for (let t = 0; t < arrive; t += DT) { if (sides.every(s => { const p = fingertips(r, s), g = M.at[s]; return Math.hypot(p[0] - g[0], p[1] - g[1], p[2] - g[2]) < .007; })) break; drive(r, {}, trim || {}); yield; }
}
const at = (p, z, heading, gap = WIDE, tilt = LEVEL, time, roll = 0) => Object.assign([p[0], p[1], z, heading, tilt, gap, roll], { time });
const place = (r, f, l) => { const b = r.base(), c = Math.cos(b.yaw), s = Math.sin(b.yaw); return [b.x + f * c - l * s, b.y + f * s + l * c]; };

/** Both hands up over the table, fingers open and pointing ahead. Do this before driving up to a table. */
export function* handsUp(r, { ahead = .28, out = .22, height = 1.05 } = {}) {
  const M = mem(r), y = r.base().yaw, to = Object.fromEntries(SIDES.map(s => [s, at(place(r, ahead, s === 'left' ? out : -out), height, y)]));
  if (M.at.left && M.at.right && M.pose && Math.hypot(M.pose.x - r.base().x, M.pose.y - r.base().y) < .02) { yield* glide(r, { left: [to.left], right: [to.right] }); return; }
  const g = Object.fromEntries(SIDES.map(s => [s, pose(s, to[s])])), { q, miss } = reach(r, g, { ...r.cmd }, 200); if (miss > .06) throw new SkillError('The hands cannot be raised here.');
  const goal = {}; for (const k in q) if (!k.includes('Wheel') && !k.includes('hand')) goal[k] = q[k]; for (const s of SIDES) Object.assign(goal, fingers(r, s, WIDE)); yield* r.joints(goal, 1.6); M.at = to; M.pose = r.base();
}
/** After driving, the hands are where they were relative to the body. */
export function moved(r) { const M = mem(r), b = r.base(); for (const s of SIDES) { const h = r.handPose(s), p = fingertips(r, s, M.at[s]?.[5]); M.at[s] = at(p, p[2], Math.atan2(h.R[3], h.R[0]), M.at[s]?.[5] ?? WIDE, Math.asin(clamp(-h.R[6], -1, 1))); } M.pose = b; }

/**
 * Pinch cloth lying on the table with one or both hands. grabs: { side: { p: [x, y], heading, layers } }.
 * still names the finger that rests on the cloth and does not slide while the other one closes, so the cloth stays where it lies.
 * p is where the fingertips meet at the end. The first time, the fingertips feel for the table with the finger motors; its height is remembered.
 */
export function* pinch(r, grabs, { z = .78, clear = .0003, hover = .06 } = {}) {
  const M = mem(r), sides = Object.keys(grabs), S = (k, h, gap = grabs[k].open ?? WIDE) => { const g = grabs[k], m = (g.still === 'index' ? -1 : g.still === 'thumb' ? 1 : 0) * (gap - (g.gap ?? shut(g.layers ?? 1))) / 2; return at([g.p[0] + m * Math.cos(g.heading), g.p[1] + m * Math.sin(g.heading)], h, g.heading, gap); }; let floor = M.table;
  if (floor === null) {
    yield* glide(r, Object.fromEntries(sides.map(s => [s, [S(s, z + hover, WIDE), S(s, z + .014, WIDE)]]))); yield* r.wait(.12); const rest = Object.fromEntries(sides.map(s => [s, load(r, s)])), felt = {}, low = Object.fromEntries(sides.map(s => [s, z + .014]));
    for (let t = 0; t < 260 && Object.keys(felt).length < sides.length; t++) { const now = {}; for (const s of sides) { const real = fingertips(r, s)[2]; if (felt[s] === undefined && load(r, s).some((v, i) => Math.abs(v - rest[s][i]) > .006)) { felt[s] = real; low[s] += .001; } if (felt[s] === undefined && real > z - .03 && low[s] > real - .008) low[s] -= .0006; now[s] = S(s, low[s], WIDE); } drive(r, now); yield; }
    const h = Object.values(felt); if (!h.length) throw new SkillError('The fingers did not feel a table under the cloth.'); floor = M.table = Math.min(...h);
    if (sides.some(s => grabs[s].open)) yield* glide(r, Object.fromEntries(sides.map(s => [s, [Object.assign(S(s, floor + .012), { time: .2 })]])), { settle: 0 });
  } else yield* glide(r, Object.fromEntries(sides.map(s => [s, [S(s, floor + hover), Object.assign(S(s, floor + .006), { time: .3 })]])));
  const trim = {}, end = Object.fromEntries(sides.map(s => [s, grabs[s].gap ?? shut(grabs[s].layers ?? 1)]));
  yield* glide(r, Object.fromEntries(sides.map(s => [s, [Object.assign(S(s, floor + clear), { time: .35 }), Object.assign(S(s, floor + clear, end[s]), { time: .75 })]])), { trim, settle: .04 });
  return floor;
}
/** Let go with a small opening while rising, then open wide clear of the cloth, so nothing is dragged. */
export function* release(r, sides, rise = .07, slip = .022) { const M = mem(r); yield* glide(r, Object.fromEntries(sides.map(s => { const a = M.at[s]; return [s, [at(a, a[2] + .001, a[3], a[5] + slip, a[4], .14, a[6]), at(a, a[2] + .035, a[3], a[5] + slip * 1.6, a[4], .22, a[6]), at(a, a[2] + rise, a[3], WIDE, a[4], undefined, a[6])]]; })), { settle: 0 }); }

/** Cloth is between the tips when they stay farther apart than bare rubber on rubber would. */
export const holding = (r, side) => thickness(r, side) > .0222;
/** How hard the cloth between finger and thumb pushes them apart, N m, from the motors. Empty: under .03. */
export const squeeze = (r, side) => Math.abs(r.m[`${side}_hand_index_0_joint`].torque) + Math.abs(r.m[`${side}_hand_thumb_1_joint`].torque);
/**
 * Pinch, lift a little and feel whether every layer came along; a hand that missed lets go and tries again a few millimetres further in.
 * Returns how many tries each hand needed.
 */
export function* grab(r, grabs, { clear, tries = 4, lift = .05, need = null, step = .004, along = [0, 0], firm = .003 } = {}) {
  const M = mem(r), used = {}; let left = Object.keys(grabs), floor;
  for (let k = 0; k < tries; k++) {
    const g = Object.fromEntries(left.map(s => { const a = grabs[s], d = step * [0, 1, -1, 2][k % 4]; return [s, { ...a, p: [a.p[0] + d * (a.into?.[0] ?? 0), a.p[1] + d * (a.into?.[1] ?? 0)] }]; }));
    floor = yield* pinch(r, g, { clear }); yield* glide(r, Object.fromEntries(left.map(s => { const a = M.at[s]; const hold = Math.max(.0125, a[5] - firm); return [s, [at(a, a[2], a[3], hold, a[4], .1), at(add(a, along), floor + lift, a[3], hold, a[4], .3)]]; })), { settle: .1 });
    for (const s of left) used[s] = k + 1;
    const miss = left.filter(s => (grabs[s].layers ?? 1) > 1 ? squeeze(r, s) < (need ?? .11) : thickness(r, s) < .0212); if (!miss.length) return { floor, used };
    if (k < tries - 1) yield* release(r, miss, .03); left = miss;
  }
  return { floor, used, missed: left };
}

// ---------- folding ----------
const sub = (a, b) => [a[0] - b[0], a[1] - b[1]], add = (a, b, k = 1) => [a[0] + b[0] * k, a[1] + b[1] * k], mid = (a, b) => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], unit = v => { const l = Math.hypot(...v) || 1; return [v[0] / l, v[1] / l]; };
/** Name the four corners of an outline as the robot sees them: near left, near right, far right, far left. */
export function orient(r, corners) {
  const b = r.base(), c = Math.cos(b.yaw), s = Math.sin(b.yaw), L = corners.map(p => ({ p: [p[0], p[1]], f: (p[0] - b.x) * c + (p[1] - b.y) * s, l: -(p[0] - b.x) * s + (p[1] - b.y) * c })), cf = L.reduce((t, q) => t + q.f, 0) / 4, cl = L.reduce((t, q) => t + q.l, 0) / 4;
  L.sort((a, b) => Math.atan2(a.l - cl, a.f - cf) - Math.atan2(b.l - cl, b.f - cf)); let best = 0, low = 1e9; for (let k = 0; k < 4; k++) { const v = L[k].f + L[(k + 1) % 4].f; if (v < low) { low = v; best = k; } } const A = L[best], B = L[(best + 1) % 4], C = L[(best + 2) % 4], D = L[(best + 3) % 4];
  return A.l > B.l ? { nl: A.p, nr: B.p, fr: C.p, fl: D.p } : { nr: A.p, nl: B.p, fl: C.p, fr: D.p };
}
/** Fold the near edge over onto the far edge with both hands. Returns the new outline corners as expected. */
export function* foldAway(r, corners, { layers = 1, inset = .028, edge = .025, still = '', over = .01, reach: beyond = 0, slip = .022, fwd = .04, firm, open, turn = 0, lean = 1.1, clear = layers > 1 ? -.0005 : .0003, tries } = {}) {
  const o = orient(r, corners), ahead = unit(sub(mid(o.fl, o.fr), mid(o.nl, o.nr))), side = unit(sub(o.nl, o.nr)), heading = Math.atan2(ahead[1], ahead[0]), depth = Math.hypot(...sub(mid(o.fl, o.fr), mid(o.nl, o.nr)));
  const hd = { left: heading - turn, right: heading + turn }, p = { left: add(add(o.nl, side, -inset), ahead, edge), right: add(add(o.nr, side, inset), ahead, edge) }, { floor, missed } = yield* grab(r, { left: { p: p.left, heading: hd.left, layers, still, open, into: ahead }, right: { p: p.right, heading: hd.right, layers, still, open, into: ahead } }, { along: ahead.map(v => v * fwd), firm, clear, tries });
  if (missed) { yield* release(r, SIDES); throw new SkillError(`The ${missed.join(' and ')} hand could not pick up the near edge. Measure the corners again.`); }
  const M = mem(r), H = depth / 2, far = depth - 2 * edge + beyond, path = {};
  for (const s of SIDES) path[s] = [[.18, .5, .1], [.5, .86, .6], [.84, .6, 1]].map(([f, h, k]) => at(add(p[s], ahead, far * f), floor + H * h, hd[s], M.at[s][5], LEVEL + (lean - LEVEL) * k)).concat([at(add(p[s], ahead, far + over), floor + .026, hd[s], M.at[s][5], lean, .3), at(add(p[s], ahead, far), floor + .004 + layers * LAYER, hd[s], M.at[s][5], lean, .28)]);
  yield* glide(r, path); yield* release(r, SIDES, .07, slip);
  return [mid(o.nl, o.fl), mid(o.nr, o.fr), o.fr, o.fl];
}
/** Fold one short end over onto the other with one hand. from: 'left' or 'right' end. */
export function* foldAcross(r, corners, { layers = 2, from = 'left', edge = .025, still = '', over = .018, reach: beyond = 0, slip = .022, lean = LEVEL, clear = layers > 1 ? -.0005 : .0003, firm } = {}) {
  const hand = from === 'left' ? 'right' : 'left', other = from, o = orient(r, corners), a = from === 'left' ? mid(o.nl, o.fl) : mid(o.nr, o.fr), b = from === 'left' ? mid(o.nr, o.fr) : mid(o.nl, o.fl), dir = unit(sub(b, a)), L = Math.hypot(...sub(b, a)), out = Math.atan2(-dir[1], -dir[0]), yaw = r.base().yaw;
  const turn = out - Math.sign(Math.atan2(Math.sin(out - yaw), Math.cos(out - yaw))) * .25, p = add(a, dir, edge), M = mem(r), floor0 = M.table ?? .78; M.at[other] = M.at[other]; const park = at(place(r, .22, other === 'left' ? .3 : -.3), floor0 + .28, yaw);
  yield* glide(r, { [hand]: [at(p, floor0 + .16, turn)], [other]: [park] }); const { floor, missed } = yield* grab(r, { [hand]: { p, heading: turn, layers, still, into: dir } }, { clear, firm, along: dir.map(v => v * .04) });
  if (missed) { yield* release(r, [hand]); throw new SkillError(`The ${hand} hand could not pick up the folded end. Measure the corners again.`); }
  const g = M.at[hand][5], H = L / 2, far = L - 2 * edge + beyond; yield* glide(r, { [hand]: [[.18, .5, .1], [.5, .86, .6], [.84, .6, 1]].map(([f, h, k]) => at(add(p, dir, far * f), floor + H * h, turn, g, LEVEL + (lean - LEVEL) * k)).concat([at(add(p, dir, far + over), floor + .026 + layers * LAYER, turn, g, lean, .3), at(add(p, dir, far), floor + .004 + layers * LAYER, turn, g, lean, .28)]) });
  yield* release(r, [hand], .07, slip); return from === 'left' ? [mid(o.nl, o.nr), o.nr, o.fr, mid(o.fl, o.fr)] : [o.nl, mid(o.nl, o.nr), mid(o.fl, o.fr), o.fl];
}
/**
 * Fold one short end over onto the other with both hands, so the whole end stays straight: the hand of that side takes the near corner pointing
 * ahead, the other one reaches over to the far corner pointing out to the side.
 */
export function* foldSide(r, corners, { layers = 2, from = 'left', edge = .025, inset = .03, over = .012, slip = .022, tilt = .25, still = '', gap, clear = layers > 1 ? -.0005 : .0003, tries = 4, only, firm } = {}) {
  const L = from === 'left', near = from, far = L ? 'right' : 'left', o = orient(r, corners), n0 = L ? o.nl : o.nr, f0 = L ? o.fl : o.fr, a = mid(n0, f0), b = L ? mid(o.nr, o.fr) : mid(o.nl, o.fl), dir = unit(sub(b, a)), up = unit(sub(f0, n0)), len = Math.hypot(...sub(b, a)), M = mem(r);
  const ahead = Math.atan2(up[1], up[0]), out = Math.atan2(-dir[1], -dir[0]) + (L ? -tilt : tilt), h = { [near]: ahead, [far]: out }, p = { [near]: add(add(n0, dir, inset), up, edge), [far]: add(add(f0, dir, edge), up, -inset) };
  const floor0 = M.table ?? .78, y = r.base().yaw; yield* glide(r, { [near]: [at(add(p[near], up, -.02), floor0 + .12, h[near])], [far]: [at(add(p[far], up, .04), floor0 + .12, h[far])] }, { settle: 0 });
  const { floor, missed, used } = yield* grab(r, { [near]: { p: p[near], heading: h[near], layers, still, gap, into: up }, [far]: { p: p[far], heading: h[far], layers, still, gap, into: dir } }, { clear, tries, firm, along: dir.map(v => v * .04) }), H = len / 2, path = {}, go = { [near]: len - 2 * inset, [far]: len - 2 * edge }; if (only) return { ...h, used, missed };
  if (missed) { yield* release(r, SIDES); throw new SkillError(`The ${missed.join(' and ')} hand could not pick up the folded end. Measure the corners again.`); }
  for (const s of SIDES) path[s] = [[.18, .5], [.5, .86], [.84, .6]].map(([f, z]) => at(add(p[s], dir, go[s] * f), floor + H * z, h[s], M.at[s][5])).concat([at(add(p[s], dir, go[s] + over), floor + .026 + layers * LAYER, h[s], M.at[s][5], LEVEL, .3), at(add(p[s], dir, go[s]), floor + .004 + layers * LAYER, h[s], M.at[s][5], LEVEL, .28)]);
  yield* glide(r, path); yield* release(r, SIDES, .07, slip);
  return L ? [mid(o.nl, o.nr), o.nr, o.fr, mid(o.fl, o.fr)] : [o.nl, mid(o.nl, o.nr), mid(o.fl, o.fr), o.fl];
}

// ---------- out of the basket ----------
/**
 * Pinch the heap at a high point p = [x, y, z] from above and lift one cloth clear. Feels by the finger motors whether something is held.
 */
export function* grabHeap(r, side, p, { heading = r.base().yaw + (side === 'left' ? 1.25 : -1.25), depth = .04, up = 1.2, tries = 3, firm = .0165, to = null } = {}) {
  const M = mem(r);
  for (let k = 0; k < tries; k++) {
    const h = heading + [0, .3, -.3][k % 3], d = depth + .008 * k; yield* glide(r, { [side]: [at(p, p[2] + .10, h), at(p, p[2] - d, h, WIDE, LEVEL, .3)] }, { settle: 0, arrive: .8 });
    yield* glide(r, { [side]: [at(p, p[2] - d, h, .023, LEVEL, .4), at(p, p[2] - d, h, firm, LEVEL, .1)] }, { settle: .06 });
    yield* glide(r, { [side]: [at(p, p[2] + .12, h, firm), at(to ?? p, up, h, firm)] }, { settle: .3 }); if (thickness(r, side) > .0172) return { tries: k + 1 }; // empty fingers would be shut by now
    yield* release(r, [side], .02);
  }
  throw new SkillError('Nothing stayed between the fingers. Look at the heap again and choose a fold that stands up.');
}

// ---------- in the air ----------
const SIDEWAYS = 1.45, inward = (r, side, y = r.base().yaw) => { const m = side === 'right' ? 1 : -1; return [-Math.sin(y) * m, Math.cos(y) * m]; };
/** Move a hand that holds cloth, keeping its grip. */
export function* carryTo(r, moves, opts) { const M = mem(r); yield* glide(r, Object.fromEntries(Object.entries(moves).map(([s, m]) => { const a = M.at[s]; return [s, [at(m.p ?? a, m.z ?? a[2], m.heading ?? a[3], m.gap ?? a[5], m.tilt ?? a[4], m.time, m.roll ?? a[6])]]; })), opts); }
/**
 * Take a hanging corner p = [x, y, z] with the palm facing inward: the hand comes from its own side, finger in front and thumb behind the cloth.
 * z is the lowest point of the corner. Returns true when the motors feel cloth between the tips.
 */
export function* takeCorner(r, side, p, { heading = null, deep = 0, above = 0, firm = .0165, again = null, enter = .4 } = {}) {
  const yaw = r.base().yaw, out = side === 'right' ? 1 : -1, M = mem(r), other = side === 'right' ? 'left' : 'right';
  // of the ways to come in, take the one the arm reaches best while the other hand stays where it is
  if (heading === null) { let best = 9; for (const t of [0, .4, .8, 1.2]) { const goals = { [side]: pose(side, [p[0], p[1], p[2] - TIP, yaw + out * t, 0, WIDE, SIDEWAYS]) }; if (M.at[other]) goals[other] = pose(other, M.at[other]); const { miss } = reach(r, goals, r.cmd, 50); if (miss < best - .004) { best = miss; heading = yaw + out * t; } } }
  const n = inward(r, side, heading); let q = add(p, n, deep), z = p[2] + above - TIP; const fix = [0, 0, 0];
  const S = (gap, time, back = 0) => at(add([q[0] + fix[0], q[1] + fix[1]], n, -back), z + fix[2], heading, gap, 0, time, SIDEWAYS);
  // stop short of the cloth, read from the motors how far the arm hangs off, and correct that on the way in
  yield* glide(r, { [side]: [S(WIDE, undefined, .09)] }, { settle: .1, arrive: .6 });
  const learn = back => { const now = fingertips(r, side, WIDE), want = add(q, n, -back); [want[0] - now[0], want[1] - now[1], z - now[2]].forEach((e, i) => { fix[i] = clamp(fix[i] + e, -.06, .06); }); };
  learn(.09); if (again) { const p2 = again(); if (p2) { q = add(p2, n, deep); z = p2[2] + above - TIP; } }
  yield* glide(r, { [side]: [S(WIDE, enter)] }, { settle: .1 }); learn(0); yield* glide(r, { [side]: [S(WIDE, .2)] }, { settle: .1 });
  yield* glide(r, { [side]: [S(.023, .35), S(firm, .1)] }, { settle: .12 }); return holding(r, side);
}
/** Open a hand and draw it back to its own side. */
export function* drop(r, side, back = .10) { const M = mem(r), a = M.at[side], n = inward(r, side); yield* glide(r, { [side]: [at(a, a[2], a[3], .045, a[4], .22, a[6]), at(add(a, n, -back), a[2], a[3], WIDE, a[4], .3, a[6])] }, { settle: 0 }); }
/**
 * Lay a hanging cloth out flat. hands = {side: p}: where each holding hand ends on the table; dir = the way the hands travel (from the low end of
 * the cloth towards the hands); length = how far the cloth hangs below the fingertips, seen by the camera. The low end touches down first and the
 * hands follow a quarter circle, so the cloth is laid under light tension instead of being dropped.
 */
export function* spreadOut(r, hands, dir, length, { heading, pull = .02, low = .012, speed = .5, high = 1.3, keep = false } = {}) {
  const M = mem(r), floor = M.table ?? .78, sides = Object.keys(hands), path = {}, top = Math.min(floor + length + .015, high);
  for (const s of sides) { const a = M.at[s], h = heading?.[s] ?? a[3], from = add(hands[s], dir, -length), P = (k, z, t, tilt = LEVEL) => at(add(from, dir, k), z, h, a[5], tilt, t, 0);
    path[s] = [P(0, Math.max(a[2], top)), P(0, top), ...[.35, .7, 1.05, 1.35].map(q => P(length * Math.sin(q), floor + low + (top - floor - low) * Math.cos(q))), P(length + pull, floor + low)]; }
  yield* glide(r, path, { speed, settle: .15 }); if (!keep) yield* release(r, sides);
}
