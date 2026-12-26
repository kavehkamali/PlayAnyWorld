// Cloth held in the air: show it to the camera, take a second spot of it with the other hand, pull it taut, lay it down.
// Inputs are the motors and what the head cameras measured. Fixed numbers are properties of the robot (BODY) or follow from its geometry.
import { BODY, meeting } from './grasp.js';
import { SkillError, TICK } from './controller.js';
import { handRotation, clamp, smooth, wrap } from './math.js';

const SIDES = ['left', 'right'], sub = (a, b) => a.map((v, i) => v - b[i]), dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], len = a => Math.hypot(...a), unit = a => { const l = len(a) || 1; return a.map(v => v / l); };
const turn = (R, v) => [0, 1, 2].map(i => R[3 * i] * v[0] + R[3 * i + 1] * v[1] + R[3 * i + 2] * v[2]);
export const other = s => s === 'left' ? 'right' : 'left', sign = s => s === 'left' ? 1 : -1;
/** A point f metres ahead of the base and l metres to its left, at height z. */
const spot = (arm, f, l, z) => { const b = arm.base(), c = Math.cos(b.yaw), s = Math.sin(b.yaw); return [b.x + f * c - l * s, b.y + f * s + l * c, z]; };
/** Where the closed fingertips of a hand are, by its motors. */
export const tipsAt = (arm, side) => { const h = arm.handPose(side), c = turn(h.R, meeting(arm, side)); return h.p.map((v, i) => v + c[i]); };
/** Hand place that brings the closed fingertips to t. */
const handFor = (arm, side, t, R) => sub(t, turn(R, meeting(arm, side)));
/** Fingers ahead, palm turned down by roll: 0 faces the other hand, a quarter turn faces the floor. */
const facing = (arm, side, { w = 0, pitch = 0, roll = 0 } = {}) => handRotation(arm.base().yaw - sign(side) * w, pitch, sign(side) * roll);

/** Remember how a hand holds the cloth, so that carrying and laying down know it. */
function holds(arm, side) { const h = arm.handPose(side), b = arm.base(); Object.assign(arm.hold[side], { R: h.R, R0: h.R, yaw: b.yaw }); }

/** Bring the held cloth in front of the head camera and let it hang freely. The other hand lets go of it. */
export function* holdUp(arm, side) {
  arm.pair = null;
  if (!arm.hold[side]?.soft) throw new SkillError(`The ${side} hand holds no cloth.`);
  const o = other(side), up = { LZ_mt_Joint: .19, LZ_it_Joint: .19, Yaw_Joint: 0, torso_Joint: 0 }; if (arm.hold[o]?.soft) yield* arm.letGo(o);
  yield* arm.joints(up, .12); /* a small quick turn of the body whips the outstretched hand, and the cloth out of it */ if (!arm.hold[o]) yield* arm.leave(o); // stand up straight, slowly, then tuck the free arm
  const now = arm.handPose(side).R, bent = R => Math.acos(clamp((R.reduce((a, v, i) => a + v * now[i], 0) - 1) / 2, -1, 1)); // turning the wrist works the cloth out from between the fingertips
  let best = null; for (const f of [.42, .48, .54]) for (const z of [1.5, 1.42, 1.34, 1.26]) for (const roll of [.5, .9, 1.3]) for (const w of [0, .5]) for (const pitch of [0, -.4, -.8]) { const R = facing(arm, side, { w, roll, pitch }), p = handFor(arm, side, spot(arm, f, sign(side) * .1, z), R), e = arm.ik(side, p, R, arm.cmd, 120); if (e.ep > .015 || e.er > .15) continue; const v = 3 * Math.abs(f - .48) - z + .1 * w - .05 * pitch + .2 * bent(R); if (!best || v < best.v) best = { v, p, R }; }
  if (!best) throw new SkillError('The arm cannot hold it up here. Drive to a freer place.');
  yield* arm.hand(side, best.p, best.R, { speed: .2, tol: .03 }); yield* arm.wait(1.2);
  if (!arm.keeps(side)) { arm.hold[side] = null; throw new SkillError('The cloth slipped out of the fingertips. Look where it is.'); } holds(arm, side); return { hangs_freely: true };
}

/** Best way for a free hand to pinch hanging cloth at a measured spot, coming from outside its edge with a fingertip on either side. */
/** still: joint positions the holding arm will have by then. */
export function airGrip(arm, side, o, deep = 3, still = arm.cmd) {
  const s = [o.x, o.y, o.z], near = o.points.filter(p => len(sub(p, s)) < .05), wide = o.points.filter(p => len(sub(p, s)) < .11); const why = { near: near.length, reach: 0, from: 0, arms: 0, hand: 0 }; (arm.refused ??= []).push(why); if (near.length < 8) return null;
  // the way the cloth faces there: the direction in which its points spread least
  const c = [0, 1, 2].map(k => near.reduce((a, p) => a + p[k], 0) / near.length), M = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]; for (const p of near) { const d = sub(p, c); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) M[i][j] += d[i] * d[j]; }
  const tr = M[0][0] + M[1][1] + M[2][2]; let n = [Math.cos(arm.base().yaw), Math.sin(arm.base().yaw), .1]; for (let k = 0; k < 60; k++) n = unit(n.map((v, i) => tr * v - dot(M[i], n)));
  const g = [0, 1, 2].map(k => wide.reduce((a, p) => a + p[k], 0) / wide.length), d = sub(g, s), flat = sub(d, n.map(v => v * dot(d, n))), sure = len(flat) > .008, into = sure ? unit(flat) : [0, 1, 0].map((_, i) => [Math.sin(arm.base().yaw) * sign(side), -Math.cos(arm.base().yaw) * sign(side), 0][i]);
  // go inwards along the cloth as measured, step by step, since hanging cloth curves
  let at = s; for (let k = 0; k < deep; k++) { const next = at.map((v, i) => v + into[i] * BODY.tip), N = o.points.filter(p => len(sub(p, next)) < 2 * BODY.tip); at = N.length < 5 ? next : [0, 1, 2].map(i => { const m = N.reduce((a, p) => a + sub(p, next)[i], 0) / N.length; return next[i] + m; }).map((v, i, m) => { const off = sub(m, next), a = dot(off, into); return v - a * into[i]; }); }
  const C = meeting(arm, side), down = Math.sign(C[1]) || 1, held = []; for (const q of SIDES) if (q !== side && arm.hold[q]) { arm.armsApart(still); const h = arm.handPose(q, arm.ghost); for (const e of arm.spheres(q, arm.hold[q].shut || {})) held.push({ p: turn(h.R, e.p).map((v, i) => v + h.p[i]), r: e.r }); }
  const found = []; for (let w = -.5; w <= 1.3; w += .3) for (let pitch = -.6; pitch <= 1.2; pitch += .3) for (let roll = -.6; roll <= 1.8; roll += .3) { const R = facing(arm, side, { w, pitch, roll }), x = [R[0], R[3], R[6]], a = turn(R, [0, down, 0]), v = 2.5 * (1 - Math.abs(dot(x, n))) + (1 - dot(a, into)); if (v < 2) found.push({ v, R, a, w, pitch, roll }); }
  found.sort((a, b) => a.v - b.v); Object.assign(why, { ways: found.length, at: at.map(v => +v.toFixed(3)), n: n.map(v => +v.toFixed(2)), into: into.map(v => +v.toFixed(2)) }); let best = null; const t = { one: true, mid: BODY.mid, deep: BODY.deep, thumb: 0 }, half = arm.opening(side, true) * .95, open = arm.tips(side, BODY.mid - half, BODY.mid + half, t), S = arm.spheres(side, open);
  for (const f of found.slice(0, 160)) { if (best && f.v >= best.v) break; const p = handFor(arm, side, at, f.R), e = arm.ik(side, p, f.R, arm.cmd, 120, false); if (e.ep > .008 || e.er > .2) { why.reach++; continue; } const from = p.map((v, i) => v - into[i] * BODY.clear), u = arm.ik(side, from, f.R, e.q, 120); if (u.ep > .03) { why.from++; continue; }
    const mine = z => ({ ...still, ...Object.fromEntries(Object.entries(z).filter(([n]) => n.startsWith(side))) }), room = Math.min(arm.armsApart(mine(e.q)), arm.armsApart(mine(u.q))); if (room < BODY.tip) { why.arms++; continue; } // the arms must not push each other
    let bad = 4 * Math.max(0, 2 * BODY.shell - room); const B = S.map(q => ({ c: turn(f.R, q.p).map((v, i) => v + p[i]), r: q.r, tip: q.out > 0 })); for (const q of B) { if (held.some(h => len(sub(h.p, q.c)) < h.r + q.r + BODY.see)) { bad = 9; break; } } if (bad >= 9) { why.hand++; continue; } for (const q of B) if (!q.tip && wide.some(x => len(sub(x, q.c)) < q.r)) bad += .02;
    const v = f.v + bad + e.er + 3 * Math.abs(e.q.LZ_mt_Joint + e.q.LZ_it_Joint - arm.cmd.LZ_mt_Joint - arm.cmd.LZ_it_Joint); if (!best || v < best.v) best = { v, R: f.R, a: f.a, p, from, open, t: { ...t, a: BODY.mid - half, b: BODY.mid + half }, w: f.w, pitch: f.pitch, roll: f.roll }; }
  return best && { ...best, n, into, sure, at };
}
/** Bring a free hand near a spot of the hanging cloth, fingertips open, a hand's gap away from it. */
export function* comeNear(arm, side, o) {
  if (arm.hold[side]) throw new SkillError(`The ${side} hand already holds something.`); const g = arm.air = airGrip(arm, side, o); if (!g) throw new SkillError('This hand cannot come to that spot of the hanging cloth from outside. Choose another corner, or hold the cloth up with the other hand.');
  yield* arm.clear(side, Math.max(1.12, g.from[2]), { LZ_mt_Joint: arm.cmd.LZ_mt_Joint, LZ_it_Joint: arm.cmd.LZ_it_Joint }); yield* arm.together(arm.joints(g.open, 2.5), arm.hand(side, g.from, g.R, { speed: .25, tol: .035 })); yield* arm.wait(.6);
}
/** How far a patch of cloth has gone between two measurements: the shift that lays the old points around s best over the new ones. */
export function shifted(s, old, now, d = [0, 0, 0]) {
  const P = old.filter(p => len(sub(p, s)) < .1), step = Math.max(1, Math.floor(P.length / 120)), A = P.filter((_, i) => i % step === 0); if (A.length < 10 || now.length < 10) return d;
  for (let it = 0; it < 12; it++) { const m = A.map(p => { const q = p.map((v, i) => v + d[i]); let b = 9, e = null; for (const n of now) { const f = (n[0] - q[0]) ** 2 + (n[1] - q[1]) ** 2 + (n[2] - q[2]) ** 2; if (f < b) { b = f; e = n; } } return { b, e: sub(e, q) }; }).sort((a, b) => a.b - b.b).slice(0, Math.ceil(.7 * A.length)); const c = [0, 1, 2].map(k => m.reduce((a, q) => a + q.e[k], 0) / m.length); d = d.map((v, i) => v + c[i]); if (len(c) < 5e-4) break; }
  return d;
}
/** Close in on a freshly measured spot and pinch. Tells whether real cloth is between the tips; if not, the hand is back at its gap. */
export function* closeOn(arm, side, o, deep = 3) {
  const g = arm.air = airGrip(arm, side, o, deep); if (!g) return false; yield* arm.hand(side, g.from, g.R, { speed: .25, tol: .035 }); yield* arm.hand(side, g.p, g.R, { speed: .14, tol: .015 }); yield* arm.wait(.1);
  yield* arm.nibble(side, g.t); const gap = arm.between(side, true); (arm.nips ??= []).push(+gap.toFixed(4)); arm.nipped = { air: true, gap };
  if (gap <= BODY.hem) { yield* arm.joints(g.open, 2.5); yield* arm.hand(side, g.from, g.R, { speed: .2, tol: .05 }); yield* arm.wait(.6); return false; }
  yield* arm.tighten(side, g.t); const shut = {}; for (const f of ['thumb_0', 'thumb_1', 'thumb_2', 'index_0', 'index_1', 'middle_0', 'middle_1']) { const k = `${side}_hand_${f}_joint`; shut[k] = arm.m[k].pos; }
  arm.hold[side] = { soft: true, one: true, open: g.open, shut, off: [0, 0], back: [-g.a[0], -g.a[1], -g.a[2]], r: 0, top: 0, below: 0 }; holds(arm, side); return true;
}
/** Where the holding hand should bring the cloth so that the free hand gets to the chosen spot with ease: the arms decide, by their own reach. Returns the way to go. */
export function present(arm, side, o) {
  const o2 = other(side), h = arm.handPose(o2), T = tipsAt(arm, o2), b = arm.base(), c = Math.cos(b.yaw), k = Math.sin(b.yaw);
  // hanging cloth follows the hand that holds it: shift it, or turn it about the upright line through the fingertips
  const spun = (p, t) => { const x = p[0] - T[0], y = p[1] - T[1], C = Math.cos(t), S = Math.sin(t); return [T[0] + C * x - S * y, T[1] + S * x + C * y, p[2]]; }, wrist = t => { const C = Math.cos(t), S = Math.sin(t), R = h.R; return [C * R[0] - S * R[3], C * R[1] - S * R[4], C * R[2] - S * R[5], S * R[0] + C * R[3], S * R[1] + C * R[4], S * R[2] + C * R[5], R[6], R[7], R[8]]; };
  const move = (d, t) => { const f = p => spun(p, t).map((v, i) => v + d[i]), a = f([o.x, o.y, o.z]); return { x: a[0], y: a[1], z: a[2], points: o.points.map(f), around: [] }; };
  const search = (t, F, L, Z, tries) => { const at = spun([o.x, o.y, o.z], t), p0 = spun(h.p, t), R = wrist(t), ways = []; let best = null;
    for (const f of F) for (const l of L) for (const z of Z) { const u = -l * sign(side), d = [f * c - u * k, f * k + u * c, z], e = arm.ik(o2, p0.map((v, i) => v + d[i]), R, arm.cmd, t ? 80 : 40, true); if (e.ep > .012 || e.er > .25) continue; const q = at.map((v, i) => v + d[i]), a = arm.ahead(q), hid = arm.hides(o2, e.q, q) ? .5 : 0; ways.push({ d, q: e.q, hid, v: hid + Math.hypot(a.f - .42, a.l - sign(side) * .08, .7 * (q[2] - 1.12)) + .2 * len(d) }); }
    ways.sort((x, y) => x.v - y.v); if (!t) ways.unshift({ d: [0, 0, 0], v: 0, q: arm.cmd, hid: arm.hides(o2, arm.cmd, at) ? .5 : 0 });
    for (const w of ways.slice(0, tries)) { const g = airGrip(arm, side, move(w.d, t), 3, w.q); if (!g) continue; const v = g.v + len(w.d) + w.hid + .3 * Math.abs(t); if (!best || v < best.v) best = { v, d: w.d, t, p: p0.map((x, i) => x + w.d[i]), R }; } return best; };
  let best = search(0, [-.12, -.06, 0, .06, .12], [-.24, -.16, -.08, 0, .08], [-.08, 0, .08, .16], 6);
  if (!best) for (const t of [.6, -.6, 1.2, -1.2]) { const g = search(t, [-.08, 0, .08], [-.16, -.08, 0], [0, .08], 3); if (g && (!best || g.v < best.v)) best = g; if (best && Math.abs(t) === .6 && t < 0) break; } // it hangs edge on: turn it to face the free hand
  return best && { ...best, o: move(best.d, best.t), spin: p => spun(p, best.t) };
}
/** The holding hand feels nothing between its tips any more: say so. */
function lost(arm, s) { if (arm.keeps(s)) return; arm.hold[s] = null; throw new SkillError(`The cloth slipped out of the ${s} hand. Look where it is and grab it again.`); }
/** Pinch hanging cloth, looking again from close by: cloth on one pinch turns and swings while the other arm comes. */
export async function takeHung(arm, eyes, side, o) {
  const o2 = other(side), what = q => ({ x: q.point[0], y: q.point[1], z: q.point[2], points: q.points, around: [] }), by = (p, d) => p.map((v, i) => v + d[i]), P = present(arm, side, what(o)); arm.nips = [];
  if (!P) throw new SkillError('This hand cannot come to that spot of the hanging cloth from outside. Choose another corner, or hold the cloth up with the other hand.');
  let T = tipsAt(arm, o2), old = P.t ? { ...o, point: P.spin(o.point), points: o.points.map(P.spin) } : o; if (len(P.d) > .02 || P.t) await arm.run((function* () { yield* arm.hand(o2, P.p, P.R, { speed: .2, tol: .03 }); })()); await arm.run(arm.wait(.8));
  const move = d => ({ ...old, point: by(old.point, d), points: old.points.map(p => by(p, d)) });
  // measure the spot once more while the cloth hangs still and the free hand is out of the picture
  const measure = async () => { for (let i = 0; i < 6; i++) { const was = old.point; await once(); if (i && len(sub(old.point, was)) < 2 * BODY.see) break; await arm.run(arm.wait(.35)); } }; // until it no longer swings
  const once = async () => {
    await eyes.look('head'); const now = tipsAt(arm, o2), d0 = sub(now, T), n = await seen(arm, eyes), to = by(old.point, d0), close = f => { let e = n.points[0], best = 1e9; for (const q of n.points) { const v = f(q); if (v < best) { best = v; e = q; } } return e; }; T = now;
    if (n.points.length < 40) { old = move(d0); return; }
    // it hangs from the same hand, so it keeps its shape: the chosen corner is the sharp point nearest to where that corner should be now
    const at = o.corner ? n.tips.map(t => close(q => { const e = eyes.pixel(q); return e ? Math.hypot(e[0] - t.x, e[1] - t.y) : 1e9; })).sort((a, b) => len(sub(a, to)) - len(sub(b, to)))[0] : null, hit = at && len(sub(at, to)) < BODY.clear; old = { ...old, point: hit ? at : close(q => len(sub(q, to))), points: n.points }; (arm.went ??= []).push(['measure', +len(sub(old.point, to)).toFixed(3), !!hit]);
  };
  for (let k = 0; k < 4 && arm.keeps(o2); k++) {
    if (k % 2 === 0) { if (k) { await arm.run(arm.leave(side)); await arm.run(arm.wait(.8)); } await measure(); await arm.run(comeNear(arm, side, what(old))); } // two misses: the cloth has been pushed about, so start again with a fresh look
    // the hand now hides a part of the cloth: keep the shape seen before and only follow how far it has swung
    await eyes.look('head'); const now = tipsAt(arm, o2), d0 = sub(now, T), n = await seen(arm, eyes), d1 = n.points.length > 40 ? shifted(old.point, old.points, n.points, d0) : d0, d = len(sub(d1, d0)) < 4 * BODY.tip ? d1 : d0; old = move(d); T = now; arm.went.push([d1, d0]);
    if (await arm.run(closeOn(arm, side, what(old), 4 + k % 2))) { arm.hold[side].tone = arm.hold[o2]?.tone ?? o.tone; return { cloth_between_fingertips: true, tries: k + 1 }; }
  }
  await arm.run(arm.leave(side)); lost(arm, o2); throw new SkillError('The fingertips only met at the very edge of the hanging cloth. Look and choose a spot a little further inside.');
}

/** Both hands side by side: tips w apart, f ahead, at height z, moved there together. */
function pair(arm, f, l, w, z, o) { return Object.fromEntries(SIDES.map(s => { const R = facing(arm, s, o); return [s, { p: handFor(arm, s, spot(arm, f, l + sign(s) * w / 2, z), R), R }]; })); }
function reachPair(arm, P, tol = .02, q0 = arm.cmd) { let q = { ...q0 }, worst = 0; for (let k = 0; k < 4; k++) for (const s of SIDES) { const g = arm.ik(s, P[s].p, P[s].R, q, 60, k > 0); q = { ...q, ...g.q }; } for (const s of SIDES) worst = Math.max(worst, arm.ik(s, P[s].p, P[s].R, q, 0, true).ep); return { q, worst, ok: worst < tol }; }
/** Where both hands are being sent right now, by the joint commands and the robot's own dimensions. */
function sentTo(arm) { const g = arm.ghost; g.qpos.set(arm.me.qpos); for (const n in arm.J) if (!n.includes('Wheel')) g.qpos[arm.J[n].q] = arm.cmd[n]; arm.mj.mj_kinematics(arm.model, g); return Object.fromEntries(SIDES.map(s => [s, arm.handPose(s, g)])); }
/** Turned part of the way from A to B. */
const partWay = (A, B, k) => { const m = A.map((v, i) => v + (B[i] - v) * k), col = i => [m[i], m[i + 3], m[i + 6]], x = unit(col(0)), y0 = col(1), y = unit(sub(y0, x.map(v => v * dot(x, y0)))), z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]; return [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]]; };
/** An arm that ended up with a twisted elbow finds no way to a pose it can reach: solve again from the resting posture. Only if the arms stay clear of each other and the cloth is not stretched on the way there. */
function unwind(arm, P, q0, wide) {
  for (const sides of [['left'], ['right'], SIDES]) {
    const g = reachPair(arm, P, .035, Object.assign({ ...q0 }, ...sides.map(s => arm.restArm(s)))); if (!g.ok) continue; let fine = true;
    for (let k = 1; k <= 8 && fine; k++) { const q = Object.fromEntries(Object.keys(g.q).map(n => [n, q0[n] + (g.q[n] - q0[n]) * k / 8])); if (arm.armsApart(q) < BODY.tip) fine = false; else { const T = SIDES.map(s => { const h = arm.handPose(s, arm.ghost), c = turn(h.R, meeting(arm, s)); return h.p.map((v, i) => v + c[i]); }); if (len(sub(T[0], T[1])) > wide) fine = false; } }
    if (fine) return g;
  }
  return null;
}
/** Drive both hands along a path of pairs in one flowing move. The fingertips go straight from stop to stop, so the cloth between them is never pulled wider; the body moves for both at once. */
function* glidePair(arm, stops, { speed = .2 } = {}) {
  const keys = [{ q: { ...arm.cmd }, t: 0 }], tip = (s, h) => { const c = turn(h.R, meeting(arm, s)); return h.p.map((v, i) => v + c[i]); }; let A = sentTo(arm);
  for (const P of stops) {
    const a = SIDES.map(s => tip(s, A[s])), b = SIDES.map(s => tip(s, P[s])), far = Math.max(...a.map((p, i) => len(sub(b[i], p)))), n = Math.max(1, Math.ceil(far / (3 * BODY.tip))); let done = 0, wide = Math.max(len(sub(a[0], a[1])), len(sub(b[0], b[1]))) + 2 * BODY.tip;
    for (let k = 1; k <= n; k++) {
      const last = keys[keys.length - 1], M = k === n ? P : Object.fromEntries(SIDES.map((s, i) => { const R = partWay(A[s].R, P[s].R, k / n), c = turn(R, meeting(arm, s)); return [s, { p: a[i].map((v, j) => v + (b[i][j] - v) * k / n - c[j]), R }]; })); let g = reachPair(arm, M, .035, last.q);
      if (!g.ok && k === n) g = unwind(arm, P, last.q, wide) ?? g;
      if (!g.ok && k < n) continue; // only the stops themselves have to be in reach
      if (!g.ok) throw new SkillError(`Both hands together cannot reach that from here, ${(100 * g.worst).toFixed(0)} cm are missing.`);
      const big = Math.max(...Object.keys(g.q).filter(j => !/Wheel|_hand_/.test(j)).map(j => Math.abs(g.q[j] - last.q[j]) / (j.startsWith('LZ') ? .09 : 1.4))); keys.push({ q: g.q, t: last.t + Math.max(far * (k - done) / n / speed, big, 1e-3) }); done = k; if (n > 1) yield;
    }
    A = P;
  }
  const end = keys[keys.length - 1].t, T = Math.max(.1, 1.5 * end); let i = 1;
  for (let t = TICK; t <= T + TICK; t += TICK) { const at = end * smooth(clamp(t / T, 0, 1)); while (i < keys.length - 1 && keys[i].t < at) i++; const u = keys[i - 1], v = keys[i], k = clamp((at - u.t) / (v.t - u.t), 0, 1); for (const n in v.q) if (!/Wheel|_hand_/.test(n)) arm.cmd[n] = u.q[n] + (v.q[n] - u.q[n]) * k; yield; }
  return false;
}
const bothKeep = arm => { const lost = SIDES.filter(s => !arm.keeps(s)); if (lost.length) { for (const s of lost) arm.hold[s] = null; throw new SkillError(`The cloth slipped out of the ${lost.join(' and ')} fingertips. Hold it up with the hand that still has it, or look where it is.`); } };
/** Pull the cloth taut between the hands: move them apart until the arm motors feel it pull. Returns the width between the tips. */
export function* taut(arm, { f = .46, z = null } = {}) {
  if (!SIDES.every(s => arm.hold[s]?.soft)) throw new SkillError('Both hands have to hold the cloth.');
  const T = SIDES.map(s => tipsAt(arm, s)), w0 = Math.max(.08, len(sub(T[0], T[1])) * .8), o = { roll: 1.1 }; z ??= Math.max(1.28, Math.min(1.4, Math.max(T[0][2], T[1][2]))); // at the height of the robot's chest, clear of what the cloth lay on
  yield* glidePair(arm, [pair(arm, f, 0, w0, z, o)]); yield* arm.wait(.6); bothKeep(arm);
  const wide = () => { const [a, b] = SIDES.map(s => tipsAt(arm, s)); return len(sub(a, b)); }; const thick = [], thins = by => { thick.push(SIDES.map(s => arm.between(s, arm.hold[s].one))); const now = thick[thick.length - 1], was = thick[thick.length - 6]; return was && [by, BODY.hem].map(d => now.some((v, i) => v < was[i] - d)); }; let w = w0, calm = [], over = 0, crept = false; const log = arm.pulls = []; (arm.pulled ??= []).push(log); // more than the arms' own error behind their easiest steps: the cloth pulls
  while (w < .9) { w += .002; const P = pair(arm, f, 0, w, z, o); if (!reachPair(arm, P, .03).ok) break; yield* glidePair(arm, [P], { speed: .05 }); const lag = w - wide(), low = [...calm, lag].sort((a, b) => a - b)[calm.length >> 2]; const [creeps, gone] = thins(BODY.feel) || []; if (gone) { /* a crumple shook loose, or the cloth is going: stop, and feel what is left */ yield* arm.wait(.4); if (SIDES.every(s => arm.keeps(s) && arm.between(s, arm.hold[s].one) > BODY.meet)) { thick.length = 0; continue; } crept = true; break; } if (creeps && Math.max(lag, ...calm.slice(-6)) - low > BODY.move / 3) { crept = true; break; } /* the arms feel a pull and cloth begins to creep out from between the fingertips */ log.push([+w.toFixed(3), +lag.toFixed(4)]); calm.push(lag); if (calm.length < 6) continue; const base = [...calm].sort((a, b) => a - b)[calm.length >> 2]; if (lag - base > BODY.move) { if (++over > 1) break; } else over = 0; if (SIDES.some(s => !arm.keeps(s))) break; }
  const full = wide(); w = Math.max(.08, full - BODY.tip); if (reachPair(arm, pair(arm, f, 0, w, z, o), .03).ok) yield* glidePair(arm, [pair(arm, f, 0, w, z, o)], { speed: .1 }); yield* arm.wait(.3); bothKeep(arm); /* ease off, keeping what is between the fingertips */ for (const s of SIDES) holds(arm, s); arm.pair = function* () { for (const f of [.34, .38, .42]) { const P = pair(arm, f, 0, w, z, o); if (reachPair(arm, P, .03).ok) { yield* glidePair(arm, [P], { speed: .2 }); break; } } }; return { width: full, crept, f, z, roll: o.roll };
}
/** Lay the taut cloth down: its low edge touches first on the far side, then the hands come down and back, so that it unrolls towards the robot. */
export function layPath(arm, c, w, H) { const a = arm.ahead(c), out = []; for (let k = 0; k <= 12; k++) { const q = k / 12 * Math.PI / 2; out.push(pair(arm, a.f + H / 2 - H * Math.sin(q), a.l, w - (2 - 1.5 * k / 12) * BODY.tip, c[2] + BODY.tip / 2 + H * Math.cos(q), { roll: 1.1 + .35 * k / 12, pitch: .25 * k / 12 })); } return out; }
export const canLay = (arm, c, w, H) => { const P = layPath(arm, c, w, H); return [0, 4, 8, 12].every(k => reachPair(arm, P[k], .025).ok); };
export function* layDown(arm, c, w, H, { keep = false } = {}) {
  const P = layPath(arm, c, w, H), a = arm.ahead(c); yield* glidePair(arm, [pair(arm, a.f + H / 2, a.l, w - 2 * BODY.tip, c[2] + H + .06, { roll: 1.1 }), P[0]], { speed: .2 }); yield* arm.wait(.6); yield* glidePair(arm, P.slice(1), { speed: .22 }); yield* arm.wait(.3); bothKeep(arm); for (const s of SIDES) holds(arm, s);
  if (!keep) yield* dropPair(arm); return { laid_down: true };
}
/** Open both hands at once and take them away upwards. */
export function* dropPair(arm) { arm.pair = null; yield* arm.together(...SIDES.map(s => arm.joints(arm.hold[s].open, 1))); const T = SIDES.map(s => arm.handPose(s)); for (const s of SIDES) arm.hold[s] = null; yield* arm.wait(.2); for (let i = 0; i < 2; i++) { const s = SIDES[i]; yield* arm.hand(s, [T[i].p[0], T[i].p[1], T[i].p[2] + BODY.clear], T[i].R, { speed: .2, tol: .06 }); } for (const s of SIDES) yield* arm.leave(s); }
/** Both hands still hold an edge that lies on the surface: carry it over in an arc and lay it on another line. d: way to go, metres. */
export function* overPair(arm, d, { keep = false } = {}) {
  const T = SIDES.map(s => arm.ahead(tipsAt(arm, s))), z = SIDES.map(s => tipsAt(arm, s)[2]), far = Math.hypot(...d), low = Math.min(...z), b = arm.base(), df = d[0] * Math.cos(b.yaw) + d[1] * Math.sin(b.yaw), dl = -d[0] * Math.sin(b.yaw) + d[1] * Math.cos(b.yaw), P = [];
  // each hand goes its own half circle, both the same way, so the edge keeps its direction; a little low, so that the cloth is carried and not dragged
  const slack = (i, k) => (i ? -1 : 1) * BODY.tip * Math.min(1, k / 3, (12 - k) / 3); // hands a little closer than the cloth is wide, so that it never pulls on the fingertips
  for (let k = 1; k <= 12; k++) { const q = k / 12 * Math.PI, o = { roll: 1.45 - .3 * Math.sin(q), pitch: .25 }, up = low + Math.sin(q) * .85 * far / 2 + (k === 12 ? BODY.tip : 0); P.push(Object.fromEntries(SIDES.map((s, i) => { const R = facing(arm, s, o); return [s, { p: handFor(arm, s, spot(arm, T[i].f + df * (1 - Math.cos(q)) / 2, T[i].l - slack(i, k) + dl * (1 - Math.cos(q)) / 2, up), R), R }]; }))); }
  yield* glidePair(arm, P, { speed: .22 }); yield* arm.wait(.3); bothKeep(arm); for (const s of SIDES) holds(arm, s); if (!keep) yield* dropPair(arm); return { laid_down: true };
}

/** The held cloth as the latest head picture shows it: its points, its place in the picture, its sharp points. */
export async function seen(arm, eyes) {
  const S = SIDES.filter(s => arm.hold[s]?.soft), T = S.map(s => tipsAt(arm, s)), out = []; let tone = S.map(s => arm.hold[s].tone).find(Boolean); if (!S.length) return { points: out, tips: [], span: null };
  const from = T.length > 1 ? [.5, .3, .7].map(k => T[0].map((v, i) => v + (T[1][i] - v) * k)) : T; for (const t of from) for (const down of [.06, .12, .2]) { const c = eyes.pixel([t[0], t[1], t[2] - down]); if (!c) continue; for (const hue of tone ? [tone, undefined] : [undefined]) { let got = []; try { got = (await eyes.soft(Math.round(c[0]), Math.round(c[1]), hue)).points; } catch { /* the other way, or the next place */ } if (!hue && !got.some(q => len(sub(q, t)) < down + BODY.clear / 2)) continue; /* the remembered colour may be that of a stripe or a shadow; what hangs right under closed fingertips is the held cloth in any colour */ out.push(...got); if (got.length > 60) break; } if (out.length > 200) break; }
  if (out.length > 40) { tone = eyes.toneOf(out); for (const s of S) arm.hold[s].tone = tone; }
  if (out.length < 40) return { points: out, tips: [], span: null };
  try { return await eyes.whole(out); } catch { return { points: out, tips: [], span: null }; } // the lenses cannot match the whole of it from here: go by the part that was measured
}
/** Can both hands work side by side above that place, straight ahead of the robot? */
export const over = (arm, c) => { const a = arm.ahead(c); return Math.abs(a.l) < BODY.clear && reachPair(arm, pair(arm, a.f, a.l, 3 * BODY.clear, c[2] + 2 * BODY.clear, { roll: 1.1 }), .025).ok; };
/** Length of the cloth hanging between both hands, from a picture. */
export async function hangs(arm, eyes) {
  await eyes.look('head'); const z = (await seen(arm, eyes)).points.map(p => p[2]).sort((a, b) => a - b); if (z.length < 20) throw new SkillError('The cloth between the hands is not seen. Look, and pull it taut again.'); return between(arm)[2] - z[Math.floor(.02 * z.length)];
}
/** Where the middle between both fingertips is. */
export const between = arm => { const [a, b] = SIDES.map(s => tipsAt(arm, s)); return a.map((v, i) => (v + b[i]) / 2); };
/** Cloth does not stretch: how far a tip hangs from the fingertips while both hands hold tells where to look for it once one hand let go. Measured by the lenses and the arm's own joints. */
export function stretch(arm, eyes, c, keep = null) {
  const S = SIDES.filter(s => arm.hold[s]?.soft); if (!S.length) return { keep: null, ring: [] };
  if (S.length === 2) { const T = S.map(s => tipsAt(arm, s)), L = c.tips.map(t => { let e = null, b = 9; for (const q of c.points) { const u = eyes.pixel(q); if (!u) continue; const v = Math.hypot(u[0] - t.x, u[1] - t.y); if (v < b) { b = v; e = q; } } return e && T.map(h => len(sub(e, h))); }).filter(l => l && Math.min(...l) > 2 * BODY.clear).sort((a, b) => Math.min(...b) - Math.min(...a))[0]; return { keep: L ? Object.fromEntries(S.map((s, i) => [s, L[i]])) : null, ring: [] }; }
  const far = keep?.[S[0]]; if (!far) return { keep: null, ring: [] }; const h = tipsAt(arm, S[0]); return { keep, length: far, ring: c.points.filter(q => Math.abs(len(sub(q, h)) - far) < BODY.tip / 3) };
}
