// How fast, exact and smooth are the robot's motions? Random places on an empty floor, scored by the robot's own motors only.
// node test/motion.js [reach|wheels|fingers|chain|all] [rounds]
import loadMujoco from '@mujoco/mujoco';
import { readFileSync } from 'node:fs';
import { Plant } from '../src/world/plant.js';
import { Controller, TICK } from '../src/brain/controller.js';
import { FloorMap } from '../src/brain/map.js';
import { handRotation, rotationError, wrap } from '../src/brain/math.js';
const mj = await loadMujoco(), file = f => readFileSync(new URL('../' + f, import.meta.url), 'utf8');
/** The bench with nothing on it but the floor and the robot. */
const empty = () => { const L = file('test/bench.xml').split('\n'), out = []; let skip = null; for (const l of L) { const top = /^ {4}<(body|geom) name="(\w+)"/.exec(l) || /^ {4}<(body|geom)\b/.exec(l); if (skip) { if (l.startsWith('    </body>')) skip = null; continue; } if (top && top[1] === 'body' && !/AGV_link/.test(l)) { if (!/<\/body>|\/>\s*$/.test(l)) skip = 1; continue; } if (top && top[1] === 'geom' && !/plane|floor/.test(l)) continue; out.push(l); } return out.join('\n'); };
export function make() { const w = new Plant(mj, empty(), {}), r = new Controller(mj, file('public/robot.xml'), w.motorPort()); r.plain = !!process.env.PLAIN; // PLAIN=1: motion planning switched off
  if (process.env.TRAINED) r.know(Object.fromEntries(Object.entries(JSON.parse(file('skills/robot/learned.json'))).map(([k, e]) => [k, e.values]))); w.reset(r.cmdStart()); r.reset(); return { w, r }; }
export const random = seed => () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 2 ** 32; };
/** Run one motion and write down the hand's way, the wheels' and the fingers', all by the motors. */
export async function watch({ w, r }, gen, side = 'left', max = 40) {
  let done = false, err = null; const P = [], Q = [], B = [], t0 = r.time; r.run(gen).then(() => { done = true; }, e => { err = e; done = true; }); const names = Object.keys(r.J).filter(n => n.startsWith(side) && !n.includes('hand'));
  while (!done) { r.tick(); w.step(); const b = r.base(), a = r.ahead(r.handPose(side).p); P.push([a.f, a.l, r.handPose(side).p[2]]); Q.push(names.map(n => r.m[n].pos)); B.push([b.x, b.y, b.yaw]); if (!r.skill) await null; if (r.time - t0 > max) { r.stop(); await null; err = Error('timeout'); break; } }
  const rough = A => { let s = 0, n = 0; for (let i = 3; i < A.length; i++) { let v = 0; for (let k = 0; k < A[0].length; k++) { const j = (A[i][k] - 3 * A[i - 1][k] + 3 * A[i - 2][k] - A[i - 3][k]) / TICK ** 3; v += j * j; } s += v; n++; } return Math.sqrt(s / Math.max(1, n)); };
  const stops = A => { let n = 0, on = false; for (let i = 1; i < A.length; i++) { const v = Math.hypot(...A[i].slice(0, 2).map((x, k) => x - A[i - 1][k])) / TICK + .2 * Math.abs(wrap((A[i][2] ?? 0) - (A[i - 1][2] ?? 0))) / TICK; if (v > .04) on = true; else if (v < .01 && on) { n++; on = false; } } return n; };
  return { t: r.time - t0, err, jerk: rough(P), jointJerk: rough(Q), stops: stops(P), wheelStops: stops(B), P, Q, B };
}
const mean = a => a.reduce((s, v) => s + v, 0) / a.length, worst = a => Math.max(...a), f = (v, n = 2) => +v.toFixed(n);
const settle = async s => watch(s, s.r.wait(.4));

async function reach(rounds) { // hand poses all over the space in front, one after the other
  const s = make(), { r } = s, rnd = random(7), T = [], J = [], E = [], A = [], Q = [], plan = []; let bad = 0;
  for (let i = 0; i < rounds; i++) {
    const side = i % 2 ? 'left' : 'right', m = i % 2 ? 1 : -1, b = r.base(), p = [b.x + .38 + .3 * rnd(), b.y + m * (.02 + .36 * rnd()), .85 + .55 * rnd()], R = handRotation(m * -(.1 + .8 * rnd()), .1 + 1.2 * rnd(), 0);
    if (r.ik(side, p, R, r.cmd, 150).ep > .008) { i--; if (++bad > 500) break; continue; }
    const t0 = performance.now(); const o = await watch(s, r.sweep(side, [{ p, R }]), side); plan.push((performance.now() - t0) / (o.t / TICK)); if (o.err) { console.log(i, o.err.message); continue; }
    const h = r.handPose(side); E.push(1000 * Math.hypot(...h.p.map((v, k) => v - p[k]))); A.push(57.3 * Math.hypot(...rotationError(R, h.R))); T.push(o.t); J.push(o.jerk); Q.push(o.jointJerk);
  }
  console.log(JSON.stringify({ test: 'reach', n: T.length, seconds: f(mean(T)), end_error_mm: f(mean(E)), worst_mm: f(worst(E)), turn_error_deg: f(mean(A)), hand_jerk: f(mean(J), 1), joint_jerk: f(mean(Q), 0) }));
}
async function wheels(rounds) { // places on a free floor with a few round obstacles that the map knows
  const s = make(), { r } = s, rnd = random(3), T = [], E = [], A = [], J = [], S = []; let fail = 0;
  const M = r.map = new FloorMap(); for (let k = 0; k < M.g.length; k++) M.g[k] = 1; for (const [x, y] of [[1.2, .6], [1.1, -1], [-.9, 1], [-.8, -1.1], [.1, 1.7]]) for (let u = -.12; u <= .12; u += .02) for (let v = -.12; v <= .12; v += .02) if (Math.hypot(u, v) < .12) M.g[M.cell(x + u, y + v)] = 3; M.version++;
  for (let i = 0; i < rounds; i++) {
    const to = { x: -1.8 + 3.6 * rnd(), y: -1.8 + 3.6 * rnd(), yaw: -3 + 6 * rnd() }; if (!M.turnable(to.x, to.y) || !M.plan(r.base(), to).ok) { i--; continue; }
    const o = await watch(s, r.driveTo(to.x, to.y, to.yaw), 'left', 60); if (o.err) { fail++; console.log(i, o.err.message); continue; } await settle(s); const b = r.base();
    T.push(o.t); E.push(1000 * Math.hypot(b.x - to.x, b.y - to.y)); A.push(57.3 * Math.abs(wrap(b.yaw - to.yaw))); S.push(o.wheelStops); const V = o.B.slice(1).map((b, k) => [Math.hypot(b[0] - o.B[k][0], b[1] - o.B[k][1]) / TICK, wrap(b[2] - o.B[k][2]) / TICK]); let j = 0; for (let k = 2; k < V.length; k++) j += ((V[k][0] - 2 * V[k - 1][0] + V[k - 2][0]) / TICK ** 2) ** 2 + (.23 * (V[k][1] - 2 * V[k - 1][1] + V[k - 2][1]) / TICK ** 2) ** 2; J.push(Math.sqrt(j / V.length));
  }
  console.log(JSON.stringify({ test: 'wheels', n: T.length, fail, seconds: f(mean(T)), end_error_mm: f(mean(E)), worst_mm: f(worst(E)), turn_error_deg: f(mean(A)), jerk: f(mean(J), 1), stops: f(mean(S)) }));
}
async function fingers(rounds) { // open wide, then bring the fingertips to a random gap
  const s = make(), { r } = s, rnd = random(5), T = [], J = [], E = [];
  for (let i = 0; i < rounds; i++) { const side = i % 2 ? 'left' : 'right', h = .015 + .025 * rnd(), one = rnd() > .5, q = r.tips(side, -.012 - h, -.012 + h, { one, mid: -.012, deep: .014, thumb: 0 }); for (const g of [r.openHand(side), r.joints(q, 2.5)]) { const o = await watch(s, g, side); let j = 0; T.push(o.t); } const e = Object.keys(q).map(n => Math.abs(r.m[n].pos - q[n])); E.push(57.3 * worst(e)); }
  console.log(JSON.stringify({ test: 'fingers', n: T.length, seconds: f(mean(T)), joint_error_deg: f(mean(E)), worst_deg: f(worst(E)) }));
}
async function chain(rounds) { // several places in a row, as when something is lifted, carried over and set down
  const s = make(), { r } = s, rnd = random(11), T = [], J = [], S = [], E = [];
  for (let i = 0; i < rounds; i++) { const side = i % 2 ? 'left' : 'right', m = i % 2 ? 1 : -1, stops = []; for (let k = 0; k < 4; k++) { const b = r.base(), p = [b.x + .4 + .24 * rnd(), b.y + m * (.05 + .3 * rnd()), .9 + .4 * rnd()], R = handRotation(0, .5 + .6 * rnd(), 0); if (r.ik(side, p, R, r.cmd, 150).ep > .008) { k--; continue; } stops.push({ p, R }); }
    const o = await watch(s, r.sweep(side, stops), side); if (o.err) { console.log(i, o.err.message); continue; } const h = r.handPose(side); T.push(o.t); J.push(o.jerk); S.push(o.stops); E.push(1000 * Math.hypot(...h.p.map((v, k) => v - stops[3].p[k]))); }
  console.log(JSON.stringify({ test: 'chain', n: T.length, seconds: f(mean(T)), end_error_mm: f(mean(E)), hand_jerk: f(mean(J), 1), stops: f(mean(S)) }));
}
const all = { reach: [reach, 24], wheels: [wheels, 12], fingers: [fingers, 10], chain: [chain, 8] }, what = process.argv[2] || 'all';
if (import.meta.url === `file://${process.argv[1]}`) for (const k in all) if (what === 'all' || what === k) await all[k][0](+process.argv[3] || all[k][1]);
