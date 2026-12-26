// Practice for the learned arm generator: random boxes around the robot, random postures, and the best way the live optimiser finds. No rooms, no tasks.
// node tools/flow/data.mjs <seed> <seconds> <out.bin>. Rows of float32: start 10, goal 10, picture 960, way 5 x 10 (away from the straight line)
import { writeFileSync } from 'node:fs'; import { make, random } from '../../test/motion.js';
import { Stretch, STYLE, choose, timing, row } from '../../src/brain/motion/index.js'; import { pack } from '../../src/brain/motion/limbs.js'; import { handRotation } from '../../src/brain/math.js'; import { KNOTS, mirror, picture } from '../../src/brain/motion/scene_code.js';
const [,, seed, secs, out] = process.argv, { r } = make(), rnd = random(+seed * 7919 + 13), rows = [], t0 = Date.now(); let tries = 0; for (let i = 0; i < 20; i++) rnd();
const pose = side => { const m = side === 'left' ? 1 : -1, b = r.base(); for (let k = 0; k < 30; k++) { const p = [b.x + .28 + .4 * rnd(), b.y + m * (-.1 + .5 * rnd()), .8 + .65 * rnd()], g = r.ik(side, p, handRotation(m * (.5 - 1.5 * rnd()), 1.4 * rnd(), 0), r.cmd, 80); if (g.ep < .01) return pack(side, g.q); } };
while (Date.now() - t0 < +secs * 1000) {
  const n = 1 + (rnd() * 5 | 0), P = [], b = r.base(); for (let k = 0; k < n; k++) { const c = [b.x + .3 + .5 * rnd(), b.y - .5 + rnd(), .7 + .7 * rnd()], h = [.02 + .12 * rnd(), .02 + .15 * rnd(), .03 + .22 * rnd()]; for (let i = 0; i < 2200; i++) { const u = [0, 1, 2].map(() => 2 * rnd() - 1), f = rnd() * 3 | 0; u[f] = Math.sign(u[f]); P.push(...u.map((v, a) => c[a] + v * h[a])); } }
  r.space.clear(); r.space.add(P);
  for (let q = 0; q < 8; q++) { const side = rnd() > .5 ? 'left' : 'right', a = pose(side), z = pose(side); if (!a || !z) continue; tries++; const S = new Stretch(r, side, { hand: r.filled(side), others: r.rest(side), clear: .05 }); if (Math.min(...S.rooms(a)) < .015 || Math.min(...S.rooms(z)) < .015) continue;
    const o = choose(S, a, z, STYLE, Q => timing(Q, S.V, S.V.map(v => 5 * v)).T); if (o.way === 'direct' || o.spare < -.008) continue; const w = []; for (let k = 1; k <= KNOTS; k++) { const u = k / (KNOTS + 1), v = row(o.Q, u * (o.Q.length - 1)); w.push(...mirror(v.map((x, i) => x - a[i] - (z[i] - a[i]) * u), side)); }
    rows.push(...mirror(a, side), ...mirror(z, side), ...picture(r.space.cells.values(), b, side), ...w); }
}
writeFileSync(out, Float32Array.from(rows)); console.log(seed, tries, rows.length / 1030);
