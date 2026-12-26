// Cloth physics checks: crossings, creases, settling, cost. The robot is not driven and no robot code is run: cloth points are moved directly.
// node test/cloth.js [pull | mesh]
import { readdirSync, readFileSync } from 'fs';
import { make } from './headless.js';
import { crossings } from './crossings.js';
let bad = 0; const check = (ok, text) => { console.log(ok ? 'ok   ' : 'FAIL ', text); if (!ok) bad++; };
const load = f => { const b = readFileSync(f); return new Float32Array(b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength)); };
const stats = w => { let low = 9, stretch = 0, nan = false; for (const C of w.cloths) { const { x, nx, ny } = C, d = C.w / (nx - 1); for (let k = 0; k < nx * ny; k++) { if (!Number.isFinite(x[3 * k])) nan = true; low = Math.min(low, x[3 * k + 2]); if (k % nx < nx - 1) stretch = Math.max(stretch, Math.hypot(x[3 * k] - x[3 * k + 3], x[3 * k + 1] - x[3 * k + 4], x[3 * k + 2] - x[3 * k + 5]) / d - 1); } } return { low, stretch, nan }; };
const run = ({ w }, seconds) => { const t = performance.now(); for (let u = 0; u < seconds - 1e-9; u += .02) w.step(); return (performance.now() - t) / seconds; };

const heaps = [['start heap', 'public/scenes/laundry/heap.bin'], ...readdirSync('test/heaps').filter(f => f.endsWith('.bin')).map(f => [f, `test/heaps/${f}`])];
const only = process.argv[2]; // node test/cloth.js pull | mesh
if (!only) for (const [name, file] of heaps) {
  const s = make('laundry'), { w } = s; w.addCloth(load(file)); const tangled = crossings(w.cloths).all; const before = w.cloths.map(c => c.x.slice()); w.cloths.forEach((_, q) => w.cloth.wake(q)); /* a sleeping heap would pass without being tested */ const cost = run(s, 2); const q = stats(w);
  let move = 0; w.cloths.forEach((c, i) => c.x.forEach((v, k) => { move = Math.max(move, Math.abs(v - before[i][k])); }));
  check(!q.nan && q.low > .775 && move < .015 && !tangled, `${name}: ${tangled} crossings at the start, woken, moves at most ${(move * 1000).toFixed(1)} mm, lowest point ${q.low.toFixed(3)} m (table .78), ${cost.toFixed(0)} ms per simulated second`);
}
/** Watches the towels while something happens: the most crossings seen, and the dearest second. */
const watch = s => { const { w } = s, step = w.step.bind(w), log = { most: 0, ticks: 0, ms: 0 }; w.step = () => { const t = performance.now(); step(); log.ms += performance.now() - t; if (++log.ticks % 4 === 0) log.most = Math.max(log.most, crossings(w.cloths).all); }; return log; };
if (!only || only === 'pull') for (const n of [1, 3, 4, 5, 6, 7, 8]) for (const how of ['highest point', 'corner']) { // a towel is pulled out of the heap, carried over the table, laid down and dragged
  const s = make('laundry'), { w } = s; w.addCloth(load(`test/heaps/${n}.bin`)); const c = w.cloth, log = watch(s), before = w.cloths.map(C => C.x.slice()); let k = 0; if (how === 'corner') k = c.sheets[n % c.sheets.length].o; else for (let i = 0; i < c.M; i++) if (c.x[3 * i + 2] > c.x[3 * k + 2]) k = i;
  let at = [...c.x.subarray(3 * k, 3 * k + 3)]; c.wake(c.of[k]);
  const go = (to, speed) => { const from = at, N = Math.ceil(Math.hypot(...to.map((v, i) => v - from[i])) * 1.875 / speed / .02); for (let i = 1; i <= N; i++) { const u = i / N, e = u * u * u * (10 - 15 * u + 6 * u * u); c.pin = { k, at: from.map((v, j) => v + (to[j] - v) * e) }; w.step(); } at = to; };
  go([at[0], at[1], 1.3], .5); go([-.15, -.16, 1.3], .5); go([-.05, -.16, .8], .5); go([.2, -.16, .8], .5); c.pin = null; run(s, 1);
  const q = stats(w), moved = w.cloths.filter((C, i) => C.x.some((v, j) => Math.abs(v - before[i][j]) > .05)).length; check(log.most === 0 && !q.nan && q.low > .775, `heap ${n}, pulled by a ${how}: ${moved} towel(s) moved, at most ${log.most} crossings, lowest point ${q.low.toFixed(3)} m, last resort used ${c.guard.stat.stopped} times, ${(log.ms / log.ticks).toFixed(1)} ms per tick`);
}
if (!only) { // a towel folded in half lies still for 2 s: it must crease along the fold and nowhere else
  const s = make('laundry'), { w } = s; w.addCloth(null); const c = w.cloth, L = c.links[0]; w.cloths.forEach((C, q) => { const e = C.nx - 1, m = e / 2, d = C.w / e; for (let k = 0; k < C.nx * C.ny; k++) { const i = k % C.nx, y = -.16 + (((k / C.nx) | 0) / (C.ny - 1) - .5) * C.h; C.x.set(q ? [5 + q + i * d, y, 3] : [-Math.abs(i - m) * d, y, i < m ? .785 : i > m ? .7902 : .7876], 3 * k); } c.awake[q] = 0; }); c.v.fill(0); L.set.fill(0); c.wake(0);
  run(s, 2); const n = w.cloths[0].nx, m = (n - 1) / 2, kept = q => L.set[q] / (L.sharp[q] / 100), at = [], off = []; for (let q = 0; q < L.set.length; q++) ((L.bi[q] - c.sheets[0].o) % n === m ? L.bb[q] - L.bi[q] === 1 ? at : [] : off).push(kept(q)); const mean = at.reduce((x, y) => x + y, 0) / at.length;
  check(mean > 50 && Math.max(...off) < 5 && !crossings([w.cloths[0]]).all, `folded towel: crease of ${mean.toFixed(0)} per m along the fold, at most ${Math.max(...off).toFixed(1)} elsewhere, ${crossings([w.cloths[0]]).all} crossings`);
}
if (!only || only === 'mesh') for (const cell of [.017, .013, .009]) for (const thick of [.0048, .002]) { // any mesh, any thickness, any size: two towels wadded on each other, then one is torn out by a corner
  const s = make('laundry'), { w } = s; w.scene.cloths = [{ name: 'a', fabric: 'terry', w: .30, h: .42, cell, thick }, { name: 'b', fabric: 'linen', w: .36, h: .28, cell, thick }]; w.addCloth(null); const log = watch(s), c = w.cloth, B = w.scene.baskets[0]; c.prepare(5, B.x, B.y, .92, () => w.step()); const heap = log.most, K = c.sheets[0], at = [...c.x.subarray(0, 3)]; c.wake(0); c.wake(1);
  for (let t = 0; t < 1.2; t += .02) { const u = Math.min(1, t); c.pin = { k: K.o, at: [at[0] + .5 * u, at[1], at[2] + 1.2 * u * (1 - u * .6)] }; w.step(); } c.pin = null; for (let t = 0; t < 1; t += .02) w.step(); const q = stats(w);
  check(log.most === 0 && !q.nan, `mesh ${(cell * 1000).toFixed(0)} mm, thickness ${(thick * 1000).toFixed(1)} mm: ${heap} crossings while heaped, ${log.most} at most when torn out at 1.4 m/s, last resort ${c.guard.stat.stopped} times, ${(log.ms / log.ticks).toFixed(1)} ms per tick`);
}
if (only) process.exit(bad ? 1 : 0);
{ // one towel dropped flat from 25 cm, the others lie far away
  const s = make('laundry'), { w } = s; w.addCloth(null); const idle = (() => { w.cloth.awake.fill(0); return run(s, 1); })();
  w.cloths.forEach((C, q) => { for (let k = 0; k < C.nx * C.ny; k++) { const u = ((k % C.nx) / (C.nx - 1) - .5) * C.w, v = (((k / C.nx) | 0) / (C.ny - 1) - .5) * C.h; C.x.set(q ? [5 + q + u, 5 + v, 3] : [u, -.1 + v, 1.03 + .01 * Math.sin(9 * u)], 3 * k); } w.cloth.awake[q] = 0; }); w.cloth.v.fill(0); w.cloth.wake(0);
  const cost = run(s, 1), q = stats({ cloths: [w.cloths[0]] }); check(!q.nan && q.low > .775 && q.stretch < .08, `dropped towel: lowest point ${q.low.toFixed(3)} m, largest stretch ${(q.stretch * 100).toFixed(1)} %`);
  const extra = cost - idle; check(extra / 50 < 6, `one moving towel costs ${extra.toFixed(0)} ms per simulated second, ${(extra / 50).toFixed(1)} ms per tick (limit 6)`);
}
{ // a crumpled towel left alone must not pull itself into a knot
  const s = make('laundry'), { w } = s; w.addCloth(load('test/heaps/7.bin')); const C = w.cloths[1], n = C.nx * C.ny, wide = () => { const m = [0, 0, 0]; let q = 0; for (let k = 0; k < n; k++) for (let i = 0; i < 3; i++) m[i] += C.x[3 * k + i] / n; for (let k = 0; k < n; k++) for (let i = 0; i < 3; i++) q += (C.x[3 * k + i] - m[i]) ** 2; return Math.sqrt(q / n); };
  w.cloths.forEach((D, q) => { for (let k = 0; k < n; k++) if (D !== C) D.x.set([5 + q + (k % D.nx) * .013, 5 + ((k / D.nx) | 0) * .013, 3], 3 * k); else { D.x[3 * k] = .1 + (D.x[3 * k] + .46) * .8; D.x[3 * k + 1] = -.1 + (D.x[3 * k + 1] + .16) * .8; D.x[3 * k + 2] += .1; } w.cloth.awake[q] = 0; }); w.cloth.v.fill(0); w.cloth.wake(1);
  run(s, 1); const a = wide(); w.cloth.wake(1); run(s, 6); const q = stats({ cloths: [C] }); check(wide() > .92 * a && q.stretch < .5, `crumpled towel keeps its size on its own: ${(a * 1000).toFixed(0)} -> ${(wide() * 1000).toFixed(0)} mm, largest stretch ${(q.stretch * 100).toFixed(0)} %`);
}
process.exit(bad ? 1 : 0);
