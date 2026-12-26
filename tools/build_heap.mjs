/** Settles the four towels into the left basket and stores the result: node tools/build_heap.mjs <seed> <file> */
import { writeFileSync } from 'node:fs'; import { make } from '../test/headless.js';
const [,, seed = 1, file = 'public/scenes/laundry/heap.bin'] = process.argv, { w } = make('laundry'); if (!w.cloth) w.addCloth(null);
const c = w.cloth, B = w.scene.baskets.find(o => o.name === 'basket_left'), tick = () => w.step(); c.prepare(+seed, B.x, B.y, .92, tick);
// loading forgets which layer was above which, so settle again from the stored points until nothing moves
let pop = 9; for (let k = 0; k < 8 && pop > .004; k++) { const x0 = c.x.slice(); c.load(x0, false); for (let i = 0; i < 400 && (i < 5 || c.awake.some(Boolean)); i++) tick(); pop = 0; for (let i = 0; i < x0.length; i++) pop = Math.max(pop, Math.abs(c.x[i] - x0[i])); }
const h = c.x; let low = 9, out = 0; for (let i = 0; i < h.length; i += 3) { low = Math.min(low, h[i + 2]); if (Math.abs(h[i] - B.x) > .16 || Math.abs(h[i + 1] - B.y) > .21) out++; }
writeFileSync(file, Buffer.from(h.buffer, h.byteOffset, h.byteLength)); console.log('seed', seed, 'asleep', !c.awake.some(Boolean), 'moves after reload mm', (pop * 1000).toFixed(1), 'lowest', low.toFixed(3), 'points outside basket', out);
