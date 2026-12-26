import loadMujoco from '@mujoco/mujoco';
import { readFileSync } from 'node:fs';
import { Plant } from '../src/world/plant.js';
import { Controller } from '../src/brain/controller.js';
const mj = await loadMujoco(), file = f => readFileSync(new URL('../' + f, import.meta.url), 'utf8');
const at = scene => scene === 'bench' ? ['test/bench.xml', 'test/bench.json'] : [`public/scenes/${scene}/world.xml`, `public/scenes/${scene}/scene.json`];
export const plan = scene => JSON.parse(file(at(scene)[1]));
/** World plus brain, stepped together. `w` is the world (test eyes only), `r` the robot brain. */
/** `only` keeps a single loose thing in the world, which makes tests much faster. */
export function make(scene = 'bench', only = null) { let xml = file(at(scene)[0]), p = plan(scene); if (only) { p.objects = p.objects.filter(o => o.name === only); xml = xml.replace(/ {4}<body name="(\w+)"[^>]*>\s*<freejoint name="\1"\/>[\s\S]*?<\/body>\n/g, (m, n) => n === only ? m : ''); } for (const [k, v] of Object.entries(JSON.parse(process.env.OPT || '{}'))) xml = xml.replace(new RegExp(`(<option[^>]*?)( ${k}="[^"]*")?( [^>]*)?/>`), (m, a) => m.includes(`${k}="`) ? m.replace(new RegExp(`${k}="[^"]*"`), `${k}="${v}"`) : m.replace('/>', ` ${k}="${v}"/>`)); // try other solver settings
  const w = new Plant(mj, xml, p), r = new Controller(mj, file('public/robot.xml'), w.motorPort()); if (process.env.REACH) r.far = +process.env.REACH; const s = { w, r, reset() { r.stop(); w.reset(r.cmdStart()); r.reset(); } }; s.reset(); return s; }
export async function drive({ w, r }, gen, max = 90) {
  let out, err, done = false; const t0 = r.time; r.run(gen).then(v => { out = v; done = true; }, e => { err = e; done = true; });
  while (!done) { r.tick(); w.step(); if (!r.skill) await null; if (r.time - t0 > max) { r.stop(); await null; throw Error('timeout'); } } if (err) throw err; return out;
}
