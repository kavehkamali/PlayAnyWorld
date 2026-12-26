// Made homes: every one loads, stands still, keeps its things on the furniture, and survives being written into an address. node test/worlds.js [how many]
import loadMujoco from '@mujoco/mujoco'; import { readFileSync } from 'node:fs';
import { Plant } from '../src/world/plant.js'; import { Score } from '../src/world/score.js'; import { build, pack, plan, unpack } from '../src/world/make.js';
const mj = await loadMujoco(), robot = readFileSync(new URL('../public/robot.xml', import.meta.url), 'utf8'), N = +(process.argv[2] || 40); let bad = 0; const count = {};
for (let seed = 1; seed <= N; seed++) {
  const P = plan(seed), { xml, layout } = build(P, robot), why = []; let w; try { w = new Plant(mj, xml, layout); } catch (e) { console.log(seed, 'does not load', e.message); bad++; continue; }
  w.mj.mj_forward(w.model, w.data); const S = new Score(w, layout); for (let i = 0; i < 100; i++) w.step(); const j = S.judge({ want: [] }); if (j.fell.length || j.pushed.length) why.push(`moved: ${[...j.fell, ...j.pushed]}`); if (P.goals.length < 2) why.push('few chores'); if (P.goals.some(g => S.judge(g).done)) why.push('a chore is done already: ' + P.goals.filter(g => S.judge(g).done).map(g => g.text)); if (P.things.length < 4) why.push('few things'); if (!P.holders[0].x) why.push('no holder');
  if (JSON.stringify(unpack(pack(P)).things.map(t => [t.n, t.x, t.on])) !== JSON.stringify(P.things.map(t => [t.n, t.x, t.on]))) why.push('address loses things'); for (const g of P.goals) count[g.text.replace(/the [\w ]+?(?= (in|next|to) |$)/g, '…')] = 1 + (count[g.text.replace(/the [\w ]+?(?= (in|next|to) |$)/g, '…')] ?? 0);
  if (why.length) { bad++; console.log(seed, why.join('; ')); } w.data.delete?.(); w.model.delete?.();
}
console.log(bad ? `${bad} of ${N} homes have a problem` : `${N} homes are fine`, count); process.exit(bad ? 1 : 0);
