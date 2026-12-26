// Proves the brain side cannot see the simulator. Runs headless: node test/no_leak.js
import { readFileSync, readdirSync } from 'node:fs';
import { make, plan } from './headless.js';
import { instructions, TOOLS } from '../src/agent/tools.js';
import { ToolRunner } from '../src/agent/run.js';
import { FloorMap } from '../src/brain/map.js';
const root = new URL('../', import.meta.url), read = f => readFileSync(new URL(f, root), 'utf8'); let bad = 0; const scenes = JSON.parse(read('public/scenes/list.json')).map(s => plan(s.id)), layout = plan('bench'); const check = (ok, what) => { console.log((ok ? 'ok    ' : 'LEAK  ') + what); if (!ok) bad++; };

// 1. Brain files import only brain files, and never name the world, the furniture list or touch sensors.
const js = d => readdirSync(new URL(d, root), { withFileTypes: true }).flatMap(e => e.isDirectory() ? js(`${d}/${e.name}`) : `${d}/${e.name}`), brain = [...js('src/brain'), 'src/agent/run.js', 'src/agent/tools.js'];
for (const f of brain) { const s = read(f), imports = [...s.matchAll(/from '([^']+)'/g)].map(m => m[1]); check(imports.every(i => new URL(i, new URL(f, root)).href.startsWith(new URL('src/brain/', root).href) || (f.startsWith('src/agent/') && new URL(i, new URL(f, root)).href.startsWith(new URL('src/agent/', root).href))), `${f} imports only brain code`); check(!/\bplant\b|\blayout\b|homebot\.xml|sensordata|\bwindow\b|globalThis|world\//i.test(s), `${f} never mentions the world`); }
// 2. The robot model given to the brain holds the robot alone.
const names = [...layout.objects.map(o => o.name), 'counter', 'basket', 'towel', 'base_', 'washer', 'cabinets', 'fridge', 'stove', 'table', 'stool', 'wall', 'sink']; check(!names.some(n => new RegExp(`name="${n}`).test(read('public/robot.xml'))), 'robot.xml contains no furniture or objects');
// 3. Astra's standing text holds no room facts.
const said = instructions + JSON.stringify(TOOLS); check(!new RegExp(layout.objects.map(o => o.name.replace('_', '.')).join('|') + '|kitchen|laundry|counter|sink|fridge|stove|island', 'i').test(said), 'instructions and tools name nothing in the room');
// 4. The motor port offers motors only, and cannot be reached through.
const s = make(), port = s.w.motorPort(), m = port.read(); check(Object.keys(port).sort().join() === 'read,write' && Object.isFrozen(port), 'motor port has read and write only');
check(Object.keys(m).every(n => s.r.J[n]) && Object.values(m).every(v => Object.keys(v).sort().join() === 'pos,torque,vel'), 'motor feedback is position, speed and torque of the robot\'s own motors');
// No test may hand the robot a measurement: things to pick or places to go come from the cameras and Astra alone.
const scripts = [...readdirSync(new URL('test', root)).filter(f => f.endsWith('.js') && f !== 'no_leak.js').map(f => 'test/' + f), ...readdirSync(new URL('src', root)).filter(f => /^dev.*\.js$/.test(f)).map(f => 'src/' + f)];
for (const f of scripts) check(!/\.(pick|place|press|pour|canPick|canPlace|gripFor|locate)\(|tools\.run\('(pick|place|press|pour|locate|move_hand)|brain\/(grasp|fold|neat|spread|hand)\.js/.test(read(f)), `${f} gives the robot no positions`);
// Rules tied to a kind of thing or a chore do not belong in the brain or in what Astra is told.
const kinds = /\b(mug|cup|plate|fork|spoon|knife|towel|shirt|trousers|kitchen|laundry|faucet|kettle|saucer)\b/i; for (const f of [...brain.filter(f => !/fold|neat|spread/.test(f))]) check(!kinds.test(read(f).replace(/\/\*[\s\S]*?\*\/|\/\/.*$/gm, '')), `${f} has no rule about a kind of thing`);
// 6. Saved skills hold no room measurements or positions, and the check that guards them works.
const S = await import('../server/skills.js'); for (const s of S.all()) check(!S.problem(s), `${s.file} is free of room numbers and positions ${S.problem(s) || ''}`);
const K = await import('../server/robot.js'); for (const [p, e] of Object.entries(K.read())) check(!K.problem(p, e.values), `trained ${p}: only bounded numbers about the robot`); check(K.problem('hands', { table_height: .78 }) && K.problem('room', { a: 1 }) && K.problem('wheels', { turn: 3 }), 'the robot file refuses anything that is not a robot value');
const T = (kind, line) => S.problem({ kind, name: 'try-it', title: 'Try', when: 'Trying.', lines: [line] }); check(['The mug is 1.2 m ahead.', 'The sink is to the left of the stove.', 'The table is two metres long.', 'Cups stand next to the kettle.', 'Click pixel 400.'].every(l => T('places', l) && T('tasks', l)) && T('robot', 'The counter is 0.9 m high.') && T('robot', 'Drive to x = 1.2.') && !T('robot', 'The thumb opens to 4 cm.') && !T('tasks', 'Take one thing in each hand when both go to the same place.'), 'room numbers and positions are refused as skills');
check(S.all().filter(s => s.room).every(s => scenes.every(l => l.id === s.room || (!S.offered(l.id).text.includes(s.lines[0]) && S.of(l.id).every(o => o.file !== s.file)))), 'a scene gets its own skills only');
// 5. Twin worlds: same pictures and motors, different hidden truth. Everything Astra receives must be identical.
const answers = async change => { const t = make(), im = { w: 1920, h: 1024, rgb: new Uint8ClampedArray(1920 * 1024 * 4).fill(90) }, eyes = { last: null, async look() { this.last = { pose: { travel: 0 } }; return 'same picture'; }, cloud: async () => [], lens: () => ({}), self: () => [] }, tools = new ToolRunner(t.r, eyes), out = []; change(t.w); t.r.feel();
  const run = async (n, a) => { const p = tools.run(n, a); let r, done = false; p.then(v => { r = v; done = true; }); for (let i = 0; i < 6000 && !done; i++) { t.r.tick(); t.w.step(); await null; if (i % 50 === 0) await new Promise(k => setImmediate(k)); } out.push(r); };
  await run('look', { cameras: ['head'] }); await run('set_joints', { joints: [{ name: 'right_elbow_joint', target: .9 }] }); await run('move_hand', { hand: 'left', x: .4, y: .25, z: 1.1, heading_deg: 0, pitch_deg: 20 }); await run('scan_room', {}); await run('set_fingers', { hand: 'right', action: 'close' }); await run('locate', { points: [{ x: 480, y: 300 }, { x: 300, y: 260 }] }); await run('pick', { hand: 'right', x: 480, y: 300, id: null }); await run('place', { hand: 'right', x: 480, y: 300, id: null }); await run('press', { hand: 'left', direction: 'down', x: 480, y: 300, id: null }); await run('pour', { hand: 'right', x: 480, y: 300, id: null }); return JSON.stringify(out); };
const move = w => { for (const [i, n] of layout.objects.map(o => o.name).entries()) { const a = w.model.jnt_qposadr[w.id('mjOBJ_JOINT', n)]; w.data.qpos[a] = -1.3 + i * .1; w.data.qpos[a + 1] = 1.5; } w.mj.mj_forward(w.model, w.data); };
const [A, B] = await Promise.all([answers(() => {}), answers(move)]); check(A === B && A.length > 500, `hidden objects moved: all ${A.length} characters sent to Astra stay identical`);
console.log(bad ? `${bad} problem(s)` : 'No leaks found'); process.exit(bad ? 1 : 0);
