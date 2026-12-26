import loadMujoco from '@mujoco/mujoco';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';
import { Plant, STEP } from './world/plant.js';
import { Cameras } from './world/cameras.js';
import { View } from './view/scene.js';
import { Controller } from './brain/controller.js';
import { Eyes } from './brain/eyes.js';
import { Agent, ToolRunner } from './agent/run.js';
import { UI } from './ui/ui.js';
import { Flow } from './brain/motion/flow.js';
import { PlanView } from './view/plans.js';
import { Trainer } from './brain/train.js';
import { build, pack, plan as makePlan, unpack } from './world/make.js';
import { Score } from './world/score.js';
import { Player, Tape } from './world/tape.js';
import { mess } from './world/mess.js';
import './ui/style.css';
const BASE = import.meta.env.BASE_URL, ask = new URLSearchParams(location.search);
if (import.meta.env.MODE === 'site') await (await import('./site/server.js')).start();

const ui = new UI(document.getElementById('ui')), text = u => fetch(u).then(r => { if (!r.ok) throw Error('Missing file ' + u); return r.text(); });
try {
  // World: physics and pictures. Knows everything.
  const rooms = JSON.parse(await text(BASE + 'scenes/list.json')), robotXml = await text(BASE + 'robot.xml'); let show = null, home = null; if (import.meta.env.MODE === 'site' && !location.search) { const L = await fetch(BASE + 'runs/list.json').then(r => r.json()).catch(() => []); if (L[0]) ask.set('run', L[0].id); } // a recorded run knows its own room
  if (ask.has('run') && /^[\w-]+$/.test(ask.get('run'))) { const q = await fetch(`${BASE}runs/${ask.get('run')}.bin`); if (!q.ok) throw Error('This recording is missing.'); show = await q.arrayBuffer(); const b = new Uint8Array(show), head = JSON.parse(new TextDecoder().decode(b.subarray(0, b.indexOf(10)))); if (head.plan) home = unpack(head.plan); else ask.set('room', head.room); }
  else if (ask.has('plan')) home = unpack(ask.get('plan')); else if (ask.has('world') || (import.meta.env.MODE === 'site' && !ask.has('room'))) home = makePlan(Math.abs(parseInt(ask.get('world') ?? '7', 10)) % 1e6 || 7);
  const made = home && build(home, robotXml), room = made ? 'made' : (rooms.find(r => r.id === ask.get('room')) || rooms[0]).id, layout = made ? made.layout : JSON.parse(await text(`${BASE}scenes/${room}/scene.json`)), view = new View(document.getElementById('view'), layout);
  const [mj, worldXml] = await Promise.all([loadMujoco({ locateFile: () => wasmUrl }), made ? made.xml : text(`${BASE}scenes/${room}/world.xml`), view.load(() => {})]);
  const plant = new Plant(mj, worldXml, layout), cameras = new Cameras(view, plant);
  if (layout.cloths?.length) { const r = await fetch(`${BASE}scenes/${room}/heap.bin`); if (!r.ok) throw Error('Missing the laundry'); plant.addCloth(new Float32Array(await r.arrayBuffer())); } // washing, heaped in the basket

  let doc = null; const blind = ask.has('blind'); if (blind) for (const n in cameras.cams) cameras.off.add(n); // starts with all three cameras switched off
  // Brain: gets two ports only, motor feedback and camera pixels. test/no_leak.js checks this.
  const robot = new Controller(mj, robotXml, plant.motorPort());
  const eyes = new Eyes(cameras.cameraPort(), robot, () => new Worker(new URL('./brain/stereo.js', import.meta.url), { type: 'module' }));
  const tools = new ToolRunner(robot, eyes), agent = new Agent(tools, ui); agent.room = made ? `world_${home.seed}` : room; if (blind) { agent.label = 'blind'; agent.name(); }

  // What the robot found out about itself in the training rooms, true in every room.
  let learned = await fetch('/api/robot').then(r => r.json()).catch(() => ({ values: {} })), trust = localStorage.learned !== 'off' && !ask.has('untrained'); if (trust) robot.know(learned.values);
  // For the person: motion planning on or off, and the plans drawn into the room on a layer the robot's cameras do not have.
  const plans = new PlanView(view, plant, robot); robot.plain = localStorage.planning === 'off'; plans.show(localStorage.plans !== 'off');
  const sight = { planning: on => { robot.plain = !on; localStorage.planning = on ? 'on' : 'off'; }, plansShown: () => plans.on, showPlans: on => { plans.show(on); localStorage.plans = on ? 'on' : 'off'; }, usesLearned: () => trust, useLearned: on => { trust = on; localStorage.learned = on ? 'on' : 'off'; robot.know(on ? learned.values : {}); if (!on) robot.slip = 1; } };
  const model = await fetch(BASE + 'motion/flow.bin').catch(() => null); if (model?.ok && !/html/.test(model.headers.get('content-type') || '')) robot.flow = new Flow(await model.arrayBuffer()); // learned way finder for the arms; without it the live optimiser does the work
  let rate = 1; const trainer = new Trainer(robot, tools, t => ui.activity(t));
  const train = async part => { rate = 2; const plain = robot.plain; robot.plain = false; try { const r = await trainer.train(part), k = await fetch('/api/robot', { method: 'POST', headers: { 'content-type': 'application/json', 'x-homebot': '1' }, body: JSON.stringify({ part, ...r }) }).then(q => q.json()); if (!k.ok) throw Error(k.problem); learned = await fetch('/api/robot').then(q => q.json()); sight.useLearned(true); return r; } catch (e) { sight.useLearned(trust); throw e; } finally { rate = 1; robot.plain = plain; } };
  const reset = () => { robot.stop(); plant.reset(robot.cmdStart()); robot.reset(); tools.reset(); }; reset();
  // World side, for the person and for tests: judges a chore afterwards, records runs, plays them back. Nothing of this reaches the robot.
  const score = new Score(plant, layout), tape = new Tape(plant, robot, room), player = show && new Player(plant, show); if (player) player.seek(0);
  const act = tools.run.bind(tools); tools.run = async (n, a) => { tape.note({ tool: n, args: a }); const out = await act(n, a); if (tape.on) { const pic = typeof out === 'string' ? null : out.filter(p => p.image_url).pop()?.image_url, t = typeof out === 'string' ? out : out.find(p => p.text?.startsWith('{'))?.text; let ok = true, why; try { const j = JSON.parse(t); ok = j.ok !== false; why = j.problem; } catch { /* pictures only */ } tape.note({ end: n, ok, why, pic }); } return out; };
  ui.ready(agent, { base: BASE, run: ask.get('run'), player, plan: home, tools, faults: plant.faults, doctor: async () => (doc ??= new (await import('./agent/dx.js')).Doctor(tools)), mess: () => mess(plant, layout), ...sight, robot, reset, home: () => view.home(), film: () => (view.film = !view.film), rooms, room, title: layout.title, chores: layout.gym ? layout.chores.slice(1) : layout.chores, off: cameras.off, part: layout.trains, train, stopTraining: () => trainer.stop() });
  if (player && !matchMedia('(prefers-reduced-motion: reduce)').matches) view.film = true;
  view.canvas.addEventListener('pointerdown', () => { view.film = false; });

  // Physics follows the clock, not the display, so motion keeps real speed when frames are slow.
  let last = performance.now(), debt = 0;
  const advance = now => { const dt = Math.max(0, now - last) / 1000; last = now; debt = Math.min(debt + dt * rate, 1.2); if (player) { debt = 0; if (ui.bar.on && !player.over) for (const n of player.advance(Math.min(dt, .5))) ui.replay(n); ui.bar.tick(); return Math.min(dt, .1); } while (debt >= STEP) { robot.tick(); plant.step(); tape.tick(); debt -= STEP; } return Math.min(dt, .1); };
  let n = 0, next = 0;
  const frame = () => { requestAnimationFrame(frame); const now = performance.now(), dt = advance(now); view.sync(plant); plans.update(dt); view.render(dt); ui.grip(robot); if (now > next) { next = now + 70; const t = ui.thumbs[n++ % 3]; cameras.thumb(t.id, t.canvas); } };
  setInterval(() => { if (performance.now() - last > 300) advance(performance.now()); }, 200);
  addEventListener('resize', () => view.resize()); requestAnimationFrame(frame);
  window.homebot = { score, tape, player, plan: home, pack, speed: v => (rate = v), plans, trainer, train, plant, robot, eyes, cameras, view, tools, agent, ui, layout };
} catch (e) { console.error(e); ui.loading.innerHTML = '<span></span>'; ui.loading.firstChild.textContent = 'Could not open the room: ' + e.message; }
