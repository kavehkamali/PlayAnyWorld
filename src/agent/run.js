import { styled } from '../brain/motion/index.js';
import { handRotation, wrap } from '../brain/math.js';
import { SkillError } from '../brain/controller.js';
import { instructions } from './tools.js';
import { BODY } from '../brain/grasp.js';
import { FloorMap } from '../brain/map.js';
import { Marks } from '../brain/marks.js';
import { Walls } from '../brain/walls.js';
import * as drape from '../brain/drape.js';
/** Turn a list of points about o and move it. */
const shiftSpots = (S, o, c) => { shift(S.P, o, c); const e = [...S.eye, 0]; shift(e, o, c); S.eye = [e[0], e[1]]; };
const shift = (P, o, c) => { const s = Math.sin(c.yaw), k = Math.cos(c.yaw); for (let i = 0; i < P.length; i += 3) { const u = P[i] - o.x, v = P[i + 1] - o.y; P[i] = o.x + c.x + u * k - v * s; P[i + 1] = o.y + c.y + u * s + v * k; } P.moves?.push({ o: { x: o.x, y: o.y }, c: { x: c.x, y: c.y, yaw: c.yaw } }); };
const rad = d => d * Math.PI / 180, deg = r => +(r * 180 / Math.PI).toFixed(1), r3 = v => +v.toFixed(3), KEEP_PICTURES = 6;

/** Runs one tool call on the robot. Everything returned here comes from `robot` (motors) or `eyes` (pictures). */
export class ToolRunner {
  constructor(robot, eyes) { this.robot = robot; this.eyes = eyes; this.reset(); }
  reset() { this.things = new Map(); this.count = 0; this.local = null; this.lastFit = null; this.robot.map = null; this.eyes.last = null; }
  brief() { const R = this.robot, b = R.base(); return { robot: { x: r3(b.x), y: r3(b.y), heading_deg: deg(b.yaw) }, hands: Object.fromEntries(['left', 'right'].map(s => [s, { position: R.handPose(s).p.map(r3), finger_motor_load_nm: R.load(s).map(v => +v.toFixed(2)), gripping: !!R.hold[s] && R.isHolding(s) }])) }; }
  state() { const m = this.robot.motors(); return { ...this.brief(), joints: Object.fromEntries(Object.entries(m).filter(([n]) => !/Wheel|_hand_/.test(n)).map(([n, j]) => [n, [+j.pos.toFixed(2), +j.torque.toFixed(1)]])), joints_format: '[position rad or m, motor torque Nm or N]' }; }
  thing(id, kind) { const t = this.things.get(id); if (!t) throw new SkillError(`Unknown id ${id}. Use one from locate.`); if (kind && t.kind !== kind) throw new SkillError(`${id} is not ${kind === 'object' ? 'a graspable object' : 'a surface'}.`); return t; }
  fresh(id, kind) { const t = this.thing(id, kind); if (this.robot.travel - t.travel > .03) throw new SkillError('The robot drove since that measurement. Look and locate again.'); return t; }
  /** The wall of a basin or a big box still tells where its floor is: take that as a surface to put things on. */
  footOf(t) { return t.kind.startsWith('part') && t.foot ? { kind: 'surface', distance: t.distance, point: t.foot.point, rim: t.foot.rim, room: t.foot.room, note: 'level area at the foot of something large' } : t; }
  keep(t) { t = this.footOf(t); if (!this.spot(t)) return t; const id = (t.kind === 'object' ? 'o' : t.kind === 'cloth' ? 'c' : t.kind === 'surface' ? 's' : 'p') + ++this.count, o = { ...t, id, travel: this.robot.travel }; this.things.set(id, o); return o; }
  /** Cloth has no shape to recognise: whoever looks at the picture decides that a pixel shows cloth. */
  async cloth(a) { if (a.x == null || a.y == null) throw new SkillError('Give the x and y pixel of the cloth in the latest head picture.'); return this.keep(await this.eyes.soft(Math.round(a.x), Math.round(a.y))); }
  tell(t) { const { tone, rim, room, points, travel, around, foot, ...show } = t; return show; }
  /** The thing meant by an id from earlier, or by a pixel of the latest head picture. */
  async aim(a) { if (a.id) return this.thing(a.id); if (a.x == null || a.y == null) throw new SkillError('Give an id, or the x and y pixel of the thing in the latest head picture.'); const t = this.keep(await this.eyes.locate(Math.round(a.x), Math.round(a.y))); if (!t.id) throw new SkillError(`That pixel is ${t.kind}. Choose a pixel in the middle of the thing you mean.`); return t; }
  spot(t) { return t.center ? [t.center[0], t.center[1], (t.bottom_z + t.top_z) / 2] : t.point; }
  /** Look again and measure the same thing anew. The old measurement says where to look; the new picture decides. */
  async again(t) {
    const p = this.spot(t), vague = t.kind.startsWith('part'); await this.see(); const c = this.eyes.pixel(p, this.eyes.last.pose); if (!c) throw new SkillError('It is out of view from here. Look for it, then use a pixel.');
    if (t.kind === 'cloth') { let n; try { n = await this.eyes.soft(Math.round(c[0]), Math.round(c[1]), t.tone); } catch (e) { throw new SkillError(e.message + ' Look and choose a pixel.'); } const o = { ...n, id: t.id, travel: this.robot.travel }; this.things.set(t.id, o); return o; }
    let best = null, why = null;
    for (const [dx, dy] of [[0, 0], [0, 6], [0, -6], [8, 0], [-8, 0], [0, 12], ...(vague ? [[0, 25], [0, 40], [15, 20], [-15, 20], [0, -20]] : [])]) { try { let n = await this.eyes.locate(Math.round(c[0] + dx), Math.round(c[1] + dy)); if (t.kind === 'surface' || vague) n = this.footOf(n); if (vague ? n.kind.startsWith('part') || (n.kind === 'object' && !n.hollow) : n.kind !== t.kind) { why ??= `it now looks like ${n.kind}`; continue; } const q = this.spot(n), d = Math.hypot(q[0] - p[0], q[1] - p[1]); if (d > .07 + .035 * t.distance + .25 * Math.max(0, (t.width || 0) - .1) + (t.note || n.note ? .12 : 0) + (vague ? .25 : 0) || (t.kind === 'object' && Math.abs(n.width - t.width) > .045 + .45 * t.width)) { why ??= 'something else is there'; continue; } if (t.kind === 'surface' && n.kind === 'surface' && Math.abs(q[2] - p[2]) > .03 + .015 * t.distance) { why ??= 'something hides it'; continue; } best = n; break; } catch (e) { why ??= e.message; } }
    // hidden behind an edge or behind the thing in the hand, but the robot knows where it stands: the earlier measurement still holds
    if (!best && t.kind === 'surface' && this.lastFit) best = t;
    if (!best) throw new SkillError(`Could not find it again after moving (${why}). Look and choose a pixel.`); const o = { ...best, id: t.id, travel: this.robot.travel }; this.things.set(t.id, o); return o;
  }
  /** Cutlery is too thin to stand out from afar: go near the spot and measure there again. Returns the thing found, or t when there is none. */
  async closer(t, side) {
    const R = this.robot, p = this.spot(t), been = []; R.map.load = !!(R.hold.left || R.hold.right);
    for (let k = 0; k < 3; k++) { const b = R.base(), s = R.map.spot(b, p, side, R.far - .02) || R.map.spot(b, p, -side, R.far - .02) || R.map.outlook(b, p, been.concat(b)); if (!s) break; been.push(b); await this.travel(R.driveReady(s.x, s.y, s.yaw)); await this.see(); const c = this.eyes.pixel(p, this.eyes.last.pose); if (!c) continue;
      for (const [dx, dy] of [[0, 0], [0, 10], [0, -10], [10, 0], [-10, 0], [0, 20], [0, -20], [18, 0], [-18, 0]]) { try { const n = await this.eyes.locate(Math.round(c[0] + dx), Math.round(c[1] + dy)); if (n.kind === 'object') return { ...n, id: t.id, travel: R.travel }; } catch { /* next spot */ } }
      if (Math.hypot(p[0] - R.base().x, p[1] - R.base().y) < 1) break; }
    return t;
  }
  /** The most comfortable standing place from which the hand can really do it, judged with the last measurement. */
  async stand(t, side, can, been) {
    const R = this.robot, L = R.map.spots(R.base(), this.spot(t), side, R.far - .02, 7).filter(b => !been.some(q => Math.hypot(q.x - b.x, q.y - b.y) < .08 && Math.abs(wrap(q.yaw - b.yaw)) < .25)); if (!can || t.kind.startsWith('part')) return L[0] || null;
    let just = null; for (const b of L) { // with reach to spare: the wheels stop a little off, and the second look measures a little differently
      await new Promise(r => setTimeout(r, 0)); if (!R.from(b, () => can(t))) continue; just ??= b; const c = Math.cos(b.yaw), s = Math.sin(b.yaw), e = BODY.stop; if ([[-e, 0], [0, side ? -side * e : e]].every(([u, v]) => R.from({ x: b.x + u * c - v * s, y: b.y + u * s + v * c, yaw: b.yaw }, () => can(t)))) return b; } return just || L[0] || null;
  }
  /** Drive near when needed, measure again from there, act, and try once more if the hand missed. */
  async reachFor(hand, t, kind, act, can) {
    const R = this.robot, side = hand === 'left' ? 1 : -1; if (kind && t.kind === 'surface' && t.distance > 1.05 && R.map) t = await this.closer(t, side); if (kind && t.kind !== kind) throw new SkillError('That is a surface, not something to grasp. Choose a pixel in the middle of the thing.');
    const near = q => { if (can && R.travel - q.travel < .02) return can(q); const a = R.ahead(this.spot(q)); return a.f > .38 && a.f < .62 && a.l * side > -.06 && a.l * side < .34; };
    const T0 = R.time, W0 = performance.now(), note = w => this.trail.push([w, this.spy?.(), +(R.time - T0).toFixed(1), +((performance.now() - W0) / 1000).toFixed(1)]); this.trail = []; const been = [], stood = []; let detours = 0; // the trail is for test reports only
    if (t.kind.startsWith('part')) { // seen too steeply or from too far to tell its floor: go nearer until it can be measured
      if (!R.map) throw new SkillError('No map yet. Call scan_room first.');
      for (;;) { const b = R.base(); R.map.load = !!(R.hold.left || R.hold.right); let o = been.length < 3 ? R.map.outlook(b, this.spot(t), been.concat(b)) : null; if (!o && R.map.load) { R.map.load = false; o = been.length < 3 ? R.map.outlook(b, this.spot(t), been.concat(b)) : null; } if (!o) throw new SkillError('No level place to put things was found there. Choose a pixel on its floor or on a free surface.'); been.push(b); note('look from nearer'); await this.travel(R.driveReady(o.x, o.y, o.yaw)); try { t = await this.again(t); break; } catch (e) { if (!(e instanceof SkillError)) throw e; note(e.message); } }
    }
    for (let round = 0; ; round++) {
      if (!near(t) && this.unsure()) { note('lost'); note(await this.refind() ? 'found itself' : 'still lost'); }
      if (!near(t)) { if (!R.map) throw new SkillError('No map yet. Call scan_room first.'); const full = R.hold.left && R.hold.right && !kind, find = async () => (full && await this.stand(t, 0, can, stood)) || await this.stand(t, side, can, stood); R.map.load = !!(R.hold.left || R.hold.right); let s = await find(); if (!s && R.map.load) { R.map.load = false; s = await find(); } if (!s) { // the floor over there may just not have been seen yet: go where it can be seen
        const b = R.base(), o = been.length < 3 ? R.map.outlook(b, this.spot(t), been.concat(b)) : null; if (!o) throw new SkillError('No free standing place within reach of that. Try the other hand.'); been.push(b); note('look from nearer'); await this.travel(R.driveReady(o.x, o.y, o.yaw)); await this.see(); round--; continue; } note('chose place'); stood.push(s); try { await this.travel(R.driveReady(s.x, s.y, s.yaw, can && (() => can(t)))); } catch (e) { note(e.message); if (!(e instanceof SkillError) || ++detours > 2) throw e; await this.see(); if (!near(t)) { round--; continue; } } note('drove'); try { t = await this.again(t); } catch (e) { if (round || !(e instanceof SkillError) || this.lastFit) throw e; note(e.message); if (!(await this.refind())) throw e; note('found itself'); round++; continue; } note('looked again');
        const q = this.spot(t), a = R.ahead(q), more = a.f - (R.far - .035), b = R.base(), go = { x: b.x + more * Math.cos(b.yaw), y: b.y + more * Math.sin(b.yaw) }; if (more > .01 && more < .1 && !near(t)) { note('a little nearer'); try { await R.run(R.line(go.x, go.y)); } catch (e) { if (!(e instanceof SkillError)) throw e; } t = await this.again(t); } }
      else if (R.travel - t.travel > .02) t = await this.again(t);
      try { const v = await R.run(act(t)) || {}; note('did it'); return v; } catch (e) { note(e.message); if (/blocked/.test(e.message)) this.bumped = 1; if (round || !(e instanceof SkillError) || /stopped by|throw|out of reach/i.test(e.message) || (!kind && !R.hold[hand])) throw e; if (kind && R.hold[hand]) throw e; t = await this.again(t); }
    }
  }
  /** Drive, and check the position with the head camera on the way, while the wheels keep rolling. */
  /** What the two lenses measured, also kept as places the arms must not touch. Things in the hands are not obstacles. */
  async cloud() {
    const R = this.robot, P = await this.eyes.cloud(), b = R.base(), full = ['left', 'right'].filter(s => R.hold[s]); if (full.some(s => R.hold[s].soft)) return P;
    const own = full.map(s => { const h = R.handPose(s).p; return [...h, .06 + Math.max(.03, R.hold[s].r || .03) + (R.hold[s].below || 0) / 2]; }), near = []; for (let i = 0; i < P.length; i += 3) if (P[i + 2] > .4 && P[i + 2] < 1.8 && Math.hypot(P[i] - b.x, P[i + 1] - b.y) < 1.7 && !own.some(o => Math.hypot(P[i] - o[0], P[i + 1] - o[1], P[i + 2] - o[2]) < o[3])) near.push(P[i], P[i + 1], P[i + 2]);
    R.space.add(near, P.beyond); return P;
  }
  async travel(gen) {
    const R = this.robot, walls = R.map?.walls; let on = true, seen = { ...R.rolled }; const pause = ms => new Promise(r => setTimeout(r, ms));
    const watch = (async () => {
      while (on && walls) {
        const r = { ...R.rolled }; R.map.stand(R.base()); if (r.d + .65 * r.w - seen.d - .65 * seen.w < .4) { await pause(60); continue; } seen = r;
        await this.eyes.look('head'); if (!on) return; const { base: o, odo, rolled } = this.eyes.last.pose, P = await this.cloud();
        const f = this.place(P, o, rolled, odo); (this.fits ??= []).push(['way', +r.d.toFixed(2), +r.w.toFixed(2), f && [f.how, f.x, f.y, f.yaw, f.agree].map(v => v.toFixed ? +v.toFixed(3) : v)]); seen = { ...R.rolled };
      }
    })().catch(e => { (this.fits ??= []).push(['way failed', e.message]); });
    try { return await R.run(gen); } finally { on = false; await watch; }
  }
  /** Lost: turn on the spot, a view at a time, until all views together fit the known surfaces in one place only. */
  async refind() {
    const R = this.robot, map = R.map, all = [], h = R.base().yaw; if (!map?.walls) return false; this.onView?.('lost');
    try { await R.run(R.carry()); } catch (e) { if (!(e instanceof SkillError)) throw e; }
    if (!map.turnable(R.base().x, R.base().y)) { const b = R.base(); try { await R.run(R.line(b.x - .3 * Math.cos(h), b.y - .3 * Math.sin(h), true)); } catch (e) { if (!(e instanceof SkillError)) throw e; } }
    for (let i = 0; i < 6; i++) {
      await this.eyes.look('head'); const P = await this.cloud(), o = R.base(); for (const v of P.upright) all.push(v);
      const c = map.marks?.find(P.spots, o) ?? (i ? map.walls.fit(all, o, { d: .8, a: .48 }, { d: 9, w: 30 }) : null); (this.fits ??= []).push(['refind', i, c && [c.x, c.y, c.yaw, c.agree].map(v => +v.toFixed(3))]);
      if (c) { R.correct(c); R.rolled = { d: 0, w: 0 }; this.lastFit = c; this.bumped = 0; this.local = null; return true; }
      if (i < 5) await R.run(R.turn(wrap(R.base().yaw + Math.PI / 3)));
    }
    return false;
  }
  unsure() { const r = this.robot.rolled; return !this.lastFit && !!this.robot.map?.walls && (this.bumped || r.d + .7 * r.w > 2.6); }
  /** Result text plus a new head picture, so the outcome can be checked at once. */
  async withView(o) { const url = await this.see(); return [{ type: 'input_text', text: JSON.stringify({ ...o, state: this.brief() }) }, { type: 'input_text', text: 'Camera: head, now' }, { type: 'input_image', image_url: url, detail: 'original' }]; }
  /** The same, with an enlarged part of that picture showing the held cloth. */
  async withCloth(o) { const out = await this.withView(o); let url = null, L = [], ring = null; try { const c = await drape.seen(this.robot, this.eyes); L = c.tips; const S = drape.stretch(this.robot, this.eyes, c, this.reach_); this.reach_ = S.keep; ring = S; url = this.eyes.closeup(c.points, L, c.span, S.ring); } catch { /* the whole picture has to do */ } return url ? [...out, { type: 'input_text', text: 'The held cloth in that same head picture, enlarged. The yellow rulers show head picture pixels. ' + (L.length ? `Sharp points of its outline, corners or tips of folds, are marked: ${L.map((o, i) => `${'ABCDEF'[i]} x ${o.x} y ${o.y}`).join(', ')}. Judge by the hems which are true corners. For a marked one give its pixels exactly; for a corner without a letter read x and y off the rulers.` : 'Read x and y off them.') + (ring?.ring.length ? ` While both hands held the cloth, the tip hanging between them was measured ${ring.length.toFixed(2)} m from the fingertips that hold it now. The blue dots show where the cloth is that far from them: the same corner hangs on or close to the blue dots.` : '') }, { type: 'input_image', image_url: url, detail: 'original' }] : out; }
  /** Work out from a picture where it was taken: by the known surfaces, else by the view before it, which shows how the robot really moved since. Then learn from the picture.
   * o: believed pose when it was taken, r: wheels rolled since the last sure place, odo: wheel counters at that time. */
  place(P, o, r, odo) {
    const R = this.robot, M = R.map, L = this.local ??= { W: new Walls(), odo: null }; const span = { d: Math.min(.7, .1 + .15 * r.d + .03 * r.w), a: Math.min(.7, .08 + .05 * r.d + .06 * r.w) };
    // few recognised spots may only confirm what the wheels say; a jump beyond that needs many
    const fair = f => f && (f.n >= 60 || Math.hypot(f.x, f.y) < .015 + .05 * r.d + .012 * r.w && Math.abs(f.yaw) < .015 + .02 * r.d + .035 * r.w) ? f : null;
    let how = 'marks', c = fair(M.marks.fit(P.spots, o, span)) ?? fair(M.marks.fit(P.spots, o, { d: .7, a: .7 })); if (!c) { c = M.walls.fit(P.upright, o, null, r); how = 'room'; if (c && c.agree <= .62 && L.odo) c = null; }
    if (!c && L.odo) { const s = { d: odo.d - L.odo.d, w: odo.w - L.odo.w }; if (s.d < 1.3 && s.w < 2) { c = L.W.fit(P.upright, o, null, s); how = 'last view'; if (c && c.agree < .62) c = null; } if (!c) { const f = v => v && [v.x, v.y, v.yaw, v.v, v.rival, v.agree, v.known, v.was?.agree, v.was?.known].map(q => +(q ?? 0).toFixed(3)); (this.fits ??= []).push(['no', P.upright.length / 3, [s.d, s.w].map(v => +v.toFixed(2)), 'room', f(M.walls.last), 'last', f(L.W.last)]); } }
    // bumped or skidded: look wider, but then only a clear match counts
    let skid = false; if (!c && this.robot.odo.d + this.robot.odo.w > 0) { c = M.walls.fit(P.upright, o, { d: .4, a: .55 }, { d: 9, w: 30 }); if (c) { how = 'room'; skid = true; } }
    this.lastFit = c; if (c) { if (how !== 'last view') { if (!skid) R.learnSlip(c, r); R.correctFrom(o, c, r); } else R.correctFrom(o, c, { d: .75 * r.d, w: .75 * r.w, t: r.t }); shift(P, o, c); shift(P.upright, o, c); shiftSpots(P.spots, o, c); }
    if (how === 'marks' && c ? c.n >= 40 : (c ? how === 'room' && c.agree > .8 : r.d < .4 && r.w < .5)) M.marks.add(P.spots, c ? { x: o.x + c.x, y: o.y + c.y, yaw: o.yaw + c.yaw } : o);
    const left = how !== 'last view' ? { d: 0, w: 0 } : { d: .25 * r.d, w: .25 * r.w };
    if (!c) this.learn(P, r); else if (how !== 'last view' ? c.agree > .75 : left.d < .5 && left.w < .8) { M.walls.add(P.upright, true, R.base()); M.add(P); } else M.add(P, true);
    if (P.upright.length > 900 && (c || !L.odo || odo.d - L.odo.d > 1.3 || odo.w - L.odo.w > 2)) { L.W.clear().add(P.upright); L.odo = odo; }
    return c && { ...c, how };
  }
  /** A view that does not match: still sure of the place from the last fix, or looking at a part of the room never seen before. Then it is new knowledge. */
  learn(P, r) { const M = this.robot.map, sure = r.d < .5 && r.w < .6, fresh = r.d < 2 && r.w < 4 && (M.walls.last?.was?.known ?? 1) < .35 && !(M.walls.last?.agree > .75 && M.walls.last?.known > .5); if (sure || fresh) M.walls.add(P.upright, true, this.robot.base()); if (r.d < 3 && r.w < 7) M.add(P, true); }
  async see() { const url = await this.eyes.look('head'); const R = this.robot, map = R.map; if (!map) return url;
    const { base: o, odo, rolled: r } = this.eyes.last.pose, P = await this.cloud(), f = map.walls ? this.place(P, o, r, odo) : null; if (!f && map.walls) this.why = map.walls.last; if (f) this.bumped = 0;
    (this.fits ??= []).push(['look', +r.d.toFixed(2), +r.w.toFixed(2), f && [f.how, f.x, f.y, f.yaw, f.agree].map(v => v.toFixed ? +v.toFixed(3) : v), f?.n]);
    this.eyes.last.pose = { ...this.eyes.lens(), travel: R.travel, self: this.eyes.self(), tight: this.eyes.tight() }; if (!map.walls) map.add(P); map.stand(R.base()); this.onView?.('after'); return url; }
  async run(name, a) {
    const R = this.robot, text = o => JSON.stringify(o), pic = (t, url) => [{ type: 'input_text', text: t }, { type: 'input_image', image_url: url, detail: 'original' }];
    try {
      switch (name) {
        case 'look': { const cams = [...new Set(a.cameras)], out = []; if (!cams.length) throw new SkillError('Name at least one camera.'); for (const c of cams) out.push(...pic(`Camera: ${c}`, c === 'head' ? await this.see() : await this.eyes.look(c))); out.push({ type: 'input_text', text: text(this.state()) }); return out; }
        case 'scan_room': {
          if (R.map?.views) { R.map.load = !!(R.hold.left || R.hold.right); const c = R.map.clearing(R.base()); if (c) await this.travel(R.driveReady(c.x, c.y, c.yaw)); else await R.run(R.carry()); }
          const out = [], h0 = R.base().yaw, fresh = !R.map?.views, N = 8, views = []; if (!fresh) R.map.stand(R.base());
          for (let i = 0; i < N; i++) { // the next turn starts while the last pair of pictures is still being compared
            let url, work; const o = R.base(); if (fresh) { url = await this.eyes.look('head'); const at = this.eyes.last.pose.base; work = this.cloud().then(P => { views[i] = { P, o: at }; }); } else url = await this.see();
            if (i) out.push(...pic(`Head camera, heading ${deg(o.yaw)} degrees`, url)); await Promise.all([work, R.run(R.turn(wrap(h0 + (i + 1) * 2 * Math.PI / N)))]);
          }
          if (fresh) { // the last look faces the same way as the first: the difference is wheel slip, shared out over the turn
            await this.eyes.look('head'); const P = await this.cloud(), first = new Walls(); first.add(views[0].P.upright); const all = new Marks(), at0 = views[0].o; all.add(views[0].P.spots, at0); const c = all.fit(P.spots, R.base(), { d: .15, a: .3 }) ?? first.fit(P.upright, R.base(), { d: .06, a: .14 }, { d: 2, w: 12 }); this.lastFit = c; R.map = new FloorMap(); R.map.walls = new Walls(); R.map.marks = new Marks(); this.local = null; R.map.stand(R.base());
            if (c) { R.correct(c); R.slip *= 1 + c.yaw / (2 * Math.PI); }
            // each view is laid onto the ones before it, starting from its share of the slip
            views.forEach(({ P, o }, i) => { const own = { x: 0, y: 0, yaw: 0 }; if (c) { own.x = c.x * i / N; own.y = c.y * i / N; own.yaw = c.yaw * i / N; shift(P, o, own); shift(P.upright, o, own); shiftSpots(P.spots, o, own); } const at = { x: o.x + own.x, y: o.y + own.y, yaw: o.yaw + own.yaw }, g = i ? R.map.marks.fit(P.spots, at, { d: .08, a: .1 }) : null, f = i && !g ? R.map.walls.fit(P.upright, at, { d: .06, a: .04 }) : null, m = g ?? (f && f.agree > .55 && f.agree > f.before + .02 ? f : null); if (m) { shift(P, at, m); shift(P.upright, at, m); shiftSpots(P.spots, at, m); } R.map.marks.add(P.spots, m ? { x: at.x + m.x, y: at.y + m.y, yaw: at.yaw + m.yaw } : at); R.map.add(P); R.map.walls.add(P.upright); });
          }
          out.push(...pic(`Head camera, now, heading ${deg(R.base().yaw)} degrees`, await this.see())); const b = R.base(); out.push({ type: 'input_text', text: text({ ok: true, map: R.map.sketch(b), map_format: 'seen from above, 0.2 m per character, up is +x, left is +y, R robot, # obstacle, . free floor, blank unseen', state: this.brief() }) }); return out; }
        case 'locate': { const out = []; for (const q of a.points.slice(0, 12)) { try { out.push({ pixel: [q.x, q.y], ...this.tell(this.keep(await this.eyes.locate(Math.round(q.x), Math.round(q.y)))) }); } catch (e) { out.push({ pixel: [q.x, q.y], problem: e.message }); } } return text({ found: out }); }
        case 'pick': { const t = await this.aim(a), what = o => ({ x: (o.hollow?.center || o.center)[0], y: (o.hollow?.center || o.center)[1], points: o.points, bottom: o.bottom_z, top: o.top_z, width: o.width, long: o.long, hollow: !!o.hollow, around: o.around }), done = await this.reachFor(a.hand, t, 'object', o => R.pick(a.hand, what(o)), o => R.canPick(a.hand, what(o))); return await this.withView({ ok: true, ...done, note: 'Check in the picture that the hand holds the right thing.' }); }
        case 'place': { const t = await this.aim(a), where = s => { const p = s.hollow ? [...s.hollow.center, s.hollow.floor_z] : s.kind === 'object' ? [s.center[0], s.center[1], s.top_z] : s.point; return { x: p[0], y: p[1], z: p[2], rim: s.hollow ? s.top_z : s.rim ?? s.top_z, room: s.hollow ? s.hollow.rim_radius : s.room }; }, done = await this.reachFor(a.hand, t, null, s => R.place(a.hand, where(s)), s => R.canPlace(a.hand, where(s))); return await this.withView({ ok: true, ...done, note: 'Check in the picture that it rests where you wanted.' }); }
        case 'hold_up': {
          const c = a.x != null && a.y != null ? (await this.eyes.patch(Math.round(a.x), Math.round(a.y))).seed : null; await R.run(drape.holdUp(R, a.hand));
          if (c) { // stand where both hands can work above that place, facing it
            if (!R.map) throw new SkillError('No map yet. Call scan_room first.'); const able = () => drape.over(R, c); if (!able()) { let s = null; for (const load of [true, false]) { R.map.load = load; for (const b of R.map.spots(R.base(), c, 0, R.far + .1, 16)) { await new Promise(r => setTimeout(r, 0)); if (R.from(b, able)) { s = b; break; } } if (s) break; } if (s) { await this.travel(R.driveReady(s.x, s.y, s.yaw)); await R.run(drape.holdUp(R, a.hand)); } }
          }
          return await this.withCloth({ ok: true, note: 'The other hand is free. Choose the next corner in this picture. If this hand holds a corner, its neighbours are the ones hanging at the sides, not the lowest. The corner the other hand just let go of usually hangs lowest now: taking it again only repeats the last pull. A side corner may be folded in and carry no letter: follow the hem that runs down from the holding hand to its end.' }); }
        case 'lay_cloth': {
          if (!R.hold.left?.soft || !R.hold.right?.soft) throw new SkillError('Both hands have to hold the cloth, one at each end of an edge.'); const c = (await this.eyes.patch(Math.round(a.x), Math.round(a.y))).seed, w = (await R.run(drape.taut(R))).width, H = await drape.hangs(R, this.eyes), able = () => drape.canLay(R, c, w, H); this.laid = { w, H, c };
          if (!able()) { if (!R.map) throw new SkillError('No map yet. Call scan_room first.'); let s = null; for (const load of [true, false]) { R.map.load = load; for (const b of R.map.spots(R.base(), c, 0, R.far + .1, 16)) { await new Promise(r => setTimeout(r, 0)); if (R.from(b, able)) { s = b; break; } } if (s) break; } if (!s) throw new SkillError('There is no free standing place from which both hands can lay it there. Choose a spot nearer to the edge of the surface.');
            await this.travel(R.driveReady(s.x, s.y, s.yaw)); }
          await R.run(drape.layDown(R, c, w, H, { keep: a.keep_hold })); return await this.withView({ ok: true, ...(a.keep_hold ? { note: 'Both hands still hold the edge nearest to the robot. fold_over carries it on.' } : { note: 'Check in the picture how the cloth lies.' }) }); }
        case 'fold_over': { if (!R.hold.left?.soft || !R.hold.right?.soft) throw new SkillError('Both hands have to hold an edge of cloth that lies on a surface.'); const c = (await this.eyes.patch(Math.round(a.x), Math.round(a.y))).seed, m = drape.between(R); await R.run(drape.overPair(R, [c[0] - m[0], c[1] - m[1]])); return await this.withView({ ok: true, note: 'Check in the picture how the cloth lies. These fingers cannot pinch cloth that lies flat, so small corrections there only push it about. If it is folded as asked, leave it. If it is not, grab it where it stands up, hold it up and open it again.' }); }
        case 'grab_cloth': { const o = drape.other(a.hand); if (R.hold[o]?.soft && !R.hold[a.hand] && R.hold[o].tone) { let h = null; { const { points: P, tips } = await drape.seen(R, this.eyes), px = p => this.eyes.pixel(p, this.eyes.last.pose), near = c => { let e = null, best = 1e9; for (const p of P) { const q = px(p), d = q ? Math.hypot(q[0] - c.x, q[1] - c.y) : 1e9; if (d < best) { best = d; e = p; } } return { e, best }; }; if (P.length > 40) { const c = tips.map(c => ({ ...c, d: Math.hypot(c.x - a.x, c.y - a.y) })).sort((p, q) => p.d - q.d)[0], n = near(c && c.d < 6 ? c : a); if (n.best < 40) h = { point: n.e, corner: !!(c && c.d < 6), points: P, around: [], tone: R.hold[o].tone }; } if (!h) throw new SkillError('That pixel is not on the hanging cloth. Choose one on it, or let go of the cloth first.'); } if (h) { let got; try { got = await drape.takeHung(R, this.eyes, a.hand, h); } catch (e) { if (!(e instanceof SkillError)) throw e; if (R.hold[o]) try { await R.run(drape.holdUp(R, o)); } catch (x) { return await this.withView({ ok: false, problem: `${e.message} ${x.message}` }); } return R.hold[o] ? await this.withCloth({ ok: false, problem: e.message, note: 'The other hand holds the cloth up again.' }) : await this.withView({ ok: false, problem: e.message }); } const t = await R.run(drape.taut(R)), weak = ['left', 'right'].filter(s => R.between(s, R.hold[s].one) < BODY.meet); return await this.withCloth({ ok: true, ...got, pulled_taut_width_m: r3(t.width), ...(weak.length ? { barely_held_by: weak, warning: 'By the finger motors only a thin edge is left between those fingertips. It will slip if that hand has to carry the cloth: hold it up with the other hand, then take this end again.' } : {}), note: (t.crept ? 'Both hands hold the cloth, but the pull stopped early because the cloth began to creep out of the fingertips, so the edge between them may still sag.' : 'Both hands hold the cloth and pulled until the arm motors felt it.') + ' Look at its shape: only between two neighbouring corners it hangs as one flat sheet with a straight upper edge. If it hangs as a triangle, the hands hold two opposite corners, and the tip hanging between them is a neighbour of both: hold it up with one hand and then take that tip, not the corner the other hand just had.' }); } }
          const t = await this.cloth(a), what = o => ({ x: o.point[0], y: o.point[1], z: o.point[2], points: o.points, around: o.around }), done = await this.reachFor(a.hand, t, 'cloth', o => R.grab(a.hand, what(o)), o => R.canGrab(a.hand, what(o))); R.hold[a.hand].tone = t.tone; return await this.withView({ ok: true, ...done, note: 'Check in the picture that only the cloth you wanted came along.' }); }
        case 'fold_cloth': {
          const H = [], what = o => ({ x: o.point[0], y: o.point[1], z: o.point[2], points: o.points, around: o.around }); for (const m of a.moves.slice(0, 2)) { if (H.some(q => q.hand === m.hand)) throw new SkillError('Give each hand at most one move.'); H.push({ hand: m.hand, from: await this.cloth(m.from), to: (await this.eyes.patch(Math.round(m.to.x), Math.round(m.to.y))).seed }); }
          if (!H.length) throw new SkillError('Give at least one move.'); for (const m of H) if (R.hold[m.hand]) throw new SkillError(`The ${m.hand} hand holds something. Place it first.`);
          const moves = () => Object.fromEntries(H.map(m => [m.hand, { from: what(m.from), to: m.to }])), able = () => H.every(m => R.canGrab(m.hand, what(m.from)) && [.5, 1].every(k => { const g = R.pinchFor(m.hand, what(m.from)), d = [0, 1].map(i => m.to[i] - m.from.point[i]); return R.ik(m.hand, [g.at[0] + d[0] * k, g.at[1] + d[1] * k, g.at[2] + (m.to[2] - m.from.point[2]) * k + (k < 1 ? Math.hypot(...d) / 2 : 0)], g.R, R.cmd, 150).ep < .02; }));
          if (!able()) { if (!R.map) throw new SkillError('No map yet. Call scan_room first.'); const mid = [0, 1, 2].map(k => H.reduce((s, m) => s + m.from.point[k] + m.to[k], 0) / (2 * H.length)), side = H.length > 1 ? 0 : H[0].hand === 'left' ? 1 : -1; let s = null; R.map.load = false;
            for (const b of R.map.spots(R.base(), mid, side, R.far - .02, 14)) { await new Promise(r => setTimeout(r, 0)); if (R.from(b, able)) { s = b; break; } } if (!s) throw new SkillError('There is no free standing place from which this works. Try one hand, the other hand, or a shorter move.');
            await this.travel(R.driveReady(s.x, s.y, s.yaw)); for (const m of H) m.from = await this.again(m.from); }
          const done = await R.run(R.fold(moves())); return await this.withView({ ok: true, ...done, note: 'Check in the picture how the cloth lies now.' }); }
        case 'press': { if (R.hold[a.hand]) throw new SkillError(`The ${a.hand} hand holds something. Use the other hand.`); const t = await this.aim(a), done = await this.reachFor(a.hand, t, null, s => { const yaw = R.base().yaw, down = a.direction === 'down', p = s.kind === 'object' && down ? [s.center[0], s.center[1], s.top_z] : s.point ?? [s.center[0], s.center[1], (s.bottom_z + s.top_z) / 2]; return R.press(a.hand, p, down ? [0, 0, -1] : [Math.cos(yaw), Math.sin(yaw), 0]); }); return await this.withView({ ok: true, ...done }); }
        case 'pour': { const t = await this.aim(a), done = await this.reachFor(a.hand, t, null, s => { const p = s.kind === 'object' ? [s.center[0], s.center[1], s.top_z] : s.point; return R.pour(a.hand, [p[0], p[1], p[2] + .02]); }); return await this.withView({ ok: true, ...done }); }
        case 'drive_to': {
          if (!R.map) throw new SkillError('No map yet. Call scan_room first.'); const yaw = rad(a.heading_deg), b = R.map.nearest(R.base(), { x: a.x, y: a.y, yaw }); if (!b) throw new SkillError('No free floor known within 1 m of that. Choose visible free floor, or scan_room.');
          await this.travel(R.driveReady(b.x, b.y, b.yaw)); const off = Math.hypot(b.x - a.x, b.y - a.y); return await this.withView({ ok: true, ...(off > .04 ? { note: `That spot is blocked or not seen yet. Stopped at the nearest free one, ${off.toFixed(2)} m away.` } : {}) }); }
        case 'move_hand': await R.run(R.hand(a.hand, [a.x, a.y, a.z], handRotation(rad(a.heading_deg), rad(a.pitch_deg)))); return text({ ok: true, state: this.brief() });
        case 'set_fingers': if (a.action === 'open') { await R.run(R.openHand(a.hand)); return text({ ok: true, state: this.brief() }); } return text({ ok: true, finger_motors_feel_object: await R.run(R.closeHand(a.hand)), state: this.brief() });
        case 'set_joints': { const t = {}; for (const { name: n, target } of a.joints) { const j = R.J[n]; if (!j || n.includes('Wheel')) throw new SkillError('Unknown joint ' + n); if (!Number.isFinite(target) || target < j.lo - 1e-6 || target > j.hi + 1e-6) throw new SkillError(`${n} must be between ${j.lo.toFixed(2)} and ${j.hi.toFixed(2)}`); t[n] = target; } await R.run(R.joints(t)); return text({ ok: true, state: this.state() }); }
        case 'set_motion': if (R.plain) return text({ ok: false, problem: 'The person has switched motion planning off. Carry on without it.' }); R.style = styled({ style: a.style, way: a.arm_way }); return text({ ok: true, style: a.style, arm_way: R.style.way });
        case 'rest': for (const s of ['left', 'right']) if (!R.hold[s]) await R.run(R.leave(s)); return text({ ok: true, state: this.brief() });
        default: throw new SkillError('Unknown tool ' + name);
      }
    } catch (e) { return text({ ok: false, problem: e.message, state: this.brief() }); }
  }
}

const DOING = { hold_up: () => 'Holding it up', lay_cloth: () => 'Laying it down', fold_over: () => 'Folding it over', fold_cloth: () => 'Folding', grab_cloth: a => `Taking the cloth with ${a.hand} hand`, press: () => 'Pressing', pour: () => 'Pouring',  look: a => `Looking through ${a.cameras?.map(c => c.replace('_', ' ')).join(' and ') || 'camera'}`, scan_room: () => 'Looking around the room', locate: () => 'Judging distance', pick: a => `Picking up with ${a.hand} hand`, place: () => 'Placing it down', drive_to: () => 'Driving', move_hand: a => `Moving ${a.hand} hand`, set_fingers: a => a.action === 'open' ? 'Opening hand' : 'Closing hand', set_joints: () => 'Moving joints', rest: () => 'Resting arms' };

/** The conversation loop: model turn, tool call, result, next model turn. */
export class Agent {
  constructor(tools, ui) { this.tools = tools; this.ui = ui; this.history = []; this.effort = localStorage.effort || 'low'; this.useSkills = localStorage.skills !== 'off'; this.turns = []; this.record = []; this.rules = instructions; this.used = new Set(); this.name(); }
  /** Every conversation gets its own saved log. */
  name() { this.id = new Date().toLocaleString('sv').replace(' ', '_').replace(/:/g, '-') + (this.label ? '_' + this.label : ''); }
  get running() { return !!this.abort; }
  clear() { this.history = []; this.used.clear(); this.name(); this.tools.reset(); }
  stop() { this.abort?.abort(); this.tools.robot.stop(); }
  async ask(message) {
    if (this.running) return; const T0 = performance.now(), log = []; const abort = this.abort = new AbortController(), start = this.history.length;
    this.history.push({ role: 'user', content: [{ type: 'input_text', text: message }] }); this.record.push({ user: message });
    try {
      for (let step = 0; step < 150; step++) {
        this.ui.activity('Thinking'); const t0 = performance.now(), items = await this.patient(abort.signal); this.turns.push(Math.round(performance.now() - t0));
        this.history.push(...items); const calls = items.filter(i => i.type === 'function_call'); if (!calls.length) { if (this.useSkills && log.length > 3) this.learning = this.learn(message, items, log, Math.round((performance.now() - T0) / 1000)); return; }
        for (const c of calls) {
          let output; try { const args = JSON.parse(c.arguments || '{}'); this.ui.activity(DOING[c.name]?.(args) || 'Working'); output = abort.signal.aborted ? '{"ok":false,"problem":"Stopped by the user."}' : await this.act(c.name, args, log); } catch { output = '{"ok":false,"problem":"Arguments were not valid JSON."}'; }
          this.history.push({ type: 'function_call_output', call_id: c.call_id, output }); this.record.push({ asked: `${c.name} ${c.arguments}`, got: output });
        }
        this.trim(); abort.signal.throwIfAborted();
      }
      this.ui.say('I took many steps without finishing, so I stopped. Tell me how to continue.');
    } catch (e) {
      if (abort.signal.aborted) this.ui.say('Stopped.'); else { this.ui.error(e.message, e.code); }
      if (!this.history.slice(start + 1).length) this.history.length = start; // nothing happened: forget the failed request
    } finally { this.abort = null; this.ui.activity(null); }
  }
  /** One tool call, and a line about it for the review afterwards: what was asked, how long it took, what went wrong. */
  async act(name, args, log) { const t = performance.now(), out = await this.tools.run(name, args), said = typeof out === 'string' ? out : out.find(p => p.text?.startsWith('{'))?.text ?? ''; let r = {}; try { r = JSON.parse(said); } catch { /* pictures only */ } const { x, y, heading_deg, points, ...rest } = args; if (points) rest.count = points.length; if (!rest.id) delete rest.id; const missed = (this.tools.trail || []).filter(t => t[0].length > 30).length; log.push(`${name} ${JSON.stringify(rest)}: ${Math.round((performance.now() - t) / 1000)} s, ${r.ok === false ? 'failed: ' + r.problem : 'done'}${missed && /pick|place|grab/.test(name) ? `, with ${missed} missed attempt(s) inside` : ''}`); return out; }
  /** After a chore: compare it with earlier runs here and let the model keep, improve or drop skills of this place. Runs beside the robot, sends text only. */
  async learn(chore, items, log, seconds) {
    const post = (path, b) => fetch('/api/skills/' + path, { method: 'POST', headers: { 'content-type': 'application/json', 'x-homebot': '1' }, body: JSON.stringify({ ...b, room: this.room }) }).then(r => r.json()), said = items.flatMap(i => i.content || []).map(c => c.text || '').join(' ');
    try {
      const done = !/\b(couldn.t|could not|can.t|cannot|unable|failed)\b/i.test(said), { before = [], undone } = await post('run', { run: { chore, done, known: true, seconds, calls: log.length, steps: log, failed: log.filter(l => l.includes('failed:')).length, skills: [...this.used] } });
      const best = before.filter(r => r.steps && r.chore === chore).sort((a, b) => a.seconds - b.seconds)[0];
      const input = [{ role: 'user', content: [{ type: 'input_text', text: `Chore: ${chore}\nIt took ${seconds} s. Your closing words: ${said}${undone ? '\nThis was clearly slower than the best run, so the skills of that best run were put back. Do not bring back the advice this run followed.' : ''}\n\nSteps:\n${log.join('\n')}\n\nEarlier runs here, oldest first:\n${before.map(r => `${r.chore}: ${r.seconds} s, ${r.calls} steps, ${r.failed} failed, skills known: ${r.skills.join(', ') || 'none'}`).join('\n') || 'none'}${best ? `\n\nSteps of the fastest earlier run of a chore like this (${best.seconds} s):\n${best.steps.join('\n')}` : ''}` }] }];
      for (let k = 0; k < 4; k++) { const out = await this.turn(null, { input, review: true }), calls = out.filter(i => i.type === 'function_call'); input.push(...out); if (!calls.length) break; for (const c of calls) { const j = await post(c.name === 'drop_skill' ? 'drop' : 'save', { skill: JSON.parse(c.arguments) }); (this.learned ??= []).push([c.name, JSON.parse(c.arguments), j]); input.push({ type: 'function_call_output', call_id: c.call_id, output: JSON.stringify(j) }); } }
    } catch (e) { (this.learned ??= []).push(['failed', e.message]); }
  }
  /** Old pictures are dropped so requests stay small and fast. */
  trim() { let n = 0; for (let i = this.history.length - 1; i >= 0; i--) { const h = this.history[i]; if (h.type !== 'function_call_output' || typeof h.output === 'string') continue; h.output = h.output.map(p => p.type === 'input_image' && ++n > KEEP_PICTURES ? { type: 'input_text', text: '[older picture removed]' } : p); } }
  /** A busy server is no reason to give up a chore: wait a little and ask again. */
  async patient(signal, own) { for (let k = 0; ; k++) try { return await this.turn(signal, own); } catch (e) { if (k > 3 || signal?.aborted || !/overloaded|ended early|try again later|server_error|failed to fetch|returned 5/i.test(e.message)) throw e; this.ui.activity('Astra is busy, waiting'); await new Promise(r => setTimeout(r, 4000 * (k + 1))); } }
  async turn(signal, own) {
    const r = await fetch('/api/respond', { method: 'POST', signal, headers: { 'content-type': 'application/json', 'x-homebot': '1', 'x-homebot-run': this.id }, body: JSON.stringify({ input: this.history, effort: this.effort, skills: this.useSkills, room: this.room, ...own }) }); const ui = own ? null : this.ui; if (!own && this.useSkills) for (const k of (r.headers.get('x-homebot-skills') || '').split(',')) if (k) this.used.add(k);
    if (!r.ok) { const j = await r.json().catch(() => ({})); throw Object.assign(Error(j.error || 'The request failed.'), { code: j.code }); }
    const items = []; let text = '', buf = '', done = false; const dec = new TextDecoder(), rd = r.body.getReader();
    for (;;) {
      const { value, done: end } = await rd.read(); if (end) break; buf += dec.decode(value, { stream: true }).replace(/\r/g, '');
      for (let i; (i = buf.indexOf('\n\n')) >= 0;) {
        const data = buf.slice(0, i).split('\n').filter(l => l.startsWith('data:')).map(l => l.slice(5)).join('\n').trim(); buf = buf.slice(i + 2); if (!data || data === '[DONE]') continue; const e = JSON.parse(data);
        if (e.type === 'response.output_text.delta') { text += e.delta; ui?.say(text, true); }
        else if (e.type === 'response.output_item.done') items.push(e.item);
        else if (e.type === 'response.completed') { done = true; }
        else if (e.type === 'response.failed' || e.type === 'response.incomplete' || e.type === 'error') { const x = e.response?.error || e.error || e; throw Object.assign(Error(x.code === 'subscription_sharing_usage_limit_exceeded' ? 'Your ChatGPT plan limit is reached for now.' : x.message || 'The model stopped early.'), { code: x.code }); }
      }
    }
    if (!done) throw Error('The connection ended early.'); if (text) ui?.say(text); return items;
  }
}
