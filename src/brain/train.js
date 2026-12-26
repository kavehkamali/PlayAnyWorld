// The robot practises with one part of its body and measures itself: motors and its own cameras only. What it keeps are numbers about
// the robot (skills/robot/learned.json), true in every room. Nothing about a room or a thing is kept.
import { BODY } from './grasp.js';
import { clamp, handRotation, wrap } from './math.js';
import { Stretch, STYLE, choose, timing } from './motion/index.js';
import { pack } from './motion/limbs.js';
const mean = a => a.reduce((s, v) => s + v, 0) / Math.max(1, a.length), mid = a => [...a].sort((x, y) => x - y)[a.length >> 1], SIDES = ['left', 'right'], TICK = .02, G = 9.81;

export class Trainer {
  constructor(robot, tools, say = () => {}) { Object.assign(this, { R: robot, T: tools, say, on: false, log: [] }); }
  stop() { this.on = false; this.R.stop(); }
  async train(part) { this.on = true; this.log = []; try { return await this[part](); } finally { this.on = false; } }
  check() { if (!this.on) throw Error('Training stopped.'); }
  /** Run a motion and call each() after every tick of it. */
  async run(gen, each = () => {}) { this.check(); return this.R.run((function* () { for (;;) { const { value, done } = gen.next(); if (done) return value; yield value; each(); } })()); }

  // ---------- wheels: how far a turn of the wheels really carries the robot, and how hard they may push off ----------
  async wheels() {
    const { R, T } = this, was = R.learned.wheels ?? {}; R.know({ ...R.learned, wheels: {} }); this.say('Looking around'); JSON.parse(''.concat([].concat(await T.run('scan_room', {})).find(o => o.text)?.text ?? '{"ok":true}').match(/^\{.*\}$/s)?.[0] ?? '{}');
    if (!R.map?.views) throw Error('The room could not be mapped.'); const turn = R.slip, rolls = [], tries = []; const home = R.base(), look = async () => { const n = T.fits?.length || 0; await T.see(); const f = T.fits.slice(n).reverse().find(x => x[0] === 'look')?.[3]; return f ? { x: f[1], y: f[2], yaw: f[3] } : null; };
    for (const a of [1, 1.4, 1.8, 2.3]) { this.say(`Driving, push-off ${a} m/s²`); const miss = [], behind = []; R.know({ ...R.learned, wheels: { a } });
      for (let k = 0; k < 4; k++) { this.check(); const b = R.base(), map = R.map; let to = null; for (let d = 1.1; d > .4 && !to; d -= .1) for (const s of k % 2 ? [-1, 1] : [1, -1]) { const q = { x: b.x + s * d * Math.cos(b.yaw), y: b.y + s * d * Math.sin(b.yaw), yaw: b.yaw }; if (map.straight(b, q, b.yaw)) { to = { ...q, back: s < 0, d }; break; } } if (!to) { await this.run(R.turn(wrap(b.yaw + .8))); k--; if (tries.push(['turned']) > 30) break; continue; }
        await look(); const c0 = R.base(); await this.run(R.line(to.x, to.y, to.back), () => { const w = R.m; behind.push(Math.max(Math.abs(Math.abs(R.wheel[0]) - Math.abs(w.Left_Wheel_Joint.vel)), Math.abs(Math.abs(R.wheel[1]) - Math.abs(w.Right_Wheel_Joint.vel))) * .085); });
        await this.run(R.wait(.3)); const c = await look(); if (!c) continue; const along = (c.x * Math.cos(c0.yaw) + c.y * Math.sin(c0.yaw)) * (to.back ? -1 : 1); miss.push(Math.hypot(c.x, c.y)); rolls.push(along / to.d); }
      tries.push({ a, seen: miss.length, miss_mm: +(1000 * mean(miss)).toFixed(1), behind: +Math.max(0, ...behind).toFixed(3) }); if (!miss.length || mean(miss) > .015) break; }
    const good = tries.filter(t => t.seen >= 2 && t.miss_mm <= 15), a = good.length ? good[good.length - 1].a * .85 : was.a ?? 1; this.log = tries;
    const values = { turn: +clamp(turn, .92, 1.05).toFixed(4), roll: +clamp(1 + (rolls.length > 3 ? mid(rolls) : 0), .95, 1.05).toFixed(4), a: +a.toFixed(2) }; R.know({ ...R.learned, wheels: values });
    try { await T.travel(R.driveReady(home.x, home.y, home.yaw)); } catch { /* stays where it is */ } return { values, trials: rolls.length };
  }

  // ---------- arms: how late each motor follows, and how quick they can go before they miss ----------
  async arms() {
    const { R, T } = this, late = {}; R.know({ ...R.learned, arms: {} }); let n = 0;
    this.say('Measuring how late every arm motor follows'); const N = Object.keys(R.J).filter(j => /shoulder|elbow|wrist/.test(j)), base = { ...R.cmd }, S = {}; for (const j of N) S[j] = [0, 0];
    for (const w of [1, -1, 0]) { const t = {}; for (const j of N) { const l = R.J[j]; t[j] = clamp(base[j] + w * (j.includes('roll') || j.includes('_yaw') ? .22 : .35), l.lo + .05, l.hi - .05); } for (let k = 0; k < 2; k++) { let was = { ...R.sent ?? R.cmd }; await this.run(R.joints(k ? base : t, 1.2), () => { for (const j of N) { const v = (R.sent[j] - was[j]) / TICK; S[j][0] += (R.sent[j] - R.m[j].pos) * v; S[j][1] += v * v; } was = { ...R.sent }; n++; }); await this.run(R.wait(.2)); } }
    for (const j of N) { const k = j.replace(/^(left|right)_/, ''); (late[k] ??= []).push(R.J[j].late0 + (S[j][1] > .01 ? S[j][0] / S[j][1] : 0)); } const follow = Object.fromEntries(Object.entries(late).map(([k, v]) => [k, +clamp(mean(v), 0, .08).toFixed(4)])); R.know({ ...R.learned, arms: { follow } });
    // the same free moves, quicker and quicker, until the hand no longer ends where it should or trails too far
    const spots = []; let s = 5; const rnd = () => (s = (s * 1664525 + 1013904223) >>> 0) / 2 ** 32; while (spots.length < 8) { const side = SIDES[spots.length % 2], m = side === 'left' ? 1 : -1, f = .36 + .22 * rnd(), l = m * (.1 + .3 * rnd()), z = 1.12 + .28 * rnd(), W = handRotation(m * -.4 * rnd(), .3 + .8 * rnd(), 0); spots.push({ side, f, l, z, W }); }
    const at = q => { const b = R.base(), c = Math.cos(b.yaw), e = Math.sin(b.yaw), W = q.W; return { p: [b.x + q.f * c - q.l * e, b.y + q.f * e + q.l * c, q.z], R: [c * W[0] - e * W[3], c * W[1] - e * W[4], c * W[2] - e * W[5], e * W[0] + c * W[3], e * W[1] + c * W[4], e * W[2] + c * W[5], W[6], W[7], W[8]] }; }, tries = [];
    for (const quick of [1, 1.2, 1.4, 1.65, 1.9]) { this.say(`Free arm moves at ${quick} times the speed`); R.know({ ...R.learned, arms: { follow, quick } }); const trail = [], end = [], T0 = R.time; for (const q of spots) { const g = at(q); if (R.ik(q.side, g.p, g.R, R.cmd, 150).ep > .01) continue; try { await this.run(R.sweep(q.side, [g]), () => trail.push(R.lag(q.side))); } catch (e) { this.check(); continue; } end.push(Math.hypot(...R.handPose(q.side).p.map((v, i) => v - g.p[i]))); n++; }
      tries.push({ quick, seconds: +(R.time - T0).toFixed(2), trail_mm: +(1000 * Math.max(...trail)).toFixed(1), end_mm: +(1000 * mean(end)).toFixed(2) }); if (Math.max(...trail) > .7 * BODY.lag || mean(end) > .004) break; }
    this.log = tries; const ok = tries.filter(t => t.trail_mm < 700 * BODY.lag && t.end_mm <= 4), best = ok.sort((a, b) => a.seconds - b.seconds)[0] ?? { quick: 1 }; R.know({ ...R.learned, arms: { follow, quick: best.quick } });
    // now between things that the cameras see: how much room do the arms need so that nothing is touched?
    let clear = .05; if (T.eyes) { this.say('Looking for things to move around'); const touched = await this.around(clear); if (touched) { clear = .07; } } const values = { follow, quick: best.quick, clear }; R.know({ ...R.learned, arms: values });
    for (const x of SIDES) await this.run(R.leave(x)); return { values, trials: n };
  }
  /** Go near the closest table-high things and swing the hands between them. Counts how often an arm feels something. */
  async around(clear) {
    const { R, T } = this; const L = await this.shapes(true); if (!L.length) return 0; let felt = 0, moves = 0; const tries = [];
    for (let k = 0; k < 6; k++) for (const side of SIDES) { const b = R.base(), m = side === 'left' ? 1 : -1, f = .42 + .16 * ((k * 5) % 3) / 2, l = m * (.05 + .3 * ((k * 7) % 4) / 3), z = 1.0 + .06 * (k % 3), c = Math.cos(b.yaw), s = Math.sin(b.yaw), p = [b.x + f * c - l * s, b.y + f * s + l * c, z], Q = handRotation(b.yaw - m * .3, .5, 0); if (R.ik(side, p, Q, R.cmd, 150).ep > .01) continue; const S = new Stretch(R, side, { hand: R.filled(side), others: R.rest(side), clear }), g = R.ik(side, p, Q, R.cmd, 150); if (Math.min(...S.rooms(pack(side, g.q))) < .03) continue;
      this.say(`Reaching between things, ${++moves}`); const how = await this.run(R.sweep(side, [{ p, R: Q }], { until: R.bumped(side) })); if (how === 'contact') { felt++; await this.run(R.leave(side)); } tries.push([side, R.ways.at(-1)?.ways, how]); }
    this.log.push({ moves, felt, ways: tries.map(t => t[1]).join(' ') }); return felt;
  }

  // ---------- hands: friction of the fingertips, how fast they may close, which grips hold ----------
  /** Things standing on the surface in front, found in the head camera's own depth points alone. */
  async shapes(any = false) {
    const { R, T } = this; if (!R.map?.views) { await T.run('scan_room', {}); this.check(); }
    for (let k = 0; k < 7; k++) { await T.see(); const P = await T.cloud(), b = R.base(), H = new Map(); for (let i = 0; i < P.length; i += 3) { const a = R.ahead([P[i], P[i + 1], P[i + 2]]); if (a.f > .3 && a.f < 2.6 && Math.abs(a.l) < 1.6 && P[i + 2] > .45 && P[i + 2] < 1.15) { const h = Math.round(P[i + 2] / .02); H.set(h, (H.get(h) || 0) + 1); } }
      const top = [...H].sort((a, b) => b[1] - a[1])[0]; if (top && top[1] > 250) { const z = top[0] * .02, C = new Map(), key = (i, j) => i * 4096 + j; for (let i = 0; i < P.length; i += 3) { const h = P[i + 2] - z; if (h < .022 || h > .45 || R.ahead([P[i], P[i + 1], 0]).f > 2.6) continue; const u = Math.round(P[i] / .025) + 2048, v = Math.round(P[i + 1] / .025) + 2048, c = C.get(key(u, v)) ?? { u, v, n: 0, x: 0, y: 0, z: 0 }; c.n++; c.x += P[i]; c.y += P[i + 1]; c.z = Math.max(c.z, P[i + 2]); C.set(key(u, v), c); }
        const out = [], done = new Set(); for (const [k0, c0] of C) { if (done.has(k0) || c0.n < 2) continue; const Q = [c0], all = []; done.add(k0); while (Q.length) { const c = Q.pop(); all.push(c); for (let u = -1; u < 2; u++) for (let v = -1; v < 2; v++) { const q = key(c.u + u, c.v + v), d = C.get(q); if (d && d.n > 1 && !done.has(q)) { done.add(q); Q.push(d); } } } const n = all.reduce((t, c) => t + c.n, 0), x = all.reduce((t, c) => t + c.x, 0) / n, y = all.reduce((t, c) => t + c.y, 0) / n, hi = Math.max(...all.map(c => c.z)); if (n * (x - b.x) ** 2 + n * (y - b.y) ** 2 > 40 && all.length < 60) out.push({ p: [x, y, (z + hi) / 2], n, z }); }
        if (out.some(q => Math.hypot(q.p[0] - b.x, q.p[1] - b.y) < 2) || (any && k)) return out.filter(q => Math.hypot(q.p[0] - b.x, q.p[1] - b.y) < 2).sort((a, c) => Math.hypot(a.p[0] - b.x, a.p[1] - b.y) - Math.hypot(c.p[0] - b.x, c.p[1] - b.y)); }
      await this.run(R.turn(wrap(b.yaw + Math.PI / 3.5))); }
    return [];
  }
  /** The middle of what stands close to that place on the surface, as the cameras see it, or null. */
  async near(at, z) { const P = await this.T.cloud(), m = [0, 0, 0]; let n = 0; for (let i = 0; i < P.length; i += 3) if (P[i + 2] > z + .015 && P[i + 2] < z + .3 && Math.hypot(P[i] - at[0], P[i + 1] - at[1]) < .07) { n++; for (let k = 0; k < 3; k++) m[k] += P[i + k]; } return n > 12 ? m.map(v => v / n) : null; }
  /** Weight in the hands, felt by the motor that carries the whole upper body. */
  weight() { const m = this.R.m; return m.LZ_mt_Joint.torque; }
  /** Force between the fingertips, from the torque of the outer finger motors and the finger's own shape. */
  press(side) {
    const { R } = this, d = R.me, q = {}, h = R.handPose(side); for (const n in R.J) if (n.startsWith(side + '_hand')) q[n] = R.m[n].pos; const s = R.spheres(side, q).filter(s => s.out && s.c === 'thumb').pop(), u = [h.R[0], h.R[3], h.R[6]]; // the tips close along this axis of the hand
    const T = h.p.map((v, i) => v + h.R[3 * i] * s.p[0] + h.R[3 * i + 1] * s.p[1] + h.R[3 * i + 2] * s.p[2]); let a2 = 0, at = 0; for (const f of ['thumb_1', 'thumb_2']) { const j = R.id('mjOBJ_JOINT', `${side}_hand_${f}_joint`), a = [0, 1, 2].map(i => d.xaxis[3 * j + i]), r = T.map((v, i) => v - d.xanchor[3 * j + i]), arm = a[0] * (r[1] * u[2] - r[2] * u[1]) + a[1] * (r[2] * u[0] - r[0] * u[2]) + a[2] * (r[0] * u[1] - r[1] * u[0]); a2 += arm * arm; at += arm * R.m[`${side}_hand_${f}_joint`].torque; }
    return Math.abs(at / a2);
  }
  /** Hold a thing just above where it stood and loosen the grip little by little. When its weight is suddenly gone, friction was used up: half the weight over the force between the tips. */
  async friction(side, before) {
    const { R } = this, t = R.hold[side]?.tips; if (!t || t.one === undefined) return null; const W = []; await this.run(R.wait(.5), () => W.push(this.weight())); const full = mid(W.slice(-12)) - before; if (Math.abs(full) < .35) return null; const F = [], trace = []; let slip = null, gone = 0, last = 0; const me = this;
    await this.run((function* () { for (let k = 0; k < 400; k++) { const o = .008 * TICK * k; Object.assign(R.cmd, R.tips(side, t.a - o, t.b + o, t)); yield; const f = me.press(side), w = Math.abs(me.weight() - before); F.push(f || F[F.length - 1] || 0); if (w > .9 * Math.abs(full)) last = F.length; trace.push([+F[F.length - 1].toFixed(2), +w.toFixed(2)]); gone = w < .3 * Math.abs(full) ? gone + 1 : 0; if (gone > 9) { slip = F.slice(Math.max(0, last - 6), last); return; } } })()); R.hold[side] = null; this.trace = trace.filter((_, i) => i % 5 === 0); if (!slip?.length || F.length < 25) return null; const f = mid(slip) + .1; /* a finger motor cannot tell its last tenth of a newton, so the force is taken larger and the friction smaller */ return f > .2 ? { mu: Math.abs(full) / (2 * f), newton: +Math.abs(full).toFixed(2), force: +f.toFixed(2) } : null;
  }
  async hands(rounds = 32) {
    const { R, T } = this, grips = { two: [0, 0], one: [0, 0], curl: [0, 0] }, speeds = [.07, .11, .16].map(v => ({ v, pinch: [0, 0], wrap: [0, 0] })), mu = [], lets = [.6, 1.2].map(v => ({ v, at: [] })); let set = 0; const drawn = []; R.know({ ...R.learned, hands: {} }); const bad = []; let empty = 0;
    for (let k = 0; k < rounds; k++) {
      this.check(); const L = (await this.shapes()).filter(s => bad.filter(b => Math.hypot(b[0] - s.p[0], b[1] - s.p[1]) < .05).length < 2); if (!L.length) { if (++empty > 1) break; bad.length = 0; continue; } const sp = speeds[k % speeds.length], pick = L[k % Math.min(L.length, 4)], c = T.eyes.pixel(pick.p), side = R.ahead(pick.p).l > 0 ? 'left' : 'right'; if (!c) { bad.push(pick.p); continue; }
      this.say(`Grasp ${k + 1} of ${rounds}`); R.know({ ...R.learned, hands: { ...R.learned.hands, touch: sp.v, wrap: sp.v } }); if (mu.length < 5 ? k % 4 : k % 3 === 0) BODY.odds = { two: 1, one: 1, curl: .002 }; /* practise fingertip grips too: only they tell the friction */ const T0 = R.time; R.chosen = null; const out = await T.run('pick', { hand: side, x: Math.round(c[0]), y: Math.round(c[1]), id: null }), held = !!R.hold[side], kind = R.chosen?.kind; if (kind) { grips[kind][1]++; if (held) grips[kind][0]++; const w = sp[kind === 'curl' ? 'wrap' : 'pinch'], missed = [...(T.trail ?? []).map(t => t[0])].filter(t => /fingers closed|slipped/.test(t)).length; w[0] += held; w[1] += held + missed; /* closings that missed count too, also when a later try held */ }
      const e = { at: c.map(Math.round), size: pick.n, side, kind, speed: sp.v, held, s: +(R.time - T0).toFixed(1) }; this.log.push(e); if (!held) { bad.push(pick.p); e.why = ([].concat(out).find(o => o.text)?.text ?? String(out)).slice(0, 160); continue; }
      const h = R.hold[side], q = R.handPose(side), down = Math.max(0, q.p[2] - h.below - pick.z - .03); try { // close above the surface, so that a drop does no harm
        await this.run(R.hand(side, [q.p[0], q.p[1], q.p[2] - down], h.R, { speed: .15, tol: .03 })); const f = mu.length < 7 && h.tips ? await this.friction(side, this.idle ?? 0) : null; e.trace = this.trace; this.trace = null; e.trail = T.trail; if (f) { mu.push(f.mu); e.friction = +f.mu.toFixed(2); e.weight = f.newton; e.force = f.force; }
        if (!R.hold[side]) { await this.run(R.letGo(side)); continue; } /* friction was measured: it slipped out */ const l = lets[set++ % lets.length], b = R.handPose(side).p, spot = [b[0] + h.off[0], b[1] + h.off[1]]; R.know({ ...R.learned, hands: { ...R.learned.hands, let: l.v } }); const r = await this.run(R.setDown(side, pick.z)); await T.see(); const left = (await this.near(spot, pick.z)); if (!r.clean) l.at.push(null);
        if (r.clean && left && kind === 'curl') try { // where it stands now, against where the hand held it: how far the closing fingers had drawn it along the hand
          const w = [r.stood.p[0] + h.off[0], r.stood.p[1] + h.off[1], pick.p[2]], px = T.eyes.pixel(left), o = px && await T.eyes.locate(Math.round(px[0]), Math.round(px[1])); if (o?.center && !o.long) { const d = [o.center[0] - w[0], o.center[1] - w[1]], v = -(d[0] * r.stood.R[0] + d[1] * r.stood.R[3]); l.at.push([v, d[1] * r.stood.R[0] - d[0] * r.stood.R[3]]); if (Math.hypot(...d) < .09) { drawn.push(v); e.drawn = +v.toFixed(3); } } } catch { /* not in sight */ }
        e.let = l.v; e.clean = r.clean; e.stayed = !!left; } catch (err) { this.check(); e.after = err.message.slice(0, 120); R.hold[side] = null; await this.run(R.openHand(side)); await this.run(R.leave(side)); }
      const N = []; await this.run(R.wait(.3), () => N.push(this.weight())); this.idle = mid(N);
    }
    const best = way => [...speeds].reverse().find(s => s[way][1] > 2 && s[way][0] / s[way][1] >= .75)?.v ?? speeds[0].v, /* quicker than careful only when at least three closings show that it holds */ values = { touch: best('pinch'), wrap: best('wrap'), /* the quickest that holds as well as any, for fingertips and for the whole hand */ grips: Object.fromEntries(Object.entries(grips).map(([k, [ok, n]]) => [k, +((ok + 2) / (n + 3)).toFixed(3)])) }; { const m = drawn.length ? mid(drawn) : 0, stays = l => l.at.filter(a => a && Math.hypot(a[0] - m, a[1]) < .02).length / l.at.length; values.let = ([...lets].reverse().find(l => l.at.length > 6 && stays(l) >= .85) ?? lets[0]).v; this.lets = lets.map(l => [l.v, l.at.length, +stays(l).toFixed(2)]); } /* quicker than careful only when the cameras saw that things stayed where they were set down */ if (drawn.length > 4) values.draw = +clamp(mid(drawn), 0, .08).toFixed(3); if (mu.length > 2) values.friction = +clamp([...mu].sort((a, b) => a - b)[mu.length >> 2], .4, 1.5).toFixed(2); // what nearly every slip allowed, not the luckiest one
    R.know({ ...R.learned, hands: values }); return { values, trials: this.log.length };
  }
}
