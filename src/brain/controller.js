import { best, BODY, pinch } from './grasp.js';
import { Stretch, STYLE, choose, timing, round, row, fine } from './motion/index.js';
import { line as straightLine, pack, unpack } from './motion/arms.js';
import { Limb } from './motion/limbs.js';
import { Space } from './motion/space.js';
import { choose as chooseDrive, pace as paceDrive, spin, straight } from './motion/wheels.js';
import { clamp, wrap, smooth, handRotation, rotationError, solve } from './math.js';

export const TICK = 0.02;            // reflex layer period (50 Hz)
const ARM = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist_roll', 'wrist_pitch', 'wrist_yaw'];
const FINGERS = ['thumb_0', 'thumb_1', 'thumb_2', 'index_0', 'index_1', 'middle_0', 'middle_1'];
const WHEEL_R = 0.085;
export class SkillError extends Error {}

/** Base height above the floor when standing on its wheels, and wheel spacing measured by turning on the spot. */
const GRIP = BODY.grip, BASE_Z = 0.1114, SPACING = 0.4644;
/** At most n places out of a list, first and last included. */
const thin = (P, n) => P.length <= n ? P : [...Array(n).keys()].map(i => P[Math.round(i * (P.length - 1) / (n - 1))]);

/**
 * Fast local controller. It knows its own body (robot.xml) and receives motor feedback, nothing else.
 * Coordinates: metres in the robot's own start frame (x ahead, y left, z up from the floor), tracked by counting wheel turns.
 */
export class Controller {
  constructor(mj, robotXml, motorPort) {
    this.mj = mj; this.port = motorPort; this.map = null; this.space = new Space(); this.zero = BASE_Z;
    this.model = mj.MjModel.from_xml_string(robotXml); this.me = new mj.MjData(this.model); this.ghost = new mj.MjData(this.model);
    const id = this.id = (t, n) => { const i = mj.mj_name2id(this.model, mj.mjtObj[t].value, n); if (i < 0) throw Error('missing ' + n); return i; };
    this.J = {};
    for (let a = 0; a < this.model.nu; a++) {
      const j = this.model.actuator_trnid[2 * a], name = mj.mj_id2name(this.model, mj.mjtObj.mjOBJ_JOINT.value, j);
      this.J[name] = { name, q: this.model.jnt_qposadr[j], v: this.model.jnt_dofadr[j], lo: this.model.jnt_range[2 * j], hi: this.model.jnt_range[2 * j + 1], late0: this.model.dof_damping[this.model.jnt_dofadr[j]] / Math.max(1e-6, this.model.actuator_gainprm[10 * a]) };
    }
    for (const n in this.J) this.J[n].late = this.J[n].late0;
    this.sites = { left: id('mjOBJ_SITE', 'left_grasp'), right: id('mjOBJ_SITE', 'right_grasp') };
    this.jacp = new mj.DoubleBuffer(3 * this.model.nv); this.jacr = new mj.DoubleBuffer(3 * this.model.nv);
    this.reset();
  }

  /** Overall quickness of free motion. Motion near contact is scaled less. */
  pace = 1.8; far = .78;
  get lift() { return .05 * this.pace; }
  quick(v) { return v * (v >= .15 ? this.pace : 1 + .35 * (this.pace - 1)); }
  reset() {
    if (this.skill) this.stop();
    this.skill = null; this.time = 0; this.wheel = [0, 0]; this.hold = { left: null, right: null }; this.parked = null; this.travel = 0; this.rolled = { d: 0, w: 0 }; this.odo = { d: 0, w: 0 }; this.slip = this.learned.wheels?.turn ?? 1; this.space.clear(); this.tails = []; this.sent = null; this.plans = {}; this.style = { ...STYLE };
    this.pose = { x: 0, y: 0, yaw: 0 }; this.enc = null; this.cmd = this.cmdStart();
    this.feel();
  }
  /** Posture at power-on. */
  cmdStart() { const c = {}; for (const n in this.J) c[n] = 0; return Object.assign(c, this.restArm('left'), this.restArm('right'), { LZ_mt_Joint: .1, LZ_it_Joint: .1 }); }
  restArm(s) {
    const m = s === 'left' ? 1 : -1, v = [.55, .18 * m, 0, .55, 0, 0, 0];
    return Object.fromEntries(ARM.map((a, i) => [`${s}_${a}_joint`, v[i]]));
  }

  // ---------- sensing: motor feedback only ----------
  /** Read the motors, count wheel turns, and pose the internal body model accordingly. */
  feel() {
    const m = this.m = this.port.read(), e = [-m.Left_Wheel_Joint.pos, m.Right_Wheel_Joint.pos];
    if (this.enc) {
      const roll = WHEEL_R * (this.learned.wheels?.roll ?? 1), l = (e[0] - this.enc[0]) * roll, r = (e[1] - this.enc[1]) * roll, d = (l + r) / 2, w = (r - l) / SPACING * this.slip, p = this.pose;
      p.x += d * Math.cos(p.yaw + w / 2); p.y += d * Math.sin(p.yaw + w / 2); p.yaw = wrap(p.yaw + w); this.travel += Math.abs(d) + .3 * Math.abs(w); this.rolled.d += Math.abs(d); this.rolled.w += Math.abs(w); this.odo.d += Math.abs(d); this.odo.w += Math.abs(w); this.rolled.t = (this.rolled.t || 0) + w;
    }
    this.enc = e; const q = this.me.qpos, p = this.pose;
    q[0] = p.x; q[1] = p.y; q[2] = BASE_Z; q[3] = Math.cos(p.yaw / 2); q[4] = q[5] = 0; q[6] = Math.sin(p.yaw / 2);
    for (const n in this.J) q[this.J[n].q] = m[n].pos;
    this.mj.mj_kinematics(this.model, this.me); this.mj.mj_camlight(this.model, this.me);
  }
  /** Correct the wheel-counted position after recognising the room in a picture. */
  correct(c) { this.space.shift(this.pose, c); this.pose = { x: this.pose.x + c.x, y: this.pose.y + c.y, yaw: wrap(this.pose.yaw + c.yaw) }; this.feel(); }
  /** The same for a picture taken at an earlier pose o, while the wheels kept rolling. rolled: how far they had rolled by then. */
  correctFrom(o, c, rolled) {
    this.space.shift(o, c); const p = this.pose, u = p.x - o.x, v = p.y - o.y, k = Math.cos(c.yaw), s = Math.sin(c.yaw);
    this.pose = { x: o.x + c.x + u * k - v * s, y: o.y + c.y + u * s + v * k, yaw: wrap(p.yaw + c.yaw) }; this.rolled = { d: Math.max(0, this.rolled.d - rolled.d), w: Math.max(0, this.rolled.w - rolled.w), t: (this.rolled.t || 0) - (rolled.t || 0) }; this.feel();
  }
  /** Turns counted too long or too short, as seen by the camera, teach how much the wheels slip. */
  learnSlip(c, rolled) { const t = rolled.t || 0; if (Math.abs(t) > .8 && Math.abs(t) > .7 * rolled.w && c.agree > .75) this.slip = clamp(this.slip * (1 + .4 * clamp(c.yaw / t, -.06, .06)), .92, 1.05); }
  base() { return { ...this.pose }; }
  motors() { return this.m; }
  handPose(side, d = this.me) { const i = this.sites[side]; return { p: Array.from(d.site_xpos.subarray(3 * i, 3 * i + 3)), R: Array.from(d.site_xmat.subarray(9 * i, 9 * i + 9)) }; }
  /** How far a finger motor is held back from its target, in radians. Zero when it moves freely. */
  push(side, f) { const n = `${side}_hand_${f}_joint`; return Math.abs(this.cmd[n] - this.m[n].pos); }
  /** Something is between thumb and fingers when both sides are held back by a load. */
  isHolding(side) { return this.hold[side]?.soft ? this.keeps(side) : Math.max(this.push(side, 'thumb_1'), this.push(side, 'thumb_2')) > .2 && Math.max(...['index_0', 'index_1', 'middle_0', 'middle_1'].map(f => this.push(side, f))) > .2; }
  /** True unless the grip has been missing for a while; short flicker is ignored. */
  keeps(side) { return this.hold[side]?.soft ? this.between(side, this.hold[side].one) > BODY.fabric : this.isHolding(side) || this.squeezes(side) || !!(this.hold[side]?.tips && this.pinched(side, this.hold[side].tips.one)); }
  *gripStays(side) { let lost = 0; for (let i = 0; i < 12; i++) { if (!this.keeps(side)) lost++; yield; } return lost < 9; }
  /** An open hand should carry nothing; a finger held off its target means something still lies on it. */
  touched(side) { return Math.max(...FINGERS.filter(f => f !== 'thumb_0').map(f => this.push(side, f))) > .08; }
  /** Thumb and fingers both carry load. An empty hand reaches its targets and the finger motors go quiet. */
  squeezes(side) { const t = f => Math.abs(this.m[`${side}_hand_${f}_joint`].torque); return Math.max(t('thumb_0'), t('thumb_1'), t('thumb_2')) > .2 && Math.max(t('index_0'), t('index_1'), t('middle_0'), t('middle_1')) > .2; }
  /** Load on the finger motors in Nm: thumb, index, middle. */
  load(side) { const t = f => Math.abs(this.m[`${side}_hand_${f}_joint`].torque); return [t('thumb_1') + t('thumb_2'), t('index_0') + t('index_1'), t('middle_0') + t('middle_1')]; }

  // ---------- loop ----------
  /** One 20 ms step: read motors, advance the running skill, send motor targets. */
  tick() {
    this.feel();
    if (this.skill) {
      const s = this.skill, before = { ...this.cmd };
      try { const r = s.gen.next(); if (r.done) { this.skill = null; this.wheel = [0, 0]; s.resolve(r.value); } }
      catch (e) { this.skill = null; this.wheel = [0, 0]; s.reject(e); }
      this.steady(before);
    }
    // a motion that flowed into the next one early still has its last bit to go: it is laid over the new one, so nothing stops or jumps
    const want = { ...this.cmd }; this.tails = this.tails.filter(o => { o.t += TICK; if (o.t >= o.T) return false; const d = o.left(o.t); for (const n in d) want[n] -= d[n]; return true; });
    // a motor trails a moving target by its own damping over its stiffness: aim ahead by just that
    const out = {}, was = this.sent || want; for (const n in this.J) if (!n.includes('Wheel')) { const v = (want[n] - was[n]) / TICK; out[n] = clamp(want[n] + (Math.abs(v) > 6.5 ? 0 : v * this.J[n].late), this.J[n].lo, this.J[n].hi); } this.sent = want;
    // standing still: keep the wheels where they are, so that pushing arms do not turn the base
    let W = this.wheel; if (W[0] || W[1]) this.parked = null; else if ((this.parked ??= { n: 0 }).n++ > 8) { this.parked.at ??= [-this.m.Left_Wheel_Joint.pos, this.m.Right_Wheel_Joint.pos]; W = [-this.m.Left_Wheel_Joint.pos, this.m.Right_Wheel_Joint.pos].map((v, i) => clamp(9 * (this.parked.at[i] - v), -1.5, 1.5)); }
    out.Left_Wheel_Joint = -W[0]; out.Right_Wheel_Joint = W[1]; this.port.write(out); this.time += TICK;
  }
  run(gen) {
    if (this.skill) return Promise.reject(new SkillError('Robot is busy with another motion.'));
    return new Promise((resolve, reject) => { this.skill = { gen, resolve, reject }; });
  }
  stop() { const s = this.skill; this.skill = null; this.wheel = [0, 0]; if (this.tails?.length) { Object.assign(this.cmd, this.sent); this.tails = []; } if (s) s.reject(new SkillError('Stopped by the user.')); }

  // ---------- inverse kinematics ----------
  /** Would an arm at these joint angles stand between the head cameras and a point? From the robot's own plan. */
  hides(side, q, at) {
    const { mj, model, ghost, J } = this; for (const k in J) if (!k.includes('Wheel')) ghost.qpos[J[k].q] = q[k] ?? this.cmd[k]; mj.mj_kinematics(model, ghost);
    const joint = n => { const i = 3 * this.id('mjOBJ_BODY', `${side}_${n}_link`); return Array.from(ghost.xpos.subarray(i, i + 3)); }, c = this.id('mjOBJ_CAMERA', 'head'), b = model.cam_bodyid[c], eye = [0, 1, 2].map(i => ghost.xpos[3 * b + i] + ghost.xmat[9 * b + 3 * i] * model.cam_pos[3 * c] + ghost.xmat[9 * b + 3 * i + 1] * model.cam_pos[3 * c + 1] + ghost.xmat[9 * b + 3 * i + 2] * model.cam_pos[3 * c + 2]);
    const P = ['shoulder_roll', 'elbow', 'wrist_yaw'].map(joint); for (let i = 0; i < 2; i++) for (let k = 0; k <= 8; k++) { const m = P[i].map((v, a) => v + (P[i + 1][a] - v) * k / 8), u = at.map((v, a) => v - eye[a]), l = u.reduce((a, v) => a + v * v, 0), t = Math.min(1, Math.max(0, m.reduce((a, v, j) => a + (v - eye[j]) * u[j], 0) / l)); if (Math.hypot(...m.map((v, a) => v - eye[a] - t * u[a])) < BODY.limb) return true; } return false;
  }
  /** Damped least squares over arm, lift and waist. Starts from the commanded posture; returns joint targets. */
  ik(side, p, R, seed, iters = 8, armOnly = false, turnWeight = .25, ease = 1) {
    const { mj, model, ghost, J } = this, nv = model.nv;
    const names = [...ARM.map(a => `${side}_${a}_joint`), ...(armOnly ? [] : ['LIFT', 'Yaw_Joint', 'torso_Joint'])];
    const other = side === 'left' ? 'right' : 'left', w = this.hold[other] && !this.free ? [1, .8, .7, 1, .8, .8, .8, .1, .06, .04] : [1, .8, .7, 1, .8, .8, .8, .35, .25, .12]; // a loaded other arm: use the body sparingly
    const rest = this.restArm(side), q = { ...seed };
    ghost.qpos.set(this.me.qpos);
    let ep = 1, er = 1;
    for (let it = 0; it <= iters; it++) {
      for (const n in J) if (!n.includes('Wheel')) ghost.qpos[J[n].q] = q[n];
      mj.mj_kinematics(model, ghost); mj.mj_comPos(model, ghost);
      const h = this.handPose(side, ghost), r = rotationError(R, h.R);
      const e = [p[0] - h.p[0], p[1] - h.p[1], p[2] - h.p[2], ...r.map(v => v * turnWeight)];
      ep = Math.hypot(e[0], e[1], e[2]); er = Math.hypot(...r);
      if (it === iters || (ep < 2e-4 && er < 2e-3)) break;
      mj.mj_jacSite(model, ghost, this.jacp, this.jacr, this.sites[side]);
      const jp = this.jacp.GetView(), jr = this.jacr.GetView();
      const col = names.map(n => {
        const dofs = n === 'LIFT' ? [J.LZ_mt_Joint.v, J.LZ_it_Joint.v] : [J[n].v], c = [0, 0, 0, 0, 0, 0];
        for (const v of dofs) for (let k = 0; k < 3; k++) { c[k] += jp[k * nv + v] / dofs.length; c[k + 3] += turnWeight * jr[k * nv + v] / dofs.length; }
        return c;
      });
      const A = [...Array(6)].map((_, i) => [...Array(6)].map((_, k) => col.reduce((s, c, m) => s + c[i] * c[k] * w[m], i === k ? 2e-4 : 0)));
      // posture pull, projected through the task; reaching the target comes first, so it stops pulling when the hand is still off
      const lean = it > iters / 2 && ep > .003 ? 0 : ease;
      const pull = names.map((n, m) => n === 'LIFT' ? 0 : n === 'Yaw_Joint' || n === 'torso_Joint' ? -.06 * lean * q[n] : .05 * lean * w[m] * (rest[n] - q[n]));
      const y = solve(A, e.map((v, i) => clamp(v, -.05, .05) - col.reduce((s, c, m) => s + c[i] * pull[m], 0)));
      names.forEach((n, m) => {
        const dq = clamp(pull[m] + w[m] * col[m].reduce((s, c, i) => s + c * y[i], 0), -.25, .25);
        if (n === 'LIFT') { const v = clamp((q.LZ_mt_Joint + q.LZ_it_Joint) + dq, 0, .42); q.LZ_mt_Joint = q.LZ_it_Joint = v / 2; }
        else { const j = J[n]; q[n] = clamp(q[n] + dq, n === 'Yaw_Joint' ? 0 : j.lo + .03, n === 'Yaw_Joint' ? .75 : j.hi - .03); }
      });
    }
    return { q, ep, er };
  }

  /** Lift and waist belong to both arms. When one arm uses them, the other one makes up for it, so that what it holds stays where it is. */
  steady(before) {
    const body = ['LZ_mt_Joint', 'LZ_it_Joint', 'Yaw_Joint', 'torso_Joint'], c = this.cmd; if (!body.some(n => Math.abs(c[n] - before[n]) > 1e-6)) return;
    const { mj, model, ghost: g, J } = this, b = this.base(), S = this.still ??= {};
    for (const side of ['left', 'right']) {
      const arm = ARM.map(a => `${side}_${a}_joint`); if (!this.hold[side]) { S[side] = null; continue; }
      if (arm.some(n => Math.abs(c[n] - before[n]) > 1e-7)) { S[side] = null; continue; } // this arm is on its own way
      if (!S[side] || S[side].last.some((v, i) => Math.abs(v - c[arm[i]]) > 1e-6)) { g.qpos.set(this.me.qpos); for (const n in J) if (!n.includes('Wheel')) g.qpos[J[n].q] = before[n]; mj.mj_kinematics(model, g); const h = this.handPose(side, g), a = this.ahead(h.p); S[side] = { f: a.f, l: a.l, z: h.p[2], R: h.R, yaw: b.yaw }; }
      const o = S[side], k = Math.cos(b.yaw), q = Math.sin(b.yaw), d = wrap(b.yaw - o.yaw), C = Math.cos(d), D = Math.sin(d), Q = o.R, R = [C * Q[0] - D * Q[3], C * Q[1] - D * Q[4], C * Q[2] - D * Q[5], D * Q[0] + C * Q[3], D * Q[1] + C * Q[4], D * Q[2] + C * Q[5], Q[6], Q[7], Q[8]];
      const to = [b.x + o.f * k - o.l * q, b.y + o.f * q + o.l * k, o.z];
      let r = this.ik(side, to, R, c, 6, true, .25, .02); if (r.ep > .006) { const u = this.ik(side, to, R, c, 10, true, .05, .02); /* hardly leans to the rest posture: an elbow swinging there would shake what the hand holds */ if (u.ep < r.ep) r = u; } const asIs = this.ik(side, to, R, c, 0, true).ep; if (r.ep > asIs) r = { q: c }; // at the end of its range the place counts more than the tilt
      for (const n of arm) c[n] += clamp(r.q[n] - c[n], -.05, .05); o.last = arm.map(n => c[n]);
    }
  }
  // ---------- motion skills (generators; one yield is one 20 ms tick) ----------
  *wait(s) { for (let t = 0; t < s; t += TICK) yield; }
  *joints(target, speed = .9) {
    const N = Object.keys(target).filter(n => Math.abs(target[n] - this.cmd[n]) > 1e-6), a = N.map(n => this.cmd[n]), b = N.map(n => target[n]); if (!N.length) return; const gentle = speed < .5;
    const lim = N.map(n => this.limit(n)), P = timing([...Array(21).keys()].map(i => a.map((v, k) => v + (b[k] - v) * i / 20)), N.map((n, k) => n.startsWith('LZ') ? lim[k].v : Math.min(lim[k].v, speed * Math.min(this.pace, 1.6))), lim.map(l => gentle ? l.a * .15 : l.a), { ease: gentle ? .3 : .08 });
    for (let t = TICK; t < P.T + TICK; t += TICK) { const k = P.at(t) / 20; N.forEach((n, i) => { this.cmd[n] = a[i] + (b[i] - a[i]) * k; }); yield; }
    const F = N.filter(n => n.includes('_hand_')); for (let i = 0; F.length && i < 6 && F.some(n => Math.abs(this.m[n].pos - this.cmd[n]) > .006); i++) yield; // the fingers come to rest; held back by a thing they never would
  }
  /** What a motor of this robot may do: top speed and top acceleration. `learned` holds what the robot found out about itself in training. */
  learned = {};
  /** Motion planning switched off by the person: arms go straight from stop to stop and rest at each one, wheels turn on the spot, roll, and turn again. Nothing is weighed and arms do not look for a way around things. */
  plain = false;
  /** The newest plan of each part of the body, for showing it to a person. The ways that were weighed are kept only while somebody looks. */
  plans = {}; showing = false;
  note(part, plan) { return this.plans[part] = { ...plan, n: (this.plans[part]?.n ?? 0) + 1, from: this.time, end: null }; }
  /** How often each value from training was put to use since the start. */
  uses = {};
  use(...names) { for (const n of names) { const [p, k] = n.split('.'); if (this.learned[p]?.[k] !== undefined) this.uses[n] = (this.uses[n] ?? 0) + 1; } }
  /** Take over what the robot measured about itself in training. Without it, everything works from the plan of the robot. */
  know(k = {}) {
    this.learned = { wheels: k.wheels ?? {}, arms: k.arms ?? {}, hands: k.hands ?? {} }; if (k.wheels?.turn) this.slip = k.wheels.turn; BODY.grip = this.learned.hands.friction ?? GRIP; BODY.odds = this.learned.hands.grips ?? null; this.laws = null;
    for (const n in this.J) this.J[n].late = this.learned.arms.follow?.[n.replace(/^(left|right)_/, '')] ?? this.J[n].late0; this.style = { ...this.style, clear: this.learned.arms.clear ?? STYLE.clear };
  }
  limit(n) { const f = this.learned.arms?.quick ?? 1; return n.startsWith('LZ') ? { v: .108, a: .5 } : n === 'LIFT' ? { v: .216, a: 1 } : n === 'Yaw_Joint' || n === 'torso_Joint' ? { v: this.calm() < 1 ? .4 : 1.6, a: this.calm() < 1 ? .8 : 4 } : n.includes('_hand_') ? { v: 6, a: 90 } : n.includes('wrist') ? { v: 4.5 * f, a: 22 * f } : { v: 3.4 * f, a: 14 * f }; }
  /** How strongly the elbows drift to their rest posture on the way: hardly, while cloth hangs from a hand. */
  calm() { return this.hold.left?.soft || this.hold.right?.soft ? .1 : 1; }
  /** Speed limit of a joint. The waist carries the whole upper body: it goes gently while cloth hangs from a hand. */
  fastest(n) { return n.startsWith('LZ') ? 1.2 * this.lift : (n === 'Yaw_Joint' || n === 'torso_Joint') && this.calm() < 1 ? .4 : 1.8 * Math.min(this.pace, 1.7); }
  /** Hand to p, R. until() may end it early on a sensor event. */
  *hand(side, p, R, { speed = .22, until = null, tol = .012, turn, flow = false } = {}) { return yield* this.go(side, [{ p, R, speed, tol, turn }], { until, flow }); }
  /** Several places one after the other in one flowing motion. */
  *sweep(side, stops, { until = null, flow = false } = {}) { return yield* this.go(side, stops, { until, flow }); }
  /** Balls that stand for the hand as its fingers are now, with what it holds, in the hand's own frame. */
  filled(side) {
    const q = {}; for (const f of FINGERS) { const n = `${side}_hand_${f}_joint`; q[n] = this.m[n].pos; } const S = this.spheres(side, q), out = [], h = this.hold[side];
    for (const s of S) if (!out.some(o => Math.hypot(...o.p.map((v, i) => v - s.p[i])) < .025)) out.push({ p: s.p, r: s.r + .004 }); if (h && !h.soft) out.push(...(h.bulk ??= this.bulk(h))); return out;
  }
  /** What a hand holds, as balls in the hand's frame: from the points that the cameras measured before the grasp, else a column as wide and tall as the thing was. o: the measured thing, h: hand pose at the grasp. */
  bulk(h, o = null, at = null) {
    const Q = h.R0 ?? h.R, into = (R, d) => [0, 1, 2].map(k => R[k] * d[0] + R[3 + k] * d[1] + R[6 + k] * d[2]);
    if (o?.points?.length > 20) { const half = (o.long ? o.long.length : o.width) / 2 + .015; for (const g of [.026, .036, .05, .07]) { const C = new Map(); for (const p of o.points) for (const s of [1, -1]) { const x = s * (p[0] - o.x), y = s * (p[1] - o.y); if (Math.hypot(x, y) > half) continue; const k = `${Math.round(x / g)},${Math.round(y / g)}`; C.set(k, Math.max(C.get(k) ?? -9, p[2])); } /* what is hidden is taken as the mirror image of what is seen */
      const out = []; for (const [k, z] of C) { const [i, j] = k.split(',').map(Number), r = g * .6, lo = o.bottom + r, hi = Math.max(lo, z - r), n = Math.ceil((hi - lo) / g); for (let q = 0; q <= n; q++) out.push({ p: into(at.R, [o.x + i * g - at.p[0], o.y + j * g - at.p[1], lo + (n ? (hi - lo) * q / n : 0) - at.p[2]]), r }); } if (out.length && out.length < 45) return out; } }
    const r = Math.max(.02, h.r || .03), top = Math.max(0, (h.top ?? 0) - r), low = Math.max(0, (h.below ?? 0) - r), n = Math.ceil((top + low) / r), out = []; for (let k = 0; k <= n; k++) out.push({ p: into(Q, [h.off?.[0] ?? 0, h.off?.[1] ?? 0, n ? -low + (top + low) * k / n : 0]), r }); return out;
  }
  /** Balls for the rest of the robot: the other arm where it is now, and the trunk. */
  rest(side) {
    const o = side === 'left' ? 'right' : 'left', L = (this.limbs_ ??= {})[o] ??= new Limb(this, o); L.stand(this.base(), this.zero, this.filled(o)); L.pose(pack(o, this.cmd)); const out = L.balls.map(b => ({ p: L.ball(b), r: b.r, stays: !!this.hold[o] })); // an arm that holds something keeps it in place while waist and lift move under it
    this.trunk ??= [...Array(this.model.ngeom).keys()].filter(g => /^(torso|LZ|Yaw|head)/.test(this.mj.mj_id2name(this.model, this.mj.mjtObj.mjOBJ_BODY.value, this.model.geom_bodyid[g]) || '')); const M = this.model, X = this.me.geom_xpos, E = this.me.geom_xmat;
    for (const g of this.trunk) { const t = M.geom_type[g], S = [0, 1, 2].map(i => M.geom_size[3 * g + i]), H = t === 2 ? [S[0], S[0], S[0]] : t === 3 || t === 5 ? [S[0], S[0], S[1]] : S, r = Math.min(...H), N = H.map(h => Math.ceil((h - r) / r)); for (let i = -N[0]; i <= N[0]; i++) for (let j = -N[1]; j <= N[1]; j++) for (let k = -N[2]; k <= N[2]; k++) { const u = [i, j, k].map((v, a) => N[a] ? (H[a] - r) * v / N[a] : 0); out.push({ p: [0, 1, 2].map(c => X[3 * g + c] + E[9 * g + 3 * c] * u[0] + E[9 * g + 3 * c + 1] * u[1] + E[9 * g + 3 * c + 2] * u[2]), r }); } }
    return out;
  }
  /** Plan the whole way through all stops at once: which generator fits each stretch, corners rounded, and the quickest timing the motors can follow. */
  route(side, stops) {
    const held = this.hold[side], soft = held?.soft, st = this.style, lim = pack(side, this.cmd).map((_, i) => { const l = this.limit(['LIFT', 'Yaw_Joint', 'torso_Joint'][i] || `${side}_${ARM[i - 3]}_joint`); return { v: l.v * st.speed, a: l.a * st.speed / Math.min(2, st.soft) }; }), T0 = performance.now(), S = new Stretch(this, side, { hand: this.filled(side), others: this.rest(side), clear: st.clear, level: !!held, without: stops.flatMap(c => c.near ? [c.near] : []) });
    const tipA = soft ? 1.2 : held ? 3.5 : 9, tipV = soft ? .4 : (held ? .8 : 1.3) * st.speed, L = S.limb, rows = [], caps = [], pins = [], ways = [], wide = [], tried = []; let spare = 9, a = pack(side, this.cmd), seed = this.cmd; const plain = this.plain; this.use('arms.quick', 'arms.follow');
    const hands = Q => Q.map(v => { const h = L.pose(v); return { p: h.p, R: h.R }; }), clock = Q => timing(Q.map((v, i) => i % 1 ? v : v), lim.map(l => l.v), lim.map(l => l.a), {}).T;
    const other = side === 'left' ? 'right' : 'left', human = !this.hold.left?.soft && !this.hold.right?.soft && !plain; S.still = !!this.hold[other]; let apart = 9;
    for (const [i, c] of stops.entries()) {
      let g = null; const tol = c.tol ?? .012, from = pack(side, seed), home = pack(side, { ...this.cmd, ...this.restArm(side) });
      // of the postures that put the hand there, the one reached soonest; the slow lift and the waist only help when that is quicker
      const up = this.hold.left?.soft || this.hold.right?.soft ? [] : [{ ...seed, Yaw_Joint: 0, torso_Joint: 0 }];
      if (c.q) { g = { q: { ...seed, ...c.q }, ep: 0 }; Object.assign(c, (h => ({ p: h.p, R: h.R }))(L.pose(pack(side, g.q)))); }
      else for (const [only, start] of [[true, seed], ...up.map(u => [true, u]), ...(human ? [0, .8, -.8].map(k => [true, { ...seed, ...this.restArm(side), [`${side}_shoulder_yaw_joint`]: k }]) : []), [false, seed]]) { const e = this.ik(side, c.p, c.R, start, 150, only, .25, this.calm()), z = pack(side, e.q), miss = Math.max(0, e.ep - .002), v = Math.max(...z.map((x, k) => Math.abs(x - from[k]) / lim[k].v)) + (human ? 1.4 * S.strain(z) + 20 * Math.max(0, .01 - S.apart([z])) : 0) + .03 * z.reduce((q, x, k) => q + (k > 2 ? Math.abs(x - home[k]) : k ? 25 * Math.abs(x) : 0), 0) + /* an upright body sees and reaches best */ 400 * miss + 2 * Math.max(0, e.er - .02); if (!g || v < g.v) g = { ...e, v }; } if (g.ep > tol) throw new SkillError(`Target is out of reach by ${(g.ep * 100).toFixed(0)} cm. Move the base closer or pick another point.`);
      if (human && !c.q && g.ep < .012 && (c.speed ?? .22) >= .2) { const e = S.relax(pack(side, g.q), c.p, c.R); const h = L.pose(e.v), ep = Math.hypot(...c.p.map((x, k) => x - h.p[k])); if (ep <= Math.max(.002, g.ep)) { g.q = { ...g.q, ...unpack(side, e.v) }; g.ep = ep; } }
      const b = pack(side, g.q), A = { ...L.pose(a) }, B = { ...L.pose(b) }, d = Math.hypot(...A.p.map((v, k) => v - B.p[k])), w = Math.hypot(...rotationError(B.R, A.R)), v = c.speed ?? .22, free = !soft && v >= .2 && !c.straight && (d > .12 || w > .6); let Q, top = v >= .2 && !soft ? tipV : Math.min(tipV, this.quick(v));
      if (plain) { Q = fine(S, [a, b]); ways.push('direct'); wide.push(rows.length, 0); }
      else if (free) { const o = choose(S, a, b, st, clock); Q = o.Q; ways.push(o.way); spare = Math.min(spare, o.spare); this.use('arms.clear'); if (this.showing) for (const t of o.tried) if (t.Q !== Q) tried.push({ kind: t.way, s: t.s, ok: t.ok, path: thin(hands(t.Q).map(h => h.p), 24) }); else tried.push({ kind: t.way, s: t.s, ok: true, chosen: true }); wide.push(rows.length, o.spare > .03 ? 22 : 5); } else { const l = straightLine(S, a, b); Q = fine(S, l || [a, b]); ways.push(l ? 'line' : 'direct'); wide.push(rows.length, 5); }
      if (human) apart = Math.min(apart, S.apart(Q)); const H = hands(Q), spin = (c.turn ?? (soft ? .45 : held ? 2.2 : 5)) * (soft ? this.pace : 1); for (let k = rows.length ? 1 : 0; k < Q.length; k++) { const h = H[Math.min(H.length - 1, k + 1)], e = H[Math.max(0, k - 1)], n = Math.min(H.length - 1, k + 1) - Math.max(0, k - 1); caps.push(Math.min(top / Math.max(1e-6, Math.hypot(...h.p.map((x, q) => x - e.p[q])) / n), spin / Math.max(1e-6, Math.hypot(...rotationError(h.R, e.R)) / n))); rows.push(Q[k]); }
      if (plain && i < stops.length - 1) caps[caps.length - 1] = .5; // a stop is a stop
      if (plain || c.exact || (i < stops.length - 1 && !free && tol < .012)) pins.push(rows.length - 1); a = b; seed = { ...this.cmd, ...g.q };
    }
    // corners in the open are cut generously, those close to things hardly at all
    const reach = new Array(rows.length); for (let k = 0, w = 0; k < rows.length; k++) { while (w + 2 < wide.length && wide[w + 2] <= k) w += 2; reach[k] = Math.min(wide[w + 1], w + 3 < wide.length && wide[w + 2] - k < 24 ? wide[w + 3] : 99, w && k - wide[w] < 24 ? wide[w - 1] : 99); }
    const Q = round(rows, reach, pins), H = hands(Q), P = timing(Q.map((v, i) => [...v, ...H[i].p]), [...lim.map(l => l.v), 9, 9, 9], [...lim.map(l => l.a), tipA, tipA, tipA], { caps, ease: (soft ? .3 : held ? .15 : .12) * Math.min(2, st.soft) });
    (this.ways ??= []).push({ side, ways: ways.join(), s: +P.T.toFixed(2), ms: +(performance.now() - T0).toFixed(0) }); if (this.ways.length > 200) this.ways.shift();
    const plan = this.note(side, { kind: ways, s: P.T, ms: performance.now() - T0, spare: spare < 9 ? spare : null, path: H.map(h => h.p), tried, stops: stops.length, at: t => P.at(t) / Math.max(1, Q.length - 1), plain }); return { Q, H, P, plan, apart };
  }
  /** Drive an arm along a planned way. If the base or the waist moves meanwhile for another reason, the hand keeps to the same places in space. */
  *go(side, stops, { until = null, flow = false } = {}) {
    let way = this.route(side, stops); const end_ = stops[stops.length - 1], other = side === 'left' ? 'right' : 'left'; this.apartLog?.push(`${side}:${(way.apart * 1000).toFixed(0)}${this.giving ? 'g' : ''}`);
    if (way.apart < .015 && !this.giving && !this.pair && !this.hold[other]?.soft && !this.hold[side]?.soft && !this.plain) { // no way past the other arm: that one makes room first
      this.giving = true; try { if (this.hold[other]) yield* this.aside(other); else yield* this.tuck(other); } finally { this.giving = false; } way = this.route(side, stops);
      if (way.apart < -.005 && !end_.q && (end_.tol ?? 0) < .05) throw new SkillError(`The ${other} hand is in the way of the ${side} hand there. Put down what it holds first, or stand so that the place is on the ${side} side.`); }
    const { Q, H, P, plan } = way, b0 = this.base(), body = ['LZ_mt_Joint', 'LZ_it_Joint', 'Yaw_Joint', 'torso_Joint'], end = stops[stops.length - 1]; let mine = Object.fromEntries(body.map(n => [n, this.cmd[n]])), alone = true, late = 0;
    const step = q => { let big = 0; for (const n in q) { const l = this.limit(n).v * TICK, d = q[n] - this.cmd[n]; big = Math.max(big, Math.abs(d) / l); this.cmd[n] += clamp(d, -l, l); } return big; };
    for (let t = TICK; t < P.T + TICK; t += TICK) {
      const u = P.at(t), b = this.base(); if (alone && (Math.hypot(b.x - b0.x, b.y - b0.y) > .006 || Math.abs(wrap(b.yaw - b0.yaw)) > .008 || body.some(n => Math.abs(this.cmd[n] - mine[n]) > 1e-6))) alone = false;
      plan.t = t; if (alone) { Object.assign(this.cmd, unpack(side, row(Q, u))); mine = Object.fromEntries(body.map(n => [n, this.cmd[n]])); }
      else { const i = Math.min(H.length - 2, u | 0), k = u - i; step(this.ik(side, H[i].p.map((v, c) => v + (H[i + 1].p[c] - v) * k), blend(H[i].R, H[i + 1].R, k), this.cmd, 6, false, .25, this.calm()).q); }
      yield; if (until && until()) return 'contact';
      if (flow && alone && P.T - t < .2 && P.T - t > .02) { const last = Q[Q.length - 1], names = Object.keys(unpack(side, last)), t0 = t; this.tails.push({ t: 0, T: P.T - t0, left: x => { const q = unpack(side, row(Q, P.at(t0 + x))), z = unpack(side, last); return Object.fromEntries(names.map(n => [n, z[n] - q[n]])); } }); Object.assign(this.cmd, unpack(side, last)); return 'arrived'; }
    }
    for (let i = 0; i < (alone ? 14 : 120); i++) { let big = 0; if (!alone) big = step(this.ik(side, end.p, end.R, this.cmd, 6, false, .25, this.calm()).q); if (big < .2 && this.lag(side) < (end.tol > .02 ? BODY.move : BODY.move / 2) && i > (alone ? 1 : 8)) break; yield; if (until && until()) return 'contact'; }
    return 'arrived';
  }
  /** Run several motions at the same time. */
  *together(...G) { const out = []; let left = G.length; const done = G.map(() => false); while (left) { for (let i = 0; i < G.length; i++) if (!done[i]) { const v = G[i].next(); if (v.done) { done[i] = true; out[i] = v.value; left--; } } if (left) yield; } return out; }
  fingerRange(side, f) { const j = this.J[`${side}_hand_${f}_joint`], close = Math.abs(j.hi) > Math.abs(j.lo) ? j.hi : j.lo; return { n: j.name, close, open: f === 'thumb_1' ? (close > 0 ? j.lo : j.hi) * .9 : 0 }; }
  *openHand(side) { this.hold[side] = null; const t = {}; for (const f of FINGERS) { const r = this.fingerRange(side, f); t[r.n] = f === 'thumb_0' ? 0 : r.open; } yield* this.joints(t, 2.5); }
  /** Close each finger until its motor is held back by contact, then hold with a small torque offset. */
  *closeHand(side, grip = .75) {
    this.use('hands.wrap', 'hands.grips'); const haste = clamp((this.learned.hands?.wrap ?? .07) * this.style.soft_touch / .07, .5, 2.5);
    const done = {}, chain = { thumb: ['thumb_1', 'thumb_2'], index: ['index_0', 'index_1'], middle: ['middle_0', 'middle_1'] };
    for (let t = 0; t < 2.6; t += TICK) {
      let all = true;
      for (const c in chain) {
        const near = done[chain[c][0]];
        chain[c].forEach((f, k) => {
          const r = this.fingerRange(side, f); if (done[f]) return;
          const j = this.J[r.n], cur = this.cmd[r.n];
          if ((t > .25 && this.push(side, f) > .2) || Math.abs(cur - r.close) < .02) { done[f] = 1; this.cmd[r.n] = clamp(this.m[r.n].pos + Math.sign(r.close) * grip, j.lo, j.hi); return; }
          all = false; this.cmd[r.n] = cur + Math.sign(r.close - cur) * (k ? (near ? 2.4 : .9) : 1.5) * haste * TICK;
        });
      }
      yield; if (all) break;
    }
    yield* this.wait(.35);
    const ok = this.isHolding(side); this.hold[side] = ok ? { grip } : null; return ok;
  }

  // ---------- fingertip pinch ----------
  /**
   * Finger angles that put thumb tip and fingertips at chosen spots of the hand: `a` is the thumb's place and `b` the fingers'
   * along the closing axis, `deep` how far the tips reach past the grasp centre. `one`: thumb against a single finger.
   */
  tips(side, a, b, { deep, one, lean = 0, mid = 0, thumb = 0 }) {
    const two = (x, y, L1, L2) => { const d = clamp(Math.hypot(x, y), .012, L1 + L2 - 1e-4), k = Math.acos(clamp((d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1)); return [Math.atan2(y, x) - Math.atan2(L2 * Math.sin(k), L1 + L2 * Math.cos(k)), k]; };
    const out = {}, set = (f, v) => { const r = this.fingerRange(side, f), j = this.J[r.n]; out[r.n] = clamp(Math.sign(r.close) * v, j.lo, j.hi); };
    let x = a + .063, th = 0; if (one) { const z = .028; x = Math.max(x, .017); th = Math.atan2(z, x); x = Math.hypot(x, z); }
    const k = Math.tan(lean), t = two(deep + (mid - a) * k + thumb + .035, x, .046, .041), f = two(b + .008, deep - (b - mid) * k + .056, .0458, .041); // both tips at one height although the hand leans
    set('thumb_1', t[0]); set('thumb_2', t[1]); out[`${side}_hand_thumb_0_joint`] = -th;
    set('index_0', f[0]); set('index_1', f[1]); set('middle_0', one ? 0 : f[0]); set('middle_1', one ? 0 : f[1]); return out;
  }
  /** Thumb setting whose tip really is at `a` along the closing axis: at a wide opening the last thumb joint reaches its limit and the tip would stay too far in. */
  thumbOut(side, t) {
    const at = a => { const q = this.tips(side, a, t.b, t), s = Math.sign(this.fingerRange(side, 'thumb_1').close), A = s * q[`${side}_hand_thumb_1_joint`], B = s * q[`${side}_hand_thumb_2_joint`]; return -.063 + .046 * Math.sin(A) + .041 * Math.sin(A + B); };
    let a = t.a; for (let n = 0; n < 20 && at(a) > t.a + .001; n++) a -= .002; const short = Math.max(0, at(a) - t.a), b = Math.min(t.b + short, .052); return { a, b, centre: (t.a + short + b) / 2 }; // what the thumb cannot open, the fingers do
  }
  /** Bring the tips together until thumb and finger motors both push back by `firm` radians. */
  *squeeze(side, t, firm) { this.use('hands.touch', 'hands.grips', 'hands.friction');
    const F = t.one ? ['index_0', 'index_1'] : ['index_0', 'index_1', 'middle_0', 'middle_1'], at = f => Math.max(...f.map(k => this.push(side, k)));
    let a = t.a, b = t.b, ok = false; const open = t.open || [t.a, t.b], top = (this.learned.hands?.touch ?? .07) * this.style.soft_touch; firm *= clamp(GRIP / BODY.grip, .8, 1.4); // slipperier fingertips press harder
    for (let n = 0; n < 260; n++) { const v = Math.min(1, (n + 1) / 4) * top * TICK;
      const A = at(['thumb_1', 'thumb_2']), B = at(F); if (A > firm && B > firm) { ok = true; break; }
      if (A <= firm) a += v; if (B <= firm) b -= v; if (a > b + .05) { ok = A > .3 && B > .3; break; } Object.assign(this.cmd, this.tips(side, a, b, t)); yield;
    }
    yield* this.wait(.2); ok = ok && this.pinched(side, t.one); this.hold[side] = ok ? { tips: { ...t, a, b, open } } : null; return ok;
  }
  pinched(side, one) { const p = f => this.push(side, f); return Math.max(p('thumb_1'), p('thumb_2')) > .12 && Math.max(p('index_0'), p('index_1'), one ? 0 : p('middle_0'), one ? 0 : p('middle_1')) > .12; }

  /** While driving the arms hold still, so a growing gap between where an arm motor should be and where it is means the arm pushes against something. */
  touch() {
    const gap = {}, start = {}; let n = 0; for (const j in this.cmd) if (/shoulder|elbow|wrist/.test(j)) start[j] = [this.cmd[j], this.cmd[j] - this.m[j].pos];
    return () => { let side = null; for (const j in start) { const c = this.cmd[j]; if (Math.abs(c - start[j][0]) > .002) { start[j] = [c, c - this.m[j].pos]; continue; } gap[j] = Math.abs(c - this.m[j].pos - start[j][1]); if (gap[j] > .045) side = j.startsWith('left') ? 'left' : 'right'; } n = side ? n + 1 : 0; if (n > 5) { const p = this.handPose(side).p; this.map?.mark(p[0], p[1]); this.wheel = [0, 0]; const e = new SkillError(`The ${side} arm pushes against something.`); e.touched = side; throw e; } };
  }
  *turn(target, fine = true) { if (Math.abs(wrap(target - this.base().yaw)) < .004) return; yield* this.ride(spin(this.base(), target), null, fine); }
  *line(x, y, reverse = false, fine = true) { const b = this.base(); if (Math.abs((x - b.x) * Math.cos(b.yaw) + (y - b.y) * Math.sin(b.yaw)) < .004) return; const W = straight(b, x, y, reverse ? -1 : 1), f = (x - b.x) * Math.cos(b.yaw) + (y - b.y) * Math.sin(b.yaw); if (f < 0 !== reverse) W.forEach(p => { p.d = f < 0 ? -1 : 1; p.yaw = b.yaw; }); yield* this.ride(W, null, fine); }
  /** What the wheels may do now: the robot's own limits, gentler with something in the hands. */
  drive() { const f = this.learned.wheels ?? {}, s = this.style.speed, d = this.dainty(), soft = this.hold.left?.soft || this.hold.right?.soft; return { v: (soft ? .5 : .9) * s, a: soft ? .45 : f.a ?? 1, w: d ? d.w : 2, wa: d ? 2 * d.a : 4.5, side: soft ? .25 : d ? .4 : .7 }; }
  /** Drive along a planned way: the plan gives the speed of both wheels, and what the robot measures of itself pulls it back onto the way. Returns 'lost' when the cameras found the robot elsewhere. */
  *ride(W, T = null, fine = true, watch = false) {
    const small = !this.pending_, Z = this.pending_ ?? { kind: 'straight', tried: [] }; this.pending_ = null; this.use('wheels.turn', 'wheels.roll', 'wheels.a');
    T ??= paceDrive(W, this.drive(), this.map, this.hold.left?.soft || this.hold.right?.soft ? .3 : .12); let stuck = 0, seen = this.map?.version, asked = 0, ahead = false; const feel = this.touch(), n = W.length - 1;
    const at = t => { const u = T.at(t), i = Math.min(n - 1, u | 0), k = u - i, a = W[i], b = W[i + 1]; return { x: a.x + (b.x - a.x) * k, y: a.y + (b.y - a.y) * k, yaw: a.yaw + wrap(b.yaw - a.yaw) * k, d: b.d }; };
    const plan = (small && T.T < 1 ? (_, p) => p /* a last touch, not a plan of its own */ : this.note.bind(this))('wheels', { kind: [Z.kind], s: T.T, ms: Z.ms ?? 0, path: W.map(p => [p.x, p.y, 0]), way: W.map(p => p.d), tried: Z.tried.map(t => ({ kind: t.kind, s: t.s, stops: t.stops, ok: t.ok, chosen: t.way === W, path: this.showing && t.way !== W ? thin(t.way.map(p => [p.x, p.y, 0]), 60) : null })), at: t => T.at(t) / Math.max(1, n), plain: this.plain });
    let p = at(0); for (let t = TICK; ; t += TICK) { plan.t = t;
      const q = at(Math.min(T.T, t)), over = t > T.T, v = (q.d || p.d) * Math.hypot(q.x - p.x, q.y - p.y) / TICK, w = wrap(q.yaw - p.yaw) / TICK; p = q; const b = this.base(), c = Math.cos(b.yaw), s = Math.sin(b.yaw), ex = (q.x - b.x) * c + (q.y - b.y) * s, ey = -(q.x - b.x) * s + (q.y - b.y) * c, e = wrap(q.yaw - b.yaw); this.heading_ = { way: q.d, spun: Math.sign(w) };
      // newly seen things on the way ahead, or found to be elsewhere: slow down softly and plan again from here
      if (watch && this.map.version !== seen && t - asked > .25) { seen = this.map.version; asked = t; const u = T.at(Math.min(T.T, t)) | 0; for (let i = u + 8; i < Math.min(n, u + 90); i += 6) { const o = W[i]; if (!this.map.turnable(o.x, o.y) && !this.map.fits(o)) { ahead = true; break; } } }
      if (ahead || Math.hypot(ex, ey) > .09 || Math.abs(e) > .2) { (this.diary ??= []).push(`${this.time.toFixed(1)} ${ahead ? 'something ahead' : 'off by ' + ex.toFixed(3) + ' ' + ey.toFixed(3) + ' ' + e.toFixed(2)}`); const a = this.wheel, k = Math.max(4, Math.ceil(Math.max(...a.map(Math.abs)) * WHEEL_R / this.drive().a / TICK)); for (let i = k - 1; i >= 0; i--) { this.wheel = a.map(x => x * i / k); yield; } return 'lost'; }
      if (over && ((!fine && t > T.T + .02) || (Math.abs(ex) < .003 && Math.abs(e) < .004) || t > T.T + .7)) break;
      this.setBase(v * Math.cos(e) + clamp(4 * ex, -.15, .15), w + clamp(4 * e, -.6, .6) + clamp(14 * v * ey, -.5, .5)); yield; feel();
      const m = this.m, want = Math.abs(this.wheel[0]) + Math.abs(this.wheel[1]), got = Math.abs(m.Left_Wheel_Joint.vel) + Math.abs(m.Right_Wheel_Joint.vel); stuck = want > .5 && got < want * .3 ? stuck + 1 : 0; if (stuck > 20) throw new SkillError('The wheels are blocked by something. Look around.');
    }
    this.wheel = [0, 0]; if (fine) yield;
  }
  /** Something held must not be swung about: gentler turns. */
  dainty() { if (this.hold.left?.soft || this.hold.right?.soft) return { w: .5, a: .5 }; /* hanging cloth swings out and pulls itself from the fingertips */ return this.hold.left || this.hold.right ? this.trip : null; }
  trip = { w: 1, a: .8 };
  setBase(v, w) { this.wheel = [(v - w * SPACING / 2) / WHEEL_R, (v + w * SPACING / 2) / WHEEL_R]; }

  /** Drive with the camera-built map: back out, travel through turnable space, then approach straight ahead. */
  *driveTo(x, y, yaw, enough = null) {
    if (!this.map) throw new SkillError('No map yet. Call scan_room first.');
    for (let round = 0; ; round++) {
      this.map.load = !!(this.hold.left || this.hold.right); let plan = this.map.plan(this.base(), { x, y, yaw }); if (!plan.ok && this.map.load) { this.map.load = false; plan = this.map.plan(this.base(), { x, y, yaw }); } if (!plan.ok) throw new SkillError(plan.problem);
      (this.diary ??= []).push(`${this.time.toFixed(1)} plan ${round}${this.map.load ? ' loaded' : ''}: ${plan.steps.map(s => s.turn !== undefined ? 'turn ' + wrap(s.turn).toFixed(1) : s.path ? `${s.reverse ? 'back' : 'go'} ${s.path.map(p => p.x.toFixed(1) + ',' + p.y.toFixed(1)).join(' ')}` : `${s.reverse ? 'back' : 'go'} ${s.x.toFixed(2)},${s.y.toFixed(2)}`).join(' > ')}`);
      if (plan.steps.length) yield* this.carry();
      let way = 1, spun = 0; this.heading_ = null;
      try {
        const t0 = performance.now(), go = chooseDrive(this.map, this.base(), { x, y, yaw }, plan.steps, this.drive(), this.plain); this.pending_ = { ...go, ms: performance.now() - t0 }; (this.drives ??= []).push({ kind: go.kind, s: +go.T.T.toFixed(2) }); if (this.drives.length > 100) this.drives.shift();
        const end = go.way.length > 1 ? yield* this.ride(go.way, go.T, true, true) : null;
        { const b = this.base(); if (Math.hypot(b.x - x, b.y - y) > .03) this.diary.push(`${this.time.toFixed(1)} ended ${(b.x - x).toFixed(3)} ${(b.y - y).toFixed(3)} away`); const off = Math.hypot(b.x - x, b.y - y); if (off > .06 && off < .15 && enough && this.map.fits({ x: b.x, y: b.y, yaw }) && this.from({ x: b.x, y: b.y, yaw }, enough)) { this.diary.push(`${this.time.toFixed(1)} good enough here`); yield* this.turn(yaw); return; } // the arm can do it from here just as well
          if (round < 3 && (end === 'lost' || Math.hypot(b.x - x, b.y - y) > .06)) continue; } // corrected by the cameras on the way
        yield* this.turn(yaw); return;
      } catch (e) { ({ way, spun } = this.heading_ ?? { way, spun }); this.diary.push(`${this.time.toFixed(1)} ${e.message}`); // bumped into something: move off a little and plan again from there
        if (!(e instanceof SkillError) || round > 1 || !/blocked|pushes/.test(e.message)) throw e;
        const b = this.base(); if (way > 0 && Math.hypot(b.x - x, b.y - y) < .16 && Math.abs(wrap(b.yaw - yaw)) < .22) { this.wheel = [0, 0]; for (let t = 0; t < .3; t += TICK) { this.setBase(-.06, 0); yield; } this.wheel = [0, 0]; yield* this.wait(.2); return; } // touching the furniture a little early: near enough
        this.wheel = [0, 0]; yield* this.wait(.3); if (!way) { for (let t = 0; t < .7; t += TICK) { this.setBase(0, -spun * .5 * Math.min(1, 4 * t)); yield; } this.wheel = [0, 0]; yield* this.wait(.1); } // free the corner first
        for (let t = 0; t < 1.1; t += TICK) { this.setBase(-(way || 1) * .16 * Math.min(1, 4 * t), 0); yield; } this.wheel = [0, 0]; yield* this.wait(.2);
      }
    }
  }
  *driveReady(x, y, yaw, enough = null) { const up = !this.hold.left && !this.hold.right ? this.joints({ LZ_mt_Joint: .17, LZ_it_Joint: .17 }) : this.wait(0); yield* this.together(this.driveTo(x, y, yaw, enough), up); }
  /** A hand that holds something makes room for the other one: out to its own side, upright, near the body. */
  *aside(side) {
    const h = this.hold[side], b = this.base(), m = side === 'right' ? -1 : 1, q = this.handPose(side), a = this.ahead(q.p), turn = wrap(b.yaw - h.yaw), c = Math.cos(turn), s = Math.sin(turn), Q = h.R, R = [c * Q[0] - s * Q[3], c * Q[1] - s * Q[4], c * Q[2] - s * Q[5], s * Q[0] + c * Q[3], s * Q[1] + c * Q[4], s * Q[2] + c * Q[5], Q[6], Q[7], Q[8]];
    for (const l of [.4, .34, .28]) for (const f of [Math.min(a.f, .42), .34]) { if (m * a.l > l - .03) continue; const p = [b.x + f * Math.cos(b.yaw) - m * l * Math.sin(b.yaw), b.y + f * Math.sin(b.yaw) + m * l * Math.cos(b.yaw), q.p[2]], T = this.easy(side, R, [p]); if (this.ik(side, p, T, this.cmd, 150).ep > .01) continue; h.R = T; h.yaw = b.yaw; yield* this.hand(side, p, T, { speed: .25, tol: .03 }); return; }
  }
  /** Bring held objects close to the chest, still upright, so they do not sweep into things while turning. */
  *carry(only = null) {
    if (this.pair && this.hold.left && this.hold.right) { yield* this.pair(); return; } // one cloth in both hands: they go together
    // an empty arm still stretched out would scrape along walls: bring it in first
    if (!only) for (const side of ['left', 'right']) if (!this.hold[side]) { const a = this.ahead(this.handPose(side).p); if (a.f > .24 || Math.abs(a.l) > .32) yield* this.leave(side); }
    for (const side of ['left', 'right']) {
      const h = this.hold[side]; if (!h || (only && side !== only)) continue; const b = this.base(), m = side === 'right' ? -1 : 1, z = Math.max(1.12, h.soft ? this.handPose(side).p[2] : Math.min(1.24, this.handPose(side).p[2])), a = this.ahead(this.handPose(side).p); if (a.f < .37) continue;
      const turn = wrap(b.yaw - h.yaw), c = Math.cos(turn), s = Math.sin(turn), Q = h.R, R = [c * Q[0] - s * Q[3], c * Q[1] - s * Q[4], c * Q[2] - s * Q[5], s * Q[0] + c * Q[3], s * Q[1] + c * Q[4], s * Q[2] + c * Q[5], Q[6], Q[7], Q[8]];
      let went = false; for (const f of [.32, .36, .40]) { const l = m * .2, p0 = [b.x + f * Math.cos(b.yaw) - l * Math.sin(b.yaw), b.y + f * Math.sin(b.yaw) + l * Math.cos(b.yaw), z], p = p0, Q = this.easy(side, R, [p]); if (this.ik(side, p, Q, this.cmd, 150).ep > .03) continue; h.R = Q; h.yaw = b.yaw; yield* this.hand(side, p, Q, { speed: .25, tol: .03 }); went = true; break; }
      if (!went) throw new SkillError(`The ${side} hand cannot be brought in for driving. Move it closer to the body first.`);
      if (!(yield* this.gripStays(side))) { this.hold[side] = null; throw new SkillError('The object slipped while bringing it in. Look again.'); }
    }
  }
  /** How strained an arm is at these joint targets; 0 is a relaxed human-like arm. */
  strain(side, q) { return new Stretch(this, side, { field: null }).strain(pack(side, q)); }
  /** Turn a held thing about the vertical until the arm can reach all these points comfortably. Returns the hand rotation. */
  easy(side, R, points) {
    let best = null;
    for (const a of [0, .35, -.35, .7, -.7, 1.05, -1.05, 1.4, -1.4]) { const c = Math.cos(a), s = Math.sin(a), Q = [0, 1, 2].map(i => c * R[i] - s * R[3 + i]).concat([0, 1, 2].map(i => s * R[i] + c * R[3 + i]), R.slice(6)); let v = .06 * Math.abs(a); for (const p of points) { const e = this.ik(side, p, Q, this.cmd, 150); v += 20 * Math.max(0, e.ep - .002) + e.er + .3 * this.strain(side, e.q); } if (!best || v < best.v) best = { v, Q }; if (v < .05) break; }
    return best.Q;
  }
  /** Go home without sweeping over the worktop: first straight back at this height, then down. */
  *leave(side, first = []) {
    const b = this.base(), h = first.length ? first[first.length - 1] : this.handPose(side), l = (side === 'right' ? -1 : 1) * .24, me = this, stops = [...first];
    for (const f of [.26, .32, .38]) { const p = [b.x + f * Math.cos(b.yaw) - l * Math.sin(b.yaw), b.y + f * Math.sin(b.yaw) + l * Math.cos(b.yaw), Math.max(h.p[2], 1.05)]; if (this.ik(side, p, h.R, this.cmd, 150).ep < .04) { stops.push({ p, R: h.R, speed: .3, tol: .05 }); break; } }
    if (stops.length) yield* this.together(this.sweep(side, stops, { overlap: .3 }), (function* () { if (first.length) yield* me.wait(.6); yield* me.openHand(side); })());
    yield* this.tuck(side);
  }
  *tuck(side) { const free = !this.hold[side === 'left' ? 'right' : 'left'] && !this.hold[side]; const q = { ...this.restArm(side), ...(free ? { Yaw_Joint: 0, torso_Joint: 0 } : {}) }; if (this.plain || this.hold.left?.soft || this.hold.right?.soft) yield* this.joints(q, 1.1); else yield* this.go(side, [{ q, tol: .05, speed: .3 }]); }

  /** Distance and side offset of a point as seen from the base. */
  ahead(p) { const b = this.base(), dx = p[0] - b.x, dy = p[1] - b.y; return { f: dx * Math.cos(b.yaw) + dy * Math.sin(b.yaw), l: -dx * Math.sin(b.yaw) + dy * Math.cos(b.yaw) }; }
  /** o: what the head camera measured: middle {x,y}, bottom and top height, width, points of its surface and of what stands around it. */
  /** Can this hand take that thing without driving? */
  canPick(side, o) { return !!this.gripFor(side, o); }
  /** Answer a question as if the robot stood at b. */
  from(b, ask) {
    const was = this.pose, q = this.me.qpos, put = p => { this.pose = p; q[0] = p.x; q[1] = p.y; q[3] = Math.cos(p.yaw / 2); q[6] = Math.sin(p.yaw / 2); this.mj.mj_kinematics(this.model, this.me); }; put({ x: b.x, y: b.y, yaw: b.yaw }); try { return ask(); } finally { put(was); }
  }
  /** Can this hand set down what it holds there without driving? */
  canPlace(side, p) { if (!this.hold[side]) return false; const s = this.setting(side, p), err = BODY.move + BODY.see; return [s.over, s.at].every(q => { const e = this.ik(side, q, s.R, this.cmd, 150); return e.ep < err && e.er < .25; }); }
  /** Would the forearm or wrist touch any of these measured points in this posture? */
  armHits(side, q, around, gap) {
    if (!around?.length) return false; const { mj, model, ghost, J } = this, B = (this.armGeoms ??= {})[side] ??= [...Array(model.ngeom).keys()].filter(g => new RegExp(`^${side}_(elbow|wrist_roll|wrist_pitch)`).test(mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY.value, model.geom_bodyid[g]) || ''));
    for (const k in J) if (!k.includes('Wheel')) ghost.qpos[J[k].q] = q[k] ?? this.cmd[k]; mj.mj_kinematics(model, ghost); const c = ghost.geom_xpos, M = ghost.geom_xmat, S = model.geom_size; let n = 0;
    for (const g of B) { const box = model.geom_type[g] === 6, ball = model.geom_type[g] === 2, a = S[3 * g], b = S[3 * g + 1], h = S[3 * g + 2], reach = (box ? Math.hypot(a, b, h) : a + (ball ? 0 : b)) + gap, C = [c[3 * g], c[3 * g + 1], c[3 * g + 2]], T = [0, 1, 2].map(k => [M[9 * g + k], M[9 * g + 3 + k], M[9 * g + 6 + k]]);
      for (const p of around) { const x = p[0] - C[0], y = p[1] - C[1], z = p[2] - C[2]; if (x * x + y * y + z * z > reach * reach) continue; const l = T.map(t => t[0] * x + t[1] * y + t[2] * z), out = box ? Math.hypot(Math.max(0, Math.abs(l[0]) - a), Math.max(0, Math.abs(l[1]) - b), Math.max(0, Math.abs(l[2]) - h)) : Math.hypot(l[0], l[1], Math.max(0, Math.abs(l[2]) - (ball ? 0 : b))) - a; if (out < gap && ++n > 2) return true; } }
    return false;
  }
  /** How far the measured hand is from where the motors were told to bring it: grows when something blocks the arm. */
  /** Smallest gap between the left and the right arm (hands included) for given joint positions, from the robot's own plan. */
  armsApart(q) {
    const M = this.model, g = this.ghost, B = { left: [], right: [] }; g.qpos.set(this.me.qpos); for (const n in this.J) if (!n.includes('Wheel')) g.qpos[this.J[n].q] = q[n] ?? this.cmd[n]; this.mj.mj_kinematics(M, g);
    this.limbs ??= [...Array(M.ngeom).keys()].map(k => [k, /^(left|right)_(shoulder|elbow|wrist_roll|wrist_pitch)/.exec(this.mj.mj_id2name(M, this.mj.mjtObj.mjOBJ_BODY.value, M.geom_bodyid[k]) || '')?.[1]]).filter(e => e[1]);
    for (const [k, side] of this.limbs) { const t = M.geom_type[k], S = [0, 1, 2].map(i => M.geom_size[3 * k + i]), H = t === 2 ? [S[0], S[0], S[0]] : t === 3 || t === 5 ? [S[0], S[0], S[1] + (t === 3 ? S[0] : 0)] : S, a = H.indexOf(Math.max(...H)), r = Math.max(...H.filter((_, i) => i !== a)), n = Math.max(1, Math.ceil((H[a] - r) / (r / 2))); for (let i = -n; i <= n; i++) B[side].push([...[0, 1, 2].map(c => g.geom_xpos[3 * k + c] + g.geom_xmat[9 * k + 3 * c + a] * Math.max(0, H[a] - r) * i / n), r]); }
    for (const side of ['left', 'right']) { const h = this.handPose(side, g), f = Object.fromEntries(Object.keys(this.m).filter(n => n.startsWith(`${side}_hand_`)).map(n => [n, this.m[n].pos])); for (const e of this.spheres(side, f)) B[side].push([...[0, 1, 2].map(i => h.p[i] + h.R[3 * i] * e.p[0] + h.R[3 * i + 1] * e.p[1] + h.R[3 * i + 2] * e.p[2]), e.r]); }
    let gap = 9; for (const a of B.left) for (const b of B.right) gap = Math.min(gap, Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) - a[3] - b[3]); return gap;
  }
  lag(side) { const g = this.ghost; g.qpos.set(this.me.qpos); for (const k in this.J) if (!k.includes('Wheel')) g.qpos[this.J[k].q] = (this.sent || this.cmd)[k]; this.mj.mj_kinematics(this.model, g); const c = this.handPose(side, g).p, h = this.handPose(side).p; return Math.hypot(c[0] - h[0], c[1] - h[1], c[2] - h[2]); }
  /** Ends a motion when the arm motors feel that something is in the way. */
  bumped(side) { let n = 0; return () => { const l = this.lag(side); this.most = Math.max(this.most || 0, l); return (n = l > BODY.lag ? n + 1 : 0) > 5; }; }
  /** Finger angles on the way from open to closed around a thing. */
  closing(side, k) { const t = {}; for (const f of FINGERS) { const g = this.fingerRange(side, f); t[g.n] = f === 'thumb_0' ? 0 : g.open + (g.close - g.open) * k; } return t; }

  /** Finish a motion that ended early: compare the measured hand with the goal and drive the joints the rest of the way. */
  *arrive(side, p, R, tol = .004) {
    for (let n = 0; n < 3; n++) {
      const h = this.handPose(side); if (Math.hypot(...p.map((v, i) => v - h.p[i])) < tol && Math.hypot(...rotationError(R, h.R)) < .04) return;
      const g = this.ik(side, p, R, this.cmd, 150); if (g.ep > .01) return; const t = {}; for (const k in g.q) if (!k.includes('Wheel') && !k.includes('_hand_') && Math.abs(g.q[k] - this.cmd[k]) > 1e-4) t[k] = g.q[k]; yield* this.joints(t, .6); yield* this.wait(.1);
    }
  }

  /** Bring the tucked hand up above the worktop edge before it goes forward. */
  *clear(side, z = 1.12, lift = { LZ_mt_Joint: .17, LZ_it_Joint: .17 }) {
    yield* this.joints(lift); const b = this.base(), l = (side === 'right' ? -1 : 1) * .24, R = handRotation(b.yaw, .2);
    for (const f of [.30, .26, .34]) { const q = [b.x + f * Math.cos(b.yaw) - l * Math.sin(b.yaw), b.y + f * Math.sin(b.yaw) + l * Math.cos(b.yaw), z]; if (this.ik(side, q, R, this.cmd, 150).ep < .03) { yield* this.hand(side, q, R, { speed: .3, tol: .04 }); return; } }
  }
  feelPush = { speed: .04, rise: .004 };
  /** Push a button or switch with the straight index finger until the arm motors feel it push back. p: the spot; dir: way to push. */
  *press(side, p, dir, { travel = .025 } = {}) {
    if (this.hold[side]) throw new SkillError(`The ${side} hand holds something. Use the other hand.`);
    yield* this.clear(side); const n = Math.hypot(...dir), d = dir.map(v => v / n), m = side === 'right' ? -1 : 1, yaw0 = this.base().yaw, flat = Math.hypot(d[0], d[1]), down = Math.asin(clamp(-d[2], -1, 1)); let best = null;
    const t = {}; for (const f of FINGERS) { const r = this.fingerRange(side, f); t[r.n] = f === 'thumb_0' ? 0 : f.startsWith('index') ? 0 : r.close * .9; } yield* this.joints(t, 2.5);
    for (const pitch of down > 1 ? [down, 1.2, .85] : [down]) for (const roll of [0, .5, -.5, 1, -1, 1.57]) for (const w of flat > .2 ? [Math.atan2(d[1], d[0])] : [yaw0, yaw0 + .8, yaw0 - .8]) {
      const R = handRotation(w, pitch, m * roll), v = [.088, m * .056, .028], at = k => p.map((c, i) => c + d[i] * k - (R[3 * i] * v[0] + R[3 * i + 1] * v[1] + R[3 * i + 2] * v[2])), a = this.ik(side, at(-.05), R, this.cmd, 150), b = this.ik(side, at(0), R, this.cmd, 150), e = 20 * (a.ep + b.ep) + a.er + b.er + .05 * Math.abs(roll) + .2 * (down - pitch);
      if (!best || e < best.e) best = { e, R, at, bad: a.ep > .01 || b.ep > .01 || b.er > .3 }; if (e < .06) break;
    }
    if (best.bad) throw new SkillError('The finger cannot reach that spot from here. Move the base or use the other hand.');
    const { R, at } = best, lag = () => { const g = this.ghost; g.qpos.set(this.me.qpos); for (const k in this.J) if (!k.includes('Wheel')) g.qpos[this.J[k].q] = this.cmd[k]; this.mj.mj_kinematics(this.model, g); const c = this.handPose(side, g).p, h = this.handPose(side).p; return d.reduce((q, v, i) => q + v * (c[i] - h[i]), 0); };
    yield* this.hand(side, at(-.05), R); yield* this.hand(side, at(-.03), R, { speed: .08 }); yield* this.wait(.4);
    // steady push: the lag of the arm motors while moving freely is the baseline, contact shows as extra lag
    let felt = false, over = 0, calm = 0, seen = 0;
    for (let k = -.03; k < travel; k += this.feelPush.speed * TICK) { const g = this.ik(side, at(k), R, this.cmd, 6); Object.assign(this.cmd, g.q); yield; const l = lag(); if (k > -.022 && k < -.011) { calm += l; seen++; } else if (k >= -.011) { over = l - calm / seen > this.feelPush.rise ? over + 1 : 0; if (over > 4) { felt = true; break; } } }
    yield* this.wait(.25); yield* this.hand(side, at(-.05), R, { speed: .15, tol: .03 }); yield* this.openHand(side); yield* this.leave(side);
    if (!felt) throw new SkillError('The finger moved all the way in and the arm motors felt nothing there. Look and locate the button again.');
    return { felt_contact: true };
  }
  /** Tip a held cup, jug or carton sideways so its lip comes over point p, wait, and turn it upright again. */
  *pour(side, p, { seconds = 1.5, angle = 1.9 } = {}) {
    const h = this.hold[side]; if (!h) throw new SkillError(`The ${side} hand holds nothing.`);
    const b = this.base(), turn = wrap(b.yaw - h.yaw), m = side === 'right' ? -1 : 1, cy = Math.cos(b.yaw), sy = Math.sin(b.yaw), ct = Math.cos(turn), st = Math.sin(turn), rotZ = R => [0, 1, 2].map(i => ct * R[i] - st * R[3 + i]).concat([0, 1, 2].map(i => st * R[i] + ct * R[3 + i]), R.slice(6)), R0 = rotZ(h.R);
    const a0 = about(R0, h.R0), c0 = [Math.cos(a0) * h.off[0] - Math.sin(a0) * h.off[1], Math.sin(a0) * h.off[0] + Math.cos(a0) * h.off[1], 0];
    /** Rotation about the robot's forward axis by a toward the body's middle, and the hand place that keeps the lip over p. */
    const pose = a => { const t = m * a, c = Math.cos(t), s = Math.sin(t), k = [cy, sy, 0], rot = v => { const d = k[0] * v[0] + k[1] * v[1], x = [k[1] * v[2], -k[0] * v[2], k[0] * v[1] - k[1] * v[0]]; return v.map((q, i) => q * c + x[i] * s + k[i] * d * (1 - c)); }, cols = [0, 1, 2].map(j => rot([R0[j], R0[3 + j], R0[6 + j]])), side_ = -m, lip = rot([c0[0] - side_ * -sy * -h.r, c0[1] - side_ * cy * -h.r, h.top]); return { R: [0, 1, 2].flatMap(i => cols.map(q => q[i])), p: [p[0] - lip[0], p[1] - lip[1], p[2] + Math.max(.05, (h.top + h.below) * Math.cos(a) + .04) - lip[2]] }; }; // while upright the bottom stays above the point, so it clears the cup below
    const all = [0, angle / 2, angle].map(pose); for (const q of all) { const e = this.ik(side, q.p, q.R, this.cmd, 150); if (e.ep > .03 || e.er > .5) throw new SkillError('The arm cannot tip it over that point from here. Move so the point is in front of the body.'); }
    yield* this.hand(side, [all[0].p[0], all[0].p[1], all[0].p[2] + .04], all[0].R, { tol: .03 });
    for (let k = 1; k <= 4; k++) { const q = pose(angle * k / 4); yield* this.hand(side, q.p, q.R, { speed: .15, tol: .03 }); } yield* this.wait(seconds);
    for (let k = 3; k >= 0; k--) { const q = pose(angle * k / 4); yield* this.hand(side, q.p, q.R, { speed: .15, tol: .03 }); }
    if (!(yield* this.gripStays(side))) { this.hold[side] = null; throw new SkillError('The object slipped while pouring.'); } return { poured: true };
  }

  /** The grip for a measured thing from here; kept until the thing is measured anew, the robot moves, or a grip fails. */
  gripFor(side, o) {
    const same = this.missed && Math.hypot(this.missed.x - o.x, this.missed.y - o.y) < o.width; if (!same) this.missed = { x: o.x, y: o.y, list: [] };
    const b = this.base(), key = [side, o.x, o.y, o.bottom, o.top, o.points?.length, b.x.toFixed(3), b.y.toFixed(3), b.yaw.toFixed(3), this.missed.list.length].join(); if (this.plan?.key === key) return this.plan.grip;
    const cmd = this.cmd, T0 = Date.now(); this.cmd = { ...cmd, ...this.restArm(side), LZ_mt_Joint: .17, LZ_it_Joint: .17 }; try { this.plan = { key, grip: best(this, side, o, { failed: this.missed.list }) }; } finally { this.cmd = cmd; }
    this.planned = Date.now() - T0; return this.plan.grip;
  }
  /** Pick anything by the grip with the best estimated chance. After a miss, similar grips count as less likely. */
  *pick(side, o) {
    if (this.hold[side]) throw new SkillError(`The ${side} hand already holds something. Place it first.`);
    const g = this.chosen = this.gripFor(side, o); if (!g) throw new SkillError('No grip on that is within reach of this hand from here. Move closer or use the other hand.');
    if (this.hold[side === 'left' ? 'right' : 'left']) yield* this.carry(); // what the other hand holds goes to the chest, out of this arm's way
    const { t, R, at, up } = g, me = this, yaw0 = this.base().yaw, stop = { until: this.bumped(side) }, miss = why => { me.hold[side] = null; me.missed.list.push(g); throw new SkillError(why); };
    yield* this.clear(side, g.high[2]); yield* this.together((function* () { yield* me.openHand(side); yield* me.joints(g.open, 2.5); })(), this.sweep(side, [{ p: g.high, R, tol: .02 }, { p: up, R }], { overlap: .2, ...stop })); if (this.lag(side) > BODY.lag) { yield* this.leave(side, [{ p: g.high, R, speed: .1, tol: .03 }]); miss('The arm touched something on the way and went back. Look again and retry.'); } yield* this.arrive(side, up, R);
    yield* this.sweep(side, [{ p: at.map((v, i) => v + .3 * (up[i] - v)), R, speed: .2 }, { p: at, R, speed: .1 }], { overlap: .3, ...stop }); if (this.lag(side) > BODY.lag) { yield* this.leave(side, [{ p: up, R, speed: .1, tol: .03 }, { p: g.high, R, speed: .1, tol: .03 }]); miss('The hand touched something on the way down and went back. Look again and retry.'); } yield* this.arrive(side, at, R);
    if (!(t ? yield* this.squeeze(side, t, this.firm) : yield* this.closeHand(side))) { yield* this.joints(g.open, 2.5); yield* this.hand(side, up, R); yield* this.leave(side, [{ p: g.high, R, speed: .2, tol: .03 }]); miss('The fingers closed but the finger motors feel no object. Look again and retry.'); }
    const h = this.handPose(side), shut = {}, v = up.map((q, i) => q - at[i]); for (const f of FINGERS) { const n = `${side}_hand_${f}_joint`; shut[n] = this.m[n].pos; }
    this.space.forget([o.x, o.y, (o.top + o.bottom) / 2], Math.hypot(o.width / 2, (o.top - o.bottom) / 2) + .03);
    Object.assign(this.hold[side], { bulk: this.bulk({ R0: R }, o, h), R, R0: R, yaw: yaw0, open: g.open, shut, off: [o.x - h.p[0], o.y - h.p[1]], back: [0, 1, 2].map(k => R[k] * v[0] + R[3 + k] * v[1] + R[6 + k] * v[2]), r: o.width / 2, top: o.top - h.p[2], below: Math.max(h.p[2] - o.bottom, -Math.min(...this.spheres(side, shut).map(q => R[6] * q.p[0] + R[7] * q.p[1] + R[8] * q.p[2] - q.r))) });
    if (!t && this.learned.hands.draw) { const H = this.hold[side], d = [0, 3, 6].map(i => -R[i] * this.learned.hands.draw); H.off = [H.off[0] + d[0], H.off[1] + d[1]]; H.bulk = H.bulk.map(b => ({ ...b, p: b.p.map((v, k) => v + R[k] * d[0] + R[3 + k] * d[1]) })); } // closing fingers draw a thing along the hand, as far as it was learned in training; it stands on something, so only sideways
    const foot = Math.min(...this.spheres(side, g.open).map(q => R[6] * q.p[0] + R[7] * q.p[1] + R[8] * q.p[2] - q.r)), crest = Math.max(o.top, g.high[2] + foot); let rise = Math.max(g.high[2], h.p[2] + crest - o.bottom) + BODY.see; while (rise > h.p[2] + .02 && this.ik(side, [h.p[0], h.p[1], rise], R, this.cmd, 150).ep > .02) rise -= .01; // until its foot is above everything near it, or as high as the arm goes
    yield* this.hand(side, [h.p[0], h.p[1], rise], R, { speed: .16, tol: .03 });
    if (!(yield* this.gripStays(side))) miss('The object slipped while lifting. Look again and retry.');
    return { finger_motors_loaded: true };
  }
  /** Where this hand would pinch that cloth from here; kept like the grip for a solid thing. */
  pinchFor(side, o) {
    if (!(this.slipped && Math.hypot(this.slipped.x - o.x, this.slipped.y - o.y) < BODY.clear)) this.slipped = { x: o.x, y: o.y, list: [] };
    const b = this.base(), key = [side, o.x, o.y, o.z, o.points.length, b.x.toFixed(3), b.y.toFixed(3), b.yaw.toFixed(3), this.slipped.list.length].join(); if (this.nip?.key === key) return this.nip.grip;
    const cmd = this.cmd; this.cmd = { ...cmd, ...this.restArm(side), LZ_mt_Joint: .17, LZ_it_Joint: .17 }; try { this.nip = { key, grip: pinch(this, side, o, { failed: this.slipped.list }) }; } finally { this.cmd = cmd; } return this.nip.grip;
  }
  canGrab(side, o) { return !!this.pinchFor(side, o); }
  /** Gap between the closed fingertips by the finger motors' positions: with nothing between them they touch. */
  /** Cloth has been felt between the fingertips: stay there and press with the working force. Each finger motor gets the torque that pushes its tip toward the other tip. */
  *tighten(side, t) {
    const q = {}, d = this.me, h = this.handPose(side), key = f => `${side}_hand_${f}_joint`; for (const f of FINGERS) q[key(f)] = this.m[key(f)].pos;
    const S = this.spheres(side, q).filter(s => s.out).map(s => ({ c: s.c, p: h.p.map((v, i) => v + h.R[3 * i] * s.p[0] + h.R[3 * i + 1] * s.p[1] + h.R[3 * i + 2] * s.p[2]) })), T = S.find(s => s.c === 'thumb').p, add = {};
    for (const [f, n] of [['index', ['index_0', 'index_1']], ...(t.one ? [] : [['middle', ['middle_0', 'middle_1']]]), ['thumb', ['thumb_0', 'thumb_1', 'thumb_2']]]) {
      const to = S.find(s => s.c === (f === 'thumb' ? 'index' : f)).p, P = f === 'thumb' ? T : to, Q = f === 'thumb' ? to : T, l = Math.hypot(...Q.map((v, i) => v - P[i])), F = Q.map((v, i) => (v - P[i]) / l * BODY.force * (f !== 'thumb' && !t.one ? .5 : 1));
      for (const m of n) { const j = this.id('mjOBJ_JOINT', key(m)), a = [0, 1, 2].map(i => d.xaxis[3 * j + i]), r = P.map((v, i) => v - d.xanchor[3 * j + i]); add[key(m)] = (a[0] * (r[1] * F[2] - r[2] * F[1]) + a[1] * (r[2] * F[0] - r[0] * F[2]) + a[2] * (r[0] * F[1] - r[1] * F[0])) / BODY.stiff; }
    }
    const from = Object.fromEntries(Object.keys(add).map(k => [k, this.cmd[k]])); for (let k = 0; k < .4; k += TICK) { const w = smooth(Math.min(1, k / .35)); for (const n in add) this.cmd[n] = clamp(from[n] + (q[n] + add[n] - from[n]) * w, this.J[n].lo, this.J[n].hi); yield; }
    yield* this.wait(.2); (this.firmed ??= []).push([+(this.between(side, t.one) * 1000).toFixed(1), Object.keys(add).map(n => +this.m[n].torque.toFixed(2))]);
  }
  between(side, one) { const q = {}; for (const f of FINGERS) { const n = `${side}_hand_${f}_joint`; q[n] = this.m[n].pos; } const S = this.spheres(side, q).filter(s => s.out), T = S.filter(s => s.c === 'thumb'), F = S.filter(s => s.c === 'index' || (!one && s.c === 'middle')); let d = 9; for (const a of T) for (const b of F) d = Math.min(d, Math.hypot(...a.p.map((v, i) => v - b.p[i])) - a.r - b.r); return d; }
  /** Bring the tips together and a little further, so that the finger motors keep pressing. Pushed harder, round tips slide off each other. */
  *nibble(side, t) { const h0 = (t.b - t.a) / 2, m = (t.a + t.b) / 2, h1 = BODY.tip - BODY.press, T = (h0 - h1) / .05; for (let k = 0; k < T; k += TICK) { const q = smooth(Math.min(1, k / T)), h = h0 + (h1 - h0) * q, c = m + (t.mid - m) * q; Object.assign(this.cmd, this.tips(side, c - h, c + h, t)); yield; } yield* this.wait(.4); }
  /** Fold cloth over: each hand pinches its spot (from), carries it in a low arc over the cloth and lays it down at its goal (to). moves: { side: { from, to } } */
  *fold(moves) {
    const S = Object.keys(moves), me = this, go = f => this.together(...S.map(f)); for (const s of S) if (!this.canGrab(s, moves[s].from)) throw new SkillError(`The ${s} hand cannot pinch there from here. Choose another spot of the cloth, the other hand, or one hand at a time.`);
    try { for (const s of S) yield* this.grab(s, moves[s].from, false); } catch (e) { for (const s of S) if (this.hold[s]) yield* this.letGo(s); throw e; }
    const plan = {}; for (const s of S) { const h = this.handPose(s), { from: a, to: b } = moves[s], d = [b[0] - a.x, b[1] - a.y], far = Math.hypot(...d), R = h.R, stops = []; for (let k = 1; k <= 6; k++) { const q = k / 6, p = [h.p[0] + d[0] * q, h.p[1] + d[1] * q, h.p[2] + (b[2] - a.z) * q + Math.sin(Math.PI * q) * far / 2 + (k === 6 ? BODY.tip / 2 : 0)]; stops.push({ p, R, speed: .16, tol: .025, turn: 1 }); } plan[s] = stops; }
    try { yield* go(s => me.sweep(s, plan[s], { overlap: .5 })); } catch (e) { for (const s of S) yield* this.letGo(s); throw e; }
    yield* this.wait(.4); const lost = S.filter(s => !this.keeps(s)); for (const s of S) yield* this.letGo(s); if (lost.length) throw new SkillError(`The cloth slipped out of the ${lost.join(' and ')} fingertips on the way. Look at how it lies now.`); return { laid_down: true };
  }
  /** Open the fingertips, go straight up and bring the arm home. */
  *letGo(side) { const h = this.hold[side], q = this.handPose(side); if (h?.open) yield* this.joints(h.open, 1.2); this.hold[side] = null; this.pair = null; yield* this.wait(.15); yield* this.leave(side, [{ p: [q.p[0], q.p[1], q.p[2] + BODY.clear], R: q.R, speed: .2, tol: .05 }]); }
  /** Pinch cloth at a measured spot: dip the open fingertips in until the arm motors feel resistance, close, and lift as high as the arm goes. */
  *grab(side, o, lift = true) {
    if (this.hold[side]) throw new SkillError(`The ${side} hand already holds something. Place it first.`);
    const g = this.dipped = this.pinchFor(side, o); if (!g) throw new SkillError('This hand cannot pinch there from here. Choose another spot of the cloth or use the other hand.'); const { t, R, at, up } = g, me = this, yaw0 = this.base().yaw;
    if (lift && this.hold[side === 'left' ? 'right' : 'left']) yield* this.carry();
    yield* this.clear(side, up[2]); yield* this.together((function* () { yield* me.openHand(side); yield* me.joints(g.open, 2.5); })(), this.hand(side, up, R, { speed: .25, tol: .02 }));
    const top = Math.min(up[2], at[2] + 3 * BODY.tip), p = [at[0], at[1], top]; yield* this.hand(side, p, R, { speed: .2, tol: .01, until: this.bumped(side) }); yield* this.wait(.3);
    const drop = () => { const G = this.ghost; G.qpos.set(this.me.qpos); for (const k in this.J) if (!k.includes('Wheel')) G.qpos[this.J[k].q] = this.cmd[k]; this.mj.mj_kinematics(this.model, G); return this.handPose(side).p[2] - this.handPose(side, G).p[2]; };
    let felt = false, gap = 0, closed = false, h = null, from = top, deep = at[2] - 2 * BODY.tip, dips = 0, pull = 0;
    for (;; dips++) { // nothing between the tips and nothing firm below them: open, go a fingertip deeper and close again
    let calm = 0, n = 0, over = 0; for (let z = from; z > deep; z -= .05 * TICK) { Object.assign(this.cmd, this.ik(side, [p[0], p[1], z], R, this.cmd, 20).q); yield; const d = drop(); pull = d - calm; if (++n <= 22) { if (n > 10) calm += d / 12; continue; } over = d - calm > 2 * BODY.seeZ ? over + 1 : 0; if (over > 4) { felt = true; const soft = z + Math.max(0, d - calm); for (let k = 0; k < 10; k++) { Object.assign(this.cmd, this.ik(side, [p[0], p[1], z + (soft - z) * (k + 1) / 10], R, this.cmd, 20).q); yield; } break; } } // rest on what was felt without leaning on it
    yield* this.nibble(side, t); gap = this.between(side, t.one); closed = gap > BODY.hem; h = this.handPose(side); if (gap > BODY.caught || felt || dips > 2) break; const low = h.p[2] - 2 * BODY.tip; if (this.ik(side, [p[0], p[1], low], R, this.cmd, 100).ep > BODY.see) break; yield* this.joints(g.open, 2.5); from = h.p[2]; deep = low; }
    if (closed) this.hold[side] = { soft: true, one: t.one };
    this.nipped = { felt, closed, gap, z: h.p[2], want: at[2], push: FINGERS.map(f => +this.push(side, f).toFixed(2)), lag: pull, dips, tried: (this.nipped?.tried || 0) + 1 };
    const back = function* (why) { me.hold[side] = null; me.slipped.list.push(g); yield* me.joints(g.open, 2.5); yield* me.leave(side, [{ p: up, R, speed: .2, tol: .03 }]); throw new SkillError(why); };
    if (!closed) yield* back('The fingertips met without cloth between them. Look and choose a spot where the cloth stands up in a fold.');
    yield* this.tighten(side, t);
    const shut = {}; for (const f of FINGERS) { const k = `${side}_hand_${f}_joint`; shut[k] = this.m[k].pos; }
    Object.assign(this.hold[side], { soft: true, R, R0: R, yaw: yaw0, open: g.open, shut, off: [0, 0], back: [R[6], R[7], R[8]].map(v => v * BODY.clear), r: 0, top: 0, below: -Math.min(...this.spheres(side, shut).map(q => R[6] * q.p[0] + R[7] * q.p[1] + R[8] * q.p[2] - q.r)) });
    if (!lift) return { cloth_between_fingertips: true };
    let rise = h.p[2] + .6; while (rise > h.p[2] + .02 && this.ik(side, [h.p[0], h.p[1], rise], R, this.cmd, 150).ep > .02) rise -= .02; yield* this.hand(side, [h.p[0], h.p[1], rise], R, { speed: .18, tol: .03 }); yield* this.wait(.6);
    const left = this.between(side, t.one); this.nipped.after = left; if (left < BODY.hem) yield* back('Only a thin edge of the cloth came along and slipped. Look and grab it again, where more of it stands up.'); return { cloth_between_fingertips: true };
  }
  /** The hand in that finger posture as spheres in the hand frame, link by link, tips last. */
  spheres(side, fingers) {
    const { mj, model, ghost, J } = this, out = []; for (const k in J) if (!k.includes('Wheel')) ghost.qpos[J[k].q] = fingers[k] ?? this.cmd[k]; mj.mj_kinematics(model, ghost); const h = this.handPose(side, ghost), into = v => [0, 1, 2].map(k => h.R[k] * (v[0] - h.p[0]) + h.R[3 + k] * (v[1] - h.p[1]) + h.R[6 + k] * (v[2] - h.p[2]));
    for (let g = 0; g < model.ngeom; g++) { const n = mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY.value, model.geom_bodyid[g]) || ''; if (!n.startsWith(side + '_hand') && !n.startsWith(side + '_wrist_yaw')) continue;
      const c = [0, 1, 2].map(i => ghost.geom_xpos[3 * g + i]), M = ghost.geom_xmat, s = [0, 1, 2].map(i => model.geom_size[3 * g + i]), type = model.geom_type[g], at = v => into(c.map((x, i) => x + M[9 * g + 3 * i] * v[0] + M[9 * g + 3 * i + 1] * v[1] + M[9 * g + 3 * i + 2] * v[2])), chain = ['thumb', 'index', 'middle'].find(f => n.includes(f)) || 'palm';
      const half = type === 6 ? s : type === 2 ? [s[0], s[0], s[0]] : [s[0], s[0], s[1] + (type === 3 ? s[0] : 0)], r0 = Math.min(...half), many = half.map(q => Math.max(1, Math.ceil((q - r0) / r0) + 1)), last = /(thumb_2|index_1|middle_1)_link$/.test(n), joint = into([0, 1, 2].map(i => ghost.xpos[3 * model.geom_bodyid[g] + i]));
      for (let i = 0; i < many[0]; i++) for (let j = 0; j < many[1]; j++) for (let k = 0; k < many[2]; k++) { const p = at([i, j, k].map((x, d) => many[d] > 1 ? (half[d] - r0) * (2 * x / (many[d] - 1) - 1) : 0)); out.push({ c: chain, r: r0, p, out: last ? Math.hypot(...p.map((x, i) => x - joint[i])) : 0 }); } }
    return out.sort((a, b) => a.out - b.out); // the end of the last link comes last
  }
  /** Half of the widest pinch that the fingers can really form, found from the finger geometry. */
  opening(side, one) { const id = side + one; this.widest ??= {}; if (!this.widest[id]) { let h = BODY.tip; const t = { one, mid: BODY.mid, deep: BODY.deep, thumb: 0 }; while (h < .15 && this.tipsFit(side, t, [h + .001])[0] < BODY.see) h += .001; this.widest[id] = h; } return this.widest[id]; }
  /** How far the real fingertips are from where a pinch of these half widths wants them, by the finger geometry of the robot. */
  tipsFit(side, t, halves) {
    const { mj, model, ghost, J } = this, m = side === 'right' ? -1 : 1, F = t.one ? ['thumb_2', 'index_1'] : ['thumb_2', 'index_1', 'middle_1']; this.fits ??= new Map();
    return halves.map(h => { const id = [side, t.one, h.toFixed(3), t.deep.toFixed(3)].join(); if (this.fits.has(id)) return this.fits.get(id);
      const want = { a: t.mid - h, b: t.mid + h }, plan = t.one ? want : { ...want, ...this.thumbOut(side, { ...t, ...want }) }, q = this.tips(side, plan.a, plan.b, t), centre = plan.centre ?? (plan.a + plan.b) / 2; for (const k in J) if (!k.includes('Wheel')) ghost.qpos[J[k].q] = q[k] ?? this.cmd[k]; mj.mj_kinematics(model, ghost); const H = this.handPose(side, ghost);
      const at = F.map(f => { const b = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY.value, `${side}_hand_${f}_link`), L = f[0] === 't' ? [0, -m * .041, 0] : [.041, 0, 0], X = ghost.xmat, p = [0, 1, 2].map(i => ghost.xpos[3 * b + i] + X[9 * b + 3 * i] * L[0] + X[9 * b + 3 * i + 1] * L[1] + X[9 * b + 3 * i + 2] * L[2] - H.p[i]); return [0, 1, 2].map(k => H.R[k] * p[0] + H.R[3 + k] * p[1] + H.R[6 + k] * p[2]); });
      const side0 = t.one ? at[1][2] : (at[1][2] + at[2][2]) / 2, e = Math.max(Math.abs(at[0][0] - (centre - h)), Math.abs(at[1][0] - (centre + h)), Math.abs(at[0][2] - side0), Math.abs(at[0][1] - at[1][1])); this.fits.set(id, e); (this.fitLog ??= []).push([id, at.map(p => p.map(v => +(v * 1000).toFixed(0)))]); return e; });
  }
  firm = .32; // how far the finger motors are pushed back at their working torque, rad

  /** Where the hand has to be to set down what it holds at p, turned so that the arm does it best. rim: height to clear on the way; room: free distance around p. */
  setting(side, p) {
    const h = this.hold[side], turn = wrap(this.base().yaw - h.yaw), c = Math.cos(turn), s = Math.sin(turn), Q = h.R, R0 = [c * Q[0] - s * Q[3], c * Q[1] - s * Q[4], c * Q[2] - s * Q[5], s * Q[0] + c * Q[3], s * Q[1] + c * Q[4], s * Q[2] + c * Q[5], Q[6], Q[7], Q[8]];
    const rim = Math.max(p.rim ?? p.z, p.z), gap = 2 * Math.hypot(BODY.seeZ, BODY.move), S = [...this.spheres(side, h.open), ...this.spheres(side, h.shut)], R = this.easy(side, R0, [[p.x, p.y, rim + h.below + BODY.clear], [p.x, p.y, p.z + h.below + gap]]);
    const B = S.map(q => ({ w: [0, 1, 2].map(i => R[3 * i] * q.p[0] + R[3 * i + 1] * q.p[1] + R[3 * i + 2] * q.p[2]), r: q.r })), a = about(R, h.R0), ca = Math.cos(a), sa = Math.sin(a), x = p.x - ca * h.off[0] + sa * h.off[1], y = p.y - sa * h.off[0] - ca * h.off[1]; // the thing's middle goes to the point, not the hand's
    // as low as the hand fits: whatever part of it goes below the rim must stay within the free space around the point
    let z = p.z + h.below + gap; const low = Math.max(z, p.z + gap - Math.min(...B.map(q => q.w[2] - q.r))), free = rim > p.z + gap && B.every(q => low + q.w[2] - q.r > rim + gap || this.space.open(x + q.w[0], y + q.w[1], low + q.w[2], q.r, p.z)); // seen to be free right down to the surface
    if (free) z = low; else if (rim > p.z + gap) for (const q of B) if (Math.hypot(x + q.w[0] - p.x, y + q.w[1] - p.y) + q.r + BODY.see > (p.room ?? 0)) z = Math.max(z, rim + gap - q.w[2] + q.r);
    return { R, at: [x, y, z], over: [x, y, Math.max(z, rim + h.below) + BODY.clear], drop: !free && z > p.z + h.below + 2 * gap };
  }
  /** A small move by d from where the hand is, as far as the arm reaches: it never fails, so that a hand that is letting go always finishes. */
  *nudge(side, d, R, o) { const h = this.handPose(side); for (const k of [1, .6, .3]) for (const Q of [R, h.R]) { const p = h.p.map((v, i) => v + d[i] * k); if (this.ik(side, p, Q, this.cmd, 150).ep > Math.min(o.tol, .01)) continue; return yield* this.hand(side, p, Q, o); } return 'arrived'; }
  /** Set down what this hand holds right below, on a surface at height z, and come home. */
  *setDown(side, z) {
    const h = this.hold[side], q = this.handPose(side), p = { x: q.p[0] + h.off[0], y: q.p[1] + h.off[1], z }, at = [q.p[0], q.p[1], z + h.below + 2 * Math.hypot(BODY.seeZ, BODY.move)], over = [at[0], at[1], at[2] + BODY.clear]; yield* this.hand(side, at, q.R, { speed: .15, tol: .03 });
    const load = (h.bulk ?? []).map(b => ({ ...b })); yield* this.settle(side, p, h); const stood = this.handPose(side); this.hold[side] = null; const n = this.snags?.length ?? 0, out = yield* this.free(side, p, h, load, { over, at, R: q.R }); yield* this.leave(side); return { clean: !!out && (this.snags?.length ?? 0) === n, stood };
  }
  /** Go down slowly until the arm motors feel the thing touch, or until the fingers themselves would. Returns the height of the hand. */
  *settle(side, p, h) {
    const q = this.handPose(side), low = Math.min(...this.spheres(side, h.shut).map(s => q.R[6] * s.p[0] + q.R[7] * s.p[1] + q.R[8] * s.p[2] - s.r)), start = { ...this.cmd }, end = Math.max(p.z + BODY.seeZ - low, q.p[2] - .06);
    const sag = () => { const G = this.ghost; G.qpos.set(this.me.qpos); for (const k in this.J) if (!k.includes('Wheel')) G.qpos[this.J[k].q] = this.cmd[k]; this.mj.mj_kinematics(this.model, G); return this.handPose(side).p[2] - this.handPose(side, G).p[2]; };
    yield* this.wait(.15); let calm = 0, n = 0, over = 0, felt = false; for (let z = q.p[2]; z > end; z -= .05 * TICK) { const g = this.ik(side, [q.p[0], q.p[1], z], q.R, this.cmd, 20, false, .25, 0); if (g.ep > .004) break; Object.assign(this.cmd, g.q); yield; const d = sag(); if (++n <= 10) { if (n > 4) calm += d / 6; continue; } over = d - calm > BODY.seeZ ? over + 1 : 0; if (over > 3) { felt = true; break; } }
    if (felt && !this.stiff) { // it stands on an edge if it leaned in the hand: hold it only loosely and follow down a little, so that the surface turns it flat
      const loose = {}; for (const f of FINGERS) { const n = `${side}_hand_${f}_joint`; loose[n] = this.m[n].pos + (this.cmd[n] - this.m[n].pos) * .15; } yield* this.joints(loose, 1.5); const z0 = this.handPose(side).p[2], calm2 = sag(); let k = 0;
      for (let z = z0; z > Math.max(p.z + BODY.seeZ - low, z0 - BODY.tip * 1.2); z -= .04 * TICK) { const g = this.ik(side, [q.p[0], q.p[1], z], q.R, this.cmd, 20, false, .25, 0); if (g.ep > .004) break; Object.assign(this.cmd, g.q); yield; k = sag() - calm2 > 2 * BODY.seeZ ? k + 1 : 0; if (k > 3) break; }
    }
    yield* this.wait(.1); this.settled = { felt, down: q.p[2] - this.handPose(side).p[2], could: q.p[2] - end }; return this.handPose(side).p[2];
  }
  /** The widest opening of the hand, from how it was before the grasp to fully open, that keeps every finger above the surface and away from what stands around. */
  widest_(side, p, h, drop) {
    const q = this.handPose(side), full = {}, F = drop ? null : this.space.field(this.base(), []); for (const f of FINGERS) { const r = this.fingerRange(side, f); full[r.n] = f === 'thumb_0' ? (h.open[r.n] ?? 0) : r.open; }
    for (let k = 1; k > 0; k -= .125) { const t = {}; for (const n in full) t[n] = h.open[n] + (full[n] - h.open[n]) * k; if (this.spheres(side, t).every(s => { const x = [0, 1, 2].map(i => q.p[i] + q.R[3 * i] * s.p[0] + q.R[3 * i + 1] * s.p[1] + q.R[3 * i + 2] * s.p[2]); return drop ? Math.hypot(x[0] - p.x, x[1] - p.y) + s.r + BODY.see < (p.room ?? .2) || x[2] - s.r > (p.rim ?? p.z) : x[2] - s.r > p.z + BODY.seeZ + BODY.move && (!F || s.c === 'palm' || F(...x, null) - s.r > BODY.move || x[2] - s.r > p.z + .15); })) return t; }
    return { ...h.open };
  }
  /** Direction in which the open hand gets away from the thing it just let go without brushing it, from the shape the cameras measured. */
  wayOut(side, load, h, fingers, floor) {
    const q = this.handPose(side), S = this.spheres(side, fingers).map(s => ({ r: s.r, p: [0, 1, 2].map(i => q.R[3 * i] * s.p[0] + q.R[3 * i + 1] * s.p[1] + q.R[3 * i + 2] * s.p[2]) })), B = load.map(b => ({ r: b.r, p: [0, 1, 2].map(i => h.p[3 * i] * b.p[0] + h.p[3 * i + 1] * b.p[1] + h.p[3 * i + 2] * b.p[2]) })), palm = [-q.R[0], -q.R[3], -q.R[6]], back = [0, 1, 2].map(i => q.R[3 * i] * h.back[0] + q.R[3 * i + 1] * h.back[1] + q.R[3 * i + 2] * h.back[2]), u = v => { const l = Math.hypot(...v) || 1; return v.map(x => x / l); };
    let best = null; for (const [i, v] of [u(back), [0, 0, 1], u(palm), u([palm[0], palm[1], palm[2] + 1]), u([palm[0], palm[1], palm[2] + .4])].entries()) { if (v[2] < -.05) continue; let c = -.0005 * i; for (let t = .01; t <= BODY.clear; t += .01) { let near = 9; for (const s of S) { if (s.p[2] + q.p[2] + v[2] * t - s.r < floor) near = -1; for (const b of B) near = Math.min(near, Math.hypot(...s.p.map((x, k) => x + v[k] * t - b.p[k])) - s.r - b.r); } c += Math.min(0, near); } if (!best || c > best.c) best = { c, v }; }
    return best.v;
  }
  /**
   * Let go: unload the fingers gently, all at the same time, so that the thing stays where it stands; then open as wide as there is room, feel that nothing hangs on
   * any finger, and leave in the direction that does not brush the thing. Felt on the way out: go back, shake loose and try another way. Returns the hand's place, or null when it still feels a load.
   */
  *free(side, p, h, load, { drop, over, at, R }) {
    this.use('hands.let'); const now = {}, wide = this.widest_(side, p, h, drop), q0 = this.handPose(side); for (const n in wide) now[n] = this.m[n].pos;
    // first only as far as the motors are pressing: the force goes, the fingers do not move yet
    yield* this.joints(now, 1.5); const pace = this.learned.hands?.let ?? .6, part = {}; for (const n in wide) part[n] = now[n] + (wide[n] - now[n]) * .35; yield* this.joints(part, pace); yield* this.joints(wide, 2); yield* this.wait(.1);
    const F = ['index_0', 'index_1', 'middle_0', 'middle_1'], caught = () => { const f = Math.max(...F.map(k => this.push(side, k))), u = Math.max(this.push(side, 'thumb_1'), this.push(side, 'thumb_2')); return Math.max(f, u) < .06 ? 0 : f > u ? -1 : 1; }; // a finger that cannot open presses on something beyond it, or the thing leans on it: move the hand the other way until it is free
    const ease = function* (me) { for (let k = 0, way; k < 4 && (way = caught()); k++) { const c = me.handPose(side); yield* me.nudge(side, [0, 1, 2].map(i => i < 2 ? BODY.tip * way * c.R[3 * i] : 0), c.R, { speed: .08, tol: .03 }); yield* me.wait(.1); } }; yield* ease(this);
    if (drop) { // over a container: straight up, then turn the hand until fingers and thumb are level with each other, so that nothing can lie on them as on a shelf; the motors hardly feel a light thing there
      const mid3 = [0, 1, 2].map(k => load.reduce((t, b) => t + b.p[k], 0) / Math.max(1, load.length)), c = [0, 1, 2].map(i => q0.R[3 * i] * mid3[0] + q0.R[3 * i + 1] * mid3[1] + q0.R[3 * i + 2] * mid3[2]);
      yield* this.nudge(side, [0, 0, over[2] - at[2]], R, { speed: .14, tol: .04 }); yield* this.openHand(side);
      for (const more of [0, .3]) { const b = this.handPose(side), Q = level(R, more), d = [0, 1, 2].map(i => c[i] - (Q[3 * i] * mid3[0] + Q[3 * i + 1] * mid3[1] + Q[3 * i + 2] * mid3[2])); yield* this.nudge(side, [q0.p[0] + d[0] - b.p[0], q0.p[1] + d[1] - b.p[1], Math.max(0, d[2])], Q, { speed: .2, tol: .06 }); yield* this.wait(.15); if (more || this.touched(side)) yield* this.swing(side); if (!this.touched(side)) return this.handPose(side).p; }
      (this.snags ??= []).push({ side, round: 0, t: this.time }); return null;
    }
    const body = load.map(b => b), g = { ...h, p: q0.R }; let v = drop ? [0, 0, 1] : this.wayOut(side, body, g, wide, p.z);
    for (let round = 0; round < 3; round++) { const b = this.handPose(side), far = drop ? over[2] - at[2] : BODY.clear; let n = 0; const felt = () => (n = this.touched(side) && Math.hypot(...this.handPose(side).p.map((x, i) => x - b.p[i])) > 2 * BODY.tip ? n + 1 : 0) > 5; /* right at the start a finger may still rest on the surface */
      if ((yield* this.nudge(side, v.map(x => x * far), R, { speed: .14, tol: .04, until: felt })) !== 'contact') { yield* this.openHand(side); yield* this.wait(.15); if (!this.touched(side)) return this.handPose(side).p; }
      (this.snags ??= []).push({ side, round, t: this.time }); const c = this.handPose(side), back = Math.max(b.p[2] - c.p[2], -.12); yield* this.nudge(side, [b.p[0] - c.p[0], b.p[1] - c.p[1], back], R, { speed: .1, tol: .03 }); // it came along: set it down again
      const shake = {}; for (const f of FINGERS) { if (f === 'thumb_0') continue; const r = this.fingerRange(side, f); shake[r.n] = wide[r.n] + (r.close - wide[r.n]) * .2; } yield* this.joints(shake, 1.5); yield* this.swing(side); yield* this.joints(wide, 3); yield* ease(this); const flat = d => { const l = Math.hypot(d[0], d[1]); return l > .3 ? [d[0] / l, d[1] / l, 0] : [0, 0, 1]; }, hb = h.back, away = [0, 1, 2].map(i => R[3 * i] * hb[0] + R[3 * i + 1] * hb[1] + R[3 * i + 2] * hb[2]), la = Math.hypot(...away) || 1;
      v = drop ? v : round ? flat(away.map(x => x / la)) : flat([-R[0], -R[3], 0]); } // it lies on the fingers: slide out from under it, upwards it would only come along
    return null;
  }
  /** Shake a wedged thing out: swing the thumb from side to side, for a thing behind it, and move the two fingers past each other, for one clamped between them. */
  *swing(side) {
    const n = `${side}_hand_thumb_0_joint`, j = this.J[n], from = this.cmd[n], t = {}; for (const f of FINGERS) if (f !== 'thumb_0') { const r = this.fingerRange(side, f); t[r.n] = r.open; } yield* this.joints(t, 3);
    for (const k of [.8, -.8]) { yield* this.joints({ [n]: k > 0 ? j.hi * k : -j.lo * k }, 3); yield* this.wait(.1); if (!this.touched(side)) break; } yield* this.joints({ [n]: from }, 3);
    for (let k = 0; k < 4 && this.touched(side); k++) { const q = { ...t }; for (const f of k % 2 ? ['index_0', 'index_1'] : ['middle_0', 'middle_1']) { const r = this.fingerRange(side, f); q[r.n] = r.close * (k < 2 ? .4 : .7); } yield* this.joints(q, 5); yield* this.joints(t, 5); yield* this.wait(.1); }
  }
  /** Lower a held object onto a measured surface point and let go. */
  *place(side, p) {
    const h = this.hold[side]; if (!h) throw new SkillError(`The ${side} hand holds nothing.`);
    if (!(yield* this.gripStays(side))) { this.hold[side] = null; throw new SkillError('The object was lost on the way.'); }
    if (!this.canPlace(side, p)) throw new SkillError('The arm cannot set it down there from here. Move, or choose a nearer spot.');
    const { R, at, over, drop } = this.setting(side, p), turn3 = v => [0, 1, 2].map(i => R[3 * i] * v[0] + R[3 * i + 1] * v[1] + R[3 * i + 2] * v[2]);
    let gone = 0; const lost = () => (gone = this.keeps(side) ? 0 : gone + 1) > 15;
    if ((yield* this.sweep(side, [{ p: over, R, tol: .03 }, { p: at.map((v, i) => v + .3 * (over[i] - v)), R, speed: .2 }, { p: at, R, speed: .09, tol: .02 }], { until: lost, overlap: .35 })) === 'contact') { this.hold[side] = null; throw new SkillError('The object slipped out of the hand on the way to the spot. Look for it and pick it up again.'); }
    const load = (h.bulk ?? []).map(q => ({ ...q })), z0 = drop ? null : yield* this.settle(side, p, h); this.hold[side] = null;
    const out = yield* this.free(side, p, h, load, { drop, z0, over, at, R }); if (out) { yield* this.leave(side, [{ p: [out[0], out[1], Math.max(out[2], over[2])], R, speed: .2, tol: .06 }]); return { released: true }; }
    // open as wide as the hand was before it closed: that much room was free around the thing
    const mix = {}; for (const k in h.open) mix[k] = (h.open[k] + this.cmd[k]) / 2; yield* this.joints(mix, drop ? .8 : 1.5); yield* this.joints(h.open, drop ? .8 : 1.5); yield* this.wait(.25);
    const F = ['index_0', 'index_1', 'middle_0', 'middle_1'], caught = () => { const f = Math.max(...F.map(k => this.push(side, k))), u = Math.max(this.push(side, 'thumb_1'), this.push(side, 'thumb_2')); return Math.max(f, u) < .08 ? 0 : f > u ? -1 : 1; }; // a finger that cannot open presses on something beyond it, such as the far wall of a bowl, and would lift it again: move the hand the other way until it is free
    for (let k = 0, way; k < 4 && (way = caught()); k++) { const c = this.handPose(side); yield* this.hand(side, c.p.map((v, i) => v + (i < 2 ? BODY.tip * way * c.R[3 * i] : 0)), c.R, { speed: .08, tol: .03 }); yield* this.wait(.1); }
    // leave the way the hand came to the thing when it took it; out of a container straight up
    const b = this.handPose(side).p, back = drop ? [0, 0, over[2] - at[2]] : turn3(h.back), away = b.map((v, i) => v + back[i]); yield* this.hand(side, away, R, { speed: .16, tol: .04 }); yield* this.openHand(side); yield* this.wait(.2);
    for (let round = 0; round < 3 && this.touched(side); round++) { // the finger motors still feel a load: palm down, close half and open again to shake it off
      const q = this.handPose(side).p, yaw = this.base().yaw, m = side === 'right' ? -1 : 1, T = handRotation(yaw + m * .35 * (round - 1), .35, m * Math.PI / 2), t = {}; yield* this.hand(side, q, T, { speed: .15, tol: .06 });
      for (const f of FINGERS) { if (f === 'thumb_0') continue; const r = this.fingerRange(side, f); t[r.n] = r.close * .5; } yield* this.joints(t, 2.5); yield* this.swing(side); yield* this.openHand(side); yield* this.wait(.2);
    }
    const stuck = this.touched(side), e = this.handPose(side); yield* this.leave(side, [{ p: [e.p[0], e.p[1], Math.max(e.p[2], over[2])], R: e.R, speed: .2, tol: .06 }]);
    if (stuck) throw new SkillError('The hand is open but its finger motors still feel a load. Something may be stuck on the hand. Look.');
    return { released: true };
  }
}

/** Turn about the vertical that leads from hand rotation B to A; also right for a hand that points straight down. */
const about = (A, B) => { const d = (i, k) => A[3 * i] * B[3 * k] + A[3 * i + 1] * B[3 * k + 1] + A[3 * i + 2] * B[3 * k + 2]; return Math.atan2(d(1, 0) - d(0, 1), d(0, 0) + d(1, 1)); };
/** The same hand rotation, rolled the short way until the line between fingers and thumb is level, and `more` rad beyond. */
function level(R, more = 0) {
  const x = [R[0], R[3], R[6]], l = Math.hypot(x[0], x[1]); if (l < .2) return R; const have = Math.asin(clamp(x[2], -1, 1)), a = -(have + (have < 0 ? -more : more)), k = [x[1] / l, -x[0] / l], c = Math.cos(a), s = Math.sin(a), out = [...R]; // about the level axis square to that line
  for (let j = 0; j < 3; j++) { const v = [R[j], R[3 + j], R[6 + j]], d = (k[0] * v[0] + k[1] * v[1]) * (1 - c), q = [k[1] * v[2], -k[0] * v[2], k[0] * v[1] - k[1] * v[0]]; for (let i = 0; i < 3; i++) out[3 * i + j] = v[i] * c + q[i] * s + (k[i] ?? 0) * d; }
  return out;
}
/** Blend two rotations through their relative rotation vector (exact for the axis, fine for these ranges). */
function blend(A, B, k) {
  const e = rotationError(B, A), s = Math.hypot(...e); if (s < 1e-6) return B;
  let tr = 0; for (let i = 0; i < 9; i++) tr += A[i] * B[i];
  const th = Math.atan2(s, (tr - 1) / 2) * k, [x, y, z] = e.map(v => v / s), c = Math.cos(th), S = Math.sin(th), t = 1 - c;
  const Q = [t * x * x + c, t * x * y - S * z, t * x * z + S * y, t * x * y + S * z, t * y * y + c, t * y * z - S * x, t * x * z - S * y, t * y * z + S * x, t * z * z + c];
  return [...Array(9)].map((_, i) => { const r = Math.floor(i / 3), q = i % 3; return Q[3 * r] * A[q] + Q[3 * r + 1] * A[3 + q] + Q[3 * r + 2] * A[6 + q]; });
}
