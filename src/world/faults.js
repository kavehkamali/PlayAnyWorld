/** Hidden changes to the simulated robot body, and honest sensor noise. World side only: the brain never imports this and never gets the setting.
 * A worn motor gives only part of the torque its current promises, so its own torque reading stays too high, as on a real gear motor. */
export const FAULTS = ['none', 'weak', 'slippery', 'camera'];
const hands = (P, side) => Object.keys(P.motors).filter(n => n.startsWith(`${side}_hand_`));
export class Faults {
  constructor(plant) {
    this.P = plant; const m = plant.model; this.was = { gain: Float64Array.from(m.actuator_gainprm), bias: Float64Array.from(m.actuator_biasprm), force: Float64Array.from(m.actuator_forcerange), friction: Float64Array.from(m.geom_friction), cam: Float64Array.from(m.cam_quat) };
    this.scale = {}; this.noise = null; this.now = { kind: 'none' };
  }
  clear() { const m = this.P.model, w = this.was; m.actuator_gainprm.set(w.gain); m.actuator_biasprm.set(w.bias); m.actuator_forcerange.set(w.force); m.geom_friction.set(w.friction); m.cam_quat.set(w.cam); this.scale = {}; this.now = { kind: 'none' }; }
  /** kind: weak or slippery (one hand), camera (head camera knocked askew, side says which way) or none. size: how much is left, or degrees. */
  set({ kind, side = 'right', size }) {
    this.clear(); const P = this.P, m = P.model, w = this.was; if (!FAULTS.includes(kind)) throw Error('Unknown fault');
    if (kind === 'weak') { const s = size ?? .25, G = m.actuator_gainprm.length / m.nu, B = m.actuator_biasprm.length / m.nu; for (const n of hands(P, side)) { const a = P.motors[n].a; for (let k = 0; k < G; k++) m.actuator_gainprm[a * G + k] = w.gain[a * G + k] * s; for (let k = 0; k < B; k++) m.actuator_biasprm[a * B + k] = w.bias[a * B + k] * s; for (let k = 0; k < 2; k++) m.actuator_forcerange[2 * a + k] = w.force[2 * a + k] * s; this.scale[n] = s; } }
    if (kind === 'slippery') { const s = size ?? .15, mj = P.mj; for (let g = 0; g < m.ngeom; g++) if ((mj.mj_id2name(m, mj.mjtObj.mjOBJ_BODY.value, m.geom_bodyid[g]) || '').startsWith(`${side}_hand_`)) for (let k = 0; k < 3; k++) m.geom_friction[3 * g + k] = w.friction[3 * g + k] * s; }
    if (kind === 'camera') { const a = (side === 'left' ? 1 : -1) * (size ?? 4) * Math.PI / 360, i = 4 * P.id('mjOBJ_CAMERA', 'head'), [q0, q1, q2, q3] = w.cam.subarray(i, i + 4), c = Math.cos(a), s = Math.sin(a); m.cam_quat.set([q0 * c - q2 * s, q1 * c - q3 * s, q2 * c + q0 * s, q3 * c + q1 * s], i); } // turned about the camera's own upright axis
    this.now = { kind, side: kind === 'none' ? null : side, size }; P.mj.mj_forward(m, P.data);
  }
  /** Encoder steps and torque estimates that are never quite clean. */
  noisy(seed = 1, { pos = .0004, vel = .01, torque = .03, floor = .01 } = {}) { let s = seed >>> 0; const u = () => (s = (Math.imul(s, 1664525) + 1013904223) >>> 0) / 2 ** 32, g = () => Math.sqrt(-2 * Math.log(1 - u())) * Math.cos(2 * Math.PI * u()); this.noise = { pos, vel, torque, floor, g }; }
  quiet() { this.noise = null; }
  /** What the motor electronics report. */
  sense(n, o) { const s = this.scale[n], N = this.noise; if (s) o.torque /= s; if (N) { o.pos += N.pos * N.g(); o.vel += N.vel * N.g(); o.torque += (N.torque * Math.abs(o.torque) + N.floor) * N.g(); } return o; }
}
