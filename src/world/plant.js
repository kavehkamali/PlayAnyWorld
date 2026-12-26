import { ClothWorld } from './cloth.js';
import { Faults } from './faults.js';
export const STEP = 0.02; const SUBSTEPS = 10;
/** The two arms are solid to each other, as on the real robot. Parts of one arm never meet and are left out. */
const solidArms = xml => { const open = []; return xml.replace(/<body\b[^>]*?(\/?)>|<\/body>|<geom\b[^>]*class="robot"[^>]*>/g, (m, shut) => {
  if (m.startsWith('<body')) { if (!shut) open.push(/name="(left|right)_(?:shoulder_yaw|elbow|wrist|hand)/.exec(m)?.[1]); return m; } if (m === '</body>') { open.pop(); return m; }
  const s = open[open.length - 1]; return s && !/contype/.test(m) ? m.replace('<geom', s === 'left' ? '<geom contype="5" conaffinity="10"' : '<geom contype="9" conaffinity="6"') : m; }); };
/** The simulated real world. Only the renderer and tests may look inside; the brain gets motorPort(). */
export class Plant {
  constructor(mj, xml, scene) {
    this.scene = scene;
    this.mj = mj; this.model = mj.MjModel.from_xml_string(solidArms(xml)); this.motors = {};
    this.data = new mj.MjData(this.model);
    for (let a = 0; a < this.model.nu; a++) { const j = this.model.actuator_trnid[2 * a]; this.motors[mj.mj_id2name(this.model, mj.mjtObj.mjOBJ_JOINT.value, j)] = { a, q: this.model.jnt_qposadr[j], v: this.model.jnt_dofadr[j] }; }
    this.faults = new Faults(this);
  }
  /** Cloth lives beside the rigid bodies and follows their motion step by step. */
  addCloth(heap) { this.cloth = new ClothWorld(this.mj, this.model, this.data, this.scene.cloths); this.heap = heap; this.cloths = this.cloth.cloths; if (heap) this.cloth.load(heap); }
  id(t, n) { const i = this.mj.mj_name2id(this.model, this.mj.mjtObj[t].value, n); if (i < 0) throw Error('missing ' + n); return i; }
  /** Everything the robot can feel and do: per motor position, speed, torque; and motor targets. */
  motorPort() {
    const { data, motors, faults } = this;
    return Object.freeze({
      read: () => { const o = {}; for (const n in motors) { const m = motors[n]; o[n] = faults.sense(n, { pos: data.qpos[m.q], vel: data.qvel[m.v], torque: data.actuator_force[m.a] }); } return o; },
      write: t => { for (const n in t) if (motors[n]) data.ctrl[motors[n].a] = t[n]; },
    });
  }
  reset(pose) { this.mj.mj_resetData(this.model, this.data); for (const n in pose) if (!n.includes('Wheel')) this.data.qpos[this.motors[n].q] = pose[n]; this.mj.mj_forward(this.model, this.data); if (this.heap) this.cloth.load(this.heap); }
  step() { const c = this.cloth; if (c) c.begin(); for (let i = 0; i < SUBSTEPS; i++) { this.mj.mj_step(this.model, this.data); if (c) c.step(STEP / SUBSTEPS); } if (c) c.end(STEP); }
  body(n) { const i = this.id('mjOBJ_BODY', n), d = this.data; return { p: Array.from(d.xpos.subarray(3 * i, 3 * i + 3)), up: d.xmat[9 * i + 8], R: Array.from(d.xmat.subarray(9 * i, 9 * i + 9)) }; }
}
