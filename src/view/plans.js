// Draws what the robot is planning, for the person only: on a layer that the robot's own cameras never render.
import * as THREE from 'three';
export const PARTS = { wheels: { name: 'Wheels', color: '#2fa38c' }, left: { name: 'Left arm', color: '#f0764a' }, right: { name: 'Right arm', color: '#6b7cf0' } };
const LAYER = 1, FLOOR = .012;
const V = 'attribute float s; varying float k; void main(){ k = s; gl_Position = projectionMatrix*modelViewMatrix*vec4(position,1.); }';
const F = 'uniform vec3 c; uniform float at, a, now, len; varying float k; void main(){ float dash = smoothstep(.0,.12,fract(k*len*5.-now*1.6))*smoothstep(1.,.45,fract(k*len*5.-now*1.6)); float past = step(k,at); float o = a*mix(.55+.45*dash,.16,past); gl_FragColor = vec4(c*(1.+.7*dash*(1.-past)), o); }';

export class PlanView {
  constructor(view, plant, robot) { this.view = view; this.plant = plant; this.robot = robot; this.on = false; this.root = new THREE.Group(); view.scene.add(this.root); this.parts = {}; this.now = 0; }
  show(on) { this.on = on; this.robot.showing = on; this.root.visible = on; if (!on) for (const p in this.parts) this.drop(p); }
  drop(part) { const g = this.parts[part]; if (!g) return; this.root.remove(g.group); g.group.traverse(o => { o.geometry?.dispose(); o.material?.dispose(); }); delete this.parts[part]; }
  /** The robot counts from where it started; the picture needs the real place. Only the drawing uses this. */
  frame() { const d = this.plant.data, i = this.plant.id('mjOBJ_BODY', 'AGV_link'), x = d.xpos[3 * i], y = d.xpos[3 * i + 1], yaw = Math.atan2(d.xmat[9 * i + 3], d.xmat[9 * i]), b = this.robot.base(), t = yaw - b.yaw, c = Math.cos(t), s = Math.sin(t); return new THREE.Matrix4().makeRotationZ(t).setPosition(x - c * b.x + s * b.y, y - s * b.x - c * b.y, 0); }
  material(color, a, through) { return new THREE.ShaderMaterial({ vertexShader: V, fragmentShader: F, transparent: true, depthWrite: false, depthTest: !through, side: THREE.DoubleSide, uniforms: { c: { value: new THREE.Color(color) }, a: { value: a }, at: { value: 0 }, now: { value: 0 }, len: { value: 1 } } }); }
  /** A flat band on the floor or a thin tube in the air. */
  strip(P, width, flat) {
    const Q = P.filter((p, i) => !i || Math.hypot(...p.map((v, k) => v - P[i - 1][k])) > 1e-5); if (Q.length < 2) return null; const L = [0]; for (let i = 1; i < Q.length; i++) L.push(L[i - 1] + Math.hypot(...Q[i].map((v, k) => v - Q[i - 1][k]))); const T = L[L.length - 1]; if (T < .01) return null;
    const m = flat ? 2 : 7, pos = [], s = [], ix = [], up = new THREE.Vector3(0, 0, 1), d = new THREE.Vector3(), a = new THREE.Vector3(), b = new THREE.Vector3();
    Q.forEach((p, i) => { const q = Q[Math.max(0, i - 1)], r = Q[Math.min(Q.length - 1, i + 1)]; d.set(r[0] - q[0], r[1] - q[1], r[2] - q[2]).normalize(); a.crossVectors(up, d); if (a.lengthSq() < 1e-4) a.set(1, 0, 0); a.normalize(); b.crossVectors(d, a);
      for (let k = 0; k < m; k++) { const w = flat ? (k ? 1 : -1) * width : width, u = flat ? 0 : k / (m - 1) * 2 * Math.PI, x = flat ? w : w * Math.cos(u), y = flat ? 0 : w * Math.sin(u); pos.push(p[0] + a.x * x + b.x * y, p[1] + a.y * x + b.y * y, p[2] + a.z * x + b.z * y); s.push(L[i] / T); if (i && k) { const o = i * m + k; ix.push(o - m - 1, o - m, o - 1, o - 1, o - m, o); } } });
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('s', new THREE.Float32BufferAttribute(s, 1)); g.setIndex(ix); g.userData = { L, T, Q: P }; return g;
  }
  build(part, plan) {
    this.drop(part); const flat = part === 'wheels', color = PARTS[part].color, group = new THREE.Group(); group.matrixAutoUpdate = false; group.matrix.copy(this.frame()); group.matrixWorldNeedsUpdate = true; const lift = P => flat ? P.map(p => [p[0], p[1], FLOOR]) : P, mats = [];
    const add = (geo, mat) => { const m = new THREE.Mesh(geo, mat); m.frustumCulled = false; m.renderOrder = 5; m.layers.set(LAYER); group.add(m); return m; };
    // one line for each kind of way, the best of its kind: more would only be hair
    const others = Object.values(Object.fromEntries(plan.tried.filter(t => t.path && !t.chosen).sort((a, b) => b.s - a.s).map(t => [t.kind.split(' ')[0] + t.ok, t]))).slice(-5), faint = [];
    for (const t of others) { const g = this.strip(lift(t.path), flat ? .006 : .002, flat); if (g) { const m = new THREE.MeshBasicMaterial({ color: t.ok ? '#ffffff' : '#d4573a', transparent: true, opacity: .2, depthWrite: false, side: THREE.DoubleSide }); faint.push(m); add(g, m); } }
    const way = this.strip(lift(plan.path), flat ? .028 : .006, flat); if (way) { for (const through of flat ? [false] : [false, true]) { const M = this.material(color, through ? .28 : .95, through); M.uniforms.len.value = way.userData.T; mats.push(M); add(through ? way.clone() : way, M); } }
    const end = plan.path[plan.path.length - 1], dot = new THREE.MeshBasicMaterial({ color, transparent: true, opacity: .9, depthWrite: false, side: THREE.DoubleSide }), mark = add(flat ? new THREE.RingGeometry(.11, .135, 48) : new THREE.SphereGeometry(.013, 20, 14), dot); mark.position.set(end[0], end[1], flat ? FLOOR : end[2]);
    // how far along the way each row lies, so that the drawing knows which part is behind the robot
    const S = [0]; for (let i = 1; i < plan.path.length; i++) S.push(S[i - 1] + Math.hypot(...plan.path[i].map((v, k) => v - plan.path[i - 1][k]))); this.root.add(group); this.parts[part] = { group, mats, faint, plan, mark, S, fade: 1 };
  }
  update(dt) {
    if (!this.on) return; this.now += dt; for (const part in PARTS) {
      const plan = this.robot.plans[part], g = this.parts[part]; if (!plan) { if (g) this.drop(part); continue; } if (g?.plan !== plan) this.build(part, plan); const o = this.parts[part], done = this.robot.time - plan.from > plan.s + .8;
      o.fade = Math.max(0, Math.min(1, o.fade + (done ? -dt / 1.2 : dt * 4))); o.group.visible = o.fade > .01; const i = Math.min(o.S.length - 1, Math.round(plan.at(plan.t ?? 0) * (o.S.length - 1))), at = o.S[i] / Math.max(1e-6, o.S[o.S.length - 1]);
      o.mats.forEach((m, k) => { m.uniforms.now.value = this.now; m.uniforms.at.value = at; m.uniforms.a.value = (k ? .28 : .95) * o.fade; }); o.faint.forEach(m => { m.opacity = .2 * o.fade; }); o.mark.material.opacity = .9 * o.fade; o.mark.scale.setScalar(1 + .06 * Math.sin(this.now * 4));
    }
  }
}
