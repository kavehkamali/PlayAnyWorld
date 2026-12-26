/** Decides afterwards, from the simulator's truth, whether a chore was done. World side only: neither the robot nor Astra gets a word of it. */
export class Score {
  constructor(plant, layout) { this.P = plant; this.L = layout; this.begin(); }
  at(n) { return this.P.body(n).p; }
  begin() { this.start = Object.fromEntries(this.L.objects.map(o => [o.name, [...this.at(o.name)]])); }
  half(o) { return (o.shape === 'box' ? 2 * o.size[2] : o.h ?? 2 * o.r) / 2; }
  slow(n) { const { mj, model, data } = this.P, v = model.jnt_dofadr[mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT.value, n)]; return Math.hypot(data.qvel[v], data.qvel[v + 1], data.qvel[v + 2]) < .05; }
  /** Held things do not count as put down. */
  held(n) { const p = this.at(n); return ['left', 'right'].some(s => { const h = this.P.body(`${s}_hand_palm_link`).p; return Math.hypot(h[0] - p[0], h[1] - p[1], h[2] - p[2]) < .13 && p[2] > (this.floor(n) ?? 0) + .04; }); }
  floor(n) { const o = this.L.objects.find(o => o.name === n), p = this.at(n); let top = 0; for (const [a, b, c, d, , t] of this.L.solids) if (p[0] > a && p[0] < b && p[1] > c && p[1] < d && t < p[2] + .02 && t > top) top = t; return top + this.half(o); }
  test(w) {
    const p = this.at(w.thing), L = this.L; if (!this.slow(w.thing) || this.held(w.thing)) return false;
    if (w.in !== undefined) { const h = L.holders[w.in], x = Math.abs(p[0] - h.x) / h.rx, y = Math.abs(p[1] - h.y) / h.ry; return (h.t === 'bowl' ? Math.hypot(x, y) < 1 : x < 1 && y < 1) && p[2] > h.z && p[2] < h.z + h.h + .09; }
    if (w.on !== undefined) { const q = L.pieces[w.on]; return Math.abs(p[0] - q.x) < q.w / 2 && Math.abs(p[1] - q.y) < q.d / 2 && p[2] > q.h && p[2] < q.h + .2; }
    if (w.near) { const q = this.at(w.near); return Math.hypot(p[0] - q[0], p[1] - q[1]) < .22 && Math.abs(p[2] - q[2]) < .15 && p[2] > .4 && q[2] > .4; }
    if (w.box) { const [a, b, c, d, e, f] = w.box; return p[0] > a && p[0] < b && p[1] > c && p[1] < d && p[2] > e && p[2] < f; } return false;
  }
  /** What became of the chore, and what else was knocked about. */
  judge(goal) { const each = goal.want.map(w => this.test(w)), mine = new Set(goal.want.map(w => w.thing)), fell = [], pushed = []; for (const o of this.L.objects) { const p = this.at(o.name), s = this.start[o.name]; if (p[2] < .3) fell.push(o.name); else if (!mine.has(o.name) && Math.hypot(p[0] - s[0], p[1] - s[1]) > .05) pushed.push(o.name); } return { done: each.every(Boolean), part: each.filter(Boolean).length / each.length, fell, pushed }; }
}
