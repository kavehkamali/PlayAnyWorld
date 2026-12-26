// A small floor plan for a drive: what the robot's cameras found so far, the chosen way, and the ones it was compared with. Seen from above, start heading up.
const W = 194, H = 112, C = .025;
export class Floor {
  constructor() { const k = Math.min(3, devicePixelRatio || 1); this.el = Object.assign(document.createElement('canvas'), { className: 'floor', width: W * k, height: H * k }); this.el.setAttribute('role', 'img'); this.el.setAttribute('aria-label', 'Floor plan with the planned drive'); this.x = this.el.getContext('2d'); this.k = k; }
  /** Choose the cut-out so that the whole way fits, and paint what does not change during the drive. */
  set(plan, map, color) {
    this.plan = plan; this.color = color; const P = plan.path, xs = P.map(p => p[0]), ys = P.map(p => p[1]), mx = (Math.min(...xs) + Math.max(...xs)) / 2, my = (Math.min(...ys) + Math.max(...ys)) / 2; this.s = Math.min(46, W / (Math.max(...ys) - Math.min(...ys) + 1.3), H / (Math.max(...xs) - Math.min(...xs) + 1)); this.at = (x, y) => [W / 2 - (y - my) * this.s, H / 2 - (x - mx) * this.s];
    const b = this.back = Object.assign(document.createElement('canvas'), { width: W * this.k, height: H * this.k }), g = b.getContext('2d'); g.scale(this.k, this.k); g.fillStyle = 'rgba(60,70,62,.07)'; g.fillRect(0, 0, W, H); if (!map) return; const d = C * this.s + .35, lx = H / 2 / this.s, ly = W / 2 / this.s;
    for (let x = mx - lx; x < mx + lx; x += C) for (let y = my - ly; y < my + ly; y += C) { const c = map.cell(x, y), v = c < 0 ? 0 : map.g[c]; if (!v) continue; const solid = v > 1 && map.solid(c); g.fillStyle = solid ? '#8d9890' : '#fbfaf6'; const [u, w] = this.at(x, y); g.fillRect(u - d / 2, w - d / 2, d, d); }
    g.lineJoin = g.lineCap = 'round'; for (const t of plan.tried) if (t.path && !t.chosen) { g.strokeStyle = t.ok ? 'rgba(47,58,51,.13)' : 'rgba(200,95,65,.2)'; g.lineWidth = 1; this.line(g, t.path); }
  }
  line(g, P) { g.beginPath(); P.forEach((p, i) => g[i ? 'lineTo' : 'moveTo'](...this.at(p[0], p[1]))); g.stroke(); }
  draw(robot) {
    const g = this.x, P = this.plan.path, i = Math.round(this.plan.at(this.plan.t ?? 0) * (P.length - 1)), b = robot.base(); g.setTransform(1, 0, 0, 1, 0, 0); g.clearRect(0, 0, this.el.width, this.el.height); g.drawImage(this.back, 0, 0); g.scale(this.k, this.k); g.lineJoin = g.lineCap = 'round'; g.strokeStyle = this.color;
    g.globalAlpha = .3; g.lineWidth = 2.5; this.line(g, P.slice(0, i + 1)); g.globalAlpha = 1; if (i < P.length - 1) this.line(g, P.slice(i)); const e = this.at(...P[P.length - 1]); g.lineWidth = 1.5; g.beginPath(); g.arc(...e, 4.5, 0, 7); g.stroke();
    const [u, v] = this.at(b.x, b.y), r = Math.max(5, .24 * this.s); g.fillStyle = '#2f3a33'; g.beginPath(); g.arc(u, v, r, 0, 7); g.fill(); g.strokeStyle = '#fff'; g.lineWidth = 1.8; g.beginPath(); g.moveTo(u, v); g.lineTo(u - Math.sin(b.yaw) * r * .85, v - Math.cos(b.yaw) * r * .85); g.stroke();
  }
}
