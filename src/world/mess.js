/** Somebody has been in the room: loose things stand somewhere else afterwards. World side only; the robot has to notice by itself. */
export function mess(plant, layout) {
  const { mj, model, data } = plant, L = layout.objects.filter(o => o.shape !== 'stick'), at = n => plant.body(n).p, palms = ['left', 'right'].map(s => at(`${s}_hand_palm_link`)); let moved = 0; const wide = o => Math.max(o.r ?? 0, o.l ?? 0, ...(o.size ? o.size.slice(0, 2) : [])); 
  const tops = layout.solids.filter(s => s[5] > .5 && s[5] < 1.2 && s[1] - s[0] > .3 && s[3] - s[2] > .3), taken = layout.solids.filter(s => s[5] > .5 && s[4] < 1.3 && !tops.includes(s)); for (const h of [layout.bowl, ...(layout.holders ?? [])]) if (h) taken.push([h.x - .2, h.x + .2, h.y - .2, h.y + .2, 0, 2]);
  for (const o of [...L].sort(() => Math.random() - .5)) {
    const p = at(o.name), r = wide(o); if (palms.some(q => Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]) < .2)) continue; // not out of the robot's hand
    for (let k = 0; k < 80; k++) { const s = tops[Math.floor(Math.random() * tops.length)]; if (!s) return moved; const e = r + .04, x = s[0] + e + Math.random() * (s[1] - s[0] - 2 * e), y = s[2] + e + Math.random() * (s[3] - s[2] - 2 * e); if (taken.some(b => x > b[0] - r && x < b[1] + r && y > b[2] - r && y < b[3] + r) || L.some(q => q !== o && Math.hypot(at(q.name)[0] - x, at(q.name)[1] - y) < r + wide(q) + .03) || palms.some(q => Math.hypot(q[0] - x, q[1] - y) < .2)) continue;
      const j = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT.value, o.name), a = model.jnt_qposadr[j], v = model.jnt_dofadr[j], yaw = Math.random() * 3; if (p[2] < .3) break; const h = o.shape === 'box' ? o.size[2] : (o.h ?? 2 * o.r) / 2; data.qpos.set([x, y, s[5] + h + .002, Math.cos(yaw), 0, 0, Math.sin(yaw)], a); for (let i = 0; i < 6; i++) data.qvel[v + i] = 0; mj.mj_forward(model, data); moved++; break; }
  }
  return moved;
}
