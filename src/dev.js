// Test helpers, loaded by hand from the browser console. They only look at the outcome: nothing here may steer the robot or tell it anything.
/** Error of the robot's own position estimate, cm and degrees. */
export const drift = h => { const s = h.layout.robot, e = h.plant.body('AGV_link'), b = h.robot.base(), dx = e.p[0] - s.x, dy = e.p[1] - s.y, c = Math.cos(s.yaw), k = Math.sin(s.yaw), yaw = Math.atan2(e.R[3], e.R[0]) - s.yaw, d = b.yaw - yaw; return [100 * Math.hypot(b.x - dx * c - dy * k, b.y + dx * k - dy * c), 57.3 * Math.atan2(Math.sin(d), Math.cos(d))].map(v => +v.toFixed(1)); };
/** Show the latest head picture with its distance picture (blue near, red far, black unsure). */
export async function show(h, marks = []) {
  document.querySelectorAll('.dbg').forEach(e => e.remove()); const { im } = h.eyes.last, w = 960, H = 512, g = (I, s = 2) => { const o = new Float32Array(w * H); for (let y = 0; y < H; y++) for (let x = 0; x < w; x++) { const k = 4 * (y * 2 * 1920 + x * 2); o[y * w + x] = .3 * I.rgb[k] + .59 * I.rgb[k + 1] + .11 * I.rgb[k + 2]; } return o; };
  const d = await h.eyes.match({ L: g(im.left), R: g(im.right), w, h: H, d0: 2, D: 56 });
  for (const k of [0, 1]) { const c = Object.assign(document.createElement('canvas'), { width: w, height: H, className: 'dbg' }), x = c.getContext('2d'), I = x.createImageData(w, H); for (let i = 0; i < w * H; i++) { const s = 4 * (Math.floor(i / w) * 2 * 1920 + (i % w) * 2); if (k) { const t = Math.min(1, d[i] / 45); I.data.set(d[i] ? [255 * (1 - t), 120, 255 * t, 255] : [0, 0, 0, 255], 4 * i); } else I.data.set([im.left.rgb[s], im.left.rgb[s + 1], im.left.rgb[s + 2], 255], 4 * i); } x.putImageData(I, 0, 0); x.strokeStyle = 'red'; for (const m of marks) x.strokeRect(m.x - 5, m.y - 5, 10, 10); c.style.cssText = `position:fixed;left:0;top:${k * 50}%;height:50%;z-index:9`; document.body.append(c); }
}

/** Test only: which parts of the robot touch which parts of the room, collected while it works. Result in window.RUBS. */
export function rubs(h) {
  const { mj, model, data } = h.plant, R = window.RUBS = {}, body = g => mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY.value, model.geom_bodyid[g]) || 'room', geom = g => mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM.value, g) || `${body(g)}#${g}`;
  const mine = new Set(); for (let b = 1; b < model.nbody; b++) { const n = mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY.value, b) || ''; if (/link|hand|wrist|AGV|LZ/i.test(n)) mine.add(b); }
  clearInterval(window.RUBT); window.RUBT = setInterval(() => { const all = data.contact; for (let i = 0; i < data.ncon; i++) { const c = all.get(i), [a, b] = [c.geom1, c.geom2], A = mine.has(model.geom_bodyid[a]), B = mine.has(model.geom_bodyid[b]); c.delete?.(); if (A === B) continue; const k = A ? `${body(a)} x ${geom(b)}` : `${body(b)} x ${geom(a)}`; if (/Wheel.*floor|floor.*Wheel/i.test(k)) continue; (R[k] ??= { n: 0, from: +h.robot.time.toFixed(1), at: h.robot.base() }).n++; R[k].to = +h.robot.time.toFixed(1); } all.delete?.(); }, 100);
}
