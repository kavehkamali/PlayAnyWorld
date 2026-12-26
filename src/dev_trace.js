// Test only: drives a list of poses and compares the believed pose with the true one. Never imported by the app.
export async function trace(list) {
  const H = window.homebot, R = H.robot, T = H.tools, out = window.TR = [], true_ = () => { const b = H.plant.body('AGV_link'); return { x: b.p[0], y: b.p[1], yaw: Math.atan2(b.R[3], b.R[0]) }; };
  const o = true_(), c = Math.cos(o.yaw), s = Math.sin(o.yaw), err = () => { const a = true_(), b = R.base(), u = a.x - o.x, v = a.y - o.y, w = a.yaw - o.yaw - b.yaw; return [c * u + s * v - b.x, c * v - s * u - b.y, Math.atan2(Math.sin(w), Math.cos(w)), b]; };
  await T.run('scan_room', {}); let n = 0, f = 0;
  const tick = setInterval(() => { const [x, y, w, b] = err(); out.push(`${R.time.toFixed(1)} at ${b.x.toFixed(2)},${b.y.toFixed(2)},${b.yaw.toFixed(2)} off ${(100 * Math.hypot(x, y)).toFixed(1)}cm ${(57.3 * w).toFixed(1)}deg wheels ${R.wheel.map(v => v.toFixed(1))}` + (T.fits?.length > f ? ' FIT ' + JSON.stringify(T.fits.slice(f)) : '')); f = T.fits?.length || 0; }, 400);
  for (const [x, y, w] of list) { const t = R.time; out.push(`--- ${++n} to ${x},${y},${w}`); try { await T.travel(R.driveReady(x, y, w)); } catch (e) { out.push('ERR ' + e.message); } const e = err(); out.push(`=== ${(R.time - t).toFixed(1)} s, off ${(100 * Math.hypot(e[0], e[1])).toFixed(1)} cm ${(57.3 * e[2]).toFixed(1)} deg`); }
  clearInterval(tick); out.push('END'); return out;
}
