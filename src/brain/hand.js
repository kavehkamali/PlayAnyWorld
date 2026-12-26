import { clamp, solve } from './math.js';
/** Finger angles for pinching cloth between index finger and thumb, computed from the robot's own model and joint limits. */
const LEVEL = .2; // the flattest the palm may lie, so that the knuckles stay off the table
export const JOINTS = ['index_0', 'index_1', 'thumb_0', 'thumb_1', 'thumb_2'], NAMES = JOINTS;
/** Fingertip spheres in the hand frame for finger angles v, from the robot model. */
function tips(r, side, v) {
  const { mj, model, ghost, J } = r; ghost.qpos.set(r.me.qpos); NAMES.forEach((f, i) => { ghost.qpos[J[`${side}_hand_${f}_joint`].q] = v[i]; }); mj.mj_kinematics(model, ghost); const h = r.handPose(side, ghost);
  return ['index_1', 'thumb_2'].map(f => { const b = model.jnt_bodyid[r.id('mjOBJ_JOINT', `${side}_hand_${f}_joint`)]; let best = null, far = -1; for (let g = 0; g < model.ngeom; g++) if (model.geom_bodyid[g] === b && model.geom_type[g] === mj.mjtGeom.mjGEOM_CAPSULE.value) for (const e of [-1, 1]) { const p = [0, 1, 2].map(i => ghost.geom_xpos[3 * g + i] + e * model.geom_size[3 * g + 1] * ghost.geom_xmat[9 * g + 3 * i + 2]), d = Math.hypot(...p.map((x, i) => x - ghost.xpos[3 * b + i])); if (d > far) { far = d; best = [p, model.geom_size[3 * g]]; } } const [p, R] = best, q = p.map((x, i) => x - h.p[i]); return { p: [0, 1, 2].map(i => h.R[i] * q[0] + h.R[3 + i] * q[1] + h.R[6 + i] * q[2]), radius: R }; });
}

/**
 * For a range of openings: finger angles that hold both fingertips level, `gap` apart along the fingers, as far below the palm as they go, always meeting at the same place.
 * Solved on the robot's own model, so another hand needs no new table. Returns { rows: [{ gap, deep, v, lever }], ahead, side, radius }.
 */
export function openings(r, side) {
  const m = side === 'right' ? 1 : -1, c = Math.cos(LEVEL), s = Math.sin(LEVEL), u = [c, -m * s, 0], down = [s, m * c, 0], dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], lim = NAMES.map(f => { const j = r.J[`${side}_hand_${f}_joint`]; return [j.lo + .02, j.hi - .02]; });
  const read = v => { const [I, T] = tips(r, side, v), g = I.p.map((x, i) => x - T.p[i]), o = I.p.map((x, i) => (x + T.p[i]) / 2); return { g: [dot(g, u), dot(g, down), g[2]], ahead: dot(o, u), deep: dot(o, down), side: o[2], R: I.radius }; };
  const settle = (v, gap, ahead, n) => { // damped least squares: a step that makes it worse is taken back
    const err = w => { const q = read(w); return [q.g[0] - gap, q.g[1], q.g[2], .03 * (q.deep - .1), ahead === null ? 0 : .6 * (q.ahead - ahead), ...w.map((x, i) => 2e-4 * (x - (lim[i][0] + lim[i][1]) / 2))]; }, sq = e => e.reduce((t, x) => t + x * x, 0); let e = err(v), mu = 1e-5;
    for (let k = 0; k < n && mu < 1; k++) { const J = v.map((_, i) => { const w = [...v], h = v[i] + 1e-4 > lim[i][1] ? -1e-4 : 1e-4; w[i] += h; return err(w).map((x, k) => (x - e[k]) / h); }), g = J.map(a => -a.reduce((t, x, k) => t + x * e[k], 0)), free = v.map((x, i) => !((x <= lim[i][0] && g[i] < 0) || (x >= lim[i][1] && g[i] > 0)));
      const A = J.map((a, i) => J.map((b, j) => i === j ? (free[i] ? a.reduce((t, x) => t + x * x, mu) : 1) : free[i] && free[j] ? a.reduce((t, x, k) => t + x * b[k], 0) : 0)), d = solve(A, g.map((x, i) => free[i] ? x : 0)), w = v.map((x, i) => clamp(x + d[i], ...lim[i])), f = err(w); if (sq(f) < sq(e)) { v = w; e = f; mu = Math.max(1e-9, mu / 4); } else mu *= 5; } return v; };
  const R = tips(r, side, lim.map(l => l[0]))[0].radius, cost = v => { const q = read(v); return 30 * Math.hypot(q.g[0] - 2 * R, q.g[1], q.g[2]) - .1 * q.deep; }; let v = null; for (const a of [.2, .5, .8]) for (const b of [.3, .7]) { const w = settle(lim.map(([x, y], i) => x + (y - x) * (i === 2 ? a : b)), 2 * R, null, 200); if (!v || cost(w) < cost(v)) v = w; } const ahead = read(v).ahead, rows = []; for (let g = 2 * R; g < .1; g += .004) { v = settle(v, g, ahead, 60); const q = read(v); if (Math.hypot(q.g[0] - g, q.g[1], q.g[2]) > .0015) break; // how the opening changes per joint: the levers that turn a force between the tips into motor torques
    const lever = v.map((_, i) => { const w = [...v]; w[i] += 1e-4; return (read(w).g[0] - q.g[0]) / 1e-4; }); rows.push({ gap: g, deep: q.deep, v, lever }); } return { rows, ahead, side: read(v).side, radius: R };
}
