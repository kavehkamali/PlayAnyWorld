// The arm's own geometry, read once from the robot's plan and worked out in plain numbers: thousands of postures in a few milliseconds.
import { BODY } from '../grasp.js';
export const ARM = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist_roll', 'wrist_pitch', 'wrist_yaw'];
/** Columns of a posture: lift (both stages together), waist turn, waist bend, seven arm joints. */
export const names = side => ['LIFT', 'Yaw_Joint', 'torso_Joint', ...ARM.map(a => `${side}_${a}_joint`)];
export const pack = (side, q) => names(side).map(n => n === 'LIFT' ? q.LZ_mt_Joint + q.LZ_it_Joint : q[n]);
export const unpack = (side, v) => { const o = {}; names(side).forEach((n, i) => { if (n === 'LIFT') o.LZ_mt_Joint = o.LZ_it_Joint = v[i] / 2; else o[n] = v[i]; }); return o; };
const mat = q => { const [w, x, y, z] = q; return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]; };
export class Limb {
  constructor(arm, side) {
    const { mj, model: M } = arm, B = mj.mjtObj.mjOBJ_BODY.value, D = names(side), col = n => /^LZ_/.test(n) ? 0 : D.indexOf(n); this.side = side; this.links = []; this.balls = [];
    const path = []; for (let b = M.site_bodyid[arm.sites[side]]; b > 0; b = M.body_parentid[b]) path.unshift(b);
    path.forEach((b, i) => { const j = M.body_jntnum[b] ? M.body_jntadr[b] : -1, n = j >= 0 ? mj.mj_id2name(M, mj.mjtObj.mjOBJ_JOINT.value, j) : ''; this.links.push({ p: Array.from(M.body_pos.subarray(3 * b, 3 * b + 3)), E: mat(M.body_quat.subarray(4 * b, 4 * b + 4)), c: i && j >= 0 ? col(n) : -1, k: /^LZ_/.test(n) ? .5 : 1, slide: j >= 0 && M.jnt_type[j] === 2, axis: j >= 0 ? Array.from(M.jnt_axis.subarray(3 * j, 3 * j + 3)) : null });
      const name = mj.mj_id2name(M, B, b) || ''; if (/shoulder_pitch/.test(name)) this.trunk = i - 1; if (/shoulder_roll/.test(name)) this.upper = i; if (/elbow/.test(name)) this.elbow = i; if (/wrist_yaw/.test(name)) this.wrist = i; if (!/shoulder_roll|shoulder_yaw|elbow|wrist/.test(name)) return; // the shoulder itself hardly moves about
      for (let g = 0; g < M.ngeom; g++) { if (M.geom_bodyid[g] !== b) continue; const t = M.geom_type[g], S = [0, 1, 2].map(a => M.geom_size[3 * g + a]), H = t === 2 ? [S[0], S[0], S[0]] : t === 3 || t === 5 ? [S[0], S[0], S[1] + (t === 3 ? S[0] : 0)] : S, a = H.indexOf(Math.max(...H)), r = Math.max(...H.filter((_, q) => q !== a)), n = Math.max(0, Math.ceil((H[a] - r) / r)), E = mat(M.geom_quat.subarray(4 * g, 4 * g + 4)); for (let q = -n; q <= n; q++) { const u = n ? Math.max(0, H[a] - r) * q / n : 0; this.balls.push({ i, p: [0, 1, 2].map(c => M.geom_pos[3 * g + c] + E[3 * c + a] * u), r }); } } });
    const s = arm.sites[side]; this.tip = { p: Array.from(M.site_pos.subarray(3 * s, 3 * s + 3)), E: mat(M.site_quat.subarray(4 * s, 4 * s + 4)) }; this.last = this.links.length - 1; this.fixed = this.balls.length;
  }
  /** Where the robot stands, and how its hand is shaped and filled: balls in the hand's own frame. */
  stand(b, z, hand = []) { const c = Math.cos(b.yaw), s = Math.sin(b.yaw); this.root = { p: [b.x, b.y, z], R: [c, -s, 0, s, c, 0, 0, 0, 1] }; const E = this.tip.E; this.balls.length = this.fixed; for (const h of hand) this.balls.push({ i: this.last, p: this.tip.p.map((v, i) => v + E[3 * i] * h.p[0] + E[3 * i + 1] * h.p[1] + E[3 * i + 2] * h.p[2]), r: h.r }); return this; }
  /** Pose every link at posture v. Returns the hand { p, R }. */
  pose(v) {
    let P = this.root.p, R = this.root.R; const F = this.F = [], A = this.A = new Array(10).fill(null).map(() => []);
    this.links.forEach((l, n) => { if (n) { const p = l.p; P = [P[0] + R[0] * p[0] + R[1] * p[1] + R[2] * p[2], P[1] + R[3] * p[0] + R[4] * p[1] + R[5] * p[2], P[2] + R[6] * p[0] + R[7] * p[1] + R[8] * p[2]]; R = mul(R, l.E); }
      if (l.c >= 0) { const a = l.axis, w = [R[0] * a[0] + R[1] * a[1] + R[2] * a[2], R[3] * a[0] + R[4] * a[1] + R[5] * a[2], R[6] * a[0] + R[7] * a[1] + R[8] * a[2]], q = v[l.c] * l.k; A[l.c].push({ n, w, p: P, slide: l.slide, k: l.k }); if (l.slide) P = [P[0] + w[0] * q, P[1] + w[1] * q, P[2] + w[2] * q]; else { const c = Math.cos(q), s = Math.sin(q), t = 1 - c, [x, y, z] = a; R = mul(R, [t * x * x + c, t * x * y - s * z, t * x * z + s * y, t * x * y + s * z, t * y * y + c, t * y * z - s * x, t * x * z - s * y, t * y * z + s * x, t * z * z + c]); } }
      F.push({ P, R }); });
    const t = this.tip.p, f = F[this.last]; return this.hand = { p: [0, 1, 2].map(i => f.P[i] + f.R[3 * i] * t[0] + f.R[3 * i + 1] * t[1] + f.R[3 * i + 2] * t[2]), R: mul(f.R, this.tip.E) };
  }
  /** Balls given in space, as the trunk sees them at posture v. */
  bodyward(O, v) { this.pose(v); const { P, R: E } = this.F[this.trunk]; return O.map(o => { const u = o.p.map((x, i) => x - P[i]); return { r: o.r, p: [0, 1, 2].map(k => E[k] * u[0] + E[3 + k] * u[1] + E[6 + k] * u[2]) }; }); }
  ball(b) { const f = this.F[b.i], p = b.p; return [f.P[0] + f.R[0] * p[0] + f.R[1] * p[1] + f.R[2] * p[2], f.P[1] + f.R[3] * p[0] + f.R[4] * p[1] + f.R[5] * p[2], f.P[2] + f.R[6] * p[0] + f.R[7] * p[1] + f.R[8] * p[2]]; }
  /** How a point on link i moves with every column, along direction g. */
  along(x, i, g, out) { for (let c = 0; c < 10; c++) { let s = 0; for (const a of this.A[c]) { if (a.n > i) continue; const w = a.w; if (a.slide) s += a.k * (w[0] * g[0] + w[1] * g[1] + w[2] * g[2]); else { const u = x[0] - a.p[0], v = x[1] - a.p[1], z = x[2] - a.p[2]; s += a.k * ((w[1] * z - w[2] * v) * g[0] + (w[2] * u - w[0] * z) * g[1] + (w[0] * v - w[1] * u) * g[2]); } } out[c] = s; } return out; }
  spin(c) { const o = [0, 0, 0]; for (const a of this.A[c]) if (!a.slide) for (let i = 0; i < 3; i++) o[i] += a.k * a.w[i]; return o; }
}
export const mul = (A, B) => [A[0] * B[0] + A[1] * B[3] + A[2] * B[6], A[0] * B[1] + A[1] * B[4] + A[2] * B[7], A[0] * B[2] + A[1] * B[5] + A[2] * B[8], A[3] * B[0] + A[4] * B[3] + A[5] * B[6], A[3] * B[1] + A[4] * B[4] + A[5] * B[7], A[3] * B[2] + A[4] * B[5] + A[5] * B[8], A[6] * B[0] + A[7] * B[3] + A[8] * B[6], A[6] * B[1] + A[7] * B[4] + A[8] * B[7], A[6] * B[2] + A[7] * B[5] + A[8] * B[8]];
