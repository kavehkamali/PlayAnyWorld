import { BODY } from './grasp.js';
import { HEAD, PICTURE } from './optics.js';
import { outline, box } from './flat.js';
import { spots } from './marks.js';
const grey = (im, x0, y0, w, h, s = 1) => { const o = new Float32Array(w * h), W = im.w; for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) { let v = 0; for (let j = 0; j < s; j++) for (let i = 0; i < s; i++) { const X = Math.min(W - 1, Math.max(0, x0 + x * s + i)), Y = Math.min(im.h - 1, y0 + y * s + j), k = 4 * (Y * W + X); v += .3 * im.rgb[k] + .59 * im.rgb[k + 1] + .11 * im.rgb[k + 2]; } o[y * w + x] = v / (s * s); } return o; };
const median = a => { a.sort((x, y) => x - y); return a[a.length >> 1]; };
/** Circle through points seen from above: [x, y, radius]. */
const circle = E => { const n = E.length, mx = E.reduce((s, p) => s + p[0], 0) / n, my = E.reduce((s, p) => s + p[1], 0) / n; let a = 0, b = 0, c = 0, d = 0, e = 0; for (const p of E) { const x = p[0] - mx, y = p[1] - my, q = x * x + y * y; a += x * x; b += x * y; c += y * y; d += x * q; e += y * q; } const D = 2 * (a * c - b * b); if (Math.abs(D) < 1e-12) return null; const u = (d * c - e * b) / D, v = (a * e - b * d) / D; return [mx + u, my + v, Math.sqrt(u * u + v * v + (a + c) / n)]; };
const pct = (a, q) => a[Math.min(a.length - 1, Math.floor(a.length * q))];

const polygon = p => Math.abs(p.reduce((s, a, i) => { const b = p[(i + 1) % p.length]; return s + a[0] * b[1] - a[1] * b[0]; }, 0)) / 2;
const convex = P => { P = P.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]); const half = L => { const h = []; for (const p of L) { while (h.length > 1 && (h.at(-1)[0] - h.at(-2)[0]) * (p[1] - h.at(-2)[1]) - (h.at(-1)[1] - h.at(-2)[1]) * (p[0] - h.at(-2)[0]) <= 0) h.pop(); h.push(p); } h.pop(); return h; }; return [...half(P), ...half(P.reverse())]; };

/** Pictures in, measurements out. `cameras.take(name)` returns pixels only; poses come from the robot's own joint readings. */
const ARM = .45; // length of the forearm with the hand, m: anything farther from a thing cannot get in the way of taking it
export class Eyes {
  constructor(cameras, body, makeWorker) { this.cameras = cameras; this.body = body; this.workers = Array.from({ length: 4 }, makeWorker); this.jobs = new Map(); this.n = 0; for (const w of this.workers) w.onmessage = e => { this.jobs.get(e.data.id)(e.data.out); this.jobs.delete(e.data.id); }; this.last = null; }
  /** Compare two pictures. Work is shared between workers as overlapping bands of rows. */
  async match({ L, R, w, h, d0, D }) {
    const k = this.workers.length, lap = 24, one = Math.ceil(h / k), out = new Float32Array(w * h);
    await Promise.all(this.workers.map(async (W, i) => { const y0 = i * one, y1 = Math.min(h, y0 + one), a = Math.max(0, y0 - lap), b = Math.min(h, y1 + lap), l = L.slice(a * w, b * w), r = R.slice(a * w, b * w), id = ++this.n; const d = await new Promise(done => { this.jobs.set(id, done); W.postMessage({ id, L: l, R: r, w, h: b - a, d0, D }, [l.buffer, r.buffer]); }); out.set(d.subarray((y0 - a) * w, (y1 - a) * w), y0 * w); }));
    return out;
  }
  /** Pose of the left head lens according to joint angles and wheel counting. */
  lens() { const b = this.body, i = b.id('mjOBJ_CAMERA', 'head'), R = Array.from(b.me.cam_xmat.subarray(9 * i, 9 * i + 9)), p = Array.from(b.me.cam_xpos.subarray(3 * i, 3 * i + 3)); return { R, p: p.map((v, k) => v - R[3 * k] * HEAD.gap / 2) }; }
  async look(name) { const b = this.body; let pose = null; const im = await this.cameras.take(name, name === 'head' ? () => { b.feel(); pose = { ...this.lens(), travel: b.travel, self: this.self(), tight: this.tight(), base: b.base(), rolled: { ...b.rolled }, odo: { ...b.odo } }; } : null); if (pose) this.last = { im, pose }; return im.jpeg; }
  /** Places covered by the robot's own arms and whatever it holds. */
  /** The robot's own hands and forearms as close-fitting spheres: cloth in a hand is not part of the robot. */
  tight() { const b = this.body, o = [], q = Object.fromEntries(Object.keys(b.m).filter(n => n.includes('_hand_')).map(n => [n, b.m[n].pos])); for (const s of ['left', 'right']) { const h = b.handPose(s); for (const e of b.spheres(s, q)) o.push([...[0, 1, 2].map(i => h.p[i] + h.R[3 * i] * e.p[0] + h.R[3 * i + 1] * e.p[1] + h.R[3 * i + 2] * e.p[2]), e.r + .008]); } const M = b.model, d = b.me; // the arms part by part, from the robot's plan
    this.parts ??= [...Array(M.ngeom).keys()].filter(g => /^(left|right)_(shoulder|elbow|wrist_roll|wrist_pitch)/.test(b.mj.mj_id2name(M, b.mj.mjtObj.mjOBJ_BODY.value, M.geom_bodyid[g]) || ''));
    for (const g of this.parts) { const t = M.geom_type[g], S = [0, 1, 2].map(k => M.geom_size[3 * g + k]), H = t === 2 ? [S[0], S[0], S[0]] : t === 3 || t === 5 ? [S[0], S[0], S[1] + (t === 3 ? S[0] : 0)] : S, a = H.indexOf(Math.max(...H)), r = Math.max(...H.filter((_, k) => k !== a)), n = Math.max(1, Math.ceil((H[a] - r) / (r / 2))); for (let k = -n; k <= n; k++) o.push([...[0, 1, 2].map(c => d.geom_xpos[3 * g + c] + d.geom_xmat[9 * g + 3 * c + a] * Math.max(0, H[a] - r) * k / n), r + BODY.shell]); }
    return o; }
  self() { const b = this.body, o = []; for (const n of ['elbow_link', 'wrist_roll_link', 'wrist_yaw_link', 'hand_palm_link', 'hand_index_0_link', 'hand_middle_1_link', 'hand_thumb_1_link']) for (const s of ['left', 'right']) { const i = b.id('mjOBJ_BODY', `${s}_${n}`); o.push([...b.me.xpos.subarray(3 * i, 3 * i + 3), .13]); } for (const s of ['left', 'right']) if (b.hold[s]) { const h = b.handPose(s).p; o.push([...h, .17], [h[0], h[1], h[2] - .1, .15]); } return o; }
  point(pose, u, v, d) { const Z = HEAD.f * HEAD.gap / d, X = (u + .5 - HEAD.w / 2) / HEAD.f * Z, Y = -(v + .5 - HEAD.h / 2) / HEAD.f * Z, R = pose.R, p = pose.p; return [p[0] + R[0] * X + R[1] * Y - R[2] * Z, p[1] + R[3] * X + R[4] * Y - R[5] * Z, p[2] + R[6] * X + R[7] * Y - R[8] * Z]; }
  /** Where a measured point should appear in a head picture taken from this pose, in picture pixels. */
  pixel(p, pose = this.lens()) { const R = pose.R, d = p.map((v, k) => v - pose.p[k]), X = R[0] * d[0] + R[3] * d[1] + R[6] * d[2], Y = R[1] * d[0] + R[4] * d[1] + R[7] * d[2], Z = -(R[2] * d[0] + R[5] * d[1] + R[8] * d[2]); if (Z < .1) return null; const x = (HEAD.f * X / Z + HEAD.w / 2) * PICTURE.head[0] / HEAD.w, y = (HEAD.h / 2 - HEAD.f * Y / Z) * PICTURE.head[1] / HEAD.h; return x > 8 && y > 8 && x < PICTURE.head[0] - 8 && y < PICTURE.head[1] - 8 ? [x, y] : null; }
  /** Points of the whole latest head picture, for the floor map; .upright holds those on upright surfaces. */
  async cloud() {
    const { im, pose } = this.last, s = 2, w = HEAD.w / s, h = HEAD.h / s, L = grey(im.left, 0, 0, w, h, s), d = await this.match({ L, R: grey(im.right, 0, 0, w, h, s), w, h, d0: 2, D: 56 }), P = [], V = [];
    for (let y = 4; y < h - 4; y += 2) for (let x = 60; x < w - 4; x += 2) { const v = d[y * w + x]; if (v < 3.5) continue; const p = this.point(pose, x * s + .5, y * s + .5, v * s); if (Math.hypot(p[0] - pose.p[0], p[1] - pose.p[1]) < .3 || pose.self.some(q => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) < q[3])) continue; P.push(p[0], p[1], p[2]);
      const u = d[Math.min(h - 1, y + 7) * w + x]; if (u > 3.5) { const q = this.point(pose, x * s + .5, Math.min(h - 1, y + 7) * s + .5, u * s), run = Math.hypot(p[0] - q[0], p[1] - q[1]), rise = p[2] - q[2]; if (rise > .01 && run < .5 * rise) V.push(p[0], p[1], p[2]); } }
    // distinct spots to recognise the place by, except on the robot itself
    const F = spots(L, w, h, d, HEAD.f / s * HEAD.gap), Q = [], keep = []; for (let i = 0; i < F.disp.length; i++) { const p = this.point(pose, F.uv[2 * i] * s + .5, F.uv[2 * i + 1] * s + .5, F.disp[i] * s), far = Math.hypot(p[0] - pose.p[0], p[1] - pose.p[1]); if (far < .35 || far > 5 || pose.self.some(q => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) < q[3])) continue; Q.push(...p); keep.push(i); }
    P.spots = { P: Q, eye: [pose.p[0], pose.p[1]], desc: Uint32Array.from(keep.flatMap(i => [...F.desc.subarray(8 * i, 8 * i + 8)])) };
    // does the picture look through the space above this spot, or is something there? null when that space is not in the picture
    P.moves = []; P.through = (x, y) => {
      for (const { o, c } of P.moves.slice().reverse()) { const u = x - o.x - c.x, v = y - o.y - c.y, k = Math.cos(c.yaw), e = Math.sin(c.yaw); x = o.x + u * k + v * e; y = o.y - u * e + v * k; }
      let seen = 0; for (const z of [.25, .45, .62, .72, .85, 1]) { const q = this.pixel([x, y, z], pose); if (!q) continue; const v = d[Math.round(q[1]) * w + Math.round(q[0])]; if (!v) continue; const far = Math.hypot(...this.point(pose, q[0] * s + .5, q[1] * s + .5, v * s).map((t, i) => t - pose.p[i])), own = Math.hypot(x - pose.p[0], y - pose.p[1], z - pose.p[2]); if (far < own + .06) return false; seen++; }
      return seen > 3 ? true : null; };
    // the same for one place in space: true when the picture shows something farther away in that direction
    P.beyond = (x, y, z) => { const q = this.pixel([x, y, z], pose); if (!q) return false; const v = d[Math.round(q[1]) * w + Math.round(q[0])]; if (!v) return false; const far = Math.hypot(...this.point(pose, q[0] * s + .5, q[1] * s + .5, v * s).map((t, i) => t - pose.p[i])); return far > Math.hypot(x - pose.p[0], y - pose.p[1], z - pose.p[2]) + .08; };
    P.upright = V; return P;
  }
  /** Points in space around a pixel of the latest head picture, from the two lenses. */
  async patch(px, py, self = 'self', h = 460) {
    if (!this.last) throw Error('No head picture yet. Call look with the head camera first.'); if (this.body.travel - this.last.pose.travel > .02) throw Error('The robot moved since that picture. Call look again first.');
    const [pw, ph] = PICTURE.head; if (!(px >= 0 && px < pw && py >= 0 && py < ph)) throw Error(`Pixel is outside the ${pw}x${ph} picture.`);
    const { im, pose } = this.last, w = 640, u0 = Math.round(Math.min(HEAD.w - w, Math.max(0, px * 2 - w / 2))), v0 = Math.round(Math.min(HEAD.h - h, Math.max(0, py * 2 - h / 2)));
    // extra columns on the left let shifted pixels stay inside the strip
    const pad = 110, W = w + pad, [d, coarse] = await Promise.all([this.match({ L: grey(im.left, u0 - pad, v0, W, h), R: grey(im.right, u0 - pad, v0, W, h), w: W, h, d0: 9, D: 98 }), this.match({ L: grey(im.left, u0 - pad, v0, W / 2, h / 2, 2), R: grey(im.right, u0 - pad, v0, W / 2, h / 2, 2), w: W / 2, h: h / 2, d0: 4, D: 50 })]);
    // plain surfaces show no fine detail: fill them from a comparison at half size
    for (let y = 0; y < h; y++) for (let x = 0; x < W; x++) if (!d[y * W + x]) d[y * W + x] = 2 * coarse[(y >> 1) * (W >> 1) + (x >> 1)];
    const sx = px * 2 - u0 + pad, sy = py * 2 - v0, near = []; for (let y = -4; y <= 4; y++) for (let x = -4; x <= 4; x++) { const X = sx + x, Y = sy + y; if (X >= 0 && X < W && Y >= 0 && Y < h && d[Y * W + X]) near.push(d[Y * W + X]); }
    if (near.length < 12) throw Error('The two lenses cannot agree on a distance there. Choose a pixel with visible detail or an edge, or move closer.');
    const at = (x, y) => { const v = d[y * W + x]; return v ? this.point(pose, u0 - pad + x, v0 + y, v) : null; }, mid = median(near), seed = this.point(pose, u0 - pad + sx, v0 + sy, mid);
    const dist = Math.hypot(...seed.map((v, i) => v - pose.p[i])), P = new Array(W * h);
    for (let y = 0; y < h; y++) for (let x = pad; x < W; x++) { const p = at(x, y); if (p && !pose[self].some(q => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) < q[3])) P[y * W + x] = p; }
    return { im, pose, w, h, u0, v0, pad, W, sx, sy, seed, dist, P };
  }
  /** Cloth at a pixel: the stretch of similar colour around it, as a soft surface without a shape of its own, and what stands around it. tone: colour to look for near the pixel. */
  async soft(px, py, tone) { const grips = ['left', 'right'].filter(s => this.body.hold[s]?.soft).map(s => this.body.handPose(s).p), held = grips.length > 0;
    const { im, pose, h, u0, v0, pad, W, sx, sy, dist, P } = await this.patch(px, py, held ? 'tight' : 'self'), rgb = im.left.rgb, tint = (x, y) => { const o = 4 * ((v0 + y) * HEAD.w + u0 - pad + x), t = rgb[o] + rgb[o + 1] + rgb[o + 2] + 30; return [rgb[o] / t, rgb[o + 1] / t]; }, off = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]), r3 = v => +v.toFixed(3);
    if (held) for (let i = 0; i < P.length; i++) if (P[i] && !grips.some(g => Math.hypot(P[i][0] - g[0], P[i][1] - g[1], P[i][2] - g[2]) < g[2] - BODY.clear)) P[i] = null; // cloth that hangs freely ends above the floor, so nothing of it is farther from the hand than the floor is
    const mean = (x, y) => { const c = [0, 0]; let n = 0; for (let i = -3; i <= 3; i++) for (let j = -3; j <= 3; j++) if (x + i >= pad && x + i < W && y + j >= 0 && y + j < h) { const t = tint(x + i, y + j); c[0] += t[0]; c[1] += t[1]; n++; } return n ? c.map(v => v / n) : [9, 9]; };
    let at = [sx, sy], own = tone ?? mean(sx, sy); // after moving, the same colour close to the pixel is the same cloth
    let front = 1e9; if (held) { const near = []; for (let y = -56; y <= 56; y += 4) for (let x = -56; x <= 56; x += 4) { const X = sx + x, Y = sy + y, p = X >= pad && X < W && Y >= 0 && Y < h && P[Y * W + X]; if (p && off(mean(X, Y), own) < .045) near.push(Math.hypot(p[0] - pose.p[0], p[1] - pose.p[1], p[2] - pose.p[2])); } if (near.length < 6) throw Error('No held cloth is seen there. Choose a pixel on the hanging cloth.'); near.sort((a, b) => a - b); front = pct(near, .2) + BODY.clear; } // at a thin corner the two lenses may agree on what lies behind it
    let best = 9; const cand = []; for (let r = 0; r <= (tone ? 60 : held ? 28 : 12); r += 4) for (let k = 0; k < Math.max(1, r * 2); k += 4) { const a = k / Math.max(1, r * 2) * 2 * Math.PI, x = Math.round(sx + r * Math.cos(a)), y = Math.round(sy + r * Math.sin(a)); if (x < pad || y < 0 || x >= W || y >= h || !P[y * W + x] || Math.hypot(...P[y * W + x].map((v, i) => v - pose.p[i])) > front) continue; const e = off(mean(x, y), own) + .0006 * r; cand.push([e, x, y]); if (e < best) best = e; }
    if (best > .07) throw Error('No cloth of that colour is seen there.'); cand.sort((a, b) => a[0] - b[0]); const seen = new Uint8Array(W * h); let mine = [], p0 = null;
    for (const [e, x0, y0] of cand) { if (e > .07 || mine.length >= 60) break; if (seen[y0 * W + x0]) continue; at = [x0, y0]; p0 = P[y0 * W + x0]; mine = []; const q = [at]; // specks of that colour are not the cloth
    while (q.length) { const [x, y] = q.pop(), i = y * W + x; if (seen[i]) continue; seen[i] = 1; const a = P[i]; mine.push(a); for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1], [2, 0], [-2, 0], [0, 2], [0, -2]]) { const X = x + dx, Y = y + dy; if (X < pad || Y < 0 || X >= W || Y >= h || seen[Y * W + X]) continue; const b = P[Y * W + X]; if (b && Math.hypot(b[0] - p0[0], b[1] - p0[1]) < .2 && Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) < .02 + .02 * dist && off(tint(X, Y), own) < .045) q.push([X, Y]); } } }
    if (mine.length < 60) throw Error('Too little cloth is seen at that pixel. Choose one in the middle of the cloth.'); const low = pct(mine.map(p => p[2]).sort((a, b) => a - b), .05);
    return { kind: 'cloth', distance: r3(dist), point: p0.map(r3), tone: own, points: this.skin(mine), around: this.around(P, new Set(mine), low - .012, p0[2]) };
  }
  /** Colour of measured cloth as it looks in the latest picture: light and shade change it while it is moved. */
  toneOf(points) {
    const { im, pose } = this.last, rgb = im.left.rgb, k = HEAD.w / PICTURE.head[0], c = points.map(p => this.pixel(p, pose)).filter(Boolean).map(([x, y]) => { const o = 4 * (Math.round(y * k) * HEAD.w + Math.round(x * k)), t = rgb[o] + rgb[o + 1] + rgb[o + 2] + 30; return [rgb[o] / t, rgb[o + 1] / t]; }).filter(c => c[0] >= 0);
    return [0, 1].map(i => median(c.map(v => v[i])));
  }
  /** The whole piece of cloth that some measured points belong to, in the latest head picture: its points in space, where it is in the picture, and the sharp points of its outline (true corners, and tips of folds), found by how little cloth lies around a point of its edge. */
  async whole(points) {
    const { im, pose } = this.last, G = 2, k = HEAD.w / PICTURE.head[0] / G, rgb = im.left.rgb, away = p => Math.hypot(p[0] - pose.p[0], p[1] - pose.p[1], p[2] - pose.p[2]), q = points.map(p => [this.pixel(p, pose), away(p)]).filter(c => c[0]).map(([c, d]) => [Math.round(c[0] * k), Math.round(c[1] * k), d]); if (q.length < 40) return { points, tips: [], span: null };
    const lo = i => Math.min(...q.map(c => c[i])), hi = i => Math.max(...q.map(c => c[i])), Z = median(q.map(c => c[2])), r = Math.round(HEAD.f * 5 * BODY.tip / Z / G), T = await this.patch((lo(0) + hi(0)) / 2 / k, (lo(1) + hi(1)) / 2 / k, 'tight', 720), x0 = Math.ceil(T.u0 / G), y0 = Math.ceil(T.v0 / G), w = T.w / G - 1, h = T.h / G - 1, W = HEAD.w / G, H = HEAD.h / G, like = new Uint8Array(w * h), sum = new Int32Array((w + 1) * h), m = new Uint8Array(w * h);
    const depth = (x, y) => { const X = (x + x0) * G - T.u0 + T.pad, Y = (y + y0) * G - T.v0, p = X >= T.pad && X < T.W && Y >= 0 && Y < T.h && T.P[Y * T.W + X]; return p ? away(p) : 0; };
    const kind = (x, y) => { let a = 0, b = 0, c = 0; for (let i = -1; i <= 1; i++) for (let j = -1; j <= 1; j++) { const o = 4 * ((y + y0 + j) * G * HEAD.w + (x + x0 + i) * G); a += rgb[o]; b += rgb[o + 1]; c += rgb[o] + rgb[o + 1] + rgb[o + 2]; } return Math.round(a / (c + 270) / .02) * 4096 + Math.round(b / (c + 270) / .02) * 64 + Math.round(Math.log2(c + 270) * 3); }, inside = (x, y) => x + x0 > 0 && y + y0 > 0 && x + x0 < W - 1 && y + y0 < H - 1;
    // where its own arm or hand stands in the line of sight, the picture shows that and not the cloth: known from the plan and the joints, also where it is too close for the lenses
    const arm = new Float32Array(w * h).fill(9); for (const b of pose.tight) { const c = this.pixel(b, pose), d = away(b); if (!c || d <= b[3]) continue; const X = c[0] * k - x0, Y = c[1] * k - y0, e = HEAD.f / G * b[3] / Math.sqrt(d * d - b[3] * b[3]) * d / Math.max(.05, -(pose.R[2] * (b[0] - pose.p[0]) + pose.R[5] * (b[1] - pose.p[1]) + pose.R[8] * (b[2] - pose.p[2]))); for (let y = Math.max(0, Math.ceil(Y - e)); y <= Math.min(h - 1, Y + e); y++) { const l = Math.sqrt(Math.max(0, e * e - (y - Y) ** 2)); for (let x = Math.max(0, Math.ceil(X - l)); x <= Math.min(w - 1, X + l); x++) if (d < arm[y * w + x]) arm[y * w + x] = d; } }
    const far = new Float32Array(w * h); for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) if (inside(x, y)) { const d = depth(x, y); far[y * w + x] = d > arm[y * w + x] ? 0 : d; }
    // cloth in the air ends with a jump in distance: from the points already known, take everything that joins them without one, whatever its colour
    const next = []; for (const [X, Y, d] of q) { const x = X - x0, y = Y - y0, i = y * w + x; if (x < 0 || y < 0 || x >= w || y >= h || like[i] || !far[i] || Math.abs(far[i] - d) > .02) continue; like[i] = 2; next.push([x, y]); }
    while (next.length) { const [x, y] = next.pop(), d = far[y * w + x]; for (const [a, b] of [[1, 0], [-1, 0], [0, 1], [0, -1], [3, 0], [-3, 0], [0, 3], [0, -3]]) { const X = x + a, Y = y + b, i = Y * w + X; if (X < 0 || Y < 0 || X >= w || Y >= h || like[i] || !far[i] || Math.abs(far[i] - d) > .012 * (Math.abs(a + b) > 1 ? 1.5 : 1)) continue; like[i] = 2; next.push([X, Y]); } }
    // the lenses blur the rim, so there its colours decide: those found well inside, whatever the pattern
    const seen = new Map(); let all = 0; for (let y = 5; y < h - 5; y++) for (let x = 5; x < w - 5; x++) { if ([[0, 0], [5, 0], [-5, 0], [0, 5], [0, -5]].some(([i, j]) => like[(y + j) * w + x + i] !== 2)) continue; const c = kind(x, y); seen.set(c, (seen.get(c) || 0) + 1); all++; }
    const own = new Set([...seen].filter(([, n]) => n > .002 * all).map(([c]) => c));
    for (let y = 2; y < h - 2; y++) for (let x = 2; x < w - 2; x++) { const i = y * w + x; let n = 0; if (like[i] !== 2) for (let a = -2; a <= 2; a++) for (let b = -2; b <= 2; b++) if (like[i + a * w + b] === 2) n++; if ((like[i] === 2 || n > 8 && !far[i] && arm[i] > 8) && own.has(kind(x, y))) m[i] = 1; }
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) sum[y * (w + 1) + x + 1] = sum[y * (w + 1) + x] + m[y * w + x];
    const hands = ['left', 'right'].filter(o => this.body.hold[o]).map(o => { const g = this.body.handPose(o).p, c = this.pixel(g, pose); return c && [c[0] * k - x0, c[1] * k - y0, HEAD.f * 6 * BODY.tip / away(g) / G]; }).filter(Boolean), found = [];
    for (let y = 3; y < h - 3; y++) for (let x = 3; x < w - 3; x++) { if (!m[y * w + x] || (m[y * w + x - 1] && m[y * w + x + 1] && m[(y - 1) * w + x] && m[(y + 1) * w + x]) || hands.some(s => Math.hypot(s[0] - x, s[1] - y) < s[2] + r / 2)) continue; let n = 0, full = 0; for (let j = -r; j <= r; j++) { const e = Math.floor(Math.sqrt(r * r - j * j)), o = (y + j) * (w + 1); if (y + j >= 0 && y + j < h) n += sum[o + Math.min(w, x + e + 1)] - sum[o + Math.max(0, x - e)]; full += 2 * e + 1; } if (n > .06 * full && n < .35 * full) found.push({ x, y, v: n / full }); }
    found.sort((a, b) => a.v - b.v); const out = []; for (const f of found) if (out.length < 6 && !out.some(o => Math.hypot(o.x - f.x, o.y - f.y) < 1.2 * r)) out.push(f); const all3 = []; for (let y = 0; y < h; y += 2) for (let x = 0; x < w; x += 2) if (m[y * w + x]) { const X = (x + x0) * G - T.u0 + T.pad, Y = (y + y0) * G - T.v0, p = T.P[Y * T.W + X]; if (p && like[y * w + x] === 2) all3.push(p); }
    this.mask = { m, w, h }; let a = w, b = h, c = 0, d = 0; for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) if (m[y * w + x]) { if (x < a) a = x; if (x > c) c = x; if (y < b) b = y; if (y > d) d = y; } return { points: all3.length > points.length / 2 ? all3 : points, span: [a + x0, b + y0, c + x0, d + y0].map(v => v / k), tips: out.map(f => ({ x: Math.round((f.x + x0) / k), y: Math.round((f.y + y0) / k), sharp: +f.v.toFixed(2) })) };
  }
  /** The part of the latest head picture that shows these points, at the full sharpness of the camera, with rulers in picture pixels. */
  closeup(points, marks = [], span = null, ring = []) {
    const { im, pose } = this.last, kx = HEAD.w / PICTURE.head[0], q = points.map(p => this.pixel(p, pose)).filter(Boolean); if (q.length < 20 || typeof document === 'undefined') return null; if (span) q.push([span[0], span[1]], [span[2], span[3]]);
    const lo = k => Math.min(...q.map(c => c[k])), hi = k => Math.max(...q.map(c => c[k])), x0 = Math.max(0, Math.floor(lo(0) - 36)), y0 = Math.max(0, Math.floor(lo(1) - 36)), x1 = Math.min(PICTURE.head[0], Math.ceil(hi(0) + 36)), y1 = Math.min(PICTURE.head[1], Math.ceil(hi(1) + 36)), w = (x1 - x0) * kx | 0, h = (y1 - y0) * kx | 0, U = x0 * kx | 0, V = y0 * kx | 0;
    const cut = new ImageData(w, h); for (let y = 0; y < h; y++) cut.data.set(im.left.rgb.subarray(4 * ((V + y) * HEAD.w + U), 4 * ((V + y) * HEAD.w + U + w)), 4 * y * w); for (let i = 3; i < cut.data.length; i += 4) cut.data[i] = 255;
    const a = Object.assign(document.createElement('canvas'), { width: w, height: h }); a.getContext('2d').putImageData(cut, 0, 0); const z = Math.min(4, 900 / Math.max(x1 - x0, y1 - y0)), c = Object.assign(document.createElement('canvas'), { width: Math.round((x1 - x0) * z), height: Math.round((y1 - y0) * z) }), g = c.getContext('2d'); g.drawImage(a, 0, 0, c.width, c.height);
    g.font = '13px sans-serif'; g.fillStyle = '#ffee55'; g.strokeStyle = '#ffee5540'; g.lineWidth = 1; for (let x = Math.ceil(x0 / 20) * 20; x < x1; x += 20) { const X = (x - x0) * z; g.beginPath(); g.moveTo(X, 0); g.lineTo(X, c.height); g.stroke(); g.fillText(x, X + 2, 12); } for (let y = Math.ceil(y0 / 20) * 20; y < y1; y += 20) { const Y = (y - y0) * z; g.beginPath(); g.moveTo(0, Y); g.lineTo(c.width, Y); g.stroke(); g.fillText(y, 2, Y - 2); }
    g.fillStyle = '#4fe3ff'; for (const p of ring) { const e = this.pixel(p, pose); if (e) { g.beginPath(); g.arc((e[0] - x0) * z, (e[1] - y0) * z, 1.6, 0, 7); g.fill(); } }
    g.font = 'bold 18px sans-serif'; g.lineWidth = 2; marks.forEach((o, i) => { const X = (o.x - x0) * z, Y = (o.y - y0) * z, side = X < c.width / 2 ? -1 : 1; g.strokeStyle = g.fillStyle = '#ff5ad2'; g.beginPath(); g.arc(X, Y, 7, 0, 7); g.stroke(); g.fillText('ABCDEF'[i], X + side * 20 - 6, Y + 7); });
    return c.toDataURL('image/jpeg', .9);
  }
  /** Measure what is at a pixel of the latest head picture. */
  async locate(px, py) {
    const { im, pose, w, h, u0, v0, pad, W, sx, sy, seed, dist, P } = await this.patch(px, py), flat = new Uint8Array(W * h);
    for (let y = 0; y < h - 8; y++) for (let x = pad; x < W; x++) { const a = P[y * W + x], b = P[(y + 8) * W + x]; if (a && b) { const run = Math.hypot(a[0] - b[0], a[1] - b[1]); if (run > .004 && run < .08 && Math.abs(a[2] - b[2]) < .22 * run + .001) flat[y * W + x] = 1; } }
    // level surfaces around the pixel, by height
    const level = (reach, lo, hi) => { const bin = new Map(); for (let i = 0; i < P.length; i++) { const p = P[i]; if (!flat[i] || p[2] < lo || p[2] > hi || Math.hypot(p[0] - seed[0], p[1] - seed[1]) > reach) continue; const k = Math.round(p[2] / .008); bin.set(k, (bin.get(k) || 0) + 1); } let best = null, n = 0; for (const [k, c] of bin) { const s = c + (bin.get(k - 1) || 0) + (bin.get(k + 1) || 0); if (s > n) { n = s; best = k; } } if (n < 150) return null; const z = []; for (let i = 0; i < P.length; i++) { const p = P[i]; if (flat[i] && Math.abs(p[2] - best * .008) < .012 && Math.hypot(p[0] - seed[0], p[1] - seed[1]) < reach) z.push(p[2]); } return median(z); };
    const r3 = v => +v.toFixed(3), base = { distance: r3(dist), point: seed.map(r3) }; let plane = level(.2, seed[2] - .4, seed[2] + .008), own = null;
    // a flat dish has a level of its own: see whether a wider level lies just beneath it
    if (plane !== null && seed[2] - plane < .01) own = level(.34, plane - .04, plane - .006);
    // inside a basin: keep off its walls and off what already lies in it, so that a thing let go of there does not catch on the edge
    const inner = (at, floor, rim) => {
      if (!(rim - floor > .06)) return at; const G = .02, key = (x, y) => Math.round((x - at[0]) / G) * 1000 + Math.round((y - at[1]) / G), low = new Map(), high = new Map();
      for (let i = 0; i < P.length; i += 2) { const p = P[i]; if (!p || Math.hypot(p[0] - at[0], p[1] - at[1]) > .4 || p[2] > rim + .3) continue; const m = p[2] > floor + .035 ? high : Math.abs(p[2] - floor) < .015 ? low : null; if (m) { const k = key(p[0], p[1]); m.set(k, (m.get(k) || 0) + 1); } }
      const walls = [...high].filter(([, n]) => n > 2).map(([k]) => { const x = Math.round(k / 1000); return [x, k - x * 1000]; }); let best = null, top = -9;
      for (const [k, n] of low) { if (n < 3) continue; const x = Math.round(k / 1000), y = k - x * 1000; let room = .13; for (const q of walls) room = Math.min(room, G * Math.hypot(q[0] - x, q[1] - y)); const v = room - .12 * G * Math.hypot(x, y); if (v > top) { top = v; best = [at[0] + x * G, at[1] + y * G]; } }
      return best ?? at;
    };
    const roomAt = (q, floor) => { const D = []; for (let i = 0; i < P.length; i += 2) { const p = P[i]; if (p && p[2] > floor + .035 && p[2] < floor + .5) { const d = Math.hypot(p[0] - q[0], p[1] - q[1]); if (d < .4) D.push(d); } } D.sort((a, b) => a - b); return D.length > 12 ? r3(D[8]) : .4; }; // free distance around a spot
    const surface = () => { const higher = level(.4, plane + .04, plane + .4) ?? plane, q = inner(seed, plane, higher); return { room: roomAt(q, plane), kind: 'surface', ...base, point: [r3(q[0]), r3(q[1]), r3(plane)], rim: r3(higher) }; };
    const vessel = () => { // a low spot with a raised rim all around it is the inside of a pan or bowl, not the worktop
      const ring = Array.from({ length: 16 }, () => []); for (const p of P) { if (!p || p[2] < plane + .025 || p[2] > plane + .2) continue; const x = p[0] - seed[0], y = p[1] - seed[1], l = Math.hypot(x, y); if (l < .16) ring[Math.floor((Math.atan2(y, x) / Math.PI + 1) * 7.9999)].push([...p, l]); }
      const full = ring.filter(q => q.length > 12); if (full.length < 13) return null; const top = median(full.map(q => pct(q.map(p => p[2]).sort((a, b) => a - b), .9)));
      let E = full.flatMap(q => q.filter(p => Math.abs(p[2] - top) < .012)), c = null; for (let k = 0; k < 4 && E.length > 40; k++) { c = circle(E); if (!c) return null; const near = E.filter(p => Math.abs(Math.hypot(p[0] - c[0], p[1] - c[1]) - c[2]) < (k < 2 ? .02 : .01)); if (near.length < .3 * E.length) return null; E = near; }
      if (!c || c[2] < .035 || c[2] > .15) return null; const wall = new Set(P.filter(p => p && p[2] > plane + .007 && p[2] < top + .015 && Math.hypot(p[0] - c[0], p[1] - c[1]) < c[2] + .01)), at = [r3(c[0]), r3(c[1])];
      return { kind: 'object', distance: r3(dist), center: at, width: r3(2 * c[2]), bottom_z: r3(plane), top_z: r3(top), hollow: { rim_radius: r3(c[2]), floor_z: r3(seed[2]), center: at }, points: this.skin([...wall, ...P.filter(p => p && Math.abs(p[2] - seed[2]) < .007 && Math.hypot(p[0] - c[0], p[1] - c[1]) < c[2])]), around: this.around(P, wall, plane, top) }; };
    const thin = () => { // flat things: outline from colour on the measured surface, height from the two lenses
      const base = own ?? plane, colour = p => { const c = this.pixel(p, pose); if (!c) return null; const x = Math.round(c[0] * 2), y = Math.round(c[1] * 2), q = y - v0 >= 0 && y - v0 < h && x - u0 + pad >= pad && x - u0 + pad < W ? P[(y - v0) * W + x - u0 + pad] : null; if (q === undefined ? pose.self.some(o => Math.hypot(p[0] - o[0], p[1] - o[1]) < o[3]) : q && q[2] > base + .04) return null; const o = 4 * (y * HEAD.w + x), D = im.left.rgb; return [0, 1, 2].map(k => (D[o + k] / 255) ** 2.2); };
      let lift = .004, B = null, high = base + .008; for (let k = 0; k < 2; k++) { const O = outline(colour, seed, base + lift); if (!O || O.strong < 5) return null; B = { ...O, ...box(O.points) }; { const key = (x, y) => Math.round(x / .003) * 100003 + Math.round(y / .003), I = new Set(); for (const p of O.points) for (const i of [-.003, 0, .003]) for (const j of [-.003, 0, .003]) I.add(key(p[0] + i, p[1] + j)); B.inside = p => I.has(key(p[0], p[1])); } const c = Math.cos(B.yaw), s = Math.sin(B.yaw), Z = []; for (const p of P) if (p && p[2] < base + .06 && Math.abs((p[0] - B.center[0]) * c + (p[1] - B.center[1]) * s) < B.length / 2 && Math.abs((p[1] - B.center[1]) * c - (p[0] - B.center[0]) * s) < B.across / 2) Z.push(p[2]); if (Z.length > 30) { Z.sort((a, b) => a - b); high = Math.max(base + .006, pct(Z, .93)); } if (high > base + .045) return null; lift = Math.min(.02, (high - base) * .6); }
      if (B.length > .4 || B.across > .32) return null; const round = B.length < 1.25 * B.across && B.length > .11 && B.area > .6 * B.length * B.across, r = q => +q.toFixed(3);
      return { kind: 'object', distance: r(dist), center: B.center.map(r), width: r(B.length > 1.3 * B.across ? B.across : (B.length + B.across) / 2), bottom_z: r(base), top_z: r(high), ...(B.length > 1.3 * B.across && B.length > .05 ? { long: { yaw: r(B.yaw), length: r(B.length), thick: r(B.across) } } : {}), ...(round ? { hollow: { rim_radius: r((B.length + B.across) / 4), floor_z: r(base + .008), center: B.center.map(r) } } : {}), points: this.skin(P.filter(p => p && p[2] > base && p[2] <= high && B.inside(p)), B.points.map(p => [...p, high])), around: this.around(P, new Set(P.filter(p => p && Math.hypot(p[0] - B.center[0], p[1] - B.center[1]) < B.length / 2 + .01 && p[2] < high + .012)), base, high) };
    };
    if (plane !== null && seed[2] - plane < .012) { const t = thin(); if (t) return t; }
    if (plane !== null && seed[2] - plane < .01 && own === null) return vessel() ?? surface();
    // grow the thing outward from the pixel, staying above its support
    const lift = plane === null ? -9 : own !== null ? (own + plane) / 2 : plane + .007, jump = .012 + .012 * dist, rgb = im.left.rgb, tint = (x, y) => { const o = 4 * ((v0 + y) * HEAD.w + u0 - pad + x), t = rgb[o] + rgb[o + 1] + rgb[o + 2] + 30; return [rgb[o] / t, rgb[o + 1] / t, t / 765]; };
    const grow = own => {
      const seen = new Uint8Array(W * h), q = [], T = []; for (let y = -3; y <= 3; y++) for (let x = -3; x <= 3; x++) q.push([sx + x, sy + y]);
      while (q.length && T.length < 90000) { const [x, y] = q.pop(), i = y * W + x; if (x < pad || y < 0 || x >= W || y >= h || seen[i]) continue; seen[i] = 1; const a = P[i]; if (!a || a[2] < lift || (!T.length && Math.hypot(a[0] - seed[0], a[1] - seed[1], a[2] - seed[2]) > .04)) continue; if (own) { const c = tint(x, y); if (Math.hypot(c[0] - own[0], c[1] - own[1]) > own[3] || Math.abs(c[2] - own[2]) > .45) continue; } T.push(a); for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) { const X = x + dx, Y = y + dy; if (X < pad || Y < 0 || X >= W || Y >= h) continue; const b = P[Y * W + X]; if (b && !seen[Y * W + X] && Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) < jump) q.push([X, Y]); } }
      if (T.length < 40) return null;
      const cx = T.reduce((s, p) => s + p[0], 0) / T.length - pose.p[0], cy = T.reduce((s, p) => s + p[1], 0) / T.length - pose.p[1], n = Math.hypot(cx, cy), ex = cx / n, ey = cy / n, side = [], deep = [], tall = [];
      for (const p of T) { const X = p[0] - pose.p[0], Y = p[1] - pose.p[1]; side.push(-X * ey + Y * ex); deep.push(X * ex + Y * ey); tall.push(p[2]); } for (const a of [side, deep, tall]) a.sort((x, y) => x - y);
      const l = pct(side, .015), r = pct(side, .985); return { T, ex, ey, deep, l, r, width: Math.max(.008, r - l - .5 * dist / HEAD.f * 4), top: pct(tall, .985) };
    };
    let G = plane === null ? null : grow(null); const huge = g => !g || g.width > .4;
    if (own !== null) { if (!G || G.width > .34 || G.width < .06 || pct(G.deep, .97) - pct(G.deep, .04) > .36) return surface(); plane = own; }
    if (plane !== null && huge(G)) { // it touches or hides walls behind it: separate it by its colour
      const c = [0, 0, 0]; for (let y = -3; y <= 3; y++) for (let x = -3; x <= 3; x++) tint(Math.min(W - 1, Math.max(0, sx + x)), Math.min(h - 1, Math.max(0, sy + y))).forEach((v, k) => { c[k] += v / 49; });
      for (const near of [.06, .035, .02]) { G = grow([...c, near]); if (!huge(G) && G.width < .25) break; G = null; }
    }
    if (huge(G)) { // perhaps the wall of a basin or a frame: say which level lies at its foot, so that things can be put there
      const foot = plane !== null ? plane : level(.3, seed[2] - .4, seed[2] + .008), low = []; if (foot !== null) for (let i = 0; i < P.length; i += 3) { const p = P[i]; if (flat[i] && Math.abs(p[2] - foot) < .014 && Math.hypot(p[0] - seed[0], p[1] - seed[1]) < .22) low.push(p); }
      const higher = (low.length > 60 ? level(.4, foot + .04, foot + .4) : null) ?? foot, q = low.length > 60 ? inner([median(low.map(p => p[0])), median(low.map(p => p[1]))], foot, higher) : null; return { kind: 'part of something large or fixed', ...base, ...(q ? { foot: { point: [r3(q[0]), r3(q[1]), r3(foot)], rim: r3(higher), room: roomAt(q, foot) } } : {}) };
    }
    const { T, ex, ey, deep, l, r, width, top } = G;
    if (top - plane < .035 && plane !== null) { const t = thin(); if (t) return t; }
    const front = pct(deep, .04), back = pct(deep, .97), half = Math.max(width / 2, Math.min((back - front) / 2, width)), s = (l + r) / 2, f = front + half;
    return { kind: 'object', distance: r3(dist), center: [r3(pose.p[0] + ex * f - ey * s), r3(pose.p[1] + ey * f + ex * s)], width: r3(width), bottom_z: r3(plane), top_z: r3(top), ...this.shape(T, plane, top), points: this.skin(T), around: this.around(P, new Set(T), plane, top) };
  }
  /** The seen surface of a thing, one height for every 3 mm; spare points fill in where the lenses gave none. */
  skin(P, spare = []) {
    const C = new Map(), key = p => Math.round(p[0] / .003) * 100003 + Math.round(p[1] / .003); for (const p of P) { const k = key(p), c = C.get(k); c ? c.push(p) : C.set(k, [p]); }
    const out = [...C.values()].map(c => { c.sort((a, b) => a[2] - b[2]); return c[Math.floor(.8 * (c.length - 1))]; }); for (const p of spare) if (!C.has(key(p))) out.push(p); return out;
  }
  /** Other things standing close by, as points on an 8 mm raster, so the hand can keep clear of them. */
  around(P, own, plane, top) {
    let x0 = 0, y0 = 0; for (const p of own) { x0 += p[0] / own.size; y0 += p[1] / own.size; } const G = 125, mine = new Set(), out = new Map(), key = (x, y, z) => `${Math.round(x * G)},${Math.round(y * G)},${Math.round(z * G)}`;
    for (const p of own) for (const i of [-1, 0, 1]) for (const j of [-1, 0, 1]) mine.add(`${Math.round(p[0] * G) + i},${Math.round(p[1] * G) + j}`);
    for (const p of P) { if (!p || p[2] < plane + .012 || p[2] > top + ARM || Math.hypot(p[0] - x0, p[1] - y0) > ARM || mine.has(`${Math.round(p[0] * G)},${Math.round(p[1] * G)}`)) continue; const k = key(...p), o = out.get(k); o ? o[3]++ : out.set(k, [...p, 1]); }
    return [...out.values()].filter(p => p[3] > 3).map(p => p.slice(0, 3));
  }
  /** Direction and size of the footprint, and whether the middle is lower than the edge (a dish or bowl). */
  shape(T, plane, top) {
    const n = T.length, mx = T.reduce((s, p) => s + p[0], 0) / n, my = T.reduce((s, p) => s + p[1], 0) / n; let a = 0, b = 0, c = 0; for (const p of T) { const x = p[0] - mx, y = p[1] - my; a += x * x; b += x * y; c += y * y; }
    const yaw = .5 * Math.atan2(2 * b, a - c), C = Math.cos(yaw), S = Math.sin(yaw), u = T.map(p => (p[0] - mx) * C + (p[1] - my) * S).sort((x, y) => x - y), v = T.map(p => -(p[0] - mx) * S + (p[1] - my) * C).sort((x, y) => x - y), length = pct(u, .985) - pct(u, .015), across = pct(v, .985) - pct(v, .015), r3 = q => +q.toFixed(3), o = {};
    if (length > 1.3 * across && length > .05) o.long = { yaw: r3(yaw), length: r3(length), thick: r3(across) };
    const uc = (pct(u, .985) + pct(u, .015)) / 2, vc = (pct(v, .985) + pct(v, .015)) / 2, mid = T.filter(p => Math.hypot((p[0] - mx) * C + (p[1] - my) * S - uc, -(p[0] - mx) * S + (p[1] - my) * C - vc) < .28 * length).map(p => p[2]);
    if (length > .07 && length < 1.5 * across && mid.length > 20 && median(mid) < plane + .6 * (top - plane)) o.hollow = { rim_radius: r3((length + across) / 4), floor_z: r3(median(mid)), center: [r3(mx + uc * C - vc * S), r3(my + uc * S + vc * C)] };
    if (o.hollow) { // a rim is level: the middle value of the heights all around it is far surer than the single highest points
      const [x0, y0] = o.hollow.center, R = o.hollow.rim_radius, part = Array.from({ length: 16 }, () => []); for (const p of T) { const x = p[0] - x0, y = p[1] - y0; if (Math.hypot(x, y) > .72 * R) part[Math.floor((Math.atan2(y, x) / Math.PI + 1) * 7.9999)].push(p[2]); }
      const high = part.filter(q => q.length > 7).map(q => pct(q.sort((x, y) => x - y), .85)); if (high.length > 5) o.top_z = r3(Math.min(top, median(high))); }
    return o;
  }
  /** Outline of a cloth lying at a pixel: grows over similar colour, then drops the outline onto the measured surface height. */
  async cloth(px, py) {
    if (!this.last) throw Error('No head picture yet. Call look with the head camera first.'); const { im, pose } = this.last, s = 4, w = HEAD.w / s, h = HEAD.h / s, C = new Float32Array(3 * w * h), src = im.left;
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) { let r = 0, g = 0, b = 0; for (let j = 0; j < s; j += 1) for (let i = 0; i < s; i += 1) { const k = 4 * ((y * s + j) * src.w + x * s + i); r += (src.rgb[k] / 255) ** 2.2; g += (src.rgb[k + 1] / 255) ** 2.2; b += (src.rgb[k + 2] / 255) ** 2.2; } const t = r + g + b + 1e-4, k = 3 * (y * w + x); C[k] = r / t; C[k + 1] = g / t; C[k + 2] = t / (s * s); }
    const sx = Math.round(px * 2 / s), sy = Math.round(py * 2 / s), m = [0, 1, 2].map(c => { const a = []; for (let y = -3; y <= 3; y++) for (let x = -3; x <= 3; x++) { const X = sx + x, Y = sy + y; if (X >= 0 && Y >= 0 && X < w && Y < h) a.push(C[3 * (Y * w + X) + c]); } return median(a); });
    const like = (i, j) => { const a = 3 * i, b = 3 * j; return Math.hypot(C[a] - m[0], C[a + 1] - m[1]) < .034 && C[a + 2] > .16 * m[2] && C[a + 2] < 4 * m[2] && Math.hypot(C[a] - C[b], C[a + 1] - C[b + 1]) < .014; };
    const seen = new Uint8Array(w * h), q = [sy * w + sx], In = []; seen[q[0]] = 1; while (q.length && In.length < 60000) { const i = q.pop(), x = i % w, y = i / w | 0; In.push(i); for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) { const X = x + dx, Y = y + dy, j = Y * w + X; if (X < 0 || Y < 0 || X >= w || Y >= h || seen[j] || !like(j, i)) continue; seen[j] = 1; q.push(j); } }
    if (In.length < 60) throw Error('That spot is too small or patterned to outline. Choose a pixel in the middle of the cloth.'); if (In.length >= 60000) throw Error('No clear edge around that pixel.');
    // height: the middle of a plain cloth gives the lenses nothing to compare, so also try spots near its edge
    const mx = In.reduce((t, i) => t + i % w, 0) / In.length, my = In.reduce((t, i) => t + (i / w | 0), 0) / In.length, rim = convex(In.map(i => [i % w, i / w | 0])), tries = [[px, py], ...rim.filter((_, i) => i % Math.ceil(rim.length / 7) === 0).map(p => [(mx + (p[0] - mx) * .86) * s / 2, (my + (p[1] - my) * .86) * s / 2])], found = [];
    for (const [u, v] of tries) { try { const a = await this.locate(u, v); found.push([a.kind === 'object' ? a.bottom_z : a.point[2], a.top_z ?? a.point[2]]); if (found.length === 3) break; } catch { /* next spot */ } } if (!found.length) throw Error('Could not measure how high that cloth lies. Move closer.');
    const z = median(found.map(f => f[0])), top_z = Math.max(...found.map(f => f[1]));
    const drop = i => { const u = (i % w + .5) * s, v = ((i / w | 0) + .5) * s, X = (u - HEAD.w / 2) / HEAD.f, Y = -(v - HEAD.h / 2) / HEAD.f, R = pose.R, d = [R[0] * X + R[1] * Y - R[2], R[3] * X + R[4] * Y - R[5], R[6] * X + R[7] * Y - R[8]], t = (z - pose.p[2]) / d[2]; return [pose.p[0] + d[0] * t, pose.p[1] + d[1] * t, Math.abs(d[2]) * t]; };
    const pts = In.map(drop), hull = convex(pts), area = polygon(hull); let four = hull.slice(); while (four.length > 4) { let b = 0, low = 1e9; for (let i = 0; i < four.length; i++) { const l = polygon([four.at(i - 1), four[i], four[(i + 1) % four.length]]); if (l < low) { low = l; b = i; } } four.splice(b, 1); }
    const r3 = v => +v.toFixed(3), c = [0, 1].map(k => hull.reduce((t, p) => t + p[k], 0) / hull.length), side = i => Math.hypot(four[i][0] - four[(i + 1) % 4][0], four[i][1] - four[(i + 1) % 4][1]);
    return { kind: 'cloth', center: c.map(r3), surface_z: r3(z), top_z, corners: four.map(p => [r3(p[0]), r3(p[1])]), sides: four.map((_, i) => r3(side(i))), area: r3(area), squareness: +(polygon(four) / Math.max(1e-6, side(0) * side(1))).toFixed(2) };
  }
}
