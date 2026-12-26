import { wrap } from './math.js';
const C = .025, N = 480, O = N / 2; // 12 x 12 m around the start point
const TURN = .385;                  // room needed around the middle to turn on the spot
const NECK = .3;                   // room needed around the middle to pass straight through a narrow place
const HX = .275, HY = .262;         // base half length and width with a small margin
/** Floor map built only from distances measured in head camera pictures. 0 unseen, 1 free floor, 2 low obstacle, 3 tall obstacle. */
export class FloorMap {
  constructor() { this.clear(); }
  clear() { this.g = new Uint8Array(N * N); this.high = new Uint8Array(N * N); this.doubt = new Uint8Array(N * N); this.views = 0; this.load = false; this.version = 0; this.known = this.tree = null; }
  cell(x, y) { const i = Math.round(x / C) + O, j = Math.round(y / C) + O; return i < 0 || j < 0 || i >= N || j >= N ? -1 : j * N + i; }
  /** Merge one picture's points [x,y,z,...]; cells seen again take the newest value. */
  add(P, gentle = false) {
    const free = new Map(), low = new Map(), tall = new Map(), arm = new Map(), up = (m, k) => m.set(k, (m.get(k) || 0) + 1);
    for (let i = 0; i < P.length; i += 3) { const k = this.cell(P[i], P[i + 1]), z = P[i + 2]; if (k < 0) continue; if (z > 1.08 && z < 1.7) up(arm, k); if (z < .035) { if (z > -.05) up(free, k); } else if (z < .2) up(low, k); else if (z < 1.6) up(tall, k); }
    const may = k => !gentle || !this.g[k]; // gentle: unsure of the exact place, so only fill in what was never seen
    // floor seen beneath a seat or a table top does not make that spot free
    const over = k => { const n = tall.get(k) || 0; return n > 3 && n > .2 * (free.get(k) || 0); };
    // and what stands there is only gone when the picture looks right through that place
    const gone = k => this.g[k] !== 3 || !P.through || P.through(((k % N) - O) * C, (((k / N) | 0) - O) * C) === true;
    for (const [k, n] of free) if (n > 1 && may(k) && !over(k) && gone(k)) { this.g[k] = 1; this.doubt[k] = 0; }
    // furniture does not appear on floor that was seen free: believe that only when several pictures say so, one may show the robot's own hand
    const block = (k, v) => { if (this.g[k] !== 1 || ++this.doubt[k] > 2) this.g[k] = v; };
    for (const [k, n] of low) if (n > 3 && n > (free.get(k) || 0) && may(k)) block(k, 2);
    for (const [k, n] of tall) if (over(k) && may(k)) block(k, 3);
    for (const [k, n] of arm) if (n > 3) this.high[k] = Math.min(4, this.high[k] + 2);
    for (const k of free.keys()) if (this.high[k] && !arm.has(k)) this.high[k]--; // not there any more: let it fade
    this.views++; this.version++;
  }
  /** Best small shift that makes a new picture's points agree with the map: { x, y, yaw } around `o`, or null when unsure. */
  fit(P, o, rolled) {
    const pts = []; for (let i = 0; i < P.length; i += 3) { const z = P[i + 2], dx = P[i] - o.x, dy = P[i + 1] - o.y; if (Math.hypot(dx, dy) > 3.2) continue; const t = z < .035 ? (z > -.05 ? 0 : -1) : z < 1.6 && (z < .7 || z > 1.0) ? 1 : -1; if (t >= 0) pts.push([dx, dy, t]); }
    const pick = (t, n) => { const a = pts.filter(p => p[2] === t), k = Math.max(1, Math.floor(a.length / n)); return a.filter((_, i) => i % k === 0); }, use = [...pick(1, 1400), ...pick(0, 900)]; if (use.length < 600) return null;
for (let a = -.35; a < .4; a += .07) for (let d = .3; d < .95; d += C) if (this.solid(this.cell(o.x + d * Math.cos(o.yaw + a), o.y + d * Math.sin(o.yaw + a)))) return null; // furniture fills the view, too little to recognise the room by
    const score = (x, y, a) => { const c = Math.cos(a), s = Math.sin(a); let v = 0, n = 0; for (const [u, w, t] of use) { const k = this.cell(o.x + x + u * c - w * s, o.y + y + u * s + w * c), g = k < 0 ? 0 : this.g[k]; if (!g) continue; n++; v += (g > 1) === (t === 1) ? 1 : -1; } return n < use.length * .3 ? -1 : v / n; };
    // wheel counting is trusted in proportion to how little the robot rolled and turned since the last match
    const sp = .006 + .02 * rolled.d, sa = .006 + .012 * rolled.d + .012 * rolled.w, full = (x, y, a) => { const v = score(x, y, a); return v < 0 ? -9 : v - .012 * ((x * x + y * y) / (sp * sp) + a * a / (sa * sa)); };
    const zero = full(0, 0, 0); let b = { x: 0, y: 0, yaw: 0, v: zero };
    for (const [r, st, ra, da] of [[2.4 * sp, .8 * sp, 2.5 * sa, .25 * sa], [.6 * sp, .3 * sp, .25 * sa, .08 * sa], [.2 * sp, .1 * sp, .08 * sa, .03 * sa]]) { const m = { ...b }; for (let a = -ra; a <= ra + 1e-9; a += da) for (let x = -r; x <= r + 1e-9; x += st) for (let y = -r; y <= r + 1e-9; y += st) { const v = full(m.x + x, m.y + y, m.yaw + a); if (v > b.v + 1e-6) b = { x: m.x + x, y: m.y + y, yaw: m.yaw + a, v }; } }
    if (score(b.x, b.y, b.yaw) < .72 && (Math.hypot(b.x, b.y) > .02 || Math.abs(b.yaw) > .03)) return null; // a big correction needs a clear match
    return b.v > .3 && b.v > zero + .002 ? b : null;
  }
  /** Mark the floor under the robot as free: it is standing there. */
  stand(b) { this.each(b, 0, k => { if (this.g[k] !== 1) { this.g[k] = 1; this.version++; } }); }
  each(b, grow, f) { const c = Math.cos(b.yaw), s = Math.sin(b.yaw), a = HX + grow, w = HY + grow; for (let u = -a; u <= a; u += C * .7) for (let v = -w; v <= w; v += C * .7) { const k = this.cell(b.x + u * c - v * s, b.y + u * s + v * c); if (k >= 0) f(k, u, v); } }
  /** An obstacle cell with obstacle neighbours; lone cells are measurement noise. */
  solid(k) { let n = 0; for (const d of [1, -1, N, -N, N + 1, N - 1, -N + 1, -N - 1]) if (this.g[k + d] > 1) n++; return n >= 4; }
  /** Something was felt here by an arm: treat it as a tall thing. */
  mark(x, y) { const k = this.cell(x, y); if (k < 0) return; for (let v = -2; v <= 2; v++) for (let u = -2; u <= 2; u++) this.g[k + v * N + u] = 3; this.version++; }
  /** Base footprint clear of obstacles and mostly seen. */
  fits(b, grow = 0) { let bad = 0, unseen = 0, n = 0; const seen = new Set(); this.each(b, grow, k => { if (seen.has(k)) return; seen.add(k); n++; const g = this.g[k]; if (g > 1 && this.solid(k)) bad++; else if (!g) unseen++; }); return bad <= 2 && unseen < n * .3; }
  /** Is there something at arm height around this spot? Matters only while the hands hold things out in front. */
  walled(x, y) { let n = 0; const k = this.cell(x, y); if (k < 0) return false; for (const d of [0, 1, -1, N, -N]) if (this.high[k + d]) n++; return n >= 2; }
  /** For every cell: distance to the nearest obstacle, to the nearest thing at arm height, and how many cells before it were never seen. Worked out once per map change. */
  field() {
    if (this.known?.version === this.version) return this.known; const d = C * Math.SQRT2, far = () => new Float32Array(N * N).fill(2), D = far(), H = far(), U = new Int32Array(N * N), E = far();
    for (let y = 1; y < N - 1; y++) for (let x = 1; x < N - 1; x++) { const k = y * N + x; if (this.g[k] > 1 && this.solid(k)) D[k] = 0; if (this.high[k] && (this.high[k + 1] > 0) + (this.high[k - 1] > 0) + (this.high[k + N] > 0) + (this.high[k - N] > 0) > 1) H[k] = 0; U[k] = (this.g[k] ? 0 : 1) + U[k - 1] + U[k - N] - U[k - N - 1]; }
    // patches never seen, larger than the odd missing cell: plain walls show up only like this
    for (let y = 4; y < N - 4; y++) for (let x = 4; x < N - 4; x++) { const k = y * N + x; if (U[k + 3 * N + 3] - U[k + 3 * N - 4] - U[k - 4 * N + 3] + U[k - 4 * N - 4] > 44) E[k] = 0; }
    for (const F of [D, H, E]) { for (let k = N + 1; k < N * N - N; k++) { const v = Math.min(F[k - 1] + C, F[k - N] + C, F[k - N - 1] + d, F[k - N + 1] + d); if (v < F[k]) F[k] = v; } for (let k = N * N - N - 1; k > N; k--) { const v = Math.min(F[k + 1] + C, F[k + N] + C, F[k + N + 1] + d, F[k + N - 1] + d); if (v < F[k]) F[k] = v; } }
    return this.known = { version: this.version, D, H, U, E };
  }
  /** Room around a spot, in metres to the nearest obstacle; 0 where the floor was mostly never seen. */
  room(x, y) {
    const F = this.field(), i = Math.round(x / C) + O, j = Math.round(y / C) + O, r = 11; if (i <= r || j <= r || i >= N - r - 1 || j >= N - r - 1) return 0; const at = (u, v) => F.U[(j + v) * N + i + u];
    return at(r, r) - at(-r - 1, r) - at(r, -r - 1) + at(-r - 1, -r - 1) > .3 * (2 * r + 1) ** 2 ? 0 : Math.min(F.D[j * N + i], F.E[j * N + i] + .06);
  }
  level(x, y) { return this.room(x, y) > TURN; }
  /** Wide enough to roll through, though maybe not to turn. */
  passable(x, y) { return this.room(x, y) > NECK && (!this.load || this.field().H[this.cell(x, y)] > .4); }
  /** Comfortable to turn on the spot, even when the place is known only to a few centimetres. */
  spin(x, y) { return this.room(x, y) > .41 && this.turnable(x, y); }
  /** Straight back from b to the first place good for turning, at most 0.9 m; a tight one only when there is no better. */
  retreat(b) { let tight = null; for (let d = 0; d > -.9; d -= .05) { const q = { x: b.x + d * Math.cos(b.yaw), y: b.y + d * Math.sin(b.yaw), yaw: b.yaw, d }; if (this.spin(q.x, q.y)) return q; if (!tight && this.turnable(q.x, q.y)) tight = q; } if (tight) return tight;
    for (let d = .05; d < .7; d += .05) { const q = { x: b.x + d * Math.cos(b.yaw), y: b.y + d * Math.sin(b.yaw), yaw: b.yaw, d }; if (!this.fits(q)) break; if (this.turnable(q.x, q.y)) return q; } // nothing behind: perhaps ahead
    return null; }
  turnable(x, y) { return this.level(x, y) && (!this.load || this.field().H[this.cell(x, y)] > .46); }
  straight(a, b, yaw) { const n = Math.ceil(Math.hypot(b.x - a.x, b.y - a.y) / .04); for (let i = 1; i <= n; i++) if (!this.fits({ x: a.x + (b.x - a.x) * i / n, y: a.y + (b.y - a.y) * i / n, yaw })) return false; return true; }
  plan(from, to) {
    const near = Math.hypot(to.x - from.x, to.y - from.y); if (!this.fits(to)) return { ok: false, problem: 'That spot is blocked or was never seen by the camera. Choose visible free floor, or scan_room.' };
    const steps = []; if (near < .02) return { ok: true, steps };
    const along = (b, d) => ({ x: b.x + d * Math.cos(b.yaw), y: b.y + d * Math.sin(b.yaw), yaw: b.yaw });
    // same heading and straight ahead or behind
    const f = (to.x - from.x) * Math.cos(from.yaw) + (to.y - from.y) * Math.sin(from.yaw), l = -(to.x - from.x) * Math.sin(from.yaw) + (to.y - from.y) * Math.cos(from.yaw);
    if (Math.abs(l) < .012 && Math.abs(wrap(to.yaw - from.yaw)) < .1 && this.straight(from, to, from.yaw)) return { ok: true, steps: [{ x: to.x, y: to.y, reverse: f < 0 }] };
    let a = from, b = to;
    if (!this.spin(a.x, a.y)) { a = this.retreat(from); if (!a) return { ok: false, problem: 'No room to back out and turn. Try a small move first.' }; if (a.d) steps.push({ x: a.x, y: a.y, reverse: a.d < 0 }); }
    const last = !this.spin(b.x, b.y) && this.retreat(to)?.d < 0;
    if (!last && !this.turnable(b.x, b.y)) return { ok: false, problem: 'That spot cannot be entered with this heading.' };
    if (last) { b = this.retreat(to); if (!this.straight(b, to, to.yaw)) return { ok: false, problem: 'That spot cannot be entered with this heading.' }; }
    const path = this.route(a, b); if (!path) return { ok: false, problem: 'No known free path there. scan_room may reveal one.' };
    if (path.length) { // one smooth drive along the whole path, forwards or backwards, whichever needs less turning before and after
      const yaw = a.yaw ?? from.yaw, p0 = path[0], p1 = path[path.length - 1], q1 = path[path.length - 2] || a, h0 = Math.atan2(p0.y - a.y, p0.x - a.x), h1 = Math.atan2(p1.y - q1.y, p1.x - q1.x), cost = r => Math.abs(wrap(h0 + r - yaw)) + Math.abs(wrap(to.yaw - h1 - r)), reverse = cost(Math.PI) + .3 < cost(0);
      steps.push({ turn: wrap(h0 + (reverse ? Math.PI : 0)) }, { path: [{ x: a.x, y: a.y }, ...path], reverse });
    }
    if (last) steps.push({ turn: to.yaw }, { x: to.x, y: to.y });
    return { ok: true, steps };
  }
  /** Breadth-first search over turnable places on a 10 cm lattice, then straightened. */
  /** Cheapest ways from a to everywhere it can go. Floor close to furniture counts as longer, so that paths keep clear of it. */
  ways(a) {
    const T = this.tree; if (T && T.version === this.version && T.load === this.load && Math.hypot(T.a.x - a.x, T.a.y - a.y) < .01) return T;
    const S = .05, M = 240, n = M * M, cost = new Float64Array(n).fill(1e9), prev = new Int32Array(n).fill(-1), toll = new Float32Array(n), heap = [], px = i => a.x + ((i % M) - 120) * S, py = i => a.y + (((i / M) | 0) - 120) * S;
    const fee = i => { if (!toll[i]) { const x = px(i), y = py(i); toll[i] = this.passable(x, y) ? (this.turnable(x, y) ? 1 : 30) + 4 * Math.min(1, Math.max(0, (.49 - this.room(x, y)) / .09)) + (this.room(x, y) < .39 ? 12 : 0) : -1; } return toll[i]; };
    const push = (c, i) => { let k = heap.push([c, i]) - 1; while (k) { const p = (k - 1) >> 1; if (heap[p][0] <= heap[k][0]) break; [heap[p], heap[k]] = [heap[k], heap[p]]; k = p; } }, pop = () => { const top = heap[0], e = heap.pop(); if (heap.length) { heap[0] = e; let k = 0; for (;;) { let m = 2 * k + 1; if (m >= heap.length) break; if (m + 1 < heap.length && heap[m + 1][0] < heap[m][0]) m++; if (heap[k][0] <= heap[m][0]) break; [heap[m], heap[k]] = [heap[k], heap[m]]; k = m; } } return top; };
    const o = 120 * M + 120; cost[o] = 0; push(0, o);
    while (heap.length) { const [c, i] = pop(); if (c > cost[i]) continue; const x = i % M, y = (i / M) | 0; for (let u = -1; u < 2; u++) for (let v = -1; v < 2; v++) { if ((!u && !v) || x + u < 0 || y + v < 0 || x + u >= M || y + v >= M) continue; const k = i + v * M + u, f = fee(k); if (f < 0) continue; const e = c + S * Math.hypot(u, v) * f; if (e < cost[k] - 1e-6) { cost[k] = e; prev[k] = i; push(e, k); } } }
    return this.tree = { version: this.version, load: this.load, a: { x: a.x, y: a.y }, cost, prev, px, py, S, M };
  }
  route(a, b) {
    if (Math.hypot(a.x - b.x, a.y - b.y) < .03) return []; const T = this.ways(a), { S, M } = T; let end = -1, low = 1e9;
    for (let u = -1; u < 2; u++) for (let v = -1; v < 2; v++) { const x = Math.round((b.x - a.x) / S) + 120 + u, y = Math.round((b.y - a.y) / S) + 120 + v; if (x < 0 || y < 0 || x >= M || y >= M) continue; const i = y * M + x, c = T.cost[i] + Math.hypot(T.px(i) - b.x, T.py(i) - b.y); if (c < low) { low = c; end = i; } } if (low > 1e8) return null;
    const P = [{ x: b.x, y: b.y }]; for (let i = end; i >= 0; i = T.prev[i]) P.unshift({ x: T.px(i), y: T.py(i) });
    // pull it straight wherever that comes no closer to furniture than the path itself
    const R = P.map(p => this.room(p.x, p.y)), line = (i, j) => { const p = P[i], q = P[j], n = Math.ceil(Math.hypot(q.x - p.x, q.y - p.y) / .04), least = Math.max(NECK, Math.min(.46, ...R.slice(i, j + 1)) - .012); for (let k = 1; k < n; k++) { const x = p.x + (q.x - p.x) * k / n, y = p.y + (q.y - p.y) * k / n; if (!this.passable(x, y) || this.room(x, y) < least) return false; } return true; };
    const out = []; let i = 0; while (i < P.length - 1) { let j = P.length - 1; while (j > i + 1 && !line(i, j)) j--; out.push(P[j]); i = j; }
    // in narrow places the base itself, pointing along the way, has to fit
    let p = P[0]; for (const q of out) { const yaw = Math.atan2(q.y - p.y, q.x - p.x), n = Math.ceil(Math.hypot(q.x - p.x, q.y - p.y) / .04); for (let k = 0; k <= n; k++) { const x = p.x + (q.x - p.x) * k / n, y = p.y + (q.y - p.y) * k / n; if (!this.turnable(x, y) && !this.fits({ x, y, yaw }, .012)) return null; } p = q; }
    return out;
  }
  /** Where to stand so a hand can reach a point: near, square to the furniture, with elbow room and little driving. side: -1 right, 1 left, 0 both hands. */
  /** The closest reachable floor with room to turn around. */
  clearing(from) {
    const free = (x, y) => this.turnable(x, y) && [[.05, 0], [-.05, 0], [0, .05], [0, -.05]].every(([u, v]) => this.level(x + u, y + v)); if (free(from.x, from.y)) return null;
    for (let r = .1; r <= 1.2; r += .1) for (let k = 0; k < 16; k++) { const t = from.yaw + Math.PI + (k % 2 ? 1 : -1) * Math.ceil(k / 2) * Math.PI / 8, b = { x: from.x + r * Math.cos(t), y: from.y + r * Math.sin(t), yaw: from.yaw }; if (free(b.x, b.y) && this.plan(from, b).ok) return b; }
    return null;
  }
  /** The wanted pose, or the closest one that is free and can be reached. */
  nearest(from, to) {
    const b = this.closest(from, to); if (b || !this.load) return b; this.load = false; return this.closest(from, to); // held things may pass close to walls when there is no other way
  }
  closest(from, to) {
    if (this.fits(to) && this.plan(from, to).ok) return to; let n = 0;
    for (let r = .08; r <= 1.01; r += .08) for (let k = 0, m = Math.max(8, Math.round(r * 40)); k < m; k++) { const t = 2 * Math.PI * k / m, b = { x: to.x + r * Math.cos(t), y: to.y + r * Math.sin(t), yaw: to.yaw }; if (!this.turnable(b.x, b.y)) continue; if (this.plan(from, b).ok) return b; if (++n > 40) return null; }
    return null;
  }
  /** Free, reachable floor from where p can be seen better: near to it, facing it, away from the views already taken. */
  outlook(from, p, been = []) {
    // places beside the target where the robot might stand, but whose floor was never seen
    const maybe = []; for (let a = 0; a < 36; a++) for (const r of [.55, .64, .72]) { const t = a * Math.PI / 18, q = { x: p[0] - r * Math.cos(t), y: p[1] - r * Math.sin(t), yaw: t }; let bad = 0, blank = 0, n = 0; this.each(q, 0, k => { n++; if (this.g[k] > 1 && this.solid(k)) bad++; else if (!this.g[k]) blank++; }); if (bad < n * .08 && blank > n * .2) maybe.push(q); }
    const open = (a, b) => { const n = Math.ceil(Math.hypot(b.x - a.x, b.y - a.y) / .05); let hit = 0; for (let i = 3; i < n - 2; i++) { const k = this.cell(a.x + (b.x - a.x) * i / n, a.y + (b.y - a.y) * i / n); if (this.g[k] === 3 && this.solid(k)) hit++; } return hit < 2; };
    const all = [], T = this.turnable(from.x, from.y) ? this.ways(from) : null, walked = b => { if (!T) return 1.3 * Math.hypot(b.x - from.x, b.y - from.y); const i = Math.round((b.x - from.x) / T.S) + 120, j = Math.round((b.y - from.y) / T.S) + 120; return i < 0 || j < 0 || i >= T.M || j >= T.M ? 1e9 : T.cost[j * T.M + i]; };
    for (let r = .7; r <= 2.7; r += .15) for (let a = 0; a < 36; a++) {
      const t = a * Math.PI / 18, b = { x: p[0] - r * Math.cos(t), y: p[1] - r * Math.sin(t), yaw: wrap(t) }; if (been.some(q => Math.hypot(q.x - b.x, q.y - b.y) < .3) || !this.turnable(b.x, b.y)) continue; const walk = walked(b); if (walk > 1e8) continue;
      all.push({ ...b, score: 3 + r + .2 * walk }); let u = 0, v = 0; const see = maybe.filter(q => { const d = Math.hypot(q.x - b.x, q.y - b.y); return d > .55 && d < 2.3 && open(b, q); }); for (const q of see) { const d = Math.hypot(q.x - b.x, q.y - b.y); u += (q.x - b.x) / d; v += (q.y - b.y) / d; }
      if (see.length) { const yaw = Math.atan2(v, u), n = see.filter(q => Math.abs(wrap(Math.atan2(q.y - b.y, q.x - b.x) - yaw)) < .75).length; all.push({ ...b, yaw, score: .25 * walk - 1.6 * Math.min(1, n / 10) }); } }
    all.sort((a, b) => a.score - b.score); let n = 0; for (const b of all) { if (n++ > 60) break; if (this.plan(from, b).ok) return b; } return null;
  }
  spot(from, p, side, far = .62) { return this.stance(from, p, side, far, .018) ?? this.stance(from, p, side, far, 0); }
  /** Several different places to stand, the most comfortable first. */
  spots(from, p, side, far, many) { const a = this.stance(from, p, side, far, .018, many); return a.length ? a : this.stance(from, p, side, far, 0, many); }
  stance(from, p, side, far, margin, many = 0) {
    const all = [];
    for (let a = 0; a < 72; a++) for (const off of side ? [.17, .09, .01] : [0]) {
      const yaw = wrap(a * Math.PI / 36), c = Math.cos(yaw), s = Math.sin(yaw), l = side * off, wall = (b, u, v) => { const k = this.cell(b.x + u * c - v * s, b.y + u * s + v * c); return k >= 0 && this.g[k] > 1 && this.solid(k); };
      for (let r = .42; r <= far + .001; r += .02) { const b = { x: p[0] - r * c + l * s, y: p[1] - r * s - l * c, yaw }; if (!this.fits(b, margin)) continue; const air = Math.max(0, Math.min(.035, .67 - r)); b.x -= air * c; b.y -= air * s; // a little air in front, so that the base does not touch
        // equal room at both front corners means standing square to the furniture
        const room = v => { let d = 0; while (d < .3) { const k = this.cell(b.x + (HX + d) * c - v * s, b.y + (HX + d) * s + v * c); if (k < 0 || this.g[k] > 1 || !this.g[k]) break; d += C; } return d; };
        let tight = 0; for (const v of [-.42, -.34, .34, .42]) for (const u of [-.15, 0, .15]) if (wall(b, u, v)) tight++;
        all.push({ ...b, score: r + .8 * Math.abs(room(.22) - room(-.22)) + .03 * tight + .5 * (side ? .17 - off : 0) + .05 * Math.abs(wrap(yaw - from.yaw)) + .04 * Math.hypot(b.x - from.x, b.y - from.y) }); break; }
    }
    all.sort((a, b) => a.score - b.score); const failed = [], good = [];
    for (const b of all) { if (failed.length > 45) break; if (failed.some(q => Math.hypot(q.x - b.x, q.y - b.y) < .05 && Math.abs(wrap(q.yaw - b.yaw)) < .2)) continue; if (good.some(q => Math.hypot(q.x - b.x, q.y - b.y) < .1 && Math.abs(wrap(q.yaw - b.yaw)) < .3)) continue; if (this.plan(from, b).ok) { if (!many) return b; good.push(b); if (good.length >= many) break; } else failed.push(b); } return many ? good : null;
  }
  /** Small text picture of the map around the robot, for debugging and for Astra. */
  sketch(b, size = 6, step = .2) { const rows = []; for (let x = b.x + size / 2; x >= b.x - size / 2; x -= step) { let s = ''; for (let y = b.y + size / 2; y >= b.y - size / 2; y -= step) { if (Math.hypot(x - b.x, y - b.y) < step * .8) { s += 'R'; continue; } let o = 0, f = 0; for (let i = 0; i < 8; i++) for (let j = 0; j < 8; j++) { const k = this.cell(x + (i - 4) * C, y + (j - 4) * C); if (k < 0) continue; if (this.g[k] > 1) o++; else if (this.g[k]) f++; } s += o > 5 ? '#' : f > 12 ? '.' : ' '; } rows.push(s.trimEnd()); } return rows; }
}
