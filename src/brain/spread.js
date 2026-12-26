// Opening a crumpled cloth on the table. Every round looks again and does the one thing that helps most, so a missed grip only costs a round.
// Input: camera points in the robot frame through look(), and the motors. Nothing else.
import { glide, grab, pinch, release, squeeze, fingertips, thickness, state, handsUp, tableHeight, takeCorner, drop } from './fold.js';
const DT = .02, SIDES = ['left', 'right'], WIDE = .056, LEVEL = .2, HOLD = .0165;
const sub = (a, b) => [a[0] - b[0], a[1] - b[1]], len = v => Math.hypot(v[0], v[1]), dist = (a, b) => len(sub(a, b)), unit = v => { const l = len(v) || 1; return [v[0] / l, v[1] / l]; }, mix = (a, b, k) => [a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k];
const S = (p, z, heading, gap = HOLD, time, tilt = LEVEL) => Object.assign([p[0], p[1], z, heading, tilt, gap, 0], { time });
/** The robot's own axes on the table: f metres ahead, l metres to the left. */
const place = (r, f, l) => { const b = r.base(), c = Math.cos(b.yaw), s = Math.sin(b.yaw); return [b.x + f * c - l * s, b.y + f * s + l * c]; };
const local = (r, p) => { const b = r.base(), c = Math.cos(b.yaw), s = Math.sin(b.yaw), x = p[0] - b.x, y = p[1] - b.y; return [x * c + y * s, -x * s + y * c]; };
const center = P => [P.reduce((t, p) => t + p[0], 0) / P.length, P.reduce((t, p) => t + p[1], 0) / P.length];

/** Is cloth in a raised hand? Away from the table empty fingers close to 13 mm at this command, and a flattened single layer still keeps them 19 mm apart. */
const holding = (r, s) => thickness(r, s) > .017;
/** Is cloth still in both hands? */
export const both = r => SIDES.every(s => holding(r, s));
/** How far the hands are held back from where they were sent, sideways: grows when the cloth between them is taut. */
export const strain = r => { const a = fingertips(r, 'left'), b = fingertips(r, 'right'), x = state(r, 'left'), y = state(r, 'right'); return dist(x, y) - dist(a, b); };

/** Move the hands apart slowly until the arms feel the cloth pull, then give back a little. Returns the taut distance between the hands. */
export function* stretch(r, { f, z, heading, from, to = .46, speed = .14, feel = .0014, back = .008, log = null } = {}) {
  let w = from, rest = null, taut = 0; const yaw = r.base().yaw, at = w => ({ left: [S(place(r, f, w / 2), z, yaw + heading, HOLD, DT)], right: [S(place(r, f, -w / 2), z, yaw - heading, HOLD, DT)] });
  yield* glide(r, at(w), { settle: .25 }); rest = strain(r);
  while (w < to) { w = Math.min(to, w + .006); yield* glide(r, Object.fromEntries(Object.entries(at(w)).map(([s, p]) => [s, [Object.assign(p[0], { time: .02 })]])), { settle: 0 }); for (let t = .02; t < .006 / speed; t += .02) yield; const e = strain(r); rest = Math.min(rest, e); log?.(w, e - rest); if (!both(r)) return { width: w, lost: true }; if (e - rest > feel) { taut = w; break; } }
  if (taut) yield* glide(r, at(w - back), { settle: .05 }); return { width: w - (taut ? back : 0), taut: !!taut };
}
/** Does the cloth hang from the two hands as an open rectangle? Its low edge is then as wide as the cloth and one side length below the hands. */
export function hanging(r, k, size) {
  const z = k.outline.map(p => p[2]).sort((a, b) => a - b), low = z[Math.floor(z.length * .03)], top = (fingertips(r, 'left')[2] + fingertips(r, 'right')[2]) / 2, drop = top - low, foot = k.outline.filter(p => p[2] < low + .05).map(p => local(r, p)[1]), wide = foot.length ? Math.max(...foot) - Math.min(...foot) : 0;
  return { drop, wide, good: drop > .74 * Math.min(...size) && drop < 1.14 * Math.max(...size) && wide > .78 * Math.min(...size) };
}
/** Let one hand go and lay the cloth down from the other: across the table, low end first, under light tension. */
export function* layOne(r, table, { side = null, lap = .012 } = {}) {
  side ??= thickness(r, 'left') < thickness(r, 'right') ? 'left' : 'right'; const other = side === 'left' ? 'right' : 'left', m = side === 'left' ? 1 : -1, yaw = r.base().yaw, h = yaw + m * .5, f = .5;
  const now = state(r, other), free = place(r, .34, -m * .3); yield* glide(r, { [other]: [S(now, now[2], now[3], WIDE, .2), S(free, now[2], now[3], WIDE)], [side]: [S(state(r, side), now[2], h, HOLD, .2), S(place(r, f, m * .02), table + .5, h)] }, { settle: .5 });
  const P = (l, z) => S(place(r, f, m * l), z, h); yield* glide(r, { [side]: [P(-.17, table + .47), P(-.14, table + .33), P(-.03, table + .17), P(.12, table + .04), P(.21, table + lap)] }, { speed: .5, settle: .12 }); const put = state(r, side).slice(0, 2), v = unit(sub(place(r, f, m), place(r, f, 0))); yield* release(r, [side]); return { side, put: [put[0] + v[0] * .03, put[1] + v[1] * .03] };
}
/** Both hands take two points, lift, stretch until taut and lay the cloth down again under tension. */
export function* openPair(r, a, b, mid, { lift = .44, near = .36, far = .62, hang = .345, shake = 0, calm = .5, heading = 0, lookAir = null, size = [.34, .34], real = null, realBoth = false, edge = .036, feel, log } = {}) {
  const yaw = r.base().yaw, left = local(r, a)[1] > local(r, b)[1] ? a : b, right = left === a ? b : a, pick = p => { const v = unit(sub(mid, p)); return { p: [p[0] + v[0] * edge, p[1] + v[1] * edge], into: v, heading: yaw, layers: 1 }; };
  const g = { left: pick(left), right: pick(right) }; let { missed } = yield* grabTop(r, g, { tries: 2 }); if (missed) { yield* release(r, SIDES); return { result: 'missed ' + missed.join('+') }; }
  const L = local(r, g.left.p), R = local(r, g.right.p), w0 = Math.max(.12, Math.min(.3, dist(L, R))), table = tableHeight(r), f = (near + far) / 2, top = table + lift;
  yield* glide(r, { left: [S(place(r, f, w0 / 2), top, yaw + heading)], right: [S(place(r, f, -w0 / 2), top, yaw - heading)] }, { settle: .15 }); if (!both(r)) { yield* release(r, SIDES); return { result: 'slipped in the lift' }; }
  const q = yield* stretch(r, { f, z: top, heading, from: w0, feel, log }); if (q.lost) { yield* release(r, SIDES); return { result: 'slipped in the stretch', ...q }; }
  // lay down: the hanging edge touches down far away, the hands follow it down and come back towards the robot
  yield* r.wait(calm); if (!both(r)) { yield* release(r, SIDES); return { result: 'slipped while hanging', ...q }; }
  const shape = lookAir ? hanging(r, lookAir(), size) : { good: true };
  if (!shape.good) { const keep = real ? (real === left ? 'left' : 'right') : null, one = yield* layOne(r, table, { side: keep }); return { result: 'one hand ' + one.side, ...q, ...shape, put: real || realBoth ? one.put : null }; }
  const w = q.width, P = (f, z, t) => ({ left: S(place(r, f, w / 2), z, yaw + heading, HOLD, t), right: S(place(r, f, -w / 2), z, yaw - heading, HOLD, t) });
  // short strokes down and up let folded parts drop open
  if (shake) { const k = []; for (let i = 0; i < shake; i++) k.push(P(f, top - .07, .16), P(f, top, .16)); yield* glide(r, { left: k.map(p => p.left), right: k.map(p => p.right) }, { speed: 1, settle: 0 }); }
  const H = hang, path = [P(far, table + H + .02), P(far - .02, table + H * .8), P(far - .12, table + H * .42), P(near + .07, table + .05), P(near, table + .012)];
  yield* glide(r, { left: path.map(p => p.left), right: path.map(p => p.right) }, { speed: .45, settle: .12 }); yield* release(r, SIDES); return { result: 'laid', ...q };
}

/** The way a hanging piece of cloth faces, as a hand heading: finger and thumb then come in on either side of it instead of pushing it away. */
export function face(r, P, yaw, extra = 0, limit = 1.1) {
  if (P.length < 6) return yaw + extra; const c = center(P); let xx = 0, xy = 0, yy = 0; for (const p of P) { const u = p[0] - c[0], v = p[1] - c[1]; xx += u * u; xy += u * v; yy += v * v; }
  let a = .5 * Math.atan2(2 * xy, xx - yy) + Math.PI / 2 - yaw; a = Math.atan2(Math.sin(a), Math.cos(a)); if (a > Math.PI / 2) a -= Math.PI; if (a < -Math.PI / 2) a += Math.PI; return yaw + Math.max(-limit, Math.min(limit, a + extra));
}
/** Take exactly one layer at a point: close a layer above the table first, where a single layer on the table is missed and the top one of two is caught; feel; only then go down. */
export function* grabTop(r, grabs, { high = .0055, tries = 3, lift = .05, weak = .14 } = {}) {
  let left = grabs, layer = 'top', rest = [];
  for (const aside of [0, .014, -.014]) {
    const G = Object.fromEntries(Object.entries(left).map(([s, g]) => { const v = g.into ?? [1, 0]; return [s, { ...g, p: [g.p[0] - v[1] * aside + v[0] * Math.abs(aside) * .4, g.p[1] + v[0] * aside + v[1] * Math.abs(aside) * .4] }]; }));
    const a = yield* grab(r, G, { clear: high, tries: 1, lift }); let miss = a.missed ?? []; if (miss.length) { layer = 'only'; yield* release(r, miss, .03); const b = yield* grab(r, Object.fromEntries(miss.map(s => [s, G[s]])), { tries, lift }); miss = b.missed ?? []; }
    // a pinch that caught only the hem is felt as a weak push against the fingers: take it again a little to the side
    rest = Object.keys(left).filter(s => miss.includes(s) || squeeze(r, s) < weak); if (!rest.length) return { layer }; if (aside < 0) break; yield* release(r, rest, .03); left = Object.fromEntries(rest.map(s => [s, grabs[s]]));
  }
  const missed = rest.filter(s => thickness(r, s) < .0212); return missed.length ? { missed } : { layer };
}
/** Really holding? Empty fingers close slowly and can feel like cloth for a second, so squeeze briefly: empty ones shut, cloth stops them. */
export function* sure(r, side, hard = .008, time = .3) {
  const a = state(r, side), at = gap => Object.assign([a[0], a[1], a[2], a[3], a[4], gap, a[6]], { time }); yield* glide(r, { [side]: [at(hard)] }, { settle: .12 }); const felt = thickness(r, side); yield* glide(r, { [side]: [at(HOLD)] }, { settle: .12 }); return felt > .0168 ? thickness(r, side) : 0;
}
const gap3 = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
/**
 * One hand lifts a corner off the table. The lowest point of the hanging cloth is then the opposite corner, and every other visible corner is a
 * neighbour: the other hand takes that one in the air. Two neighbouring corners in two hands and the cloth hangs open.
 */
export function* openAir(r, lookAir, corner, mid, { size = [.34, .34], edge = .036, lift = .50, f = .33, l = .14, deep = .02, turns = [.8, 0, .4, -.4], wiggle = [0, .35, -.35], limit = 1.1, relook = true, regrips = 3, wDeep = .006, wUp = .01, spin = 1, full = .0217, patch = .045, enter = .4, above = 0, calm = .7, most = 6, short = .7, thick = .0278, shakes = 2, kind = 'snap', amp = .12, beat = .2, near = .3, far = .64, hang = .345, feel, mark = null, ...rest } = {}) {
  const yaw = r.base().yaw, v = unit(sub(mid, corner)), side = local(r, corner)[1] > local(r, mid)[1] ? 'left' : 'right', other = side === 'left' ? 'right' : 'left', m = side === 'left' ? 1 : -1, table = tableHeight(r);
  const { missed, layer } = yield* grabTop(r, { [side]: { p: [corner[0] + v[0] * edge, corner[1] + v[1] * edge], into: v, heading: yaw, layers: 1 } }); if (missed) { yield* release(r, [side]); return { result: 'missed ' + side }; }
  mark?.('grab A'); let hand = side, free = other, got = false, more = 0, tries = 0, swaps = 0, seen = layer + ' '; const sign = x => x === 'left' ? 1 : -1, high = table + lift, long = Math.hypot(...size), single = r => thickness(r, free) < thick;
  const park = x => S(place(r, .3, sign(x) * .34), high - .1, yaw), show = (x, turn = 0) => S(place(r, f, sign(x) * l), high, yaw + sign(x) * turn);
  yield* glide(r, { [hand]: [show(hand)], [free]: [park(free)] }, { settle: calm }); if (!holding(r, hand)) { yield* release(r, [hand]); return { result: 'slipped in the lift' }; }
  for (let round = 0; ; round++) { got = false; most += round ? 4 : 0;
  while (tries < most) {
    const k = lookAir(), top = fingertips(r, hand), low = k.outline.reduce((a, b) => b[2] < a[2] ? b : a), fall = top[2] - low[2], t = turns[tries % turns.length], m = sign(hand);
    const C = k.corners.filter(c => gap3(c, top) > .1 && gap3(c, low) > .1), around = (q, far = .045) => { const P = k.points.filter(p => gap3(p, q) < far); return P.length ? [0, 1, 2].map(i => P.reduce((s, p) => s + p[i], 0) / P.length) : q; };
    seen += `${C.length}/${(fall * 100).toFixed(0)}`; tries++;
    if (fall < short * long && swaps < 3) { // a short hang: this hand does not hold one single corner. The lowest point is one, so the other hand takes that
      swaps++; seen += 'S '; const q = k.corners.find(c => gap3(c, low) < .04) ?? low; yield* takeCorner(r, free, around(q), { heading: yaw - m * t, deep }); if ((yield* sure(r, free)) > full && single(r)) { yield* drop(r, hand); [hand, free] = [free, hand]; yield* glide(r, { [hand]: [show(hand)], [free]: [park(free)] }, { speed: .45, settle: calm }); if (holding(r, hand)) continue; yield* release(r, [hand]); return { result: 'lost in the swap', tries, seen }; }
      yield* drop(r, free); yield* glide(r, { [free]: [park(free)] }, { settle: calm });
    } else if (!C.length) { seen += 'T '; yield* glide(r, { [hand]: [show(hand, [spin, -spin, 0][(tries - 1) % 3])] }, { settle: calm }); }
    else {
      const B = C.sort((a, b) => m * (local(r, a)[1] - local(r, b)[1]))[0]; got = yield* takeCorner(r, free, around(B, patch), { heading: face(r, k.points.filter(p => gap3(p, B) < .06), yaw, wiggle[(tries - 1) % wiggle.length]), deep: deep + more * wDeep, enter, above: above + more * wUp, again: relook ? () => { const j = lookAir(), c = j.corners.filter(c => gap3(c, B) < .09).sort((a, b) => gap3(a, B) - gap3(b, B))[0]; if (!c) return null; const P = j.points.filter(p => gap3(p, c) < patch); return P.length ? [0, 1, 2].map(i => P.reduce((s, p) => s + p[i], 0) / P.length) : c; } : null }); const held = yield* sure(r, free); got = held > full; if (held && !got) { seen += 'w' + (held * 1000).toFixed(0); more++; } if (got && single(r)) { seen += 'ok '; break; }
      seen += got ? 'D ' : 'm '; got = false; yield* drop(r, free); yield* glide(r, { [free]: [park(free)] }, { settle: calm });
    }
    if (!holding(r, hand)) { yield* release(r, [hand]); return { result: 'lost the first corner', tries, seen }; }
  }
  if (!got) { const one = yield* layOne(r, table, { side: hand }); return { result: 'no second corner', put: one.put, tries, seen }; }
  mark?.('both'); const res = yield* finish(r, lookAir, table, hand, { size, shakes, amp, beat, near, far, hang, feel, mark, ...rest, regrip: round < regrips }); seen += (res.seen ?? '') + ' ';
  if (res.result !== 'bad hang') return { ...res, tries, seen };
  // keep the hand with the true corner, let the other one go and take the neighbour again
  const wrong = res.wrong === 'both' ? free : res.wrong; hand = wrong === 'left' ? 'right' : 'left'; free = wrong; yield* drop(r, free); yield* glide(r, { [hand]: [show(hand)], [free]: [park(free)] }, { speed: .45, settle: calm }); if (!holding(r, hand)) { yield* release(r, [hand]); return { result: 'lost in the regrip', tries, seen }; }
  }
}
/**
 * One hand lifts a corner and keeps it, and drags the hanging cloth out flat over the table. The corner farthest from the hand is then the opposite one,
 * any other visible corner is a neighbour. The other hand takes that one from the table, both lift, stretch, shake if needed, and lay the cloth down open.
 */
export function* openDrag(r, look, lookAir, corner, mid, { v = unit(sub(mid, corner)), size = [.34, .34], edge = .036, lift = .5, f = .5, reach = .2, start = .17, low = .03, calm = .5, passes = 3, thick = .0278, swing = .5, speed = .5, ...o } = {}) {
  const yaw = r.base().yaw, side = local(r, corner)[1] > local(r, mid)[1] ? 'left' : 'right', other = side === 'left' ? 'right' : 'left', m = side === 'left' ? 1 : -1, table = tableHeight(r), long = Math.hypot(...size), full = Math.max(...size);
  const first = yield* grabTop(r, { [side]: { p: [corner[0] + v[0] * edge, corner[1] + v[1] * edge], into: v, heading: yaw, layers: 1 } }); if (first.missed) { yield* release(r, [side]); return { result: 'missed ' + side }; }
  o.mark?.('grab A'); let seen = first.layer + ' ', n = 0; const h = yaw + m * swing, P = (l, z, df = 0, t) => S(place(r, f + df, m * l), z, h, HOLD, t), park = S(place(r, .32, -m * .36), table + .3, yaw, WIDE);
  for (; n < passes; n++) {
    const df = [0, .05, -.05][n % 3];
    yield* glide(r, { [side]: [P(.02, table + lift, df)], ...(n ? {} : { [other]: [park] }) }, { settle: calm }); if (!holding(r, side)) { yield* release(r, [side]); return { result: 'slipped in the lift', seen }; }
    yield* glide(r, { [side]: [P(-start, table + lift - .03, df), P(-start + .03, table + .33, df), P(-.03, table + .17, df), P(reach * .6, table + low + .02, df), P(reach, table + low, df)] }, { speed, settle: .15 }); if (!holding(r, side)) { yield* release(r, [side]); return { result: 'slipped in the drag', seen }; }
    o.mark?.('dragged'); const k = look(), a = fingertips(r, side), away = k.corners.filter(c => dist(c, a) > .1).sort((p, q) => dist(q, a) - dist(p, a)), far = away.length > 1 || (away[0] && dist(away[0], a) > .8 * long) ? away.slice(0, 1) : [];
    // the farthest one is the opposite corner; with a single one in sight and not that far, nobody can tell, so drag again
    const B = away.filter(c => !far.includes(c) && away.length > 1 && dist(c, a) < 1.12 * full && -m * (local(r, c)[1] - local(r, a)[1]) > .07).sort((p, q) => dist(q, a) - dist(p, a))[0];
    seen += `${away.length}/${far.length} `; if (!B) continue;
    const c = center(k.outline), u = unit(sub(c, B)), got = yield* grabTop(r, { [other]: { p: [B[0] + u[0] * edge, B[1] + u[1] * edge], into: u, heading: yaw, layers: 1 } }, { tries: 2 });
    if (got.missed) { seen += 'm '; yield* release(r, [other]); yield* glide(r, { [other]: [park] }, { settle: 0 }); continue; } seen += got.layer + ' ';
    o.mark?.('grab B'); const res = yield* finish(r, lookAir, table, side, { size, ...o }); return { ...res, tries: n + 1, seen: seen + (res.seen ?? '') };
  }
  const put = fingertips(r, side).slice(0, 2); yield* release(r, [side]); return { result: 'no neighbour seen', put, tries: n, seen };
}
/** Both hands hold neighbouring corners: lift, stretch, shake out what is still folded, lay down. */
export function* finish(r, lookAir, table, hand, { size, shakes = 2, amp = .12, beat = .2, near = .3, far = .64, hang = .345, feel, up = .44, mark = null, carry = .35, firmly = .012, first = 1.2, regrip = false } = {}) {
  const yaw = r.base().yaw, top = table + up, g = (near + far) / 2, w0 = Math.max(.14, Math.min(.26, dist(fingertips(r, 'left'), fingertips(r, 'right')) - .03)), P = (f, z, w, time) => ({ left: S(place(r, f, w / 2), z, yaw, HOLD, time), right: S(place(r, f, -w / 2), z, yaw, HOLD, time) }), go = (k, q) => glide(r, { left: k.map(p => p.left), right: k.map(p => p.right) }, q);
  mark?.('start'); const tight = k => Object.fromEntries(Object.entries(k).map(([s, p]) => { p[5] = firmly; return [s, p]; }));
  // bring the hands to one height first, each as it stands; only then turn them level
  if (first) { const e = Object.fromEntries(SIDES.map(s => { const a = state(r, s), m = s === 'left' ? 1 : -1, q = place(r, g, m * w0 / 2); return [s, [Object.assign([q[0], q[1], top, a[3], a[4], firmly, a[6]], {})]]; })); yield* glide(r, e, { speed: carry, settle: .1 }); }
  yield* go([tight(P(g, top, w0, first || undefined))], { speed: carry, settle: .2 }); mark?.('lifted'); if (!both(r)) { yield* release(r, SIDES); return { result: 'slipped in the lift of both' }; }
  const q = yield* stretch(r, { f: g, z: top, heading: 0, from: w0, feel }); if (q.lost) { yield* release(r, SIDES); return { result: 'slipped in the stretch', ...q }; }
  mark?.('stretched'); let shape, n = 0; yield* r.wait(.3);
  for (;; n++) { const seenNow = lookAir(); shape = hanging(r, seenNow, size); if (shape.good) break; const wrong = regrip ? wrongHand(r, seenNow) : null; if (wrong) return { result: 'bad hang', wrong, ...q, ...shape, seen: 'wrong ' + wrong }; if (n >= shakes) break; yield* go([P(g, top - amp, q.width - .02, beat), P(g, top, q.width, beat), P(g, top - amp, q.width - .02, beat), P(g, top, q.width, beat)], { settle: .5 }); if (!both(r)) { yield* release(r, SIDES); return { result: 'lost in the shake', ...q, ...shape }; } }
  const seen = 'shakes ' + n + ' felt ' + SIDES.map(x => (thickness(r, x) * 1000).toFixed(1)).join(' '); yield* layBoth(r, table, q.width, { near, far, hang }); return { result: 'laid', ...q, ...shape, seen };
}
/** Which hand does not hold one single corner? A good grip shows exactly one corner of the cloth sticking out at the fingers. */
export function wrongHand(r, k, near = .075) {
  const n = Object.fromEntries(SIDES.map(s => { const t = fingertips(r, s); return [s, k.corners.filter(c => gap3(c, t) < near).length]; })); return n.left === 1 && n.right === 1 ? null : n.left === 1 ? 'right' : n.right === 1 ? 'left' : 'both';
}
/** Lay a cloth held by two neighbouring corners flat: the low edge touches down far away, the hands follow it down and come back towards the robot. */
export function* layBoth(r, table, w, { near = .3, far = .64, hang: H = .345, speed = .45 } = {}) {
  const yaw = r.base().yaw, P = (f, z) => ({ left: S(place(r, f, w / 2), z, yaw), right: S(place(r, f, -w / 2), z, yaw) }), path = [P(far, table + H + .02), P(far - .02, table + H * .8), P(far - .12, table + H * .42), P(near + .07, table + .05), P(near, table + .012)];
  yield* glide(r, { left: path.map(p => p.left), right: path.map(p => p.right) }, { speed, settle: .12 }); yield* release(r, SIDES);
}

/** Touch the bare table once, beside the cloth, so that later pinches know its height. Needed once per place. */
export function* feelTable(r, outline = []) {
  if (tableHeight(r) !== null && tableHeight(r) !== undefined) return; let best = null;
  for (const f of [.42, .5, .58, .66]) for (const l of [-.2, -.12, 0, .1]) { const p = place(r, f, l), d = Math.min(9, ...outline.map(q => dist(p, q))); if (!best || Math.min(d, .16) > best.d + .005) best = { p, d: Math.min(d, .16), l }; }
  const side = best.l > 0 ? 'left' : 'right'; yield* pinch(r, { [side]: { p: best.p, heading: r.base().yaw, layers: 1, gap: .05 } }); yield* release(r, [side], .06);
}
/** What the look says about the cloth: open when four corners span a full, filled rectangle. size = the sides of the cloth in metres, if known. */
export function judge(k, size = [.34, .34]) {
  const full = size[0] * size[1], share = k.area / full, C = k.corners.map(p => p.slice(0, 2)), no = { open: false, share }; if (C.length < 3 || share < (C.length > 3 ? .9 : .92)) return no;
  if (C.length === 3) { // one corner is tucked under or hidden: it belongs opposite the middle one of the three
    const [a, m, b] = [[1, 0, 2], [0, 1, 2], [0, 2, 1]].map(o => o.map(i => C[i])).sort((x, y) => dist(y[0], y[2]) - dist(x[0], x[2]))[0]; C.push([a[0] + b[0] - m[0], a[1] + b[1] - m[1]]);
  }
  const m = center(C), Q = [...C].sort((a, b) => Math.atan2(a[1] - m[1], a[0] - m[0]) - Math.atan2(b[1] - m[1], b[0] - m[0])), sides = Q.map((p, i) => dist(p, Q[(i + 1) % 4]));
  return { open: Math.min(...sides) > .72 * Math.min(...size) && Math.max(...sides) < 1.25 * Math.max(...size), share, corners: Q, sides };
}
/**
 * After a one-hand lay two opposite corners A and C are known. The other two belong half a diagonal to each side of the line between them.
 * Says which visible corner to carry where, or null when nothing useful can be seen.
 */
export function plan(k, put, size) {
  const C = k.corners; if (!put || C.length < 2) return null; const A = [...C].sort((a, b) => dist(a, put) - dist(b, put))[0]; if (dist(A, put) > .07) return null;
  const E = C.filter(c => c !== A).sort((a, b) => dist(b, A) - dist(a, A))[0], long = dist(A, E), half = Math.hypot(...size) / 2; if (long < .3) return null;
  const u = unit(sub(E, A)), n = [-u[1], u[0]], m = mix(A, E, .5), off = p => (p[0] - m[0]) * n[0] + (p[1] - m[1]) * n[1], rest = C.filter(c => c !== A && c !== E).map(p => ({ p, o: off(p) })), rim = k.outline.map(off).sort((a, b) => a - b), lo = -rim[Math.floor(rim.length * .02)], hi = rim[Math.floor(rim.length * .98)];
  let pick = null, to; const done = half * .8; if (rest.length > 1) { rest.sort((a, b) => Math.abs(a.o) - Math.abs(b.o)); const [a, b] = rest; pick = a; to = -Math.sign(b.o); if (Math.abs(a.o) > done && a.o * b.o < 0) return null; } else if (rest.length) { pick = rest[0]; if (Math.abs(pick.o) > done) return null; to = hi < lo ? 1 : -1; }
  if (!pick) return null; const goal = half - .004; return { A, C: E, corner: pick.p, target: [m[0] + n[0] * to * goal, m[1] + n[1] * to * goal], from: pick.o, half };
}
/** One hand carries a corner to its place while the other holds the cloth down at a point. */
export function* pull(r, corner, target, holds, { edge = .03, press = .003 } = {}) {
  const v = unit(sub(target, corner)), way = dist(target, corner), yaw = r.base().yaw, c = local(r, corner), t = local(r, target), H = [...holds].sort((a, b) => dist(b, corner) - dist(a, corner))[0], h = local(r, H), side = h[1] > (c[1] + t[1]) / 2 ? 'right' : 'left', other = side === 'left' ? 'right' : 'left', table = tableHeight(r), m = side === 'left' ? 1 : -1;
  const pin = mix(H, corner, .15); yield* glide(r, { [other]: [S(pin, table + .08, yaw - m * .3, .03), S(pin, table + press, yaw - m * .3, .03, .3)] }, { settle: 0 });
  const { missed } = yield* grabTop(r, { [side]: { p: [corner[0] - v[0] * 0 + unit(sub(mix(holds[0], holds[1], .5), corner))[0] * edge, corner[1] + unit(sub(mix(holds[0], holds[1], .5), corner))[1] * edge], into: unit(sub(mix(holds[0], holds[1], .5), corner)), heading: yaw, layers: 1 } }, { tries: 2, lift: .035 });
  if (missed) { yield* release(r, SIDES); return { result: 'pull missed ' + side }; }
  const p = state(r, side), e = [target[0] - v[0] * edge, target[1] - v[1] * edge], up = table + Math.min(.12, .03 + way * .35);
  yield* glide(r, { [side]: [S(mix(p, e, .35), up, yaw), S(mix(p, e, .8), table + (up - table) * .6, yaw), S(e, table + .012, yaw)] }, { speed: .4, settle: .1 }); const kept = thickness(r, side) > .0212; yield* release(r, SIDES); return { result: kept ? 'pulled' : 'pull slipped' };
}
/** Two points for the hands: visible corners one side apart if possible, never a pair that must be a diagonal, never so close that the hands touch. */
export function choose(r, k, size, tried = [], put = null) {
  const side = Math.max(...size), mid = center(k.outline), pairs = [], add = (a, b, bonus) => {
    const d = dist(a, b), A = local(r, a), B = local(r, b), across = Math.abs(A[1] - B[1]); if (d < .13 || across < .10 || d > 1.12 * side) return;
    const again = tried.filter(t => Math.min(dist(t[0], a) + dist(t[1], b), dist(t[0], b) + dist(t[1], a)) < .06).length; pairs.push({ a, b, d, score: bonus + d / side + .4 * across / d - .5 * again });
  };
  // two corners farther apart than a side are opposite ends, so every other corner is a neighbour of both
  const C = k.corners, ends = []; for (const a of C) if (C.some(b => dist(a, b) > 1.15 * side)) ends.push(a);
  // the corner the robot put down itself: the corner farthest from it is its opposite, all others are its neighbours
  const A = put && [...C].sort((a, b) => dist(a, put) - dist(b, put))[0]; if (A && dist(A, put) < .06) { const rest = C.filter(c => c !== A).sort((a, b) => dist(b, A) - dist(a, A)); rest.forEach((c, i) => { if (i || rest.length > 2 || dist(c, A) < .25) add(A, c, i ? 1.9 : 1.2); }); }
  for (let i = 0; i < k.corners.length; i++) for (let j = i + 1; j < k.corners.length; j++) add(C[i], C[j], 1 + (ends.includes(C[i]) !== ends.includes(C[j]) ? .6 : 0));
  const rim = k.outline.filter((_, i) => i % Math.ceil(k.outline.length / 40) === 0); for (const c of k.corners) for (const p of rim) add(c, p, .35); for (const p of rim) for (const q of rim) add(p, q, 0);
  pairs.sort((x, y) => y.score - x.score); return pairs[0] && { ...pairs[0], mid };
}
/**
 * Open a crumpled cloth on the table: look, take two points, stretch, lay down, look again. look() returns { outline: [[x, y, z]...], corners: [[x, y, z]...]
 * that can be seen, area } in the robot frame. Missing a grip is one more round. Returns { open, share, rounds, corners }.
 */
export function* spread(r, look, { size = [.34, .34], rounds = 6, log = null, lookAir = null, repair = .7, ...o } = {}) {
  let k, j, tried = [], put = null, pulls = 0;
  for (let n = 0; n <= rounds; n++) {
    yield* handsUp(r); yield* r.wait(.15); k = look(); j = judge(k, size); if (j.open || n === rounds) return { ...j, rounds: n };
    yield* feelTable(r, k.outline);
    if (lookAir && j.share > repair) { // almost open: take two neighbouring corners as they lie, stretch and lay it again. A side of the cloth is as long as size says
      const C = k.corners, P = []; for (let a = 0; a < C.length; a++) for (let b = a + 1; b < C.length; b++) { const d = dist(C[a], C[b]), off = Math.min(...size.map(x => Math.abs(d - x))), A = local(r, C[a]), B = local(r, C[b]); if (off < .05 && Math.abs(A[1] - B[1]) > .2) P.push({ a: C[a], b: C[b], d, score: off + .1 * Math.min(A[0], B[0]) + .1 * tried.filter(t => dist(t[0], C[a]) + dist(t[1], C[b]) < .08).length }); }
      const c = P.sort((x, y) => x.score - y.score)[0]; if (c) { const m = center(k.outline), pick = p => { const v = unit(sub(m, p)); return { p: [p[0] + v[0] * .036, p[1] + v[1] * .036], into: v, heading: r.base().yaw, layers: 1 }; }, L = local(r, c.a)[1] > local(r, c.b)[1] ? [c.a, c.b] : [c.b, c.a];
        const got = yield* grabTop(r, { left: pick(L[0]), right: pick(L[1]) }); let res; if (got.missed) { yield* release(r, SIDES); res = { result: 'repair missed' }; } else { o.mark?.('both'); res = yield* finish(r, lookAir, tableHeight(r), 'left', { ...o, size }); }
        log?.({ n, share: j.share, seen: C.length, d: c.d, ...res, result: 'repair ' + res.result }); tried = [...tried, [c.a, c.b]]; continue; }
    }
    if (lookAir && o.air !== false && k.corners.length) { // the visible corner that stands out farthest and was not tried yet
      const m = center(k.outline), c = [...k.corners].sort((a, b) => dist(b, m) - .1 * tried.filter(t => dist(t[0], b) < .05).length - dist(a, m) + .1 * tried.filter(t => dist(t[0], a) < .05).length)[0];
      const res = o.drag !== true ? yield* openAir(r, lookAir, c, m, { ...o, size }) : yield* openDrag(r, look, lookAir, c, m, { ...o, size }); log?.({ n, share: j.share, seen: k.corners.length, d: dist(c, m), ...res, air: res.seen }); tried = [...tried, [c, c]]; continue;
    }
    const g = plan(k, put, size); if (g && pulls < 3) { pulls++; const res = yield* pull(r, g.corner, g.target, [g.A, g.C]); log?.({ n, share: j.share, seen: k.corners.length, d: dist(g.corner, g.target), ...res }); continue; } pulls = 0;
    const c = choose(r, k, size, tried, put); if (!c) { log?.({ n, share: j.share, seen: k.corners.length, result: 'no pair' }); continue; }
    const res = yield* openPair(r, c.a, c.b, c.mid, { ...o, size, lookAir, real: k.corners.includes(c.a) === k.corners.includes(c.b) ? null : k.corners.includes(c.a) ? c.a : c.b, realBoth: k.corners.includes(c.a) && k.corners.includes(c.b) }); log?.({ n, share: j.share, seen: k.corners.length, d: c.d, a: local(r, c.a), b: local(r, c.b), ...res });
    log?.({ table: tableHeight(r) }); if (res.put) put = res.put; else if (!res.result.startsWith('missed')) put = null; tried = res.result.startsWith('laid') || res.put ? [] : [...tried, [c.a, c.b]];
  }
}

/** The towel just lifted from the heap: lower it over the far end of the free space and drag it back along the table, so that friction opens it. */
export function* dragDown(r, side = 'left', { f = .40, from = -.18, to = .2, length = .3, turn = .5, speed = .5 } = {}) {
  const m = side === 'left' ? 1 : -1, h = r.base().yaw + turn, table = tableHeight(r) ?? .78, P = (l, z) => S(place(r, f, m * l), z, h);
  yield* glide(r, { [side]: [P(from, table + length + .07), P(from + .02, table + length * .75 + .02), P(from + .12, table + length * .35 + .02), P(to - .06, table + .05), P(to, table + .032)] }, { speed, settle: .1 }); yield* release(r, [side]);
}
/**
 * Put a folded packet into a basket, on top of what lies there. corners: the packet's four corners as seen; to: middle of the pile in the basket, floor: height of
 * the surface it lands on. The outer edge is pinched through all layers, the packet hangs from it and is laid down free edge first.
 */
export function* stack(r, corners, to, floor, { side = 'right', layers = 4, edge = .032, rise = .3, rim = .14, speed = .45, tries = 3 } = {}) {
  const yaw = r.base().yaw, m = side === 'left' ? 1 : -1, L = corners.map(c => ({ c, l: m * local(r, c)[1] })).sort((a, b) => b.l - a.l), end = mix(L[0].c, L[1].c, .5), mid = center(corners), v = unit(sub(mid, end)), half = dist(mid, end), table = tableHeight(r) ?? .78;
  let got; for (let n = 0; n < tries; n++) { const e = edge + .012 * n; got = yield* grab(r, { [side]: { p: [end[0] + v[0] * e, end[1] + v[1] * e], into: v, heading: yaw, layers } }, { clear: .001, tries: 1, lift: .1, need: .08 }); if (!got.missed) break; }
  if (got.missed) { yield* release(r, [side]); return { result: 'missed' }; }
  const t = local(r, to), P = (l, z) => S(place(r, t[0], m * l), z, yaw, state(r, side)[5]), c = m * t[1], high = floor + 2 * half + rim + .03;
  yield* glide(r, { [side]: [S(state(r, side), table + rise, yaw, state(r, side)[5]), P(c - half * .3, Math.max(high, table + rise))] }, { speed, settle: .25 }); if (thickness(r, side) < .0172) { yield* release(r, [side]); return { result: 'lost on the way' }; }
  yield* glide(r, { [side]: [P(c - half * .3, floor + 2 * half * .9), P(c + half * .2, floor + half), P(c + half - edge, floor + .03)] }, { speed: speed * .8, settle: .15 }); yield* release(r, [side], .16); return { result: 'stacked' };
}
