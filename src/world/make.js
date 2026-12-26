/** Makes a home from a number or from a plan that a visitor put together: furniture, things, robot place, chores and how to judge them.
 * World side only. The robot and Astra never get any of this; they have to look. */
const PI = Math.PI, r3 = v => +v.toFixed(3);
export const THINGS = {
  apple: { shape: 'ellipsoid', r: .037, l: .037, mass: .17, fruit: 1 }, lemon: { shape: 'ellipsoid', r: .026, l: .036, mass: .10, fruit: 1 }, orange: { shape: 'sphere', r: .036, mass: .17, fruit: 1 }, pear: { shape: 'ellipsoid', r: .031, l: .034, mass: .15, fruit: 1 }, avocado: { shape: 'ellipsoid', r: .031, l: .042, mass: .16 },
  tomato: { shape: 'sphere', r: .031, mass: .11 }, onion: { shape: 'ellipsoid', r: .033, l: .035, mass: .14 }, potato: { shape: 'ellipsoid', r: .03, l: .046, mass: .14 },
  mug: { shape: 'cup', r: .037, h: .092, mass: .22, dish: 1 }, glass: { shape: 'cup', r: .034, h: .11, mass: .16, dish: 1 }, espresso_cup: { shape: 'cup', r: .031, h: .062, mass: .13, dish: 1, say: 'espresso cup' },
  jam_jar: { shape: 'cylinder', r: .033, h: .085, mass: .28, say: 'jam jar' }, coffee_tin: { shape: 'cylinder', r: .041, h: .12, mass: .28, say: 'coffee tin' }, sugar_jar: { shape: 'cylinder', r: .04, h: .11, mass: .35, say: 'sugar jar' }, milk: { shape: 'box', size: [.033, .033, .095], mass: .38, say: 'milk carton' }, tea_box: { shape: 'box', size: [.033, .055, .045], mass: .12, say: 'tea box' },
  soap: { shape: 'cylinder', r: .032, h: .193, mass: .3, say: 'soap bottle' }, pepper_mill: { shape: 'cylinder', r: .024, h: .15, mass: .18, say: 'pepper mill' }, sponge: { shape: 'box', size: [.032, .05, .015], mass: .03 },
};
export const STYLES = {
  morning: { title: 'Morning flat', floor: 'herringbone', wood: 'oak', stone: 'marble', wall: '#efe6d8', front: '#9fb8a6', cloth: '#d8a48f', sun: { dir: [-.55, -.6, .5], energy: 9, color: [1, .9, .76] } },
  seaside: { title: 'Seaside cabin', floor: 'terrazzo', wood: 'oak', stone: 'marble', wall: '#dfe9ec', front: '#7fa3b5', cloth: '#efd9a8', sun: { dir: [-.6, -.4, .55], energy: 9, color: [1, .95, .86] } },
  adobe: { title: 'Adobe house', floor: 'terracotta', wood: 'walnut', stone: 'soapstone', wall: '#f0dcc4', front: '#c98f6b', cloth: '#8fae9b', sun: { dir: [-.6, -.5, .42], energy: 10, color: [1, .82, .6] } },
  studio: { title: 'Pastel studio', floor: 'parquet', wood: 'oak', stone: 'soapstone', wall: '#ece4ee', front: '#b7a7cc', cloth: '#a9c7b8', sun: { dir: [-.5, -.65, .5], energy: 9, color: [1, .92, .84] } },
};
export const HOLDERS = { bowl: 'bowl', basket: 'basket', tray: 'tray' };
/** Small repeatable random source. */
export const dice = seed => { let s = (Math.imul((seed | 0) ^ 0x9e3779b9, 2654435761) >>> 0) || 1; const u = () => { s ^= s << 13; s >>>= 0; s ^= s >>> 17; s ^= s << 5; s >>>= 0; return s / 2 ** 32; }; for (let i = 0; i < 8; i++) u(); return { u, in: (a, b) => a + (b - a) * u(), of: L => L[Math.floor(u() * L.length)], mix: L => { const a = [...L]; for (let i = a.length - 1; i > 0; i--) { const j = Math.floor(u() * (i + 1)); [a[i], a[j]] = [a[j], a[i]]; } return a; } }; };
const say = n => THINGS[n]?.say ?? n.replace(/_/g, ' '), high = o => o.shape === 'box' ? 2 * o.size[2] : o.h ?? 2 * o.r, wide = o => Math.max(o.r ?? 0, o.l ?? 0, ...(o.size ? o.size.slice(0, 2) : []));

/** A plan is what the builder edits: { seed, style, room, robot, pieces, holders, things }. */
export function plan(seed) {
  const d = dice(seed), style = d.of(Object.keys(STYLES)), room = { x0: -r3(d.in(2, 2.7)), x1: r3(d.in(2, 2.7)), y0: -r3(d.in(1.9, 2.5)), y1: r3(d.in(1.8, 2.3)), h: 2.7 }, pieces = [], R = room;
  // along the back wall a counter, always; then a table or two that stand free
  const w = r3(d.in(1.5, 2.6)), cx = r3(d.in(R.x0 + w / 2 + .1, R.x1 - w / 2 - .1)); pieces.push({ t: 'counter', say: 'counter', x: cx, y: r3(R.y1 - .31), w, d: .62, h: r3(d.in(.82, .92)), wall: 'back' });
  const free = (p, gap = .95) => pieces.every(q => { const a = Math.abs(p.x - q.x) - (p.w + q.w) / 2, b = Math.abs(p.y - q.y) - (p.d + q.d) / 2; return Math.max(a, b) > gap; }), inside = p => p.x - p.w / 2 > R.x0 + .02 && p.x + p.w / 2 < R.x1 - .02 && p.y - p.d / 2 > R.y0 + .02 && p.y + p.d / 2 < R.y1 - .02;
  const kinds = d.mix(['table', 'round', 'side']).slice(0, d.u() < .5 ? 1 : 2); for (const t of kinds) for (let k = 0; k < 200; k++) {
    const p = t === 'round' ? { t, say: 'round table', w: 0, h: r3(d.in(.70, .76)) } : t === 'table' ? { t, say: 'table', w: r3(d.in(.9, 1.4)), d: r3(d.in(.55, .7)), h: r3(d.in(.72, .80)) } : { t, say: 'sideboard', w: r3(d.in(.45, .55)), d: r3(d.in(.9, 1.3)), h: r3(d.in(.72, .86)) }; if (t === 'round') p.w = p.d = r3(2 * d.in(.33, .45));
    if (t === 'side') { const L = d.u() < .5; p.wall = L ? 'left' : 'right'; p.x = r3(L ? R.x0 + p.w / 2 + .021 : R.x1 - p.w / 2 - .021); p.y = r3(d.in(R.y0 + p.d / 2 + .1, R.y1 - p.d / 2 - .7)); } else { p.x = r3(d.in(R.x0 + p.w / 2 + .05, R.x1 - p.w / 2 - .05)); p.y = r3(d.in(R.y0 + p.d / 2 + .05, R.y1 - 1.7)); }
    if (inside(p) && free(p)) { pieces.push(p); break; } }
  const P = { seed, style, room, pieces, holders: [], things: [], robot: null };
  const spot = (size, tries = 300, on = null) => { for (let k = 0; k < tries; k++) { const i = on ?? Math.floor(d.u() * pieces.length), p = pieces[i], edge = size + .035, mx = p.w / 2 - edge, my = p.d / 2 - edge; if (mx < 0 || my < 0) continue; let x = d.in(-mx, mx), y = d.in(-my, my); if (p.wall === 'back') y = d.in(-my, Math.min(my, .1)); if (p.t === 'round' && Math.hypot(x, y) > p.w / 2 - edge) continue; x += p.x; y += p.y; const at = { x: r3(x), y: r3(y), on: i }; if (P.things.concat(P.holders).every(q => q.on !== i || Math.hypot(q.x - x, q.y - y) > size + q.size + .05)) return at; } return null; };
  const h = d.of(Object.keys(HOLDERS)), hs = spot(.19); P.holders.push({ t: h, size: .19, ...(hs ?? spot(.19, 900, 0)) });
  const names = d.mix(Object.keys(THINGS)), fruit = names.filter(n => THINGS[n].fruit).slice(0, 2), rest = names.filter(n => !fruit.includes(n)).slice(0, 4 + Math.floor(d.u() * 3)); for (const n of d.mix([...fruit, ...rest])) { const o = THINGS[n], s = spot(wide(o)); if (s) P.things.push({ n, size: wide(o), yaw: r3(d.in(-3, 3)), ...s }); }
  for (let k = 0; k < 900 && !P.robot; k++) { const x = d.in(R.x0 + .5, R.x1 - .5), y = d.in(R.y0 + .5, R.y1 - 1.2); if (pieces.every(q => Math.max(Math.abs(x - q.x) - q.w / 2, Math.abs(y - q.y) - q.d / 2) > .5)) P.robot = { x: r3(x), y: r3(y), yaw: r3(d.in(-PI, PI)) }; } P.robot ??= { x: 0, y: -.6, yaw: 1.57 };
  P.goals = goals(P, d); return P;
}
/** Chores that make sense in this plan, each with the test that decides afterwards whether it was done. Also used for a home a visitor built. */
export function goals(P, d = dice(P.seed ?? 1)) {
  const G = [], H = P.holders[0], here = P.things, fruit = here.filter(t => THINGS[t.n].fruit); const pick = d.mix(here);
  if (H) for (const t of pick.filter(t => !THINGS[t.n].dish).slice(0, 1)) G.push({ text: `Put the ${say(t.n)} in the ${H.t}`, want: [{ thing: t.n, in: 0 }], size: 1 });
  if (H && fruit.length > 1) G.push({ text: `Put all the fruit in the ${H.t}`, want: fruit.map(t => ({ thing: t.n, in: 0 })), size: fruit.length });
  const said = P.pieces.map(p => p.say), cabinet = s => s === 'counter' || s === 'sideboard' ? 'cabinet' : s, only = i => said.filter(s => cabinet(s) === cabinet(said[i])).length === 1; /* a sideboard looks like a counter: with both in the room the request would have two right answers */ for (const t of pick) { const to = P.pieces.findIndex((p, i) => i !== t.on && only(i)); if (to >= 0) { G.push({ text: `Bring the ${say(t.n)} to the ${P.pieces[to].say}`, want: [{ thing: t.n, on: to }], size: 1 }); break; } }
  const pair = pick.filter(t => wide(THINGS[t.n]) < .05); const a = pair[0], b = a && pair.find(t => t !== a && (t.on !== a.on || Math.hypot(t.x - a.x, t.y - a.y) > .4)); if (b) G.push({ text: `Put the ${say(pair[0].n)} next to the ${say(b.n)}`, want: [{ thing: a.n, near: b.n }], size: 1 });
  return G;
}

const f = v => v.map(q => q.toFixed(4)).join(' '), box = (n, b) => `<geom name="${n}" class="fixed" type="box" pos="${f([(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2])}" size="${f([(b[1] - b[0]) / 2, (b[3] - b[2]) / 2, (b[5] - b[4]) / 2])}"/>`;
export const HOLDER = { bowl: { rx: .165, ry: .125, h: .10 }, basket: { rx: .15, ry: .19, h: .12, wall: .012 }, tray: { rx: .16, ry: .12, h: .045, wall: .01 } };
/** Where the person looks from: the corner that shows the robot whole and as much furniture as possible. */
function sight(P) {
  const R = P.room, turn = a => Math.atan2(Math.sin(a), Math.cos(a)); let best = null;
  for (const [cx, cy] of [[R.x0 + .3, R.y0 + .3], [R.x1 - .3, R.y0 + .3], [R.x0 + .3, R.y1 - .3], [R.x1 - .3, R.y1 - .3]]) {
    if (P.pieces.some(q => Math.abs(cx - q.x) < q.w / 2 + .25 && Math.abs(cy - q.y) < q.d / 2 + .25)) continue;
    const to = o => Math.atan2(o.y - cy, o.x - cx), r = Math.hypot(P.robot.x - cx, P.robot.y - cy), a = to(P.robot), off = P.pieces.map(q => turn(to(q) - a)), lo = Math.min(0, ...off), hi = Math.max(0, ...off), mid = Math.max(-.38, Math.min(.38, (lo + hi) / 2));
    const seen = off.filter(v => Math.abs(v - mid) < .55).length, cost = Math.max(0, 1.9 - r) * 4 - seen - (cy < 0 ? .5 : 0); if (!best || cost < best.cost) best = { cost, eye: [cx, cy, 1.75], at: [cx + 2.2 * Math.cos(a + mid), cy + 2.2 * Math.sin(a + mid), .85] };
  }
  return best ?? { eye: [R.x0 + .35, R.y0 + .35, 1.75], at: [P.robot.x, P.robot.y, .85] };
}
/** Turn a plan into what the simulator and the renderer need. robotXml: public/robot.xml, the robot alone. */
export function build(P, robotXml) {
  const R = P.room, S = STYLES[P.style] ?? STYLES.morning, G = [], solids = [], add = (n, b) => { G.push(box(n, b)); solids.push(b); }, post = (n, x, y, r, z0, z1) => { G.push(`<geom name="${n}" class="fixed" type="cylinder" pos="${f([x, y, (z0 + z1) / 2])}" size="${f([r, (z1 - z0) / 2])}"/>`); solids.push([x - r * .8, x + r * .8, y - r * .8, y + r * .8, z0, z1]); };
  add('wall_back', [R.x0, R.x1, R.y1, R.y1 + .1, 0, R.h]); add('wall_front', [R.x0, R.x1, R.y0 - .1, R.y0, 0, R.h]); add('wall_left', [R.x0 - .1, R.x0, R.y0, R.y1, 0, R.h]); add('wall_right', [R.x1, R.x1 + .1, R.y0, R.y1, 0, R.h]);
  P.pieces.forEach((p, i) => { const x0 = p.x - p.w / 2, x1 = p.x + p.w / 2, y0 = p.y - p.d / 2, y1 = p.y + p.d / 2; if (p.t === 'counter' || p.t === 'side') return add(`piece${i}`, [x0, x1, y0, y1, 0, p.h]); if (p.t === 'round') { post(`piece${i}`, p.x, p.y, p.w / 2, p.h - .028, p.h); post(`piece${i}_post`, p.x, p.y, .05, 0, p.h - .028); post(`piece${i}_foot`, p.x, p.y, .24, 0, .014); return; } add(`piece${i}`, [x0, x1, y0, y1, p.h - .035, p.h]); for (const a of [0, 1]) for (const b of [0, 1]) { const x = a ? x1 - .05 : x0, y = b ? y1 - .05 : y0; add(`piece${i}_leg${a}${b}`, [x, x + .05, y, y + .05, 0, p.h - .035]); } });
  const holders = P.holders.map((h, i) => { const z = P.pieces[h.on].h, H = HOLDER[h.t], q = { ...h, ...H, z }; if (h.t === 'bowl') { G.push(`<geom name="holder${i}" class="fixed" type="ellipsoid" pos="${f([h.x, h.y, z + .008])}" size="${f([H.rx * .72, H.ry * .72, .012])}"/>`); for (let k = 0; k < 14; k++) { const a = 2 * PI * k / 14, c = Math.cos(a), s = Math.sin(a); G.push(`<geom name="holder${i}_${k}" class="fixed" type="capsule" fromto="${f([h.x + H.rx * .62 * c, h.y + H.ry * .62 * s, z + .016, h.x + H.rx * .95 * c, h.y + H.ry * .95 * s, z + H.h - .008])}" size=".016"/>`); } } else { const t = H.wall, a = H.rx, b = H.ry; add(`holder${i}`, [h.x - a, h.x + a, h.y - b, h.y + b, z, z + .01]); [[-a, -a + t, -b, b], [a - t, a, -b, b], [-a, a, -b, -b + t], [-a, a, b - t, b]].forEach((w, k) => add(`holder${i}_${k}`, [h.x + w[0], h.x + w[1], h.y + w[2], h.y + w[3], z, z + H.h])); } return q; });
  const objects = P.things.map(t => ({ name: t.n, ...THINGS[t.n], x: t.x, y: t.y, z: P.pieces[t.on].h, yaw: t.yaw ?? 0 })), loose = objects.map(o => { const type = o.shape === 'cup' ? 'cylinder' : o.shape, size = o.shape === 'sphere' ? [o.r] : o.shape === 'ellipsoid' ? [o.r, o.l, o.r] : o.shape === 'box' ? o.size : [o.r, o.h / 2], soft = o.name === 'sponge' ? 'solref=".02 1" solimp=".8 .95 .006"' : 'solref=".006 1" solimp=".92 .98 .001"'; return `<body name="${o.name}" pos="${f([o.x, o.y, o.z + high(o) / 2 + .001])}" euler="0 0 ${o.yaw}"><freejoint name="${o.name}"/><geom type="${type}" size="${f(size)}" mass="${o.mass}" friction="1 .012 .002" condim="6" ${soft}/></body>`; });
  const xml = robotXml.replace('<body name="AGV_link" pos="0 0 0" euler="0 0 0">', `<geom name="floor" type="plane" size="6 6 .1" class="fixed"/>\n${G.join('\n')}\n<body name="AGV_link" pos="${P.robot.x} ${P.robot.y} .1165" euler="0 0 ${P.robot.yaw}">`).replace('</worldbody>', loose.join('\n') + '\n</worldbody>');
  if (!xml.includes('name="floor"')) throw Error('The robot file has changed.');
  const { eye, at: aim } = sight(P);
  return { xml, layout: { id: 'made', made: true, title: S.title, style: S, plan: P, room: R, robot: P.robot, pieces: P.pieces, holders, solids, objects, windows: [{ wall: 'left', a0: r3((R.y0 + R.y1) / 2 - .9), a1: r3((R.y0 + R.y1) / 2 + .9), z0: .95, z1: 2.25 }], tables: [], stools: [], runs: [], bowl: null, goals: P.goals, chores: P.goals.map(g => g.text), sun: S.sun, sky: { yaw: 0, strength: 2 }, view: { eye, at: aim, fov: 56 } } };
}
/** A plan as short text for an address, and back. Everything is checked, since addresses come from anywhere. */
export const pack = P => btoa(JSON.stringify([P.seed, P.style, Object.values(P.room), P.robot && [P.robot.x, P.robot.y, P.robot.yaw], P.pieces.map(p => [p.t, p.x, p.y, p.w, p.d, p.h, p.wall ?? '']), P.holders.map(h => [h.t, h.x, h.y, h.on]), P.things.map(t => [t.n, t.x, t.y, t.on, t.yaw])])).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '');
export function unpack(text) {
  const A = JSON.parse(atob(text.replace(/-/g, '+').replace(/_/g, '/'))), num = (v, lo, hi) => { if (typeof v !== 'number' || !(v >= lo && v <= hi)) throw Error('This world cannot be read.'); return v; }, SAY = { counter: 'counter', table: 'table', round: 'round table', side: 'sideboard' }, known = (k, O) => { if (!Object.hasOwn(O, k)) throw Error('This world cannot be read.'); return k; };
  const [seed, style, r, bot, pieces, holders, things] = A; if (pieces.length > 8 || things.length > 16 || holders.length > 3 || !pieces.length) throw Error('This world is too big.');
  const P = { seed: num(seed, 0, 1e9), style: known(style, STYLES), room: { x0: num(r[0], -5, -1), x1: num(r[1], 1, 5), y0: num(r[2], -5, -1), y1: num(r[3], 1, 5), h: num(r[4], 2, 4) }, robot: { x: num(bot[0], -5, 5), y: num(bot[1], -5, 5), yaw: num(bot[2], -7, 7) } };
  P.pieces = pieces.map(p => ({ t: known(p[0], SAY), say: SAY[p[0]], x: num(p[1], -5, 5), y: num(p[2], -5, 5), w: num(p[3], .2, 4), d: num(p[4], .2, 4), h: num(p[5], .3, 1.3), ...(['back', 'left', 'right'].includes(p[6]) ? { wall: p[6] } : {}) })); const on = i => { if (!P.pieces[i]) throw Error('This world cannot be read.'); return i; };
  P.holders = holders.map(h => ({ t: known(h[0], HOLDERS), size: .19, x: num(h[1], -5, 5), y: num(h[2], -5, 5), on: on(h[3]) })); const seen = new Set(); P.things = things.filter(t => !seen.has(t[0]) && seen.add(t[0])).map(t => ({ n: known(t[0], THINGS), size: wide(THINGS[t[0]]), x: num(t[1], -5, 5), y: num(t[2], -5, 5), on: on(t[3]), yaw: num(t[4], -7, 7) })); P.goals = goals(P); return P;
}
