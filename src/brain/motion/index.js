// The dictionary of motion generators. Each one is general: it knows the robot's body and what its cameras measured, never a task, a room or a kind of thing.
// A generator gets a Stretch (what the arm is and what is around it) and two postures, and returns postures on the way, or null.
import { Stretch, direct, line, optimal, explore, seeds, fine } from './arms.js';
import { timing, round, row } from './profile.js';

export const ARMS = {
  direct: { text: 'straight in the motors: quickest in free space', make: (S, a, b) => [direct(S, a, b)] },
  line: { text: 'hand on a straight line: for approaching, inserting, pulling out', make: (S, a, b) => [line(S, a, b)] },
  optimal: { text: 'live optimisation: short, soft and clear of everything the cameras saw', make: (S, a, b, o) => [optimal(S, a, b, [a, b], o)] },
  around: { text: 'live optimisation started over, beside and behind what is in the way', make: (S, a, b, o) => seeds(S, a, b).map(s => optimal(S, a, b, s, o)) },
  flow: { text: 'a learned flow-matching model proposes ways around things, quickly polished by the optimiser', make: (S, a, b, o) => S.arm.flow ? S.arm.flow.ways(S, a, b).map(s => optimal(S, a, b, s, { ...o, rounds: 5 })) : [] },
  explore: { text: 'searches a way through a cluttered space, then smooths it: slower to plan', make: (S, a, b, o) => { const P = explore(S, a, b); return P ? [optimal(S, a, b, P, o), P] : []; } },
};
/** Settings that go with any generator. */
export const STYLE = { way: 'auto', speed: 1, clear: .05, soft: 1, soft_touch: 1 };
/** Ready-made settings, named by what they are good for. Every one works with every arm generator, every drive and every grip. */
export const STYLES = {
  normal: { text: 'quick and exact, the default', set: {} },
  careful: { text: 'slower and wider around things: when the pictures are unclear or the place is crowded', set: { speed: .5, clear: .08, soft: 2 } },
  tight: { text: 'passes close to things: only when the normal way finds no room', set: { speed: .5, clear: .025, soft_touch: .7 } },
  gentle: { text: 'soft starts, stops and touches: for full, tall, fragile or loosely held things', set: { speed: .45, soft: 4, soft_touch: .6 } },
};
/** Settings from what was asked for: { style, way }. Unknown names give the default. */
export const styled = (want = {}) => ({ ...STYLE, ...(STYLES[want.style]?.set ?? {}), way: ARMS[want.way] ? want.way : 'auto' });

/** Seconds that a strange-looking way counts as: the mean strain of the arm on it beyond that of its two ends, and the detour of the hand. */
function odd(S, Q) { const n = Q.length - 1, E = Math.max(S.strain(Q[0]), S.strain(Q[n])); let s = 0, m = 0, d = 0, was = null, first = null; for (let k = 0; k <= n; k += Math.max(1, n / 12 | 0)) { s += Math.max(0, S.strain(Q[k]) - E); m++; const p = S.limb.hand.p; if (was) d += Math.hypot(...p.map((x, i) => x - was[i])); else first = p; was = p; } return .5 * s / m + .6 * Math.max(0, d - Math.hypot(...was.map((x, i) => x - first[i]))); }
/** Quickest way that keeps its distance. auto tries the cheap generators first and goes on only while nothing fits. */
export function choose(S, a, b, style, clock) {
  const o = { soft: style.soft }, order = style.way !== 'auto' ? [[style.way], ['optimal', 'around'], ['explore']] : S.level ? [['line'], ['optimal'], ['around'], ['explore']] : [['direct'], ['optimal'], ['around', 'flow'], ['explore']]; let least = null; const tried = [];
  for (const group of order) { let best = null; for (const n of group) for (const P of ARMS[n].make(S, a, b, o)) { if (!P) continue; const Q = fine(S, P), spare = S.spare(Q); if (S.level && S.tilt(Q) > .35) continue; if (!least || spare > least.spare) least = { Q, spare, way: n }; const T = clock(Q); tried.push({ way: n, s: T, spare, ok: spare >= -.008, Q }); if (spare < -.008) continue; const c = T + odd(S, Q); if (!best || c < best.c) best = { Q, T, c, way: n, spare }; } if (best) return { ...best, tried }; }
  if (!least) { const Q = fine(S, [a, b]); least = { Q, spare: S.spare(Q), way: 'direct' }; } // no way keeps a held thing level: go straight
  return { ...least, tried }; // nothing keeps the full distance: the roomiest one found
}
export { Stretch, timing, round, row, fine };
