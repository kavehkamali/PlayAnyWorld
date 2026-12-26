import { copyFileSync, existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
/** What the robot measured about its own body in the training rooms: skills/robot/learned.json. Only the values listed here can be kept, each about the robot, each within bounds. */
const FILE = new URL('../skills/robot/learned.json', import.meta.url), OLD = new URL('../skills/old/', import.meta.url);
const JOINTS = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist_roll', 'wrist_pitch', 'wrist_yaw'].map(j => j + '_joint');
export const KNOWN = {
  wheels: { turn: [.92, 1.05, 'Real turn of the robot for one turn counted by the wheels'], roll: [.95, 1.05, 'Real distance for one metre counted by the wheels'], a: [.5, 2.5, 'Strongest push-off without the wheels slipping, m/s²'] },
  arms: { quick: [1, 2, 'Speed of free arm moves, times the careful speed'], clear: [.025, .1, 'Room the arms keep to things they pass, m'], follow: [0, .08, 'How late each arm motor follows its target, s', JOINTS] },
  hands: { friction: [.4, 1.5, 'Friction of the fingertips that can be relied on'], touch: [.04, .2, 'Speed of the fingertips when they pinch a thing, m/s'], wrap: [.04, .2, 'Speed of the fingers when the whole hand closes around a thing, m/s'], draw: [0, .08, 'How far the closing hand draws a thing along itself, m'], let: [.3, 3, 'Speed of the finger joints in the first moment of letting go, rad/s'], grips: [0, 1, 'How often each way of closing the hand held on', ['two', 'one', 'curl']] },
};
export function read() { try { return JSON.parse(readFileSync(FILE, 'utf8')); } catch { return {}; } }
const inside = (v, [lo, hi]) => typeof v === 'number' && v >= lo && v <= hi;
/** Why these values may not be kept, or null. */
export function problem(part, values) {
  const K = KNOWN[part]; if (!K) return 'Unknown part of the robot.'; if (!values || typeof values !== 'object' || !Object.keys(values).length) return 'No values.';
  for (const [k, v] of Object.entries(values)) { const s = K[k]; if (!s) return `"${k}" is not a value about the robot.`; if (s[3]) { if (typeof v !== 'object' || !Object.entries(v).every(([n, x]) => s[3].includes(n) && inside(x, s))) return `"${k}" is out of bounds.`; } else if (!inside(v, s)) return `"${k}" is out of bounds.`; } return null;
}
export function save({ part, values, trials }) {
  const why = problem(part, values); if (why) return { ok: false, problem: why }; const all = read(); mkdirSync(new URL('./', FILE), { recursive: true }); mkdirSync(OLD, { recursive: true });
  if (existsSync(FILE)) copyFileSync(FILE, new URL(`robot_learned_${new Date().toLocaleString('sv').replace(/[ :]/g, '-')}.json`, OLD));
  all[part] = { values, what: Object.fromEntries(Object.keys(values).map(k => [k, KNOWN[part][k][2]])), trials: Math.round(+trials || 0), day: new Date().toLocaleDateString('sv') }; writeFileSync(FILE, JSON.stringify(all, null, 1) + '\n'); return { ok: true, robot: all };
}
/** The bare values for the robot; a part that somebody edited out of bounds is left out. */
export const values = () => Object.fromEntries(Object.entries(read()).filter(([p, e]) => !problem(p, e.values)).map(([p, e]) => [p, e.values]));
