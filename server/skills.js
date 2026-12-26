import { copyFileSync, existsSync, mkdirSync, readdirSync, readFileSync, unlinkSync, writeFileSync } from 'node:fs';
import { KINDS, offer, problem } from './rules.js';
/** Learned skills: plain text files under skills/, one folder for the robot and one for each scene. See skills/README.md. */
const ROOT = new URL('../skills/', import.meta.url); 
export { problem };
const DIRS = room => [['robot', 'robot/'], ...(room ? [['places', `scenes/${room}/places/`], ['tasks', `scenes/${room}/tasks/`]] : [])];
const names = d => { try { return readdirSync(new URL(d, ROOT)); } catch { return []; } }, known = room => typeof room === 'string' && /^\w{1,30}$/.test(room);
export function parse(kind, name, room, file, text) {
  const L = text.replace(/\r/g, '').split('\n'), body = L.filter(l => l.trim() && !/^<!--.*-->$/.test(l));
  return { kind, name, room, file, title: body[0]?.replace(/^#\s*/, '') || name, when: body.find(l => /^When:/.test(l))?.replace(/^When:\s*/, '') || '', lines: body.slice(1).filter(l => !/^When:/.test(l)).map(l => l.replace(/^- /, '')) };
}
/** The robot's own skills and those of one scene. A scene never sees the skills of another one. */
export function of(room) { return DIRS(known(room) ? room : null).flatMap(([kind, dir]) => names(dir).filter(n => /^[a-z][a-z-]*\.md$/.test(n)).sort().map(n => parse(kind, n.slice(0, -3), kind === 'robot' ? null : room, 'skills/' + dir + n, readFileSync(new URL(dir + n, ROOT), 'utf8')))); }
export const all = () => { const seen = new Map(); for (const room of [null, ...names('scenes/').filter(known)]) for (const s of of(room)) seen.set(s.file, s); return [...seen.values()]; };
/** Files that break the rules, also when somebody edited them by hand, are never given to Astra. */
const good = room => of(room).filter(s => !problem(s));
export const list = room => of(room).map(s => ({ ...s, refused: problem(s) }));
/** The skills offered for this place, in full, so that no extra step is needed to read them. */
export const offered = room => offer(good(room));
const MOST = 8, day = () => new Date().toLocaleDateString('sv'), place = (s, room) => s.kind === 'robot' ? 'robot/' : known(room) ? DIRS(room).find(d => d[0] === s.kind)?.[1] : null;
/** The version before a change stays in skills/old/, so nothing learned is lost. */
function keepOld(dir, name) { const f = new URL(dir + name + '.md', ROOT); if (!existsSync(f)) return false; mkdirSync(new URL('old/', ROOT), { recursive: true }); copyFileSync(f, new URL(`old/${dir.replace(/\//g, '_')}${name}_${new Date().toLocaleString('sv').replace(/[ :]/g, '-')}.md`, ROOT)); return f; }
export function save(s, room) {
  const why = problem(s); if (why) return { ok: false, problem: why }; const dir = place(s, room); if (!dir) return { ok: false, problem: 'Unknown place.' }; mkdirSync(new URL(dir, ROOT), { recursive: true });
  const old = keepOld(dir, s.name); if (!old && of(room).filter(q => (q.kind === 'robot') === (s.kind === 'robot')).length >= MOST) return { ok: false, problem: `There are already ${MOST} skills. Improve or drop one instead.` };
  writeFileSync(new URL(dir + s.name + '.md', ROOT), `# ${s.title}\nWhen: ${s.when}\n\n${s.lines.map(l => '- ' + l.replace(/^- /, '')).join('\n')}\n<!-- ${old ? 'updated' : 'saved'} by Astra on ${day()} -->\n`); return { ok: true, saved: `${s.kind}/${s.name}` };
}
export function drop(s, room) { const dir = place(s, room); if (!dir || !/^[a-z][a-z-]{2,40}$/.test(s.name || '')) return { ok: false, problem: 'No such skill.' }; const f = keepOld(dir, s.name); if (!f) return { ok: false, problem: 'No such skill.' }; unlinkSync(f); return { ok: true, dropped: `${s.kind}/${s.name}` }; }
const SLOWER = 1.15; // a run that takes this much longer than the best one counts as slower, less is chance
const plain = L => L.map(({ kind, name, title, when, lines }) => ({ kind, name, title, when, lines }));
/**
 * Keep the book of chores done in a place. Skills are on trial: when a run with changed skills is clearly slower than the fastest run of
 * the same chore, or did not finish, the skills of that fastest run come back. Returns the runs before this one and what was put back.
 */
export function run(r, room) {
  if (!known(room)) return { before: [], undone: false }; const f = new URL(`scenes/${room}/runs.json`, ROOT); let L = []; try { L = JSON.parse(readFileSync(f, 'utf8')); } catch { /* first run */ }
  const now = plain(good(room).filter(s => s.kind !== 'robot')), best = L.filter(q => q.chore === r.chore && q.done).sort((a, b) => a.seconds - b.seconds)[0]; let undone = false;
  if (best && r.known && (!r.done || r.seconds > SLOWER * best.seconds) && JSON.stringify(best.had) !== JSON.stringify(now)) {
    undone = true; for (const s of now) if (!best.had.some(b => b.kind === s.kind && b.name === s.name)) drop(s, room); for (const s of best.had) if (!now.some(n => JSON.stringify(n) === JSON.stringify(s))) save(s, room); }
  mkdirSync(new URL('./', f), { recursive: true }); writeFileSync(f, JSON.stringify([...L, { day: day(), ...r, had: r.known ? now : [], undone }].slice(-60), null, 1)); return { before: L.slice(-12).map(({ had, ...q }) => q), undone };
}
