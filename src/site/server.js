/** The public page has no server. This answers the few requests that the local server would answer, inside the page.
 * A visitor may use their own OpenAI key: it stays in this tab's memory, goes to api.openai.com only, and is gone after a reload. */
import * as A from '../agent/tools.js';
import { offer, problem } from '../../server/rules.js';
const MODEL = 'gpt-6.3-astra', API = 'https://api.openai.com/v1/responses', SAVED = 'playanyworld.skills', MOST = 8;
let key = null; export const setKey = k => { key = k?.trim() || null; }, hasKey = () => !!key;
const answer = (v, status = 200, headers = {}) => new Response(JSON.stringify(v), { status, headers: { 'content-type': 'application/json', ...headers } });
const mine = () => { try { const L = JSON.parse(localStorage[SAVED] || '[]'); return Array.isArray(L) ? L : []; } catch { return []; } }, keep = L => { localStorage[SAVED] = JSON.stringify(L); };
let pack = { skills: [], robot: {}, values: {} };
const same = (a, b) => a.kind === b.kind && a.name === b.name && (a.room ?? null) === (b.room ?? null);
/** Shipped skills and the visitor's own; a visitor's version replaces the shipped one, and a dropped one stays away. */
export const all = room => { const M = mine(), L = [...pack.skills.filter(s => !M.some(m => same(m, s))), ...M.filter(s => !s.gone)]; return L.filter(s => s.kind === 'robot' || s.room === room).map(s => ({ ...s, file: s.file ?? 'saved in this browser', refused: problem(s) })); };
export const exportSkills = () => JSON.stringify(mine(), null, 1);
export function importSkills(text) { const L = JSON.parse(text); if (!Array.isArray(L)) throw Error('This is not a skills file.'); const good = L.filter(s => s && !problem(s) && (s.kind === 'robot' || /^\w{1,30}$/.test(s.room || ''))).map(({ kind, name, title, when, lines, room }) => ({ kind, name, title, when, lines, room: kind === 'robot' ? null : room })); keep([...mine().filter(m => !good.some(g => same(g, m))), ...good]); return good.length; }
function change(what, { skill = {}, room }) {
  const s = { ...skill, room: skill.kind === 'robot' ? null : room }; if (what === 'save') { const why = problem(s); if (why) return { ok: false, problem: why }; const L = all(room).filter(q => (q.kind === 'robot') === (s.kind === 'robot')); if (!L.some(q => same(q, s)) && L.length >= MOST) return { ok: false, problem: `There are already ${MOST} skills. Improve or drop one instead.` }; keep([...mine().filter(m => !same(m, s)), s]); return { ok: true, saved: `${s.kind}/${s.name}` }; }
  if (what === 'drop') { if (!all(room).some(q => same(q, s))) return { ok: false, problem: 'No such skill.' }; keep([...mine().filter(m => !same(m, s)), { kind: s.kind, name: s.name, room: s.room, gone: true }]); return { ok: true, dropped: `${s.kind}/${s.name}` }; } return { ok: true, before: [] };
}
async function respond(init, real) {
  if (!key) return answer({ code: 'signed_out', error: 'Add your own OpenAI key first, or watch a recorded run.' }, 401);
  const { input, effort, skills: wanted = true, room, review } = JSON.parse(init.body), known = wanted || review ? offer(all(room).filter(s => !s.refused)) : { ids: [], text: '' };
  const instructions = review ? A.reviewText + known.text + '\n\nFor reference, what the robot is told before every chore:\n' + A.instructions : A.instructions + (known.ids.length ? A.skillText + known.text : '');
  const r = await real(API, { method: 'POST', signal: init.signal, headers: { authorization: 'Bearer ' + key, 'content-type': 'application/json' }, body: JSON.stringify({ model: MODEL, instructions, input, tools: review ? A.SKILL_TOOLS : A.TOOLS, parallel_tool_calls: false, reasoning: { effort: ['low', 'medium', 'high'].includes(effort) ? effort : 'low' }, store: false, stream: true }) });
  if (!r.ok) { const j = await r.json().catch(() => ({})); if (r.status === 401) key = null; return answer({ code: r.status === 401 ? 'signed_out' : j.error?.code, error: r.status === 401 ? 'OpenAI did not accept this key.' : j.error?.message || `OpenAI returned ${r.status}` }, r.status); }
  return new Response(r.body, { headers: { 'content-type': 'text/event-stream', 'x-homebot-skills': known.ids.join() } });
}
export async function start() {
  const real = window.fetch.bind(window); pack = await real(import.meta.env.BASE_URL + 'starter.json').then(r => r.json()).catch(() => pack);
  window.fetch = async (u, init = {}) => {
    const p = typeof u === 'string' ? u : ''; if (!p.startsWith('/api/') && !p.startsWith('/log/')) return real(u, init);
    if (p === '/api/status') return answer({ connected: !!key, plan: !!key }); if (p.startsWith('/api/skills?')) return answer({ skills: all(new URLSearchParams(p.split('?')[1]).get('room')) }); if (p.startsWith('/api/skills/')) return answer(change(p.slice(12), JSON.parse(init.body)));
    if (p === '/api/robot') return init.method === 'POST' ? answer({ ok: false, problem: 'Training results are kept only in the version you run on your own computer.' }) : answer({ robot: pack.robot, values: pack.values }); if (p === '/api/respond') return respond(init, real); if (p === '/api/sign-out') { key = null; return answer({}); } return answer({ error: 'Not found' }, 404);
  };
}
