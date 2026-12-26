import { createServer } from 'node:http';
import { createServer as vite } from 'vite';
import { accessToken, loadSession, signOut, startSignIn, status } from './auth.js';
import { statSync } from 'node:fs';
import * as log from './log.js';
import * as skills from './skills.js';
import * as robot from './robot.js';
/** Tool list and standing text, read again whenever the file changes, so page and server never disagree. */
const AGENT = new URL('../src/agent/tools.js', import.meta.url), agent = () => import(AGENT.href + '?v=' + statSync(AGENT).mtimeMs);
const DX = new URL('../src/agent/dx_tools.js', import.meta.url), doctor = () => import(DX.href + '?v=' + statSync(DX).mtimeMs);

const PORT = +(process.env.PORT || 5241), API = 'https://api.openai.com/v1', MODEL = 'gpt-6.3-astra', EFFORTS = ['low', 'medium', 'high'];
await loadSession();
const app = await vite({ define: { 'process.env': {} }, server: { middlewareMode: true, hmr: false, /* a file edit must not restart a robot at work */ watch: { ignored: ['**/assets-src/**', '**/.venv/**', '**/logs/**', '**/skills/**'] } }, appType: 'spa', optimizeDeps: { exclude: ['@mujoco/mujoco'] } });
const json = (s, code, v) => s.writeHead(code, { 'content-type': 'application/json', 'cache-control': 'no-store' }).end(JSON.stringify(v));
async function body(q) { let n = 0; const c = []; for await (const d of q) { n += d.length; if (n > 60e6) throw Error('Request is too large'); c.push(d); } return JSON.parse(Buffer.concat(c).toString() || '{}'); }

const FRIENDLY = { subscription_sharing_usage_limit_exceeded: 'Your ChatGPT plan limit is reached for now. See ChatGPT settings, Usage.', subscription_sharing_user_not_eligible: 'This ChatGPT account cannot share plan usage with apps.', subscription_sharing_usage_unavailable: 'ChatGPT plan usage is unavailable right now. Try again soon.' };
async function respond(q, s) {
  const { input, effort, skills: wanted = true, room, review, dx } = await body(q); if (!Array.isArray(input)) return json(s, 400, { error: 'input must be a list' });
  const D = dx && await doctor(); if (D && !D.TOOLSETS[dx]) return json(s, 400, { error: 'Unknown way of examining' });
  const A = await agent(), known = !D && (wanted || review) ? skills.offered(room) : { ids: [], text: '' }, TOOLS = D ? D.TOOLSETS[dx] : review ? A.SKILL_TOOLS : A.TOOLS, instructions = D ? D.dxText(dx) : review ? A.reviewText + known.text + '\n\nFor reference, what the robot is told before every chore:\n' + A.instructions : A.instructions + (known.ids.length ? A.skillText + known.text : '');
  const sent = JSON.stringify({ model: MODEL, instructions: instructions, input, tools: TOOLS, parallel_tool_calls: false, reasoning: { effort: EFFORTS.includes(effort) ? effort : 'low' }, store: false, stream: true }), run = log.open(q.headers['x-homebot-run']); log.request(run, sent); const heard = log.reply(run);
  const stop = new AbortController(); s.on('close', () => stop.abort());
  const r = await fetch(API + '/responses', { method: 'POST', signal: stop.signal, headers: { authorization: 'Bearer ' + await accessToken(), 'content-type': 'application/json' },
    body: sent });
  if (!r.ok) { const j = await r.json().catch(() => ({})), code = j.error?.code; return json(s, r.status, { code, error: FRIENDLY[code] || j.error?.message || j.detail || `OpenAI returned ${r.status}` }); }
  s.writeHead(200, { 'content-type': 'text/event-stream', 'cache-control': 'no-store', 'x-homebot-skills': known.ids.join() }); for await (const c of r.body) { heard(c); if (!s.write(c)) await new Promise(k => s.once('drain', k)); } s.end();
}
async function models(s) { const r = await fetch(API + '/models', { headers: { authorization: 'Bearer ' + await accessToken() } }), j = await r.json(); json(s, r.status, { models: (j.models || []).filter(m => m.visibility === 'list').map(m => m.slug), wanted: MODEL }); }

createServer(async (q, s) => {
  if (!q.url.startsWith('/api/') && !q.url.startsWith('/log/')) return app.middlewares(q, s);
  // Only this page may use the signed-in session: reject other sites and rebinding hosts.
  const own = [`localhost:${PORT}`, `127.0.0.1:${PORT}`], o = q.headers.origin;
  if (!own.includes(q.headers.host) || (o && !own.includes(o.replace('http://', ''))) || (q.method === 'POST' && q.headers['x-homebot'] !== '1')) return json(s, 403, { error: 'Not allowed' });
  try {
    const k = q.method + ' ' + q.url.split('?')[0];
    if (k === 'GET /api/status') return json(s, 200, status());
    if (k === 'POST /api/sign-in') return json(s, 200, { url: await startSignIn() });
    if (k === 'POST /api/sign-out') { await signOut(); return json(s, 200, {}); }
    if (k === 'GET /api/models') return await models(s);
    if (k === 'GET /api/skills') return json(s, 200, { skills: skills.list(new URL(q.url, 'http://x').searchParams.get('room')) });
    if (k.startsWith('POST /api/skills/')) { const { skill, run, room } = await body(q), what = k.slice(17); if (what === 'save') return json(s, 200, skills.save(skill || {}, room)); if (what === 'drop') return json(s, 200, skills.drop(skill || {}, room)); if (what === 'run') return json(s, 200, skills.run(run, room)); }
    if (k === 'GET /api/robot') return json(s, 200, { robot: robot.read(), values: robot.values() });
    if (k === 'POST /api/robot') return json(s, 200, robot.save(await body(q)));
    if (k === 'POST /api/respond') return await respond(q, s);
    if (q.method === 'GET' && q.url.startsWith('/log/')) { const f = log.show(k.slice(4)); if (f) return s.writeHead(200, { 'content-type': f.type, 'cache-control': 'no-store' }).end(f.data); }
    json(s, 404, { error: 'Not found' });
  } catch (e) { if (!s.headersSent) json(s, e.code === 'signed_out' ? 401 : 500, { code: e.code, error: e.message }); else s.end(); }
}).listen(PORT, '127.0.0.1', () => console.log(`Homebot: http://localhost:${PORT}`));
