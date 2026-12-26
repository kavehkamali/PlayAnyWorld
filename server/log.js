import { createHash } from 'node:crypto';
import { appendFileSync, existsSync, mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
/** Keeps a readable record of every request, taken from the very text that is sent to OpenAI. Never sees the sign-in token. */
const ROOT = new URL('../logs/', import.meta.url), runs = new Map(), esc = t => String(t).replace(/[&<>]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' })[c]);
const HEAD = `<!doctype html><meta charset="utf-8"><title>Everything Astra received</title><style>body{font:15px/1.5 system-ui;max-width:900px;margin:32px auto;padding:0 20px;color:#333;background:#faf8f5}section{background:#fff;border:1px solid #e8e2da;border-radius:12px;padding:12px 16px;margin:12px 0}h3{margin:0 0 6px;font-size:14px}.in h3{color:#2f6f62}.out h3{color:#9a5b34}pre{white-space:pre-wrap;overflow-wrap:anywhere;margin:6px 0;font:12.5px/1.45 ui-monospace,monospace}img{max-width:100%;border-radius:8px;display:block;margin:6px 0}</style><h1>Everything Astra received</h1><p>Green: sent to Astra. Brown: what Astra answered. The exact requests and answers are the turn-*.json and reply-*.json files in the same folder.</p>`;
export function open(id) {
  if (!/^[\w-]{1,60}$/.test(id || '')) id = 'unnamed'; let r = runs.get(id); if (r) return r;
  const dir = new URL(id + '/', ROOT); mkdirSync(dir, { recursive: true }); r = { dir, turn: 0, seen: 0, page: new URL('index.html', dir) }; runs.set(id, r); return r;
}
const add = (r, kind, title, html) => appendFileSync(r.page, `<section class="${kind}"><h3>${esc(title)}</h3>${html}</section>\n`);
/** sent: the exact request text. Pictures go to files; their place in the saved text names the file. */
export function request(r, sent) {
  const save = u => { const m = /^data:image\/(\w+);base64,(.+)$/.exec(u); if (!m) return u; const b = Buffer.from(m[2], 'base64'), f = createHash('sha256').update(b).digest('hex').slice(0, 16) + '.' + m[1], p = new URL(f, r.dir); if (!existsSync(p)) writeFileSync(p, b); return f; };
  const q = JSON.parse(sent, (k, v) => k === 'image_url' && typeof v === 'string' ? save(v) : v); r.turn++; const at = `turn-${String(r.turn).padStart(3, '0')}.json`; writeFileSync(new URL(`turn-${String(r.turn).padStart(3, '0')}.json`, r.dir), JSON.stringify(q, null, 1));
  if (!existsSync(r.page)) { appendFileSync(r.page, HEAD); add(r, 'in', 'Fixed instructions', `<pre>${esc(q.instructions)}</pre>`); add(r, 'in', 'Tool list', `<pre>${esc(JSON.stringify(q.tools, null, 1))}</pre>`); }
  const part = p => p.type === 'input_image' ? `<img src="${esc(p.image_url)}" loading="lazy">` : `<pre>${esc(p.text ?? JSON.stringify(p))}</pre>`;
  for (const x of q.input.slice(r.seen)) { if (x.role === 'user') add(r, 'in', 'Your message', x.content.map(part).join('')); else if (x.type === 'function_call_output') add(r, 'in', `Robot's answer, turn ${r.turn}`, typeof x.output === 'string' ? `<pre>${esc(x.output)}</pre>` : x.output.map(part).join('')); }
  add(r, 'in', `Turn ${r.turn}`, `<a href="${at}">exact request</a> · <a href="${at.replace('turn', 'reply')}">exact answer</a>`); r.seen = q.input.length;
}
/** The streamed reply, piece by piece. */
export function reply(r) {
  let buf = ''; const dec = new TextDecoder(), all = [], file = new URL(`reply-${String(r.turn).padStart(3, '0')}.json`, r.dir);
  return chunk => { buf += dec.decode(chunk, { stream: true }).replace(/\r/g, ''); for (let i; (i = buf.indexOf('\n\n')) >= 0;) { const d = buf.slice(0, i).split('\n').filter(l => l.startsWith('data:')).map(l => l.slice(5)).join('\n').trim(); buf = buf.slice(i + 2); let e; try { e = JSON.parse(d); } catch { continue; }
    if (e.type !== 'response.output_item.done') continue; const x = e.item; all.push(x); writeFileSync(file, JSON.stringify(all, null, 1)); if (x.type === 'function_call') add(r, 'out', `Astra uses ${x.name}`, `<pre>${esc(x.arguments)}</pre>`); else if (x.type === 'message') add(r, 'out', 'Astra says', `<pre>${esc(x.content.map(c => c.text || '').join(''))}</pre>`); } };
}
/** Saved runs for the page: /log/ lists them, /log/<run>/<file> shows one. */
export function show(path) {
  const m = /^\/log\/(?:([\w-]+)\/([\w-]+\.(?:html|json|jpeg|png))?)?$/.exec(path); if (!m) return null;
  if (!m[1]) { const all = existsSync(ROOT) ? readdirSync(ROOT, { withFileTypes: true }).filter(d => d.isDirectory()).map(d => d.name).sort().reverse() : []; return { type: 'text/html; charset=utf-8', data: HEAD.replace(/<h1>.*/s, '<h1>Saved runs</h1>') + (all.map(n => `<p><a href="/log/${n}/">${n}</a></p>`).join('') || '<p>No runs yet.</p>') }; }
  const f = m[2] || 'index.html', p = new URL(`${m[1]}/${f}`, ROOT); return existsSync(p) ? { type: { html: 'text/html; charset=utf-8', json: 'application/json', jpeg: 'image/jpeg', png: 'image/png' }[f.split('.').pop()], data: readFileSync(p) } : null;
}
