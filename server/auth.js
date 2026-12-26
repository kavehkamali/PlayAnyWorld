// Sign in with ChatGPT (public client, PKCE, loopback callback). Tokens stay in this process and a 0600 file.
import { createServer } from 'node:http';
import { randomBytes, randomUUID, createHash } from 'node:crypto';
import { mkdir, readFile, writeFile, rename, rm } from 'node:fs/promises';
import { homedir } from 'node:os';
import { join } from 'node:path';
import { createRemoteJWKSet, jwtVerify } from 'jose';

const ISSUER = 'https://auth.openai.com', AUTHORIZE = ISSUER + '/api/accounts/authorize', TOKEN = ISSUER + '/api/accounts/oauth/token', RESOURCE = 'https://api.openai.com/v1';
const PLAN_SCOPE = 'chatgpt.tokens.use.direct', SCOPES = `openid profile email offline_access resource.invoke ${PLAN_SCOPE}`;
const DIR = join(homedir(), '.config', 'homebot'), FILE = join(DIR, 'chatgpt.json'), HOST = join(DIR, 'host-id');
const b64 = n => randomBytes(n).toString('base64url');
let session = null, pending = null, refreshing = null, jwks = null;

async function save(path, data) { await mkdir(DIR, { recursive: true, mode: 0o700 }); const t = path + '.' + b64(4); await writeFile(t, data, { mode: 0o600 }); await rename(t, path); }
async function hostId() { try { return (await readFile(HOST, 'utf8')).trim(); } catch { const id = 'urn:uuid:' + randomUUID(); await save(HOST, id); return id; } }
export async function loadSession() { try { session = JSON.parse(await readFile(FILE, 'utf8')); } catch { session = null; } }
export const status = () => ({ connected: !!session?.refresh_token || (!!session?.access_token && Date.now() < session.expires_at), plan: !!session?.scopes?.includes(PLAN_SCOPE), waiting: !!pending, error: lastError });
let lastError = null;

async function jwksUrl() {
  const r = await fetch(ISSUER + '/.well-known/openid-configuration'); if (!r.ok) throw Error('Could not load OpenAI sign-in configuration'); const c = await r.json();
  if (!c.jwks_uri || new URL(c.jwks_uri).hostname.split('.').slice(-2).join('.') !== 'openai.com') throw Error('Unexpected key location'); return c.jwks_uri;
}
async function verifyId(token, clientId, nonce) {
  jwks ??= createRemoteJWKSet(new URL(await jwksUrl())); const { payload } = await jwtVerify(token, jwks, { issuer: ISSUER, audience: clientId });
  if (payload.nonce !== nonce) throw Error('Sign-in response did not match this request'); return payload;
}
async function tokenRequest(body) {
  const r = await fetch(TOKEN, { method: 'POST', headers: { 'content-type': 'application/x-www-form-urlencoded' }, body: new URLSearchParams(body), signal: AbortSignal.timeout(30000) }), j = await r.json().catch(() => ({}));
  if (!r.ok) { const code = typeof j.error === 'string' ? j.error : j.error?.code || 'http_' + r.status; throw Object.assign(Error('Sign-in failed: ' + code), { code }); } return j;
}

/** Starts a sign-in attempt and returns the address to open in the user's browser. */
export async function startSignIn() {
  pending?.close(); lastError = null;
  const state = b64(24), nonce = b64(24), verifier = b64(48), known = session?.client_id || null;
  const server = createServer(async (q, s) => {
    const u = new URL(q.url, 'http://127.0.0.1'); if (u.pathname !== '/auth/callback') { s.writeHead(404).end(); return; }
    const page = (t, m) => s.writeHead(200, { 'content-type': 'text/html; charset=utf-8' }).end(`<!doctype html><title>Homebot</title><body style="font:16px system-ui;display:grid;place-content:center;height:90vh;text-align:center;background:#f4f1ea;color:#3b423c"><h2 style="font-weight:600">${t}</h2><p>${m}</p>`);
    if (u.searchParams.get('state') !== state) { page('Sign-in expired', 'Go back to Homebot and try again.'); return; }
    try {
      if (u.searchParams.get('error')) throw Error(u.searchParams.get('error') === 'access_denied' ? 'Permission was not granted.' : 'Sign-in did not finish.');
      const given = u.searchParams.get('client_id'); if (known && given && given !== known) throw Error('A different registration was returned.');
      const clientId = known || given; if (!clientId || clientId === 'dynamic_agent_client') throw Error('Registration did not finish.');
      const t = await tokenRequest({ grant_type: 'authorization_code', client_id: clientId, code: u.searchParams.get('code'), code_verifier: verifier, redirect_uri: redirect, resource: RESOURCE });
      const id = await verifyId(t.id_token, clientId, nonce); if (known && session?.subject && id.sub !== session.subject) throw Error('That is a different ChatGPT account. Disconnect first to switch.');
      await keep(t, { client_id: clientId, subject: id.sub, id_token: t.id_token });
      if (!status().plan) throw Error('Signed in, but use of the ChatGPT plan was not allowed.');
      page('Homebot is connected', 'You can close this tab.');
    } catch (e) { lastError = e.message; page('Could not connect', 'Go back to Homebot for details.'); }
    finally { close(); }
  });
  const timer = setTimeout(() => { lastError = 'Sign-in timed out.'; close(); }, 10 * 60e3);
  function close() { clearTimeout(timer); server.close(); if (pending?.close === close) pending = null; }
  await new Promise((ok, no) => server.once('error', no).listen(0, '127.0.0.1', ok));
  const redirect = `http://127.0.0.1:${server.address().port}/auth/callback`; pending = { close };
  const p = new URLSearchParams({ client_id: known || 'dynamic_agent_client', ext_agent_host_id: await hostId(), response_type: 'code', redirect_uri: redirect, scope: SCOPES, resource: RESOURCE, state, nonce, code_challenge_method: 'S256', code_challenge: createHash('sha256').update(verifier).digest('base64url') });
  if (!known) p.set('agent_name_hint', 'Homebot'); else if (session?.id_token) p.set('id_token_hint', session.id_token);
  return `${AUTHORIZE}?${p}`;
}
async function keep(t, extra = {}) {
  session = { ...session, ...extra, access_token: t.access_token, refresh_token: t.refresh_token || session?.refresh_token, scopes: (t.scope || session?.scopes?.join(' ') || '').split(' ').filter(Boolean), expires_at: Date.now() + (t.expires_in || 3600) * 1000 };
  await save(FILE, JSON.stringify(session, null, 2));
}
/** Another Homebot server may have renewed the shared sign-in already: each refresh token works once, so the newest one in the file counts. */
async function newer() { let f = null; try { f = JSON.parse(await readFile(FILE, 'utf8')); } catch { return false; } if (!f?.refresh_token || f.refresh_token === session.refresh_token || f.expires_at <= session.expires_at) return false; session = f; return true; }
async function renew() {
  for (let n = 0; ; n++) {
    if (await newer() && Date.now() < session.expires_at - 120e3) return;
    const used = session.refresh_token;
    try { return await keep(await tokenRequest({ grant_type: 'refresh_token', client_id: session.client_id, refresh_token: used, resource: RESOURCE })); } catch (e) {
      if (!/invalid_grant|refresh_token|token_expired/.test(e.code || '')) throw e;
      if (n < 1 && await newer()) continue;
      // only this server's copy is dropped; the file may belong to a server that is still signed in
      session = { ...session, access_token: null, refresh_token: null, expires_at: 0 }; throw Object.assign(Error('ChatGPT sign-in expired. Connect again.'), { code: 'signed_out' });
    }
  }
}
export async function accessToken() {
  if (!session) throw Object.assign(Error('Connect ChatGPT first.'), { code: 'signed_out' });
  if (Date.now() < session.expires_at - 120e3) return session.access_token;
  refreshing ??= renew().finally(() => { refreshing = null; });
  await refreshing; return session.access_token;
}
export async function signOut() { pending?.close(); session = null; await rm(FILE, { force: true }); }
