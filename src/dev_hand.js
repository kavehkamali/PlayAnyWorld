/** Drive the robot's tools by hand from the console, choosing pixels from the head picture, to try motions without asking Astra. Sees only what the tools return. */
import * as D from '/src/brain/drape.js';
const R = homebot.robot, T = homebot.tools; window.D = D; window.fresh = async () => { window.D = await import('/src/brain/drape.js?v=' + Date.now()); }; window.R = R;
window.show = o => {
  const p = (Array.isArray(o) ? o : []).filter(q => q.image_url).pop();
  if (p) { const c = document.getElementById('dbg') || document.body.appendChild(Object.assign(document.createElement('canvas'), { id: 'dbg', width: 960, height: 512 })), g = c.getContext('2d'), i = new Image(); c.style = 'position:fixed;left:0;top:0;width:100vw;z-index:9999'; i.onload = () => { g.drawImage(i, 0, 0, 960, 512); g.font = '10px sans-serif'; for (let k = 50; k < 960; k += 50) { g.fillStyle = k % 100 ? '#ffffff40' : '#ffff0090'; g.fillRect(k, 0, 1, 512); g.fillRect(0, k, 960, 1); if (k % 100 === 0) { g.fillText(k, k + 2, 10); g.fillText(k, 2, k - 2); } } }; i.src = p.image_url; }
  return (typeof o === 'string' ? o : o.filter(q => q.text).map(q => q.text).join(' ')).slice(0, 700);
};
window.done = async (n = 25) => { for (let i = 0; i < 4 * n && (window.busy || !window.last); i++) await new Promise(r => setTimeout(r, 250)); return JSON.stringify([window.last, R.nipped?.gap, R.nipped?.deep, R.between('left', true), R.between('right', true), !!R.hold.left, !!R.hold.right]); };
window.act = async (n, a = {}) => { window.last = null; const t = performance.now(); try { window.last = show(await T.run(n, a)); } catch (e) { window.last = 'ERR ' + e.message; } window.last += ' ' + Math.round(performance.now() - t) / 1000 + 's'; };
window.mot = async g => { window.last = null; const t = performance.now(); let s; try { s = JSON.stringify(await R.run(g)); } catch (e) { s = 'ERR ' + e.message + (e.name === 'Error' ? '' : ' ' + (e.stack || '').slice(0, 200)); } show(await T.run('look', { cameras: ['head'] })); window.last = s + ' ' + Math.round(performance.now() - t) / 1000 + 's'; };
/** First steps in one go: map the room, take the cloth at that pixel, hold it up. */
window.air = async (side, x, y) => { window.last = null; const t = performance.now(); let s; try { s = JSON.stringify(await window.D.takeHung(R, T.eyes, side, await T.eyes.soft(x, y, R.hold[D.other(side)]?.tone))); } catch (e) { s = 'ERR ' + e.message + (e.name === 'SkillError' ? '' : ' ' + (e.stack || '').slice(0, 300)); } show(await T.run('look', { cameras: ['head'] })); window.last = `${s} nips ${JSON.stringify(R.nips)} went ${JSON.stringify(R.went?.slice(-4))} ` + Math.round(performance.now() - t) / 1000 + 's'; };
window.chain = async (...steps) => { window.last = null; window.busy = 1; const all = []; for (const f of steps) { await f(); all.push((window.last || '').slice(0, 170)); const bad = /ERR|"ok":false/.test(window.last); window.last = null; if (bad) break; } window.busy = 0; window.last = all.join(" | "); };
window.more = (h, x, y) => chain(() => act('grab_cloth', { hand: h, x, y }), () => mot(window.D.holdUp(R, h)));
window.swap = (h, x, y) => chain(() => air(h, x, y), () => mot(window.D.holdUp(R, h)));
