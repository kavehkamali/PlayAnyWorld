/** Prepares recorded runs for the web page: node tools/runs.js <result set>:<run id> … The pictures Astra got are left out; the cameras are drawn again during playback. */
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs'; import { execFileSync } from 'node:child_process';
const root = new URL('../', import.meta.url), out = new URL('public/runs/', root), list = []; mkdirSync(out, { recursive: true });
for (const a of process.argv.slice(2)) {
  const [set, id] = a.split(':'), b = readFileSync(new URL(`bench/tapes/${set}/${id}.bin`, root)), cut = b.indexOf(10), h = JSON.parse(b.subarray(0, cut)); h.notes = h.notes.map(({ pic, ...n }) => n); h.notes.push({ t: +((h.frames - 1) * h.step).toFixed(2) - .05, over: true });
  writeFileSync(new URL(id + '.bin', out), Buffer.concat([Buffer.from(JSON.stringify(h) + '\n'), b.subarray(cut + 1)])); if (!existsSync(new URL(id + '.jpg', out))) execFileSync('python3', ['-c', 'import sys;from PIL import Image;i=Image.open(sys.argv[1]);w,h=i.size;i.crop((int(w*.17),int(h*.1),int(w*.83),int(h*.86))).resize((360,240)).save(sys.argv[2],quality=80)', new URL(`bench/tapes/${set}/${id}.jpg`, root).pathname, new URL(id + '.jpg', out).pathname]);
  list.push({ id, text: h.notes[0].you, title: h.title, done: h.result.done, seconds: Math.round((h.frames - 1) * h.step), pic: true });
}
writeFileSync(new URL('list.json', out), JSON.stringify(list, null, 1)); console.log(list.length, 'runs');
