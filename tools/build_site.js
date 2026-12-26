/** Builds the public pages without a server: node tools/build_site.js. dist/ gets the project page, dist/play/ the playground. Uses relative addresses, so it works in any folder of any host. */
import { cpSync, mkdirSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs'; import { fileURLToPath } from 'node:url'; import { build } from 'vite';
import * as skills from '../server/skills.js';
const root = new URL('../', import.meta.url), at = p => fileURLToPath(new URL(p, root)), GYMS = /^gym_/;
rmSync(at('dist'), { recursive: true, force: true }); await build({ root: at('.'), configFile: false, mode: 'site', base: './', publicDir: false, define: { 'process.env': {} }, worker: { format: 'es' }, build: { outDir: at('dist/play'), emptyOutDir: true, target: 'esnext', chunkSizeWarningLimit: 4000 }, optimizeDeps: { exclude: ['@mujoco/mujoco'] }, logLevel: 'warn' });
cpSync(at('public'), at('dist/play'), { recursive: true, filter: f => !/\/scenes\/gym_|\.DS_Store/.test(f) });
const rooms = JSON.parse(readFileSync(at('public/scenes/list.json'))).filter(r => !GYMS.test(r.id)); writeFileSync(at('dist/play/scenes/list.json'), JSON.stringify(rooms));
/** What the robot starts with: its own skills, those of each room, and what it measured about its body in the gyms. */
const robot = JSON.parse(readFileSync(at('skills/robot/learned.json'))), all = new Map(); for (const r of rooms) for (const s of skills.list(r.id).filter(s => !s.refused)) all.set(`${s.kind}/${s.name}/${s.room ?? ''}`, { kind: s.kind, name: s.name, title: s.title, when: s.when, lines: s.lines, room: s.kind === 'robot' ? null : r.id, file: s.file });
writeFileSync(at('dist/play/starter.json'), JSON.stringify({ skills: [...all.values()], robot: robot.robot ?? robot, values: Object.fromEntries(Object.entries(robot.robot ?? robot).map(([k, v]) => [k, v.values ?? v])) }));
cpSync(at('page'), at('dist'), { recursive: true }); { const { table } = await import('./results.js'); writeFileSync(at('dist/index.html'), readFileSync(at('page/index.html'), 'utf8').replace('{{RESULTS}}', table())); } writeFileSync(at('dist/.nojekyll'), ''); console.log(readdirSync(at('dist/play')).join(' '), all.size, 'skills');
