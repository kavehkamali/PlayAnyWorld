/** What a saved skill may say: nothing about sizes or places of a room. Used by the local server and by the web page alike. */
export const KINDS = ['robot', 'places', 'tasks'];
const BODY = /\b(hands?|thumbs?|fingers?|fingertips?|grips?|palms?|wrists?|arms?|elbows?|shoulders?|waist|head|cameras?|lens(es)?|motors?|joints?|wheels?|lift|base|robot|torque)\b/i;
const ROOM = /\b(rooms?|floors?|walls?|doors?|windows?|counters?|worktops?|tables?|shel(f|ves)|sinks?|stoves?|hobs?|ovens?|fridges?|cupboards?|cabinets?|drawers?|baskets?|islands?|chairs?|stools?|washers?|machines?|heading|pixels?|coordinates?|map)\b/i;
const NUMBER = /\d|[×÷=±°%]|\b(one|two|three|four|five|six|seven|eight|nine|ten|eleven|twelve|twenty|thirty|forty|fifty|sixty|ninety|hundred|half|quarter|a|few|several)\s+(and a half\s+)?(milli|centi)?(met(re|er)s?|mm|cm|inch(es)?|feet|foot|degrees?|steps?)\b/i;
const WHERE = /\b(coordinates?|heading|left of|right of|to the (left|right)|on the (left|right)|(left|right|far|near|back|front)(most)? (side|end|corner|edge|wall)|next to|beside|between|behind|in front of|opposite|corner|north|south|east|west|metres?|meters?|centimet(re|er)s?|millimet(re|er)s?|inches|feet)\b/i;
/** Why a skill may not be saved, or null when it is fine. */
export function problem({ kind, name, title, when, lines }) {
  if (!KINDS.includes(kind)) return 'kind must be robot, places or tasks.'; if (!/^[a-z][a-z-]{2,40}$/.test(name || '')) return 'name must be short lower-case words joined by hyphens, without digits.';
  if (!title || !when || !Array.isArray(lines) || !lines.length) return 'title, when and at least one line are needed.'; const all = [title, when, ...lines]; if (all.some(t => typeof t !== 'string' || /[\n\r]|<!--/.test(t)) || all.join('').length > 1800 || lines.length > 14) return 'Keep it to at most 14 single lines and 1800 characters.';
  for (const t of all) {
    if (kind === 'robot') { if (NUMBER.test(t) && (ROOM.test(t) || WHERE.test(t))) return `Numbers may only describe the robot itself, not a room or a place: "${t}"`; if (/\d/.test(t) && !BODY.test(t)) return `A line with a number must say which part of the robot it is about: "${t}"`; }
    else { const m = NUMBER.exec(t) || WHERE.exec(t); if (m) return `No numbers, sizes or positions of the room or of things in it. Leave out "${m[0]}" in: "${t}"`; }
  }
  return null;
}
/** The skills as Astra gets them, in full. */
export const offer = G => ({ ids: G.map(s => `${s.kind}/${s.name}`), text: '\n\n' + (G.map(s => `[${s.kind}/${s.name}] ${s.title}. Use: ${s.when}\n${s.lines.map(l => '- ' + l).join('\n')}`).join('\n\n') || 'No skills yet.') });
