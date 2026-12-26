/** Records a run as positions of all joints and plays it back for the person, in the same room. World side only. */
const STEP = 1 / 12;
export class Tape {
  constructor(plant, robot, room) { Object.assign(this, { P: plant, R: robot, room, frames: [], notes: [], on: false }); }
  start(text) { this.frames = []; this.notes = [{ t: 0, you: text }]; this.t0 = this.R.time; this.next = 0; this.on = true; }
  stop(result) { this.on = false; this.result = result; return this; }
  now() { return this.R.time - this.t0; }
  note(n) { if (this.on) this.notes.push({ t: +this.now().toFixed(2), ...n }); }
  tick() { if (!this.on) return; const t = this.now(); if (t < this.next) return; this.next += STEP; this.frames.push(Int16Array.from(this.P.data.qpos, v => Math.max(-32767, Math.min(32767, Math.round(v * 5000))))); }
  /** One file: a line of JSON, then the joints, each frame as the difference to the one before. */
  save(more = {}) {
    const n = this.P.model.nq, head = new TextEncoder().encode(JSON.stringify({ room: this.room, nq: n, step: STEP, frames: this.frames.length, notes: this.notes, result: this.result, ...more }) + '\n'), out = new Int16Array(this.frames.length * n);
    let was = new Int16Array(n); this.frames.forEach((f, i) => { for (let k = 0; k < n; k++) out[i * n + k] = f[k] - was[k]; was = f; }); return new Blob([head, new Uint8Array(out.buffer)]);
  }
}
export class Player {
  constructor(plant, buffer) { const b = new Uint8Array(buffer), cut = b.indexOf(10); this.head = JSON.parse(new TextDecoder().decode(b.subarray(0, cut))); const n = this.head.nq; if (n !== plant.model.nq) throw Error('This recording belongs to another room.'); this.d = new Int16Array(b.slice(cut + 1).buffer); for (let i = n; i < this.d.length; i++) this.d[i] += this.d[i - n]; this.P = plant; this.t = 0; this.speed = 1; this.seen = 0; this.long = (this.head.frames - 1) * this.head.step; }
  advance(dt) { this.t = Math.min(this.long, this.t + dt * this.speed); this.show(); const out = []; while (this.seen < this.head.notes.length && this.head.notes[this.seen].t <= this.t) out.push(this.head.notes[this.seen++]); return out; }
  seek(t) { this.t = Math.max(0, Math.min(this.long, t)); this.seen = this.head.notes.findIndex(n => n.t > this.t); if (this.seen < 0) this.seen = this.head.notes.length; this.show(); return this.head.notes.slice(0, this.seen); }
  show() { const n = this.head.nq, u = this.t / this.head.step, i = Math.min(this.head.frames - 1, Math.floor(u)), j = Math.min(this.head.frames - 1, i + 1), k = u - i, q = this.P.data.qpos; for (let a = 0; a < n; a++) q[a] = (this.d[i * n + a] * (1 - k) + this.d[j * n + a] * k) / 5000; this.P.mj.mj_forward(this.P.model, this.P.data); }
  get over() { return this.t >= this.long; }
}
