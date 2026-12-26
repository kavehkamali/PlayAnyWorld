import * as THREE from 'three';
import { enhance } from './materials.js';
const DYE = { towel_sand: '#f1ece1', towel_sage: '#8ea888', towel_clay: '#c4623f', towel_blue: '#4c7391', towel_big: '#d9b48a', shirt: '#7fa3ad', trousers: '#4a5668' }, TILE = { terry: 3, waffle: 4, linen: 3 };
/** Albedo of one whole towel: the scanned weave made stronger, with woven stripes near the ends, a loose check and stitched hems. */
function weave(c, scan, k) {
  const n = 1024, e = Object.assign(document.createElement('canvas'), { width: n, height: n }), x = e.getContext('2d', { willReadFrequently: true }), s = n / k; for (let j = 0; j < k; j++) for (let i = 0; i < k; i++) x.drawImage(scan, i * s, j * s, s + 1, s + 1);
  const I = x.getImageData(0, 0, n, n), d = I.data; let m = 0; for (let i = 0; i < d.length; i += 4) m += d[i] + d[i + 1] + d[i + 2]; m /= d.length * .75;
  const band = (v, a, w) => Math.max(0, 1 - Math.max(0, Math.abs(v - a) - w) / .0025), plan = { terry: v => .5 * Math.max(band(v, .13, .022), band(v, .175, .005), band(v, .085, .005)), waffle: v => .32 * band((v * 7) % 1, .5, .07), linen: v => .42 * Math.max(band(v, .1, .012), band(v, .15, .004), band(v, .17, .004)) }[c.fabric] || (() => 0);
  for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) { const o = 4 * (j * n + i), u = i / n, v = j / n, ev = Math.min(v, 1 - v), eu = Math.min(u, 1 - u), t = (d[o] + d[o + 1] + d[o + 2]) / 3 / m, hem = Math.min(eu, ev); let q = .84 * Math.max(.25, 1 + 2.4 * (t - 1)); q *= 1 - Math.max(plan(c.fabric === 'waffle' ? v : ev), c.fabric === 'waffle' ? plan(u) : 0); if (hem < .022) q *= .9; if (Math.abs(hem - .022) < .0022) q *= .55; q = Math.min(255, 255 * q); d[o] = d[o + 1] = d[o + 2] = q; }
  x.putImageData(I, 0, 0); const t = new THREE.CanvasTexture(e); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 16; return t;
}
/** Draws one simulated cloth as a closed sheet with real thickness: front, back and hem. */
export class Fabric {
  constructor(c, tex, thick = .0044) {
    this.c = c; this.t = thick; const { nx, ny } = c, n = nx * ny, id = (i, j) => j * nx + i, uv = new Float32Array(4 * n), ix = [];
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) { const k = id(i, j); uv[2 * k] = uv[2 * (k + n)] = i / (nx - 1); uv[2 * k + 1] = uv[2 * (k + n) + 1] = j / (ny - 1); }
    const quad = (a, b, d, e) => ix.push(a, b, d, a, d, e);
    for (let j = 0; j < ny - 1; j++) for (let i = 0; i < nx - 1; i++) { const a = id(i, j), b = id(i + 1, j), d = id(i + 1, j + 1), e = id(i, j + 1); quad(a, b, d, e); quad(a + n, e + n, d + n, b + n); }
    const rim = []; for (let i = 0; i < nx - 1; i++) rim.push(id(i, 0)); for (let j = 0; j < ny - 1; j++) rim.push(id(nx - 1, j)); for (let i = nx - 1; i > 0; i--) rim.push(id(i, ny - 1)); for (let j = ny - 1; j > 0; j--) rim.push(id(0, j));
    rim.forEach((a, k) => { const b = rim[(k + 1) % rim.length]; quad(a, a + n, b + n, b); });
    const g = this.g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6 * n), 3).setUsage(THREE.DynamicDrawUsage)); g.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(6 * n), 3).setUsage(THREE.DynamicDrawUsage)); g.setAttribute('uv', new THREE.BufferAttribute(uv, 2)); g.setIndex(ix);
    const k = TILE[c.fabric] || 3, set = t => { const q = t.clone(); q.wrapS = q.wrapT = THREE.RepeatWrapping; q.repeat.set(k * c.w / .34, k * c.h / .34); q.anisotropy = 8; q.needsUpdate = true; return q; }, dye = new THREE.Color(DYE[c.name] || '#cfc4b0');
    this.mesh = new THREE.Mesh(g, enhance(new THREE.MeshPhysicalMaterial({ map: weave(c, tex[c.fabric].map.image, k), normalMap: set(tex[c.fabric].nor), normalScale: new THREE.Vector2(2.6, 2.6), color: dye, roughness: .96, sheen: .55, sheenRoughness: .7, sheenColor: dye.clone().lerp(new THREE.Color('#fff'), .5) }))); this.mesh.castShadow = this.mesh.receiveShadow = true; this.mesh.frustumCulled = false; this.N = new Float32Array(3 * n);
  }
  update() {
    const { c, N, g, t } = this, x = c.x, { nx, ny } = c, n = nx * ny, P = g.attributes.position.array, Q = g.attributes.normal.array;
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
      const k = j * nx + i, a = 3 * (i ? k - 1 : k), b = 3 * (i < nx - 1 ? k + 1 : k), d = 3 * (j ? k - nx : k), e = 3 * (j < ny - 1 ? k + nx : k), ux = x[b] - x[a], uy = x[b + 1] - x[a + 1], uz = x[b + 2] - x[a + 2], vx = x[e] - x[d], vy = x[e + 1] - x[d + 1], vz = x[e + 2] - x[d + 2];
      let p = uy * vz - uz * vy, q = uz * vx - ux * vz, r = ux * vy - uy * vx; const l = Math.hypot(p, q, r) || 1; p /= l; q /= l; r /= l; const edge = i === 0 || j === 0 || i === nx - 1 || j === ny - 1 ? .55 : .5, h = t * edge, o = 3 * k, w = 3 * (k + n);
      P[o] = x[o] + p * h; P[o + 1] = x[o + 1] + q * h; P[o + 2] = x[o + 2] + r * h; P[w] = x[o] - p * h; P[w + 1] = x[o + 1] - q * h; P[w + 2] = x[o + 2] - r * h; Q[o] = p; Q[o + 1] = q; Q[o + 2] = r; Q[w] = -p; Q[w + 1] = -q; Q[w + 2] = -r;
    }
    g.attributes.position.needsUpdate = g.attributes.normal.needsUpdate = true;
  }
}
/** Draws a sewn garment: any triangle sheet (c.faces: three point numbers each, c.uv: two numbers per point), again with real thickness. */
export class Garment {
  constructor(c, tex, thick = .0036) {
    this.c = c; this.t = thick; const n = this.n = c.x.length / 3, F = c.faces, ix = [], edges = new Map(), uv = new Float32Array(4 * n); uv.set(c.uv); uv.set(c.uv, 2 * n);
    for (let f = 0; f < F.length; f += 3) { const T = [F[f], F[f + 1], F[f + 2]]; ix.push(...T, T[0] + n, T[2] + n, T[1] + n); for (let k = 0; k < 3; k++) { const a = T[k], b = T[(k + 1) % 3], key = a < b ? a * n + b : b * n + a; edges.has(key) ? edges.set(key, null) : edges.set(key, [a, b]); } }
    for (const e of edges.values()) if (e) { const [a, b] = e; ix.push(a, a + n, b + n, a, b + n, b); } // hems along open edges
    const g = this.g = new THREE.BufferGeometry(), buf = () => new THREE.BufferAttribute(new Float32Array(6 * n), 3).setUsage(THREE.DynamicDrawUsage); g.setAttribute('position', buf()); g.setAttribute('normal', buf()); g.setAttribute('uv', new THREE.BufferAttribute(uv, 2)); g.setIndex(ix);
    const k = (TILE[c.fabric] || 3) * 1.4, set = t => { const q = t.clone(); q.wrapS = q.wrapT = THREE.RepeatWrapping; q.repeat.set(k, k); q.anisotropy = 8; q.needsUpdate = true; return q; }, dye = new THREE.Color(DYE[c.name] || '#cfc4b0');
    this.mesh = new THREE.Mesh(g, enhance(new THREE.MeshPhysicalMaterial({ map: weave({ ...c, fabric: 'plain' }, tex[c.fabric].map.image, Math.round(k)), normalMap: set(tex[c.fabric].nor), normalScale: new THREE.Vector2(1.8, 1.8), color: dye, roughness: .95, sheen: .4, sheenRoughness: .7, sheenColor: dye.clone().lerp(new THREE.Color('#fff'), .5) }))); this.mesh.castShadow = this.mesh.receiveShadow = true; this.mesh.frustumCulled = false; this.N = new Float32Array(3 * n);
  }
  update() {
    const { c, N, g, n } = this, x = c.x, F = c.faces, P = g.attributes.position.array, Q = g.attributes.normal.array, h = this.t / 2; N.fill(0);
    for (let f = 0; f < F.length; f += 3) { const a = 3 * F[f], b = 3 * F[f + 1], d = 3 * F[f + 2], ux = x[b] - x[a], uy = x[b + 1] - x[a + 1], uz = x[b + 2] - x[a + 2], vx = x[d] - x[a], vy = x[d + 1] - x[a + 1], vz = x[d + 2] - x[a + 2], p = uy * vz - uz * vy, q = uz * vx - ux * vz, r = ux * vy - uy * vx; for (const o of [a, b, d]) { N[o] += p; N[o + 1] += q; N[o + 2] += r; } }
    for (let i = 0; i < 3 * n; i += 3) { const l = Math.hypot(N[i], N[i + 1], N[i + 2]) || 1; for (let k = 0; k < 3; k++) { const v = N[i + k] / l, o = i + k, w = o + 3 * n; P[o] = x[o] + v * h; P[w] = x[o] - v * h; Q[o] = v; Q[w] = -v; } }
    g.attributes.position.needsUpdate = g.attributes.normal.needsUpdate = true;
  }
}
