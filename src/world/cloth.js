/**
 * Cloth simulation (extended position-based dynamics, small steps).
 * World side only: the robot brain never sees this. Hands hold cloth by friction between the fingers, never by attachment.
 */
const G = 9.81, CELL = .013, THICK = .0048; // m: usual mesh width and terry thickness, a towel's spec may say otherwise (cell, thick)
const TOW = .00004; // m per step, 2 cm/s
const MU = { cloth: .6, fixed: .35, robot: 1.3 }, VMAX = 2.2;
/** Shear give, bending rigidity in N m, mass in kg per square metre. */
const FABRIC = { terry: [6e-6, 5e-5, .42], waffle: [8e-6, 3.5e-5, .33], linen: [1e-5, 1.8e-5, .24] };
/**
 * Creases, as in cotton: fibres bent tighter than `yield` (1/m, a fold with a radius under 1 cm) slip past each other and stay bent. The part `keeps` of the
 * bend turns permanent with time constant `set` (s); it fades with `fade` (s) when the cloth is pulled flat. A crease only takes the spring away, it never pushes.
 */
const CREASE = { yield: 100, keeps: .85, set: .6, fade: 20 };
/** Finger pads: stiffness in N/m, the most force a finger motor gives in N, and where the pad presses besides its centre (m). */
/** k: bare rubber tips against each other; soft: one layer of cloth between them, layers give way one after the other (N/m). */
const GIVE = 1500; // N/m: how hard a held towel pulls back per metre of stretch
const PAD = { k: 2500, soft: 1200, damp: 10, max: 6, spots: [[0, 0], [.005, 0], [-.005, 0], [0, .005], [0, -.005]] };
const PLANE = 0, SPHERE = 2, CAPSULE = 3, ELLIPSOID = 4, CYLINDER = 5, BOX = 6;

let CX = 0, CY = 0, CZ = 0, QX = 0, QY = 0, QZ = 0, SK = 0, NX = 0, NY = 0, NZ = 0, ND = 0;
/** Push the point (X, Y, Z), which was at (px, py, pz) one step ago, out of shape o with friction. The correction lands in CX, CY, CZ. */
/** How far the pile is squashed: the spring force behind a contact, so it adds to what friction can hold. */
let PRESS = 0;
function probe(o, X0, Y0, Z0, P0, P1, P2, mu) {
  const M = o.now, W = o.was, s = o.s, type = o.type, dx = X0 - M[0], dy = Y0 - M[1], dz = Z0 - M[2];
  const lx = M[3] * dx + M[6] * dy + M[9] * dz, ly = M[4] * dx + M[7] * dy + M[10] * dz, lz = M[5] * dx + M[8] * dy + M[11] * dz; let gx = 0, gy = 0, gz = 0, depth;
  if (type === PLANE) { depth = SK - lz; gz = 1; }
  else if (type === CAPSULE) { const k = lz > s[1] ? lz - s[1] : lz < -s[1] ? lz + s[1] : 0, l = Math.sqrt(lx * lx + ly * ly + k * k) || 1e-9; depth = s[0] + SK - l; gx = lx / l; gy = ly / l; gz = k / l; }
  else if (type === BOX || type === CYLINDER) {
  const box = type === BOX, l = box ? 0 : Math.hypot(lx, ly) || 1e-9, qx = box ? Math.abs(lx) - s[0] : l - s[0], qy = box ? Math.abs(ly) - s[1] : -1, qz = Math.abs(lz) - (box ? s[2] : s[1]);
  const ux = box ? Math.sign(lx) || 1 : lx / l, uy = box ? 0 : ly / l;
  if (qx <= 0 && qy <= 0 && qz <= 0) { // inside: leave through the face it came through
  const wx = P0 - W[0], wy = P1 - W[1], wz = P2 - W[2], pz = Math.abs(W[5] * wx + W[8] * wy + W[11] * wz) - (box ? s[2] : s[1]), pX = W[3] * wx + W[6] * wy + W[9] * wz, pY = W[4] * wx + W[7] * wy + W[10] * wz, px = box ? Math.abs(pX) - s[0] : Math.hypot(pX, pY) - s[0], py = box ? Math.abs(pY) - s[1] : -1;
  const best = Math.max(px, py, pz); if (best === pz) { depth = SK - qz; gz = Math.sign(lz) || 1; } else if (best === px) { depth = SK - qx; gx = ux; gy = uy; } else { depth = SK - qy; gy = Math.sign(ly) || 1; }
  } else { const X = Math.max(qx, 0), Y = Math.max(qy, 0), Z = Math.max(qz, 0), l2 = Math.sqrt(X * X + Y * Y + Z * Z); depth = SK - l2; if (depth <= 0) return false; gx = X / l2 * ux; gy = box ? Y / l2 * (Math.sign(ly) || 1) : X / l2 * uy; gz = Z / l2 * (Math.sign(lz) || 1); }
  } else { const r = type === SPHERE ? [s[0], s[0], s[0]] : s, kx = lx / r[0], ky = ly / r[1], kz = lz / r[2], k0 = Math.sqrt(kx * kx + ky * ky + kz * kz) || 1e-9; let ax = kx / r[0], ay = ky / r[1], az = kz / r[2]; const k1 = Math.sqrt(ax * ax + ay * ay + az * az) || 1e-9; depth = SK - k0 * (k0 - 1) / k1; gx = ax / k1; gy = ay / k1; gz = az / k1; }
  if (depth <= 0) return false;
  const nx = M[3] * gx + M[4] * gy + M[5] * gz, ny = M[6] * gx + M[7] * gy + M[8] * gz, nz = M[9] * gx + M[10] * gy + M[11] * gz, D = Math.min(depth, .004);
  // where the touched surface point was one step ago
  const ox = W[0] + W[3] * lx + W[4] * ly + W[5] * lz, oy = W[1] + W[6] * lx + W[7] * ly + W[8] * lz, oz = W[2] + W[9] * lx + W[10] * ly + W[11] * lz;
  let sx = ox - P0, sy = oy - P1, sz = oz - P2;
  const sn = sx * nx + sy * ny + sz * nz; sx -= sn * nx; sy -= sn * ny; sz -= sn * nz; const sl = Math.sqrt(sx * sx + sy * sy + sz * sz), f = sl > 1e-9 ? Math.min(1, mu * (D + PRESS) / sl) : 0;
  NX = nx; NY = ny; NZ = nz; ND = D; const q = Math.min(D, Math.max(0, D + sn)); QX = nx * q; QY = ny * q; QZ = nz * q; // being pushed out must not leave the cloth with speed
  CX = nx * D - sx * f; CY = ny * D - sy * f; CZ = nz * D - sz * f; return true;
}

/**
 * Cloth squeezed between two surfaces: a slanted push that lies inside the friction cone is held by friction, so cloth is not squirted out from
 * under a round fingertip. (sx, sy, sz) is the normal of the other surface.
 */
function squeeze(sx, sy, sz, mu) {
  const down = -(NX * sx + NY * sy + NZ * sz) * ND; if (down <= 0) return;
  let tx = NX * ND + down * sx, ty = NY * ND + down * sy, tz = NZ * ND + down * sz; const t = Math.sqrt(tx * tx + ty * ty + tz * tz); if (t < 1e-9) return;
  const k = Math.min(1, mu * down / t); CX -= tx * k; CY -= ty * k; CZ -= tz * k;
}

const HIT = Array.from({ length: 24 }, () => ({}));
let TX = 0, TY = 0, TZ = 0;
/** How far the material of shape o at world point (X, Y, Z) moved during this step. */
function carry(o, X, Y, Z) {
  const M = o.now, W = o.was, dx = X - M[0], dy = Y - M[1], dz = Z - M[2], lx = M[3] * dx + M[6] * dy + M[9] * dz, ly = M[4] * dx + M[7] * dy + M[10] * dz, lz = M[5] * dx + M[8] * dy + M[11] * dz;
  TX = X - (W[0] + W[3] * lx + W[4] * ly + W[5] * lz); TY = Y - (W[1] + W[6] * lx + W[7] * ly + W[8] * lz); TZ = Z - (W[2] + W[9] * lx + W[10] * ly + W[11] * lz);
}

/** A world point in the frame of shape o, and back. */
const local = (o, X, Y, Z) => { const M = o.now, x = X - M[0], y = Y - M[1], z = Z - M[2]; return [M[3] * x + M[6] * y + M[9] * z, M[4] * x + M[7] * y + M[10] * z, M[5] * x + M[8] * y + M[11] * z]; };
const world = (o, [x, y, z]) => { const M = o.now; return [M[0] + M[3] * x + M[4] * y + M[5] * z, M[1] + M[6] * x + M[7] * y + M[8] * z, M[2] + M[9] * x + M[10] * y + M[11] * z]; };

let UX = 0, UY = 0, UZ = 0;
/** Shortest way from triangle (a, b, c) to point i in X, as a unit vector in UX, UY, UZ. Returns the distance. */
function pointTriangle(X, i, a, b, c) {
  const ax = X[a], ay = X[a + 1], az = X[a + 2], ex = X[b] - ax, ey = X[b + 1] - ay, ez = X[b + 2] - az, fx = X[c] - ax, fy = X[c + 1] - ay, fz = X[c + 2] - az, rx = X[i] - ax, ry = X[i + 1] - ay, rz = X[i + 2] - az;
  const d1 = ex * rx + ey * ry + ez * rz, d2 = fx * rx + fy * ry + fz * rz, ee = ex * ex + ey * ey + ez * ez, ef = ex * fx + ey * fy + ez * fz, ff = fx * fx + fy * fy + fz * fz, den = ee * ff - ef * ef; let v = 0, w = 0, inside = false;
  if (den > 1e-16) { v = (ff * d1 - ef * d2) / den; w = (ee * d2 - ef * d1) / den; inside = v >= 0 && w >= 0 && v + w <= 1; }
  if (!inside) { // nearest of the three sides
    let best = 1e9; const s = Math.max(0, Math.min(1, d1 / (ee || 1))), t = Math.max(0, Math.min(1, d2 / (ff || 1))), gx = fx - ex, gy = fy - ey, gz = fz - ez, u = Math.max(0, Math.min(1, ((rx - ex) * gx + (ry - ey) * gy + (rz - ez) * gz) / (gx * gx + gy * gy + gz * gz || 1)));
    for (let k = 0; k < 3; k++) { const V = k === 0 ? s : k === 1 ? 0 : 1 - u, W = k === 0 ? 0 : k === 1 ? t : u, x = rx - V * ex - W * fx, y = ry - V * ey - W * fy, z = rz - V * ez - W * fz, q = x * x + y * y + z * z; if (q < best) { best = q; v = V; w = W; } }
  }
  UX = rx - v * ex - w * fx; UY = ry - v * ey - w * fy; UZ = rz - v * ez - w * fz; const l = Math.sqrt(UX * UX + UY * UY + UZ * UZ); if (l > 1e-9) { UX /= l; UY /= l; UZ /= l; } return l;
}
/** The same from edge (c, d) to edge (a, b). */
function edgeEdge(X, a, b, c, d) {
  const px = X[b] - X[a], py = X[b + 1] - X[a + 1], pz = X[b + 2] - X[a + 2], qx = X[d] - X[c], qy = X[d + 1] - X[c + 1], qz = X[d + 2] - X[c + 2], rx = X[a] - X[c], ry = X[a + 1] - X[c + 1], rz = X[a + 2] - X[c + 2];
  const A = px * px + py * py + pz * pz || 1e-12, E = qx * qx + qy * qy + qz * qz || 1e-12, B = px * qx + py * qy + pz * qz, C = px * rx + py * ry + pz * rz, F = qx * rx + qy * ry + qz * rz, den = A * E - B * B;
  let s = den > 1e-7 * A * E ? Math.max(0, Math.min(1, (B * F - C * E) / den)) : 0, t = (B * s + F) / E; if (t < 0) { t = 0; s = Math.max(0, Math.min(1, -C / A)); } else if (t > 1) { t = 1; s = Math.max(0, Math.min(1, (B - C) / A)); }
  UX = rx + px * s - qx * t; UY = ry + py * s - qy * t; UZ = rz + pz * s - qz * t; const l = Math.sqrt(UX * UX + UY * UY + UZ * UZ); if (l > 1e-9) { UX /= l; UY /= l; UZ /= l; } return l;
}
/**
 * Cloth never passes through cloth. Two pieces that a plane separates before and after a step were apart all along, because points move on straight lines
 * within a step. So every close pair (point and triangle, edge and edge) keeps the direction that separates it. When that fails and no new direction works,
 * the two are moved apart, and as a last resort they do not move in this step. Works for any mesh and any thickness.
 * Sheets are cut into patches. Two patches that move together stay as far apart as they are, so only motion against each other calls for a new search.
 */
class Guard {
  constructor(sheets, tri, M) {
    this.M = M; this.x0 = new Float32Array(3 * M); this.stat = { builds: 0, pushed: 0, stopped: 0 }; const S = this.S = [], size = 7;
    for (const K of sheets) { const X = K.nx - 1, Y = K.ny - 1, a = Math.max(1, Math.round(X / size)), b = Math.max(1, Math.round(Y / size)); for (let j = 0; j < b; j++) for (let i = 0; i < a; i++) S.push(this.patch(K, tri, Math.round(i * X / a), Math.round((i + 1) * X / a), Math.round(j * Y / b), Math.round((j + 1) * Y / b))); }
    this.T = new Float64Array(3);
    this.move = new Float64Array(3 * S.length); this.wild = new Float64Array(S.length); this.mid = new Float64Array(3 * S.length); this.mid0 = new Float64Array(3 * S.length); this.dirty = new Uint8Array(S.length); this.home = Array.from({ length: M }, () => []); S.forEach((P, s) => P.own.forEach(i => this.home[i / 3].push(s))); // patches that changed in this round, and the patches of every point
    this.groups = []; for (let c = 0; c < S.length; c++) for (let e = c; e < S.length; e++) { const A = S[c].K, B = S[e].K, t = Math.min(A.thick, B.thick); this.groups.push({ c, e, sc: A.c, se: B.c, keep: t / 32, least: t / 160, quiet: t / 4, wide: .45 * Math.min(A.dx, A.dy, B.dx, B.dy), cap: 0, size: 0, ready: false, clear: 0, mark: 0, walk: 0, walk0: 0, step: -1, base: 0, ref: 0, base0: 0, ref0: 0, when: -1, small: 1, first: new Int32Array(10), sides: null, bad: [] }); }
  }
  room(G, cap) { const V = new Int32Array(4 * cap), n = new Float32Array(3 * cap), d = new Float32Array(cap), kind = new Uint8Array(cap); if (G.V) { V.set(G.V); n.set(G.n); d.set(G.d); kind.set(G.kind); } Object.assign(G, { cap, V, n, d, kind, order: new Int32Array(cap) }); }
  reset() { for (const G of this.groups) G.ready = false; }
  /** A block of cells, halved again and again down to single cells. Every point and edge belongs to one cell. */
  patch(K, tri, I0, I1, J0, J1) {
    const kid = [], leaf = [], X = K.nx - 1, Y = K.ny - 1, W = I1 - I0, grow = (i0, i1, j0, j1) => { const k = leaf.length; kid.push(-1, -1); leaf.push(-1); if (i1 - i0 === 1 && j1 - j0 === 1) { leaf[k] = (j0 - J0) * W + i0 - I0; return k; } if ((i1 - i0) * K.dx >= (j1 - j0) * K.dy && i1 - i0 > 1 || j1 - j0 === 1) { const m = (i0 + i1) >> 1; kid[2 * k] = grow(i0, m, j0, j1); kid[2 * k + 1] = grow(m, i1, j0, j1); } else { const m = (j0 + j1) >> 1; kid[2 * k] = grow(i0, i1, j0, m); kid[2 * k + 1] = grow(i0, i1, m, j1); } return k; };
    grow(I0, I1, J0, J1); const points = [], edges = [], tris = [], corner = [], own = [];
    for (let j = J0; j < J1; j++) for (let i = I0; i < I1; i++) { const a = K.o + j * K.nx + i, b = a + 1, c = a + K.nx, d = c + 1, I = i === X - 1, J = j === Y - 1, t = 3 * (K.t0 + 2 * (j * X + i)); corner.push(3 * a); points.push([a, ...(I ? [b] : []), ...(J ? [c] : []), ...(I && J ? [d] : [])].map(v => 3 * v)); edges.push([a, b, a, c, ...((i + j) & 1 ? [a, d] : [b, c]), ...(I ? [b, d] : []), ...(J ? [c, d] : [])].map(v => 3 * v)); tris.push(Array.from(tri.subarray(t, t + 6), v => 3 * v)); }
    for (let j = J0; j <= J1; j++) for (let i = I0; i <= I1; i++) own.push(3 * (K.o + j * K.nx + i));
    return { K, W, kid: Int32Array.from(kid), leaf: Int32Array.from(leaf), nodes: leaf.length, points, edges, tris, corner: Int32Array.from(corner), row: 3 * K.nx, own: Int32Array.from(own), n: own.length, at: new Float32Array(6), seen: -1 };
  }
  /** Box around a patch in the state x0. */
  around(P) { const X = this.x0, L = P.own, b = P.at; if (P.seen === this.now) return b; P.seen = this.now; b[0] = b[1] = b[2] = 1e9; b[3] = b[4] = b[5] = -1e9; for (let k = 0; k < L.length; k++) for (let i = 0; i < 3; i++) { const v = X[L[k] + i]; if (v < b[i]) b[i] = v; if (v > b[i + 3]) b[i + 3] = v; } return b; }
  /**
   * All pairs of group G that can meet soon. Every point gets a radius, how far it may go until the next search: more where the cloth is fast, little where it
   * lies still. Pairs that already cross (a badly stored heap) are left alone.
   */
  build(G, X, awake) {
    const { c, e, first } = G, x0 = this.x0, one = c === e, S = this.S; G.ready = true; G.size = 0; G.clear = 0;
    if (!one) { const a = this.around(S[c]), b = this.around(S[e]); let q = 0; for (let i = 0; i < 3; i++) { const g = Math.max(a[i] - b[i + 3], b[i] - a[i + 3], 0); q += g * g; } q = Math.sqrt(q) - G.keep; if (q > 2 * G.quiet && q > 1.5 * (G.walk - G.walk0)) { G.clear = q; G.mark = G.walk0; return; } }
    this.stat.builds++; if (!G.cap) this.room(G, 256); G.sides ??= (one ? [c] : [c, e]).map(k => ({ P: S[k], from: new Float32Array(3 * S[k].n), rad: new Float32Array(S[k].n), box: new Float32Array(6 * S[k].nodes), far: new Float32Array(S[k].tris.length), flat: new Float32Array(5 * S[k].tris.length) }));
    this.drift(G, awake, true); const [T0, T1, T2] = this.T; this.G = G; G.mid ??= new Float64Array(3); for (let k = 0; k < 3; k++) G.mid[k] = this.mid0[3 * c + k] + this.mid0[3 * e + k]; G.small = 1;
    for (const D of G.sides) {
      const { P, from: F, rad: Q, box, far, flat: L } = D, { own, kid, leaf, nodes, corner, row, W } = P, live = awake[P.K.c];
      for (let k = 0; k < own.length; k++) { const i = own[k], p = x0[i], q = x0[i + 1], r = x0[i + 2], a = (live ? X[i] - p : 0) - T0, b = (live ? X[i + 1] - q : 0) - T1, d = (live ? X[i + 2] - r : 0) - T2, l = Math.sqrt(a * a + b * b + d * d); F[3 * k] = p; F[3 * k + 1] = q; F[3 * k + 2] = r; Q[k] = Math.max(1.05 * l + G.keep, G.quiet + Math.min(G.wide, 10 * l)); if (Q[k] < G.small) G.small = Q[k]; }
      for (let k = nodes - 1; k >= 0; k--) { const u = 6 * k, q = leaf[k]; if (q < 0) { const a = 6 * kid[2 * k], b = 6 * kid[2 * k + 1]; for (let i = 0; i < 3; i++) { const A = box[a + i], B = box[b + i], C = box[a + 3 + i], D = box[b + 3 + i]; box[u + i] = A < B ? A : B; box[u + 3 + i] = C > D ? C : D; } }
        else { const a = corner[q], b = a + 3, d = a + row, f = d + 3, z = ((q / W) | 0) * (W + 1) + q % W, w = W + 1, R = far[q] = Math.max(Q[z], Q[z + 1], Q[z + w], Q[z + w + 1]); for (let i = 0; i < 3; i++) { const A = x0[a + i], B = x0[b + i], C = x0[d + i], D = x0[f + i]; let l = A < B ? A : B, h = A < B ? B : A; if (C < l) l = C; else if (C > h) h = C; if (D < l) l = D; else if (D > h) h = D; box[u + i] = l - R; box[u + 3 + i] = h + R; }
          // the cell's own plane, and how far its corners stick out of it: layers lying on each other are told apart by it at once
          const ax = x0[f] - x0[a], ay = x0[f + 1] - x0[a + 1], az = x0[f + 2] - x0[a + 2], bx = x0[d] - x0[b], by = x0[d + 1] - x0[b + 1], bz = x0[d + 2] - x0[b + 2]; let nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx; const g = 1 / (Math.sqrt(nx * nx + ny * ny + nz * nz) || 1); nx *= g; ny *= g; nz *= g;
          const A = nx * x0[a] + ny * x0[a + 1] + nz * x0[a + 2], B = nx * x0[b] + ny * x0[b + 1] + nz * x0[b + 2], v = 5 * q; L[v] = nx; L[v + 1] = ny; L[v + 2] = nz; L[v + 3] = A < B ? A : B; L[v + 4] = A < B ? B : A; } }
    }
    const A = G.sides[0], B = one ? A : G.sides[1]; this.A = A.P; this.B = B.P; this.P = A.box; this.Q = B.box; this.FA = A.far; this.FB = B.far; this.LA = A.flat; this.LB = B.flat; this.cross(0, 0);
    // pairs that will meet first come first, so that a quiet step looks at few
    const { size, d, order } = G, slot = q => d[q] <= 0 ? 0 : Math.min(8, (d[q] * 8) | 0), at = (this.at ??= new Int32Array(10)); first.fill(0); for (let q = 0; q < size; q++) first[slot(q) + 1]++; for (let k = 1; k < 10; k++) first[k] += first[k - 1]; at.set(first); for (let q = 0; q < size; q++) order[at[slot(q)]++] = q;
  }
  cross(a, b) {
    const { A, B, P, Q } = this; if (A === B && a === b) { if (A.leaf[a] >= 0) { this.cells(A.leaf[a], A.leaf[a], a, a); return; } const l = A.kid[2 * a], r = A.kid[2 * a + 1]; this.cross(l, l); this.cross(r, r); this.cross(l, r); return; }
    const p = 6 * a, q = 6 * b; if (P[p] > Q[q + 3] || Q[q] > P[p + 3] || P[p + 1] > Q[q + 4] || Q[q + 1] > P[p + 4] || P[p + 2] > Q[q + 5] || Q[q + 2] > P[p + 5]) return;
    const la = A.leaf[a], lb = B.leaf[b]; if (la >= 0 && lb >= 0) { this.cells(la, lb, a, b); return; }
    if (lb >= 0 || (la < 0 && a <= b)) { this.cross(A.kid[2 * a], b); this.cross(A.kid[2 * a + 1], b); } else { this.cross(a, B.kid[2 * b]); this.cross(a, B.kid[2 * b + 1]); }
  }
  /** Is the cell with first corner i farther than m from the plane of cell q? */
  beyond(L, q, i, row, m) {
    const X = this.x0, v = 5 * q, x = L[v], y = L[v + 1], z = L[v + 2], j = i + row, A = x * X[i] + y * X[i + 1] + z * X[i + 2], B = x * X[i + 3] + y * X[i + 4] + z * X[i + 5], C = x * X[j] + y * X[j + 1] + z * X[j + 2], D = x * X[j + 3] + y * X[j + 4] + z * X[j + 5];
    const lo = L[v + 3] - m, hi = L[v + 4] + m; return (A > hi && B > hi && C > hi && D > hi) || (A < lo && B < lo && C < lo && D < lo);
  }
  cells(a, b, ka, kb) {
    const { A, B, x0: X, P, Q } = this, same = A === B && a === b, p = 6 * ka, q = 6 * kb, ra = this.FA[a], rb = this.FB[b], m = this.m = ra + rb; if (!same && (this.beyond(this.LA, a, B.corner[b], B.row, m) || this.beyond(this.LB, b, A.corner[a], A.row, m))) return;
    const x0 = Q[q] - ra, y0 = Q[q + 1] - ra, z0 = Q[q + 2] - ra, x1 = Q[q + 3] + ra, y1 = Q[q + 4] + ra, z1 = Q[q + 5] + ra, X0 = P[p] - rb, Y0 = P[p + 1] - rb, Z0 = P[p + 2] - rb, X1 = P[p + 3] + rb, Y1 = P[p + 4] + rb, Z1 = P[p + 5] + rb;
    let L = A.points[a], T = B.tris[b]; for (let i = 0; i < L.length; i++) { const v = L[i]; if (X[v] < x0 || X[v] > x1 || X[v + 1] < y0 || X[v + 1] > y1 || X[v + 2] < z0 || X[v + 2] > z1) continue; this.add(0, v, T[0], T[1], T[2]); this.add(0, v, T[3], T[4], T[5]); }
    if (!same) { L = B.points[b]; T = A.tris[a]; for (let i = 0; i < L.length; i++) { const v = L[i]; if (X[v] < X0 || X[v] > X1 || X[v + 1] < Y0 || X[v + 1] > Y1 || X[v + 2] < Z0 || X[v + 2] > Z1) continue; this.add(0, v, T[0], T[1], T[2]); this.add(0, v, T[3], T[4], T[5]); } }
    const E = A.edges[a], F = B.edges[b]; for (let i = 0; i < E.length; i += 2) { const u = E[i], v = E[i + 1]; if ((X[u] < x0 && X[v] < x0) || (X[u] > x1 && X[v] > x1) || (X[u + 1] < y0 && X[v + 1] < y0) || (X[u + 1] > y1 && X[v + 1] > y1) || (X[u + 2] < z0 && X[v + 2] < z0) || (X[u + 2] > z1 && X[v + 2] > z1)) continue; for (let j = same ? i + 2 : 0; j < F.length; j += 2) this.add(1, u, v, F[j], F[j + 1]); }
  }
  add(kind, a, b, c, d) {
    const X = this.x0, m = this.m;
    if (kind) { if (a === c || a === d || b === c || b === d) return; for (let k = 0; k < 3; k++) { const A = X[a + k], B = X[b + k], C = X[c + k], D = X[d + k]; if ((A < B ? A : B) - (C > D ? C : D) > m || (C < D ? C : D) - (A > B ? A : B) > m) return; } }
    else { if (a === b || a === c || a === d) return; for (let k = 0; k < 3; k++) { const A = X[a + k], B = X[b + k] - A, C = X[c + k] - A, D = X[d + k] - A; if ((B > m && C > m && D > m) || (B < -m && C < -m && D < -m)) return; } }
    const l = kind ? edgeEdge(X, a, b, c, d) : pointTriangle(X, a, b, c, d); if (l > m || l < 1e-6) return;
    const G = this.G; if (G.size >= G.cap) this.room(G, 2 * G.cap); const q = G.size++, v = 4 * q; G.V[v] = a; G.V[v + 1] = b; G.V[v + 2] = c; G.V[v + 3] = d; G.kind[q] = kind; G.d[q] = (l - G.keep) / m; G.n[3 * q] = UX; G.n[3 * q + 1] = UY; G.n[3 * q + 2] = UZ;
  }
  /** Gap between the two parts of pair q along its direction in X; hi and lo are the points that meet first. */
  gap(G, X, q) {
    const V = G.V, v = 4 * q, n = G.n, x = n[3 * q], y = n[3 * q + 1], z = n[3 * q + 2], a = V[v], b = V[v + 1], c = V[v + 2], d = V[v + 3], A = X[a] * x + X[a + 1] * y + X[a + 2] * z, B = X[b] * x + X[b + 1] * y + X[b + 2] * z, C = X[c] * x + X[c + 1] * y + X[c + 2] * z, D = X[d] * x + X[d + 1] * y + X[d + 2] * z;
    if (G.kind[q]) { this.hi = A < B ? a : b; this.lo = C > D ? c : d; return (A < B ? A : B) - (C > D ? C : D); } this.hi = a; const m = B > C ? B : C; this.lo = D > m ? d : B > C ? b : c; return A - (D > m ? D : m);
  }
  /** Motion that both patches of a group share, in this step (now) or since the last search: it brings nothing together. Goes to T. */
  drift(G, awake, now) {
    const { T, mid, mid0 } = this; T[0] = T[1] = T[2] = 0; if (!awake[G.sc] || !awake[G.se]) return; const c = 3 * G.c, e = 3 * G.e, m = G.mid;
    for (let k = 0; k < 3; k++) T[k] = (mid[c + k] + mid[e + k] - (now ? mid0[c + k] + mid0[e + k] : m[k])) / 2;
  }
  /** How much of its radius the busiest point has used up since the last search; above 1 the list no longer holds. */
  used(G, X, awake) {
    this.drift(G, awake, false); const [T0, T1, T2] = this.T; let most = 0;
    for (const { P, from: F, rad: Q } of G.sides) { if (!awake[P.K.c]) continue; const L = P.own; for (let k = 0, f = 0; k < L.length; k++, f += 3) { const i = L[k], a = X[i] - F[f] - T0, b = X[i + 1] - F[f + 1] - T1, c = X[i + 2] - F[f + 2] - T2, r = Q[k], q = (a * a + b * b + c * c) / (r * r); if (q > most) most = q; } } return Math.sqrt(most);
  }
  /** Measure, and keep the last measure from before this step: one taken in the middle of a step is void as soon as the step is changed. */
  exact(G, X, awake) { if (G.when !== this.now) { G.base0 = G.base; G.ref0 = G.ref; } G.when = this.now; G.ref = G.walk; return G.base = this.used(G, X, awake); }
  /** How much closer the two patches of a group can have come in this step at most: motion they share does not count. */
  nearer(G) {
    const { move: M, wild } = this, c = 3 * G.c, e = 3 * G.e, a = M[c] - M[e], b = M[c + 1] - M[e + 1], d = M[c + 2] - M[e + 2]; if (G.step !== this.now) { G.step = this.now; G.walk0 = G.walk; }
    G.walk = G.walk0 + 1.0001 * (Math.sqrt(a * a + b * b + d * d) + wild[G.c] + wild[G.e]);
  }
  /** For each changed patch: how its middle moved in this step, how far a point strays from that at most, and where the middle is. */
  stride(X, first) {
    const { S, x0, mid, mid0, move, wild } = this; for (let s = 0; s < S.length; s++) {
      if (!this.dirty[s]) continue; const L = S[s].own, n = L.length, z = 3 * s; let m = 0, u = 0, v = 0, w = 0; for (let k = 0; k < n; k++) { const i = L[k]; u += X[i] - x0[i]; v += X[i + 1] - x0[i + 1]; w += X[i + 2] - x0[i + 2]; }
      u /= n; v /= n; w /= n; for (let k = 0; k < n; k++) { const i = L[k], a = X[i] - x0[i] - u, b = X[i + 1] - x0[i + 1] - v, c = X[i + 2] - x0[i + 2] - w, q = a * a + b * b + c * c; if (q > m) m = q; } wild[s] = Math.sqrt(m); move[z] = u; move[z + 1] = v; move[z + 2] = w;
      if (first) { let a = 0, b = 0, c = 0; for (let k = 0; k < n; k++) { const i = L[k]; a += x0[i]; b += x0[i + 1]; c += x0[i + 2]; } mid0[z] = a / n; mid0[z + 1] = b / n; mid0[z + 2] = c / n; } mid[z] = mid0[z] + u; mid[z + 1] = mid0[z + 1] + v; mid[z + 2] = mid0[z + 2] + w;
    }
  }
  /** Pairs that nothing separates after the step from x0 to X go to G.bad. */
  look(G, X, awake, least) {
    const { x0 } = this, bad = G.bad; bad.length = 0; this.nearer(G); if (G.ready && G.clear) { if (G.walk - G.mark < G.clear) return 0; G.ready = false; } let used = 2;
    if (G.ready) { // the path walked since the last measure is a safe guess, and it is measured again only when that runs out
      if (G.when === this.now) { G.base = G.base0; G.ref = G.ref0; G.when = -1; }
      used = G.base + (G.walk - G.ref) / (2 * G.small); if (used > 1 || (G.size > 60 && used > .15)) used = this.exact(G, X, awake);
    }
    if (used > 1) { this.build(G, X, awake); if (G.clear) return 0; G.base = 0; G.ref = G.walk0; G.when = -1; used = this.exact(G, X, awake); }
    if (!G.size) return 0;
    const { first, order, n, V, kind } = G; for (let b = 0; b < 9 && b / 8 <= used + 1e-4; b++) for (let k = first[b]; k < first[b + 1]; k++) {
      const q = order[k]; if (this.gap(G, X, q) >= least) continue; const v = 4 * q; if (kind[q]) edgeEdge(x0, V[v], V[v + 1], V[v + 2], V[v + 3]); else pointTriangle(x0, V[v], V[v + 1], V[v + 2], V[v + 3]); n[3 * q] = UX; n[3 * q + 1] = UY; n[3 * q + 2] = UZ; if (this.gap(G, X, q) < least) bad.push(q);
    }
    return bad.length;
  }
  /** x0 is free of crossings; change X so that it is as well. After the first round only pairs with a patch that was moved since are looked at again. */
  hold(X, awake) {
    const { x0, stat } = this, of = this.of; this.now = (this.now ?? 0) + 1; const live = this.groups.filter(G => awake[G.sc] || awake[G.se]), { dirty, home } = this, moved = i => { const h = home[i / 3]; for (let k = 0; k < h.length; k++) dirty[h[k]] = 1; }; dirty.fill(1);
    for (let round = 0; ; round++) {
      this.stride(X, !round); let total = 0; for (const G of live) if (!dirty[G.c] && !dirty[G.e]) G.bad.length = 0; else total += this.look(G, X, awake, round >= 4 ? G.least : round ? G.least * 2 : G.keep); if (!total) return;
      dirty.fill(0); for (const G of live) if (G.bad.length) dirty[G.c] = dirty[G.e] = 1;
      if (round < 4) { stat.pushed += total; for (let it = 0; it < 6; it++) { let left = 0; for (const G of live) for (const q of G.bad) { const f = 3 * q, n = G.n; for (let k = 0; k < 3; k++) { const g = this.gap(G, X, q); if (g >= G.keep) break; left++; const a = this.hi, b = this.lo, wa = awake[of[a / 3]], wb = awake[of[b / 3]], s = (G.keep * 1.1 - g) / (wa + wb); if (wa) { moved(a); X[a] += n[f] * s; X[a + 1] += n[f + 1] * s; X[a + 2] += n[f + 2] * s; } if (wb) { moved(b); X[b] -= n[f] * s; X[b + 1] -= n[f + 1] * s; X[b + 2] -= n[f + 2] * s; } } } if (!left) break; } continue; }
      // the rest waits: half way, then not at all
      stat.stopped += total; if (round > 200) { X.set(x0); return; } const seen = new Set(), k = round < 7 ? .5 : 0; for (const G of live) for (const q of G.bad) for (let i = 0; i < 4; i++) seen.add(G.V[4 * q + i]); for (const a of seen) if (awake[of[a / 3]]) moved(a); for (const a of seen) if (awake[of[a / 3]]) for (let i = a; i < a + 3; i++) X[i] = x0[i] + (X[i] - x0[i]) * k;
    }
  }
}

export class ClothWorld {
  /** specs: [{name, w, h, fabric, cell?, thick?}] in metres */
  constructor(mj, model, data, specs) {
    this.mj = mj; this.model = model; this.data = data; let M = 0, t0 = 0;
    this.sheets = specs.map((s, c) => { const nx = Math.round(s.w / (s.cell ?? CELL)) + 1, ny = Math.round(s.h / (s.cell ?? CELL)) + 1, thick = s.thick ?? THICK, K = { c, o: M, n: nx * ny, nx, ny, w: s.w, h: s.h, dx: s.w / (nx - 1), dy: s.h / (ny - 1), t0, tn: 2 * (nx - 1) * (ny - 1), thick }; K.big = (1.7 * K.dx * K.dy) ** 2; K.ring = Math.max(1, Math.ceil(4 * thick / Math.min(K.dx, K.dy))); K.fine = Math.max(1, Math.round(Math.max(K.dx, K.dy) / .0043)); K.rub = Math.min(.24, .12 * (.013 / Math.min(K.dx, K.dy)) ** 2); M += K.n; t0 += K.tn; return K; }); this.M = M; const sheets = this.sheets;
    this.of = new Uint8Array(M); this.wt = new Float32Array(M); for (const K of sheets) { this.of.fill(K.c, K.o, K.o + K.n); this.wt.fill(K.thick, K.o, K.o + K.n); } this.margin = .94 * Math.max(...sheets.map(K => K.thick)); this.slot = 1.45 * Math.max(...sheets.map(K => Math.max(K.dx, K.dy)));
    this.x = new Float32Array(3 * M); this.p = new Float32Array(3 * M); this.v = new Float32Array(3 * M); this.tickStart = new Float32Array(3 * M);
    this.cloths = specs.map((s, c) => ({ name: s.name, fabric: s.fabric, nx: sheets[c].nx, ny: sheets[c].ny, w: s.w, h: s.h, x: this.x.subarray(3 * sheets[c].o, 3 * (sheets[c].o + sheets[c].n)) }));
    this.awake = new Uint8Array(specs.length).fill(1); this.calm = new Float32Array(specs.length); this.box = specs.map(() => new Float32Array(6));
    this.links = specs.map((s, c) => this.weave(s, sheets[c])); this.damp = 1;
    const T = this.tri = new Int32Array(3 * t0); let t = 0;
    for (const { o, nx, ny } of sheets) for (let j = 0; j < ny - 1; j++) for (let i = 0; i < nx - 1; i++) { const a = o + j * nx + i, b = a + 1, d = a + nx, e = d + 1; if ((i + j) & 1) T.set([a, b, e, a, e, d], t); else T.set([a, b, d, b, e, d], t); t += 6; }
    // self-contact pairs: point index, triangle, side
    this.cap = 260000; this.pi = new Int32Array(this.cap); this.pt = new Int32Array(this.cap); this.ps = new Int8Array(this.cap); this.start = new Int32Array(M + 1);
    this.oi = new Int32Array(M + 1); this.ot = new Int32Array(this.cap); this.os = new Int8Array(this.cap); this.pairs = 0;
    this.H = 1 << 15; this.head = new Int32Array(this.H + 1); this.items = new Int32Array(900000);
    // no towel is perfectly even: thickness varies a little from place to place, so pushed cloth buckles instead of sliding like a board
    this.pile = Float32Array.from({ length: M }, (_, k) => { const c = this.of[k], K = sheets[c], q = k - K.o, i = (q % K.nx) * K.dx / .013, j = ((q / K.nx) | 0) * K.dy / .013; return K.thick / 2 + K.thick / 12 * (Math.sin(i * 1.1 + j * .6 + c) + Math.sin(j * 1.25 - i * .45 + 2 * c) + 1 - .5 * ((k * 7919) % 5) / 4); });
    this.held = new Uint8Array(M); this.thin = new Float32Array(M).fill(1); // how much each point is squashed between finger pads (1 = not at all)
    this.guard = new Guard(sheets, T, M); this.guard.of = this.of; this.solids();
  }
  weave(s, K) {
    const { o, nx, ny, dx, dy } = K, dg = Math.hypot(dx, dy), [shear, D, rho] = FABRIC[s.fabric] || FABRIC.terry, m = rho * s.w * s.h / K.n, L = [], B = [], id = (i, j) => o + j * nx + i;
    for (const [di, dj, r, c] of [[1, 0, dx, 0], [0, 1, dy, 0], [1, 1, dg, shear], [-1, 1, dg, shear]])
      for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) { const k = i + di, l = j + dj; if (k >= 0 && k < nx && l < ny) L.push([id(i, j), id(k, l), r, c]); }
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) { if (i > 0 && i < nx - 1) B.push([id(i - 1, j), id(i, j), id(i + 1, j), m * dx * dx / D]); if (j > 0 && j < ny - 1) B.push([id(i, j - 1), id(i, j), id(i, j + 1), m * dy * dy / D]); }
    const I = (A, k) => Int32Array.from(A, l => l[k]), F = (A, k) => Float32Array.from(A, l => l[k]);
    return { a: I(L, 0), b: I(L, 1), r: F(L, 2), c: F(L, 3), ba: I(B, 0), bi: I(B, 1), bb: I(B, 2), bc: F(B, 3), set: new Float32Array(B.length), sharp: Float32Array.from(B, l => CREASE.yield * (l[1] - l[0] === 1 ? dx * dx : dy * dy)), m };
  }

  /** Collect the shapes cloth can touch: everything fixed, and the robot's arms, hands and body. */
  solids() {
    const m = this.model, S = [];
    for (let g = 0; g < m.ngeom; g++) {
      const type = m.geom_type[g]; if (![PLANE, SPHERE, CAPSULE, ELLIPSOID, CYLINDER, BOX].includes(type)) continue;
      const s = [m.geom_size[3 * g], m.geom_size[3 * g + 1], m.geom_size[3 * g + 2]], fixed = m.geom_bodyid[g] === 0;
      const reach = type === BOX ? Math.hypot(...s) : type === CAPSULE || type === CYLINDER ? s[0] + s[1] : type === PLANE ? 1e9 : Math.max(...s);
      S.push({ g, type, s, fixed, reach, pad: !fixed && type === CAPSULE && s[0] < .016 && s[1] < .05, mu: fixed ? MU.fixed : MU.robot, now: new Float64Array(12), was: new Float64Array(12), fresh: true });
    }
    // links of one finger never pinch cloth against each other
    const up = b => { for (let k = 0; k < 2; k++) { const q = m.body_parentid?.[b]; if (q === undefined || !S.some(o => o.pad && m.geom_bodyid[o.g] === q)) break; b = q; } return b; };
    for (const o of S) o.kin = o.pad ? up(m.geom_bodyid[o.g]) : -1;
    this.S = S; this.near = [];
  }
  readPose(o) { const d = this.data, g = o.g, n = o.now; n[0] = d.geom_xpos[3 * g]; n[1] = d.geom_xpos[3 * g + 1]; n[2] = d.geom_xpos[3 * g + 2]; for (let k = 0; k < 9; k++) n[3 + k] = d.geom_xmat[9 * g + k]; }

  /** Once per 20 ms: who is near whom. */
  begin() {
    const { x, cloths, awake, box } = this;
    for (let c = 0; c < cloths.length; c++) { const b = box[c]; b[0] = b[1] = b[2] = 1e9; b[3] = b[4] = b[5] = -1e9; const X = cloths[c].x; for (let i = 0; i < X.length; i += 3) for (let k = 0; k < 3; k++) { const q = X[i + k]; if (q < b[k]) b[k] = q; if (q > b[k + 3]) b[k + 3] = q; } }
    this.near.length = 0;
    for (const o of this.S) {
      this.readPose(o); if (o.fresh) { o.was.set(o.now); o.fresh = false; }
      const n = o.now, R = o.reach + .05; let hit = false, moving = 0; for (let k = 0; k < 3; k++) moving += Math.abs(n[k] - (o.tick?.[k] ?? n[k])); for (let k = 3; k < 12; k++) moving += .05 * Math.abs(n[k] - (o.tick?.[k] ?? n[k])); (o.tick ??= new Float64Array(12)).set(n);
      for (let c = 0; c < cloths.length; c++) { const b = box[c]; if (o.type !== PLANE && (n[0] + R < b[0] || n[0] - R > b[3] || n[1] + R < b[1] || n[1] - R > b[4] || n[2] + R < b[2] || n[2] - R > b[5])) continue; if (o.type === PLANE && b[2] > .1) continue; if (awake[c]) hit = true; else if (!o.fixed && moving > 2e-4) { const Q = o.reach + .004; if (n[0] + Q > b[0] && n[0] - Q < b[3] && n[1] + Q > b[1] && n[1] - Q < b[4] && n[2] + Q > b[2] && n[2] - Q < b[5]) { this.wake(c); hit = true; } } }
      if (hit) this.near.push(o); else o.fresh = true;
    }
    this.tickStart.set(x); this.candidates(); this.findPairs();
  }
  /** Points each near shape could reach within this tick. */
  candidates() {
    const { x, awake, cloths, box, sheets } = this, m = .03;
    for (const o of this.near) {
      const l = (o.list ??= new Int32Array(this.M)), n = o.now, s = o.s; let k = 0; o.far = false;
      const [a, b, c] = o.type === BOX ? s : o.type === CAPSULE ? [s[0], s[0], s[0] + s[1]] : o.type === CYLINDER ? [s[0], s[0], s[1]] : o.type === PLANE ? [1e9, 1e9, 0] : [o.reach, o.reach, o.reach], g = o.fixed ? m : m + .015;
      for (let q = 0; q < cloths.length; q++) {
        if (!awake[q]) continue; const B = box[q], R = o.reach + g; if (o.type !== PLANE && (n[0] + R < B[0] || n[0] - R > B[3] || n[1] + R < B[1] || n[1] - R > B[4] || n[2] + R < B[2] || n[2] - R > B[5])) continue;
        for (let i = 3 * sheets[q].o, e = i + 3 * sheets[q].n; i < e; i += 3) {
          const dx = x[i] - n[0], dy = x[i + 1] - n[1], dz = x[i + 2] - n[2]; if (Math.abs(n[3] * dx + n[6] * dy + n[9] * dz) < a + g && Math.abs(n[4] * dx + n[7] * dy + n[10] * dz) < b + g && Math.abs(n[5] * dx + n[8] * dy + n[11] * dz) < c + g) l[k++] = i;
        }
      }
      o.count = k;
    }
  }
  wake(c) { if (!this.awake[c]) { this.woke = true; this.guard.reset(); } this.awake[c] = 1; this.calm[c] = 0; }

  findPairs() {
    const { x, tri, awake, cloths, box, H, head, items, sheets, of, margin: MARGIN } = this, inv = 1 / this.slot, key = (a, b, c) => ((a * 73856093) ^ (b * 19349663) ^ (c * 83492791)) & (H - 1);
    if (!awake.some(Boolean)) return; // everything rests: remember the contacts as they are
    // previous sides
    [this.pt, this.ot] = [this.ot, this.pt]; [this.ps, this.os] = [this.os, this.ps]; this.oi.set(this.start); const { oi, ot, os, pi, pt, ps, start } = this;
    let P = 0;
    const use = cloths.map((_, c) => { if (awake[c]) return true; const b = box[c]; return cloths.some((_, e) => { const q = box[e]; return awake[e] && q[0] < b[3] + .02 && q[3] > b[0] - .02 && q[1] < b[4] + .02 && q[4] > b[1] - .02 && q[2] < b[5] + .02 && q[5] > b[2] - .02; }); });
    head.fill(0);
    const visit = f => { for (let c = 0; c < cloths.length; c++) if (use[c]) for (let t = sheets[c].t0, tn = t + sheets[c].tn; t < tn; t++) {
      const a = 3 * tri[3 * t], b = 3 * tri[3 * t + 1], d = 3 * tri[3 * t + 2];
      const x0 = Math.floor((Math.min(x[a], x[b], x[d]) - MARGIN) * inv), x1 = Math.floor((Math.max(x[a], x[b], x[d]) + MARGIN) * inv), y0 = Math.floor((Math.min(x[a + 1], x[b + 1], x[d + 1]) - MARGIN) * inv), y1 = Math.floor((Math.max(x[a + 1], x[b + 1], x[d + 1]) + MARGIN) * inv), z0 = Math.floor((Math.min(x[a + 2], x[b + 2], x[d + 2]) - MARGIN) * inv), z1 = Math.floor((Math.max(x[a + 2], x[b + 2], x[d + 2]) + MARGIN) * inv);
      for (let i = x0; i <= x1; i++) for (let j = y0; j <= y1; j++) for (let k = z0; k <= z1; k++) f(key(i, j, k), t);
    } };
    visit(h => { head[h]++; }); let s = 0; for (let h = 0; h <= H; h++) { s += head[h]; head[h] = s; } if (s > items.length) this.items = new Int32Array(s * 1.5);
    const it = this.items; visit((h, t) => { it[--head[h]] = t; });
    for (let i = 0; i < this.M; i++) {
      start[i] = P; const c = of[i]; if (!use[c]) continue; const K = sheets[c], ring = K.ring, loc = i - K.o; const u = 3 * i, X = x[u], Y = x[u + 1], Z = x[u + 2], h = key(Math.floor(X * inv), Math.floor(Y * inv), Math.floor(Z * inv)), gi = loc % K.nx, gj = (loc / K.nx) | 0;
      for (let q = head[h]; q < head[h + 1]; q++) {
        const t = it[q], a = tri[3 * t], tc = of[a]; if (!awake[c] && !awake[tc]) continue; const THICK = (K.thick + sheets[tc].thick) / 2;
        const b = tri[3 * t + 1], d = tri[3 * t + 2];
        if (tc === c) { const f = a - K.o, ai = f % K.nx, aj = (f / K.nx) | 0; if (gi >= ai - ring && gi <= ai + ring && gj > aj - ring && gj <= aj + ring) continue; }
        const A = 3 * a, B = 3 * b, D = 3 * d, ex = x[B] - x[A], ey = x[B + 1] - x[A + 1], ez = x[B + 2] - x[A + 2], fx = x[D] - x[A], fy = x[D + 1] - x[A + 1], fz = x[D + 2] - x[A + 2];
        let nx = ey * fz - ez * fy, ny = ez * fx - ex * fz, nz = ex * fy - ey * fx; const l = Math.hypot(nx, ny, nz); if (l < 1e-9) continue; nx /= l; ny /= l; nz /= l;
        const rx = X - x[A], ry = Y - x[A + 1], rz = Z - x[A + 2], dist = rx * nx + ry * ny + rz * nz; if (dist > MARGIN + THICK || dist < -MARGIN - THICK) continue;
        const d00 = ex * ex + ey * ey + ez * ez, d01 = ex * fx + ey * fy + ez * fz, d11 = fx * fx + fy * fy + fz * fz, d20 = rx * ex + ry * ey + rz * ez, d21 = rx * fx + ry * fy + rz * fz, den = d00 * d11 - d01 * d01, v = (d11 * d20 - d01 * d21) / den, w = (d00 * d21 - d01 * d20) / den;
        if (v < -.6 || w < -.6 || v + w > 1.6) continue;
        if (P >= this.cap) continue;
        let side = dist >= 0 ? 1 : -1; if (v > -.02 && w > -.02 && v + w < 1.02) for (let k = oi[i]; k < oi[i + 1]; k++) if (ot[k] === t) { side = os[k]; break; }
        if (side * dist < -.002) side = -side; // lost cause: accept the new side instead of fighting
        pi[P] = i; pt[P] = t; ps[P] = side; P++;
      }
    }
    start[this.M] = P; this.pairs = P;
  }

  /** One small step, right after the rigid bodies moved. */
  step(h) {
    const { x, p, v, awake, cloths, sheets } = this, gh = G * h, air0 = Math.exp(-h * .9);
    if (!awake.some(Boolean)) return; this.guard.x0.set(x);
    for (let c = 0; c < cloths.length; c++) { const i0 = 3 * sheets[c].o, i1 = i0 + 3 * sheets[c].n; if (!awake[c]) { for (let i = i0; i < i1; i++) p[i] = x[i]; continue; }
      const air = this.slow?.[c] ? .9 : air0; // fabric's inner friction stops small creeping
      for (let i = i0; i < i1; i += 3) { let a = v[i] * air, b = v[i + 1] * air, d = (v[i + 2] - gh) * air; const s = Math.hypot(a, b, d); if (s > VMAX) { const k = VMAX / s; a *= k; b *= k; d *= k; } p[i] = x[i]; p[i + 1] = x[i + 1]; p[i + 2] = x[i + 2]; x[i] += a * h; x[i + 1] += b * h; x[i + 2] += d * h; } }
    const h2 = 1 / (h * h);
    for (let c = 0; c < cloths.length; c++) if (awake[c]) { this.bend(this.links[c], h2, h); this.stretch(this.links[c], h2, 1); this.stretch(this.links[c], h2, 0); }
    for (const o of this.near) if (!o.fixed) this.readPose(o);
    this.taut(h); this.touchCloth(); this.touchSolids(); this.pinch(h);
    this.pushBack();
    if (this.pin) x.set(this.pin.at, 3 * this.pin.k);
    this.guard.hold(x, awake);
    const ih = 1 / h; for (let c = 0; c < cloths.length; c++) if (awake[c]) for (let i = 3 * sheets[c].o, e = i + 3 * sheets[c].n; i < e; i++) v[i] = (x[i] - p[i]) * ih;
    for (let c = 0; c < cloths.length; c++) if (awake[c]) this.soothe(c);
    for (const o of this.near) o.was.set(o.now);
  }
  /** Squeezed cloth pushes the finger links apart, so the finger motors feel it. */
  pushBack() {
    const F = this.data.xfrc_applied, X = this.data.xipos, G = this.model.geom_bodyid, now = new Map(), P = this.presses, out = (this.push ??= new Map());
    const add = (g, f, x, y, z, nx, ny, nz) => { const b = G[g], w = now.get(b) ?? new Float64Array(6), a = nx * f, c = ny * f, d = nz * f, rx = x - X[3 * b], ry = y - X[3 * b + 1], rz = z - X[3 * b + 2]; w[0] += a; w[1] += c; w[2] += d; w[3] += ry * d - rz * c; w[4] += rz * a - rx * d; w[5] += rx * c - ry * a; now.set(b, w); };
    for (let q = 0; q < P.length; q += 12) { const f = P[q + 2]; add(P[q], -f, P[q + 3], P[q + 4], P[q + 5], P[q + 9], P[q + 10], P[q + 11]); add(P[q + 1], f, P[q + 6], P[q + 7], P[q + 8], P[q + 9], P[q + 10], P[q + 11]); }
    // a taut cloth also pulls on the fingers that hold it, never harder than friction can carry, so the arm motors feel it
    for (const [k, t] of this.tug ?? []) {
      const press = this.stick?.has(k) ? this.pressed?.get(k) : 0; if (!press) { this.tug.delete(k); continue; } for (let i = 0; i < 3; i++) { t.s[i] += .05 * (t.f[i] - t.s[i]); t.f[i] = 0; }
      const l = Math.hypot(...t.s), c = Math.min(1, MU.robot * 2 * press / (l || 1)) / 2; if (l > .01) for (const o of [t.A, t.B]) add(o.g, c, o.now[0], o.now[1], o.now[2], ...t.s);
    }
    for (const b of now.keys()) if (!out.has(b)) out.set(b, new Float64Array(6));
    for (const [b, w] of out) { const t = now.get(b); let big = 0; for (let k = 0; k < 6; k++) { w[k] = t ? t[k] : 0; big = Math.max(big, Math.abs(w[k])); F[6 * b + k] = w[k]; } if (!t && big < 1e-4) { for (let k = 0; k < 6; k++) F[6 * b + k] = 0; out.delete(b); } }
  }
  bend(L, h2, h) {
    const x = this.x, { ba, bi, bb, bc, set, sharp } = L, n = ba.length, go = h / CREASE.set, fade = h / CREASE.fade;
    for (let q = 0; q < n; q++) {
      const a = 3 * ba[q], i = 3 * bi[q], b = 3 * bb[q], X = x[a] + x[b] - 2 * x[i], Y = x[a + 1] + x[b + 1] - 2 * x[i + 1], Z = x[a + 2] + x[b + 2] - 2 * x[i + 2], l = Math.sqrt(X * X + Y * Y + Z * Z), r = set[q];
      if (l > sharp[q] && CREASE.keeps * l > r) set[q] = r + (CREASE.keeps * l - r) * go; else if (l < r) set[q] = r - (r - l) * fade; if (l <= r) continue;
      const s = (1 - r / l) / (6 + bc[q] * h2), u = X * s, v = Y * s, w = Z * s; x[a] -= u; x[a + 1] -= v; x[a + 2] -= w; x[b] -= u; x[b + 1] -= v; x[b + 2] -= w; x[i] += 2 * u; x[i + 1] += 2 * v; x[i + 2] += 2 * w;
    }
  }
  /** Fabric rubs against itself inside: neighbouring points share a little of their speed. */
  soothe(c) {
    const v = this.v, { nx, ny, rub: k } = this.sheets[c], o = 3 * this.sheets[c].o;
    for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) { const a = o + 3 * (j * nx + i); if (i < nx - 1) for (let q = 0; q < 3; q++) { const d = (v[a + 3 + q] - v[a + q]) * k; v[a + q] += d; v[a + 3 + q] -= d; } if (j < ny - 1) for (let q = 0; q < 3; q++) { const e = a + 3 * nx + q, d = (v[e] - v[a + q]) * k; v[a + q] += d; v[e] -= d; } }
  }
  stretch(L, h2, fwd) {
    const x = this.x, { a, b, r, c } = L, n = a.length;
    for (let q = 0; q < n; q++) {
      const k = fwd ? q : n - 1 - q, i = 3 * a[k], j = 3 * b[k], dx = x[i] - x[j], dy = x[i + 1] - x[j + 1], dz = x[i + 2] - x[j + 2], l = Math.sqrt(dx * dx + dy * dy + dz * dz); if (l < 1e-9) continue;
      const s = (l - r[k]) / (l * (2 + (l < r[k] ? 1.5e-6 + c[k] : c[k]) * h2)); x[i] -= dx * s; x[i + 1] -= dy * s; x[i + 2] -= dz * s; x[j] += dx * s; x[j + 1] += dy * s; x[j + 2] += dz * s;
    }
  }
  /**
   * Layers that did pass through each other must not fight about it: they are pushed back softly, and overstretched cells do not collide at all.
   * Otherwise the contacts pull the cloth into an ever smaller knot.
   */
  touchCloth() {
    const { x, p, tri, pi, pt, ps, awake, thin } = this, x0 = this.guard.x0, { sheets, of } = this, P = this.pairs, mu = MU.cloth;
    for (let q = 0; q < P; q++) {
      const t = 3 * pt[q], ci = of[pi[q]], ct = of[tri[t]], THICK = (sheets[ci].thick + sheets[ct].thick) / 2, most2 = sheets[ct].big, i = 3 * pi[q], a = 3 * tri[t], b = 3 * tri[t + 1], c = 3 * tri[t + 2];
      const ax = x[a], ay = x[a + 1], az = x[a + 2], ex = x[b] - ax, ey = x[b + 1] - ay, ez = x[b + 2] - az, fx = x[c] - ax, fy = x[c + 1] - ay, fz = x[c + 2] - az, rx = x[i] - ax, ry = x[i + 1] - ay, rz = x[i + 2] - az;
      let nx = ey * fz - ez * fy, ny = ez * fx - ex * fz, nz = ex * fy - ey * fx; const dn = rx * nx + ry * ny + rz * nz, l2 = nx * nx + ny * ny + nz * nz; let s = ps[q];
      if (dn * s < 0) { // the towel does not cross itself at the start of a step, so that state tells which side is right
        const Ex = x0[b] - x0[a], Ey = x0[b + 1] - x0[a + 1], Ez = x0[b + 2] - x0[a + 2], Fx = x0[c] - x0[a], Fy = x0[c + 1] - x0[a + 1], Fz = x0[c + 2] - x0[a + 2]; if (((x0[i] - x0[a]) * (Ey * Fz - Ez * Fy) + (x0[i + 1] - x0[a + 1]) * (Ez * Fx - Ex * Fz) + (x0[i + 2] - x0[a + 2]) * (Ex * Fy - Ey * Fx)) * s < 0) { s = -s; ps[q] = s; }
      }
      if (l2 < 1e-16 || l2 > most2 || (dn * s > 0 && dn * dn > THICK * THICK * l2)) continue;
      const l = 1 / Math.sqrt(l2), d = dn * l * s;
      const d00 = ex * ex + ey * ey + ez * ez, d01 = ex * fx + ey * fy + ez * fz, d11 = fx * fx + fy * fy + fz * fz, d20 = rx * ex + ry * ey + rz * ez, d21 = rx * fx + ry * fy + rz * fz, den = 1 / (d00 * d11 - d01 * d01);
      const V = (d11 * d20 - d01 * d21) * den, W = (d00 * d21 - d01 * d20) * den, U = 1 - V - W; if (V < 0 || W < 0 || U < 0) continue;
      nx *= l * s; ny *= l * s; nz *= l * s;
      const wi = awake[ci], wt = awake[ct], sum = wi + wt * (U * U + V * V + W * W), flat = Math.min(thin[pi[q]], thin[tri[t]]), full = THICK * flat, C = Math.min(full - d, d < 0 ? THICK / 12 : THICK / 3), deep = d < THICK / 8; if (C <= 0) continue;
      let k = C / sum; let cx = nx * k, cy = ny * k, cz = nz * k;
      const qx = cx, qy = cy, qz = cz;
      // friction against the sliding since the step began
      let sx = x[i] - p[i] - U * (x[a] - p[a]) - V * (x[b] - p[b]) - W * (x[c] - p[c]), sy = x[i + 1] - p[i + 1] - U * (x[a + 1] - p[a + 1]) - V * (x[b + 1] - p[b + 1]) - W * (x[c + 1] - p[c + 1]), sz = x[i + 2] - p[i + 2] - U * (x[a + 2] - p[a + 2]) - V * (x[b + 2] - p[b + 2]) - W * (x[c + 2] - p[c + 2]);
      const sn = sx * nx + sy * ny + sz * nz; sx -= sn * nx; sy -= sn * ny; sz -= sn * nz; const sl = Math.sqrt(sx * sx + sy * sy + sz * sz);
      if (sl > 1e-9) { const f = Math.min(1, mu * (C + THICK * (1 - flat)) / sl) / sum; cx -= sx * f; cy -= sy * f; cz -= sz * f; }
      if (wi) { x[i] += cx; x[i + 1] += cy; x[i + 2] += cz; }
      if (wt) { x[a] -= U * cx; x[a + 1] -= U * cy; x[a + 2] -= U * cz; x[b] -= V * cx; x[b + 1] -= V * cy; x[b + 2] -= V * cz; x[c] -= W * cx; x[c + 1] -= W * cy; x[c + 2] -= W * cz; }
      if (deep) { // pushing layers apart must not throw them: move the step's start as well
        if (wi) { p[i] += qx; p[i + 1] += qy; p[i + 2] += qz; }
        if (wt) { p[a] -= U * qx; p[a + 1] -= U * qy; p[a + 2] -= U * qz; p[b] -= V * qx; p[b + 1] -= V * qy; p[b + 2] -= V * qz; p[c] -= W * qx; p[c + 1] -= W * qy; p[c + 2] -= W * qz; }
      }
    }
  }
  /**
   * Cloth against solids. The robot's thin fingers also touch the middle of every edge and cell, so they cannot slip between grid points.
   * Cloth squeezed between a hand and a table follows the hand: rubber fingertips grip better than wood.
   */
  touchSolids() {
    const { x, p, of, sheets } = this, held = (this.held ??= new Uint8Array(this.M)), other = (this.other ??= new Float32Array(3 * this.M)), by = (this.by ??= new Int32Array(this.M)), age = (this.age ??= new Uint8Array(this.M)); held.fill(0); for (let i = 0; i < this.M; i++) if (age[i]) age[i]--;
    for (let pass = 0; pass < 3; pass++) for (const o of this.near) {
      if (o.fixed !== (pass === 2)) continue; const M = o.now, l = o.list;
      for (let q = 0; q < o.count; q++) {
        const i = l[q]; SK = this.pile[i / 3] * this.thin[i / 3]; PRESS = o.fixed ? 0 : this.wt[i / 3] / 2 * (1 - this.thin[i / 3]);
        if (probe(o, x[i], x[i + 1], x[i + 2], p[i], p[i + 1], p[i + 2], o.fixed && held[i / 3] ? 0 : o.mu)) {
          const g = i / 3; if (age[g] && by[g] !== o.g) squeeze(other[i], other[i + 1], other[i + 2], o.fixed ? 0 : o.mu); by[g] = o.g; age[g] = 2; other[i] = NX; other[i + 1] = NY; other[i + 2] = NZ;
          // pressed between a hand and a table the pile gives way instead of being pushed out sideways
          if (o.fixed && held[g]) this.thin[g] = Math.max(.2, this.thin[g] - .1);
          x[i] += CX; x[i + 1] += CY; x[i + 2] += CZ; p[i] += QX; p[i + 1] += QY; p[i + 2] += QZ; if (!o.fixed) held[i / 3] = 1;
        }
        if (o.fixed) continue; const K = sheets[of[i / 3]], F2 = (o.reach + K.thick / 2 + 1.5 * K.dx) ** 2, dx = x[i] - M[0], dy = x[i + 1] - M[1], dz = x[i + 2] - M[2]; if (dx * dx + dy * dy + dz * dz > F2) continue;
        const k = i / 3 - K.o; if (k % K.nx < K.nx - 1 && k < K.n - K.nx) this.cell(o, held, i, K, k % K.nx === K.nx - 2, k >= K.n - 2 * K.nx);
      }
    }
  }
  /** Contacts inside one grid cell, about 4 mm apart, shared by its corners. */
  cell(o, held, a, K, lastI, lastJ) {
    const { x, p, by, age, other } = this, b = a + 3, F = K.fine, c = a + 3 * K.nx, d = c + 3; SK = K.thick / 2 * Math.min(this.thin[a / 3], this.thin[b / 3], this.thin[c / 3], this.thin[d / 3]); PRESS = K.thick / 2 - SK;
    for (let j = 0; j < (lastJ ? F + 1 : F); j++) for (let i = 0; i < (lastI ? F + 1 : F); i++) {
      if ((i === 0 || i === F) && (j === 0 || j === F)) continue;
      const u = i / F, v = j / F, A = (1 - u) * (1 - v), B = u * (1 - v), C = (1 - u) * v, E = u * v;
      if (!probe(o, x[a] * A + x[b] * B + x[c] * C + x[d] * E, x[a + 1] * A + x[b + 1] * B + x[c + 1] * C + x[d + 1] * E, x[a + 2] * A + x[b + 2] * B + x[c + 2] * C + x[d + 2] * E, p[a] * A + p[b] * B + p[c] * C + p[d] * E, p[a + 1] * A + p[b + 1] * B + p[c + 1] * C + p[d + 1] * E, p[a + 2] * A + p[b + 2] * B + p[c + 2] * C + p[d + 2] * E, o.mu)) continue;
      const g = (A >= B && A >= C && A >= E ? a : B >= C && B >= E ? b : C >= E ? c : d) / 3; if (age[g] && by[g] !== o.g) squeeze(other[3 * g], other[3 * g + 1], other[3 * g + 2], o.mu);
      const s = 1 / (A * A + B * B + C * C + E * E); if (A) this.nudge(a, held, A * s); if (B) this.nudge(b, held, B * s); if (C) this.nudge(c, held, C * s); if (E) this.nudge(d, held, E * s);
    }
  }
  nudge(a, held, w) { const { x, p } = this; x[a] += CX * w; x[a + 1] += CY * w; x[a + 2] += CZ * w; p[a] += QX * w; p[a + 1] += QY * w; p[a + 2] += QZ * w; if (w > .7) held[a / 3] = 1; }
  /**
   * Woven cloth does not stretch: no point can be farther from a gripped point than along the fabric. The pull needed for that is the load the
   * grip carries, and it decides in pinch() whether friction is enough.
   */
  taut(h) {
    const { x, p } = this, holds = (this.holds ??= []); this.loads = new Map();
    for (const H of holds) {
      carry(H.A, H.X, H.Y, H.Z); let mx = TX / 2, my = TY / 2, mz = TZ / 2; carry(H.B, H.X, H.Y, H.Z); mx += TX / 2; my += TY / 2; mz += TZ / 2; const X = H.X + mx, Y = H.Y + my, Z = H.Z + mz;
      const { nx, dx: ex, dy: ey, o: o0, n: nn } = this.sheets[H.c], o = 3 * o0; let fx = 0, fy = 0, fz = 0, worst = 0, cnt = 0; const J = (this.pullI ??= new Int32Array(this.M)), V = (this.pullV ??= new Float32Array(3 * this.M));
      for (let k = 0, i = o; k < nn; k++, i += 3) {
        const u = (k % nx - H.u) * ex, v = (((k / nx) | 0) - H.v) * ey, most = 1.0302 * (u * u + v * v) + 1e-7, dx = x[i] - X, dy = x[i + 1] - Y, dz = x[i + 2] - Z, d2 = dx * dx + dy * dy + dz * dz; if (d2 <= most) continue;
        const f = 1 - Math.sqrt(most / d2), a = dx * f, b = dy * f, c = dz * f; J[cnt] = i; V[3 * cnt] = a; V[3 * cnt + 1] = b; V[3 * cnt + 2] = c; cnt++; fx += a; fy += b; fz += c; const far = Math.sqrt(d2) * f; if (far > worst) worst = far;
      }
      // terry gives a little: the pull grows with the stretch instead of jumping, as it does between two hands
      const all = Math.hypot(fx, fy, fz) * this.links[H.c].m / (h * h), give = Math.min(1, GIVE * worst / (all || 1)); fx *= give; fy *= give; fz *= give;
      for (let q = 0; q < cnt; q++) {
        const i = J[q]; x[i] -= V[3 * q] * give; x[i + 1] -= V[3 * q + 1] * give; x[i + 2] -= V[3 * q + 2] * give; const dx = x[i] - X, dy = x[i + 1] - Y, dz = x[i + 2] - Z;
        // the grip tows the cloth: a point is never pulled in faster than the grip itself moves, or closing fingers would fling the whole towel
        const l = Math.hypot(dx, dy, dz) || 1e-9, ix = -dx / l, iy = -dy / l, iz = -dz / l, over = (x[i] - p[i]) * ix + (x[i + 1] - p[i + 1]) * iy + (x[i + 2] - p[i + 2]) * iz - Math.max(0, mx * ix + my * iy + mz * iz) - TOW; if (over > 0) { p[i] += ix * over; p[i + 1] += iy * over; p[i + 2] += iz * over; }
      }
      const load = Math.hypot(fx, fy, fz) * this.links[H.c].m / (h * h); this.loads.set(H.key, (this.loads.get(H.key) || 0) + load); const T = (this.tug ??= new Map()), t = T.get(H.key) ?? T.set(H.key, { A: H.A, B: H.B, f: [0, 0, 0], s: [0, 0, 0] }).get(H.key), g = this.links[H.c].m / (h * h); t.f[0] += fx * g; t.f[1] += fy * g; t.f[2] += fz * g;
    }
    const w = (this.weight ??= new Map()); for (const k of w.keys()) if (!this.loads.has(k)) w.delete(k); for (const [k, v] of this.loads) w.set(k, (w.get(k) ?? 0) * .9 + v * .1); this.pull = Math.max(0, ...w.values()); holds.length = 0;
  }
  /** Place of a hit on its cloth, in grid cells. */
  across(H) { const { o, nx } = this.sheets[H.cloth]; return ((H.i / 3 - o) % nx) * H.a + ((H.j / 3 - o) % nx) * H.b + ((H.l / 3 - o) % nx) * H.c; }
  along(H) { const { o, nx } = this.sheets[H.cloth]; return (((H.i / 3 - o) / nx) | 0) * H.a + (((H.j / 3 - o) / nx) | 0) * H.b + (((H.l / 3 - o) / nx) | 0) * H.c; }
  /**
   * Cloth squeezed between two finger links. Pad force = stiffness x squeeze, where squeeze = layers x thickness - gap between the links.
   * Friction can carry at most mu x force; beyond that the cloth slips, and with the fingers open there is no force at all.
   */
  pinch(h) {
    const { x, p, tri, awake, near, thin, sheets } = this; this.grip = 0; this.presses = []; this.stick ??= new Map(); for (let i = 0; i < this.M; i++) if (thin[i] < 1) thin[i] = Math.min(1, thin[i] + .02);
    for (let q = 0; q < near.length; q++) for (let e = q + 1; e < near.length; e++) {
      const A = near[q], B = near[e]; if (!A.pad || !B.pad || A.kin === B.kin) continue; const a = A.now, b = B.now, ha = A.s[1], hb = B.s[1];
      // closest points of the two link axes
      const wx = a[0] - b[0], wy = a[1] - b[1], wz = a[2] - b[2]; if (wx * wx + wy * wy + wz * wz > (A.reach + B.reach + .03) ** 2) continue;
      const k = a[5] * b[5] + a[8] * b[8] + a[11] * b[11], da = a[5] * wx + a[8] * wy + a[11] * wz, db = b[5] * wx + b[8] * wy + b[11] * wz, den = 1 - k * k; const cl = (v, l) => Math.max(-l, Math.min(l, v));
      let s = den > 1e-6 ? cl((k * db - da) / den, ha) : 0, t = cl(k * s + db, hb); s = cl(k * t - da, ha); t = cl(k * s + db, hb);
      const P0 = a[0] + a[5] * s, P1 = a[1] + a[8] * s, P2 = a[2] + a[11] * s, Q0 = b[0] + b[5] * t, Q1 = b[1] + b[8] * t, Q2 = b[2] + b[11] * t;
      let nx = Q0 - P0, ny = Q1 - P1, nz = Q2 - P2; const len = Math.hypot(nx, ny, nz); if (len < 1e-6) continue; nx /= len; ny /= len; nz /= len; const gap = len - A.s[0] - B.s[0]; if (gap > .03) continue;
      let ux = a[5] - nx * (a[5] * nx + a[8] * ny + a[11] * nz), uy = a[8] - ny * (a[5] * nx + a[8] * ny + a[11] * nz), uz = a[11] - nz * (a[5] * nx + a[8] * ny + a[11] * nz); const ul = Math.hypot(ux, uy, uz); if (ul < 1e-3) continue; ux /= ul; uy /= ul; uz /= ul; const vx = ny * uz - nz * uy, vy = nz * ux - nx * uz, vz = nx * uy - ny * ux;
      const key = A.g * 4096 + B.g, weight = this.weight?.get(key) || 0; let kept = 0, press = 0;
      const near3 = (this.near3 ??= new Int32Array(tri.length / 3)); let cnt = 0; const G0 = (P0 + Q0) / 2, G1 = (P1 + Q1) / 2, G2 = (P2 + Q2) / 2;
      for (let c = 0; c < this.cloths.length; c++) { if (!awake[c]) continue; for (let T = 3 * sheets[c].t0, end = T + 3 * sheets[c].tn; T < end; T += 3) { const i = 3 * tri[T], rx = x[i] - G0, ry = x[i + 1] - G1, rz = x[i + 2] - G2; if (rx * rx + ry * ry + rz * rz < (.03 + 1.5 * sheets[c].dx) ** 2) near3[cnt++] = T; } }
      if (!cnt) { if (gap < 0) this.presses.push(A.g, B.g, Math.min(PAD.max, -PAD.k * gap), P0, P1, P2, Q0, Q1, Q2, nx, ny, nz); continue; } // bare rubber tips meet
      const stuck = this.stick.get(key) ?? []; for (const a of stuck) a.on = false; let spot = -1;
      for (const [su, sv] of PAD.spots) {
        spot++;
        const O0 = P0 + ux * su + vx * sv, O1 = P1 + uy * su + vy * sv, O2 = P2 + uz * su + vz * sv; let L = 0, stack = 0;
        for (let z = 0; z < cnt; z++) {
          const T = near3[z], c = this.of[tri[T]], i = 3 * tri[T], rx = x[i] - O0, ry = x[i + 1] - O1, rz = x[i + 2] - O2, j = 3 * tri[T + 1], l = 3 * tri[T + 2];
          // the three corners seen along the squeeze direction
          const u0 = rx * ux + ry * uy + rz * uz, v0 = rx * vx + ry * vy + rz * vz, u1 = (x[j] - O0) * ux + (x[j + 1] - O1) * uy + (x[j + 2] - O2) * uz, v1 = (x[j] - O0) * vx + (x[j + 1] - O1) * vy + (x[j + 2] - O2) * vz, u2 = (x[l] - O0) * ux + (x[l + 1] - O1) * uy + (x[l + 2] - O2) * uz, v2 = (x[l] - O0) * vx + (x[l + 1] - O1) * vy + (x[l + 2] - O2) * vz;
          const c0 = u1 * v2 - u2 * v1, c1 = u2 * v0 - u0 * v2, c2 = u0 * v1 - u1 * v0; if (!((c0 >= 0 && c1 >= 0 && c2 >= 0) || (c0 <= 0 && c1 <= 0 && c2 <= 0))) continue; const sum = c0 + c1 + c2; if (Math.abs(sum) < 1e-9) continue;
          const w0 = c0 / sum, w1 = c1 / sum, w2 = c2 / sum, n = (rx * nx + ry * ny + rz * nz) * w0 + ((x[j] - O0) * nx + (x[j + 1] - O1) * ny + (x[j + 2] - O2) * nz) * w1 + ((x[l] - O0) * nx + (x[l + 1] - O1) * ny + (x[l + 2] - O2) * nz) * w2;
          if (n < 0 || n > len || L >= HIT.length) continue; const H = HIT[L++]; H.i = i; H.j = j; H.l = l; H.a = w0; H.b = w1; H.c = w2; H.m = this.links[c].m; H.cloth = c; stack += sheets[c].thick;
        }
        const squeeze = stack - gap; if (squeeze <= 0) continue; const flat = Math.max(.1, .9 * gap / stack); const force = Math.min(PAD.max, PAD.soft / L * squeeze) / PAD.spots.length; this.grip += force; press += force;
        for (let q = 0; q < L; q++) { const { i, j, l } = HIT[q]; for (const k of [i, j, l]) thin[k / 3] = Math.min(thin[k / 3], flat); }
        // static friction holds a place: every layer under this spot is anchored to both pads, and an anchor slides only beyond the friction limit
        for (let q = 0; q < L; q++) {
          const H = HIT[q], u = this.across(H), v = this.along(H); if (stuck.some(a => a.spot === spot && a.c === H.cloth && Math.abs(a.u - u) + Math.abs(a.v - v) < .0325 / sheets[H.cloth].dx)) continue;
          const X = x[H.i] * H.a + x[H.j] * H.b + x[H.l] * H.c, Y = x[H.i + 1] * H.a + x[H.j + 1] * H.b + x[H.l + 1] * H.c, Z = x[H.i + 2] * H.a + x[H.j + 2] * H.b + x[H.l + 2] * H.c; stuck.push({ spot, c: H.cloth, m: H.m, i: H.i, j: H.j, l: H.l, w0: H.a, w1: H.b, w2: H.c, u, v, a: local(A, X, Y, Z), b: local(B, X, Y, Z), on: true });
        }
        for (const S of stuck) {
          if (S.spot !== spot) continue; const { i, j, l, w0, w1, w2 } = S, X = x[i] * w0 + x[j] * w1 + x[l] * w2, Y = x[i + 1] * w0 + x[j + 1] * w1 + x[l + 1] * w2, Z = x[i + 2] * w0 + x[j + 2] * w1 + x[l + 2] * w2;
          const du = (X - O0) * ux + (Y - O1) * uy + (Z - O2) * uz, dv = (X - O0) * vx + (Y - O1) * vy + (Z - O2) * vz; if (du * du + dv * dv > .0001) continue; S.on = true; // slid off the pad otherwise
          const a = world(A, S.a), b = world(B, S.b); let sx = X - (a[0] + b[0]) / 2, sy = Y - (a[1] + b[1]) / 2, sz = Z - (a[2] + b[2]) / 2; const sn = sx * nx + sy * ny + sz * nz; sx -= sn * nx; sy -= sn * ny; sz -= sn * nz;
          const w = w0 * w0 + w1 * w1 + w2 * w2, slip = Math.hypot(sx, sy, sz), most = MU.robot * 2 * force / L * h * h * w / S.m, over = weight / (MU.robot * 2 * (this.pressed?.get(key) ?? 1e9)), f = (slip > most ? most / slip : 1) * (over > 1 ? .97 / over : 1), k0 = f * w0 / w, k1 = f * w1 / w, k2 = f * w2 / w;
          x[i] -= sx * k0; x[i + 1] -= sy * k0; x[i + 2] -= sz * k0; x[j] -= sx * k1; x[j + 1] -= sy * k1; x[j + 2] -= sz * k1; x[l] -= sx * k2; x[l + 1] -= sy * k2; x[l + 2] -= sz * k2;
          const X1 = X - sx * f, Y1 = Y - sy * f, Z1 = Z - sz * f; if (f < 1) { S.a = local(A, X1, Y1, Z1); S.b = local(B, X1, Y1, Z1); }
          if (kept < 6 && !(su && kept)) { this.holds.push({ A, B, key, c: S.c, u: S.u, v: S.v, X: X1, Y: Y1, Z: Z1 }); kept++; }
        }
      }
      if (press) this.stick.set(key, stuck.filter(a => a.on)); else this.stick.delete(key);
      if (press) (this.pressed ??= new Map()).set(key, press); const gaps = (this.gaps ??= new Map()), rate = gaps.has(key) ? (gaps.get(key) - gap) / h : 0; gaps.set(key, gap); // squashing pile also damps
      if (press) this.presses.push(A.g, B.g, Math.max(0, press + PAD.damp * Math.max(-.3, Math.min(.3, rate))), P0, P1, P2, Q0, Q1, Q2, nx, ny, nz);
    }
  }
  /**
   * After each 20 ms: cloth that nobody touches and that has gone nowhere for 0.4 s sleeps. It wakes when the robot comes near, or when cloth it
   * lies against has moved 5 mm since, so nothing stays hanging in the air when its support is pulled away.
   */
  end(dt) {
    const { x, awake, calm, cloths, pi, pt, tri, of, sheets } = this, since = (this.since ??= cloths.map(() => new Float32Array(3 * this.M))), busy = (this.busy ??= new Uint8Array(cloths.length));
    let m = 0; for (let i = 0; i < 3 * this.M; i++) { const d = Math.abs(x[i] - this.tickStart[i]); if (d > m) m = d; } this.stir = m; this.slow ??= new Uint8Array(cloths.length);
    for (let i = 0; i < this.M; i++) if (this.held[i]) busy[of[i]] = 1;
    for (let c = 0; c < cloths.length; c++) {
      if (!awake[c]) continue; const S = since[c], o = 3 * sheets[c].o, nn = sheets[c].n; if (busy[c]) { busy[c] = 0; calm[c] = 0; this.slow[c] = 0; S.set(x); continue; } if (!calm[c]) S.set(x); calm[c] += dt; if (calm[c] < .4) continue;
      let sum = 0, most = 0; for (let i = o; i < o + 3 * nn; i += 3) { const a = x[i] - S[i], b = x[i + 1] - S[i + 1], d = x[i + 2] - S[i + 2], q = a * a + b * b + d * d; sum += q; if (q > most) most = q; }
      this.slow[c] = sum / nn < 4e-5 ? 1 : 0; calm[c] = 0; if (sum / nn < 2.5e-6 && most < 6e-5) { awake[c] = 0; this.v.fill(0, o, o + 3 * nn); S.set(x); }
    }
    if (awake.every(Boolean)) return;
    for (let q = 0; q < this.pairs; q++) { const i = pi[q], c = of[i], a = tri[3 * pt[q]], e = of[a]; if (awake[c] === awake[e]) continue; const S = since[awake[c] ? e : c], k = 3 * (awake[c] ? i : a); if ((x[k] - S[k]) ** 2 + (x[k + 1] - S[k + 1]) ** 2 + (x[k + 2] - S[k + 2]) ** 2 > 2.5e-5) this.wake(awake[c] ? e : c); }
  }
  /** Put the cloth where a stored heap says. A settled heap starts at rest. */
  load(heap, rest = true) { this.links.forEach(L => { for (let q = 0; q < L.set.length; q++) { const a = 3 * L.ba[q], i = 3 * L.bi[q], b = 3 * L.bb[q], l = Math.hypot(heap[a] + heap[b] - 2 * heap[i], heap[a + 1] + heap[b + 1] - 2 * heap[i + 1], heap[a + 2] + heap[b + 2] - 2 * heap[i + 2]); L.set[q] = rest && l > L.sharp[q] ? CREASE.keeps * l : 0; } }); if (this.holds) this.holds.length = 0; this.weight?.clear(); this.thin.fill(1); this.x.set(heap); this.v.fill(0); this.p.set(heap); this.awake.fill(rest ? 0 : 1); this.calm.fill(0); this.held?.fill(0); this.age?.fill(0); this.since?.forEach(S => S.set(heap)); this.start.fill(0); this.pairs = 0; this.guard.reset(); for (const o of this.S) { o.fresh = true; o.tick = null; } }
  /**
   * Scene preparation, before the robot starts: lower the towels one by one into the basket, each held at a random spot.
   * This is the only place a point is pinned. `tick` advances the world 20 ms. Same seed, same heap.
   */
  prepare(seed, cx, cy, top, tick) {
    let s = seed * 7919 + 17; const r = (a, b) => a + (b - a) * ((s = (s * 16807) % 2147483647) / 2147483647); for (let i = 0; i < 5; i++) r(0, 1);
    this.v.fill(0); this.start.fill(0); this.pairs = 0; this.guard.reset(); this.cloths.forEach((C, c) => { const { n, nx, dx, dy } = this.sheets[c]; for (let k = 0; k < n; k++) { C.x[3 * k] = 5 + 2 * c + (k % nx) * dx; C.x[3 * k + 1] = 5 + ((k / nx) | 0) * dy; C.x[3 * k + 2] = 3; } this.awake[c] = 0; });
    this.cloths.forEach((C, c) => {
      const { o, n: nn, nx: N, ny, dx, dy } = this.sheets[c], pin = ((r(.05, .95) * ny) | 0) * N + ((r(.05, .95) * N) | 0), yaw = r(0, 6.28), ca = Math.cos(yaw), sa = Math.sin(yaw), px = pin % N, py = (pin / N) | 0, X = cx + r(-.05, .05), Y = cy + r(-.07, .07);
      for (let k = 0; k < nn; k++) { const u = ((k % N) - px) * dx, v = (((k / N) | 0) - py) * dy; C.x[3 * k] = X + u * ca - v * sa; C.x[3 * k + 1] = Y + u * sa + v * ca; C.x[3 * k + 2] = top + .5 + .004 * Math.sin(u * 40 + v * 23); }
      this.guard.reset(); this.wake(c); this.v.fill(0, 3 * o, 3 * (o + nn));
      for (let t = 0; t < 1.4; t += .02) { this.pin = { k: o + pin, at: [X, Y, top + .5] }; tick(); }
      for (let t = 0; t < 1.6; t += .02) { this.pin.at = [X, Y, top + .5 - .45 * Math.min(1, t / 1.5)]; tick(); }
      this.pin = null; for (let t = 0; t < 1.2; t += .02) tick();
    });
    for (let t = 0; t < 2; t += .02) tick();
  }
}
