/** Distance from two pictures: semi-global matching on brightness patterns. Input: grey images. Output: pixel shift per pixel, 0 where unsure. */
const POP = new Uint8Array(4096); for (let i = 0; i < 4096; i++) POP[i] = POP[i >> 1] + (i & 1);
function census(I, w, h) {
  const C = new Uint32Array(w * h);
  for (let y = 2; y < h - 2; y++) for (let x = 2; x < w - 2; x++) { const i = y * w + x, c = I[i]; let b = 0; for (let v = -2; v <= 2; v++) for (let u = -2; u <= 2; u++) if (u || v) b = (b << 1) | (I[i + v * w + u] > c + .4 ? 1 : 0); C[i] = b >>> 0; }
  return C;
}
/** L and R are w x h floats (0..255); R must hold the columns shifted so that x - d is valid; tests shifts d0..d0+D-1. */
export function match(L, R, w, h, d0, D) {
  const cl = census(L, w, h), cr = census(R, w, h), n = w * h, cost = new Uint8Array(n * D), S = new Uint16Array(n * D);
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) { const i = y * w + x; for (let k = 0; k < D; k++) { const X = x - d0 - k; let c = 40; if (X >= 0) { const j = y * w + X, b = cl[i] ^ cr[j]; c = POP[b & 4095] + POP[(b >>> 12) & 4095] + Math.min(20, Math.abs(L[i] - R[j]) * 1.5); } cost[i * D + k] = c; } }
  const P1 = 5, run = (start, step, len, prevPix) => {
    let A = new Uint16Array(D), B = new Uint16Array(D), min = 0; let i = start;
    for (let t = 0; t < len; t++, i += step) {
      const o = i * D, g = t ? Math.abs(L[i] - L[prevPix(i)]) : 0, P2 = Math.max(14, 60 - 3 * g); let m = 65535;
      for (let k = 0; k < D; k++) { let v = 0; if (t) { v = A[k]; if (k && A[k - 1] + P1 < v) v = A[k - 1] + P1; if (k < D - 1 && A[k + 1] + P1 < v) v = A[k + 1] + P1; if (min + P2 < v) v = min + P2; v -= min; } v += cost[o + k]; B[k] = v; S[o + k] += v; if (v < m) m = v; }
      min = m; const T = A; A = B; B = T;
    }
  };
  for (let y = 0; y < h; y++) { run(y * w, 1, w, i => i - 1); run(y * w + w - 1, -1, w, i => i + 1); }
  for (let x = 0; x < w; x++) { run(x, w, h, i => i - w); run((h - 1) * w + x, -w, h, i => i + w); }
  const out = new Float32Array(n), right = new Int16Array(w);
  for (let y = 0; y < h; y++) {
    for (let X = 0; X < w; X++) { let m = 65535, b = -1; for (let k = 0; k < D; k++) { const x = X + d0 + k; if (x >= w) break; const v = S[(y * w + x) * D + k]; if (v < m) { m = v; b = k; } } right[X] = b; }
    for (let x = 0; x < w; x++) {
      const o = (y * w + x) * D; let m = 65535, b = 0; for (let k = 0; k < D; k++) if (S[o + k] < m) { m = S[o + k]; b = k; }
      const X = x - d0 - b; if (b === 0 || b === D - 1 || X < 0 || Math.abs(right[X] - b) > 1) continue;
      const p = S[o + b - 1], q = S[o + b + 1], den = p + q - 2 * m; out[y * w + x] = d0 + b + (den > 0 ? (p - q) / (2 * den) : 0);
    }
  }
  return out;
}
if (typeof self !== 'undefined' && typeof document === 'undefined') self.onmessage = e => { const { id, L, R, w, h, d0, D } = e.data; const out = match(L, R, w, h, d0, D); self.postMessage({ id, out }, [out.buffer]); };
