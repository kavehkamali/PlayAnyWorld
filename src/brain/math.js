export const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
export const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
export const smooth = t => t * t * t * (t * (6 * t - 15) + 10);
/** Row-major rotation: heading about z, then pitch (fingers down is positive), then roll about the fingers. */
export function handRotation(yaw, pitch = 0, roll = 0) {
  const [cy, sy, cp, sp, cr, sr] = [Math.cos(yaw), Math.sin(yaw), Math.cos(pitch), Math.sin(pitch), Math.cos(roll), Math.sin(roll)];
  return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr];
}
/** Rotation vector that takes matrix A to matrix B, in world axes. */
export function rotationError(B, A) {
  const e = [0, 0, 0];
  for (let c = 0; c < 3; c++) {
    const a = [A[c], A[3 + c], A[6 + c]], b = [B[c], B[3 + c], B[6 + c]];
    e[0] += (a[1] * b[2] - a[2] * b[1]) / 2; e[1] += (a[2] * b[0] - a[0] * b[2]) / 2; e[2] += (a[0] * b[1] - a[1] * b[0]) / 2;
  }
  return e;
}
/** Solve A x = b in place for small symmetric positive systems. */
export function solve(A, b) {
  const n = b.length;
  for (let i = 0; i < n; i++) {
    const d = A[i][i];
    for (let j = i + 1; j < n; j++) {
      const f = A[j][i] / d; if (!f) continue;
      for (let k = i; k < n; k++) A[j][k] -= f * A[i][k];
      b[j] -= f * b[i];
    }
  }
  for (let i = n - 1; i >= 0; i--) { for (let k = i + 1; k < n; k++) b[i] -= A[i][k] * b[k]; b[i] /= A[i][i]; }
  return b;
}
