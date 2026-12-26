// What a learned generator gets to see: two postures and a coarse picture of what stands around the body, in the robot's own frame.
// The right arm is seen in a mirror, so that one model serves both arms.
export const MIRROR = [1, 1, -1, 1, -1, -1, 1, -1, 1, -1], GRID = { nx: 8, ny: 12, nz: 10, c: .1, x: .1, y: -.6, z: .6 }, KNOTS = 5;
export function picture(cells, b, side) {
  const { nx, ny, nz, c, x: x0, y: y0, z: z0 } = GRID, G = new Float32Array(nx * ny * nz), C = Math.cos(b.yaw), S = Math.sin(b.yaw), m = side === 'left' ? 1 : -1;
  for (const e of cells) { if (e.n < 3) continue; const u = e.x - b.x, v = e.y - b.y, i = Math.floor((u * C + v * S - x0) / c), j = Math.floor((m * (-u * S + v * C) - y0) / c), k = Math.floor((e.z - z0) / c); if (i >= 0 && j >= 0 && k >= 0 && i < nx && j < ny && k < nz) G[(k * ny + j) * nx + i] = 1; } return G;
}
export const mirror = (v, side) => side === 'left' ? [...v] : v.map((x, i) => x * MIRROR[i]);
