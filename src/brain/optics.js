/** Camera calibration of the robot. Head: two lenses 6 cm apart, 115 degrees wide. Wrists: one lens each. */
const tan = d => Math.tan(d * Math.PI / 180);
export const HEAD = { w: 1920, h: 1024, f: 960 / tan(57.5), gap: .06, fovy: 2 * Math.atan(tan(57.5) * 1024 / 1920) * 180 / Math.PI };
export const PICTURE = { head: [960, 512], left_wrist: [640, 480], right_wrist: [640, 480] };
export const WRIST = { w: 640, h: 480, fovy: 75 };
