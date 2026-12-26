import * as THREE from 'three';
import { shared } from '../view/materials.js';
import { HEAD, PICTURE, WRIST } from '../brain/optics.js';
/** Renders what the robot's three cameras would see. The brain gets cameraPort(): pixels, nothing else. */
export class Cameras {
  constructor(view, plant) {
    this.view = view; this.plant = plant; const mk = (fov, a) => Object.assign(new THREE.PerspectiveCamera(fov, a, .03, 40), { matrixAutoUpdate: false });
    this.cams = { head: mk(HEAD.fovy, HEAD.w / HEAD.h), left_wrist: mk(WRIST.fovy, 4 / 3), right_wrist: mk(WRIST.fovy, 4 / 3) }; this.targets = {};
    this.quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.ShaderMaterial({ depthTest: false, uniforms: { t: { value: null }, toneMappingExposure: { value: .82 } }, vertexShader: 'varying vec2 u; void main(){u=uv;gl_Position=vec4(position.xy,0.,1.);}',
      fragmentShader: `varying vec2 u; uniform sampler2D t;\n#define saturate(a) clamp(a,0.,1.)\n${THREE.ShaderChunk.tonemapping_pars_fragment}\nvoid main(){ vec3 c = pow(AgXToneMapping(texture2D(t,u).rgb), vec3(1./2.2)); gl_FragColor = vec4(clamp((c-.5)*1.12+.5,0.,1.),1.); }` }));
    this.qs = new THREE.Scene(); this.qs.add(this.quad); this.qc = new THREE.Camera(); this.busy = false; this.off = new Set();
  }
  target(w, h) { return this.targets[w + 'x' + h] ??= { hdr: new THREE.WebGLRenderTarget(w, h, { samples: 4, type: THREE.HalfFloatType }), ldr: new THREE.WebGLRenderTarget(w, h), buf: new Uint8Array(w * h * 4) }; }
  /** shift moves the lens sideways, in metres. */
  draw(n, w, h, shift = 0) {
    const r = this.view.renderer, c = this.cams[n], P = this.plant, d = P.data, i = P.id('mjOBJ_CAMERA', n), p = d.cam_xpos, q = d.cam_xmat, T = this.target(w, h), on = shared.mirrorOn.value, au = r.shadowMap.autoUpdate;
    c.matrix.set(q[9 * i], q[9 * i + 1], q[9 * i + 2], p[3 * i] + q[9 * i] * shift, q[9 * i + 3], q[9 * i + 4], q[9 * i + 5], p[3 * i + 1] + q[9 * i + 3] * shift, q[9 * i + 6], q[9 * i + 7], q[9 * i + 8], p[3 * i + 2] + q[9 * i + 6] * shift, 0, 0, 0, 1); c.updateMatrixWorld(true);
    shared.mirrorOn.value = 0; r.shadowMap.autoUpdate = false; r.setRenderTarget(T.hdr); r.clear(); r.render(this.view.scene, c); this.quad.material.uniforms.t.value = T.hdr.texture; r.setRenderTarget(T.ldr); r.render(this.qs, this.qc); r.setRenderTarget(null); shared.mirrorOn.value = on; r.shadowMap.autoUpdate = au; return T;
  }
  flip(n, buf, w, h) { const o = new Uint8ClampedArray(w * h * 4), row = w * 4; if (this.off.has(n)) { for (let i = 3; i < o.length; i += 4) o[i] = 255; return o; } // switched off for a test: the robot and Astra get black
    for (let y = 0; y < h; y++) o.set(buf.subarray((h - 1 - y) * row, (h - y) * row), y * row); return o; }
  async thumb(n, canvas) { if (this.busy) return; this.busy = true; try { const w = canvas.width, h = canvas.height, T = this.draw(n, w, h); await this.view.renderer.readRenderTargetPixelsAsync(T.ldr, 0, 0, w, h, T.buf); canvas.getContext('2d').putImageData(new ImageData(this.flip(n, T.buf, w, h), w, h), 0, 0); } finally { this.busy = false; } }
  /** shutter: called without arguments at the moment the picture is taken, so that the robot can note its own joint angles. */
  async take(n, shutter = null) {
    if (!this.cams[n]) throw Error('Unknown camera'); while (this.busy) await new Promise(r => setTimeout(r, 4)); this.busy = true;
    try {
      const head = n === 'head', w = head ? HEAD.w : WRIST.w, h = head ? HEAD.h : WRIST.h, shot = s => { const T = this.draw(n, w, h, s); this.view.renderer.readRenderTargetPixels(T.ldr, 0, 0, w, h, T.buf); return this.flip(n, T.buf, w, h); };
      this.view.sync(this.plant); this.view.scene.updateMatrixWorld(); shutter?.();
      const a = shot(head ? -HEAD.gap / 2 : 0), b = head ? shot(HEAD.gap / 2) : null, full = Object.assign(document.createElement('canvas'), { width: w, height: h }); full.getContext('2d').putImageData(new ImageData(a, w, h), 0, 0);
      const [pw, ph] = PICTURE[n], out = Object.assign(document.createElement('canvas'), { width: pw, height: ph }), x = out.getContext('2d'); x.imageSmoothingQuality = 'high'; x.drawImage(full, 0, 0, pw, ph);
      return { jpeg: out.toDataURL('image/jpeg', .88), left: { rgb: a, w, h }, right: b && { rgb: b, w, h } };
    } finally { this.busy = false; }
  }
  cameraPort() { return Object.freeze({ take: (n, shutter) => this.take(n, shutter) }); }
}
