import * as THREE from 'three';
import { Effect, EffectAttribute, BlendFunction } from 'postprocessing';
/** Sunlight made visible in the air: marches each view ray through the sun's shadow map. */
export class SunShafts extends Effect {
  constructor(sun, camera, strength, R) {
    super('SunShafts', `
      uniform highp sampler2DShadow uShadow; uniform mat4 uSunM, uInvPV; uniform vec3 uCam, uColor, uSun; uniform float uK, uOn; uniform vec3 uLo, uHi;
      float ign(vec2 p) { return fract(52.9829189 * fract(dot(p, vec2(.06711056, .00583715)))); }
      void mainImage(const in vec4 c, const in vec2 uv, const in float depth, out vec4 o) {
        if (uOn < .5) { o = c; return; }
        vec4 w = uInvPV * vec4(uv * 2. - 1., depth * 2. - 1., 1.); vec3 e = w.xyz / w.w, d = e - uCam; float L = length(d); d = normalize(d); vec3 far = max((uLo - uCam) / d, (uHi - uCam) / d); L = min(L, max(0., min(far.x, min(far.y, far.z))));
        float s = 0., st = L / 26., t = st * ign(gl_FragCoord.xy);
        for (int i = 0; i < 26; i++) { vec4 q = uSunM * vec4(uCam + d * t, 1.); vec3 p = q.xyz / q.w; if (all(greaterThan(p, vec3(0.))) && all(lessThan(p, vec3(1.)))) s += texture(uShadow, vec3(p.xy, p.z - .0006)); t += st; }
        float mu = dot(d, uSun), g = .55, ph = (1. - g * g) / pow(1. + g * g - 2. * g * mu, 1.5) * .25 + .12;
        o = vec4(c.rgb + uColor * s * st * uK * ph, c.a);
      }`, { attributes: EffectAttribute.DEPTH, blendFunction: BlendFunction.SRC, uniforms: new Map([['uShadow', new THREE.Uniform(null)], ['uSunM', new THREE.Uniform(new THREE.Matrix4())], ['uInvPV', new THREE.Uniform(new THREE.Matrix4())], ['uCam', new THREE.Uniform(new THREE.Vector3())], ['uColor', new THREE.Uniform(sun.color.clone().multiplyScalar(sun.intensity))], ['uSun', new THREE.Uniform(sun.position.clone().sub(sun.target.position).normalize())], ['uK', new THREE.Uniform(strength)], ['uOn', new THREE.Uniform(0)], ['uLo', new THREE.Uniform(new THREE.Vector3(R.x0, R.y0, 0))], ['uHi', new THREE.Uniform(new THREE.Vector3(R.x1, R.y1, R.h))]]) });
    this.sun = sun; this.view = camera;
  }
  update() { const u = this.uniforms, m = this.sun.shadow.map, c = this.view; u.get('uOn').value = m?.depthTexture ? 1 : 0; if (!m?.depthTexture) return; u.get('uShadow').value = m.depthTexture; u.get('uSunM').value.copy(this.sun.shadow.matrix); u.get('uInvPV').value.copy(c.matrixWorld).multiply(c.projectionMatrixInverse); u.get('uCam').value.setFromMatrixPosition(c.matrixWorld); }
}
/** Film look after tone mapping: tinted shadows and highlights, gentle curve, fine grain. */
export class Grade extends Effect {
  constructor({ white = [1, 1, 1], low = [0, 0, 0], high = [1, 1, 1], black = 0, contrast = .2, sat = 1.1, grain = .006 }) {
    super('Grade', `
      uniform vec3 uLow, uHigh, uW; uniform float uB, uC, uS, uG; uniform float uT;
      float h(vec2 p) { vec3 q = fract(vec3(p.xyx) * .1031); q += dot(q, q.yzx + 33.33); return fract((q.x + q.y) * q.z); }
      void mainImage(const in vec4 c, const in vec2 uv, out vec4 o) {
        vec3 x = clamp((c.rgb * uW - uB) / (1. - uB), 0., 1.); x = mix(x, x * x * (3. - 2. * x), uC); float l = dot(x, vec3(.2126, .7152, .0722)); x = mix(vec3(l), x, uS);
        x += uLow * (1. - smoothstep(0., .55, l)); x *= mix(vec3(1.), uHigh, smoothstep(.25, .95, l)); x += (h(gl_FragCoord.xy + fract(uT) * 917.) - .5) * uG * (1. - .5 * l); o = vec4(x, c.a);
      }`, { uniforms: new Map([['uW', new THREE.Uniform(new THREE.Vector3(...white))], ['uLow', new THREE.Uniform(new THREE.Vector3(...low))], ['uHigh', new THREE.Uniform(new THREE.Vector3(...high))], ['uB', new THREE.Uniform(black)], ['uC', new THREE.Uniform(contrast)], ['uS', new THREE.Uniform(sat)], ['uG', new THREE.Uniform(grain)], ['uT', new THREE.Uniform(0)]]) });
  }
  update(r, b, dt) { this.uniforms.get('uT').value += dt; }
}
