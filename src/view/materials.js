import * as THREE from 'three';

/** Shared uniforms: room box for reflection correction and the live floor mirror. */
export const shared = {
  boxMin: { value: new THREE.Vector3() }, boxMax: { value: new THREE.Vector3() }, probe: { value: new THREE.Vector3() },
  mirror: { value: null }, mirrorMatrix: { value: new THREE.Matrix4() }, mirrorOn: { value: 0 },
};
/**
 * Extends a standard material with room-corrected reflections. Lightmapped surfaces skip the
 * environment's diffuse term, which the lightmap already contains. `floor` adds the live mirror.
 */
export function enhance(m, { floor = false } = {}) {
  m.onBeforeCompile = s => {
    Object.assign(s.uniforms, { uBoxMin: shared.boxMin, uBoxMax: shared.boxMax, uProbe: shared.probe, uMirror: shared.mirror, uMirrorM: shared.mirrorMatrix, uMirrorOn: shared.mirrorOn });
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vRoom;')
      .replace('#include <project_vertex>', '#include <project_vertex>\nvRoom = (modelMatrix * vec4(transformed, 1.)).xyz;');
    const env = THREE.ShaderChunk.envmap_physical_pars_fragment.replace(/textureLod\( envMap, envMapRotation \* reflectVec,/, 'textureLod( envMap, envMapRotation * roomBox( reflectVec ),');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', `#include <common>
      varying vec3 vRoom; uniform vec3 uBoxMin, uBoxMax, uProbe; uniform sampler2D uMirror; uniform mat4 uMirrorM; uniform float uMirrorOn;
      vec3 roomBox(vec3 d) {
        vec3 a = (uBoxMax - vRoom) / d, b = (uBoxMin - vRoom) / d, f = max(a, b);
        return vRoom + d * max(min(min(f.x, f.y), f.z), .001) - uProbe;
      }`)
      .replace('#include <envmap_physical_pars_fragment>', env)
      .replace('#include <lights_fragment_maps>', THREE.ShaderChunk.lights_fragment_maps
        .replace('irradiance += getIBLIrradiance( geometryNormal );', `
          #ifndef USE_LIGHTMAP
            irradiance += getIBLIrradiance( geometryNormal );
          #endif`) + (floor ? `
        if (uMirrorOn > .5) {
          vec4 mp = uMirrorM * vec4(vRoom, 1.); vec2 muv = mp.xy / mp.w + geometryNormal.xy * .0 + (inverseTransformDirection(geometryNormal, viewMatrix).xy) * .035;
          float lod = 1.2 + material.roughness * 6.5; vec3 mc = vec3(0.);
          for (int i = 0; i < 5; i++) { vec2 o = vec2(i == 1 ? 1. : i == 2 ? -1. : 0., i == 3 ? 1. : i == 4 ? -1. : 0.) * exp2(lod) * .6 / vec2(textureSize(uMirror, 0)); mc += textureLod(uMirror, muv + o, lod).rgb; }
          radiance = mc / 5.;
        }` : ''));
  };
  m.customProgramCacheKey = () => 'room' + (floor ? 'F' : '');
  m.needsUpdate = true; return m;
}
