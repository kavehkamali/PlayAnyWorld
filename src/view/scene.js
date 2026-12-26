import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { EXRLoader } from 'three/addons/loaders/EXRLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { EffectComposer, RenderPass, EffectPass, SMAAEffect, BloomEffect, DepthOfFieldEffect, ToneMappingEffect, ToneMappingMode, VignetteEffect } from 'postprocessing';
import { N8AOPostPass } from 'n8ao';
import { enhance, shared } from './materials.js';
import { build, SCANS } from './things.js';
import { Fabric, Garment } from './fabric.js';
import { Grade, SunShafts } from './film.js';
import { madeRoom } from './made.js';
const BASE = import.meta.env.BASE_URL;

const EXPOSURE = .98;
/** Film look per room: tint of shadows and highlights, black point, contrast, colour, haze in the sun beams. */
const LOOK = {
  garden: { gain: 2.05, white: [.96, 1, 1.13], view: 1.7, low: [-.004, .0, .006], high: [1.03, 1.01, .97], black: .035, contrast: .72, sat: 1.3, air: .003 },
  loft: { gain: 2.0, white: [.94, 1, 1.12], low: [-.004, .001, .008], high: [1.03, 1., .96], black: .03, contrast: .66, sat: 1.12, air: .004 },
  galley: { gain: 2.0, white: [1, 1, 1.01], view: .8, low: [-.004, .0, .006], high: [1.03, 1.01, .97], black: .04, contrast: .74, sat: 1.32, air: .002 },
  made: { gain: 1.34, white: [.99, 1, 1.03], view: 1, low: [-.003, .0, .005], high: [1.02, 1., .97], black: .045, contrast: .8, sat: 1.22, air: .0015 },
  laundry: { gain: 1.95, white: [.94, 1, 1.12], low: [.0, .001, .006], high: [1.03, 1., .96], black: .035, contrast: .66, sat: 1.14, air: .004 },
};
/** Speckled stone composite for the sink. */
function speckle() {
  const c = Object.assign(document.createElement('canvas'), { width: 1024, height: 1024 }), x = c.getContext('2d'); let s = 11; const r = () => (s = (s * 16807) % 2147483647) / 2147483647; x.fillStyle = '#cfcac0'; x.fillRect(0, 0, 1024, 1024);
  for (let i = 0; i < 26000; i++) { x.fillStyle = ['#8f897f', '#f3efe7', '#6f6a62', '#b8b0a3'][Math.floor(r() * 4)]; x.globalAlpha = .35 + .5 * r(); x.beginPath(); x.arc(r() * 1024, r() * 1024, .8 + 2.2 * r() * r(), 0, 7); x.fill(); }
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(2.5, 2.5); t.anisotropy = 16; return t;
}
export class View {
  constructor(canvas, layout) {
    this.layout = layout; this.canvas = canvas;
    const r = this.renderer = new THREE.WebGLRenderer({ canvas, antialias: false, powerPreference: 'high-performance', stencil: false });
    r.shadowMap.enabled = true; r.shadowMap.autoUpdate = false; r.shadowMap.type = THREE.PCFShadowMap; r.toneMapping = THREE.NoToneMapping; r.toneMappingExposure = EXPOSURE; r.info.autoReset = true;
    this.scene = new THREE.Scene(); this.scene.up.set(0, 0, 1);
    this.camera = new THREE.PerspectiveCamera(38, 1, .03, 60); this.camera.up.set(0, 0, 1); this.home();
    const c = this.controls = new OrbitControls(this.camera, canvas); c.target.set(...this.lookAt); c.enableDamping = true; c.dampingFactor = .06; c.minDistance = .5; c.maxDistance = 4.6; c.maxPolarAngle = 1.62; c.update();
    this.bodies = new Map(); this.touchDots = [];
  }
  home() { const tall = innerWidth < innerHeight, v = this.layout.view; this.film = false; this.lookAt = v.at; this.camera.position.set(...v.eye); this.camera.fov = tall ? 62 : v.fov || 46; this.camera.updateProjectionMatrix(); if (this.controls) { this.controls.target.set(...this.lookAt); this.controls.update(); } }

  async load(onProgress) {
    const L = this.layout, gl = new GLTFLoader(), ex = new EXRLoader(), tx = new THREE.TextureLoader(), max = this.renderer.capabilities.getMaxAnisotropy();
    let n = 0; const step = p => p.then(v => (onProgress(++n / 9), v));
    const D = L.made ? `${BASE}made/` : `${BASE}scenes/${L.id}/`, none = Promise.resolve(null), need = SCANS.filter(k => L.objects.some(o => o.name === k)), fabrics = [...new Set((L.cloths || []).map(c => c.fabric))];
    const [shell, cabinets, props, glass, robot, lmS, lmC, lmP, sky, scans, cloth] = await Promise.all([
      ...['shell', 'cabinets', 'props'].map(f => L.made ? none : step(gl.loadAsync(`${D}${f}.glb`))), L.glass ? step(gl.loadAsync(D + 'glass.glb')) : null, step(gl.loadAsync(BASE + 'robot.glb')),
      ...['shell', 'cabinets', 'props'].map(f => L.made ? none : step(ex.loadAsync(`${D}${f}.exr`))), step(tx.loadAsync(D + 'sky.jpg')), Promise.all(need.map(async k => [k, (await gl.loadAsync(`${BASE}things/${k}.glb`)).scene])),
      Promise.all(fabrics.map(async f => [f, { map: await tx.loadAsync(`${BASE}things/${f}_diff.jpg`), nor: await tx.loadAsync(`${BASE}things/${f}_nor_gl.jpg`) }]))]);
    this.fabricTex = Object.fromEntries(cloth);
    const R = L.room; shared.boxMin.value.set(R.x0, R.y0, 0); shared.boxMax.value.set(R.x1, R.y1, R.h); shared.probe.value.set((R.x0 + R.x1) / 2, (R.y0 + R.y1) / 2 - .3, 1.45);
    this.kitchen = new THREE.Group(); this.scene.add(this.kitchen);
    if (L.made) { const m = await madeRoom(L, BASE, max); this.kitchen.add(m.group); this.floor = m.floor; this.addDaylight(L); }
    else for (const [g, lm] of [[shell, lmS], [cabinets, lmC], [props, lmP]]) {
      lm.channel = 1; lm.repeat.y = -1; lm.offset.y = 1; /* EXR rows run bottom-up */ lm.minFilter = lm.magFilter = THREE.LinearFilter; lm.generateMipmaps = false; lm.needsUpdate = true;
      g.scene.traverse(o => {
        if (!o.isMesh) return; const m = o.material;
        m.lightMap = lm; m.lightMapIntensity = Math.PI; m.side = THREE.FrontSide; m.shadowSide = THREE.DoubleSide;
        for (const k of ['map', 'normalMap', 'roughnessMap']) if (m[k]) m[k].anisotropy = max;
        o.receiveShadow = o.castShadow = true;
        if (m.name === 'floor') { this.floor = o; m.clearcoat = 0; }
        if (m.name === 'basin') { m.map = speckle(); m.color.set('#ffffff'); }
        if (m.emissiveIntensity > 1 || m.name === 'bulb') m.emissiveIntensity = 6;
        enhance(m, { floor: m.name === 'floor' });
      });
      this.kitchen.add(g.scene);
    }
    if (glass) glass.scene.traverse(o => { if (o.isMesh) { o.material = enhance(new THREE.MeshPhysicalMaterial({ color: 0xffffff, roughness: .05, transparent: true, opacity: .16, depthWrite: false })); } });
    if (glass) this.kitchen.add(glass.scene);
    // window panes
    const pane = enhance(new THREE.MeshPhysicalMaterial({ color: 0xffffff, roughness: .02, transparent: true, opacity: .06, depthWrite: false, side: THREE.DoubleSide }));
    for (const w of L.windows) { const p = new THREE.Mesh(new THREE.PlaneGeometry(w.a1 - w.a0, w.z1 - w.z0), pane), m = (w.a0 + w.a1) / 2, z = (w.z0 + w.z1) / 2; p.rotation.x = Math.PI / 2; if (w.wall === 'back' || w.wall === 'front') p.position.set(m, w.wall === 'back' ? R.y1 + .1 : R.y0 - .1, z); else { p.rotation.set(Math.PI / 2, Math.PI / 2, 0); p.position.set(w.wall === 'left' ? R.x0 - .1 : R.x1 + .1, m, z); } this.kitchen.add(p); }

    sky.colorSpace = THREE.SRGBColorSpace; sky.wrapS = THREE.RepeatWrapping; sky.anisotropy = max; sky.generateMipmaps = false; sky.minFilter = THREE.LinearFilter;
    const dome = new THREE.Mesh(new THREE.SphereGeometry(30, 48, 32), new THREE.ShaderMaterial({ side: THREE.BackSide, depthWrite: false, uniforms: { t: { value: sky }, k: { value: 4 * L.sky.strength * .8 * ((LOOK[L.palette || L.id] || LOOK.garden).view || 1) }, yaw: { value: L.sky.yaw } },
      vertexShader: 'varying vec3 d; void main(){ d = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.); }',
      fragmentShader: 'uniform sampler2D t; uniform float k, yaw; varying vec3 d; void main(){ vec3 n = normalize(d); float c = cos(yaw), s = sin(yaw); n.xy = vec2(c * n.x - s * n.y, s * n.x + c * n.y); vec2 uv = vec2(atan(n.y, -n.x) / 6.2831853 + .5, atan(n.z, length(n.xy)) / 3.14159265 + .5); gl_FragColor = vec4(min(textureLod(t, uv, 0.).rgb * k, vec3(6.)), 1.); }' }));
    this.scene.add(dome);

    const s = L.sun, sun = this.sun = new THREE.DirectionalLight(new THREE.Color(...s.color), s.energy); const dir = new THREE.Vector3(...s.dir).normalize();
    const mid = new THREE.Vector3((R.x0 + R.x1) / 2, (R.y0 + R.y1) / 2, 1); sun.position.copy(dir).multiplyScalar(8).add(mid); sun.target.position.copy(mid); sun.castShadow = true;
    const sc = sun.shadow.camera; const reach = Math.hypot(R.x1 - R.x0, R.y1 - R.y0) / 2 + .1; sc.left = -reach; sc.right = reach; sc.top = 2.9; sc.bottom = -2.9; sc.near = 1; sc.far = 15; sc.up.set(0, 0, 1);
    sun.shadow.mapSize.set(4096, 4096); sun.shadow.bias = -.00025; sun.shadow.normalBias = .003; sun.shadow.radius = 3; this.scene.add(sun, sun.target);

    this.addRobot(robot.scene); this.addThings(new Map(scans)); this.addGrounding(); this.captureRoom(); this.setupMirror(); this.setupPost(); this.resize();
  }

  /** Made homes have no baked light. The robot's cameras see them in the even light of the scored test. The person sees daylight that falls in through the window and leaves soft shadows. */
  addDaylight(L) {
    const even = new THREE.HemisphereLight('#fbfaff', '#d9cbb8', 1.9), w = L.windows[0], R = L.room, y = (w.a0 + w.a1) / 2, z = (w.z0 + w.z1) / 2, sky = new THREE.SpotLight('#eef4ff', 0, 0, 1.25, .9, 1.35);
    sky.position.set(R.x0 + .06, y, z + .25); sky.target.position.set(R.x1, (y + (R.y0 + R.y1)) / 3, .55); sky.castShadow = true; sky.shadow.mapSize.set(2048, 2048); sky.shadow.camera.near = .12; sky.shadow.camera.far = 9; sky.shadow.bias = -.0006; sky.shadow.normalBias = .012; sky.shadow.radius = 14; sky.shadow.intensity = .5; this.scene.add(even, sky, sky.target); this.daylight = { even, sky };
  }
  /** Switches between the light for the person and the light for the robot's cameras. */
  light(person) { const D = this.daylight; if (!D) return; D.even.intensity = person ? .5 : 1.9; D.sky.intensity = person ? 26 : 0; this.sun.intensity = this.layout.sun.energy * (person ? 1.5 : 1); this.scene.environmentIntensity = person ? .62 : 1; }

  addRobot(root) {
    this.robot = new THREE.Group(); this.scene.add(this.robot);
    const skins = {};
    for (const o of [...root.children]) {
      const g = new THREE.Group(); g.name = o.name; g.matrixAutoUpdate = false; o.position.set(0, 0, 0); o.quaternion.identity(); o.scale.set(1, 1, 1); g.add(o); this.robot.add(g); this.bodies.set(o.name, g);
      o.traverse(m => {
        if (!m.isMesh) return; const k = m.material.name;
        if (!skins[k]) { const p = new THREE.MeshPhysicalMaterial(); THREE.MeshStandardMaterial.prototype.copy.call(p, m.material); p.name = k;
          if (k === 'shell') { p.color.set('#dfe1e3'); p.roughness = .34; p.clearcoat = .6; p.clearcoatRoughness = .18; }
          if (k === 'visor') { p.roughness = .1; p.clearcoat = 1; p.clearcoatRoughness = .04; }
          skins[k] = enhance(p); }
        m.material = skins[k]; m.castShadow = m.receiveShadow = true;
      });
    }
    // soft glow in the face opening
    const ring = new THREE.Mesh(new THREE.TorusGeometry(.0375, .0022, 10, 64), new THREE.MeshBasicMaterial({ color: new THREE.Color(.5, 1.6, 1.5) })); ring.scale.set(.82, 1.18, 1); ring.rotation.set(Math.PI / 2, Math.PI / 2, 0); ring.position.set(.066, 0, .433); ring.layers.set(1); this.camera.layers.enable(1); this.halo = ring; this.bodies.get('head_link')?.add(ring);
  }
  /** Loose things. Each is one physics body with a matching mesh and a soft contact shadow. */
  addThings(scans) {
    this.things = new THREE.Group(); this.scene.add(this.things);
    for (const o of this.layout.objects) { const b = new THREE.Group(); b.name = o.name; b.matrixAutoUpdate = false; b.add(build(o, scans)); this.things.add(b); this.bodies.set(o.name, b); const w = 2 * Math.max(o.r || 0, o.size?.[0] || 0), l = 2 * Math.max(o.shape === 'stick' ? o.r : o.l || o.r || 0, o.size?.[1] || 0); b.card = this.card(w * 1.7 + .02, l * 1.7 + .02, .5); b.soft = o.shape === 'stick' ? 0 : .5; b.half = (o.h || 2 * (o.size?.[2] || o.r)) / 2; }
  }
  /** The lightmap cannot know about moving things, so ground them with a soft occlusion card. */
  card(w, l, k) { const m = new THREE.Mesh(new THREE.PlaneGeometry(w, l), new THREE.ShaderMaterial({ transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, uniforms: { k: { value: k } }, vertexShader: 'varying vec2 u; void main(){ u = uv*2.-1.; gl_Position = projectionMatrix*modelViewMatrix*vec4(position,1.); }', fragmentShader: 'uniform float k; varying vec2 u; void main(){ vec2 q = abs(u); float d = length(max(q-.42,0.))/.58; float a = 1.-smoothstep(0.,1.,d); gl_FragColor = vec4(0.,0.,0.,a*a*k); }' })); m.renderOrder = 1; (this.cards ??= new THREE.Group()).add(m); return m; }
  addGrounding() { this.baseShadow = this.card(.98, .98, .62); this.scene.add(this.cards); }
  addFabric(cloths) { this.fabrics = cloths.map(c => c.faces ? new Garment(c, this.fabricTex) : new Fabric(c, this.fabricTex)); this.cloth = new THREE.Group(); this.cloth.add(...this.fabrics.map(f => f.mesh)); this.scene.add(this.cloth); }
  captureRoom() {
    const rt = new THREE.WebGLCubeRenderTarget(512, { type: THREE.HalfFloatType, generateMipmaps: true, minFilter: THREE.LinearMipmapLinearFilter }), cam = new THREE.CubeCamera(.05, 60, rt); cam.position.copy(shared.probe.value); this.scene.add(cam);
    this.things.visible = this.robot.visible = this.cards.visible = false;
    const pm = new THREE.PMREMGenerator(this.renderer);
    this.renderer.shadowMap.needsUpdate = true; for (let i = 0; i < 2; i++) { cam.update(this.renderer, this.scene); const env = pm.fromCubemap(rt.texture).texture; this.scene.environment = env; }
    this.scene.environmentIntensity = 1; this.things.visible = this.robot.visible = this.cards.visible = true; this.scene.remove(cam);
  }
  setupMirror() {
    this.mirrorRT = new THREE.WebGLRenderTarget(1024, 640, { type: THREE.HalfFloatType, generateMipmaps: true, minFilter: THREE.LinearMipmapLinearFilter }); this.mirrorCam = new THREE.PerspectiveCamera(); this.mirrorCam.matrixAutoUpdate = false; shared.mirror.value = this.mirrorRT.texture; this.plane = new THREE.Plane(new THREE.Vector3(0, 0, 1), -.002); this.flip = new THREE.Matrix4().makeScale(1, 1, -1);
  }
  renderMirror(cam) {
    const m = this.mirrorCam, r = this.renderer; cam.updateMatrixWorld();
    // reflect the camera through the floor; flip its x axis so triangle winding stays valid
    m.matrixWorld.copy(this.flip).multiply(cam.matrixWorld).multiply(new THREE.Matrix4().makeScale(-1, 1, 1)); m.matrixWorldInverse.copy(m.matrixWorld).invert(); m.matrixWorldAutoUpdate = false; m.projectionMatrix.copy(cam.projectionMatrix);
    // oblique near plane removes anything below the floor
    const pl = this.plane.clone().applyMatrix4(m.matrixWorldInverse), c = new THREE.Vector4(pl.normal.x, pl.normal.y, pl.normal.z, pl.constant), e = m.projectionMatrix.elements;
    const q = new THREE.Vector4((Math.sign(c.x) + e[8]) / e[0], (Math.sign(c.y) + e[9]) / e[5], -1, (1 + e[10]) / e[14]); c.multiplyScalar(2 / c.dot(q)); e[2] = c.x; e[6] = c.y; e[10] = c.z + 1; e[14] = c.w; m.projectionMatrixInverse.copy(m.projectionMatrix).invert();
    shared.mirrorMatrix.value.set(.5, 0, 0, .5, 0, .5, 0, .5, 0, 0, .5, .5, 0, 0, 0, 1).multiply(m.projectionMatrix).multiply(m.matrixWorldInverse);
    const v = [this.floor.visible, this.cards.visible]; this.floor.visible = this.cards.visible = false; 
    r.setRenderTarget(this.mirrorRT); r.clear(); r.render(this.scene, m); r.setRenderTarget(null); [this.floor.visible, this.cards.visible] = v;
  }
  setupPost() {
    const c = this.composer = new EffectComposer(this.renderer, { frameBufferType: THREE.HalfFloatType, multisampling: 4 }); c.addPass(new RenderPass(this.scene, this.camera));
    const ao = this.ao = new N8AOPostPass(this.scene, this.camera); Object.assign(ao.configuration, { aoRadius: this.layout.made ? .34 : .2, distanceFalloff: .6, intensity: this.layout.made ? 3.2 : 2.6, color: new THREE.Color(.05, .03, .02), gammaCorrection: false, halfRes: false }); ao.setQualityMode('High'); c.addPass(ao);
    const look = LOOK[this.layout.palette || this.layout.id] || LOOK.garden; this.renderer.toneMappingExposure = EXPOSURE * look.gain;
    c.addPass(new EffectPass(this.camera, new SunShafts(this.sun, this.camera, look.air, this.layout.room)));
    this.lens = new DepthOfFieldEffect(this.camera, { worldFocusDistance: 1.8, worldFocusRange: 2.6, bokehScale: 1.4, resolutionScale: .5 }); this.lens.target = this.controls.target; this.lensPass = new EffectPass(this.camera, this.lens); this.lensPass.enabled = false; c.addPass(this.lensPass);
    c.addPass(new EffectPass(this.camera, new BloomEffect({ intensity: .3, luminanceThreshold: 1.4, luminanceSmoothing: .5, mipmapBlur: true, radius: .78 }), new ToneMappingEffect({ mode: ToneMappingMode.AGX }), new Grade(look), new SMAAEffect(), new VignetteEffect({ offset: .3, darkness: .3 })));
  }
  resize() { const w = innerWidth, h = innerHeight, d = this.sharp ??= Math.min(2, Math.max(1.5, devicePixelRatio)); this.renderer.setPixelRatio(d); this.renderer.setSize(w, h, false); this.composer?.setSize(w, h, false); this.camera.aspect = w / h; this.camera.updateProjectionMatrix(); this.mirrorRT?.setSize(Math.round(w * d / 2), Math.round(h * d / 2)); }

  /** Fine pictures where the computer can keep up, fewer pixels where it cannot. */
  pace(dt) { const P = this.beat ??= []; if (document.hidden || dt > .5) { P.length = 0; return; } P.push(dt); if (P.length < 50) return; const m = P.sort((a, b) => a - b)[25]; P.length = 0; if (this.warm = (this.warm || 0) + 1, this.warm < 4 || m < .034 || this.sharp <= .8) return; this.warm = 2; this.sharp = Math.max(.8, this.sharp * .8); if (this.sharp < 1.3) this.ao.setQualityMode('Low'); this.resize(); }
  /** Copy body transforms from physics. `extra` maps visual-only nodes to a parent body and offset. */
  sync(plant) {
    const d = plant.data, x = d.xpos, q = d.xmat;
    this.map ??= [...this.bodies.keys()].map(n => [n, plant.mj.mj_name2id(plant.model, plant.mj.mjtObj.mjOBJ_BODY.value, n)]);
    for (const [n, i] of this.map) { if (i < 0) continue; const g = this.bodies.get(n); g.matrix.set(q[9 * i], q[9 * i + 1], q[9 * i + 2], x[3 * i], q[9 * i + 3], q[9 * i + 4], q[9 * i + 5], x[3 * i + 1], q[9 * i + 6], q[9 * i + 7], q[9 * i + 8], x[3 * i + 2], 0, 0, 0, 1); g.matrixWorldNeedsUpdate = true; }
    for (const s of ['left', 'right']) { const cam = this.bodies.get(`${s}_wrist_camera`), palm = this.bodies.get(`${s}_hand_palm_link`); this.camOff ??= new THREE.Matrix4().makeTranslation(.045, 0, .052).multiply(new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(Math.PI / 2, .5236, 0, 'ZYX'))); if (cam) { cam.matrix.multiplyMatrices(palm.matrix, this.camOff); cam.matrixWorldNeedsUpdate = true; } }
    const b = this.bodies.get('AGV_link').matrix.elements; this.baseShadow.position.set(b[12], b[13], .003); this.baseShadow.rotation.z = Math.atan2(b[1], b[0]);
    for (const t of this.things.children) { const e = t.matrix.elements, z = this.under(e[12], e[13], e[14]), gap = Math.max(0, e[14] - t.half - z); t.card.position.set(e[12], e[13], z + .0015); t.card.rotation.z = Math.atan2(e[1], e[0]); t.card.material.uniforms.k.value = t.soft * Math.max(0, 1 - gap / .12); }
    if (plant.cloths?.length && !this.fabrics) this.addFabric(plant.cloths); this.fabrics?.forEach(f => f.update());
  }
  /** Height of the furniture below a point. Drawing only. */
  under(x, y, z) { let h = 0; for (const [a, b, c, d, , t] of this.layout.solids) if (x > a && x < b && y > c && y < d && t < z + .02 && t > h) h = t; return h; }
  /** Film camera: drifts around the robot and keeps its hands in frame. */
  track(dt) {
    const g = this.bodies, m = n => new THREE.Vector3().setFromMatrixPosition(g.get(n).matrix), b = m('AGV_link').setZ(1.25), h = m('left_hand_palm_link').add(m('right_hand_palm_link')).multiplyScalar(.5), look = b.clone().lerp(h, .55); look.z = Math.max(.85, look.z); this.clock = (this.clock || 0) + dt;
    const e = g.get('AGV_link').matrix.elements, face = Math.atan2(e[1], e[0]), R = this.layout.room; let best = this.angle ?? face + 2.3, far = this.far ?? 1.9, top = -9;
    for (const d of [2.1, 1.7, 1.35]) for (let i = 0; i < 24; i++) { const a = i / 24 * 6.2832, x = look.x + d * Math.cos(a), y = look.y + d * Math.sin(a), wall = Math.min(x - R.x0, R.x1 - x, y - R.y0, R.y1 - y) - .25, v = Math.min(0, wall) * 4 + .5 * d + .3 * Math.cos(a - (this.angle ?? a)) + .9 * Math.max(Math.cos(a - face - 2.2), Math.cos(a - face + 2.2)) - (this.over(x, y) ? 2 : 0) - (this.blocked(look, x, y) ? 2.5 : 0); if (v > top) { top = v; best = a; far = d; } }
    const k = 1 - Math.exp(-dt * .55); this.far = (this.far ?? far) + (far - (this.far ?? far)) * k; this.angle = (this.angle ?? best) + Math.atan2(Math.sin(best - (this.angle ?? best)), Math.cos(best - (this.angle ?? best))) * k; const a = this.angle + .12 * Math.sin(this.clock * .13), to = new THREE.Vector3(look.x + this.far * Math.cos(a), look.y + this.far * Math.sin(a), 1.62 + .1 * Math.sin(this.clock * .19));
    this.camera.position.lerp(to, k * 1.6); this.controls.target.lerp(look, k * 2.2);
    const c = this.camera.position; this.hid = this.inside(c.x, c.y) || this.blocked(look, c.x, c.y) ? (this.hid || 0) + dt : 0; if (this.hid > .25) { c.copy(to); this.controls.target.copy(look); this.hid = 0; } // behind or inside a tall cupboard: cut to the free side
  }
  /** Above furniture, where wall cabinets hang. */
  over(x, y) { return this.layout.solids.some(([a, b, c, d, , t]) => t > .5 && x > a - .1 && x < b + .1 && y > c - .1 && y < d + .1); }
  inside(x, y) { return this.layout.solids.some(([a, b, c, d, , t]) => t > 1.3 && x > a - .15 && x < b + .15 && y > c - .15 && y < d + .15); }
  blocked(p, x, y) { for (const [a, b, c, d, , t] of this.layout.solids) if (t > 1.3) for (let i = 1; i < 9; i++) { const u = p.x + (x - p.x) * i / 8, v = p.y + (y - p.y) * i / 8; if (u > a - .22 && u < b + .22 && v > c - .22 && v < d + .22 && i > 2) return true; } return false; }
  render(dt) { this.pace(dt); this.light(true); this.lensPass.enabled = !!this.film; if (this.film) this.track(dt); this.controls.update(dt); const r = this.layout.room, p = this.camera.position; if (!this.follow) { p.x = Math.min(r.x1 - .12, Math.max(r.x0 + .12, p.x)); p.y = Math.min(r.y1 - .12, Math.max(r.y0 + .06, p.y)); p.z = Math.min(r.h - .12, Math.max(.12, p.z)); } this.renderer.shadowMap.needsUpdate = true; /* once per frame: later passes hide things and would spoil the map */ this.renderMirror(this.camera); shared.mirrorOn.value = 1; this.composer.render(dt); shared.mirrorOn.value = 0; this.light(false); }
}
