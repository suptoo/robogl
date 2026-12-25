import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import type { Pose } from '../engine/m3';
import type { Shape } from '../engine/shapes';
import type { Sim } from '../runtime/sim';

const MAT = { bg: '#0f473f', field: '#0f4d43', minor: '#165a4f', major: '#3f8674', ink: '#f2cf4a' };
export interface Pick { robot?: string; el?: string; object?: string }

export class Viewport {
  private r: THREE.WebGLRenderer; private scene = new THREE.Scene(); private cam = new THREE.PerspectiveCamera(38, 1, 0.01, 60); private ctl: OrbitControls;
  private world = new THREE.Group(); private live: { node: THREE.Object3D; pose: () => Pose }[] = []; private joints: { mat: THREE.MeshStandardMaterial; load: () => number }[] = [];
  private sel = new THREE.Group(); private sun: THREE.DirectionalLight; private meshes: THREE.Mesh[] = []; private rays?: { lines: THREE.LineSegments; update: () => void }; selected: Pick | null = null; private mover?: () => [number, number]; private at: [number, number] | null = null; private glow: THREE.MeshStandardMaterial[] = [];
  onPick: (p: Pick | null) => void = () => {}; showEffort = true;
  constructor(private host: HTMLElement) {
    this.r = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true }); this.r.shadowMap.enabled = true; this.r.shadowMap.type = THREE.PCFShadowMap; this.r.toneMapping = THREE.ACESFilmicToneMapping; this.r.toneMappingExposure = 1.05;
    host.appendChild(this.r.domElement); this.cam.up.set(0, 0, 1);
    this.scene.background = new THREE.Color(MAT.bg); this.scene.fog = new THREE.Fog(MAT.bg, 5, 16);
    const env = new THREE.PMREMGenerator(this.r); this.scene.environment = env.fromScene(new RoomEnvironment(), 0.04).texture; this.scene.environmentIntensity = 0.55;
    this.sun = new THREE.DirectionalLight('#fff3dc', 2.6); this.sun.castShadow = true; this.sun.shadow.mapSize.set(2048, 2048); this.sun.shadow.bias = -0.0004; this.sun.shadow.normalBias = 0.004; this.scene.add(this.sun, this.sun.target);
    const g = new THREE.PlaneGeometry(40, 40), floor = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ map: matTexture(), color: '#a9bdb7', roughness: 0.92, metalness: 0, envMapIntensity: 0.25 })); (floor.material.map as THREE.Texture).repeat.set(40, 40); floor.receiveShadow = true; this.scene.add(floor);
    const rule = new THREE.Mesh(new THREE.PlaneGeometry(1.1, 1.1), new THREE.MeshBasicMaterial({ map: rulerTexture(), transparent: true, depthWrite: false, toneMapped: false })); rule.position.z = 0.0004; this.scene.add(rule);
    this.scene.add(this.world, this.sel);
    this.ctl = new OrbitControls(this.cam, this.r.domElement); this.ctl.enableDamping = true; this.ctl.dampingFactor = 0.12; this.ctl.maxPolarAngle = Math.PI * 0.495; this.ctl.minDistance = 0.12; this.ctl.maxDistance = 9;
    let down: [number, number] | null = null; const el = this.r.domElement;
    el.addEventListener('pointerdown', (e) => (down = [e.clientX, e.clientY])); el.addEventListener('pointerup', (e) => { if (down && Math.hypot(e.clientX - down[0], e.clientY - down[1]) < 6) this.click(e); down = null; });
    new ResizeObserver(() => this.resize()).observe(host); this.resize();
  }
  private resize() { const w = Math.max(1, this.host.clientWidth), h = Math.max(1, this.host.clientHeight); this.r.setPixelRatio(Math.min(devicePixelRatio, 2)); this.r.setSize(w, h, false); this.cam.aspect = w / h; this.cam.fov = w / h < 0.9 ? 46 : 38; this.cam.setViewOffset(w, h, 0, 28, w, h); this.cam.updateProjectionMatrix(); }
  private click(e: PointerEvent) { const b = this.r.domElement.getBoundingClientRect(), rc = new THREE.Raycaster(); rc.setFromCamera(new THREE.Vector2(((e.clientX - b.left) / b.width) * 2 - 1, 1 - ((e.clientY - b.top) / b.height) * 2), this.cam); const h = rc.intersectObjects(this.meshes, false)[0]; this.onPick(h ? (h.object.userData as Pick) : null); }

  /** Rebuild the scene graph for a new simulation. */
  load(sim: Sim, frame: boolean) {
    this.world.traverse((o) => { const m = o as THREE.Mesh; m.geometry?.dispose?.(); }); this.world.clear(); this.live = []; this.joints = []; this.meshes = []; this.rays = undefined;
    for (const o of sim.objects.values()) {
      const m = o.model; let node: THREE.Object3D;
      if (!m.shape) { node = new THREE.Mesh(new THREE.RingGeometry(m.half[0] * 0.82, m.half[0], 48), new THREE.MeshStandardMaterial({ color: m.color, roughness: 0.8, side: THREE.DoubleSide })); const dot = new THREE.Mesh(new THREE.CircleGeometry(m.half[0] * 0.16, 24), (node as THREE.Mesh).material); node.add(dot); node.position.set(m.pose.p[0], m.pose.p[1], m.pose.p[2] + 0.0012); node.receiveShadow = true; this.world.add(node); this.tag(node, { object: o.name }); continue; }
      node = this.solid(m.shape, m.color, { rough: 0.62 }); this.world.add(node); this.tag(node, { object: o.name }); this.live.push({ node, pose: () => sim.objectPose(o) });
    }
    for (const rt of sim.robots.values()) {
      const groups = rt.model.def.links.map((_, i) => { const g = new THREE.Group(); this.world.add(g); this.live.push({ node: g, pose: () => rt.art.linkPose(i) }); return g; });
      for (const v of rt.model.visuals) {
        const n = this.solid(v.shape, v.color, { rough: v.role === 'tube' ? 0.35 : v.role === 'horn' ? 0.3 : 0.55, metal: v.role === 'horn' || v.role === 'motor' ? 0.75 : v.role === 'tube' ? 0.25 : 0.05, role: v.role });
        place(n, v.pose); groups[v.link].add(n); this.tag(n, { robot: rt.name, el: v.el });
        const e = rt.model.els.get(v.el)!; if (v.role === 'horn' && (e.kind === 'Servo' || e.kind === 'Slider')) { const mat = ((n as THREE.Mesh).material as THREE.MeshStandardMaterial); this.joints.push({ mat, load: () => Math.abs(sim.shaft(rt, e)) / sim.strength(e) }); }
      }
    }
    // beams of distance sensors and lidars
    const beams = [...sim.robots.values()].flatMap((rt) => [...rt.sensors.values()].filter((s) => s.el.kind === 'Distance' || s.el.kind === 'Lidar').map((s) => ({ rt, s })));
    if (beams.length) {
      const N = beams.reduce((a, b) => a + (b.s.el.kind === 'Lidar' ? Math.floor(b.s.el.props.rays.v as number) : 1), 0), pos = new Float32Array(N * 6), g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
      const lines = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: MAT.ink, transparent: true, opacity: 0.22, depthWrite: false })); lines.frustumCulled = false; this.world.add(lines);
      this.rays = { lines, update: () => { let k = 0; for (const { rt, s } of beams) { const T = sim.worldPose(rt, s.el), R = T.R, put = (x: number, y: number, z: number, d: number) => { const a = d * x, b = d * y, c = d * z; pos.set([T.p[0], T.p[1], T.p[2], T.p[0] + R[0] * a + R[1] * b + R[2] * c, T.p[1] + R[3] * a + R[4] * b + R[5] * c, T.p[2] + R[6] * a + R[7] * b + R[8] * c], k); k += 6; }; if (s.el.kind === 'Distance') put(0, 0, 1, s.data.distance ?? 0); else (s.data.scan as number[] | undefined)?.forEach((d, i, l) => { const q = (i * 2 * Math.PI) / l.length, max = s.el.props.reach.v as number; put(Math.cos(q), Math.sin(q), 0, d >= max ? 0 : d); }); } g.attributes.position.needsUpdate = true; } };
    }
    this.draw(sim);
    if (frame) this.frame(sim);
    this.select(this.selected);
  }
  private tag(n: THREE.Object3D, d: Pick) { n.traverse((o) => { if ((o as THREE.Mesh).isMesh) { o.userData = d; this.meshes.push(o as THREE.Mesh); } }); }
  private solid(s: Shape, color: string, o: { rough: number; metal?: number; role?: string }): THREE.Mesh {
    const mat = new THREE.MeshStandardMaterial({ color, roughness: o.rough, metalness: o.metal ?? 0 }); let g: THREE.BufferGeometry;
    if (s.t === 'box') { const m = Math.min(...s.h); g = new RoundedBoxGeometry(2 * s.h[0], 2 * s.h[1], 2 * s.h[2], 3, Math.min(m * 0.35, 0.006)); }
    else if (s.t === 'sphere') g = new THREE.SphereGeometry(s.r, 40, 24);
    else if (o.role === 'wheel') g = lathe([[0, -0.55], [0.62, -0.55], [0.66, -0.9], [0.9, -1], [0.985, -0.82], [1, -0.5], [1, 0.5], [0.985, 0.82], [0.9, 1], [0.66, 0.9], [0.62, 0.55], [0, 0.55]], s.r, s.h);
    else { const e = Math.min(s.r, s.h) * 0.12; g = lathe([[0, -1], [1 - e / s.r, -1], [1, -1 + e / s.h], [1, 1 - e / s.h], [1 - e / s.r, 1], [0, 1]], s.r, s.h); }
    const m = new THREE.Mesh(g, mat); m.castShadow = m.receiveShadow = true;
    if (o.role === 'wheel' && s.t === 'cyl') { const hub = new THREE.Mesh(lathe([[0, -0.62], [0.58, -0.62], [0.6, -0.56], [0.6, 0.56], [0.58, 0.62], [0, 0.62]], s.r, s.h), new THREE.MeshStandardMaterial({ color: '#f0c93f', roughness: 0.5 })); m.add(hub); for (let i = 0; i < 5; i++) for (const z of [-1, 1]) { const h = new THREE.Mesh(new THREE.CylinderGeometry(s.r * 0.1, s.r * 0.1, 0.0008, 14), new THREE.MeshStandardMaterial({ color: '#2c3236' })); h.rotation.x = Math.PI / 2; const a = (i * 2 * Math.PI) / 5; h.position.set(Math.cos(a) * s.r * 0.36, Math.sin(a) * s.r * 0.36, z * s.h * 0.622); m.add(h); } }
    return m;
  }
  draw(sim: Sim) {
    for (const l of this.live) place(l.node, l.pose());
    for (const j of this.joints) { const x = this.showEffort ? Math.min(1, j.load()) : 0; j.mat.color.setHSL(x < 0.05 ? 0.12 : 0.14 - 0.14 * x, x < 0.05 ? 0.02 : 0.9, 0.62 - 0.08 * x); j.mat.metalness = x < 0.05 ? 0.75 : 0.2; }
    this.rays?.update(); const r = sim.robots.values().next().value; if (r) { const q = r.art.root.p; this.mover = r.model.def.fixed ? undefined : () => [r.art.root.p[0], r.art.root.p[1]]; this.sun.position.set(q[0] + 0.7, q[1] - 0.9, 2.2); this.sun.target.position.set(q[0], q[1], 0); }
  }
  frame(sim: Sim) {
    this.world.updateMatrixWorld(true); const b = new THREE.Box3(); const walls = [...sim.objects.values()].filter((o) => o.model.mass === 0 && Math.max(...o.model.half) > 0.5).map((o) => o.name);
    for (const m of this.meshes) if (!walls.includes((m.userData as Pick).object ?? '')) b.expandByObject(m);
    const c = b.getCenter(new THREE.Vector3()), s = b.getSize(new THREE.Vector3()), r = Math.max(0.14, s.length() / 2), d = (r / Math.sin((this.cam.fov * Math.PI) / 360)) * (this.cam.aspect < 1 ? 0.95 / Math.max(0.2, this.cam.aspect) : 0.92);
    const far = new THREE.Vector3(0.62, -0.92, 0.55).normalize().multiplyScalar(Math.min(d, 9)); this.ctl.target.copy(c); this.cam.position.copy(c).add(far); const e = Math.max(0.6, r * 1.6), k = this.sun.shadow.camera; k.left = k.bottom = -e; k.right = k.top = e; k.near = 0.2; k.far = 6; k.updateProjectionMatrix(); this.at = null; this.ctl.update();
  }
  select(p: Pick | null) {
    this.selected = p; this.sel.clear(); for (const m of this.glow) m.emissive.set(0); this.glow = []; if (!p) return;
    for (const m of this.meshes) { const u = m.userData as Pick; if (p.el ? u.robot === p.robot && u.el === p.el : p.object ? u.object === p.object : false) { const l = new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry, 28), new THREE.LineBasicMaterial({ color: '#ffffff', transparent: true, opacity: 0.95, depthTest: false })); l.matrixAutoUpdate = false; l.userData.of = m; l.renderOrder = 5; this.sel.add(l); const mt = m.material as THREE.MeshStandardMaterial; mt.emissive.set(MAT.ink); mt.emissiveIntensity = 0.38; this.glow.push(mt); } }
  }
  /** Keep a driving or walking robot in the picture by moving the camera along with it. */
  private track() { const p = this.mover?.(); if (!p) { this.at = null; return; } if (this.at) { const dx = p[0] - this.at[0], dy = p[1] - this.at[1]; if (Math.hypot(dx, dy) < 1) { this.ctl.target.x += dx; this.ctl.target.y += dy; this.cam.position.x += dx; this.cam.position.y += dy; } } this.at = p; }
  render() { this.track(); this.ctl.update(); for (const l of this.sel.children) { const m = l.userData.of as THREE.Mesh; m.updateWorldMatrix(true, false); l.matrix.copy(m.matrixWorld); } this.r.render(this.scene, this.cam); }
}
function place(n: THREE.Object3D, T: Pose) { const R = T.R; n.matrixAutoUpdate = false; n.matrix.set(R[0], R[1], R[2], T.p[0], R[3], R[4], R[5], T.p[1], R[6], R[7], R[8], T.p[2], 0, 0, 0, 1); n.matrixWorldNeedsUpdate = true; }
/** A solid of revolution about z, from (radius, height) pairs in units of r and h. */
function lathe(p: number[][], r: number, h: number) { const g = new THREE.LatheGeometry(p.map(([x, y]) => new THREE.Vector2(x * r, y * h)), 44); g.rotateX(Math.PI / 2); return g; }
/** One square metre of cutting mat: a line every centimetre, a stronger one every ten. */
function matTexture() {
  const n = 1000, c = document.createElement('canvas'); c.width = c.height = n; const x = c.getContext('2d')!; x.fillStyle = MAT.field; x.fillRect(0, 0, n, n);
  for (let i = 0; i <= 100; i++) { const major = i % 10 === 0; x.fillStyle = major ? MAT.major : MAT.minor; const w = major ? 2 : 1; x.fillRect(i * 10 - w / 2, 0, w, n); x.fillRect(0, i * 10 - w / 2, n, w); }
  const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t;
}
/** The yellow printed ruler around the origin, in centimetres. */
function rulerTexture() {
  const n = 2200, c = document.createElement('canvas'); c.width = c.height = n; const x = c.getContext('2d')!, S = n / 1.1, at = (m: number) => n / 2 + m * S; x.strokeStyle = x.fillStyle = MAT.ink; x.lineWidth = 3; x.font = '600 26px Barlow, "Helvetica Neue", Arial, sans-serif'; x.textAlign = 'center'; x.textBaseline = 'middle';
  x.beginPath(); for (const s of [1, -1]) { x.moveTo(at(-0.5), at(0.5 * s)); x.lineTo(at(0.5), at(0.5 * s)); x.moveTo(at(0.5 * s), at(-0.5)); x.lineTo(at(0.5 * s), at(0.5)); }
  for (let i = -50; i <= 50; i++) { const L = i % 10 === 0 ? 0.022 : i % 5 === 0 ? 0.015 : 0.009; for (const s of [1, -1]) { x.moveTo(at(i / 100), at(0.5 * s)); x.lineTo(at(i / 100), at((0.5 + L) * s)); x.moveTo(at(0.5 * s), at(i / 100)); x.lineTo(at((0.5 + L) * s), at(i / 100)); } } x.stroke();
  for (let i = -50; i <= 50; i += 10) { x.fillText(String(i), at(i / 100), at(0.535)); x.save(); x.translate(at(0.535), at(-i / 100)); x.rotate(-Math.PI / 2); x.fillText(String(i), 0, 0); x.restore(); }
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t;
}
