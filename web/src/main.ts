import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { parseSTL, type TriMesh } from '../../src/common/stl';
import { plyHeader } from '../../src/common/ply';
import { hangarTargetLayout } from '../../src/common/fiducials';
import type { MissionEvent } from '../../src/executor/mission';
import { groundUnit, tlsUnit, droneUnit, crawlerUnit, fixedLidar, type ArmUnit } from './models';
import hangarUrl from '../../assets/Hangar_model.stl?url';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1); // the hangar and every output are Z-up

const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const logEl = $('log');
const log = (m: string) => {
  logEl.textContent += m + '\n';
  logEl.scrollTop = logEl.scrollHeight;
};

// ---------------------------------------------------------------- scene
const view = $('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
view.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0d1014);
const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1000);
camera.position.set(-70, -85, 60);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0, 4);
controls.update();
scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x202020, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.2);
sun.position.set(-30, -50, 80);
scene.add(sun);
const legend = document.createElement('div');
legend.className = 'legend';
legend.innerHTML = '<span><i style="background:#4fd1c5"></i>precise scan</span><span><i style="background:#6b7480"></i>lidar</span><span><i style="background:#f2a541"></i>ground unit</span><span><i style="background:#b18cff"></i>drone</span><span><i style="background:#5ee08a"></i>laser scanner</span><span><i style="background:#f2c200"></i>underbody crawler</span><span><i style="background:#ff4d4d"></i>collision</span>';
view.appendChild(legend);

function resize() {
  const r = view.getBoundingClientRect();
  renderer.setSize(r.width, r.height, false);
  camera.aspect = r.width / r.height;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(view);

function meshGeometry(m: TriMesh) {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(m.positions, 3));
  g.computeVertexNormals();
  return g;
}

// hangar: faint surfaces + structural edges
fetch(hangarUrl)
  .then((r) => r.arrayBuffer())
  .then((b) => {
    const g = meshGeometry(parseSTL(b));
    scene.add(new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: 0x8090a0, transparent: true, opacity: 0.06, side: THREE.DoubleSide, depthWrite: false })));
    scene.add(new THREE.LineSegments(new THREE.EdgesGeometry(g, 35), new THREE.LineBasicMaterial({ color: 0x3a4655 })));
  });

// fiducials (surveyed targets)
const fidGroup = new THREE.Group();
fidGroup.visible = true; // surveyed targets shown from the start (toggle: fiducials)
scene.add(fidGroup);
{
  const targets = hangarTargetLayout({ floorSpacing: 1.0, floorSize: 0.4, wallSpacing: 6, wallSize: 1.0, roofSpacing: 8, roofSize: 1.2 });
  const pos: number[] = [];
  for (const t of targets) pos.push(...t.center);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  fidGroup.add(new THREE.Points(g, new THREE.PointsMaterial({ color: 0xffffff, size: 0.12, transparent: true, opacity: 0.35 })));
}

let objectMesh: THREE.Mesh | null = null;
const dynamic = new THREE.Group();
scene.add(dynamic);

// point cloud preview: one growing buffer
const CAP = 6_000_000;
const ptPos = new Float32Array(CAP * 3), ptCol = new Float32Array(CAP * 3);
const ptGeom = new THREE.BufferGeometry();
ptGeom.setAttribute('position', new THREE.BufferAttribute(ptPos, 3));
ptGeom.setAttribute('color', new THREE.BufferAttribute(ptCol, 3));
ptGeom.setDrawRange(0, 0);
const ptCloud = new THREE.Points(ptGeom, new THREE.PointsMaterial({ size: 0.035, vertexColors: true }));
ptCloud.frustumCulled = false;
scene.add(ptCloud);
let ptN = 0, ptDirtyFrom = 0;
function addPoints(xyz: Float32Array, precise: boolean) {
  const n = Math.min(xyz.length / 3, CAP - ptN);
  ptPos.set(xyz.subarray(0, n * 3), ptN * 3);
  for (let i = 0; i < n; i++) {
    const z = xyz[i * 3 + 2];
    const o = (ptN + i) * 3;
    if (precise) {
      const h = Math.min(1, z / 8);
      ptCol[o] = 0.3 + 0.6 * h; ptCol[o + 1] = 0.82 - 0.2 * h; ptCol[o + 2] = 0.77 - 0.4 * h;
    } else {
      ptCol[o] = 0.42; ptCol[o + 1] = 0.45; ptCol[o + 2] = 0.5;
    }
  }
  ptN += n;
}
function flushPoints() {
  if (ptN === ptDirtyFrom) return;
  const pa = ptGeom.getAttribute('position') as THREE.BufferAttribute, ca = ptGeom.getAttribute('color') as THREE.BufferAttribute;
  pa.clearUpdateRanges(); ca.clearUpdateRanges();
  pa.addUpdateRange(ptDirtyFrom * 3, (ptN - ptDirtyFrom) * 3);
  ca.addUpdateRange(ptDirtyFrom * 3, (ptN - ptDirtyFrom) * 3);
  pa.needsUpdate = true; ca.needsUpdate = true;
  ptGeom.setDrawRange(0, ptN);
  ptDirtyFrom = ptN;
}

// ---------------------------------------------------------------- robots
interface UnitViz {
  id: string;
  kind: 'ground' | 'drone' | 'tls' | 'crawler';
  obj: THREE.Group;
  path: number[];
  pathLine: THREE.Line;
  move: { t0: number; t1: number; pts: number[][] } | null;
  status: string;
  captures: number;
  arm?: ArmUnit;
  lift?: (s: number) => void;
  point?: (R: number[], z?: number, reach?: number) => void;
  planned?: THREE.Line;
}
const units = new Map<string, UnitViz>();
const pathsGroup = new THREE.Group();
dynamic.add(pathsGroup);
const frustGroup = new THREE.Group();
dynamic.add(frustGroup);

// TLS scan window: a fan of rays at the window edges, drawn to 8 m
function tlsWedge(pos: number[], w: { azMin: number; azMax: number; elMin: number; elMax: number }, ok: boolean) {
  const v: number[] = [];
  const R = 8, d2r = Math.PI / 180;
  const ray = (az: number, el: number) => [pos[0] + R * Math.cos(el * d2r) * Math.cos(az * d2r), pos[1] + R * Math.cos(el * d2r) * Math.sin(az * d2r), pos[2] + R * Math.sin(el * d2r)];
  const n = Math.max(2, Math.ceil((w.azMax - w.azMin) / 15));
  for (const el of [w.elMin, w.elMax]) {
    let prev = ray(w.azMin, el);
    for (let i = 1; i <= n; i++) {
      const q = ray(w.azMin + ((w.azMax - w.azMin) * i) / n, el);
      v.push(...prev, ...q);
      prev = q;
    }
  }
  for (let i = 0; i <= n; i += Math.max(1, Math.floor(n / 4))) {
    const az = w.azMin + ((w.azMax - w.azMin) * i) / n;
    v.push(...pos, ...ray(az, w.elMin), ...pos, ...ray(az, w.elMax), ...ray(az, w.elMin), ...ray(az, w.elMax));
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
  return new THREE.LineSegments(geo, new THREE.LineBasicMaterial({ color: ok ? 0x5ee08a : 0xff6b6b, transparent: true, opacity: 0.6 }));
}
function addUnit(id: string, kind: 'ground' | 'drone' | 'tls' | 'crawler', dock: number[], sensors: string[] = [], upOnly = false, mast = false, ext = false) {
  let arm: ArmUnit | undefined, lift: ((s: number) => void) | undefined, point: ((R: number[], z?: number, reach?: number) => void) | undefined;
  let obj: THREE.Group;
  if (kind === 'drone') { const d = droneUnit(upOnly ? 'up' : sensors.filter((s) => s.startsWith('zivid')).length > 1 ? 'both' : 'down'); obj = d.obj; point = d.point; }
  else if (kind === 'tls') { const t = tlsUnit(); obj = t.obj; lift = t.setStroke; }
  else if (kind === 'crawler') { const c = crawlerUnit(mast, ext); obj = c.obj; point = c.point; }
  else { arm = groundUnit(); obj = arm.obj; }
  obj.position.set(dock[0], dock[1], kind === 'drone' ? dock[2] + 0.75 : 0);
  dynamic.add(obj);
  if (kind === 'drone') {
    // battery-swap station deck (a structure in the BOM; the drone lands on it for every swap)
    const deck = new THREE.Mesh(new THREE.BoxGeometry(1.6, 1.6, 0.3), new THREE.MeshStandardMaterial({ color: 0x3b3f46, roughness: 0.7 }));
    deck.position.set(dock[0], dock[1], dock[2] + 0.15);
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.45, 0.55, 32), new THREE.MeshBasicMaterial({ color: 0xf2c200 }));
    ring.position.set(dock[0], dock[1], dock[2] + 0.305);
    dynamic.add(deck, ring);
  }
  if (kind === 'drone') obj.rotation.order = 'ZYX'; // yaw, then pitch about the body axis
  const pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: kind === 'drone' ? 0xb18cff : kind === 'tls' ? 0x5ee08a : kind === 'crawler' ? 0xf2c200 : 0xf2a541, transparent: true, opacity: 0.55 }));
  pathsGroup.add(pathLine);
  units.set(id, { id, kind, obj, path: [obj.position.x, obj.position.y, obj.position.z + 0.05], pathLine, move: null, status: 'docked', captures: 0, arm, lift, point });
}
function extendPath(u: UnitViz, p: number[]) {
  u.path.push(p[0], p[1], (u.kind === 'drone' ? p[2] : 0.05));
  const g = u.pathLine.geometry;
  let attr = g.getAttribute('position') as THREE.BufferAttribute | undefined;
  if (!attr || attr.array.length < u.path.length) {
    // grow by doubling, so a long run costs O(N) copies in total
    const buf = new Float32Array(Math.max(3072, (attr?.array.length ?? 0) * 2));
    buf.set(u.path);
    attr = new THREE.BufferAttribute(buf, 3);
    attr.setUsage(THREE.DynamicDrawUsage);
    g.setAttribute('position', attr);
  } else {
    (attr.array as Float32Array).set(u.path.slice(-3), u.path.length - 3);
    attr.needsUpdate = true;
  }
  g.setDrawRange(0, u.path.length / 3);
  g.computeBoundingSphere();
}

// scanner frustum (default Zivid 2+ LR110: 52.7 x 42.2 deg, drawn to 1.1 m)
function frustum(T: number[], R: number[], color: number, len = 1.1, hf = 52.7, vf = 42.2) {
  const ty = Math.tan((hf / 2) * Math.PI / 180) * len, tz = Math.tan((vf / 2) * Math.PI / 180) * len;
  const local = [[len, ty, tz], [len, -ty, tz], [len, -ty, -tz], [len, ty, -tz]];
  const w = local.map(([x, y, z]) => [T[0] + R[0] * x + R[1] * y + R[2] * z, T[1] + R[3] * x + R[4] * y + R[5] * z, T[2] + R[6] * x + R[7] * y + R[8] * z]);
  const v: number[] = [];
  for (let i = 0; i < 4; i++) v.push(...T, ...w[i], ...w[i], ...w[(i + 1) % 4]);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
  return new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.9 }));
}
const liveFrusta: { obj: THREE.Object3D; until: number }[] = [];

// fixed sensors: a puck + a wide, short cone showing the Mid-360 view
function addFixed(T: number[], R: number[]) {
  const puck = fixedLidar();
  puck.position.set(T[0], T[1], T[2]);
  if (R[8] < 0) puck.rotation.x = Math.PI;
  puck.scale.setScalar(3); // drawn 3x so the 65 mm sensor is visible at hangar scale
  dynamic.add(puck);
  const cone = new THREE.Mesh(new THREE.ConeGeometry(3.2, 1.6, 32, 1, true), new THREE.MeshBasicMaterial({ color: 0x3fa7ff, transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false }));
  cone.rotation.x = R[8] < 0 ? -Math.PI / 2 : Math.PI / 2; // apex at the sensor, opening down (inverted mount) or up
  cone.position.set(T[0], T[1], T[2] + (R[8] < 0 ? -0.8 : 0.8));
  frustGroup.add(cone);
}

// ---------------------------------------------------------------- playback
type Ev = MissionEvent & { at: number };
const queue: Ev[] = [];
let lastEnd = 0;
let playhead = 0, received = 0, speed = 60, running = false, background = false, collisionsN = 0, captures = 0, fused = 0;
const at = (e: MissionEvent) => {
  switch (e.type) {
    case 'points': return e.t;
    case 'move': return e.t0;
    case 'capture': return e.t;
    case 'tlsscan': return e.t0;
    case 'swap': return e.t;
    case 'charge': return e.t0;
    case 'collision': return e.ev.t;
    case 'progress': return e.simT;
    default: return 0;
  }
};
function enqueue(e: MissionEvent) {
  const ev = e as Ev;
  ev.at = at(e);
  received = Math.max(received, ev.at);
  // the clock stops at the end of the last motion or scan once the mission is over
  const end = (e as { t1?: number }).t1;
  lastEnd = Math.max(lastEnd, ev.at, typeof end === 'number' ? end : 0);
  // insertion keeps the queue ordered by sim time (events arrive nearly ordered)
  let i = queue.length;
  while (i > 0 && queue[i - 1].at > ev.at) i--;
  queue.splice(i, 0, ev);
}
function apply(e: Ev) {
  switch (e.type) {
    case 'fixed': addFixed(e.t, e.R); break;
    case 'units': for (const u of e.units) addUnit(u.id, u.kind, u.dock, u.sensors ?? [], !!u.upOnly, !!u.mast, !!u.ext); renderUnits(); break;
    case 'roi': {
      const s = [e.max[0] - e.min[0], e.max[1] - e.min[1], e.max[2] - e.min[2]];
      const box = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(s[0], s[1], s[2])), new THREE.LineBasicMaterial({ color: 0xf2a541, transparent: true, opacity: 0.5 }));
      box.position.set((e.max[0] + e.min[0]) / 2, (e.max[1] + e.min[1]) / 2, (e.max[2] + e.min[2]) / 2);
      dynamic.add(box);
      // frame the detected object (once per run)
      const c = new THREE.Vector3((e.max[0] + e.min[0]) / 2, (e.max[1] + e.min[1]) / 2, (e.max[2] + e.min[2]) / 2);
      const r = Math.max(4, Math.hypot(s[0], s[1], s[2]));
      const dir = camera.position.clone().sub(controls.target).normalize();
      controls.target.copy(c);
      camera.position.copy(c).addScaledVector(dir, r * 2.2);
      log(`object detected: ${e.min.map((v) => v.toFixed(1)).join(', ')} … ${e.max.map((v) => v.toFixed(1)).join(', ')}`);
      break;
    }
    case 'points': addPoints(e.xyz, e.precise); break;
    case 'move': {
      const u = units.get(e.unit);
      if (u) {
        u.move = { t0: e.t0, t1: Math.max(e.t1, e.t0 + 0.01), pts: e.path };
        u.status = 'moving';
        // planned path (dashed) until the unit arrives
        if (u.planned) { pathsGroup.remove(u.planned); u.planned.geometry.dispose(); }
        const pg = new THREE.BufferGeometry().setFromPoints(e.path.map((q) => new THREE.Vector3(q[0], q[1], u.kind === 'drone' ? q[2] : 0.08)));
        u.planned = new THREE.Line(pg, new THREE.LineDashedMaterial({ color: 0xffffff, dashSize: 0.4, gapSize: 0.3, transparent: true, opacity: 0.7 }));
        u.planned.computeLineDistances();
        pathsGroup.add(u.planned);
      }
      break;
    }
    case 'capture': {
      const u = units.get(e.unit);
      if (u) {
        u.move = null;
        u.obj.position.set(e.base[0], e.base[1], u.kind === 'drone' ? e.base[2] : 0);
        if (u.kind === 'ground') {
          u.obj.rotation.z = Math.atan2(e.sensorT[1] - e.base[1], e.sensorT[0] - e.base[0]);
          u.arm?.reach(e.sensorT, e.sensorR, e.stroke ?? Math.min(0.9, Math.max(0, e.sensorT[2] - 1.6)));
        }
        if (u.kind === 'crawler') {
          u.obj.rotation.z = e.base[2];
          u.point?.(e.sensorR, e.sensorT[2], Math.hypot(e.sensorT[0] - e.base[0], e.sensorT[1] - e.base[1]));
        }
        if (u.kind === 'drone') {
          // hovering level, nose toward the view direction (the gimbal pitches, the body yaws)
          const dx = e.sensorR[0], dy = e.sensorR[3];
          if (Math.hypot(dx, dy) > 0.05) u.obj.rotation.z = Math.atan2(dy, dx);
          u.obj.rotation.y = 0;
          u.point?.(e.sensorR);
        }
        extendPath(u, [e.base[0], e.base[1], e.base[2]]);
        u.captures++;
        u.status = e.ok ? 'scanning' : 'pose rejected';
      }
      captures++;
      // field of view of the product that captured (Zivid 2+ M60 on the crawler, LR110 elsewhere), drawn to its working distance
      const f = e.product === 'zivid2plus_m60' ? frustum(e.sensorT, e.sensorR, e.ok ? 0x4fd1c5 : 0xff6b6b, 0.6, 50.8, 42.0) : frustum(e.sensorT, e.sensorR, e.ok ? 0x4fd1c5 : 0xff6b6b);
      frustGroup.add(f);
      liveFrusta.push({ obj: f, until: e.t + 20 });
      break;
    }
    case 'tlsscan': {
      const u = units.get(e.unit);
      if (u) {
        u.move = null;
        u.obj.position.set(e.pos[0], e.pos[1], 0);
        u.lift?.(Math.max(0, Math.min(0.9, e.pos[2] - 1.1)));
        extendPath(u, e.pos);
        u.captures++;
        u.status = e.ok ? `laser scan (${(e.points / 1e6).toFixed(1)} M pts)` : 'registration failed';
      }
      captures++;
      const f = tlsWedge(e.pos, e.win, e.ok);
      frustGroup.add(f);
      liveFrusta.push({ obj: f, until: e.t1 + 30 });
      break;
    }
    case 'swap': { const u = units.get(e.unit); if (u) u.status = 'battery swap'; break; }
    case 'charge': { const u = units.get(e.unit); if (u) u.status = `charging at dock (${((e.t1 - e.t0) / 60).toFixed(0)} min)`; break; }
    case 'collision': {
      collisionsN++;
      const s = new THREE.Mesh(new THREE.SphereGeometry(0.25, 12, 8), new THREE.MeshBasicMaterial({ color: 0xff4d4d }));
      s.position.set(...(e.ev.at as [number, number, number]));
      dynamic.add(s);
      log(`COLLISION t=${e.ev.t.toFixed(0)} s: ${e.ev.unit} ${e.ev.part} with ${e.ev.with}`);
      break;
    }
    case 'progress': fused = e.fused; $('sWall').textContent = e.wall.toFixed(0) + ' s'; break;
  }
}
function animateUnits() {
  for (const u of units.values()) {
    if (!u.move) continue;
    if (playhead >= u.move.t1 && u.planned) { pathsGroup.remove(u.planned); u.planned.geometry.dispose(); u.planned = undefined; }
    const f = Math.min(1, Math.max(0, (playhead - u.move.t0) / (u.move.t1 - u.move.t0)));
    const pts = u.move.pts;
    let L = 0;
    const seg: number[] = [];
    for (let i = 1; i < pts.length; i++) { const d = Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1], pts[i][2] - pts[i - 1][2]); seg.push(d); L += d; }
    let s = f * L, i = 0;
    while (i < seg.length - 1 && s > seg[i]) { s -= seg[i]; i++; }
    const a = pts[i], b = pts[Math.min(i + 1, pts.length - 1)], t = seg[i] ? s / seg[i] : 1;
    u.obj.position.set(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, u.kind === 'drone' ? a[2] + (b[2] - a[2]) * t : 0);
    if (u.kind !== 'drone' && seg[i]) u.obj.rotation.z = Math.atan2(b[1] - a[1], b[0] - a[0]);
    if (u.kind === 'drone' && seg[i]) {
      // flight attitude: nose along the horizontal track, pitched forward up to ~6 deg in cruise,
      // level in vertical climbs and descents (take-off, landing, holding climbs)
      const h = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (h > 0.05) u.obj.rotation.z = Math.atan2(b[1] - a[1], b[0] - a[0]);
      u.obj.rotation.y = f > 0 && f < 1 ? 0.1 * (h / seg[i]) : 0;
    }
  }
}
const fmt = (s: number) => `${Math.floor(s / 3600)}:${String(Math.floor((s % 3600) / 60)).padStart(2, '0')}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
function renderUnits() {
  $('units').innerHTML = [...units.values()].map((u) => `<div class="u"><span>${u.id} · ${u.kind}</span><i>${u.status} · ${u.captures} scans</i></div>`).join('');
}

let last = performance.now(), uiTick = 0;
function frame(now: number) {
  const dt = (now - last) / 1000;
  last = now;
  if (!background) {
    // never run ahead of what the simulation has produced
    // never run ahead of the simulation while it runs; once it is done, stop at the end of the last event
    playhead = speed === Infinity ? (running ? received : lastEnd) : Math.min(playhead + dt * speed, running ? received : lastEnd);
    let k = 0;
    while (queue.length && queue[0].at <= playhead && k++ < 4000) apply(queue.shift()!);
    if (!running && !queue.length) playhead = Math.max(playhead, 0);
    animateUnits();
    for (let i = liveFrusta.length - 1; i >= 0; i--) if (liveFrusta[i].until < playhead) { frustGroup.remove(liveFrusta[i].obj); liveFrusta[i].obj.traverse((o: any) => o.geometry?.dispose()); liveFrusta.splice(i, 1); }
    flushPoints();
  }
  if (++uiTick % 10 === 0) {
    $('sClock').textContent = fmt(Math.max(0, playhead));
    $('sCaps').textContent = String(captures);
    $('sPts').textContent = fused.toLocaleString();
    $('sCol').textContent = String(collisionsN);
    renderUnits();
  }
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

// ---------------------------------------------------------------- UI + worker
const worker = new Worker(new URL('./worker.ts', import.meta.url), { type: 'module' });
let stlBuf: ArrayBuffer | null = null, result: { points: number; storage: string; mem: Uint8Array[] | null; log: string } | null = null;
worker.postMessage({ type: 'systems' });

worker.onmessage = (m) => {
  const d = m.data;
  if (d.type === 'systems') {
    const sel = $<HTMLSelectElement>('system');
    sel.innerHTML = d.names.map((n: string) => `<option${n === (new URLSearchParams(location.search).get('system') ?? 'baseline_1u1d2t1c') ? ' selected' : ''}>${n}</option>`).join('');
  } else if (d.type === 'log') log(d.msg);
  else if (d.type === 'ev') enqueue(d.ev);
  else if (d.type === 'error') { log('ERROR ' + d.msg); $('sStatus').textContent = 'error'; running = false; $<HTMLButtonElement>('run').disabled = false; }
  else if (d.type === 'done') {
    running = false;
    result = d;
    lastEnd = Math.max(lastEnd, d.simT ?? 0);
    for (const u of units.values()) { u.status = 'done'; u.move = null; }
    if (background) { background = false; speed = Infinity; }
    $('sStatus').textContent = `done · ${d.points.toLocaleString()} pts`;
    $('sWall').textContent = d.wall.toFixed(0) + ' s';
    log(`mission complete: sim ${fmt(d.simT)}, ${d.points.toLocaleString()} points (${d.storage})`);
    $('out').hidden = false;
    $<HTMLButtonElement>('run').disabled = false;
  }
};

function loadStl(f: File | { name: string; arrayBuffer: () => Promise<ArrayBuffer> }) {
  f.arrayBuffer().then((b) => {
    stlBuf = b;
    const m = parseSTL(b);
    if (objectMesh) { scene.remove(objectMesh); objectMesh.geometry.dispose(); }
    objectMesh = new THREE.Mesh(meshGeometry(m), new THREE.MeshStandardMaterial({ color: 0xc9b38f, transparent: true, opacity: 0.28, depthWrite: false, side: THREE.DoubleSide }));
    objectMesh.visible = $<HTMLInputElement>('showObj').checked;
    scene.add(objectMesh);
    $('dropText').textContent = `${f.name} · ${m.triangleCount.toLocaleString()} triangles`;
    $('drop').classList.add('ok');
    $<HTMLButtonElement>('run').disabled = false;
  });
}
$<HTMLInputElement>('stl').onchange = (e) => { const f = (e.target as HTMLInputElement).files?.[0]; if (f) loadStl(f); };
const loadSample = (name: string) => {
  // until the new file is in, Run would start the previous object
  stlBuf = null;
  $<HTMLButtonElement>('run').disabled = true;
  $('dropText').textContent = `loading ${name}.stl …`;
  return fetch(`./samples/${name}.stl`).then((r) => r.arrayBuffer()).then((b) => loadStl({ name: `${name}.stl (sample)`, arrayBuffer: async () => b }));
};
$<HTMLSelectElement>('sample').onchange = (e) => { const v = (e.target as HTMLSelectElement).value; if (v) loadSample(v); };
{
  const q = new URLSearchParams(location.search);
  const s = q.get('sample');
  if (s) {
    $<HTMLSelectElement>('sample').value = s;
    loadSample(s).then(() => { if (q.has('autorun')) setTimeout(() => $('run').click(), 300); });
  }
}
const drop = $('drop');
drop.ondragover = (e) => { e.preventDefault(); drop.classList.add('over'); };
drop.ondragleave = () => drop.classList.remove('over');
drop.ondrop = (e) => { e.preventDefault(); drop.classList.remove('over'); const f = e.dataTransfer?.files[0]; if (f) loadStl(f); };

function reset() {
  queue.length = 0; playhead = 0; received = 0; lastEnd = 0; captures = 0; fused = 0; collisionsN = 0; ptN = 0; ptDirtyFrom = 0; ptGeom.setDrawRange(0, 0);
  for (const c of [...dynamic.children]) if (c !== pathsGroup && c !== frustGroup) dynamic.remove(c);
  pathsGroup.clear(); frustGroup.clear(); liveFrusta.length = 0; units.clear(); result = null;
  $('out').hidden = true; logEl.textContent = '';
  $('sWall').textContent = '–';
}
$('run').onclick = () => {
  if (!stlBuf) return;
  reset();
  running = true;
  background = $<HTMLInputElement>('bg').checked;
  $('sStatus').textContent = background ? 'running (background)' : 'running';
  $<HTMLButtonElement>('run').disabled = true;
  worker.postMessage({ type: 'run', stl: stlBuf.slice(0), system: $<HTMLSelectElement>('system').value, seed: +$<HTMLInputElement>('seed').value, maxSimMin: +$<HTMLInputElement>('maxSim').value, maxWallS: +$<HTMLInputElement>('maxWall').value, decimate: +$<HTMLInputElement>('decimate').value });
};
for (const b of $('speed').querySelectorAll('button')) b.addEventListener('click', () => {
  speed = Number((b as HTMLElement).dataset.s);
  for (const o of $('speed').querySelectorAll('button')) o.classList.toggle('on', o === b);
});
$<HTMLInputElement>('bg').onchange = (e) => { background = (e.target as HTMLInputElement).checked && running; };
$<HTMLInputElement>('showObj').onchange = (e) => { if (objectMesh) objectMesh.visible = (e.target as HTMLInputElement).checked; };
$<HTMLInputElement>('showFrust').onchange = (e) => { frustGroup.visible = (e.target as HTMLInputElement).checked; };
$<HTMLInputElement>('showPaths').onchange = (e) => { pathsGroup.visible = (e.target as HTMLInputElement).checked; };
$<HTMLInputElement>('showFid').onchange = (e) => { fidGroup.visible = (e.target as HTMLInputElement).checked; };

function download(blob: Blob, name: string) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 60_000);
}
$('dlPly').onclick = async () => {
  if (!result) return;
  const header = plyHeader(result.points);
  let body: Blob;
  if (result.storage === 'opfs') {
    const root = await navigator.storage.getDirectory();
    body = await (await root.getFileHandle('scan-body.bin')).getFile(); // a File is disk-backed: no copy into memory
  } else body = new Blob(result.mem! as BlobPart[]);
  download(new Blob([header as BlobPart, body], { type: 'application/octet-stream' }), 'scan.ply');
};
$('dlLog').onclick = () => { if (result) download(new Blob([result.log], { type: 'application/json' }), 'run_log.json'); };
