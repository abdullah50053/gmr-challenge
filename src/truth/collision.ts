/**
 * TRUTH SIDE: collision detection between our robots and the object, the hangar and each other.
 * Robot geometry: AMR body box, lift column box, arm as a capsule from shoulder to sensor, and a
 * sensor head sphere. Every hit is returned for display and for the run log (Rule 17).
 */
import * as THREE from 'three';
import type { MeshBVH } from 'three-mesh-bvh';

export interface UnitShape {
  unit: string;
  base: [number, number, number]; // x, y, yaw
  footprint: { length: number; width: number; height: number };
  liftTopZ: number;
  shoulder: [number, number, number];
  sensor: [number, number, number];
}

export interface CollisionEvent {
  t: number;
  unit: string;
  part: string;
  with: string;
  at: [number, number, number];
}

const box = new THREE.Box3();
const mat = new THREE.Matrix4();
const v = new THREE.Vector3();
const tgt: any = {};

function boxHits(bvh: MeshBVH, cx: number, cy: number, cz: number, yaw: number, sx: number, sy: number, sz: number): boolean {
  box.min.set(-sx / 2, -sy / 2, -sz / 2);
  box.max.set(sx / 2, sy / 2, sz / 2);
  mat.makeRotationZ(yaw).setPosition(cx, cy, cz);
  return bvh.intersectsBox(box, mat);
}

function capsuleHits(bvh: MeshBVH, a: number[], b: number[], r: number): [number, number, number] | null {
  const L = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
  const n = Math.max(1, Math.ceil(L / (r * 0.8)));
  for (let s = 0; s <= n; s++) {
    const t = s / n;
    v.set(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t);
    const hit = bvh.closestPointToPoint(v, tgt, 0, r);
    if (hit && hit.distance <= r) return [v.x, v.y, v.z];
  }
  return null;
}

export function checkUnit(shape: UnitShape, t: number, targets: { name: string; bvh: MeshBVH }[], skipFloor = true): CollisionEvent[] {
  const ev: CollisionEvent[] = [];
  const [x, y, yaw] = shape.base;
  const f = shape.footprint;
  for (const { name, bvh } of targets) {
    // AMR body: start 2 cm above the floor so the wheels resting on it are not a collision
    const zb0 = skipFloor && name === 'hangar' ? 0.02 : 0;
    if (boxHits(bvh, x, y, (f.height + zb0) / 2, yaw, f.length, f.width, f.height - zb0)) ev.push({ t, unit: shape.unit, part: 'amr_body', with: name, at: [x, y, f.height / 2] });
    const colH = shape.liftTopZ - f.height;
    if (colH > 0 && boxHits(bvh, x, y, f.height + colH / 2, yaw, 0.3, 0.3, colH)) ev.push({ t, unit: shape.unit, part: 'lift_column', with: name, at: [x, y, f.height + colH / 2] });
    const arm = capsuleHits(bvh, shape.shoulder, shape.sensor, 0.075);
    if (arm) ev.push({ t, unit: shape.unit, part: 'arm', with: name, at: arm });
    const head = capsuleHits(bvh, shape.sensor, shape.sensor, 0.12);
    if (head) ev.push({ t, unit: shape.unit, part: 'sensor_head', with: name, at: head });
  }
  return ev;
}

/** Drone: body as a sphere (rotor disk radius), gimbal + scanner as a capsule from body to sensor. */
export function checkDrone(unit: string, body: [number, number, number], sensor: [number, number, number] | null, bodyR: number, t: number, targets: { name: string; bvh: MeshBVH }[]): CollisionEvent[] {
  const ev: CollisionEvent[] = [];
  for (const { name, bvh } of targets) {
    v.set(body[0], body[1], body[2]);
    const hit = bvh.closestPointToPoint(v, tgt, 0, bodyR);
    if (hit && hit.distance <= bodyR) ev.push({ t, unit, part: 'drone_body', with: name, at: [...body] });
    if (sensor) {
      const h = capsuleHits(bvh, body, sensor, 0.08);
      if (h) ev.push({ t, unit, part: 'gimbal_scanner', with: name, at: h });
    }
  }
  return ev;
}
