/**
 * TRUTH SIDE. The only module family that may hold the object mesh. It is used for exactly
 * three things the FAQ allows: building the scene, generating simulated sensor measurements
 * (raycasting), and collision detection. Nothing from here may flow into src/pipeline except
 * through src/executor, and only as sensor-frame measurements.
 */
import * as THREE from 'three';
import { MeshBVH, SAH } from 'three-mesh-bvh';
import type { TriMesh } from '../common/stl.js';
import type { Pose } from '../common/pose.js';

export const LABEL_NONE = 0, LABEL_HANGAR = 1, LABEL_OBJECT = 2, LABEL_ROBOT = 3;

export function buildBVH(mesh: TriMesh): MeshBVH {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(mesh.positions, 3));
  return new MeshBVH(g, { targetLeafSize: 8, strategy: SAH });
}

export interface CastResult {
  dist: Float32Array; // Infinity = no hit within range
  cosInc: Float32Array; // |cos| of incidence angle at hit
  label: Uint8Array; // truth-only label of what was hit (never sent to the pipeline)
}

export class TruthScene {
  readonly hangar: MeshBVH;
  readonly object: MeshBVH | null;
  /** dynamic occluders (robot link meshes in world frame), updated by the executor */
  private occluders: MeshBVH[] = [];
  private ray = new THREE.Ray();
  private n = new THREE.Vector3();

  constructor(hangar: TriMesh, object: TriMesh | null) {
    this.hangar = buildBVH(hangar);
    this.object = object ? buildBVH(object) : null;
  }

  setOccluders(bvhs: MeshBVH[]) {
    this.occluders = bvhs;
  }

  /** other robots as occluders: vertical cylinders in world frame (one merged mesh, one BVH) */
  setRobots(cyl: { x: number; y: number; z0: number; z1: number; r: number }[]) {
    if (!cyl.length) { this.occluders = []; return; }
    const N = 16, tri: number[] = [];
    for (const c of cyl) {
      for (let k = 0; k < N; k++) {
        const a0 = (2 * Math.PI * k) / N, a1 = (2 * Math.PI * (k + 1)) / N;
        const x0 = c.x + c.r * Math.cos(a0), y0 = c.y + c.r * Math.sin(a0), x1 = c.x + c.r * Math.cos(a1), y1 = c.y + c.r * Math.sin(a1);
        tri.push(x0, y0, c.z0, x1, y1, c.z0, x1, y1, c.z1, x0, y0, c.z0, x1, y1, c.z1, x0, y0, c.z1);
        tri.push(c.x, c.y, c.z1, x0, y0, c.z1, x1, y1, c.z1, c.x, c.y, c.z0, x1, y1, c.z0, x0, y0, c.z0);
      }
    }
    this.occluders = [buildBVH({ positions: new Float32Array(tri) } as TriMesh)];
  }

  /** Cast rays given in the sensor frame from the sensor's TRUE pose. */
  cast(pose: Pose, dirs: Float32Array, count: number, maxRange: number, out?: CastResult): CastResult {
    const res = out ?? { dist: new Float32Array(count), cosInc: new Float32Array(count), label: new Uint8Array(count) };
    const R = pose.R, t = pose.t;
    const ray = this.ray;
    ray.origin.set(t[0], t[1], t[2]);
    // Object and robots first: a near hit shortens the far limit of the (large) hangar query.
    const targets: [MeshBVH, number][] = [];
    if (this.object) targets.push([this.object, LABEL_OBJECT]);
    for (const o of this.occluders) targets.push([o, LABEL_ROBOT]);
    targets.push([this.hangar, LABEL_HANGAR]);
    for (let i = 0; i < count; i++) {
      const x = dirs[i * 3], y = dirs[i * 3 + 1], z = dirs[i * 3 + 2];
      ray.direction.set(R[0] * x + R[1] * y + R[2] * z, R[3] * x + R[4] * y + R[5] * z, R[6] * x + R[7] * y + R[8] * z);
      let best = maxRange, lab = LABEL_NONE, cos = 0;
      for (const [bvh, l] of targets) {
        const hit = bvh.raycastFirst(ray, THREE.DoubleSide, 0, best);
        if (hit && hit.distance < best) {
          best = hit.distance;
          lab = l;
          const f = hit.face!;
          this.n.copy(f.normal);
          cos = Math.abs(this.n.dot(ray.direction));
        }
      }
      res.dist[i] = lab === LABEL_NONE ? Infinity : best;
      res.cosInc[i] = cos;
      res.label[i] = lab;
    }
    return res;
  }
}
