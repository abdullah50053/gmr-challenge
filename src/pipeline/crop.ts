/**
 * PIPELINE SIDE: remove returns from the known hangar (walls, floor, catwalks, stairs, crane,
 * roof) using ONLY the hangar map. The threshold adapts to each point's expected noise
 * (max(3 mm, 3 sigma)), so precise points on an object resting on the floor survive while
 * noisy lidar floor returns are removed. (The GMR sample used a fixed 25 mm, which deletes the
 * bottom edge of every object.)
 *
 * Fast path: a 0.5 m 2D grid marks every column that contains hangar structure other than the
 * floor (walls, catwalks, stairs, crane...). Points in unmarked columns, above the floor band and
 * below the crane, skip the exact BVH distance query.
 */
import * as THREE from 'three';
import type { MeshBVH } from 'three-mesh-bvh';
import { HANGAR_INTERIOR as I } from '../hw/validate.js';
import type { TriMesh } from '../common/stl.js';

const CELL = 0.5;

export class HangarCrop {
  private v = new THREE.Vector3();
  private target: any = {};
  private nx = Math.ceil((I.xmax - I.xmin) / CELL);
  private ny = Math.ceil((I.ymax - I.ymin) / CELL);
  private structure: Uint8Array;
  private structureMaxZ = 18;

  constructor(private hangar: MeshBVH, mesh: TriMesh) {
    this.structure = new Uint8Array(this.nx * this.ny);
    const p = mesh.positions;
    const mark = (x: number, y: number) => {
      const i = Math.floor((x - I.xmin) / CELL), j = Math.floor((y - I.ymin) / CELL);
      for (let dj = -2; dj <= 2; dj++)
        for (let di = -2; di <= 2; di++) {
          const a = i + di, b = j + dj;
          if (a >= 0 && b >= 0 && a < this.nx && b < this.ny) this.structure[b * this.nx + a] = 1;
        }
    };
    for (let t = 0; t < p.length; t += 9) {
      const zmax = Math.max(p[t + 2], p[t + 5], p[t + 8]);
      const zmin = Math.min(p[t + 2], p[t + 5], p[t + 8]);
      if (zmax < 0.005 || zmin > this.structureMaxZ) continue; // floor plane / crane & roof handled by z test
      // rasterise the triangle's bounding box (triangles here are small; walls get marked fully)
      const xs = [p[t], p[t + 3], p[t + 6]], ys = [p[t + 1], p[t + 4], p[t + 7]];
      for (let x = Math.min(...xs); x <= Math.max(...xs) + CELL; x += CELL) for (let y = Math.min(...ys); y <= Math.max(...ys) + CELL; y += CELL) mark(Math.min(x, Math.max(...xs)), Math.min(y, Math.max(...ys)));
    }
  }

  /** true if the point should be KEPT (it is not the hangar) */
  keep(x: number, y: number, z: number, sigma: number): boolean {
    const thr = Math.max(0.003, 3 * sigma);
    if (x <= I.xmin + thr || x >= I.xmax - thr || y <= I.ymin + thr || y >= I.ymax - thr || z <= thr || z >= I.zmax) return false;
    const i = Math.floor((x - I.xmin) / CELL), j = Math.floor((y - I.ymin) / CELL);
    if (z < this.structureMaxZ - thr && !this.structure[j * this.nx + i]) return true;
    const hit = this.hangar.closestPointToPoint(this.v.set(x, y, z), this.target, 0, thr);
    return !hit || hit.distance > thr;
  }
}
