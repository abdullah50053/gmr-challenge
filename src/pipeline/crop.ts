/**
 * PIPELINE SIDE: remove returns from the known hangar (walls, floor, catwalks, crane, roof)
 * using ONLY the hangar map. The threshold adapts to each point's expected noise
 * (max(3 mm, 3 sigma)), so precise points on an object resting on the floor survive while
 * noisy lidar floor returns are removed. (The GMR sample used a fixed 25 mm, which deletes the
 * bottom edge of every object.)
 */
import * as THREE from 'three';
import type { MeshBVH } from 'three-mesh-bvh';
import { HANGAR_INTERIOR as I } from '../hw/validate.js';

export class HangarCrop {
  private v = new THREE.Vector3();
  private target: any = {};
  constructor(private hangar: MeshBVH) {}

  /** true if the point should be KEPT (it is not the hangar) */
  keep(x: number, y: number, z: number, sigma: number): boolean {
    const thr = Math.max(0.003, 3 * sigma);
    if (x <= I.xmin + thr || x >= I.xmax - thr || y <= I.ymin + thr || y >= I.ymax - thr || z <= thr || z >= I.zmax) return false;
    // fast path: away from all hangar structure (walls/catwalks within ~2.5 m of walls, crane & roof above 18 m)
    const wallDist = Math.min(x - I.xmin, I.xmax - x, y - I.ymin, I.ymax - y);
    if (wallDist > 2.5 + thr && z > thr + 0.001 && z < 18 - thr) return true;
    const hit = this.hangar.closestPointToPoint(this.v.set(x, y, z), this.target, 0, thr);
    return !hit || hit.distance > thr;
  }
}
