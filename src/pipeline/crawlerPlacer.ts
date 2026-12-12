/**
 * PIPELINE SIDE: placement for the underbody crawler (Clearpath Jackal + FLIR PTU-5 + Zivid 2+ M60
 * looking up, body pose camera looking out). It scans the undersides the arm units cannot reach:
 * a UR10e on a lift cannot put a scanner below a wing or belly that sits 0.6-1.6 m off the floor
 * and look up at it, and a scanner-mounted pose camera looking down from there sees almost no
 * floor targets. The crawler drives under the object and takes its pose from the camera on its
 * body, which looks out horizontally at the 1 m wall target panels (tens of them, 10-45 m away:
 * very strong rotation, ~1 mm position), while the PTU points the scanner.
 *
 * The scanner sits at a fixed height above the floor (PTU tilt axis), so views are generated at
 * that height (see PlannerConfig.fixedSensorZ). A placement needs a traversable base cell in the
 * crawler's own (low) navigation grid and a body heading from which the pose camera is predicted
 * to see enough wall targets through known-free space.
 */
import type { Placer, Placement } from './planner.js';
import { OccupancyGrid, OCC } from './occupancy.js';
import { NavGrid } from './nav.js';
import { compose, lookAlong, poseFromXYZRPY, transformPoint, invert, type Pose } from '../common/pose.js';
import { project, type CameraModel, type Target } from '../common/fiducials.js';

export interface CrawlerGeometry {
  sensorZ: number; // scanner optical centre above the floor (PTU on the deck)
  stowedHeight: number;
  radius: number;
  speed: number;
  ptuS: number; // pan/tilt move + settle
  settleS: number;
  minUpDz: number; // the PTU points the scanner at most ~65 deg from vertical
  /** pose camera on the body (body frame: x forward, z up, origin on the floor) */
  camMount: Pose;
  /** second body camera (looking left), if fitted */
  camMount2: Pose;
  minTargets: number;
}

export const JACKAL_PTU_GEOMETRY: CrawlerGeometry = {
  sensorZ: 0.4, // 0.25 m deck + PTU-5 (~0.15 m) to the tilt axis
  stowedHeight: 0.45, // scanner stowed level while driving
  radius: Math.hypot(0.254, 0.215),
  speed: 0.5,
  ptuS: 1.5,
  settleS: 2,
  minUpDz: 0.42,
  camMount: lookAlong([0.22, 0, 0.3], [Math.cos(0.14), 0, Math.sin(0.14)]),
  camMount2: lookAlong([0, 0.19, 0.3], [0, Math.cos(0.14), Math.sin(0.14)]),
  minTargets: 8,
};

export class CrawlerPlacer implements Placer {
  private yawCache = new Map<number, { yaw: number; n: number; stamp: number }>();
  stamp = 0; // bump when the occupancy map changed enough to recheck target visibility
  private walls: Target[];
  constructor(private occ: OccupancyGrid, private nav: NavGrid, private g: CrawlerGeometry, private cam: CameraModel, targets: Target[], private twoCams = false) {
    this.walls = targets.filter((t) => t.kind === 'wall');
  }

  place(sensor: [number, number, number], dir: [number, number, number]): Placement | null {
    if (dir[2] < this.g.minUpDz) return null;
    if (!this.nav.traversable(sensor[0], sensor[1])) return null;
    const best = this.bestYaw(sensor[0], sensor[1]);
    if (best.n < this.g.minTargets) return null;
    return { base: [sensor[0], sensor[1], best.yaw], stroke: 0, shoulder: [sensor[0], sensor[1], this.g.sensorZ - 0.1] };
  }

  moveCost(cur: { base: [number, number, number]; sensor: [number, number, number]; stroke: number }, to: Placement): number {
    const d = Math.hypot(to.base[0] - cur.base[0], to.base[1] - cur.base[1]);
    return (d > 0.05 ? (d * 1.3) / this.g.speed + this.g.settleS : 0) + this.g.ptuS;
  }

  /** Body heading (8 choices) from which the pose camera is predicted to see the most wall targets. */
  bestYaw(x: number, y: number): { yaw: number; n: number } {
    const key = Math.round(x / 0.5) * 100000 + Math.round(y / 0.5);
    const c = this.yawCache.get(key);
    if (c && c.stamp === this.stamp) return c;
    let best = { yaw: 0, n: -1 };
    for (let a = 0; a < 8; a++) {
      const yaw = (a * Math.PI) / 4;
      // with two cameras at 90 deg each one's weak (depth) axis is the other's strong one: need both to see targets
      const n = this.twoCams ? Math.min(this.predictTargets(x, y, yaw, this.g.camMount), this.predictTargets(x, y, yaw, this.g.camMount2)) * 2 : this.predictTargets(x, y, yaw, this.g.camMount);
      if (n > best.n) best = { yaw, n };
    }
    const r = { ...best, stamp: this.stamp };
    this.yawCache.set(key, r);
    return r;
  }

  /** wall targets inside the camera image, big enough, facing it, with a line of sight not through known-occupied space */
  predictTargets(x: number, y: number, yaw: number, mount: Pose): number {
    const camW = compose(poseFromXYZRPY(x, y, 0, 0, 0, yaw), mount);
    const inv = invert(camW);
    const o = camW.t;
    let n = 0;
    for (const t of this.walls) {
      const dx = t.center[0] - o[0], dy = t.center[1] - o[1], dz = t.center[2] - o[2];
      const d = Math.hypot(dx, dy, dz);
      if (d > 44 || d < 1) continue;
      if (-(dx * t.normal[0] + dy * t.normal[1] + dz * t.normal[2]) / d < Math.cos((65 * Math.PI) / 180)) continue;
      const p = transformPoint(inv, t.center[0], t.center[1], t.center[2]);
      const px = project(this.cam, p[0], p[1], p[2]);
      if (!px || px[0] < 40 || px[1] < 40 || px[0] > this.cam.width - 40 || px[1] > this.cam.height - 40) continue;
      if ((this.cam.f * t.size) / d < 16) continue;
      if (!this.losClear(o, t.center, d)) continue;
      n++;
    }
    return n;
  }

  private losClear(a: ArrayLike<number>, b: [number, number, number], d: number): boolean {
    const n = Math.ceil(d / 0.3);
    for (let s = 1; s < n - 1; s++) {
      const t = s / n;
      if (this.occ.stateAt(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t) === OCC) return false;
    }
    return true;
  }
}
