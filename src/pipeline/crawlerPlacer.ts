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
  sensorZ: number; // scanner optical centre above the floor (PTU on the deck); with a mast: its stowed (top) height
  /** vertical mast at the front of the body: forward offset of the head from the body centre (0 = no mast,
   *  PTU on the deck above the centre), head height range and mast speed */
  mastX: number;
  zMin: number;
  zMax: number;
  mastSpeed: number;
  /** horizontal axis on the mast carriage: the head slides up to maxExt further forward (0 = none) */
  maxExt: number;
  /** forward offset of the vertical rail from the body centre */
  railX: number;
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
  mastX: 0,
  zMin: 0.4,
  zMax: 0.4,
  mastSpeed: 1,
  maxExt: 0,
  railX: 0,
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

/**
 * Same Jackal with the PTU-5 + Zivid 2+ M60 on an igus drylin SAW-1040 vertical axis (300 mm stroke) on the front
 * bumper: the head travels from 0.15 m (ahead of the bumper, low enough to look up into 15-50 cm undersides from
 * beside the object) to 0.45 m (the deck-mounted height), and is stowed at the top while driving. The head and
 * mast stick out 0.32 m + ~0.1 m ahead of the body centre, so the navigation radius grows to cover them.
 */
export const JACKAL_MAST_GEOMETRY: CrawlerGeometry = {
  ...JACKAL_PTU_GEOMETRY,
  sensorZ: 0.45,
  mastX: 0.32,
  zMin: 0.2,
  zMax: 0.45,
  mastSpeed: 0.08,
  maxExt: 0,
  railX: 0.27,
  stowedHeight: 0.62, // top of the rail with its motor: the unit's height while driving (head stowed at 0.45)
  radius: Math.hypot(0.32 + 0.1, 0.215),
};

/**
 * Mast plus a horizontal igus drylin axis (500 mm stroke) on the mast carriage: the head slides forward under
 * an overhang at its working height while the body and the vertical rail stay clear of it. Driving: retracted
 * and at the top, so the nav radius only has to cover the body, the rail and the retracted head.
 */
export const JACKAL_MAST_EXT_GEOMETRY: CrawlerGeometry = { ...JACKAL_MAST_GEOMETRY, maxExt: 0.5 };

export class CrawlerPlacer implements Placer {
  private yawCache = new Map<number, { yaw: number; n: number; stamp: number }>();
  stamp = 0; // bump when the occupancy map changed enough to recheck target visibility
  private walls: Target[];
  constructor(private occ: OccupancyGrid, private nav: NavGrid, private g: CrawlerGeometry, private cam: CameraModel, targets: Target[], private twoCams = false) {
    this.walls = targets.filter((t) => t.kind === 'wall');
  }

  place(sensor: [number, number, number], dir: [number, number, number]): Placement | null {
    if (dir[2] < this.g.minUpDz) return null;
    if (this.g.mastX === 0) {
      if (!this.nav.traversable(sensor[0], sensor[1])) return null;
      const best = this.bestYaw(sensor[0], sensor[1]);
      if (best.n < this.g.minTargets) return null;
      return { base: [sensor[0], sensor[1], best.yaw], stroke: 0, shoulder: [sensor[0], sensor[1], this.g.sensorZ - 0.1] };
    }
    // mast: the head is mastX ahead of the body centre at a height on the mast. Try 8 headings; the body must
    // park on a traversable cell, the head and the mast column must be in known-free space, and both body
    // cameras must be predicted to see targets.
    if (sensor[2] < this.g.zMin - 1e-6 || sensor[2] > this.g.zMax + 1e-6) return null;
    // head clearance matches the 0.12 m head sphere + margin; the floor layer (k = 0) is excluded, hence zMin 0.2
    if (this.occ.ballWorst(sensor[0], sensor[1], sensor[2], 0.15, 0) !== 0) return null;
    let best: { yaw: number; n: number; base: [number, number]; ext: number } | null = null;
    const exts = this.g.maxExt > 0 ? [0, this.g.maxExt / 2, this.g.maxExt] : [0];
    for (let a = 0; a < 8; a++) {
      const yaw = (a * Math.PI) / 4, cy = Math.cos(yaw), sy = Math.sin(yaw);
      for (const ext of exts) {
        const reach = this.g.mastX + ext;
        const bx = sensor[0] - reach * cy, by = sensor[1] - reach * sy;
        if (!this.nav.traversable(bx, by)) continue;
        // the vertical rail (floor to stowed height) and the horizontal arm (rail -> head, at head height)
        const rx = bx + this.g.railX * cy, ry = by + this.g.railX * sy;
        if (!this.occ.segmentFree([rx, ry, 0.2], [rx, ry, this.g.stowedHeight], 0, false)) continue;
        if (ext > 0 && this.occ.ballWorst((rx + sensor[0]) / 2, (ry + sensor[1]) / 2, sensor[2], Math.max(0.1, ext / 2 + 0.1), 0) !== 0) continue;
        const n = this.targetsAt(bx, by, yaw);
        // most predicted targets; on a tie the shorter extension (tried first) wins
        if (n >= this.g.minTargets && (!best || n > best.n)) best = { yaw, n, base: [bx, by], ext };
      }
    }
    if (!best) return null;
    return { base: [best.base[0], best.base[1], best.yaw], stroke: sensor[2] - this.g.zMin, ext: best.ext, shoulder: [sensor[0], sensor[1], 0.1] };
  }

  moveCost(cur: { base: [number, number, number]; sensor: [number, number, number]; stroke: number; ext?: number }, to: Placement): number {
    const d = Math.hypot(to.base[0] - cur.base[0], to.base[1] - cur.base[1]);
    // driving: the head goes up to the stowed (top) position and back down
    // both axes at the same speed; a drive retracts and raises the head first
    const ce = cur.ext ?? 0, te = to.ext ?? 0;
    const mast = this.g.mastX === 0 ? 0 : d > 0.05 ? ((this.g.zMax - this.g.zMin - cur.stroke) + to.stroke + ce + te) / this.g.mastSpeed : (Math.abs(to.stroke - cur.stroke) + Math.abs(te - ce)) / this.g.mastSpeed;
    return (d > 0.05 ? (d * 1.3) / this.g.speed + this.g.settleS : 0) + this.g.ptuS + mast;
  }

  private yawTargets = new Map<number, { n: number; stamp: number }>();
  /** predicted wall targets for a body pose (both cameras when fitted), cached on a 0.5 m grid per heading */
  targetsAt(x: number, y: number, yaw: number): number {
    const key = (Math.round(x / 0.5) * 100000 + Math.round(y / 0.5)) * 8 + Math.round(yaw / (Math.PI / 4)) % 8;
    const c = this.yawTargets.get(key);
    if (c && c.stamp === this.stamp) return c.n;
    const n = this.twoCams ? Math.min(this.predictTargets(x, y, yaw, this.g.camMount), this.predictTargets(x, y, yaw, this.g.camMount2)) * 2 : this.predictTargets(x, y, yaw, this.g.camMount);
    this.yawTargets.set(key, { n, stamp: this.stamp });
    return n;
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
