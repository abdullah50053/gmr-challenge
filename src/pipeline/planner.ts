/**
 * PIPELINE SIDE: next-best-view planning for the mobile precision units.
 *
 * Targets are surfels of the sensed object model that do not yet have enough PRECISE points.
 * For a sample of such surfels we propose sensor poses on the surface normal at the scanner's
 * optimal standoff (plus tilted variants), keep only poses the unit can physically reach with
 * known-free space for the base, lift, arm and sensor head, and score each by how many
 * uncovered surfels it is predicted to see (range, field of view, incidence, line of sight in
 * the occupancy map). Views are chosen greedily by predicted gain per second of robot time.
 * Everything here uses only sensed data, the hangar map and our own hardware specs.
 */
import { OccupancyGrid } from './occupancy.js';
import { SurfelMap } from './surfels.js';
import { NavGrid } from './nav.js';
import { lookAlong, type Pose } from '../common/pose.js';
import { solveReach, armMoveTime, type UnitGeometry } from '../hw/unitModel.js';
import type { Rng } from '../common/rng.js';
import { invert, transformPoint, compose } from '../common/pose.js';
import { project, type CameraModel, type Target } from '../common/fiducials.js';
import { UNKNOWN, FREE } from './occupancy.js';

export interface ScannerOptics {
  standoff: number; // optimal distance (m)
  rMin: number;
  rMax: number;
  hfovDeg: number;
  vfovDeg: number;
  maxIncidenceDeg: number;
  captureS: number;
}

/** A platform-specific way to put the scanner at a pose (ground unit base+lift+arm, or drone body). */
export interface Placement {
  head?: number; // which scanner head does the capture (drone: 0 bottom gimbal, 1 top gimbal)
  base: [number, number, number]; // ground: x, y, yaw   drone: body x, y, z
  stroke: number; // ground: lift stroke   drone: unused (0)
  shoulder: [number, number, number]; // ground: arm shoulder   drone: body centre
}

export interface Placer {
  place(sensor: [number, number, number], dir: [number, number, number]): Placement | null;
  /** time (s) to go from the current state to a new placement + scanner pose */
  moveCost(cur: { base: [number, number, number]; sensor: [number, number, number]; stroke: number }, to: Placement, sensor: [number, number, number]): number;
}

export interface PlannedView {
  sensorPose: Pose; // planned sensor pose (world, estimated frame)
  base: [number, number, number];
  stroke: number;
  shoulder: [number, number, number];
  gain: number;
  head?: number;
  predicted: number[]; // surfel ids expected to be covered
  frontier: number[]; // frontier cells expected to be seen
  seed: number;
  cost_s: number;
}

export interface PlannerConfig {
  coverCells: number; // precise fused cells needed to call a 10 cm surfel covered
  maxLooks: number; // give up on a surfel after this many precise looks
  seeds: number;
  minGain: number;
  maxSensorZ: number;
  minSensorZ?: number;
  headClearance: number;
  /** minimum fiducial targets the pose camera must be predicted to see from a view */
  minPredTargets: number;
  frontierWeight: number;
}

/** What the planner knows about the pose camera: its model, its mount on the scanner, and the SURVEYED targets. */
export interface PoseCamInfo {
  cam: CameraModel;
  extrinsic: Pose; // pose camera in the scanner frame (calibrated)
  targets: Target[];
}

export interface Frontier {
  p: [number, number, number];
  d: [number, number, number]; // direction from the unknown cell toward known free space
  key: number;
}

export class ViewPlanner {
  constructor(
    private occ: OccupancyGrid,
    private surf: SurfelMap,
    private nav: NavGrid,
    private g: UnitGeometry,
    private optics: ScannerOptics,
    private cfg: PlannerConfig,
    private poseCam: PoseCamInfo | null = null,
    private placer: Placer | null = null,
  ) {}

  private frontierLooks = new Map<number, number>();
  dbg = { place: 0, targets: 0, ok: 0 };
  roi: { min: number[]; max: number[] } | null = null;

  /** Unknown cells next to known-free cells inside the (expanded) object region: places nobody has seen yet. */
  frontiers(): Frontier[] {
    if (!this.roi) return [];
    const occ = this.occ;
    const out: Frontier[] = [];
    const i0 = Math.max(0, occ.ix(this.roi.min[0] - 1)), i1 = Math.min(occ.nx - 1, occ.ix(this.roi.max[0] + 1));
    const j0 = Math.max(0, occ.iy(this.roi.min[1] - 1)), j1 = Math.min(occ.ny - 1, occ.iy(this.roi.max[1] + 1));
    const k0 = 1, k1 = Math.min(occ.nz - 1, occ.iz(Math.min(this.roi.max[2] + 1, this.cfg.maxSensorZ + 1.5, 19)));
    const nb: [number, number, number][] = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
    for (let k = k0; k <= k1; k++)
      for (let j = j0; j <= j1; j++)
        for (let i = i0; i <= i1; i++) {
          const c = occ.idx(i, j, k);
          if (occ.stateIdx(c) !== UNKNOWN) continue;
          let dx = 0, dy = 0, dz = 0, nf = 0;
          for (const [a, b, e] of nb) {
            if (occ.state(i + a, j + b, k + e) === FREE) {
              dx += a; dy += b; dz += e; nf++;
            }
          }
          if (!nf) continue;
          if ((this.frontierLooks.get(c) ?? 0) >= 2) continue;
          const dn = Math.hypot(dx, dy, dz);
          if (dn < 1e-6) continue;
          out.push({ p: occ.center(i, j, k), d: [dx / dn, dy / dn, dz / dn], key: c });
        }
    return out;
  }

  markFrontierLooked(keys: number[]) {
    for (const k of keys) this.frontierLooks.set(k, (this.frontierLooks.get(k) ?? 0) + 1);
  }

  /** Predicted number of surveyed targets the pose camera sees from a scanner pose (geometry only). */
  predictedTargets(scannerPose: Pose): number {
    if (!this.poseCam) return 99;
    const camPose = compose(scannerPose, this.poseCam.extrinsic);
    const inv = invert(camPose);
    const { cam } = this.poseCam;
    const o = camPose.t;
    let n = 0;
    for (const t of this.poseCam.targets) {
      const dx = t.center[0] - o[0], dy = t.center[1] - o[1], dz = t.center[2] - o[2];
      const d = Math.hypot(dx, dy, dz);
      if (d > 40 || d < 0.3) continue;
      if (-(dx * t.normal[0] + dy * t.normal[1] + dz * t.normal[2]) / d < 0.34) continue;
      const q = transformPoint(inv, t.center[0], t.center[1], t.center[2]);
      const px = project(cam, q[0], q[1], q[2]);
      if (!px || px[0] < 0 || px[1] < 0 || px[0] >= cam.width || px[1] >= cam.height) continue;
      if ((t.size / d) * cam.f < 14) continue;
      // a target hidden behind a sensed surface does not count
      if (d < 12 && !this.occ.segmentFree([o[0], o[1], o[2]], t.center, 0.3, true)) continue;
      if (++n >= 40) break;
    }
    return n;
  }

  covered(id: number) {
    const p = this.surf.precise[id], l = this.surf.looks[id];
    return p >= this.cfg.coverCells || l >= this.cfg.maxLooks;
  }

  uncovered(region?: (x: number, y: number, z: number) => boolean): number[] {
    const out: number[] = [];
    for (let id = 0; id < this.surf.n; id++) {
      if (this.surf.cnt[id] < 3 || this.covered(id)) continue;
      if (region) {
        const c = this.surf.centroid(id);
        if (!region(c[0], c[1], c[2])) continue;
      }
      out.push(id);
    }
    return out;
  }

  /** Try to place the unit so its scanner can be at `sensor` looking along `dir`. */
  placeBase(sensor: [number, number, number], dir: [number, number, number]): Placement | null {
    const g = this.g;
    if (sensor[2] < (this.cfg.minSensorZ ?? 0.15) || sensor[2] > this.cfg.maxSensorZ) return null;
    if (!this.occ.ballFree(sensor[0], sensor[1], sensor[2], this.cfg.headClearance)) return null;
    if (this.placer) return this.placer.place(sensor, dir);
    const hx = dir[0], hy = dir[1];
    const hn = Math.hypot(hx, hy);
    const dirs: [number, number][] = [];
    if (hn > 0.3) dirs.push([-hx / hn, -hy / hn], [-hx / hn * 0.8 - hy / hn * 0.6, -hy / hn * 0.8 + hx / hn * 0.6], [-hx / hn * 0.8 + hy / hn * 0.6, -hy / hn * 0.8 - hx / hn * 0.6]);
    else for (let a = 0; a < 8; a++) dirs.push([Math.cos((a * Math.PI) / 4), Math.sin((a * Math.PI) / 4)]);
    for (const r of [0.55, 0.8, 1.05])
      for (const [bx, by] of dirs) {
        const base: [number, number] = [sensor[0] + bx * r, sensor[1] + by * r];
        if (!this.nav.traversable(base[0], base[1])) continue;
        const reach = solveReach(g, base, sensor);
        if (!reach.ok) continue;
        if (!this.occ.segmentFree(reach.shoulder, sensor, 0.05, false)) continue;
        if (!this.occ.ballFree(reach.shoulder[0], reach.shoulder[1], reach.shoulder[2], 0.2)) continue;
        const yaw = Math.atan2(sensor[1] - base[1], sensor[0] - base[0]);
        return { base: [base[0], base[1], yaw], stroke: reach.stroke, shoulder: reach.shoulder };
      }
    return null;
  }

  /** Predicted uncovered surfels visible from a sensor pose. */
  visible(pose: Pose, bucket: Bucket, exclude: Set<number>): number[] {
    const o = this.optics;
    const tx = Math.tan((o.hfovDeg / 2) * Math.PI / 180) * 0.95, ty = Math.tan((o.vfovDeg / 2) * Math.PI / 180) * 0.95;
    const cosInc = Math.cos((o.maxIncidenceDeg * Math.PI) / 180);
    const R = pose.R, p = pose.t;
    const out: number[] = [];
    const sensor: [number, number, number] = [p[0], p[1], p[2]];
    for (const id of bucket.near(p[0], p[1], p[2], o.rMax)) {
      if (exclude.has(id)) continue;
      const c = this.surf.centroid(id);
      const vx = c[0] - p[0], vy = c[1] - p[1], vz = c[2] - p[2];
      const x = R[0] * vx + R[3] * vy + R[6] * vz;
      if (x < o.rMin || x > o.rMax) continue;
      const y = R[1] * vx + R[4] * vy + R[7] * vz, z = R[2] * vx + R[5] * vy + R[8] * vz;
      if (Math.abs(y) > tx * x || Math.abs(z) > ty * x) continue;
      const d = Math.hypot(vx, vy, vz);
      const n = this.surf.normal(id);
      if (-(n[0] * vx + n[1] * vy + n[2] * vz) / d < cosInc) continue;
      if (!this.occ.segmentFree(sensor, c, 0.2, true)) continue;
      out.push(id);
    }
    return out;
  }

  visibleFrontiers(pose: Pose, F: Frontier[], fb: FrontierBucket, exclude: Set<number>): number[] {
    const o = this.optics;
    const tx = Math.tan((o.hfovDeg / 2) * Math.PI / 180) * 0.95, ty = Math.tan((o.vfovDeg / 2) * Math.PI / 180) * 0.95;
    const R = pose.R, p = pose.t;
    const out: number[] = [];
    for (const fi of fb.near(p[0], p[1], p[2], o.rMax)) {
      const f = F[fi];
      if (exclude.has(f.key)) continue;
      const vx = f.p[0] - p[0], vy = f.p[1] - p[1], vz = f.p[2] - p[2];
      const x = R[0] * vx + R[3] * vy + R[6] * vz;
      if (x < o.rMin * 0.8 || x > o.rMax) continue;
      const y = R[1] * vx + R[4] * vy + R[7] * vz, z = R[2] * vx + R[5] * vy + R[8] * vz;
      if (Math.abs(y) > tx * x || Math.abs(z) > ty * x) continue;
      // the frontier must face the sensor (its free side toward us)
      if (f.d[0] * vx + f.d[1] * vy + f.d[2] * vz > 0) continue;
      if (!this.occ.segmentFree([p[0], p[1], p[2]], f.p, 0.25, true)) continue;
      out.push(f.key);
    }
    return out;
  }

  /** Greedily plan up to `k` views for one unit starting from its current base and sensor pose. */
  plan(start: { base: [number, number, number]; sensor: [number, number, number]; stroke: number }, k: number, region: ((x: number, y: number, z: number) => boolean) | undefined, rng: Rng, reserved: Set<number>): PlannedView[] {
    const U = this.uncovered(region).filter((id) => !reserved.has(id));
    const F = this.cfg.frontierWeight > 0 ? this.frontiers().filter((f) => !region || region(f.p[0], f.p[1], f.p[2])) : [];
    if (!U.length && !F.length) return [];
    const bucket = new Bucket(this.surf, U);
    const fb = new FrontierBucket(F);
    // seeds: random sample, biased to surfels near the unit (cheap to reach) and to ones never looked at
    const seeds = sampleSeeds(U, this.cfg.seeds, rng);
    const cands: PlannedView[] = [];
    const o = this.optics;
    for (const id of seeds) {
      const c = this.surf.centroid(id);
      const n = this.surf.normal(id);
      // view directions: along the normal, then tilted 0.6 / 1.1 rad toward four azimuths
      const variants: [number, number, number][] = [n];
      const hn = Math.hypot(n[0], n[1]);
      const h: [number, number, number] = hn > 0.2 ? [n[0] / hn, n[1] / hn, 0] : [Math.cos(rng.next() * 6.283), Math.sin(rng.next() * 6.283), 0];
      // a second tangent direction, perpendicular to n and h
      let t2: [number, number, number] = [n[1] * h[2] - n[2] * h[1], n[2] * h[0] - n[0] * h[2], n[0] * h[1] - n[1] * h[0]];
      const t2n = Math.hypot(t2[0], t2[1], t2[2]) || 1;
      t2 = [t2[0] / t2n, t2[1] / t2n, t2[2] / t2n];
      for (const a of [0.6, 1.1])
        for (const [tx, ty, tz] of [h, t2, [-h[0], -h[1], -h[2]], [-t2[0], -t2[1], -t2[2]]] as [number, number, number][]) {
          const v: [number, number, number] = [n[0] * Math.cos(a) + tx * Math.sin(a), n[1] * Math.cos(a) + ty * Math.sin(a), n[2] * Math.cos(a) + tz * Math.sin(a)];
          const vn = Math.hypot(v[0], v[1], v[2]);
          variants.push([v[0] / vn, v[1] / vn, v[2] / vn]);
        }
      let ok = false;
      for (const dist of [o.standoff, (o.standoff + o.rMin) / 2]) {
        for (const nv of variants) {
          const sensor: [number, number, number] = [c[0] + nv[0] * dist, c[1] + nv[1] * dist, c[2] + nv[2] * dist];
          const dir: [number, number, number] = [-nv[0], -nv[1], -nv[2]];
          const placed = this.placeBase(sensor, dir);
          if (!placed) {
            this.dbg.place++;
            continue;
          }
          const pose = lookAlong(sensor, dir);
          if (this.predictedTargets(pose) < this.cfg.minPredTargets) {
            this.dbg.targets++;
            continue;
          }
          cands.push({ head: placed.head, sensorPose: pose, base: placed.base, stroke: placed.stroke, shoulder: placed.shoulder, gain: 0, predicted: [], frontier: [], seed: id, cost_s: 0 });
          ok = true;
          break;
        }
        if (ok) break;
      }
      if (ok) this.dbg.ok++;
    }
    // frontier seeds: stand in known free space and look into the unknown
    const fSeeds = F.length <= 150 ? F.map((_, i) => i) : Array.from({ length: 150 }, () => Math.floor(rng.next() * F.length));
    for (const fi of fSeeds) {
      const f = F[fi];
      for (const dist of [o.standoff, o.standoff * 0.7]) {
        const sensor: [number, number, number] = [f.p[0] + f.d[0] * dist, f.p[1] + f.d[1] * dist, f.p[2] + f.d[2] * dist];
        const dir: [number, number, number] = [-f.d[0], -f.d[1], -f.d[2]];
        const placed = this.placeBase(sensor, dir);
        if (!placed) continue;
        const pose = lookAlong(sensor, dir);
        if (this.predictedTargets(pose) < this.cfg.minPredTargets) continue;
        cands.push({ head: placed.head, sensorPose: pose, base: placed.base, stroke: placed.stroke, shoulder: placed.shoulder, gain: 0, predicted: [], frontier: [], seed: -1 - fi, cost_s: 0 });
        break;
      }
    }
    const fTaken = new Set<number>();
    for (const cnd of cands) {
      cnd.predicted = this.visible(cnd.sensorPose, bucket, reserved);
      cnd.frontier = F.length ? this.visibleFrontiers(cnd.sensorPose, F, fb, fTaken) : [];
    }
    // greedy selection by marginal gain per second
    const chosen: PlannedView[] = [];
    const taken = new Set<number>();
    let cur = { base: start.base, sensor: start.sensor, stroke: start.stroke };
    for (let step = 0; step < k; step++) {
      let best: PlannedView | null = null, bestRate = 0;
      for (const cnd of cands) {
        let gain = 0;
        for (const id of cnd.predicted) if (!taken.has(id)) gain++;
        let fg = 0;
        for (const kf of cnd.frontier) if (!fTaken.has(kf)) fg++;
        gain += fg * this.cfg.frontierWeight;
        if (gain < this.cfg.minGain) continue;
        const sp = cnd.sensorPose.t;
        let cost: number;
        if (this.placer) cost = this.placer.moveCost(cur, cnd, [sp[0], sp[1], sp[2]]) + o.captureS;
        else {
          const dBase = Math.hypot(cnd.base[0] - cur.base[0], cnd.base[1] - cur.base[1]);
          const dSens = Math.hypot(sp[0] - cur.sensor[0], sp[1] - cur.sensor[1], sp[2] - cur.sensor[2]);
          const move = dBase > 0.05 ? (dBase * 1.3) / this.g.speed + 3 + 2 : 0; // path detour, settle, re-stow
          const lift = Math.abs(cnd.stroke - cur.stroke) / this.g.liftSpeed;
          cost = move + Math.max(lift, armMoveTime(Math.min(dSens, 2.5), 1.0)) + o.captureS;
        }
        const rate = gain / cost;
        if (rate > bestRate) {
          bestRate = rate;
          best = { ...cnd, gain, cost_s: cost };
        }
      }
      if (!best) break;
      chosen.push(best);
      for (const id of best.predicted) taken.add(id);
      for (const kf of best.frontier) fTaken.add(kf);
      cur = { base: best.base, sensor: [best.sensorPose.t[0], best.sensorPose.t[1], best.sensorPose.t[2]], stroke: best.stroke };
      cands.splice(cands.findIndex((c) => c.seed === best!.seed), 1);
    }
    return chosen;
  }
}

function sampleSeeds(U: number[], n: number, rng: Rng): number[] {
  if (U.length <= n) return U.slice();
  const out: number[] = [];
  const used = new Set<number>();
  while (out.length < n) {
    const i = Math.floor(rng.next() * U.length);
    if (used.has(i)) continue;
    used.add(i);
    out.push(U[i]);
  }
  return out;
}

/** 1 m spatial buckets of surfel ids for fast range queries. */
export class Bucket {
  private m = new Map<number, number[]>();
  constructor(private surf: SurfelMap, ids: number[]) {
    for (const id of ids) {
      const c = surf.centroid(id);
      const k = this.key(Math.floor(c[0]), Math.floor(c[1]), Math.floor(c[2]));
      let a = this.m.get(k);
      if (!a) this.m.set(k, (a = []));
      a.push(id);
    }
  }
  private key(i: number, j: number, k: number) {
    return (i + 512) * 1048576 + (j + 512) * 1024 + (k + 512);
  }
  *near(x: number, y: number, z: number, r: number) {
    const r1 = Math.ceil(r);
    const i0 = Math.floor(x), j0 = Math.floor(y), k0 = Math.floor(z);
    for (let i = i0 - r1; i <= i0 + r1; i++)
      for (let j = j0 - r1; j <= j0 + r1; j++)
        for (let k = k0 - r1; k <= k0 + r1; k++) {
          const a = this.m.get(this.key(i, j, k));
          if (a) yield* a;
        }
  }
}

class FrontierBucket {
  private m = new Map<number, number[]>();
  constructor(F: Frontier[]) {
    F.forEach((f, i) => {
      const k = this.key(Math.floor(f.p[0]), Math.floor(f.p[1]), Math.floor(f.p[2]));
      let a = this.m.get(k);
      if (!a) this.m.set(k, (a = []));
      a.push(i);
    });
  }
  private key(i: number, j: number, k: number) {
    return (i + 512) * 1048576 + (j + 512) * 1024 + (k + 512);
  }
  *near(x: number, y: number, z: number, r: number) {
    const r1 = Math.ceil(r);
    const i0 = Math.floor(x), j0 = Math.floor(y), k0 = Math.floor(z);
    for (let i = i0 - r1; i <= i0 + r1; i++)
      for (let j = j0 - r1; j <= j0 + r1; j++)
        for (let k = k0 - r1; k <= k0 + r1; k++) {
          const a = this.m.get(this.key(i, j, k));
          if (a) yield* a;
        }
  }
}
