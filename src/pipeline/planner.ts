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

export interface ScannerOptics {
  standoff: number; // optimal distance (m)
  rMin: number;
  rMax: number;
  hfovDeg: number;
  vfovDeg: number;
  maxIncidenceDeg: number;
  captureS: number;
}

export interface PlannedView {
  sensorPose: Pose; // planned sensor pose (world, estimated frame)
  base: [number, number, number]; // x, y, yaw
  stroke: number;
  shoulder: [number, number, number];
  gain: number;
  predicted: number[]; // surfel ids expected to be covered
  seed: number;
  cost_s: number;
}

export interface PlannerConfig {
  coverCells: number; // precise fused cells needed to call a 10 cm surfel covered
  maxLooks: number; // give up on a surfel after this many precise looks
  seeds: number;
  minGain: number;
  maxSensorZ: number;
  headClearance: number;
}

export class ViewPlanner {
  constructor(
    private occ: OccupancyGrid,
    private surf: SurfelMap,
    private nav: NavGrid,
    private g: UnitGeometry,
    private optics: ScannerOptics,
    private cfg: PlannerConfig,
  ) {}

  covered(id: number) {
    const p = this.surf.precise[id], l = this.surf.looks[id];
    return p >= this.cfg.coverCells || l >= this.cfg.maxLooks || (l >= 2 && p >= this.cfg.coverCells * 0.25);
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
  placeBase(sensor: [number, number, number], dir: [number, number, number]): { base: [number, number, number]; stroke: number; shoulder: [number, number, number] } | null {
    const g = this.g;
    if (sensor[2] < 0.15 || sensor[2] > this.cfg.maxSensorZ) return null;
    if (!this.occ.ballFree(sensor[0], sensor[1], sensor[2], this.cfg.headClearance)) return null;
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

  /** Greedily plan up to `k` views for one unit starting from its current base and sensor pose. */
  plan(start: { base: [number, number, number]; sensor: [number, number, number]; stroke: number }, k: number, region: ((x: number, y: number, z: number) => boolean) | undefined, rng: Rng, reserved: Set<number>): PlannedView[] {
    const U = this.uncovered(region).filter((id) => !reserved.has(id));
    if (!U.length) return [];
    const bucket = new Bucket(this.surf, U);
    // seeds: random sample, biased to surfels near the unit (cheap to reach) and to ones never looked at
    const seeds = sampleSeeds(U, this.cfg.seeds, rng);
    const cands: PlannedView[] = [];
    const o = this.optics;
    for (const id of seeds) {
      const c = this.surf.centroid(id);
      const n = this.surf.normal(id);
      const variants: [number, number, number][] = [n];
      const hn = Math.hypot(n[0], n[1]);
      const h: [number, number, number] = hn > 0.2 ? [n[0] / hn, n[1] / hn, 0] : [Math.cos(rng.next() * 6.283), Math.sin(rng.next() * 6.283), 0];
      for (const a of [0.6, 1.1]) {
        const v: [number, number, number] = [n[0] * Math.cos(a) + h[0] * Math.sin(a), n[1] * Math.cos(a) + h[1] * Math.sin(a), n[2] * Math.cos(a) + h[2] * Math.sin(a)];
        const vn = Math.hypot(v[0], v[1], v[2]);
        variants.push([v[0] / vn, v[1] / vn, v[2] / vn]);
      }
      for (const nv of variants) {
        const sensor: [number, number, number] = [c[0] + nv[0] * o.standoff, c[1] + nv[1] * o.standoff, c[2] + nv[2] * o.standoff];
        const dir: [number, number, number] = [-nv[0], -nv[1], -nv[2]];
        const placed = this.placeBase(sensor, dir);
        if (!placed) continue;
        const pose = lookAlong(sensor, dir);
        cands.push({ sensorPose: pose, base: placed.base, stroke: placed.stroke, shoulder: placed.shoulder, gain: 0, predicted: [], seed: id, cost_s: 0 });
        break;
      }
    }
    for (const cnd of cands) cnd.predicted = this.visible(cnd.sensorPose, bucket, reserved);
    // greedy selection by marginal gain per second
    const chosen: PlannedView[] = [];
    const taken = new Set<number>();
    let cur = { base: start.base, sensor: start.sensor, stroke: start.stroke };
    for (let step = 0; step < k; step++) {
      let best: PlannedView | null = null, bestRate = 0;
      for (const cnd of cands) {
        let gain = 0;
        for (const id of cnd.predicted) if (!taken.has(id)) gain++;
        if (gain < this.cfg.minGain) continue;
        const dBase = Math.hypot(cnd.base[0] - cur.base[0], cnd.base[1] - cur.base[1]);
        const sp = cnd.sensorPose.t;
        const dSens = Math.hypot(sp[0] - cur.sensor[0], sp[1] - cur.sensor[1], sp[2] - cur.sensor[2]);
        const move = dBase > 0.05 ? (dBase * 1.3) / this.g.speed + 3 + 2 : 0; // path detour, settle, re-stow
        const lift = Math.abs(cnd.stroke - cur.stroke) / this.g.liftSpeed;
        const cost = move + Math.max(lift, armMoveTime(Math.min(dSens, 2.5), 1.0)) + o.captureS;
        const rate = gain / cost;
        if (rate > bestRate) {
          bestRate = rate;
          best = { ...cnd, gain, cost_s: cost };
        }
      }
      if (!best) break;
      chosen.push(best);
      for (const id of best.predicted) taken.add(id);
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
