/**
 * PIPELINE SIDE: stop-and-go terrestrial laser scanner (TLS) setups for the bulk of large surfaces.
 *
 * A TLS on a mobile base (AMR + lift) parks, measures the surveyed targets around it for its
 * pose, then sweeps an azimuth/elevation window that contains the uncovered surface it is
 * predicted to see. One setup covers tens of square metres at ~3 mm spacing in under a minute,
 * where an arm-mounted area scanner covers ~1 m² per capture. The close-range units then fill
 * what the TLS cannot see (occluded pockets, grazing faces, small detail).
 *
 * Candidate parking spots lie on a grid around and under the detected object, on known-free
 * traversable floor. Each is scored by the uncovered surfels it can see within its precise range
 * (incidence, line of sight in the occupancy map), using a random sample of surfels for speed.
 * Setups are chosen greedily (lazy greedy, submodular) by predicted gain per second.
 */
import { OccupancyGrid } from './occupancy.js';
import { SurfelMap } from './surfels.js';
import { NavGrid } from './nav.js';
import { Bucket } from './planner.js';
import type { Rng } from '../common/rng.js';

const D2R = Math.PI / 180;

export interface TlsOptics {
  rMin: number;
  /** max distance at which a setup is expected to give precise (~3 mm spacing, ~1 mm error) points */
  rPrecise: number;
  maxIncidenceDeg: number;
  /** selectable angular steps (deg) */
  steps: number[];
  pointsPerS: number;
  /** fixed per-setup overhead: settle, level check, target pass, start/stop (s) */
  overheadS: number;
  /** wanted point spacing on the surface (m) */
  spacing: number;
  /** head heights reachable on the lift (m), highest first */
  heads: number[];
  driveSpeed: number;
}

export interface TlsSetup {
  /** times the fleet manager deferred this setup because another robot was in the way */
  tries?: number;
  pos: [number, number, number]; // head position (x, y, z)
  stroke: number;
  win: { azMin: number; azMax: number; elMin: number; elMax: number }; // deg, world-aligned frame
  step: number; // deg
  predicted: number[];
  gain: number;
  scanS: number;
}

export class TlsPlanner {
  roi: { min: number[]; max: number[] } | null = null;
  /** lift stroke per head height index */
  strokes: number[] = [];
  constructor(
    private occ: OccupancyGrid,
    private surf: SurfelMap,
    private nav: NavGrid,
    private o: TlsOptics,
    private covered: (id: number) => boolean,
  ) {}

  /** surfels this head position can see well (within precise range, facing it, line of sight) */
  visibleFrom(p: [number, number, number], ids: Iterable<number>, exclude?: Set<number>): number[] {
    const out: number[] = [];
    const cosInc = Math.cos(this.o.maxIncidenceDeg * D2R);
    for (const id of ids) {
      if (exclude?.has(id)) continue;
      const c = this.surf.centroid(id);
      const vx = c[0] - p[0], vy = c[1] - p[1], vz = c[2] - p[2];
      const d = Math.hypot(vx, vy, vz);
      if (d < this.o.rMin || d > this.o.rPrecise) continue;
      // the scanner's vertical field of view ends 60 deg below the horizon
      if (vz / d < -Math.sin(60 * D2R)) continue;
      const n = this.surf.normal(id);
      if (-(n[0] * vx + n[1] * vy + n[2] * vz) / d < cosInc) continue;
      if (!this.occ.segmentFree(p, c, 0.25, true)) continue;
      out.push(id);
    }
    return out;
  }

  private candidates(): { p: [number, number, number]; stroke: number }[] {
    const out: { p: [number, number, number]; stroke: number }[] = [];
    if (!this.roi) return out;
    const m = this.o.rPrecise * 0.7, step = 1.5;
    const x0 = Math.max(-38.5, this.roi.min[0] - m), x1 = Math.min(38.5, this.roi.max[0] + m);
    const y0 = Math.max(-34.5, this.roi.min[1] - m), y1 = Math.min(34.5, this.roi.max[1] + m);
    for (let x = x0; x <= x1; x += step)
      for (let y = y0; y <= y1; y += step) {
        if (!this.nav.traversable(x, y)) continue;
        for (let h = 0; h < this.o.heads.length; h++) {
          const z = this.o.heads[h];
          if (!this.occ.ballFree(x, y, z, 0.35)) continue;
          out.push({ p: [x, y, z], stroke: this.strokes[h] ?? 0 });
          break;
        }
      }
    return out;
  }

  /** Greedily choose up to k setups for a unit at `from`; `reserved` surfels belong to other plans. */
  plan(from: [number, number], k: number, reserved: Set<number>, rng: Rng, minGain = 40): TlsSetup[] {
    const U: number[] = [];
    for (let id = 0; id < this.surf.n; id++) if (this.surf.cnt[id] >= 3 && !this.covered(id) && !reserved.has(id)) U.push(id);
    if (!U.length) return [];
    // random sample for scoring; each sampled surfel stands for U/sample surfels
    const S = U.length > 6000 ? sample(U, 6000, rng) : U;
    const w = U.length / S.length;
    const bucket = new Bucket(this.surf, S);
    const C = this.candidates();
    type Cand = { p: [number, number, number]; stroke: number; vis: number[]; gain: number; fresh: number };
    const cands: Cand[] = C.map((c) => {
      const vis = this.visibleFrom(c.p, bucket.near(c.p[0], c.p[1], c.p[2], this.o.rPrecise));
      return { ...c, vis, gain: vis.length * w, fresh: 0 };
    });
    const full = new Bucket(this.surf, U);
    const taken = new Set<number>();
    const out: TlsSetup[] = [];
    let cur: [number, number] = from;
    for (let round = 1; out.length < k; round++) {
      // lazy greedy: refresh the best stale candidate until the best one is fresh
      let best: Cand | null = null;
      let bestScore = -Infinity;
      for (;;) {
        best = null;
        bestScore = -Infinity;
        for (const c of cands) {
          const s = c.gain / (this.estScanS(c.vis.length * w) + Math.hypot(c.p[0] - cur[0], c.p[1] - cur[1]) / this.o.driveSpeed);
          if (s > bestScore) { bestScore = s; best = c; }
        }
        if (!best || best.fresh === round) break;
        best.vis = best.vis.filter((id) => !taken.has(id));
        best.gain = best.vis.length * w;
        best.fresh = round;
      }
      if (!best || best.gain < minGain) break;
      // full predicted set (not just the sample) so other units leave it alone
      const near: number[] = [];
      for (const id of full.near(best.p[0], best.p[1], best.p[2], this.o.rPrecise)) near.push(id);
      const predicted = this.visibleFrom(best.p, near, reserved);
      for (const id of best.vis) taken.add(id);
      const setup = this.window(best.p, best.stroke, predicted, best.gain);
      if (setup) {
        out.push(setup);
        for (const id of predicted) reserved.add(id);
        cur = [best.p[0], best.p[1]];
      }
      best.gain = 0;
      best.vis = [];
    }
    return out;
  }

  private estScanS(nSurfels: number) {
    // a 10 cm surfel at ~3 mm spacing needs ~1100 points, plus empty space inside the window (x3)
    return this.o.overheadS + (nSurfels * 1100 * 3) / this.o.pointsPerS;
  }

  /** Scan window (world-aligned azimuth/elevation) around the predicted surfels, and the angular step. */
  window(p: [number, number, number], stroke: number, ids: number[], gain: number): TlsSetup | null {
    if (!ids.length) return null;
    const az: number[] = [], dists: number[] = [];
    let elMin = 90, elMax = -90;
    for (const id of ids) {
      const c = this.surf.centroid(id);
      const vx = c[0] - p[0], vy = c[1] - p[1], vz = c[2] - p[2];
      const d = Math.hypot(vx, vy, vz);
      az.push(Math.atan2(vy, vx) / D2R);
      const el = Math.asin(vz / d) / D2R;
      elMin = Math.min(elMin, el);
      elMax = Math.max(elMax, el);
      dists.push(d);
    }
    // smallest arc that holds every azimuth: complement of the largest gap
    az.sort((a, b) => a - b);
    let gap = az[0] + 360 - az[az.length - 1], start = az[0];
    for (let i = 1; i < az.length; i++)
      if (az[i] - az[i - 1] > gap) {
        gap = az[i] - az[i - 1];
        start = az[i];
      }
    const span = 360 - gap;
    const pad = 4;
    let azMin = start - pad, azMax = start + span + pad;
    if (azMax - azMin >= 360) { azMin = -180; azMax = 180; }
    dists.sort((a, b) => a - b);
    const d75 = dists[Math.floor(dists.length * 0.75)];
    // coarsest product resolution that still gives the wanted spacing at that distance
    const need = (this.o.spacing / d75) / D2R;
    const fits = this.o.steps.filter((s) => s <= need);
    const step = fits.length ? Math.max(...fits) : Math.min(...this.o.steps);
    return { pos: p, stroke, win: { azMin, azMax, elMin: Math.max(-60, elMin - 3), elMax: Math.min(90, elMax + 3) }, step, predicted: ids, gain, scanS: 0 };
  }
}

function sample(a: number[], n: number, rng: Rng): number[] {
  const b = a.slice();
  for (let i = 0; i < n; i++) {
    const j = i + Math.floor(rng.next() * (b.length - i));
    const t = b[i];
    b[i] = b[j];
    b[j] = t;
  }
  return b.slice(0, n);
}
