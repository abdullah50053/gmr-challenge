/**
 * PIPELINE SIDE: dense occupancy grid over the hangar interior, built ONLY from sensed rays.
 * Cell states come from hit/miss counters. For planning, UNKNOWN space counts as occupied:
 * a robot only goes where some sensor has seen free space.
 */
import { HANGAR_INTERIOR as I } from '../hw/validate.js';

export const UNKNOWN = 0, FREE = 1, OCC = 2;

export class OccupancyGrid {
  readonly res: number;
  readonly nx: number;
  readonly ny: number;
  readonly nz: number;
  readonly hits: Uint8Array;
  readonly miss: Uint8Array;
  /** passes that only clipped the cell off-centre (below CORE_TOP_Z): free evidence only while the cell has no hit */
  readonly graze: Uint8Array;
  /**
   * Per floor column: returns from just above the floor (LOW_Z_MIN up to the top of the floor layer). The floor
   * layer (k = 0) is full of floor hits, so the navigation grids skip it; a low rail, foot or skid of the object
   * in that layer would be invisible. A low-slung robot (the crawler) checks this count instead.
   */
  readonly lowHits: Uint16Array;
  /** per floor column: returns at floor level (below FLOOR_Z_MAX), to compare against */
  readonly floorHits: Uint16Array;
  static LOW_Z_MIN = 0.09; // ~3 sigma of the perimeter lidars' height error on the floor
  static FLOOR_Z_MAX = 0.04;
  /** a floor column holds something low if enough of its floor-layer returns come from above the floor */
  lowObstacle(col: number): boolean {
    const lo = this.lowHits[col];
    return lo >= 3 && lo >= 0.3 * (lo + this.floorHits[col]);
  }

  constructor(res = 0.15) {
    this.res = res;
    this.nx = Math.ceil((I.xmax - I.xmin) / res);
    this.ny = Math.ceil((I.ymax - I.ymin) / res);
    this.nz = Math.ceil((I.zmax - I.zmin) / res);
    this.hits = new Uint8Array(this.nx * this.ny * this.nz);
    this.miss = new Uint8Array(this.nx * this.ny * this.nz);
    this.graze = new Uint8Array(this.nx * this.ny * this.nz);
    this.lowHits = new Uint16Array(this.nx * this.ny);
    this.floorHits = new Uint16Array(this.nx * this.ny);
  }

  ix(x: number) { return Math.floor((x - I.xmin) / this.res); }
  iy(y: number) { return Math.floor((y - I.ymin) / this.res); }
  iz(z: number) { return Math.floor((z - I.zmin) / this.res); }
  inside(i: number, j: number, k: number) { return i >= 0 && j >= 0 && k >= 0 && i < this.nx && j < this.ny && k < this.nz; }
  idx(i: number, j: number, k: number) { return (k * this.ny + j) * this.nx + i; }
  center(i: number, j: number, k: number): [number, number, number] {
    return [I.xmin + (i + 0.5) * this.res, I.ymin + (j + 0.5) * this.res, I.zmin + (k + 0.5) * this.res];
  }

  /** Airspace state for the drone: a cell that never returned a hit is free if any ray passed through it, even
   *  off-centre (open air far from structure, e.g. the climb out of a dock). Ground robots, arms and the crawler
   *  use stateIdx, which counts near-centre passes only, so an unseen underside or thin leg is never cleared. */
  stateAirIdx(c: number): number {
    if (this.hits[c] === 0 && this.graze[c] > 0) return FREE;
    return this.stateIdx(c);
  }

  stateIdx(c: number): number {
    const h = this.hits[c], m = this.miss[c];
    if (h === 0 && m === 0) return UNKNOWN;
    // a cell is occupied if it was hit at least twice, or hit and rarely passed through
    if (h >= 2 || (h >= 1 && m < 4 * h)) return OCC;
    return FREE;
  }
  state(i: number, j: number, k: number): number {
    if (!this.inside(i, j, k)) return OCC;
    return this.stateIdx(this.idx(i, j, k));
  }
  stateAt(x: number, y: number, z: number) {
    return this.state(this.ix(x), this.iy(y), this.iz(z));
  }

  /**
   * Integrate one ray: cells from the origin up to (not including) the end cell are free;
   * the end cell is a hit if `hit` is true. 3D DDA (Amanatides-Woo).
   */
  /** core radius as a fraction of the cell size, and the height (m) below which it applies */
  static CORE = Number((globalThis as any).process?.env?.OCC_CORE ?? 0.6);
  static CORE_TOP_Z = 2.1;
  private get coreTopK() { return Math.ceil((OccupancyGrid.CORE_TOP_Z - I.zmin) / this.res); }

  integrateRay(ox: number, oy: number, oz: number, ex: number, ey: number, ez: number, hit: boolean) {
    const r = this.res;
    let i = this.ix(ox), j = this.iy(oy), k = this.iz(oz);
    const ei = this.ix(ex), ej = this.iy(ey), ek = this.iz(ez);
    const dx = ex - ox, dy = ey - oy, dz = ez - oz;
    const sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1, sz = dz > 0 ? 1 : -1;
    const bx = I.xmin + (i + (sx > 0 ? 1 : 0)) * r, by = I.ymin + (j + (sy > 0 ? 1 : 0)) * r, bz = I.zmin + (k + (sz > 0 ? 1 : 0)) * r;
    let tx = dx !== 0 ? (bx - ox) / dx : Infinity, ty = dy !== 0 ? (by - oy) / dy : Infinity, tz = dz !== 0 ? (bz - oz) / dz : Infinity;
    const ddx = dx !== 0 ? (r / Math.abs(dx)) : Infinity, ddy = dy !== 0 ? (r / Math.abs(dy)) : Infinity, ddz = dz !== 0 ? (r / Math.abs(dz)) : Infinity;
    // Up to robot height a ray clears a cell only if it passes near the cell's centre (CORE): a ray that just
    // clips a corner says nothing about a thin leg, rail or overhang edge occupying the rest of the cell, and
    // counting it would mark that obstacle's cell free (the robots drive by these cells).
    const L2 = dx * dx + dy * dy + dz * dz;
    const core2 = (OccupancyGrid.CORE * r) ** 2;
    for (let steps = 0; steps < 4000; steps++) {
      if (i === ei && j === ej && k === ek) break;
      if (this.inside(i, j, k)) {
        const c = this.idx(i, j, k);
        let pass = true;
        if (k < this.coreTopK && L2 > 0) {
          const vx = I.xmin + (i + 0.5) * r - ox, vy = I.ymin + (j + 0.5) * r - oy, vz = I.zmin + (k + 0.5) * r - oz;
          const vd = vx * dx + vy * dy + vz * dz;
          pass = vx * vx + vy * vy + vz * vz - (vd * vd) / L2 < core2;
        }
        if (pass) { if (this.miss[c] < 255) this.miss[c]++; } else if (this.graze[c] < 255) this.graze[c]++;
      }
      if (tx < ty && tx < tz) { i += sx; tx += ddx; }
      else if (ty < tz) { j += sy; ty += ddy; }
      else { k += sz; tz += ddz; }
      if (Math.min(tx, ty, tz) > 1 + 1e-9 && !(i === ei && j === ej && k === ek)) break;
    }
    if (hit && this.inside(ei, ej, ek)) {
      const c = this.idx(ei, ej, ek);
      if (this.hits[c] < 255) this.hits[c]++;
      if (ek === 0) {
        const col = ej * this.nx + ei, h = ez - I.zmin;
        if (h > OccupancyGrid.LOW_Z_MIN) { if (this.lowHits[col] < 65535) this.lowHits[col]++; }
        else if (h < OccupancyGrid.FLOOR_Z_MAX && this.floorHits[col] < 65535) this.floorHits[col]++;
      }
    }
  }

  /** Is the straight segment a->b through known-FREE cells only (ignoring the last `skipEnd` m)? */
  segmentFree(a: [number, number, number], b: [number, number, number], skipEnd = 0, allowUnknown = false): boolean {
    const L = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    const n = Math.max(1, Math.ceil((L - skipEnd) / (this.res * 0.5)));
    for (let s = 0; s <= n; s++) {
      const t = (s / n) * Math.max(0, (L - skipEnd) / L);
      const st = this.stateAt(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t);
      if (st === OCC || (st === UNKNOWN && !allowUnknown)) return false;
    }
    return true;
  }

  /** All cells within radius of a point are known free (clearance check). */
  /** Like ballFree, but also rejects any cell that ever returned a hit: thin structure (beams,
   *  cables) can be out-voted by rays passing beside it, so a flying robot stays clear of it. */
  ballClear(x: number, y: number, z: number, radius: number): boolean {
    const r = Math.ceil(radius / this.res);
    const i0 = this.ix(x), j0 = this.iy(y), k0 = this.iz(z);
    for (let k = k0 - r; k <= k0 + r; k++)
      for (let j = j0 - r; j <= j0 + r; j++)
        for (let i = i0 - r; i <= i0 + r; i++) {
          const [cx, cy, cz] = this.center(i, j, k);
          if ((cx - x) ** 2 + (cy - y) ** 2 + (cz - z) ** 2 > (radius + this.res) ** 2) continue;
          if (cz < 0) continue;
          if (!this.inside(i, j, k)) return false;
          const c = this.idx(i, j, k);
          if (this.stateAirIdx(c) !== FREE || this.hits[c] > 0) return false;
        }
    return true;
  }

  /** debug: worst cell state in the ball (2 occupied, 1 unknown, 0 all free); floorK: ignore cells at or below this k */
  ballWorst(x: number, y: number, z: number, radius: number, floorK = -1): number {
    const r = Math.ceil(radius / this.res);
    const i0 = this.ix(x), j0 = this.iy(y), k0 = this.iz(z);
    let w = 0;
    for (let k = Math.max(k0 - r, floorK + 1); k <= k0 + r; k++)
      for (let j = j0 - r; j <= j0 + r; j++)
        for (let i = i0 - r; i <= i0 + r; i++) {
          const [cx, cy, cz] = this.center(i, j, k);
          if ((cx - x) ** 2 + (cy - y) ** 2 + (cz - z) ** 2 > (radius + this.res) ** 2) continue;
          if (cz < 0) continue;
          const st = this.state(i, j, k);
          if (st === OCC) return 2;
          if (st !== FREE) w = 1;
        }
    return w;
  }

  ballFree(x: number, y: number, z: number, radius: number): boolean {
    const r = Math.ceil(radius / this.res);
    const i0 = this.ix(x), j0 = this.iy(y), k0 = this.iz(z);
    for (let k = k0 - r; k <= k0 + r; k++)
      for (let j = j0 - r; j <= j0 + r; j++)
        for (let i = i0 - r; i <= i0 + r; i++) {
          const [cx, cy, cz] = this.center(i, j, k);
          if ((cx - x) ** 2 + (cy - y) ** 2 + (cz - z) ** 2 > (radius + this.res) ** 2) continue;
          if (cz < 0) continue; // below the floor plane is not part of the robot workspace
          if (this.state(i, j, k) !== FREE) return false;
        }
    return true;
  }
}
