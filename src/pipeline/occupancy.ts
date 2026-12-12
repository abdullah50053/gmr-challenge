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

  constructor(res = 0.15) {
    this.res = res;
    this.nx = Math.ceil((I.xmax - I.xmin) / res);
    this.ny = Math.ceil((I.ymax - I.ymin) / res);
    this.nz = Math.ceil((I.zmax - I.zmin) / res);
    this.hits = new Uint8Array(this.nx * this.ny * this.nz);
    this.miss = new Uint8Array(this.nx * this.ny * this.nz);
  }

  ix(x: number) { return Math.floor((x - I.xmin) / this.res); }
  iy(y: number) { return Math.floor((y - I.ymin) / this.res); }
  iz(z: number) { return Math.floor((z - I.zmin) / this.res); }
  inside(i: number, j: number, k: number) { return i >= 0 && j >= 0 && k >= 0 && i < this.nx && j < this.ny && k < this.nz; }
  idx(i: number, j: number, k: number) { return (k * this.ny + j) * this.nx + i; }
  center(i: number, j: number, k: number): [number, number, number] {
    return [I.xmin + (i + 0.5) * this.res, I.ymin + (j + 0.5) * this.res, I.zmin + (k + 0.5) * this.res];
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
  integrateRay(ox: number, oy: number, oz: number, ex: number, ey: number, ez: number, hit: boolean) {
    const r = this.res;
    let i = this.ix(ox), j = this.iy(oy), k = this.iz(oz);
    const ei = this.ix(ex), ej = this.iy(ey), ek = this.iz(ez);
    const dx = ex - ox, dy = ey - oy, dz = ez - oz;
    const sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1, sz = dz > 0 ? 1 : -1;
    const bx = I.xmin + (i + (sx > 0 ? 1 : 0)) * r, by = I.ymin + (j + (sy > 0 ? 1 : 0)) * r, bz = I.zmin + (k + (sz > 0 ? 1 : 0)) * r;
    let tx = dx !== 0 ? (bx - ox) / dx : Infinity, ty = dy !== 0 ? (by - oy) / dy : Infinity, tz = dz !== 0 ? (bz - oz) / dz : Infinity;
    const ddx = dx !== 0 ? (r / Math.abs(dx)) : Infinity, ddy = dy !== 0 ? (r / Math.abs(dy)) : Infinity, ddz = dz !== 0 ? (r / Math.abs(dz)) : Infinity;
    for (let steps = 0; steps < 4000; steps++) {
      if (i === ei && j === ej && k === ek) break;
      if (this.inside(i, j, k)) {
        const c = this.idx(i, j, k);
        if (this.miss[c] < 255) this.miss[c]++;
      }
      if (tx < ty && tx < tz) { i += sx; tx += ddx; }
      else if (ty < tz) { j += sy; ty += ddy; }
      else { k += sz; tz += ddz; }
      if (Math.min(tx, ty, tz) > 1 + 1e-9 && !(i === ei && j === ej && k === ek)) break;
    }
    if (hit && this.inside(ei, ej, ek)) {
      const c = this.idx(ei, ej, ek);
      if (this.hits[c] < 255) this.hits[c]++;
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
          if (this.state(i, j, k) !== FREE) return false;
          if (this.hits[this.idx(i, j, k)] > 0) return false;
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
