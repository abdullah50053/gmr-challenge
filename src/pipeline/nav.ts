/**
 * PIPELINE SIDE: ground navigation for the AMR units on a 2D grid derived from the occupancy
 * map. A cell is traversable only if the whole column the stowed robot occupies is KNOWN FREE
 * (unknown = blocked), inflated by the robot radius plus a safety margin. A* finds paths.
 */
import { OccupancyGrid, FREE, OCC } from './occupancy.js';

export class NavGrid {
  readonly nx: number;
  readonly ny: number;
  readonly res: number;
  trav!: Uint8Array;
  /** the robot body itself fits (only the safety margin is missing) */
  fits!: Uint8Array;
  /**
   * Near the detected object (inside this xy box) the robot's whole column, up to its height, must be KNOWN
   * FREE: an unseen overhang (a car body, a wing root) is exactly where a lift column or arm would hit.
   */
  knownBox: { min: number[]; max: number[] } | null = null;
  /**
   * strict: in the low band, a cell with ANY return blocks, even if many rays also passed through it. A thin
   * leg or strut filling a sliver of a 15 cm cell gets one hit and many pass-throughs and would read FREE;
   * a robot that drives under objects (the crawler) must not trust that.
   */
  constructor(private occ: OccupancyGrid, private robotRadius: number, private margin: number, private height: number, private strict = false) {
    this.nx = occ.nx;
    this.ny = occ.ny;
    this.res = occ.res;
    this.rebuild();
  }

  /** rebuild after the occupancy map changed */
  rebuild() {
    const { nx, ny, occ } = this;
    const kTop = Math.ceil(this.height / occ.res);
    const blocked = new Uint8Array(nx * ny);
    // Driving rule: the low band (k = 1..3, 0.15-0.6 m) must be KNOWN FREE, and nothing in the
    // robot's column may be known OCCUPIED. Away from the object, higher unknown cells are allowed for
    // the stowed robot because its mast lidar re-scans every few metres while driving (see the executor);
    // near the object (knownBox) the whole column must be known free, and no cell in it may ever have returned a
    // hit: an underside that no sensor saw from below (a car floor 0.64 m up) otherwise reads free from rays
    // passing under it, while the roof above it was hit.
    for (let j = 0; j < ny; j++)
      for (let i = 0; i < nx; i++) {
        // strict (crawler): something low in the floor layer, above floor-return noise
        if (this.strict && occ.lowObstacle(j * nx + i)) { blocked[j * nx + i] = 1; continue; }
        const kb = this.knownBox, [cx, cy] = occ.center(i, j, 0);
        const near = !!kb && cx >= kb.min[0] && cx <= kb.max[0] && cy >= kb.min[1] && cy <= kb.max[1];
        for (let k = 1; k <= kTop; k++) {
          const c = occ.idx(i, j, k), st = occ.stateIdx(c);
          if (st === OCC || ((k <= 3 || near) && st !== FREE) || ((this.strict || near) && occ.hits[c] > 0)) {
            blocked[j * nx + i] = 1;
            break;
          }
        }
      }
    // inflate (Euclidean distance transform via two-pass chamfer approximation)
    const INF = 1e9;
    const d = new Float32Array(nx * ny).fill(INF);
    for (let c = 0; c < nx * ny; c++) if (blocked[c]) d[c] = 0;
    const s2 = Math.SQRT2;
    for (let j = 0; j < ny; j++)
      for (let i = 0; i < nx; i++) {
        const c = j * nx + i;
        if (i > 0) d[c] = Math.min(d[c], d[c - 1] + 1);
        if (j > 0) d[c] = Math.min(d[c], d[c - nx] + 1);
        if (i > 0 && j > 0) d[c] = Math.min(d[c], d[c - nx - 1] + s2);
        if (i < nx - 1 && j > 0) d[c] = Math.min(d[c], d[c - nx + 1] + s2);
      }
    for (let j = ny - 1; j >= 0; j--)
      for (let i = nx - 1; i >= 0; i--) {
        const c = j * nx + i;
        if (i < nx - 1) d[c] = Math.min(d[c], d[c + 1] + 1);
        if (j < ny - 1) d[c] = Math.min(d[c], d[c + nx] + 1);
        if (i < nx - 1 && j < ny - 1) d[c] = Math.min(d[c], d[c + nx + 1] + s2);
        if (i > 0 && j < ny - 1) d[c] = Math.min(d[c], d[c + nx - 1] + s2);
      }
    const need = (this.robotRadius + this.margin) / this.res;
    this.trav = new Uint8Array(nx * ny);
    for (let c = 0; c < nx * ny; c++) this.trav[c] = d[c] * 1 > need ? 1 : 0;
    const body = this.robotRadius / this.res;
    this.fits = new Uint8Array(nx * ny);
    for (let c = 0; c < nx * ny; c++) this.fits[c] = d[c] > body ? 1 : 0;
  }

  cellOf(x: number, y: number): [number, number] {
    return [this.occ.ix(x), this.occ.iy(y)];
  }
  /** quick re-check of one column against the current occupancy (after a fresh lidar scan) */
  columnClear(x: number, y: number): boolean {
    const kTop = Math.ceil(this.height / this.occ.res);
    const i = this.occ.ix(x), j = this.occ.iy(y);
    const r = Math.ceil((this.robotRadius + 0.05) / this.res);
    for (let dj = -r; dj <= r; dj++)
      for (let di = -r; di <= r; di++)
        for (let k = 1; k <= kTop; k++) if (this.occ.state(i + di, j + dj, k) === OCC) return false;
    return true;
  }
  traversable(x: number, y: number): boolean {
    const [i, j] = this.cellOf(x, y);
    return i >= 0 && j >= 0 && i < this.nx && j < this.ny && this.trav[j * this.nx + i] === 1;
  }

  /** A* on the 8-connected grid; returns world waypoints (cell centres) or null. */
  path(from: [number, number], to: [number, number], maxExpand = 400000): [number, number][] | null {
    const { nx, ny, res } = this;
    const [si, sj] = this.cellOf(from[0], from[1]);
    const [gi, gj] = this.cellOf(to[0], to[1]);
    if (!this.trav[gj * nx + gi]) return null;
    const start = sj * nx + si, goal = gj * nx + gi;
    const g = new Float32Array(nx * ny).fill(Infinity);
    const came = new Int32Array(nx * ny).fill(-1);
    const heap = new MinHeap();
    g[start] = 0;
    heap.push(start, 0);
    const h = (c: number) => Math.hypot((c % nx) - gi, Math.floor(c / nx) - gj);
    let expanded = 0;
    const closed = new Uint8Array(nx * ny);
    const escape = Math.ceil(0.6 / res);
    const startInMargin = !this.trav[start];
    while (heap.size) {
      const c = heap.pop();
      if (closed[c]) continue;
      closed[c] = 1;
      if (c === goal) break;
      if (++expanded > maxExpand) return null;
      const ci = c % nx, cj = Math.floor(c / nx);
      for (let dj = -1; dj <= 1; dj++)
        for (let di = -1; di <= 1; di++) {
          if (!di && !dj) continue;
          const ni = ci + di, nj = cj + dj;
          if (ni < 0 || nj < 0 || ni >= nx || nj >= ny) continue;
          const n = nj * nx + ni;
          // the robot may stand inside the safety margin (docked near a wall, or newly mapped
          // structure close by): then it may drive out through margin cells within 0.6 m of the start,
          // but only cells where its body still clears everything known (never through an obstacle's core)
          if (!this.trav[n] && n !== goal && (startInMargin ? !this.fits[n] || Math.hypot(ni - si, nj - sj) > escape : true)) continue;
          const ng = g[c] + (di && dj ? Math.SQRT2 : 1);
          if (ng < g[n]) {
            g[n] = ng;
            came[n] = c;
            heap.push(n, ng + h(n));
          }
        }
    }
    if (came[goal] === -1 && goal !== start) return null;
    const out: [number, number][] = [];
    for (let c = goal; c !== -1; c = came[c]) {
      const [x, y] = this.occ.center(c % nx, Math.floor(c / nx), 0);
      out.push([x, y]);
      if (c === start) break;
    }
    out.reverse();
    out[0] = [from[0], from[1]];
    out[out.length - 1] = [to[0], to[1]];
    return simplify(out, res);
  }
}

function simplify(p: [number, number][], _res: number): [number, number][] {
  if (p.length < 3) return p;
  const out = [p[0]];
  for (let i = 1; i < p.length - 1; i++) {
    const a = out[out.length - 1], b = p[i], c = p[i + 1];
    const cr = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if (Math.abs(cr) > 1e-9) out.push(b);
  }
  out.push(p[p.length - 1]);
  return out;
}

export function pathLength(p: [number, number][]) {
  let L = 0;
  for (let i = 1; i < p.length; i++) L += Math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]);
  return L;
}

class MinHeap {
  private k: number[] = [];
  private v: number[] = [];
  get size() {
    return this.k.length;
  }
  push(key: number, val: number) {
    const k = this.k, v = this.v;
    k.push(key);
    v.push(val);
    let i = k.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (v[p] <= v[i]) break;
      [k[p], k[i]] = [k[i], k[p]];
      [v[p], v[i]] = [v[i], v[p]];
      i = p;
    }
  }
  pop(): number {
    const k = this.k, v = this.v;
    const top = k[0];
    const lk = k.pop()!, lv = v.pop()!;
    if (k.length) {
      k[0] = lk;
      v[0] = lv;
      let i = 0;
      for (;;) {
        const l = 2 * i + 1, r = l + 1;
        let m = i;
        if (l < k.length && v[l] < v[m]) m = l;
        if (r < k.length && v[r] < v[m]) m = r;
        if (m === i) break;
        [k[m], k[i]] = [k[i], k[m]];
        [v[m], v[i]] = [v[i], v[m]];
        i = m;
      }
    }
    return top;
  }
}
