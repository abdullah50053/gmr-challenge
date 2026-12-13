/**
 * PIPELINE SIDE: placement and flight planning for a scanning drone (DJI M350 class).
 * The scanner hangs on a stabilised gimbal under the front of the body; the gimbal pitches
 * from straight down to 30 deg up and the body yaws, so any view direction with dz <= 0.5 is
 * possible. The body (rotor disk) must sit in KNOWN FREE space with a clearance margin.
 * Long moves fly up to a cruise altitude above the sensed object, across, and down.
 */
import type { Placer, Placement } from './planner.js';
import { OccupancyGrid } from './occupancy.js';

export interface DroneGeometry {
  clearance: number; // body clearance radius (rotor span / 2 + margin)
  gimbalForward: number; // scanner ahead of the body centre (m)
  gimbalDown: number; // scanner below the body centre (m)
  maxUpDz: number; // max upward view component (sin of max gimbal up-pitch)
  speed: number; // cruise m/s
  approachSpeed: number; // near the object
  climb: number; // vertical m/s
  hoverSettle: number; // s before a capture
  minBodyZ: number;
  maxBodyZ: number;
  /** top-gimbal head: scanner above the body (views with dz > topMinDz) */
  topUp: number;
  topMinDz: number;
}

/** DJI Matrice 400: 1,070 mm wheelbase, 25 in props: rotor-tip radius ~0.85 m */
export function droneGeometry(platformId: string): DroneGeometry & { rotorR: number } {
  if (platformId === 'dji_m400') return { ...M350_GEOMETRY, clearance: 0.98, rotorR: 0.85 };
  return { ...M350_GEOMETRY, rotorR: 0.72 };
}

export const M350_GEOMETRY: DroneGeometry = {
  clearance: 0.85, // rotor-tip radius ~0.72 m + margin (the occupancy check adds one more cell)
  gimbalForward: 0.35,
  gimbalDown: 0.25,
  maxUpDz: 0.5,
  speed: 2.5,
  approachSpeed: 0.8,
  climb: 1.5,
  hoverSettle: 2.0,
  minBodyZ: 1.0,
  maxBodyZ: 18.0,
  topUp: 0.3,
  topMinDz: 0.35,
};

export function bodyFor(g: DroneGeometry, sensor: [number, number, number], dir: [number, number, number], head = 0): [number, number, number] {
  let hx = dir[0], hy = dir[1];
  const hn = Math.hypot(hx, hy);
  if (hn < 0.2) {
    hx = 1;
    hy = 0;
  } else {
    hx /= hn;
    hy /= hn;
  }
  return [sensor[0] - hx * g.gimbalForward, sensor[1] - hy * g.gimbalForward, head === 1 ? sensor[2] - g.topUp : sensor[2] + g.gimbalDown];
}

export class DronePlacer implements Placer {
  cruiseZ = 6;
  /** hasTop: a head on the upper gimbal port; hasDown: a head on the lower (underslung) gimbal */
  constructor(private occ: OccupancyGrid, private g: DroneGeometry, private hasTop = false, private hasDown = true) {}

  place(sensor: [number, number, number], dir: [number, number, number]): Placement | null {
    // an upper-port head looks from level to straight up (the airframe blocks anything below level)
    if (!this.hasDown && (!this.hasTop || dir[2] < 0)) return null;
    const head = this.hasTop && (dir[2] > this.g.topMinDz || !this.hasDown) ? 1 : 0;
    if (head === 0 && dir[2] > this.g.maxUpDz) return null;
    const body = bodyFor(this.g, sensor, dir, head);
    if (body[2] < this.g.minBodyZ || body[2] > this.g.maxBodyZ) return null;
    if (!this.occ.ballClear(body[0], body[1], body[2], this.g.clearance)) return null;
    if (!this.occ.segmentFree(body, sensor, 0, false)) return null;
    return { head, base: body, stroke: 0, shoulder: body };
  }

  /** a flyable straight leg: every sample along it has a known-free clearance ball */
  legFree(a: [number, number, number], b: [number, number, number]): boolean {
    const L = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    const n = Math.max(1, Math.ceil(L / 0.5));
    for (let s = 0; s <= n; s++) {
      const t = s / n;
      if (!this.occ.ballClear(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t, this.g.clearance * 0.85)) return false;
    }
    return true;
  }

  /** extra transit altitudes to try (e.g. below the 6 m catwalks, between catwalk levels) */
  lanes: number[] = [3.0, 4.5, 9.0];

  /** waypoints from body a to body b: direct if clear, else the fastest clear
   *  climb/descend - level transit - climb/descend route over a set of altitudes */
  route(a: [number, number, number], b: [number, number, number]): [number, number, number][] | null {
    const d = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    if (d < 0.05) return [a, b];
    if (d < 8 && this.legFree(a, b)) return [a, b];
    const alts = [...new Set([a[2], b[2], this.cruiseZ, ...this.lanes].map((z) => Math.round(z * 10) / 10))].filter((z) => z >= this.g.minBodyZ && z <= this.g.maxBodyZ);
    let best: [number, number, number][] | null = null, bestT = Infinity;
    for (const z of alts) {
      const r: [number, number, number][] = [a, [a[0], a[1], z], [b[0], b[1], z], b];
      const t = this.flightTime(r);
      if (t >= bestT) continue;
      if (this.legFree(r[0], r[1]) && this.legFree(r[1], r[2]) && this.legFree(r[2], r[3])) {
        best = r;
        bestT = t;
      }
    }
    if (best) return best;
    // Docks sit against the wall, under the perimeter catwalk: leave (or approach) at pad height, moving 3.5 m
    // straight out from it, then climb, cruise and descend.
    // only for points within 2.5 m of a wall (docks), one exit straight out from that wall
    const outs = (p: [number, number, number]): [number, number, number][] => {
      const o: [number, number, number][] = [];
      if (p[0] > 37.5) o.push([p[0] - 3.5, p[1], p[2]]);
      if (p[0] < -37.5) o.push([p[0] + 3.5, p[1], p[2]]);
      if (p[1] > 33.5) o.push([p[0], p[1] - 3.5, p[2]]);
      if (p[1] < -33.5) o.push([p[0], p[1] + 3.5, p[2]]);
      return o.filter((q) => this.legFree(p, q));
    };
    const ea: [number, number, number][] = [a, ...outs(a)], eb: [number, number, number][] = [b, ...outs(b)];
    if (ea.length + eb.length === 2) return this.astar(a, b);
    for (const z of alts)
      for (const p of ea)
        for (const q of eb) {
          if (p === a && q === b) continue;
          const r = ([a, p, [p[0], p[1], z], [q[0], q[1], z], q, b] as [number, number, number][]).filter((w, i, arr) => i === 0 || Math.hypot(w[0] - arr[i - 1][0], w[1] - arr[i - 1][1], w[2] - arr[i - 1][2]) > 1e-6);
          const t = this.flightTime(r);
          if (t >= bestT) continue;
          let ok = true;
          for (let i = 0; ok && i + 1 < r.length; i++) ok = this.legFree(r[i], r[i + 1]);
          if (ok) { best = r; bestT = t; }
        }
    return best ?? this.astar(a, b);
  }

  /** 3D A* on a 0.3 m lattice through clear airspace, then line-of-sight shortcutting. */
  astar(a: [number, number, number], b: [number, number, number], maxExpand = 6000): [number, number, number][] | null {
    const h = 0.45, m = 4;
    const x0 = Math.min(a[0], b[0]) - m, y0 = Math.min(a[1], b[1]) - m;
    const z0 = this.g.minBodyZ, z1 = this.g.maxBodyZ;
    const nx = Math.ceil((Math.max(a[0], b[0]) + m - x0) / h) + 1, ny = Math.ceil((Math.max(a[1], b[1]) + m - y0) / h) + 1, nz = Math.ceil((z1 - z0) / h) + 1;
    const key = (i: number, j: number, k: number) => (k * ny + j) * nx + i;
    const pos = (c: number): [number, number, number] => {
      const i = c % nx, j = Math.floor(c / nx) % ny, k = Math.floor(c / (nx * ny));
      return [x0 + i * h, y0 + j * h, z0 + k * h];
    };
    const near = (p: [number, number, number]) => key(Math.round((p[0] - x0) / h), Math.round((p[1] - y0) / h), Math.max(0, Math.min(nz - 1, Math.round((p[2] - z0) / h))));
    const clearMemo = new Map<number, boolean>();
    const clear = (c: number) => {
      let v = clearMemo.get(c);
      if (v === undefined) {
        const p = pos(c);
        v = this.occ.ballClear(p[0], p[1], p[2], this.g.clearance * 0.85);
        clearMemo.set(c, v);
      }
      return v;
    };
    const s0 = near(a), goal = near(b);
    const G = new Map<number, number>([[s0, 0]]);
    const parent = new Map<number, number>();
    const closed = new Set<number>();
    const open: [number, number][] = [[0, s0]];
    const hd = (c: number) => {
      const p = pos(c);
      return Math.hypot(p[0] - b[0], p[1] - b[1], p[2] - b[2]);
    };
    const push = (f: number, c: number) => {
      open.push([f, c]);
      let i = open.length - 1;
      while (i > 0) {
        const pi = (i - 1) >> 1;
        if (open[pi][0] <= open[i][0]) break;
        [open[pi], open[i]] = [open[i], open[pi]];
        i = pi;
      }
    };
    const pop = () => {
      const top = open[0], last = open.pop()!;
      if (open.length) {
        open[0] = last;
        let i = 0;
        for (;;) {
          const l = 2 * i + 1, r = l + 1;
          let mi = i;
          if (l < open.length && open[l][0] < open[mi][0]) mi = l;
          if (r < open.length && open[r][0] < open[mi][0]) mi = r;
          if (mi === i) break;
          [open[mi], open[i]] = [open[i], open[mi]];
          i = mi;
        }
      }
      return top;
    };
    let found = false, expanded = 0;
    while (open.length && expanded < maxExpand) {
      const [, c] = pop();
      if (closed.has(c)) continue;
      closed.add(c);
      expanded++;
      if (c === goal) {
        found = true;
        break;
      }
      const i = c % nx, j = Math.floor(c / nx) % ny, k = Math.floor(c / (nx * ny));
      for (let dk = -1; dk <= 1; dk++)
        for (let dj = -1; dj <= 1; dj++)
          for (let di = -1; di <= 1; di++) {
            if (!di && !dj && !dk) continue;
            const ii = i + di, jj = j + dj, kk = k + dk;
            if (ii < 0 || jj < 0 || kk < 0 || ii >= nx || jj >= ny || kk >= nz) continue;
            const nc = key(ii, jj, kk);
            if (closed.has(nc)) continue;
            if (nc !== goal && !clear(nc)) continue;
            const g2 = G.get(c)! + h * Math.hypot(di, dj, dk) * (dk ? 1.3 : 1);
            if (g2 < (G.get(nc) ?? Infinity)) {
              G.set(nc, g2);
              parent.set(nc, c);
              push(g2 + hd(nc), nc);
            }
          }
    }
    if (!found) return null;
    const raw: [number, number, number][] = [b];
    for (let c = parent.get(goal); c !== undefined && c !== s0; c = parent.get(c)) raw.push(pos(c));
    raw.push(a);
    raw.reverse();
    // shortcut: keep the furthest waypoint reachable in a straight clear leg
    const out: [number, number, number][] = [raw[0]];
    let i = 0;
    while (i < raw.length - 1) {
      let j = raw.length - 1;
      while (j > i + 1 && !this.legFree(raw[i], raw[j])) j--;
      out.push(raw[j]);
      i = j;
    }
    return out;
  }

  flightTime(route: [number, number, number][]): number {
    let t = 0;
    for (let i = 1; i < route.length; i++) {
      const [a, b] = [route[i - 1], route[i]];
      const h = Math.hypot(b[0] - a[0], b[1] - a[1]), v = Math.abs(b[2] - a[2]);
      const near = route.length === 2 && Math.hypot(route[1][0] - route[0][0], route[1][1] - route[0][1]) < 8;
      t += h / (near ? this.g.approachSpeed : this.g.speed) + v / this.g.climb + (h + v > 0.05 ? 1.5 : 0);
    }
    return t + this.g.hoverSettle;
  }

  moveCost(cur: { base: [number, number, number] }, to: Placement): number {
    const a = cur.base, b = to.base;
    const d = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    if (d < 8) return d / this.g.approachSpeed + 1.5 + this.g.hoverSettle;
    const z = Math.max(a[2], b[2]);
    return (z - a[2] + z - b[2]) / this.g.climb + Math.hypot(b[0] - a[0], b[1] - a[1]) / this.g.speed + 4.5 + this.g.hoverSettle;
  }
}
