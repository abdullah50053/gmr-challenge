/**
 * TRUTH SIDE: robot-to-robot collision detection (Rule 17).
 *
 * Every unit's occupancy is recorded over sim time as segments: a drive or flight along a path
 * (t0..t1), or a parked interval at one spot (stopped, capturing, charging). Each robot is a vertical
 * cylinder sized from its datasheet footprint. The arm unit's cylinder grows to its arm reach while
 * it is parked. Units are simulated out of step (whichever has the lowest clock goes next). So each
 * new segment is checked against every other unit's recorded segments, and against the spot where
 * that unit is parked now, up to its current clock. Each overlapping pair is checked once, by
 * whichever unit is simulated later.
 */
import type { CollisionEvent } from './collision.js';

export type FleetKind = 'ground' | 'drone' | 'tls' | 'crawler';

interface Seg {
  unit: string;
  kind: FleetKind;
  t0: number;
  t1: number;
  pts: number[][];
  cum: number[];
  r: number;
  zlo: number;
  zhi: number;
}

/** footprint radius and height band (relative to the base / drone body); also used by the fleet
 *  manager's deconfliction, which applies it to the estimated positions of its own robots */
export function shape(kind: FleetKind, parked: boolean) {
  switch (kind) {
    case 'ground': return parked ? { r: 1.3, zlo: 0, zhi: 3.4 } : { r: 0.5, zlo: 0, zhi: 1.6 }; // MiR250 + LIFTKIT; UR10e reach 1.3 m when working
    case 'tls': return { r: 0.5, zlo: 0, zhi: 2.6 }; // MiR250 + LIFTKIT + FARO Focus
    case 'crawler': return { r: 0.34, zlo: 0, zhi: 0.6 }; // Jackal 508 x 430 mm + PTU + scanner
    case 'drone': return { r: 0.75, zlo: -0.7, zhi: 0.35 }; // M350 rotor span 895 mm diag + gimbals below
  }
}

/** what a robot's body blocks of other sensors' view (smaller than its keep-out cylinder): vertical
 *  cylinders relative to its base (ground units) or body centre (drone). The arm itself is left out. */
export function bodyParts(kind: FleetKind): { r: number; z0: number; z1: number }[] {
  switch (kind) {
    case 'ground': return [{ r: 0.42, z0: 0, z1: 0.35 }, { r: 0.12, z0: 0.35, z1: 1.7 }]; // MiR250 + LIFTKIT column
    case 'tls': return [{ r: 0.42, z0: 0, z1: 0.35 }, { r: 0.12, z0: 0.35, z1: 2.0 }, { r: 0.13, z0: 2.0, z1: 2.3 }]; // + FARO Focus
    case 'crawler': return [{ r: 0.28, z0: 0, z1: 0.25 }, { r: 0.1, z0: 0.25, z1: 0.48 }]; // Jackal + PTU-5 + Zivid
    case 'drone': return [{ r: 0.3, z0: -0.35, z1: 0.15 }, { r: 0.62, z0: 0.1, z1: 0.16 }]; // M350 body + gimbals, rotor plane
  }
}

export class Fleet {
  private segs: Seg[] = [];
  private park = new Map<string, { p: number[]; t0: number; kind: FleetKind }>();
  private seen = new Set<string>();
  readonly events: CollisionEvent[] = [];

  constructor(private clockOf: (unit: string) => number) {}

  /** a unit starts parked at its dock (drone: on its station) */
  start(unit: string, kind: FleetKind, p: number[], t: number) {
    this.park.set(unit, { p, t0: t, kind });
  }

  /** a unit drives or flies along a path; returns any new robot-robot collisions */
  move(unit: string, kind: FleetKind, t0: number, t1: number, path: number[][]): CollisionEvent[] {
    const before = this.events.length;
    const pk = this.park.get(unit);
    if (pk && t0 > pk.t0) this.add(this.seg(unit, pk.kind, pk.t0, t0, [pk.p], true));
    if (path.length) this.add(this.seg(unit, kind, t0, Math.max(t1, t0 + 1e-3), path, false));
    this.park.set(unit, { p: path.length ? path[path.length - 1] : pk?.p ?? [0, 0, 0], t0: t1, kind });
    return this.events.slice(before);
  }

  /** close every parked interval at the end of the mission */
  finish(): CollisionEvent[] {
    const before = this.events.length;
    for (const [unit, pk] of this.park) {
      const t1 = this.clockOf(unit);
      if (t1 > pk.t0) this.add(this.seg(unit, pk.kind, pk.t0, t1, [pk.p], true));
    }
    this.park.clear();
    return this.events.slice(before);
  }

  /**
   * Fleet-manager query (planning): would this unit, driving `path` from t0 to t1 and then staying at
   * its end until `until`, come within `margin` of another unit's recorded track or parked spot?
   * Uses only commanded paths and stop positions, which the fleet manager knows.
   */
  wouldConflict(unit: string, kind: FleetKind, t0: number, t1: number, path: number[][], until: number, margin = 0.3): boolean {
    return this.conflictWith(unit, kind, t0, t1, path, until, margin) !== null;
  }

  /** as wouldConflict, returning the first unit in the way (or null) */
  conflictWith(unit: string, kind: FleetKind, t0: number, t1: number, path: number[][], until: number, margin = 0.3): string | null {
    const mine: Seg[] = [];
    if (path.length > 1) mine.push(this.seg(unit, kind, t0, Math.max(t1, t0 + 1e-3), path, false));
    mine.push(this.seg(unit, kind, t1, Math.max(until, t1 + 1e-3), [path[path.length - 1]], true));
    const others: Seg[] = this.segs.filter((o) => o.unit !== unit && o.t1 >= t0);
    for (const [u, pk] of this.park) {
      if (u === unit) continue;
      // right of way: a hovering drone holds its spot only for the time already planned for it (it
      // plans its next move later and must then keep clear of the ground robots); everything else
      // holds its spot until it drives away
      const until = pk.kind === 'drone' && kind !== 'drone' ? this.clockOf(u) + 5 : Infinity;
      if (until > pk.t0) others.push(this.seg(u, pk.kind, pk.t0, until, [pk.p], true));
    }
    for (const s of mine) for (const o of others) if (this.firstHit(s, o, margin, s === mine[0] && path.length > 1 ? 1.5 : 0) !== null) return o.unit;
    return null;
  }

  /** first time two segments overlap (or null); `skipFirst` metres of s's path are ignored */
  private firstHit(s: Seg, o: Seg, margin: number, skipFirst = 0): number | null {
    const a = Math.max(s.t0, o.t0), b = Math.min(s.t1, o.t1);
    if (b < a) return null;
    const n = Math.min(600, Math.max(1, Math.ceil((b - a) / 0.25)));
    const L = s.cum[s.cum.length - 1];
    for (let k = 0; k <= n; k++) {
      const t = a + ((b - a) * k) / n;
      if (skipFirst > 0 && L * ((t - s.t0) / (s.t1 - s.t0)) < skipFirst) continue;
      const p = this.at(s, t), q = this.at(o, t);
      if (Math.hypot(p[0] - q[0], p[1] - q[1]) >= s.r + o.r + margin) continue;
      const z0 = (p[2] ?? 0) + s.zlo, z1 = (p[2] ?? 0) + s.zhi, w0 = (q[2] ?? 0) + o.zlo, w1 = (q[2] ?? 0) + o.zhi;
      if (z1 + margin < w0 || w1 + margin < z0) continue;
      return t;
    }
    return null;
  }

  /** where every other unit is at time t (on its recorded track, else where it is parked now) */
  occupants(except: string, t: number): { unit: string; kind: FleetKind; p: number[]; parked: boolean }[] {
    const out: { unit: string; kind: FleetKind; p: number[]; parked: boolean }[] = [];
    for (const [unit, pk] of this.park) {
      if (unit === except) continue;
      let s: Seg | undefined;
      for (const o of this.segs) if (o.unit === unit && o.t0 <= t && o.t1 >= t) s = o;
      if (s) out.push({ unit, kind: s.kind, p: this.at(s, t), parked: s.pts.length === 1 });
      else out.push({ unit, kind: pk.kind, p: pk.p, parked: true });
    }
    return out;
  }

  private seg(unit: string, kind: FleetKind, t0: number, t1: number, pts: number[][], parked: boolean): Seg {
    const s = shape(kind, parked);
    const cum = [0];
    for (let i = 1; i < pts.length; i++) cum.push(cum[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1], (pts[i][2] ?? 0) - (pts[i - 1][2] ?? 0)));
    return { unit, kind, t0, t1, pts, cum, ...s };
  }

  private at(s: Seg, t: number): number[] {
    if (s.pts.length === 1) return s.pts[0];
    const L = s.cum[s.cum.length - 1];
    const d = L * Math.min(1, Math.max(0, (t - s.t0) / (s.t1 - s.t0)));
    let i = 1;
    while (i < s.cum.length - 1 && s.cum[i] < d) i++;
    const a = s.pts[i - 1], b = s.pts[i];
    const f = (d - s.cum[i - 1]) / Math.max(1e-9, s.cum[i] - s.cum[i - 1]);
    return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, (a[2] ?? 0) + ((b[2] ?? 0) - (a[2] ?? 0)) * f];
  }

  private add(s: Seg) {
    // forget segments no unit can overlap any more
    let minClock = Infinity;
    for (const u of this.park.keys()) minClock = Math.min(minClock, this.clockOf(u));
    this.segs = this.segs.filter((o) => o.t1 >= Math.min(minClock, s.t0) - 1);
    const others: Seg[] = this.segs.filter((o) => o.unit !== s.unit);
    for (const [unit, pk] of this.park) {
      if (unit === s.unit) continue;
      const t1 = this.clockOf(unit);
      if (t1 > pk.t0) others.push(this.seg(unit, pk.kind, pk.t0, t1, [pk.p], true));
    }
    for (const o of others) {
      const t = this.firstHit(s, o, 0);
      if (t === null) continue;
      const key = `${[s.unit, o.unit].sort().join('|')}@${Math.floor(t / 10)}`;
      if (this.seen.has(key)) continue;
      this.seen.add(key);
      const p = this.at(s, t), q = this.at(o, t);
      this.events.push({ t, unit: s.unit, part: 'robot', with: o.unit, at: [(p[0] + q[0]) / 2, (p[1] + q[1]) / 2, Math.max((p[2] ?? 0) + s.zlo, (q[2] ?? 0) + o.zlo)] });
    }
    this.segs.push(s);
  }
}
