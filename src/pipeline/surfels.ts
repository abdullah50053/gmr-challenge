/**
 * PIPELINE SIDE: coarse surface model of the (unknown) object, on 10 cm voxels.
 * Each surfel accumulates points (centroid + covariance -> normal), the directions it was
 * seen from (to orient the normal outward), how many PRECISE fused cells it has
 * (coverage), and how many times a precise sensor has looked at it.
 */
export class SurfelMap {
  readonly res: number;
  private index = new Map<number, number>();
  n = 0;
  cap = 0;
  sum!: Float64Array; // 3
  cov!: Float64Array; // 6 (xx xy xz yy yz zz)
  cnt!: Float64Array;
  view!: Float32Array; // 3: sum of unit vectors from point toward sensor
  precise!: Uint32Array; // fused precise cells created inside
  looks!: Uint16Array; // precise captures that produced points here
  key!: Float64Array;

  constructor(res = 0.1) {
    this.res = res;
    this.alloc(4096);
  }

  private alloc(cap: number) {
    const grow = <T extends Float64Array | Float32Array | Uint32Array | Uint16Array>(old: T | undefined, C: any, k: number): T => {
      const a = new C(cap * k);
      if (old) a.set(old);
      return a;
    };
    this.sum = grow(this.sum, Float64Array, 3);
    this.cov = grow(this.cov, Float64Array, 6);
    this.cnt = grow(this.cnt, Float64Array, 1);
    this.view = grow(this.view, Float32Array, 3);
    this.precise = grow(this.precise, Uint32Array, 1);
    this.looks = grow(this.looks, Uint16Array, 1);
    this.key = grow(this.key, Float64Array, 1);
    this.cap = cap;
  }

  keyOf(x: number, y: number, z: number) {
    const r = this.res;
    return (Math.floor(x / r) + 1024) * 4194304 + (Math.floor(y / r) + 1024) * 2048 + (Math.floor(z / r) + 1024);
  }
  get(x: number, y: number, z: number): number {
    return this.index.get(this.keyOf(x, y, z)) ?? -1;
  }
  getKey(k: number) {
    return this.index.get(k) ?? -1;
  }
  neighborKey(k: number, di: number, dj: number, dk: number) {
    return k + di * 4194304 + dj * 2048 + dk;
  }

  add(x: number, y: number, z: number, sx: number, sy: number, sz: number, preciseNewCell: boolean): number {
    const k = this.keyOf(x, y, z);
    let id = this.index.get(k);
    if (id === undefined) {
      if (this.n === this.cap) this.alloc(this.cap * 2);
      id = this.n++;
      this.index.set(k, id);
      this.key[id] = k;
    }
    this.sum[id * 3] += x; this.sum[id * 3 + 1] += y; this.sum[id * 3 + 2] += z;
    const c = this.cov, o = id * 6;
    c[o] += x * x; c[o + 1] += x * y; c[o + 2] += x * z; c[o + 3] += y * y; c[o + 4] += y * z; c[o + 5] += z * z;
    this.cnt[id]++;
    let vx = sx - x, vy = sy - y, vz = sz - z;
    const vn = Math.hypot(vx, vy, vz) || 1;
    vx /= vn; vy /= vn; vz /= vn;
    this.view[id * 3] += vx; this.view[id * 3 + 1] += vy; this.view[id * 3 + 2] += vz;
    if (preciseNewCell) this.precise[id]++;
    return id;
  }

  centroid(id: number): [number, number, number] {
    const n = this.cnt[id];
    return [this.sum[id * 3] / n, this.sum[id * 3 + 1] / n, this.sum[id * 3 + 2] / n];
  }

  /** Outward normal: smallest-eigenvector of the covariance, flipped toward the viewing side. */
  normal(id: number): [number, number, number] {
    const n = this.cnt[id];
    const [mx, my, mz] = this.centroid(id);
    const o = id * 6, c = this.cov;
    const a = [
      c[o] / n - mx * mx, c[o + 1] / n - mx * my, c[o + 2] / n - mx * mz,
      c[o + 1] / n - mx * my, c[o + 3] / n - my * my, c[o + 4] / n - my * mz,
      c[o + 2] / n - mx * mz, c[o + 4] / n - my * mz, c[o + 5] / n - mz * mz,
    ];
    let v = smallestEigvec(a);
    const vx = this.view[id * 3], vy = this.view[id * 3 + 1], vz = this.view[id * 3 + 2];
    if (n < 5 || !v) v = normalize([vx, vy, vz]);
    if (v[0] * vx + v[1] * vy + v[2] * vz < 0) v = [-v[0], -v[1], -v[2]];
    return v;
  }
}

function normalize(v: number[]): [number, number, number] {
  const n = Math.hypot(v[0], v[1], v[2]) || 1;
  return [v[0] / n, v[1] / n, v[2] / n];
}

/** smallest eigenvector of a symmetric 3x3 via inverse power iteration on (A + eps I) */
function smallestEigvec(a: number[]): [number, number, number] | null {
  const tr = a[0] + a[4] + a[8];
  if (!(tr > 1e-12)) return null;
  const e = tr * 1e-6;
  const m = [a[0] + e, a[1], a[2], a[3], a[4] + e, a[5], a[6], a[7], a[8] + e];
  const det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6]);
  if (Math.abs(det) < 1e-30) return null;
  const inv = [
    (m[4] * m[8] - m[5] * m[7]) / det, (m[2] * m[7] - m[1] * m[8]) / det, (m[1] * m[5] - m[2] * m[4]) / det,
    (m[5] * m[6] - m[3] * m[8]) / det, (m[0] * m[8] - m[2] * m[6]) / det, (m[2] * m[3] - m[0] * m[5]) / det,
    (m[3] * m[7] - m[4] * m[6]) / det, (m[1] * m[6] - m[0] * m[7]) / det, (m[0] * m[4] - m[1] * m[3]) / det,
  ];
  let v: [number, number, number] = [0.577, 0.577, 0.577];
  for (let it = 0; it < 30; it++) {
    v = normalize([inv[0] * v[0] + inv[1] * v[1] + inv[2] * v[2], inv[3] * v[0] + inv[4] * v[1] + inv[5] * v[2], inv[6] * v[0] + inv[7] * v[1] + inv[8] * v[2]]);
  }
  return v;
}
