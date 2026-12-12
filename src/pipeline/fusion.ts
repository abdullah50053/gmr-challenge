/**
 * PIPELINE SIDE: streaming point fusion on a sparse voxel hash.
 *
 * Space is split into 1 m tiles; each tile has an open-addressing hash of occupied cells
 * (cell size = target spacing, e.g. 3.5-4 mm). Each cell stores ONE fused point as a
 * quantised offset inside the cell (3 x 8 bit, ~0.015 mm steps) plus a quality byte:
 *   high nibble = quality class (0 = best, from the point's expected noise sigma)
 *   low nibble  = number of points averaged (max 15)
 * A better-class point replaces the cell; an equal-class point is averaged in; a worse one is
 * ignored. Memory is ~8-12 bytes per output point, so the whole cloud never needs a JS Map
 * (which tops out at ~16 M entries) and a 787 at full density stays within ~2 GB.
 */
const TILE = 1.0;

class Tile {
  keys: Uint32Array; // local cell index + 1 (0 = empty)
  vals: Uint32Array; // ox | oy<<8 | oz<<16 | q<<24
  size = 0;
  constructor(cap = 1024) {
    this.keys = new Uint32Array(cap);
    this.vals = new Uint32Array(cap);
  }
}

function hash32(x: number) {
  x = Math.imul(x ^ (x >>> 16), 0x7feb352d);
  x = Math.imul(x ^ (x >>> 15), 0x846ca68b);
  return (x ^ (x >>> 16)) >>> 0;
}

/** sigma (m) -> quality class 0..15 (0 = 0.1 mm or better, each step doubles sigma) */
export function qualityClass(sigma: number): number {
  return Math.max(0, Math.min(15, Math.round(Math.log2(Math.max(sigma, 1e-4) / 1e-4))));
}

export class PointFusion {
  readonly cell: number;
  readonly n: number; // cells per tile axis
  private tiles = new Map<number, Tile>();
  private count = 0;

  constructor(cellSize: number) {
    this.n = Math.ceil(TILE / cellSize);
    this.cell = TILE / this.n;
    if (this.n > 2047) throw new Error('cell too small');
  }

  get size() {
    return this.count;
  }

  private tileKey(tx: number, ty: number, tz: number) {
    return (tx + 512) * 1048576 + (ty + 512) * 1024 + (tz + 512);
  }

  /** Insert world points (xyz interleaved) with one expected noise sigma per point (or one for all). */
  insert(xyz: Float32Array, sigma: Float32Array | number, improved?: Uint8Array) {
    const n = this.n, cs = this.cell;
    for (let i = 0; i < xyz.length / 3; i++) {
      const x = xyz[i * 3], y = xyz[i * 3 + 1], z = xyz[i * 3 + 2];
      const q = qualityClass(typeof sigma === 'number' ? sigma : sigma[i]);
      const tx = Math.floor(x / TILE), ty = Math.floor(y / TILE), tz = Math.floor(z / TILE);
      const fx = (x - tx * TILE) / cs, fy = (y - ty * TILE) / cs, fz = (z - tz * TILE) / cs;
      const cx = Math.min(n - 1, Math.floor(fx)), cy = Math.min(n - 1, Math.floor(fy)), cz = Math.min(n - 1, Math.floor(fz));
      const ox = Math.min(255, Math.floor((fx - cx) * 256)), oy = Math.min(255, Math.floor((fy - cy) * 256)), oz = Math.min(255, Math.floor((fz - cz) * 256));
      const tk = this.tileKey(tx, ty, tz);
      let tile = this.tiles.get(tk);
      if (!tile) this.tiles.set(tk, (tile = new Tile()));
      if ((tile.size + 1) * 10 > tile.keys.length * 7) this.grow(tile);
      const key = (cx * n + cy) * n + cz + 1;
      const mask = tile.keys.length - 1;
      let h = hash32(key) & mask;
      for (;;) {
        const k = tile.keys[h];
        if (k === 0) {
          tile.keys[h] = key;
          tile.vals[h] = (ox | (oy << 8) | (oz << 16) | (((q << 4) | 1) << 24)) >>> 0;
          tile.size++;
          this.count++;
          if (improved) improved[i] = 1;
          break;
        }
        if (k === key) {
          const v = tile.vals[h];
          const oq = v >>> 28, cnt = (v >>> 24) & 15;
          if (q < oq) {
            tile.vals[h] = (ox | (oy << 8) | (oz << 16) | (((q << 4) | 1) << 24)) >>> 0;
            if (improved) improved[i] = 1;
          }
          else if (q === oq && cnt < 15) {
            const nx = Math.round(((v & 255) * cnt + ox) / (cnt + 1));
            const ny = Math.round((((v >>> 8) & 255) * cnt + oy) / (cnt + 1));
            const nz = Math.round((((v >>> 16) & 255) * cnt + oz) / (cnt + 1));
            tile.vals[h] = (nx | (ny << 8) | (nz << 16) | (((q << 4) | (cnt + 1)) << 24)) >>> 0;
          }
          break;
        }
        h = (h + 1) & mask;
      }
    }
  }

  private grow(t: Tile) {
    const oldK = t.keys, oldV = t.vals;
    t.keys = new Uint32Array(oldK.length * 2);
    t.vals = new Uint32Array(oldK.length * 2);
    const mask = t.keys.length - 1;
    for (let i = 0; i < oldK.length; i++) {
      if (!oldK[i]) continue;
      let h = hash32(oldK[i]) & mask;
      while (t.keys[h]) h = (h + 1) & mask;
      t.keys[h] = oldK[i];
      t.vals[h] = oldV[i];
    }
  }

  /** Stream fused points out in chunks (xyz float32 + quality class). */
  *chunks(maxPoints = 1 << 20, filter?: (x: number, y: number, z: number, q: number) => boolean): Generator<{ xyz: Float32Array; q: Uint8Array }> {
    const n = this.n, cs = this.cell;
    let buf = new Float32Array(maxPoints * 3), qb = new Uint8Array(maxPoints), m = 0;
    for (const [tk, t] of this.tiles) {
      const tx = Math.floor(tk / 1048576) - 512, ty = (Math.floor(tk / 1024) % 1024) - 512, tz = (tk % 1024) - 512;
      for (let i = 0; i < t.keys.length; i++) {
        const k = t.keys[i];
        if (!k) continue;
        const c = k - 1, cz = c % n, cy = Math.floor(c / n) % n, cx = Math.floor(c / (n * n));
        const v = t.vals[i];
        const x = tx * TILE + (cx + ((v & 255) + 0.5) / 256) * cs;
        const y = ty * TILE + (cy + (((v >>> 8) & 255) + 0.5) / 256) * cs;
        const z = tz * TILE + (cz + (((v >>> 16) & 255) + 0.5) / 256) * cs;
        const q = v >>> 28;
        if (filter && !filter(x, y, z, q)) continue;
        buf[m * 3] = x;
        buf[m * 3 + 1] = y;
        buf[m * 3 + 2] = z;
        qb[m++] = q;
        if (m === maxPoints) {
          yield { xyz: buf, q: qb };
          buf = new Float32Array(maxPoints * 3);
          qb = new Uint8Array(maxPoints);
          m = 0;
        }
      }
    }
    if (m) yield { xyz: buf.subarray(0, m * 3), q: qb.subarray(0, m) };
  }
}
