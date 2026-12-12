/**
 * PIPELINE SIDE: find the unknown object from sensed points that the hangar map does not explain.
 * Points are binned on a 0.25 m grid; cells with too few hits (residual hangar noise, stray
 * returns) are dropped; the rest are joined into 26-connected components. Components above a
 * size threshold are object regions of interest (ROIs).
 */
export interface ROI {
  min: [number, number, number];
  max: [number, number, number];
  points: number;
  cells: number;
}

export function detectObjects(xyz: Float32Array, opts: { cell?: number; minCellHits?: number; minPoints?: number } = {}): ROI[] {
  const cell = opts.cell ?? 0.25, minHits = opts.minCellHits ?? 3, minPts = opts.minPoints ?? 15;
  const key = (i: number, j: number, k: number) => (i + 512) * 1048576 + (j + 512) * 1024 + (k + 512);
  const counts = new Map<number, number>();
  for (let p = 0; p < xyz.length; p += 3) {
    const k = key(Math.floor(xyz[p] / cell), Math.floor(xyz[p + 1] / cell), Math.floor(xyz[p + 2] / cell));
    counts.set(k, (counts.get(k) ?? 0) + 1);
  }
  const live = new Set<number>();
  for (const [k, c] of counts) if (c >= minHits) live.add(k);
  const seen = new Set<number>();
  const rois: ROI[] = [];
  for (const k0 of live) {
    if (seen.has(k0)) continue;
    const stack = [k0];
    seen.add(k0);
    const roi: ROI = { min: [Infinity, Infinity, Infinity], max: [-Infinity, -Infinity, -Infinity], points: 0, cells: 0 };
    while (stack.length) {
      const k = stack.pop()!;
      const i = Math.floor(k / 1048576) - 512, j = (Math.floor(k / 1024) % 1024) - 512, kk = (k % 1024) - 512;
      roi.points += counts.get(k)!;
      roi.cells++;
      const c = [i * cell, j * cell, kk * cell];
      for (let a = 0; a < 3; a++) {
        roi.min[a] = Math.min(roi.min[a], c[a]);
        roi.max[a] = Math.max(roi.max[a], c[a] + cell);
      }
      for (let di = -1; di <= 1; di++)
        for (let dj = -1; dj <= 1; dj++)
          for (let dk = -1; dk <= 1; dk++) {
            const n = key(i + di, j + dj, kk + dk);
            if (live.has(n) && !seen.has(n)) {
              seen.add(n);
              stack.push(n);
            }
          }
    }
    if (roi.points >= minPts) rois.push(roi);
  }
  return rois.sort((a, b) => b.points - a.points);
}
