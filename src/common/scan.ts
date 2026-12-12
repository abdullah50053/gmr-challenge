/** A raw measurement as a real sensor reports it: sensor-frame ray directions and ranges. */
export interface Scan {
  sensorId: string;
  /** acquisition time (s, sim clock) */
  t: number;
  dirs: Float32Array;
  /** NaN = no return */
  ranges: Float32Array;
  count: number;
}

/** Convert a scan to world-frame points using an ESTIMATED sensor pose. */
import { type Pose } from './pose.js';
export function scanToPoints(scan: Scan, estPose: Pose): Float32Array {
  let m = 0;
  for (let i = 0; i < scan.count; i++) if (!Number.isNaN(scan.ranges[i])) m++;
  const out = new Float32Array(m * 3);
  const R = estPose.R, t = estPose.t;
  let k = 0;
  for (let i = 0; i < scan.count; i++) {
    const r = scan.ranges[i];
    if (Number.isNaN(r)) continue;
    const x = scan.dirs[i * 3] * r, y = scan.dirs[i * 3 + 1] * r, z = scan.dirs[i * 3 + 2] * r;
    out[k++] = R[0] * x + R[1] * y + R[2] * z + t[0];
    out[k++] = R[3] * x + R[4] * y + R[5] * z + t[1];
    out[k++] = R[6] * x + R[7] * y + R[8] * z + t[2];
  }
  return out;
}
