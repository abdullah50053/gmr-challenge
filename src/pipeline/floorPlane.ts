/**
 * PIPELINE SIDE: floor-plane registration. The hangar map says the floor is the plane z = 0.
 * If a precise capture sees enough floor, fit z = a x + b y + c to its near-floor points
 * (robust, trimmed least squares) and return the small rigid correction (tilt about the floor
 * centroid + height shift) that puts that patch on z = 0. This constrains height, roll and
 * pitch of every capture that sees floor, and lets us remove the floor with a tight threshold.
 */
import { solveSPD } from '../common/linalg.js';
import { perturb, type Pose } from '../common/pose.js';

export function floorCorrection(xyz: Float32Array, band = 0.02, minPts = 800): { pose: (p: Pose) => Pose; rmsMm: number; n: number } | null {
  let idx: number[] = [];
  for (let i = 0; i < xyz.length / 3; i++) if (Math.abs(xyz[i * 3 + 2]) < band) idx.push(i);
  if (idx.length < minPts) return null;
  let a = 0, b = 0, c = 0, rms = 0;
  for (let it = 0; it < 3; it++) {
    const A = new Float64Array(9), r = new Float64Array(3);
    let cx = 0, cy = 0;
    for (const i of idx) { cx += xyz[i * 3]; cy += xyz[i * 3 + 1]; }
    cx /= idx.length; cy /= idx.length;
    for (const i of idx) {
      const x = xyz[i * 3] - cx, y = xyz[i * 3 + 1] - cy, z = xyz[i * 3 + 2];
      A[0] += x * x; A[1] += x * y; A[2] += x; A[4] += y * y; A[5] += y; A[8] += 1;
      r[0] += x * z; r[1] += y * z; r[2] += z;
    }
    A[3] = A[1]; A[6] = A[2]; A[7] = A[5];
    const s = solveSPD(A, r, 3);
    if (!s) return null;
    [a, b] = [s[0], s[1]];
    c = s[2] - a * cx - b * cy;
    const res = idx.map((i) => xyz[i * 3 + 2] - (a * xyz[i * 3] + b * xyz[i * 3 + 1] + c));
    rms = Math.sqrt(res.reduce((q, e) => q + e * e, 0) / res.length);
    idx = idx.filter((_, k) => Math.abs(res[k]) < Math.max(2.5 * rms, 0.0005));
    if (idx.length < minPts / 2) return null;
  }
  if (Math.abs(a) > 0.01 || Math.abs(b) > 0.01 || Math.abs(c) > 0.015 || rms > 0.002) return null;
  let cx = 0, cy = 0;
  for (const i of idx) { cx += xyz[i * 3]; cy += xyz[i * 3 + 1]; }
  cx /= idx.length; cy /= idx.length;
  const cz = a * cx + b * cy + c;
  // rotation taking normal (-a, -b, 1) to (0, 0, 1): small angles about x and y
  const wx = -b, wy = a; // R ~ I + [w]x  maps n to z for small a, b
  return {
    n: idx.length,
    rmsMm: rms * 1000,
    pose: (p: Pose) => {
      // rotate about the floor centroid, then shift down by the centroid height
      const q = perturb(p, [wx, wy, 0], [0, 0, 0]);
      // perturb rotates about the world origin; compensate so the floor centroid only moves by -cz
      const rx = wy * cz - 0 * cy, ry = 0 * cx - wx * cz, rz = wx * cy - wy * cx; // w x centroid
      q.t[0] -= rx; q.t[1] -= ry; q.t[2] -= rz + cz;
      return q;
    },
  };
}
