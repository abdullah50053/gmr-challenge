/**
 * PIPELINE SIDE: laser-scanner pose from surveyed targets (classic TLS target registration).
 * Input: target centres measured in the scanner frame, the surveyed world positions, and the
 * odometry pose as the starting point. Gauss-Newton on SE(3) with outlier rejection.
 */
import type { Pose } from '../common/pose.js';
import { invertSPD, solveSPD } from '../common/linalg.js';
import type { Target } from '../common/fiducials.js';

export interface TargetRegResult {
  pose: Pose;
  n: number;
  rmsMm: number;
  /** 1-sigma translation (m) and rotation (rad) from the fit covariance */
  sigmaT: number;
  sigmaR: number;
}

function rotExp(wx: number, wy: number, wz: number): number[] {
  const th = Math.hypot(wx, wy, wz);
  if (th < 1e-12) return [1, -wz, wy, wz, 1, -wx, -wy, wx, 1];
  const kx = wx / th, ky = wy / th, kz = wz / th, c = Math.cos(th), s = Math.sin(th), v = 1 - c;
  return [c + kx * kx * v, kx * ky * v - kz * s, kx * kz * v + ky * s, ky * kx * v + kz * s, c + ky * ky * v, ky * kz * v - kx * s, kz * kx * v - ky * s, kz * ky * v + kx * s, c + kz * kz * v];
}

export function registerTargets(obs: { id: number; p: [number, number, number] }[], survey: Map<number, Target>, init: Pose, gate = 0.15): TargetRegResult | null {
  let R = Array.from(init.R), t = Array.from(init.t);
  let pairs = obs.filter((o) => survey.has(o.id)).map((o) => ({ p: o.p, s: survey.get(o.id)!.center }));
  // coarse gate against the odometry pose (wrong-ID / ambiguous targets)
  const resid = (q: { p: number[]; s: number[] }) => {
    const x = R[0] * q.p[0] + R[1] * q.p[1] + R[2] * q.p[2] + t[0] - q.s[0];
    const y = R[3] * q.p[0] + R[4] * q.p[1] + R[5] * q.p[2] + t[1] - q.s[1];
    const z = R[6] * q.p[0] + R[7] * q.p[1] + R[8] * q.p[2] + t[2] - q.s[2];
    return [x, y, z];
  };
  pairs = pairs.filter((q) => Math.hypot(...resid(q)) < gate);
  if (pairs.length < 5) return null;
  let H = new Float64Array(36);
  for (let pass = 0; pass < 2; pass++) {
    for (let it = 0; it < 6; it++) {
      H = new Float64Array(36);
      const g = new Float64Array(6);
      for (const q of pairs) {
        const r = resid(q);
        const a = [R[0] * q.p[0] + R[1] * q.p[1] + R[2] * q.p[2], R[3] * q.p[0] + R[4] * q.p[1] + R[5] * q.p[2], R[6] * q.p[0] + R[7] * q.p[1] + R[8] * q.p[2]];
        // d(residual)/d(dtheta) = -[a]x ; d/d(dt) = I
        const J = [
          [0, a[2], -a[1], 1, 0, 0],
          [-a[2], 0, a[0], 0, 1, 0],
          [a[1], -a[0], 0, 0, 0, 1],
        ];
        for (let k = 0; k < 3; k++)
          for (let i = 0; i < 6; i++) {
            g[i] += J[k][i] * r[k];
            for (let j = 0; j < 6; j++) H[i * 6 + j] += J[k][i] * J[k][j];
          }
      }
      for (let i = 0; i < 6; i++) H[i * 6 + i] += 1e-9;
      const neg = g.map((v) => -v);
      const d = solveSPD(H, neg, 6);
      if (!d) return null;
      const dR = rotExp(d[0], d[1], d[2]);
      const nR = new Array(9).fill(0);
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) for (let k = 0; k < 3; k++) nR[i * 3 + j] += dR[i * 3 + k] * R[k * 3 + j];
      R = nR;
      t = [t[0] + d[3], t[1] + d[4], t[2] + d[5]];
      if (Math.hypot(d[0], d[1], d[2]) < 1e-9 && Math.hypot(d[3], d[4], d[5]) < 1e-7) break;
    }
    if (pass === 0) {
      // drop outliers: residual above 3x the median and above 3 mm
      const e = pairs.map((q) => Math.hypot(...resid(q)));
      const med = [...e].sort((a, b) => a - b)[Math.floor(e.length / 2)];
      pairs = pairs.filter((_, i) => e[i] < Math.max(0.003, 3 * med));
      if (pairs.length < 5) return null;
    }
  }
  let ss = 0;
  for (const q of pairs) {
    const r = resid(q);
    ss += r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
  }
  const dof = Math.max(1, 3 * pairs.length - 6);
  const s2 = ss / dof;
  const cov = invertSPD(H, 6);
  if (!cov) return null;
  const sigmaR = Math.sqrt((s2 * (cov[0] + cov[7] + cov[14])) / 3);
  const sigmaT = Math.sqrt((s2 * (cov[21] + cov[28] + cov[35])) / 3);
  return { pose: { R: new Float64Array(R), t: new Float64Array(t) }, n: pairs.length, rmsMm: Math.sqrt(ss / pairs.length) * 1000, sigmaT, sigmaR };
}
