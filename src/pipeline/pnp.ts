/**
 * PIPELINE SIDE: absolute camera pose from fiducial corners (Perspective-n-Point).
 * Gauss-Newton on reprojection error over the 6-DoF pose, started from the odometry/
 * kinematics estimate, with Huber weights. Target corner positions come from the SURVEY
 * (with its own error), never from the simulator. Returns the pose and its covariance.
 */
import { perturb, invert, transformPoint, compose, type Pose } from '../common/pose.js';
import { project, targetCorners, type CameraModel, type PixelObs, type Target } from '../common/fiducials.js';
import { solveSPD, invertSPD } from '../common/linalg.js';

export interface PnPResult {
  pose: Pose;
  cov: Float64Array; // 6x6 (rotation rad, translation m), world-frame left perturbation
  rmsPx: number;
  nObs: number;
  nTargets: number;
}

/** `rig`: extra cameras rigidly mounted relative to the primary one (camera i pose = pose * rig[i-1]);
 *  observations carry `cam`. The returned pose is the primary camera's. */
export function solvePnP(cam: CameraModel, surveyed: Map<number, Target>, obs: PixelObs[], init: Pose, pxSigma: number, rig: Pose[] = []): PnPResult | null {
  const pts: [number, number, number][] = [];
  const uv: [number, number][] = [];
  const ci: number[] = [];
  const tg = new Set<number>();
  for (const o of obs) {
    const t = surveyed.get(o.target);
    if (!t) continue;
    pts.push(targetCorners(t)[o.corner]);
    uv.push([o.u, o.v]);
    ci.push(o.cam ?? 0);
    tg.add(o.target);
  }
  const N = pts.length;
  if (N < 8 || tg.size < 2) return null;
  let pose = init;
  const res = (p: Pose, out: Float64Array) => {
    const invs = [invert(p), ...rig.map((r) => invert(compose(p, r)))];
    for (let i = 0; i < N; i++) {
      const q = transformPoint(invs[ci[i]], pts[i][0], pts[i][1], pts[i][2]);
      const pr = project(cam, q[0], q[1], q[2]);
      out[i * 2] = pr ? pr[0] - uv[i][0] : 1e4;
      out[i * 2 + 1] = pr ? pr[1] - uv[i][1] : 1e4;
    }
  };
  const r0 = new Float64Array(2 * N), r1 = new Float64Array(2 * N);
  const J = new Float64Array(2 * N * 6);
  const eps = [1e-6, 1e-6, 1e-6, 1e-5, 1e-5, 1e-5];
  let H = new Float64Array(36);
  for (let it = 0; it < 15; it++) {
    res(pose, r0);
    for (let k = 0; k < 6; k++) {
      const w: [number, number, number] = [0, 0, 0], d: [number, number, number] = [0, 0, 0];
      if (k < 3) w[k] = eps[k];
      else d[k - 3] = eps[k];
      res(perturb(pose, w, d), r1);
      for (let i = 0; i < 2 * N; i++) J[i * 6 + k] = (r1[i] - r0[i]) / eps[k];
    }
    H = new Float64Array(36);
    const g = new Float64Array(6);
    const huber = 3 * pxSigma;
    for (let i = 0; i < 2 * N; i++) {
      const a = Math.abs(r0[i]);
      const wgt = a <= huber ? 1 : huber / a;
      for (let a1 = 0; a1 < 6; a1++) {
        g[a1] -= wgt * J[i * 6 + a1] * r0[i];
        for (let b1 = a1; b1 < 6; b1++) H[a1 * 6 + b1] += wgt * J[i * 6 + a1] * J[i * 6 + b1];
      }
    }
    for (let a1 = 0; a1 < 6; a1++) for (let b1 = 0; b1 < a1; b1++) H[a1 * 6 + b1] = H[b1 * 6 + a1];
    for (let a1 = 0; a1 < 6; a1++) H[a1 * 7] *= 1 + 1e-9;
    const dx = solveSPD(H, g, 6);
    if (!dx) return null;
    pose = perturb(pose, [dx[0], dx[1], dx[2]], [dx[3], dx[4], dx[5]]);
    if (Math.hypot(dx[3], dx[4], dx[5]) < 1e-7 && Math.hypot(dx[0], dx[1], dx[2]) < 1e-9) break;
  }
  res(pose, r0);
  let ss = 0;
  for (let i = 0; i < 2 * N; i++) ss += r0[i] * r0[i];
  const rms = Math.sqrt(ss / (2 * N));
  const inv = invertSPD(H, 6);
  if (!inv) return null;
  const s2 = Math.max(pxSigma, rms) ** 2;
  for (let i = 0; i < 36; i++) inv[i] *= s2;
  return { pose, cov: inv, rmsPx: rms, nObs: N, nTargets: tg.size };
}
