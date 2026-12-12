/**
 * TRUTH SIDE: what a pose camera actually sees of the fiducial targets. A corner is observed
 * if it projects inside the image, the target appears large enough to decode, the target faces
 * the camera, and nothing (hangar, object, robots) blocks the line of sight. Pixel positions
 * get realistic corner-detection noise.
 */
import type { Pose } from '../common/pose.js';
import { invert, transformPoint } from '../common/pose.js';
import { targetCorners, project, type Target, type PixelObs, type CameraModel } from '../common/fiducials.js';
import type { Rng } from '../common/rng.js';
import type { TruthScene } from './scene.js';

export function observeTargets(scene: TruthScene, cam: CameraModel, camTruePose: Pose, targets: Target[], pxSigma: number, minPx: number, maxRange: number, rng: Rng): PixelObs[] {
  const inv = invert(camTruePose);
  const obs: PixelObs[] = [];
  const o = camTruePose.t;
  const dir = new Float32Array(3);
  for (const t of targets) {
    const dx = t.center[0] - o[0], dy = t.center[1] - o[1], dz = t.center[2] - o[2];
    const dist = Math.hypot(dx, dy, dz);
    if (dist > maxRange || dist < 0.3) continue;
    // facing: target normal toward camera, incidence < 70 deg
    if ((-(dx * t.normal[0] + dy * t.normal[1] + dz * t.normal[2])) / dist < Math.cos((70 * Math.PI) / 180)) continue;
    const corners = targetCorners(t);
    const px: ([number, number] | null)[] = corners.map((c) => {
      const p = transformPoint(inv, c[0], c[1], c[2]);
      return project(cam, p[0], p[1], p[2]);
    });
    if (px.some((p) => !p || p[0] < 0 || p[1] < 0 || p[0] >= cam.width || p[1] >= cam.height)) continue;
    const side = Math.hypot(px[0]![0] - px[2]![0], px[0]![1] - px[2]![1]) / Math.SQRT2;
    if (side < minPx) continue;
    // occlusion: center ray must reach the target
    dir[0] = dx / dist; dir[1] = dy / dist; dir[2] = dz / dist;
    const hit = scene.cast({ R: new Float64Array([1, 0, 0, 0, 1, 0, 0, 0, 1]), t: o }, dir, 1, dist + 0.05);
    if (isFinite(hit.dist[0]) && hit.dist[0] < dist - 0.02) continue;
    for (let c = 0; c < 4; c++) obs.push({ target: t.id, corner: c, u: px[c]![0] + rng.gauss(pxSigma), v: px[c]![1] + rng.gauss(pxSigma) });
  }
  return obs;
}

/**
 * TRUTH SIDE: target centres measured by a laser scanner in its own frame. A TLS fits each
 * coded target's centre from the points on it (a fast low-resolution pass over the full dome),
 * so a target counts if it is in range, faces the scanner, lies inside the scanner's vertical
 * field of view and is not occluded. Centre noise grows with range and incidence.
 */
export function observeTlsTargets(scene: TruthScene, truePose: Pose, targets: Target[], elMinDeg: number, maxRange: number, rng: Rng): { id: number; p: [number, number, number] }[] {
  const inv = invert(truePose);
  const out: { id: number; p: [number, number, number] }[] = [];
  const o = truePose.t;
  const dir = new Float32Array(3);
  const sinElMin = Math.sin((elMinDeg * Math.PI) / 180);
  for (const t of targets) {
    const dx = t.center[0] - o[0], dy = t.center[1] - o[1], dz = t.center[2] - o[2];
    const dist = Math.hypot(dx, dy, dz);
    if (dist > maxRange || dist < 0.6) continue;
    if (dz / dist < sinElMin) continue;
    const cosInc = -(dx * t.normal[0] + dy * t.normal[1] + dz * t.normal[2]) / dist;
    if (cosInc < Math.cos((75 * Math.PI) / 180)) continue;
    // enough scan points across the target to fit its centre (0.035 deg pass): >= 12
    if (t.size * cosInc / (dist * 0.035 * Math.PI / 180) < 12) continue;
    dir[0] = dx / dist; dir[1] = dy / dist; dir[2] = dz / dist;
    const hit = scene.cast({ R: new Float64Array([1, 0, 0, 0, 1, 0, 0, 0, 1]), t: o }, dir, 1, dist + 0.05);
    if (isFinite(hit.dist[0]) && hit.dist[0] < dist - 0.02) continue;
    const s = (0.0003 + 0.00005 * dist) * Math.min(2.5, 1 / Math.max(cosInc, 0.2));
    const p = transformPoint(inv, t.center[0] + rng.gauss(s), t.center[1] + rng.gauss(s), t.center[2] + rng.gauss(s));
    out.push({ id: t.id, p: [p[0], p[1], p[2]] });
  }
  return out;
}
