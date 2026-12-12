/**
 * Fiducial target geometry shared by truth (observation) and pipeline (PnP). A target is a
 * flat square coded marker; its 4 corners are the measured features.
 */
export interface Target {
  id: number;
  center: [number, number, number];
  normal: [number, number, number];
  /** in-plane "up" axis */
  up: [number, number, number];
  size: number;
  kind: string;
}

export function targetCorners(t: Target): [number, number, number][] {
  const n = t.normal, u = t.up;
  const r: [number, number, number] = [u[1] * n[2] - u[2] * n[1], u[2] * n[0] - u[0] * n[2], u[0] * n[1] - u[1] * n[0]];
  const h = t.size / 2;
  const c = t.center;
  return [
    [c[0] + h * (u[0] + r[0]), c[1] + h * (u[1] + r[1]), c[2] + h * (u[2] + r[2])],
    [c[0] + h * (u[0] - r[0]), c[1] + h * (u[1] - r[1]), c[2] + h * (u[2] - r[2])],
    [c[0] + h * (-u[0] - r[0]), c[1] + h * (-u[1] - r[1]), c[2] + h * (-u[2] - r[2])],
    [c[0] + h * (-u[0] + r[0]), c[1] + h * (-u[1] + r[1]), c[2] + h * (-u[2] + r[2])],
  ];
}

export interface PixelObs {
  target: number;
  corner: number;
  u: number;
  v: number;
  /** which camera of a rig saw it (0 = the primary camera) */
  cam?: number;
}

export interface CameraModel {
  width: number;
  height: number;
  f: number; // pixels
  cx: number;
  cy: number;
}

export function cameraModel(width: number, height: number, hfovDeg: number): CameraModel {
  return { width, height, f: width / 2 / Math.tan((hfovDeg / 2) * Math.PI / 180), cx: width / 2, cy: height / 2 };
}

/** Project a camera-frame point (+X forward, +Y left, +Z up) to pixels; null if behind. */
export function project(cam: CameraModel, x: number, y: number, z: number): [number, number] | null {
  if (x <= 1e-6) return null;
  return [cam.cx - (cam.f * y) / x, cam.cy - (cam.f * z) / x];
}

/**
 * Standard fiducial layout for the hangar (all on allowed surfaces):
 *  - floor: flat coded stickers (no height, nothing to collide with) on a grid
 *  - walls: large targets at three heights
 *  - roof underside: large targets on a grid
 */
export function hangarTargetLayout(opts: { floorSpacing: number; floorSize: number; wallSpacing: number; wallSize: number; roofSpacing: number; roofSize: number }): Target[] {
  const T: Target[] = [];
  let id = 0;
  const { floorSpacing: fs, floorSize, wallSpacing: ws, wallSize, roofSpacing: rs, roofSize } = opts;
  for (let x = -39 + fs / 2; x < 39; x += fs)
    for (let y = -35 + fs / 2; y < 35; y += fs) T.push({ id: id++, center: [x, y, 0.0005], normal: [0, 0, 1], up: [1, 0, 0], size: floorSize, kind: 'floor' });
  for (const z of [3, 9, 15]) {
    for (let x = -36; x <= 36; x += ws) {
      T.push({ id: id++, center: [x, 35.99, z], normal: [0, -1, 0], up: [0, 0, 1], size: wallSize, kind: 'wall' });
      T.push({ id: id++, center: [x, -35.99, z], normal: [0, 1, 0], up: [0, 0, 1], size: wallSize, kind: 'wall' });
    }
    for (let y = -32; y <= 32; y += ws) {
      T.push({ id: id++, center: [39.99, y, z], normal: [-1, 0, 0], up: [0, 0, 1], size: wallSize, kind: 'wall' });
      T.push({ id: id++, center: [-39.99, y, z], normal: [1, 0, 0], up: [0, 0, 1], size: wallSize, kind: 'wall' });
    }
  }
  // roof: gable, ridge along x at y = 0 (z = 31), eaves z = 24 at y = +/-36
  const slope = 7 / 36;
  for (let x = -36; x <= 36; x += rs)
    for (let y = -32; y <= 32; y += rs) {
      if (Math.abs(y) < 0.5) continue;
      const z = 31 - slope * Math.abs(y) - 0.01;
      const nrm = [0, Math.sign(y) * slope, -1];
      const nn = Math.hypot(nrm[0], nrm[1], nrm[2]);
      T.push({ id: id++, center: [x, y, z], normal: [0, nrm[1] / nn, nrm[2] / nn], up: [1, 0, 0], size: roofSize, kind: 'roof' });
    }
  return T;
}
