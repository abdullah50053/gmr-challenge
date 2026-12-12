/**
 * Rigid poses. World frame = hangar STL frame: metres, Z up, floor at z = 0.
 * A Pose maps points from the local (sensor/body) frame to the parent frame: p_parent = R p + t.
 * R is row-major 3x3.
 */
export interface Pose {
  R: Float64Array; // 9, row-major
  t: Float64Array; // 3
}

export function identity(): Pose {
  return { R: new Float64Array([1, 0, 0, 0, 1, 0, 0, 0, 1]), t: new Float64Array(3) };
}

/** Rotation from roll (x), pitch (y), yaw (z) in radians, applied as Rz * Ry * Rx. */
export function rpyToR(roll: number, pitch: number, yaw: number): Float64Array {
  const [cr, sr, cp, sp, cy, sy] = [Math.cos(roll), Math.sin(roll), Math.cos(pitch), Math.sin(pitch), Math.cos(yaw), Math.sin(yaw)];
  return new Float64Array([
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp, cp * sr, cp * cr,
  ]);
}

export function poseFromXYZRPY(x: number, y: number, z: number, roll = 0, pitch = 0, yaw = 0): Pose {
  return { R: rpyToR(roll, pitch, yaw), t: new Float64Array([x, y, z]) };
}

/** Rotation that points the local +X axis along `dir` (unit), with local +Z as close to world +Z as possible. */
export function lookAlong(pos: [number, number, number], dir: [number, number, number]): Pose {
  const [dx, dy, dz] = normalize(dir);
  let up: [number, number, number] = [0, 0, 1];
  if (Math.abs(dz) > 0.999) up = [1, 0, 0];
  // y = up x x ; z = x x y
  let y = cross(up, [dx, dy, dz]);
  y = normalize(y);
  const z = cross([dx, dy, dz], y);
  return {
    R: new Float64Array([dx, y[0], z[0], dy, y[1], z[1], dz, y[2], z[2]]),
    t: new Float64Array(pos),
  };
}

export function compose(a: Pose, b: Pose): Pose {
  // a * b
  const R = new Float64Array(9);
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++) R[i * 3 + j] = a.R[i * 3] * b.R[j] + a.R[i * 3 + 1] * b.R[3 + j] + a.R[i * 3 + 2] * b.R[6 + j];
  const t = new Float64Array(3);
  for (let i = 0; i < 3; i++) t[i] = a.R[i * 3] * b.t[0] + a.R[i * 3 + 1] * b.t[1] + a.R[i * 3 + 2] * b.t[2] + a.t[i];
  return { R, t };
}

export function invert(p: Pose): Pose {
  const R = new Float64Array([p.R[0], p.R[3], p.R[6], p.R[1], p.R[4], p.R[7], p.R[2], p.R[5], p.R[8]]);
  const t = new Float64Array(3);
  for (let i = 0; i < 3; i++) t[i] = -(R[i * 3] * p.t[0] + R[i * 3 + 1] * p.t[1] + R[i * 3 + 2] * p.t[2]);
  return { R, t };
}

/** Apply a small perturbation: rotation vector w (rad) and translation d (m), left-multiplied in the parent frame. */
export function perturb(p: Pose, w: [number, number, number], d: [number, number, number]): Pose {
  const th = Math.hypot(w[0], w[1], w[2]);
  let dR: Float64Array;
  if (th < 1e-12) dR = new Float64Array([1, 0, 0, 0, 1, 0, 0, 0, 1]);
  else {
    const [kx, ky, kz] = [w[0] / th, w[1] / th, w[2] / th];
    const c = Math.cos(th), s = Math.sin(th), v = 1 - c;
    dR = new Float64Array([
      kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s,
      ky * kx * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s,
      kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c,
    ]);
  }
  const out = compose({ R: dR, t: new Float64Array(d) }, p);
  return out;
}

export function transformPoint(p: Pose, x: number, y: number, z: number, out: Float64Array | number[] = new Float64Array(3)) {
  out[0] = p.R[0] * x + p.R[1] * y + p.R[2] * z + p.t[0];
  out[1] = p.R[3] * x + p.R[4] * y + p.R[5] * z + p.t[1];
  out[2] = p.R[6] * x + p.R[7] * y + p.R[8] * z + p.t[2];
  return out;
}

export function rotateVec(p: Pose, x: number, y: number, z: number, out: Float64Array | number[] = new Float64Array(3)) {
  out[0] = p.R[0] * x + p.R[1] * y + p.R[2] * z;
  out[1] = p.R[3] * x + p.R[4] * y + p.R[5] * z;
  out[2] = p.R[6] * x + p.R[7] * y + p.R[8] * z;
  return out;
}

export function normalize(v: [number, number, number]): [number, number, number] {
  const n = Math.hypot(v[0], v[1], v[2]) || 1;
  return [v[0] / n, v[1] / n, v[2] / n];
}
export function cross(a: [number, number, number], b: [number, number, number]): [number, number, number] {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/** Rotate a pose about its OWN origin by small world-frame angles w, then translate by world d.
 *  (perturb() rotates about the world origin, which is right inside PnP's update but wrong as
 *  a noise model for a sensor far from the origin.) */
export function perturbAbout(p: Pose, w: [number, number, number], d: [number, number, number]): Pose {
  const r = perturb({ R: p.R, t: new Float64Array(3) }, w, [0, 0, 0]);
  return { R: r.R, t: new Float64Array([p.t[0] + d[0], p.t[1] + d[1], p.t[2] + d[2]]) };
}
