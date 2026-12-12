/**
 * TRUTH SIDE: turns ideal ray hits into realistic sensor measurements using the product's
 * noise model (range noise growing with distance, beam pointing jitter, per-capture
 * trueness bias and scale error, incidence-angle and random dropouts, range limits).
 * The output Scan contains only what a real sensor reports: nominal ray directions in the
 * sensor frame and measured ranges. The truth labels are returned separately for the
 * post-run scorer only.
 */
import type { SensorSpec } from '../hw/schema.js';
import type { Pose } from '../common/pose.js';
import type { Rng } from '../common/rng.js';
import { rangeSigma, type RayBatch } from '../common/sensors.js';
import type { Scan } from '../common/scan.js';
import type { TruthScene } from './scene.js';

const D2R = Math.PI / 180;

export function measure(
  scene: TruthScene,
  spec: SensorSpec,
  sensorId: string,
  truePose: Pose,
  rays: RayBatch,
  t: number,
  rng: Rng,
): { scan: Scan; truthLabels: Uint8Array } {
  const n = rays.count;
  // Beam pointing jitter: cast along a perturbed direction, report the nominal one.
  let castDirs = rays.dirs;
  const ang = spec.noise.angular_sigma_deg * D2R;
  if (ang > 0) {
    castDirs = new Float32Array(rays.dirs);
    for (let i = 0; i < n; i++) {
      const j = i * 3;
      const x = castDirs[j] + rng.gauss(ang), y = castDirs[j + 1] + rng.gauss(ang), z = castDirs[j + 2] + rng.gauss(ang);
      const m = Math.hypot(x, y, z);
      castDirs[j] = x / m;
      castDirs[j + 1] = y / m;
      castDirs[j + 2] = z / m;
    }
  }
  const hit = scene.cast(truePose, castDirs, n, spec.range_m.max);
  const ranges = new Float32Array(n);
  const bias = rng.gauss(spec.noise.bias_sigma_m);
  const scale = 1 + rng.gauss(spec.noise.scale_sigma);
  const cosMax = Math.cos(spec.noise.max_incidence_deg * D2R);
  const drop = spec.noise.dropout;
  for (let i = 0; i < n; i++) {
    const d = hit.dist[i];
    if (!isFinite(d) || d < spec.range_m.min || hit.cosInc[i] < cosMax || (drop > 0 && rng.next() < drop)) {
      ranges[i] = NaN;
      continue;
    }
    // noise grows at grazing incidence (footprint elongation)
    const inc = Math.min(3, 1 / Math.max(hit.cosInc[i], 0.2));
    ranges[i] = d * scale + bias + rng.gauss(rangeSigma(spec, d) * Math.sqrt(inc));
  }
  return { scan: { sensorId, t, dirs: rays.dirs, ranges, count: n }, truthLabels: hit.label };
}
