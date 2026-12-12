/**
 * Sensor ray patterns in the SENSOR frame (+X = boresight, +Y = left, +Z = up).
 * These describe our own sensors' scan geometry, which a real system knows. Both the truth-side
 * measurement simulator and the pipeline (to turn ranges back into points) use them.
 */
import type { SensorSpec } from '../hw/schema.js';
import type { Rng } from './rng.js';

const D2R = Math.PI / 180;

export interface RayBatch {
  /** unit directions in the sensor frame, 3 floats per ray */
  dirs: Float32Array;
  count: number;
  /** time this batch takes to acquire (s) */
  duration_s: number;
}

function sph(az: number, el: number, out: Float32Array, i: number) {
  const ce = Math.cos(el);
  out[i * 3] = ce * Math.cos(az);
  out[i * 3 + 1] = ce * Math.sin(az);
  out[i * 3 + 2] = Math.sin(el);
}

export interface PatternOptions {
  /** nonrepetitive: integration time (s) */
  dwell_s?: number;
  /** spherical_grid: angular step (deg), and optional sector limits (deg, sensor frame) */
  step_deg?: number;
  az_min_deg?: number;
  az_max_deg?: number;
  el_min_deg?: number;
  el_max_deg?: number;
  /** pinhole: use every Nth pixel in each direction (simulation decimation, not a product setting) */
  decimate?: number;
  /** line: number of profiles to acquire in this batch (sweep motion handled by the caller) */
  profiles?: number;
}

export function generateRays(spec: SensorSpec, opt: PatternOptions, rng: Rng): RayBatch {
  const p = spec.pattern;
  switch (p.type) {
    case 'nonrepetitive': {
      const dwell = opt.dwell_s ?? 0.1;
      const n = Math.max(1, Math.round(p.points_per_s * dwell));
      const dirs = new Float32Array(n * 3);
      const s0 = Math.sin(p.v_min_deg * D2R), s1 = Math.sin(p.v_max_deg * D2R);
      for (let i = 0; i < n; i++) {
        const az = (rng.next() - 0.5) * p.h_fov_deg * D2R;
        const el = Math.asin(s0 + (s1 - s0) * rng.next());
        sph(az, el, dirs, i);
      }
      return { dirs, count: n, duration_s: dwell };
    }
    case 'spherical_grid': {
      const step = (opt.step_deg ?? p.step_options_deg[0]) * D2R;
      const azMin = (opt.az_min_deg ?? -p.h_fov_deg / 2) * D2R, azMax = (opt.az_max_deg ?? p.h_fov_deg / 2) * D2R;
      const elMin = Math.max(p.v_min_deg, opt.el_min_deg ?? -90) * D2R, elMax = Math.min(p.v_max_deg, opt.el_max_deg ?? 90) * D2R;
      const nEl = Math.max(1, Math.floor((elMax - elMin) / step) + 1);
      // keep roughly constant spacing on the sphere: fewer azimuth samples near the poles
      const azCounts: number[] = [];
      let n = 0;
      for (let j = 0; j < nEl; j++) {
        const el = elMin + j * step;
        const c = Math.max(1, Math.floor(((azMax - azMin) * Math.max(Math.cos(el), 1e-3)) / step));
        azCounts.push(c);
        n += c;
      }
      const dirs = new Float32Array(n * 3);
      let i = 0;
      for (let j = 0; j < nEl; j++) {
        const el = elMin + j * step;
        const c = azCounts[j];
        const daz = (azMax - azMin) / c;
        for (let k = 0; k < c; k++) sph(azMin + (k + 0.5) * daz, el, dirs, i++);
      }
      // TLS time: the head sweeps the full vertical profile at the product's point rate
      return { dirs, count: n, duration_s: n / p.points_per_s };
    }
    case 'pinhole': {
      const d = Math.max(1, Math.floor(opt.decimate ?? 1));
      const w = Math.floor(p.width_px / d), h = Math.floor(p.height_px / d);
      const tx = Math.tan((p.h_fov_deg / 2) * D2R), ty = Math.tan((p.v_fov_deg / 2) * D2R);
      const dirs = new Float32Array(w * h * 3);
      let i = 0;
      for (let r = 0; r < h; r++) {
        const v = ((r + 0.5) / h) * 2 - 1;
        for (let c = 0; c < w; c++) {
          const u = ((c + 0.5) / w) * 2 - 1;
          const x = 1, y = -u * tx, z = -v * ty;
          const nrm = Math.hypot(x, y, z);
          dirs[i++] = x / nrm;
          dirs[i++] = y / nrm;
          dirs[i++] = z / nrm;
        }
      }
      return { dirs, count: w * h, duration_s: p.capture_s };
    }
    case 'line': {
      const profiles = opt.profiles ?? 1;
      const n = p.points_per_profile;
      const dirs = new Float32Array(n * profiles * 3);
      let i = 0;
      for (let q = 0; q < profiles; q++)
        for (let k = 0; k < n; k++) {
          const a = ((k + 0.5) / n - 0.5) * p.fov_deg * D2R;
          dirs[i++] = Math.cos(a);
          dirs[i++] = Math.sin(a);
          dirs[i++] = 0;
        }
      return { dirs, count: n * profiles, duration_s: profiles / p.profile_hz };
    }
  }
}

/** 1-sigma range noise at range r */
export function rangeSigma(spec: SensorSpec, r: number): number {
  const s = spec.noise.range_sigma;
  return s.a + s.b * r + s.c * r * r;
}
