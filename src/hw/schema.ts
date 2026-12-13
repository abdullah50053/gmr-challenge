/**
 * Hardware configuration schemas (zod). Every sensor/platform/structure is a real commercial
 * product with a datasheet link, a price with a source, a power model and a 3D model asset.
 * These YAML files double as the challenge's "sensor configuration file" (Rule 2).
 */
import { z } from 'zod';

const Price = z.object({
  usd: z.number().nonnegative(),
  low: z.number().nonnegative().optional(),
  high: z.number().nonnegative().optional(),
  basis: z.enum(['list', 'distributor', 'secondhand', 'estimate', 'quote_required']),
  source: z.string().min(3),
});

const Power = z.discriminatedUnion('type', [
  /** watts: peak / rated draw; avg_watts: mean draw over a scanning mission (default: watts) */
  z.object({ type: z.literal('wired'), supply: z.string(), watts: z.number().positive(), avg_watts: z.number().positive().optional() }),
  z.object({
    type: z.literal('battery'),
    /** battery: watts = the platform's own draw at its datasheet runtime; battery_wh = pack energy */
    watts: z.number().positive(),
    battery_wh: z.number().positive().optional(),
    runtime_min: z.number().positive(),
    charge_min: z.number().positive(),
    swap_min: z.number().nonnegative().optional(),
  }),
]);

const Noise = z.object({
  /** 1-sigma range noise: sigma(r) = a + b*r + c*r^2 (metres, r in metres) */
  range_sigma: z.object({ a: z.number().nonnegative(), b: z.number().nonnegative().default(0), c: z.number().nonnegative().default(0) }),
  /** 1-sigma angular (beam pointing) noise, degrees */
  angular_sigma_deg: z.number().nonnegative().default(0),
  /** per-capture systematic error (trueness/calibration): 1-sigma offset in metres and scale (fraction) */
  bias_sigma_m: z.number().nonnegative().default(0),
  scale_sigma: z.number().nonnegative().default(0),
  /** returns are lost beyond this incidence angle (deg from surface normal) */
  max_incidence_deg: z.number().min(0).max(90).default(85),
  /** probability of a random dropout per ray */
  dropout: z.number().min(0).max(1).default(0),
});

const Pattern = z.discriminatedUnion('type', [
  // Livox-style non-repetitive scanning lidar: random rays over the FOV at points_per_s
  z.object({ type: z.literal('nonrepetitive'), h_fov_deg: z.number(), v_min_deg: z.number(), v_max_deg: z.number(), points_per_s: z.number() }),
  // TLS / spinning: regular azimuth x elevation grid
  z.object({ type: z.literal('spherical_grid'), h_fov_deg: z.number(), v_min_deg: z.number(), v_max_deg: z.number(), points_per_s: z.number(),
    /** selectable angular steps (deg) of the product's resolution settings */
    step_options_deg: z.array(z.number()).min(1) }),
  // area camera (structured light, ToF, RGB): pinhole grid
  z.object({ type: z.literal('pinhole'), h_fov_deg: z.number(), v_fov_deg: z.number(), width_px: z.number().int(), height_px: z.number().int(),
    capture_s: z.number().positive() }),
  // laser line profiler
  z.object({ type: z.literal('line'), fov_deg: z.number(), points_per_profile: z.number().int(), profile_hz: z.number() }),
]);

export const SensorSpec = z.object({
  id: z.string(),
  make: z.string(),
  model: z.string(),
  category: z.enum(['lidar', 'tls', 'structured_light', 'line_profiler', 'pose_camera', 'laser_tracker', 'rgb_camera', 'tof_camera']),
  /** every product here is a perception sensor and counts 1 toward the 20-sensor cap */
  counts_toward_cap: z.literal(true).default(true),
  datasheet_url: z.string().url(),
  verified: z.boolean().default(false),
  spec_notes: z.string().optional(),
  range_m: z.object({ min: z.number().nonnegative(), max: z.number().positive() }),
  pattern: Pattern,
  noise: Noise,
  mass_kg: z.number().positive(),
  power: Power,
  price: Price,
  model_asset: z.string(),
});
export type SensorSpec = z.infer<typeof SensorSpec>;

export const FiducialSpec = z.object({
  id: z.string(),
  make: z.string(),
  model: z.string(),
  kind: z.enum(['coded_target', 'apriltag', 'retroreflector', 'survey_target']),
  size_m: z.number().positive(),
  /** fiducials are NOT perception sensors (FAQ) */
  survey_sigma_m: z.number().nonnegative(),
  price: Price,
  model_asset: z.string(),
  datasheet_url: z.string().url().optional(),
});
export type FiducialSpec = z.infer<typeof FiducialSpec>;

export const PlatformSpec = z.object({
  id: z.string(),
  make: z.string(),
  model: z.string(),
  type: z.enum(['amr', 'arm', 'lift', 'drone', 'legged', 'pan_tilt', 'rail', 'mount']),
  datasheet_url: z.string().url(),
  verified: z.boolean().default(false),
  spec_notes: z.string().optional(),
  mass_kg: z.number().positive(),
  payload_kg: z.number().nonnegative(),
  max_speed_mps: z.number().nonnegative().optional(),
  max_accel_mps2: z.number().nonnegative().optional(),
  /** arms: joint limits (deg) and max joint speeds (deg/s) */
  joints: z.array(z.object({ name: z.string(), min_deg: z.number(), max_deg: z.number(), max_speed_dps: z.number() })).optional(),
  reach_m: z.number().positive().optional(),
  /** rails / linear axes: travel (m) */
  stroke_m: z.number().positive().optional(),
  footprint_m: z.object({ length: z.number(), width: z.number(), height: z.number() }).optional(),
  power: Power,
  price: Price,
  model_asset: z.string(),
  urdf: z.string().optional(),
});
export type PlatformSpec = z.infer<typeof PlatformSpec>;

const Vec3 = z.tuple([z.number(), z.number(), z.number()]);

/** A full system = one experiment candidate. */
export const SystemSpec = z.object({
  name: z.string(),
  description: z.string().optional(),
  sensors: z.array(z.object({
    id: z.string(),
    sensor: z.string(), // SensorSpec id
    mount: z.discriminatedUnion('type', [
      // fixed install: position (m) and orientation (roll, pitch, yaw in deg) in the world frame
      z.object({ type: z.literal('fixed'), position: Vec3, rpy_deg: Vec3, structure: z.string().optional() }),
      // on a platform (mobile unit), at a link with an offset
      z.object({ type: z.literal('platform'), unit: z.string(), link: z.string().default('tool0'), position: Vec3.default([0, 0, 0]), rpy_deg: Vec3.default([0, 0, 0]) }),
    ]),
    settings: z.record(z.string(), z.any()).default({}),
  })),
  units: z.array(z.object({
    id: z.string(),
    platforms: z.array(z.string()), // stack, e.g. [amr id, arm id]
    dock: Vec3,
  })).default([]),
  fiducials: z.array(z.object({ fiducial: z.string(), positions: z.array(z.object({ position: Vec3, normal: Vec3 })) })).default([]),
  structures: z.array(z.object({ id: z.string(), name: z.string(), qty: z.number().int().positive(), price: Price, model_asset: z.string().optional() })).default([]),
  output: z.object({ target_spacing_m: z.number().positive().default(0.004) }).default({ target_spacing_m: 0.004 }),
});
export type SystemSpec = z.infer<typeof SystemSpec>;

export const MAX_PERCEPTION_SENSORS = 20;
