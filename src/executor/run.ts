/**
 * EXECUTOR: the single bridge between the truth side (scene, measurements) and the pipeline
 * side (pose estimates, fusion, output). It moves only sensor-frame Scans and ESTIMATED poses
 * into the pipeline. True poses and truth labels go only into the run log for the post-run
 * scorer (py/score).
 */
import type { TriMesh } from '../common/stl.js';
import type { SystemSpec, SensorSpec } from '../hw/schema.js';
import type { Catalog } from '../hw/validate.js';
import { TruthScene, LABEL_OBJECT } from '../truth/scene.js';
import { measure } from '../truth/measure.js';
import { generateRays, rangeSigma } from '../common/sensors.js';
import { poseFromXYZRPY, perturbAbout, type Pose } from '../common/pose.js';
import { Rng } from '../common/rng.js';
import { scanToPoints } from '../common/scan.js';
import { PointFusion } from '../pipeline/fusion.js';
import { HangarCrop } from '../pipeline/crop.js';
import { buildHangarBVH } from '../pipeline/hangarMap.js';

const D2R = Math.PI / 180;

export interface RunOptions {
  seed: number;
  /** fixed-sensor integration time per sensor (s) */
  dwell_s: number;
  /** fixed sensor calibration (target resection) 1-sigma: translation m, rotation deg */
  fixedCalib: { t_m: number; r_deg: number };
  log?: (msg: string) => void;
}

export interface RunResult {
  fusion: PointFusion;
  crop: HangarCrop;
  simTime_s: number;
  log: Record<string, any>;
}

export function runSystem(hangar: TriMesh, object: TriMesh, sys: SystemSpec, cat: Catalog, opt: RunOptions): RunResult {
  const say = opt.log ?? (() => {});
  const rng = new Rng(opt.seed);
  const truth = new TruthScene(hangar, object); // TRUTH: object mesh lives only here
  const hangarBVH = buildHangarBVH(hangar); // PIPELINE: hangar map only
  const fusion = new PointFusion(sys.output.target_spacing_m);
  const crop = new HangarCrop(hangarBVH, hangar);
  const log: Record<string, any> = { system: sys.name, seed: opt.seed, sensors: [] as any[], truth: { poses: [] as any[] } };
  let simTime = 0;

  for (const inst of sys.sensors) {
    if (inst.mount.type !== 'fixed') continue;
    const spec = cat.sensors.get(inst.sensor) as SensorSpec;
    const [x, y, z] = inst.mount.position;
    const [r, p, yw] = inst.mount.rpy_deg;
    const truePose: Pose = poseFromXYZRPY(x, y, z, r * D2R, p * D2R, yw * D2R);
    // Pose estimate a real installation has: surveyed mount + target resection, with error.
    const c = opt.fixedCalib;
    const estPose = perturbAbout(
      truePose,
      [rng.gauss(c.r_deg * D2R), rng.gauss(c.r_deg * D2R), rng.gauss(c.r_deg * D2R)],
      [rng.gauss(c.t_m), rng.gauss(c.t_m), rng.gauss(c.t_m)],
    );
    const t0 = performance.now();
    const rays = generateRays(spec, { dwell_s: opt.dwell_s, ...(inst.settings as any) }, rng.fork(1));
    const { scan, truthLabels } = measure(truth, spec, inst.id, truePose, rays, 0, rng.fork(2));
    // ---- pipeline side from here: scan + estimated pose only ----
    const pts = scanToPoints(scan, estPose);
    const sig = new Float32Array(pts.length / 3);
    const keep = new Float32Array(pts.length);
    let m = 0, j = 0;
    for (let i = 0; i < scan.count; i++) {
      const rr = scan.ranges[i];
      if (Number.isNaN(rr)) continue;
      const s = rangeSigma(spec, rr);
      const px = pts[j * 3], py = pts[j * 3 + 1], pz = pts[j * 3 + 2];
      j++;
      if (!crop.keep(px, py, pz, s)) continue;
      keep[m * 3] = px;
      keep[m * 3 + 1] = py;
      keep[m * 3 + 2] = pz;
      sig[m++] = s;
    }
    fusion.insert(keep.subarray(0, m * 3), sig.subarray(0, m));
    let objHits = 0;
    for (let i = 0; i < truthLabels.length; i++) if (truthLabels[i] === LABEL_OBJECT) objHits++;
    simTime = Math.max(simTime, rays.duration_s);
    say(`${inst.id}: ${rays.count} rays, ${j} returns, ${m} kept after hangar crop, ${((performance.now() - t0) / 1000).toFixed(1)} s wall`);
    log.sensors.push({ id: inst.id, product: spec.id, rays: rays.count, returns: j, kept: m, est_pose: { R: [...estPose.R], t: [...estPose.t] } });
    log.truth.poses.push({ id: inst.id, R: [...truePose.R], t: [...truePose.t], object_hits: objHits }); // scorer only
  }
  log.sim_time_s = simTime;
  return { fusion, crop, simTime_s: simTime, log };
}
