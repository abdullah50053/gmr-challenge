/**
 * EXECUTOR: full autonomous mission with fixed sensors and mobile precision units.
 *
 * Timeline:
 *  1. Fixed perimeter lidars and each unit's mast lidar scan (search + coarse map).
 *  2. The pipeline detects the object, builds the occupancy map and the surfel model.
 *  3. Each unit repeatedly asks the NBV planner for views, drives (A* over known-free floor),
 *     raises the lift, moves the arm, and captures with the Zivid while the back-facing pose
 *     camera reads fiducials. The pipeline solves PnP for the capture pose and fuses the points.
 *  4. Stop when no reachable view adds coverage (or the time budget ends).
 *
 * Truth/pipeline boundary: true robot poses live here and in truth/; the pipeline only gets
 * Scans, fiducial pixel observations, surveyed target positions and its own pose estimates.
 */
import type { TriMesh } from '../common/stl.js';
import type { SystemSpec, SensorSpec } from '../hw/schema.js';
import type { Catalog } from '../hw/validate.js';
import { TruthScene, LABEL_OBJECT } from '../truth/scene.js';
import { measure } from '../truth/measure.js';
import { observeTargets, observeTlsTargets } from '../truth/fiducialObs.js';
import { checkUnit, checkDrone, type CollisionEvent } from '../truth/collision.js';
import { Fleet, setDroneRotorRadius } from '../truth/fleet.js';
import { generateRays, rangeSigma } from '../common/sensors.js';
import { poseFromXYZRPY, perturb, perturbAbout, compose, invert, lookAlong, transformPoint, type Pose } from '../common/pose.js';
import { Rng } from '../common/rng.js';
import type { Scan } from '../common/scan.js';
import { hangarTargetLayout, cameraModel, type Target } from '../common/fiducials.js';
import { PointFusion, qualityClass } from '../pipeline/fusion.js';
import { HangarCrop } from '../pipeline/crop.js';
import { buildHangarBVH } from '../pipeline/hangarMap.js';
import { OccupancyGrid } from '../pipeline/occupancy.js';
import { SurfelMap } from '../pipeline/surfels.js';
import { detectObjects, type ROI } from '../pipeline/detect.js';
import { NavGrid, pathLength } from '../pipeline/nav.js';
import { ViewPlanner, type PlannedView } from '../pipeline/planner.js';
import { solvePnP } from '../pipeline/pnp.js';
import { floorCorrection } from '../pipeline/floorPlane.js';
import { scanToPoints } from '../common/scan.js';
import { MIR_UR10E_UNIT, shoulderZRange, armMoveTime } from '../hw/unitModel.js';
import { DronePlacer, droneGeometry } from '../pipeline/dronePlacer.js';
import { TlsPlanner, type TlsSetup } from '../pipeline/tlsPlanner.js';
import { registerTargets } from '../pipeline/targetReg.js';
import { CrawlerPlacer, JACKAL_PTU_GEOMETRY, JACKAL_MAST_GEOMETRY, JACKAL_MAST_EXT_GEOMETRY } from '../pipeline/crawlerPlacer.js';

const D2R = Math.PI / 180;
/** debug switches: environment variables under Node, absent in the browser */
const ENV: Record<string, string | undefined> = (globalThis as any).process?.env ?? {};

/** Live events for viewers (the web app); all positions are TRUE world positions, for display only. */
export type MissionEvent =
  | { type: 'fixed'; id: string; product: string; t: number[]; R: number[] }
  | { type: 'units'; units: { id: string; kind: 'ground' | 'drone' | 'tls' | 'crawler'; dock: number[]; sensors: string[]; upOnly?: boolean; mast?: boolean; ext?: boolean }[] }
  | { type: 'tlsscan'; unit: string; t0: number; t1: number; pos: number[]; win: { azMin: number; azMax: number; elMin: number; elMax: number }; step: number; ok: boolean; points: number }
  | { type: 'roi'; min: number[]; max: number[] }
  | { type: 'points'; t: number; xyz: Float32Array; precise: boolean }
  | { type: 'move'; unit: string; t0: number; t1: number; path: number[][] }
  | { type: 'capture'; unit: string; t: number; sensorT: number[]; sensorR: number[]; base: number[]; head: number; ok: boolean; product: string; stroke: number }
  | { type: 'swap'; unit: string; t: number }
  | { type: 'charge'; unit: string; t0: number; t1: number }
  | { type: 'collision'; ev: CollisionEvent }
  | { type: 'progress'; simT: number; captures: number; fused: number; wall: number };

export interface MissionOptions {
  seed: number;
  fixedDwell_s: number;
  maxSimTime_s: number;
  maxWall_s: number;
  viewsPerRound: number;
  zividDecimate: number;
  targetLayout: Parameters<typeof hangarTargetLayout>[0];
  log?: (m: string) => void;
  onEvent?: (e: MissionEvent) => void;
  /** points per preview sample: one in N kept points is sent to onEvent */
  previewEvery?: { precise: number; coarse: number };
  /** diminishing-returns stop: end the mission when the precise points added over the trailing
   *  window are below this fraction of all precise points so far (0 = never) */
  stopRate?: number;
  stopWindow_s?: number;
}

interface UnitState {
  id: string;
  kind: 'ground' | 'drone' | 'tls' | 'crawler';
  /** tls: planned setups not yet executed */
  queue: TlsSetup[];
  /** drone: estimated body position, flight seconds used on the current battery, battery swaps */
  body: [number, number, number];
  airUsed: number;
  swaps: number;
  /** drone: off its station */
  airborne?: boolean;
  dock: [number, number, number];
  zivid: { inst: string; spec: SensorSpec };
  poseCam: { inst: string; spec: SensorSpec } | null;
  lidar: { inst: string; spec: SensorSpec } | null;
  trueBase: [number, number, number];
  estBase: [number, number, number];
  stroke: number;
  sensorEst: [number, number, number];
  clock: number;
  done: boolean;
  idleRounds: number;
  extrinsicTrue: Pose; // pose camera in the Zivid frame
  extrinsicCal: Pose; // calibrated estimate of it (hand-eye calibration error)
  armErr: Pose; // per-unit residual kinematic calibration error
  captures: number;
  pnpFails: number;
  traj: any[];
  /** drone top-gimbal head (second scanner + pose camera), if fitted */
  top: Head | null;
  /** drone with only an upper-port head */
  upOnly?: boolean;
  /** crawler: horizontal extension of the head on its mast (m) */
  ext?: number;
  /** crawler: second body pose camera, in the first camera's frame (true / calibrated) */
  rigTrue?: Pose;
  rigCal?: Pose;
  /** ground units: runtime on one charge under the unit's mean load, charge time, last charge end */
  battS: number;
  chargeS: number;
  chargedAt: number;
  charges: number;
  loadW: number;
  /** consecutive rounds spent waiting for another robot */
  waitStreak: number;
}

interface Head {
  zivid: { inst: string; spec: SensorSpec };
  poseCam: { inst: string; spec: SensorSpec } | null;
  extrinsicTrue: Pose;
  extrinsicCal: Pose;
  /** second pose camera rigidly mounted relative to the first (true / calibrated) */
  rigTrue?: Pose;
  rigCal?: Pose;
}

export function runMission(hangar: TriMesh, object: TriMesh, sys: SystemSpec, cat: Catalog, opt: MissionOptions) {
  const say = opt.log ?? (() => {});
  const emitOut = opt.onEvent ?? (() => {});
  // every drive and flight is also recorded for robot-to-robot collision checks (truth side)
  const emit = (e: MissionEvent) => {
    emitOut(e);
    if (e.type === 'move') {
      const mu = units.find((x) => x.id === e.unit);
      if (mu) for (const c of fleet.move(mu.id, mu.kind, e.t0, e.t1, e.path)) { collisions.push(c); emitOut({ type: 'collision', ev: c }); }
    }
  };
  const pv = opt.previewEvery ?? { precise: 40, coarse: 6 };
  /** drone body position when landed on its battery-swap station (0.3 m deck + 0.45 m landing gear) */
  function stationTop(u: { dock: [number, number, number] }): [number, number, number] {
    return [u.dock[0], u.dock[1], u.dock[2] + 0.75];
  }
  const wall0 = performance.now();
  const rng = new Rng(opt.seed);
  const truth = new TruthScene(hangar, object); // TRUTH
  const truthTargets = [
    { name: 'object', bvh: truth.object! },
    { name: 'hangar', bvh: truth.hangar },
  ];
  // ---------------- pipeline state ----------------
  const hangarBVH = buildHangarBVH(hangar);
  const crop = new HangarCrop(hangarBVH, hangar);
  const fusion = new PointFusion(sys.output.target_spacing_m);
  const occ = new OccupancyGrid(0.15);
  const surf = new SurfelMap(0.1);
  const lidarPts: number[] = []; // object-candidate lidar points for detection
  const g = MIR_UR10E_UNIT;
  const collisions: CollisionEvent[] = [];
  const stats: { lidarPts: number; precisePts: number; captures: number; fleetWaits?: number } = { lidarPts: 0, precisePts: 0, captures: 0 };
  const log: Record<string, any> = { system: sys.name, seed: opt.seed, units: [] as any[], fixed: [] as any[], truth: { note: 'true poses for scoring/visualisation only' } };

  // fiducials: true positions (truth) and the SURVEYED positions the pipeline uses
  const targetsTrue = hangarTargetLayout(opt.targetLayout);
  const srng = rng.fork(99);
  const survey = new Map<number, Target>(targetsTrue.map((t) => [t.id, { ...t, center: [t.center[0] + srng.gauss(0.0005), t.center[1] + srng.gauss(0.0005), t.center[2] + srng.gauss(0.0005)] as [number, number, number] }]));

  // ---------- shared measurement -> pipeline path ----------
  let roiGate: { min: number[]; max: number[] } | null = null;
  function ingest(scan: Scan, spec: SensorSpec, estPose: Pose, poseSigmaT: number, poseSigmaR: number, opts: { precise: boolean; occStride: number; t: number; noFloorFix?: boolean; previewEvery?: number }) {
    let floorInfo: any = null;
    if (opts.precise && !opts.noFloorFix) {
      const fc = floorCorrection(scanToPoints(scan, estPose));
      if (fc) {
        estPose = fc.pose(estPose);
        floorInfo = { n: fc.n, rms_mm: +fc.rmsMm.toFixed(2) };
      }
    }
    const o: [number, number, number] = [estPose.t[0], estPose.t[1], estPose.t[2]];
    const R = estPose.R;
    const keepBuf = new Float32Array(scan.count * 3);
    const sigBuf = new Float32Array(scan.count);
    let nk = 0;
    const n = scan.count;
    for (let i = 0; i < n; i++) {
      const r = scan.ranges[i];
      const dx = scan.dirs[i * 3], dy = scan.dirs[i * 3 + 1], dz = scan.dirs[i * 3 + 2];
      const wx = R[0] * dx + R[1] * dy + R[2] * dz, wy = R[3] * dx + R[4] * dy + R[5] * dz, wz = R[6] * dx + R[7] * dy + R[8] * dz;
      if (Number.isNaN(r)) {
        // no return: free space over a conservative distance (all surfaces are matte per the brief)
        if (i % opts.occStride === 0) {
          // an area scanner sees every matte surface inside its working range, so a missing
          // pixel means empty space out to max range; a lidar is trusted out to 40% of its range
          let L = spec.pattern.type === 'pinhole' ? spec.range_m.max : Math.min(spec.range_m.max * 0.4, 15);
          // A downward ray with no return that would meet the KNOWN floor plane at grazing
          // incidence: the floor itself was too oblique to return, and anything standing in the
          // way (matte surfaces, per the brief) would have. Free space extends to just short of the floor.
          if (wz < -1e-3) {
            const tf = -o[2] / wz;
            if (tf < spec.range_m.max && -wz < Math.cos((spec.noise.max_incidence_deg - 12) * D2R)) L = Math.max(L, tf - 0.4);
          }
          occ.integrateRay(o[0], o[1], o[2], o[0] + wx * L, o[1] + wy * L, o[2] + wz * L, false);
        }
        continue;
      }
      const px = o[0] + wx * r, py = o[1] + wy * r, pz = o[2] + wz * r;
      if (i % opts.occStride === 0) occ.integrateRay(o[0], o[1], o[2], px, py, pz, true);
      const s = Math.hypot(rangeSigma(spec, r), poseSigmaT + poseSigmaR * r);
      if (opts.precise) {
        // tight floor removal after floor-plane registration; elsewhere the plain hangar crop
        if (pz < (floorInfo ? 0.003 : 0.006)) continue;
        if (roiGate && (px < roiGate.min[0] || py < roiGate.min[1] || pz > roiGate.max[2] || px > roiGate.max[0] || py > roiGate.max[1])) continue;
      }
      if (!crop.keep(px, py, pz, s > 0.005 ? s * 1.5 : s)) continue;
      keepBuf[nk * 3] = px;
      keepBuf[nk * 3 + 1] = py;
      keepBuf[nk * 3 + 2] = pz;
      sigBuf[nk++] = s;
    }
    const xyz = keepBuf.subarray(0, nk * 3);
    const sg = sigBuf.subarray(0, nk);
    if (opt.onEvent) {
      const every = opts.previewEvery ?? (opts.precise ? pv.precise : pv.coarse);
      const m = Math.floor(xyz.length / 3 / every);
      if (m > 0) {
        const pr = new Float32Array(m * 3);
        for (let i = 0; i < m; i++) pr.set(xyz.subarray(i * every * 3, i * every * 3 + 3), i * 3);
        emit({ type: 'points', t: opts.t, xyz: pr, precise: opts.precise });
      }
    }
    const improved = new Uint8Array(sg.length);
    fusion.insert(xyz, sg, improved);
    const perSurfel = new Map<number, number>();
    for (let i = 0; i < sg.length; i++) {
      const precise = opts.precise && sg[i] <= 0.002 && improved[i] === 1;
      if (xyz[i * 3 + 2] < 0.02) continue; // floor band: not a planning target
      const id = surf.add(xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2], o[0], o[1], o[2], precise);
      if (opts.precise) perSurfel.set(id, (perSurfel.get(id) ?? 0) + 1);
      else if (sg[i] > 0.005) lidarPts.push(xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]);
    }

    if (opts.precise) {
      stats.precisePts += sg.length;
      let nNew = 0;
      for (let i = 0; i < improved.length; i++) nNew += improved[i];
      gainLog.push([opts.t, nNew]);
      gainTotal += nNew;
    }
    else stats.lidarPts += sg.length;
    lastFloor = floorInfo;
    return sg.length;
  }
  let lastFloor: any = null;
  // precise points added over time (for the diminishing-returns stop)
  const gainLog: [number, number][] = [];
  let gainTotal = 0;

  // ---------------- 1. fixed sensors ----------------
  for (const inst of sys.sensors) {
    if (inst.mount.type !== 'fixed') continue;
    const spec = cat.sensors.get(inst.sensor)!;
    const [x, y, z] = inst.mount.position;
    const [r, p, yw] = inst.mount.rpy_deg;
    const truePose = poseFromXYZRPY(x, y, z, r * D2R, p * D2R, yw * D2R);
    const estPose = perturbAbout(truePose, [rng.gauss(0.005 * D2R), rng.gauss(0.005 * D2R), rng.gauss(0.005 * D2R)], [rng.gauss(0.001), rng.gauss(0.001), rng.gauss(0.001)]);
    const rays = generateRays(spec, { dwell_s: opt.fixedDwell_s }, rng.fork(1));
    const { scan } = measure(truth, spec, inst.id, truePose, rays, 0, rng.fork(2));
    const kept = ingest(scan, spec, estPose, 0.001, 0.005 * D2R, { precise: false, occStride: 2, t: 0 });
    log.fixed.push({ id: inst.id, product: spec.id, rays: rays.count, kept, pose: { R: [...truePose.R], t: [...truePose.t] } });
    emit({ type: 'fixed', id: inst.id, product: spec.id, t: [...truePose.t], R: [...truePose.R] });
  }

  // the drone airframe sets its geometry (rotor span) and battery: DJI M350 RTK or M400
  const dronePlat = sys.units.flatMap((u) => u.platforms).find((p) => cat.platforms.get(p)?.type === 'drone') ?? 'dji_m350';
  const DG = droneGeometry(dronePlat);
  setDroneRotorRadius(DG.rotorR);
  // ---------------- units ----------------
  const units: UnitState[] = sys.units.map((u, ui) => {
    const mine = sys.sensors.filter((s) => s.mount.type === 'platform' && s.mount.unit === u.id);
    const kind: UnitState['kind'] = u.platforms.some((p) => cat.platforms.get(p)?.type === 'drone') ? 'drone' : mine.some((m) => cat.sensors.get(m.sensor)?.category === 'tls') ? 'tls' : u.platforms.some((p) => cat.platforms.get(p)?.type === 'pan_tilt') ? 'crawler' : 'ground';
    const find = (link: string) => {
      const s = mine.find((m) => m.mount.type === 'platform' && m.mount.link === link);
      return s ? { inst: s.id, spec: cat.sensors.get(s.sensor)! } : null;
    };
    // a drone's scanner hangs under it ('gimbal') or, on an up-looking drone, sits on the upper port only
    const upOnly = kind === 'drone' && !find('gimbal') && !!find('gimbal_top');
    const scanLink = kind === 'drone' ? (upOnly ? 'gimbal_top' : 'gimbal') : kind === 'tls' ? 'lift_top' : kind === 'crawler' ? 'ptu' : 'tool0';
    const zivid = find(scanLink);
    if (!zivid) throw new Error(`unit ${u.id} has no scanner on ${scanLink}`);
    const ext = lookAlong([-0.08, 0, 0.07], [-1, 0, -1.2]);
    const ur = rng.fork(7 + ui);
    const calErr = (e: Pose) => perturb(e, [ur.gauss(0.01 * D2R), ur.gauss(0.01 * D2R), ur.gauss(0.01 * D2R)], [ur.gauss(0.0001), ur.gauss(0.0001), ur.gauss(0.0001)]);
    // battery: pack energy / (platform draw + mean draw of everything it powers + on-robot PC)
    let packWh = 0, loadW = kind === 'drone' ? 0 : 40, chargeS = 0, battS = Infinity;
    for (const pid of u.platforms) {
      const pw = cat.platforms.get(pid)?.power as any;
      if (!pw) continue;
      if (pw.type === 'battery') { packWh += pw.battery_wh ?? (pw.watts * pw.runtime_min) / 60; loadW += pw.watts; chargeS = Math.max(chargeS, pw.charge_min * 60); }
      else loadW += pw.avg_watts ?? pw.watts;
    }
    for (const m of mine) {
      const pw = cat.sensors.get(m.sensor)?.power as any;
      if (!pw) continue;
      if (pw.type === 'battery') { battS = Math.min(battS, pw.runtime_min * 60); chargeS = Math.max(chargeS, pw.charge_min * 60); }
      else loadW += pw.avg_watts ?? pw.watts;
    }
    if (packWh > 0) battS = Math.min(battS, (packWh / loadW) * 3600);
    if (kind === 'drone') { battS = Infinity; loadW = 0; } // the drone keeps its own flight-time budget (executeDroneView)
    const topZ = kind === 'drone' ? find('gimbal_top') : null;
    const top: Head | null = topZ ? { zivid: topZ, poseCam: find('gimbal_top_back'), extrinsicTrue: ext, extrinsicCal: calErr(ext) } : null;
    return {
      id: u.id,
      kind,
      queue: [],
      body: [u.dock[0], u.dock[1], u.dock[2] + 1.5],
      airUsed: 0,
      swaps: 0,
      dock: u.dock,
      zivid,
      poseCam: find(kind === 'drone' ? (upOnly ? 'gimbal_top_back' : 'gimbal_back') : kind === 'crawler' ? 'body_front' : 'tool0_back'),
      upOnly,
      lidar: find(kind === 'drone' ? 'body' : 'mast_top'),
      trueBase: [u.dock[0], u.dock[1], u.dock[2]],
      estBase: [u.dock[0], u.dock[1], u.dock[2]],
      stroke: 0,
      sensorEst: [u.dock[0], u.dock[1], 1.9],
      clock: opt.fixedDwell_s,
      done: false,
      idleRounds: 0,
      extrinsicTrue: kind === 'crawler' ? JACKAL_PTU_GEOMETRY.camMount : ext,
      extrinsicCal: perturb(kind === 'crawler' ? JACKAL_PTU_GEOMETRY.camMount : ext, [ur.gauss(0.01 * D2R), ur.gauss(0.01 * D2R), ur.gauss(0.01 * D2R)], [ur.gauss(0.0001), ur.gauss(0.0001), ur.gauss(0.0001)]),
      armErr: perturb(poseFromXYZRPY(0, 0, 0), [ur.gauss(0.01 * D2R), ur.gauss(0.01 * D2R), ur.gauss(0.01 * D2R)], [ur.gauss(0.0003), ur.gauss(0.0003), ur.gauss(0.0003)]),
      captures: 0,
      pnpFails: 0,
      traj: [],
      top,
      battS,
      chargeS,
      chargedAt: 0,
      charges: 0,
      loadW,
      waitStreak: 0,
      ...(kind === 'crawler' && find('body_left') ? (() => {
        const rig = compose(invert(JACKAL_PTU_GEOMETRY.camMount), JACKAL_PTU_GEOMETRY.camMount2);
        // the two-camera rig is calibrated at the dock against hundreds of surveyed wall targets 10-45 m
        // away (rotation to ~0.002 deg); a 0.01 deg error would bias poses by ~5 mm through the far targets
        return { rigTrue: rig, rigCal: perturb(rig, [ur.gauss(0.002 * D2R), ur.gauss(0.002 * D2R), ur.gauss(0.002 * D2R)], [ur.gauss(0.0001), ur.gauss(0.0001), ur.gauss(0.0001)]) };
      })() : {}),
    };
  });

  /** The robot body occupies space, so that space is free (the robot knows its own footprint). */
  function carveFootprint(x: number, y: number) {
    const r = g.radius + 0.1;
    for (let z = 0.16; z <= g.stowedHeight + 0.1; z += occ.res)
      for (let dx = -r; dx <= r; dx += occ.res * 0.5)
        for (let dy = -r; dy <= r; dy += occ.res * 0.5) {
          if (dx * dx + dy * dy > r * r) continue;
          const i = occ.ix(x + dx), j = occ.iy(y + dy), k = occ.iz(z);
          if (!occ.inside(i, j, k)) continue;
          const c = occ.idx(i, j, k);
          occ.hits[c] = 0;
          occ.miss[c] = Math.max(occ.miss[c], 10);
        }
  }

  /** The drone station's pad and the airspace just above it are a known clear zone. */
  function carvePad(x: number, y: number, z0: number) {
    for (let z = z0 + 0.2; z <= z0 + 3.2; z += occ.res * 0.5)
      for (let dx = -1.4; dx <= 1.4; dx += occ.res * 0.5)
        for (let dy = -1.4; dy <= 1.4; dy += occ.res * 0.5) {
          const i = occ.ix(x + dx), j = occ.iy(y + dy), k = occ.iz(z);
          if (!occ.inside(i, j, k)) continue;
          const c = occ.idx(i, j, k);
          occ.hits[c] = 0;
          occ.miss[c] = Math.max(occ.miss[c], 10);
        }
  }

  function mastLidarScan(u: UnitState, dwell: number) {
    if (!u.lidar || u.kind !== 'ground') return;
    const mastZ = g.deckZ + g.liftBaseZ + u.stroke + 0.25;
    const tb = u.trueBase, eb = u.estBase;
    const truePose = poseFromXYZRPY(tb[0], tb[1], mastZ, Math.PI, 0, tb[2]); // mounted inverted: looks down/around
    const estPose = poseFromXYZRPY(eb[0], eb[1], mastZ, Math.PI, 0, eb[2]);
    const rays = generateRays(u.lidar.spec, { dwell_s: dwell }, rng.fork(11));
    const { scan } = measure(truth, u.lidar.spec, u.lidar.inst, truePose, rays, u.clock, rng.fork(12));
    ingest(scan, u.lidar.spec, estPose, 0.015, 0.2 * D2R, { precise: false, occStride: 2, t: u.clock });
  }

  let fleetConflict = false, permanentConflict = false;
  const fleet = new Fleet((id) => units.find((x) => x.id === id)?.clock ?? 0);
  for (const u of units) fleet.start(u.id, u.kind, u.kind === 'drone' ? stationTop(u) : [u.dock[0], u.dock[1], 0], u.clock);
  emit({ type: 'units', units: units.map((u) => ({ id: u.id, kind: u.kind, dock: [...u.dock], upOnly: u.upOnly, mast: u.kind === 'crawler' && sys.units.find((x) => x.id === u.id)!.platforms.some((p) => cat.platforms.get(p)?.type === 'rail'), ext: u.kind === 'crawler' && sys.units.find((x) => x.id === u.id)!.platforms.filter((p) => cat.platforms.get(p)?.type === 'rail').length >= 2, sensors: sys.sensors.filter((x) => x.mount.type === 'platform' && x.mount.unit === u.id).map((x) => x.sensor) })) });
  for (const u of units) {
    if (u.kind === 'drone') {
      carvePad(u.dock[0], u.dock[1], u.dock[2]);
      continue;
    }
    carveFootprint(u.dock[0], u.dock[1]);
    mastLidarScan(u, 1.0);
  }

  // ---------------- 2. detection ----------------
  const rois: ROI[] = detectObjects(new Float32Array(lidarPts));
  // one object: merge every sizeable component within 3 m of the largest (a big aircraft splits
  // into fuselage, stabilisers, gear...). Thin high parts (a fin) may not be detected at all, so
  // the gate does not cap height: precise captures are aimed at the object anyway.
  if (rois[0]) {
    const min = [...rois[0].min] as [number, number, number], max = [...rois[0].max] as [number, number, number];
    for (let changed = true; changed; ) {
      changed = false;
      for (const r of rois) {
        if (r.points < Math.max(15, rois[0].points * 0.002)) continue;
        const gap = Math.max(r.min[0] - max[0], min[0] - r.max[0], r.min[1] - max[1], min[1] - r.max[1], 0);
        if (gap > 3) continue;
        for (let a = 0; a < 3; a++) {
          if (r.min[a] < min[a]) { min[a] = r.min[a]; changed = true; }
          if (r.max[a] > max[a]) { max[a] = r.max[a]; changed = true; }
        }
      }
    }
    rois[0] = { ...rois[0], min, max };
    roiGate = { min: min.map((v) => v - 1.5), max: [max[0] + 1.5, max[1] + 1.5, 19.5] };
  }
  log.rois = rois.slice(0, 5);
  if (rois[0]) emit({ type: 'roi', min: [...rois[0].min], max: [...rois[0].max] });
  say(`detection: ${rois.length} ROI(s); largest ${rois[0] ? `${rois[0].points} pts, ${rois[0].min.map((v) => v.toFixed(1))} .. ${rois[0].max.map((v) => v.toFixed(1))}` : 'none'}`);
  const nav = new NavGrid(occ, g.radius, 0.2, g.stowedHeight);
  if (rois[0]) {
    nav.knownBox = { min: [rois[0].min[0] - 0.5, rois[0].min[1] - 0.5], max: [rois[0].max[0] + 0.5, rois[0].max[1] + 0.5] };
    nav.rebuild();
  }
  if (ENV.DEBUG_NAV) {
    for (const u of units) {
      const tr = [-3, -1.5, 0, 1.5, 3].map((dx) => [-3, -1.5, 0, 1.5, 3].map((dy) => (nav.traversable(u.dock[0] + dx, u.dock[1] + dy) ? '#' : '.')).join('')).join('|');
      const p = nav.path([u.dock[0], u.dock[1]], [0, 0]);
      if (u === units[0]) {
        const rows: string[] = [];
        for (let y = 35; y >= -35; y -= 2) {
          let r = '';
          for (let x = -39.5; x <= 39.5; x += 1) {
            const k1 = occ.iz(0.5), st = occ.state(occ.ix(x), occ.iy(y), k1);
            r += nav.traversable(x, y) ? '#' : st === 0 ? '?' : st === 2 ? 'X' : '.';
          }
          rows.push(r);
        }
        say('trav map (# traversable, . free-but-near-obstacle/unknown column, ? unknown@0.5m, X occ@0.5m):\n' + rows.join('\n'));
      }
      if (u === units[0]) for (const [x, y] of [[0, 0], [-5, 3], [10, -8]]) {
        const col: string[] = [];
        for (let k = 0; k <= 13; k++) { const c = occ.idx(occ.ix(x), occ.iy(y), k); col.push(`${occ.hits[c]}/${occ.miss[c]}`); }
        say(`column (${x},${y}) hits/miss k0..13: ${col.join(' ')}`);
      }
      say(`nav debug ${u.id} dock ${u.dock} trav5x5 ${tr} path-to-centre ${p ? p.length + ' wps' : 'NONE'}`);
    }
  }
  const zSpec = units.find((u) => u.kind !== 'tls' && u.kind !== 'crawler')?.zivid.spec;
  if (!units.length || !zSpec || zSpec.pattern.type !== 'pinhole') {
    return finish();
  }
  const optics = (spec: SensorSpec, standoffFrac = 0.45) => {
    if (spec.pattern.type !== 'pinhole') throw new Error('scanner must be a pinhole (area) sensor');
    return {
      standoff: spec.range_m.min + (spec.range_m.max - spec.range_m.min) * standoffFrac,
      rMin: spec.range_m.min,
      rMax: spec.range_m.max,
      hfovDeg: spec.pattern.h_fov_deg,
      vfovDeg: spec.pattern.v_fov_deg,
      maxIncidenceDeg: Math.min(70, spec.noise.max_incidence_deg),
      captureS: spec.pattern.capture_s,
    };
  };
  const poseInfo = (u: UnitState) => (u.poseCam ? { cam: cameraModel(4096, 3000, 98), extrinsic: u.extrinsicCal, targets: [...survey.values()] } : null);
  const groundUnit = units.find((u) => u.kind === 'ground') ?? units.find((u) => u.kind !== 'tls' && u.kind !== 'crawler');
  const droneUnit = units.find((u) => u.kind === 'drone');
  const baseCfg = { coverCells: 250, maxLooks: 3, seeds: 500, minGain: 2, headClearance: 0.2, minPredTargets: 6, frontierWeight: 0.15 };
  const planner = new ViewPlanner(occ, surf, nav, g, optics((groundUnit ?? units[0]).zivid.spec), { ...baseCfg, maxSensorZ: 3.2 }, poseInfo(groundUnit ?? units[0]));
  // frontier search box: the detected object, not the (height-uncapped) gate
  const roiBox = rois[0] ? { min: rois[0].min.map((v) => v - 1), max: rois[0].max.map((v) => v + 1) } : null;
  if (roiBox) planner.roi = roiBox;
  // routing (flight legs, cruise height) is shared; view placement depends on each drone's heads
  const dronePlacer = new DronePlacer(occ, DG, !!droneUnit?.top);
  if (rois[0]) dronePlacer.cruiseZ = Math.min(DG.maxBodyZ, rois[0].max[2] + 2.5);
  const dronePlanners = new Map<string, ViewPlanner>();
  for (const d of units.filter((x) => x.kind === 'drone')) {
    const pl = new DronePlacer(occ, DG, !!d.top || !!d.upOnly, !d.upOnly);
    pl.cruiseZ = dronePlacer.cruiseZ;
    dronePlanners.set(d.id, new ViewPlanner(occ, surf, nav, g, optics(d.zivid.spec, 0.7), { ...baseCfg, maxSensorZ: 17.5, minSensorZ: 0.8, headClearance: 0.3 }, poseInfo(d), pl));
  }
  const dronePlanner = droneUnit ? dronePlanners.get(droneUnit.id)! : null;
  // underbody crawler: its own low navigation grid, views at the PTU height looking up
  const crawlerUnit = units.find((u) => u.kind === 'crawler');
  // a crawler whose PTU rides a vertical axis (platform type 'rail') gets the mast geometry
  // (two rails: the second is a horizontal axis on the mast carriage that slides the head forward)
  const nRails = crawlerUnit ? sys.units.find((x) => x.id === crawlerUnit.id)!.platforms.filter((p) => cat.platforms.get(p)?.type === 'rail').length : 0;
  const CG = nRails >= 2 ? JACKAL_MAST_EXT_GEOMETRY : nRails === 1 ? JACKAL_MAST_GEOMETRY : JACKAL_PTU_GEOMETRY;
  const mastZs = CG.mastX > 0 ? [CG.zMin, (CG.zMin + CG.zMax) / 2, CG.zMax] : null;
  const cnav = crawlerUnit ? new NavGrid(occ, CG.radius, 0.12, CG.stowedHeight, true) : null;
  if (cnav && nav.knownBox) { cnav.knownBox = nav.knownBox; cnav.rebuild(); }
  const crawlerPlacer = crawlerUnit && cnav ? new CrawlerPlacer(occ, cnav, CG, cameraModel(4096, 3000, 98), [...survey.values()], !!crawlerUnit.rigTrue) : null;
  const crawlerPlanner = crawlerUnit && crawlerPlacer
    ? new ViewPlanner(occ, surf, cnav!, g, optics(crawlerUnit.zivid.spec), { ...baseCfg, maxSensorZ: CG.zMax + 0.01, minSensorZ: CG.zMin - 0.01, fixedSensorZ: CG.sensorZ, sensorZs: mastZs ?? undefined, seedMaxNz: -0.3, headClearance: 0.1, minPredTargets: 0, frontierWeight: 0 }, null, crawlerPlacer)
    : null;
  if (roiBox) for (const dp of dronePlanners.values()) dp.roi = { min: roiBox.min, max: [roiBox.max[0], roiBox.max[1], roiBox.max[2] + 2] };
  if (ENV.DEBUG_NAV && droneUnit) {
    // airspace knowledge along the corridor pad -> ROI
    for (const z of [2, 3, 4.5, 6, 8, 9, 10, 12]) {
      let line = '';
      for (let t = 0; t <= 1.0001; t += 0.05) {
        const x = droneUnit.dock[0] + ((rois[0]?.min[0] ?? 0) - droneUnit.dock[0]) * t, y = droneUnit.dock[1] + ((rois[0]?.min[1] ?? 0) - droneUnit.dock[1]) * t;
        const st = occ.state(occ.ix(x), occ.iy(y), occ.iz(z));
        line += dronePlacer.legFree([x, y, z], [x, y, z]) ? '#' : st === 0 ? '?' : st === 2 ? 'X' : '.';
      }
      say(`air z=${z}: ${line}`);
    }
  }
  // stop-and-go laser scanners: bulk coverage of everything visible from the floor
  const tlsUnit = units.find((u) => u.kind === 'tls');
  let tlsPlanner: TlsPlanner | null = null;
  const tlsHeadZ = (stroke: number) => g.deckZ + g.liftBaseZ + stroke + 0.3;
  if (tlsUnit && tlsUnit.zivid.spec.pattern.type === 'spherical_grid') {
    const ts = tlsUnit.zivid.spec, tp = ts.pattern as Extract<SensorSpec['pattern'], { type: 'spherical_grid' }>;
    const strokes = [g.liftStroke, 0.05];
    tlsPlanner = new TlsPlanner(occ, surf, nav, { rMin: ts.range_m.min, rPrecise: Number(ENV.TLS_RANGE ?? 16), maxIncidenceDeg: 65, steps: tp.step_options_deg, pointsPerS: tp.points_per_s, overheadS: 25, spacing: 0.0032, heads: strokes.map(tlsHeadZ), driveSpeed: g.speed }, (id) => planner.covered(id));
    tlsPlanner.strokes = strokes;
    if (roiBox) tlsPlanner.roi = roiBox;
  }
  const plannerFor = (u: UnitState) => (u.kind === 'drone' ? dronePlanners.get(u.id)! : u.kind === 'crawler' ? crawlerPlanner! : planner);
  // drones work the high surfaces the ground units cannot reach; ground units everything else
  const HIGH_Z = 2.6;
  const highRegion = (_x: number, _y: number, z: number) => z > HIGH_Z;

  // region partition: split the ROI along its longer horizontal axis, one slab per ground unit
  const roi = rois[0];
  if (roi) {
    const ax = roi.max[0] - roi.min[0] >= roi.max[1] - roi.min[1] ? 0 : 1;
    units.sort((a, b) => a.dock[ax] - b.dock[ax]);
  }
  const ground = units.filter((u) => u.kind === 'ground');
  const regions: (((x: number, y: number, z: number) => boolean) | undefined)[] = units.map((u) => {
    if (u.kind === 'drone') return highRegion;
    if (u.kind === 'tls' || u.kind === 'crawler') return undefined;
    const i = ground.indexOf(u);
    if (!roi) return undefined;
    const ax = roi.max[0] - roi.min[0] >= roi.max[1] - roi.min[1] ? 0 : 1;
    const lo = roi.min[ax] + ((roi.max[ax] - roi.min[ax]) * i) / ground.length - 0.3;
    const hi = roi.min[ax] + ((roi.max[ax] - roi.min[ax]) * (i + 1)) / ground.length + 0.3;
    return (x: number, y: number) => {
      const v = ax === 0 ? x : y;
      return v >= lo && v <= hi;
    };
  });

  const pc = units.find((x) => x.poseCam)?.poseCam?.spec.pattern;
  const cam = pc ? (pc.type === 'pinhole' ? cameraModel(pc.width_px, pc.height_px, pc.h_fov_deg) : cameraModel(4096, 3000, 98)) : null;
  const reserved = new Set<number>();
  const stopRate = opt.stopRate ?? Number(ENV.STOP_RATE ?? 0.03);
  const stopWin = opt.stopWindow_s ?? 600;

  // the laser scanners plan first, so the arm and drone units leave their surfaces to them
  const tlsPlan = (u: UnitState) => {
    if (!tlsPlanner) return;
    const from: [number, number] = [u.estBase[0], u.estBase[1]];
    u.queue = tlsPlanner.plan(from, 6, reserved, rng.fork(900 + rounds), Number(ENV.TLS_MINGAIN ?? 250));
    if (ENV.DEBUG_TLS) say(`  ${u.id}: planned ${u.queue.length} TLS setups, gains ${u.queue.map((q) => q.gain.toFixed(0)).join(' ')}`);
  };
  // ---------------- 3. mission loop ----------------
  let rounds = 0;
  for (const u of units) if (u.kind === 'tls') tlsPlan(u);
  while (units.some((u) => !u.done)) {
    if ((performance.now() - wall0) / 1000 > opt.maxWall_s) {
      say('wall-time budget reached');
      break;
    }
    const u = units.filter((x) => !x.done).sort((a, b) => a.clock - b.clock)[0];
    if (stopRate > 0 && u.clock > stopWin * 1.5 && gainTotal > 0) {
      let recent = 0;
      for (const [t, n] of gainLog) if (t > u.clock - stopWin && t <= u.clock) recent += n;
      if (recent < stopRate * gainTotal) {
        say(`diminishing returns at t=${(u.clock / 60).toFixed(1)} min: ${recent} new precise points in the last ${stopWin / 60} min (${((recent / gainTotal) * 100).toFixed(1)}% of ${gainTotal}); mission complete`);
        log.stop = { t: u.clock, recent, total: gainTotal };
        for (const x of units) x.done = true;
        break;
      }
    }
    if (u.clock > opt.maxSimTime_s) {
      u.done = true;
      continue;
    }
    nav.rebuild();
    const ui = units.indexOf(u);
    if (u.kind === 'tls') {
      rounds++;
      if (!u.queue.length) tlsPlan(u);
      if (!u.queue.length) {
        u.done = true;
        continue;
      }
      // nearest queued setup next
      u.queue.sort((a, b) => Math.hypot(a.pos[0] - u.estBase[0], a.pos[1] - u.estBase[1]) - Math.hypot(b.pos[0] - u.estBase[0], b.pos[1] - u.estBase[1]));
      const s = u.queue.shift()!;
      if (!clearOfFleet(u, [s.pos[0], s.pos[1], 0], 300)) {
        // another robot is in the way: try this setup again later
        s.tries = (s.tries ?? 0) + 1;
        if (s.tries < 6) u.queue.push(s);
        else for (const id of s.predicted) reserved.delete(id);
        u.clock += 20;
        continue;
      }
      if (!groundBattery(u, [s.pos[0], s.pos[1]])) continue;
      fleetConflict = false;
      const tlsOk = executeTlsSetup(u, s);
      if (!tlsOk && fleetConflict) {
        // another robot is on the way or at the spot: retry this setup later
        s.tries = (s.tries ?? 0) + 1;
        if (s.tries < 6) u.queue.push(s);
        else for (const id of s.predicted) reserved.delete(id);
        u.clock += 20;
      } else if (!tlsOk) {
        for (const id of s.predicted) reserved.delete(id);
        u.idleRounds++;
        if (u.idleRounds > 6) u.done = true;
      } else u.idleRounds = 0;
      continue;
    }
    if (u.kind === 'crawler') {
      cnav!.rebuild();
      crawlerPlacer!.stamp++;
    }
    const pl = plannerFor(u);
    const views = pl.plan({ base: u.kind === 'drone' ? u.body : u.estBase, sensor: u.sensorEst, stroke: u.stroke }, opt.viewsPerRound, regions[ui], rng.fork(100 + rounds), reserved);
    rounds++;
    if (ENV.DEBUG_NAV) say(`round ${rounds} ${u.id} t=${u.clock.toFixed(0)} views ${views.length} region ${regions[ui] ? 'own' : 'any'} uncovered ${pl.uncovered(regions[ui]).length} dbg ${JSON.stringify(pl.dbg)}`);
    pl.dbg = { place: 0, targets: 0, ok: 0 };
    if (!views.length) {
      // The crawler only works in space other robots have already mapped as free (under a car body, a tank, a
      // wing). Early in the mission none is mapped yet: wait at the dock (charging) and look again, rather than
      // retiring before the underside is reachable. It gives up after 45 min of nothing, or once every other unit
      // has finished and no new free space can appear.
      if (u.kind === 'crawler' && u.idleRounds < 45 && units.some((x) => x !== u && !x.done && x.kind !== 'drone')) {
        if (Math.hypot(u.estBase[0] - u.dock[0], u.estBase[1] - u.dock[1]) < 0.5) u.chargedAt = u.clock + 60;
        u.idleRounds++;
        u.clock += 60;
        continue;
      }
      // nothing left in my region: help anywhere once, then stop
      if (regions[ui] && u.idleRounds === 0) regions[ui] = u.kind === 'drone' ? (_x: number, _y: number, z: number) => z > 1.2 : undefined;
      else u.done = true;
      u.idleRounds++;
      if (u.done && u.kind === 'drone' && u.airborne) returnAndLand(u); // finished: land now, out of everyone's way
      continue;
    }
    let executed = 0, conflicts = 0;
    for (const v of views) {
      if ((performance.now() - wall0) / 1000 > opt.maxWall_s) break;
      permanentConflict = false;
      if (!clearOfFleet(u, v.base)) {
        // a finished robot parked there for good: give the view up; otherwise wait for the robot to move
        // (after ~5 min of waiting a unit gives the view up too, so two robots never wait on each other forever)
        if (permanentConflict || u.waitStreak >= 15) { if (v.seed >= 0) surf.looks[v.seed] = Math.max(surf.looks[v.seed], 3); }
        else conflicts++;
        continue;
      }
      if (u.kind !== 'drone' && !groundBattery(u, [v.base[0], v.base[1]])) break;
      fleetConflict = false;
      if (u.kind === 'drone' ? executeDroneView(u, v) : u.kind === 'crawler' ? executeCrawlerView(u, v) : executeView(u, v)) executed++;
      else if (fleetConflict) conflicts++;
    }
    if (!executed && conflicts > 0) {
      // the views left are blocked by another robot for now: wait for it to move on
      u.waitStreak++;
      if (u.kind === 'drone') holdHigh(u);
      u.clock += 20;
      stats.fleetWaits = (stats.fleetWaits ?? 0) + 1;
    } else if (!executed && (u.kind === 'drone' || u.kind === 'crawler') && u.idleRounds < 45 && units.some((x) => x !== u && !x.done && x.kind !== 'drone' && x.kind !== 'crawler')) {
      // no route to any planned view yet (early on, the airspace or the space under the object is not mapped):
      // wait a minute at the dock while the other robots map, then plan again, instead of retiring
      if (u.kind === 'drone' ? !u.airborne : Math.hypot(u.estBase[0] - u.dock[0], u.estBase[1] - u.dock[1]) < 0.5) u.chargedAt = u.clock + 60;
      u.idleRounds++;
      u.clock += 60;
    } else if (!executed) {
      u.waitStreak = 0;
      u.idleRounds++;
      if (u.idleRounds > 3) u.done = true;
      if (u.done && u.kind === 'drone' && u.airborne) returnAndLand(u);
    } else {
      u.idleRounds = 0;
      u.waitStreak = 0;
    }
  }
  if (ENV.DEBUG_DOWN) say(`down-facing seed stats ground ${JSON.stringify(planner.dbgDown)} drone ${JSON.stringify(dronePlanner?.dbgDown)}`);
  return finish();

  // ---------------------------------------------------------------------------
  function executeView(u: UnitState, v: PlannedView): boolean {
    const dr = driveTo(u, v.base);
    if (dr === 'nopath') {
      surf.looks[v.seed] = Math.max(surf.looks[v.seed], 3);
      return false;
    }
    if (dr === 'blocked' || dr === 'conflict') return false;
    return armCapture(u, v);
  }

  /** Drive a ground unit to a base pose: A* path, collision checks, mast-lidar re-scans every 4 m. */
  function driveTo(u: UnitState, target: [number, number, number], stay = 120): 'ok' | 'nopath' | 'blocked' | 'conflict' {
    const v = { base: target };
    const moved = Math.hypot(v.base[0] - u.estBase[0], v.base[1] - u.estBase[1]) > 0.05;
    if (moved) {
      const path = nav.path([u.estBase[0], u.estBase[1]], [v.base[0], v.base[1]]);
      if (!path) {
        if (ENV.DEBUG_NAV) say(`  ${u.id}: no path ${u.estBase.map((x) => x.toFixed(1))} -> ${v.base.map((x) => x.toFixed(1))} (goal trav ${nav.traversable(v.base[0], v.base[1])})`);
        return 'nopath';
      }
      const L = pathLength(path);
      if (fleetBlocks(u, path.map((q) => [q[0], q[1], 0]), L / g.speed, stay)) return 'conflict';
      // drive; every 4 m the mast lidar re-scans and the remaining path is re-checked
      const stowZ = shoulderZRange(g)[0];
      let blockedAt = -1;
      for (let s = 0; s <= L; s += 0.4) {
        const p = pointAlong(path, s);
        const ev = checkUnit({ unit: u.id, base: [p[0], p[1], v.base[2]], footprint: g.footprint, liftTopZ: stowZ, shoulder: [p[0], p[1], stowZ], sensor: [p[0], p[1], stowZ + 0.35] }, u.clock + s / g.speed, truthTargets);
        if (ev.length) { collisions.push(...ev); for (const e of ev) emit({ type: "collision", ev: e }); }
        if (s > 0 && Math.abs((s % 4) - 0) < 0.2) {
          u.trueBase = [p[0], p[1], v.base[2]];
          u.estBase = [p[0], p[1], v.base[2]];
          mastLidarScan(u, 0.2);
          let ok = true;
          for (let s2 = s + 0.4; s2 <= Math.min(L, s + 6); s2 += 0.4) {
            const q = pointAlong(path, s2);
            if (!nav.columnClear(q[0], q[1])) ok = false;
          }
          if (!ok) {
            blockedAt = s;
            break;
          }
        }
      }
      if (blockedAt >= 0) {
        // stop where we are; the next planning round sees the new obstacle
        const p = pointAlong(path, blockedAt);
        const part: number[][] = [];
        for (let s2 = 0; s2 < blockedAt; s2 += 0.5) { const q = pointAlong(path, s2); part.push([q[0], q[1], 0]); }
        part.push([p[0], p[1], 0]);
        emit({ type: 'move', unit: u.id, t0: u.clock, t1: u.clock + blockedAt / g.speed, path: part });
        u.clock += blockedAt / g.speed + 2;
        u.estBase = [p[0], p[1], v.base[2]];
        u.trueBase = [p[0] + rng.gauss(0.015), p[1] + rng.gauss(0.015), v.base[2]];
        nav.rebuild();
        return 'blocked';
      }
      emit({ type: 'move', unit: u.id, t0: u.clock, t1: u.clock + L / g.speed, path: path.map((q) => [q[0], q[1], 0]) });
      u.clock += L / g.speed + 3; // drive + settle
      u.estBase = [v.base[0], v.base[1], v.base[2]];
      // where the robot really is: localisation error at the stop
      u.trueBase = [v.base[0] + rng.gauss(0.015), v.base[1] + rng.gauss(0.015), v.base[2] + rng.gauss(0.2 * D2R)];
      u.traj.push({ t: u.clock, base: u.trueBase, est: u.estBase, path });
      carveFootprint(u.estBase[0], u.estBase[1]);
      mastLidarScan(u, 0.5);
    }
    return 'ok';
  }

  function armCapture(u: UnitState, v: PlannedView): boolean {
    // lift + arm
    const liftT = Math.abs(v.stroke - u.stroke) / g.liftSpeed;
    u.stroke = v.stroke;
    const sp = v.sensorPose.t;
    const armT = armMoveTime(Math.hypot(sp[0] - u.sensorEst[0], sp[1] - u.sensorEst[1], sp[2] - u.sensorEst[2]), 1.0);
    u.clock += Math.max(liftT, armT);
    // commanded sensor pose relative to the (estimated) base; the true pose follows the true base
    const estBaseP = poseFromXYZRPY(u.estBase[0], u.estBase[1], 0, 0, 0, u.estBase[2]);
    const trueBaseP = poseFromXYZRPY(u.trueBase[0], u.trueBase[1], 0, 0, 0, u.trueBase[2]);
    const rel = compose(invert(estBaseP), v.sensorPose);
    const trueSensor = compose(compose(trueBaseP, u.armErr), rel);
    const odomSensor = v.sensorPose;
    const ev = checkUnit({ unit: u.id, base: u.trueBase, footprint: g.footprint, liftTopZ: v.shoulder[2], shoulder: [trueSensor.t[0] - (sp[0] - v.shoulder[0]), trueSensor.t[1] - (sp[1] - v.shoulder[1]), v.shoulder[2]], sensor: [trueSensor.t[0], trueSensor.t[1], trueSensor.t[2]] }, u.clock, truthTargets);
    if (ev.length) { collisions.push(...ev); for (const e of ev) emit({ type: "collision", ev: e }); }
    return doCapture(u, v, trueSensor, odomSensor, trueSensor, { zivid: u.zivid, poseCam: u.poseCam, extrinsicTrue: u.extrinsicTrue, extrinsicCal: u.extrinsicCal });
  }

  // ---------------------------------------------------------------------------
  /** Crawler: drive under the object on the low nav grid, point the PTU, capture; the scanner pose
   *  is the body pose from the body camera (wall targets) composed with the commanded PTU pose. */
  function executeCrawlerView(u: UnitState, v: PlannedView): boolean {
    const target = v.base;
    const d = Math.hypot(target[0] - u.estBase[0], target[1] - u.estBase[1]);
    let moved = false;
    if (d > 0.05) {
      const path = cnav!.path([u.estBase[0], u.estBase[1]], [target[0], target[1]]);
      if (!path) {
        if (v.seed >= 0) surf.looks[v.seed] = Math.max(surf.looks[v.seed], 3);
        return false;
      }
      const L = pathLength(path);
      if (fleetBlocks(u, path.map((q) => [q[0], q[1], 0]), L / CG.speed, 120)) return false;
      const fp = { length: 0.508, width: 0.43, height: 0.25 };
      if (CG.mastX > 0) { u.clock += (CG.zMax - CG.zMin - u.stroke + (u.ext ?? 0)) / CG.mastSpeed; u.ext = 0; } // retract, stow at the top
      moved = true;
      for (let s = 0; s <= L; s += 0.3) {
        const p = pointAlong(path, s);
        // the mast sticks out ahead along the direction of travel
        const q = pointAlong(path, Math.min(L, s + 0.15)), q0 = pointAlong(path, Math.max(0, s - 0.15));
        const hy = Math.hypot(q[0] - q0[0], q[1] - q0[1]) > 1e-3 ? Math.atan2(q[1] - q0[1], q[0] - q0[0]) : target[2];
        const mx = p[0] + CG.mastX * Math.cos(hy), my = p[1] + CG.mastX * Math.sin(hy);
        const ev = checkUnit({ unit: u.id, base: [p[0], p[1], target[2]], footprint: fp, liftTopZ: 0.25, shoulder: CG.mastX > 0 ? [mx, my, 0.1] : [p[0], p[1], 0.3], sensor: CG.mastX > 0 ? [mx, my, CG.stowedHeight - 0.08] : [p[0], p[1], CG.stowedHeight - 0.08] }, u.clock + s / CG.speed, truthTargets);
        if (ev.length) { collisions.push(...ev); for (const e of ev) emit({ type: 'collision', ev: e }); }
      }
      emit({ type: 'move', unit: u.id, t0: u.clock, t1: u.clock + L / CG.speed, path: path.map((q) => [q[0], q[1], 0]) });
      u.clock += L / CG.speed + CG.settleS;
      u.estBase = [target[0], target[1], target[2]];
      // odometry + IMU between stops: a few cm and ~1 deg off at the stop (the camera fixes the pose)
      u.trueBase = [target[0] + rng.gauss(0.03), target[1] + rng.gauss(0.03), target[2] + rng.gauss(1 * D2R)];
      u.traj.push({ t: u.clock, base: u.trueBase, est: u.estBase, path });
    } else if (Math.abs(target[2] - u.estBase[2]) > 1e-3) {
      // turn in place to the heading the pose camera needs
      u.clock += Math.abs(target[2] - u.estBase[2]) / 1.0 + 1;
      u.trueBase = [u.trueBase[0], u.trueBase[1], u.trueBase[2] + (target[2] - u.estBase[2]) + rng.gauss(0.5 * D2R)];
      u.estBase = [u.estBase[0], u.estBase[1], target[2]];
    }
    u.clock += CG.ptuS;
    if (CG.mastX > 0) {
      // head down (or up) the mast to the view height; it was stowed at the top for the drive
      const from = moved ? CG.zMax - CG.zMin : u.stroke;
      u.clock += (Math.abs(v.stroke - from) + Math.abs((v.ext ?? 0) - (u.ext ?? 0))) / CG.mastSpeed;
      u.stroke = v.stroke;
      u.ext = v.ext ?? 0;
    }
    const tb = u.trueBase, eb = u.estBase;
    const trueBody = poseFromXYZRPY(tb[0], tb[1], 0, rng.gauss(0.1 * D2R), rng.gauss(0.1 * D2R), tb[2]);
    const estBody = poseFromXYZRPY(eb[0], eb[1], 0, 0, 0, eb[2]);
    // commanded scanner pose in the body frame (PTU angles); the real one carries the residual PTU calibration error
    const rel = compose(invert(estBody), v.sensorPose);
    const ptuErr = perturb(poseFromXYZRPY(0, 0, 0), [rng.gauss(0.02 * D2R), rng.gauss(0.02 * D2R), rng.gauss(0.02 * D2R)], [rng.gauss(0.0002), rng.gauss(0.0002), rng.gauss(0.0002)]);
    const trueSensor = compose(compose(trueBody, rel), ptuErr);
    // mast (or PTU post) from its foot to the head, as a capsule
    const hz = trueSensor.t[2];
    const rail: [number, number] = [tb[0] + (CG.mastX > 0 ? CG.railX : 0) * Math.cos(tb[2]), tb[1] + (CG.mastX > 0 ? CG.railX : 0) * Math.sin(tb[2])];
    // body box + horizontal arm (rail at head height -> head); with a mast also the vertical rail as a column
    const ev = checkUnit({ unit: u.id, base: tb, footprint: { length: 0.508, width: 0.43, height: 0.25 }, liftTopZ: 0.25, shoulder: CG.mastX > 0 ? [rail[0], rail[1], hz] : [tb[0], tb[1], 0.3], sensor: [trueSensor.t[0], trueSensor.t[1], hz] }, u.clock, truthTargets);
    if (CG.mastX > 0) ev.push(...checkUnit({ unit: u.id, base: [rail[0], rail[1], tb[2]], footprint: { length: 0.04, width: 0.1, height: 0.02 }, liftTopZ: 0.02, shoulder: [rail[0], rail[1], 0.1], sensor: [rail[0], rail[1], CG.stowedHeight] }, u.clock, truthTargets).filter((e) => e.part !== 'amr_body').map((e) => ({ ...e, part: 'mast' })));
    if (ev.length) { collisions.push(...ev); for (const e of ev) emit({ type: 'collision', ev: e }); }
    // pose camera on the body: express its mount in the scanner frame for this capture
    const extrinsicTrue = compose(invert(trueSensor), compose(trueBody, u.extrinsicTrue));
    const extrinsicCal = compose(invert(rel), u.extrinsicCal);
    return doCapture(u, v, trueSensor, v.sensorPose, trueSensor, { zivid: u.zivid, poseCam: u.poseCam, extrinsicTrue, extrinsicCal, rigTrue: u.rigTrue, rigCal: u.rigCal });
  }

  // ---------------------------------------------------------------------------
  /** TLS: drive, raise the lift, measure the targets for the pose, sweep the window, fuse. */
  function executeTlsSetup(u: UnitState, st: TlsSetup): boolean {
    const yaw = u.estBase[2];
    const dr = driveTo(u, [st.pos[0], st.pos[1], yaw], 300);
    if (dr !== 'ok') return false;
    const spec = u.zivid.spec;
    const liftT = Math.abs(st.stroke - u.stroke) / g.liftSpeed;
    u.stroke = st.stroke;
    u.clock += liftT;
    const headZ = tlsHeadZ(st.stroke);
    const tb = u.trueBase, eb = u.estBase;
    // the scanner's own frame: levelled by its dual-axis compensator, azimuth zero = world +X as
    // commanded from the base heading estimate (the true heading differs by the AMR's yaw error)
    const truePose = poseFromXYZRPY(tb[0], tb[1], headZ + rng.gauss(0.003), rng.gauss(0.01 * D2R), rng.gauss(0.01 * D2R), tb[2] - eb[2] + rng.gauss(0.05 * D2R));
    const est0 = poseFromXYZRPY(eb[0], eb[1], headZ, 0, 0, 0);
    const ev = checkUnit({ unit: u.id, base: u.trueBase, footprint: g.footprint, liftTopZ: headZ - 0.2, shoulder: [tb[0], tb[1], headZ - 0.2], sensor: [tb[0], tb[1], headZ] }, u.clock, truthTargets);
    if (ev.length) { collisions.push(...ev); for (const e of ev) emit({ type: 'collision', ev: e }); }
    // the sweep is simulated in azimuth chunks (<= ~12 M rays each) to bound memory; one scan in reality
    const t0 = u.clock;
    const obs = observeTlsTargets(truth, truePose, targetsTrue, -60, 25, rng.fork(700 + stats.captures));
    const reg = registerTargets(obs, survey, est0);
    const ok = !!reg && reg.rmsMm < 3;
    const w = st.win, stepR = st.step * D2R;
    const elMid = ((w.elMin + w.elMax) / 2) * D2R;
    const estRays = (((w.azMax - w.azMin) * D2R * Math.max(Math.cos(elMid), 0.2)) / stepR) * (((w.elMax - w.elMin) * D2R) / stepR);
    const chunks = Math.max(1, Math.ceil(estRays / 12e6));
    let rayCount = 0, sweepS = 0, added = 0;
    const ang = spec.noise.angular_sigma_deg * D2R;
    for (let c = 0; c < chunks; c++) {
      const a0 = w.azMin + ((w.azMax - w.azMin) * c) / chunks, a1 = w.azMin + ((w.azMax - w.azMin) * (c + 1)) / chunks;
      const rays = generateRays(spec, { step_deg: st.step, az_min_deg: a0, az_max_deg: a1, el_min_deg: w.elMin, el_max_deg: w.elMax }, rng.fork(500 + stats.captures * 16 + c));
      rayCount += rays.count;
      sweepS += rays.duration_s;
      const { scan } = measure(truth, spec, u.zivid.inst, truePose, rays, u.clock, rng.fork(600 + stats.captures * 16 + c));
      if (ok) added += ingest(scan, spec, reg!.pose, reg!.sigmaT + 0.0002, reg!.sigmaR + ang, { precise: true, occStride: 37, t: u.clock + 25 + sweepS, noFloorFix: true, previewEvery: 400 });
    }
    const rays = { count: rayCount };
    const scanS = 25 + sweepS; // settle + level + target pass + start/stop, then the sweep
    u.clock += scanS;
    if (ok) for (const id of st.predicted) surf.looks[id]++;
    else u.pnpFails++;
    for (const id of st.predicted) reserved.delete(id);
    u.captures++;
    stats.captures++;
    const errProbe = (() => {
      if (!reg) return null;
      const a = transformPoint(reg.pose, 8, 0, 0), b = transformPoint(truePose, 8, 0, 0);
      return +(Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) * 1000).toFixed(2);
    })();
    u.traj.push({ t: u.clock, capture: true, tls: true, sensor_true: { R: [...truePose.R], t: [...truePose.t] }, stroke: st.stroke, win: st.win, step: st.step, rays: rays.count, gain: st.gain, added, reg: reg ? { n: reg.n, rms_mm: +reg.rmsMm.toFixed(2) } : null, pnp: reg ? true : null, pose_err_mm: errProbe ?? 99 });
    emit({ type: 'tlsscan', unit: u.id, t0, t1: u.clock, pos: [tb[0], tb[1], headZ], win: st.win, step: st.step, ok: !!reg, points: added });
    emit({ type: 'progress', simT: u.clock, captures: stats.captures, fused: fusion.size, wall: (performance.now() - wall0) / 1000 });
    if (ENV.DEBUG_TLS) say(`  ${u.id} TLS @(${st.pos.map((x) => x.toFixed(1))}) t=${(u.clock / 60).toFixed(1)} min step ${st.step} win az ${st.win.azMin.toFixed(0)}..${st.win.azMax.toFixed(0)} el ${st.win.elMin.toFixed(0)}..${st.win.elMax.toFixed(0)} rays ${(rays.count / 1e6).toFixed(1)}M scan ${scanS.toFixed(0)} s, targets ${obs.length} reg ${reg ? `${reg.n} rms ${reg.rmsMm.toFixed(2)} mm, err@8m ${errProbe} mm` : 'FAILED'}, kept ${added}, predicted ${st.predicted.length}, wall ${((performance.now() - wall0) / 1000).toFixed(0)} s`);
    return true;
  }

  // ---------------------------------------------------------------------------
  /** Fleet manager deconfliction, on commanded paths and estimated stops only: a unit may not stop (or
   *  hover) where it would overlap another of our robots' tracks or parked spots while it works there,
   *  nor drive or fly through one on the way. Each robot is the cylinder the collision check uses,
   *  plus a 0.3 m margin. */
  /** the actual planned path, once known: set `fleetConflict` so the caller waits instead of giving up */
  function fleetBlocks(u: UnitState, path: number[][], tMove: number, stay: number): boolean {
    const t1 = u.clock + tMove;
    const other = fleet.conflictWith(u.id, u.kind, u.clock, t1, path, t1 + stay);
    // waiting only helps if the robot in the way will move; one that has finished stays parked for good
    if (other !== null && !units.find((x) => x.id === other)?.done) fleetConflict = true;
    return other !== null;
  }
  function clearOfFleet(u: UnitState, goal: number[], stay = 120): boolean {
    const from = u.kind === 'drone' ? u.body : [u.estBase[0], u.estBase[1], 0];
    const to = u.kind === 'drone' ? goal : [goal[0], goal[1], 0];
    const speed = u.kind === 'drone' ? DG.speed : u.kind === 'crawler' ? CG.speed : g.speed;
    const L = Math.hypot(to[0] - from[0], to[1] - from[1], to[2] - from[2]);
    const t1 = u.clock + (1.3 * L) / speed;
    const other = fleet.conflictWith(u.id, u.kind, u.clock, t1, L > 0.05 ? [from, to] : [to], t1 + stay);
    if (other === null) return true;
    if (units.find((x) => x.id === other)?.done) permanentConflict = true;
    return false;
  }

  // ---------------------------------------------------------------------------
  /** Ground units (AMR, crawler, laser-scanner unit): if the next stop plus the drive home would eat
   *  into a 10 min reserve, drive back to the dock and charge. Runtime comes from the pack energy and
   *  the mean draw of the platform and everything it powers (configs/platforms, configs/sensors). */
  /** returns false if the unit retired (drove home with a long recharge ahead) */
  function groundBattery(u: UnitState, next: [number, number]): boolean {
    if (!isFinite(u.battS)) return true;
    const speed = u.kind === 'crawler' ? CG.speed : g.speed;
    const dNext = Math.hypot(next[0] - u.estBase[0], next[1] - u.estBase[1]);
    const dHome = Math.hypot(next[0] - u.dock[0], next[1] - u.dock[1]);
    const need = (1.4 * (dNext + dHome)) / speed + 120 + 600;
    if (u.clock - u.chargedAt + need <= u.battS) return true;
    const grid = u.kind === 'crawler' ? cnav! : nav;
    const path = grid.path([u.estBase[0], u.estBase[1]], [u.dock[0], u.dock[1]]) ?? [[u.estBase[0], u.estBase[1]], [u.dock[0], u.dock[1]]];
    const L = pathLength(path);
    emit({ type: 'move', unit: u.id, t0: u.clock, t1: u.clock + L / speed, path: path.map((q) => [q[0], q[1], 0]) });
    // object and hangar collision check along the drive home, as for every other drive
    const fp = u.kind === 'crawler' ? { length: 0.508, width: 0.43, height: 0.25 } : g.footprint;
    const topZ = u.kind === 'crawler' ? 0.25 : shoulderZRange(g)[0];
    for (let s = 0; s <= L; s += 0.4) {
      const p = pointAlong(path, s);
      const ev = checkUnit({ unit: u.id, base: [p[0], p[1], 0], footprint: fp, liftTopZ: topZ, shoulder: [p[0], p[1], topZ], sensor: [p[0], p[1], u.kind === 'crawler' ? CG.stowedHeight - 0.08 : topZ + 0.35] }, u.clock + s / speed, truthTargets);
      if (ev.length) { collisions.push(...ev); for (const e of ev) emit({ type: 'collision', ev: e }); }
    }
    u.clock += L / speed;
    const t0 = u.clock;
    if (u.chargeS > 3600) {
      // a recharge this long (Jackal: 4 h) outlasts any mission: the unit docks and its work ends
      emit({ type: 'charge', unit: u.id, t0, t1: t0 + u.chargeS });
      say(`  ${u.id}: battery low after ${((t0 - u.chargedAt) / 60).toFixed(0)} min (${u.loadW.toFixed(0)} W mean load); docked for the rest of the mission`);
      u.traj.push({ t: u.clock, charge: true, retired: true, base: [...u.dock], path });
      u.estBase = [u.dock[0], u.dock[1], u.dock[2]];
      u.trueBase = [u.dock[0] + rng.gauss(0.015), u.dock[1] + rng.gauss(0.015), u.dock[2] + rng.gauss(0.2 * D2R)];
      u.charges++;
      u.done = true;
      return false;
    }
    u.clock += u.chargeS;
    emit({ type: 'charge', unit: u.id, t0, t1: u.clock });
    say(`  ${u.id}: battery low after ${((t0 - u.chargedAt) / 60).toFixed(0)} min (${u.loadW.toFixed(0)} W mean load); charging ${(u.chargeS / 60).toFixed(0)} min at the dock`);
    u.traj.push({ t: u.clock, charge: true, base: [...u.dock], path });
    u.estBase = [u.dock[0], u.dock[1], u.dock[2]];
    u.trueBase = [u.dock[0] + rng.gauss(0.015), u.dock[1] + rng.gauss(0.015), u.dock[2] + rng.gauss(0.2 * D2R)];
    u.chargedAt = u.clock;
    u.charges++;
    return true;
  }

  // ---------------------------------------------------------------------------
  /** Drone: battery check, fly a clear route, hover, capture. */
  function executeDroneView(u: UnitState, v: PlannedView): boolean {
    const pad: [number, number, number] = [u.dock[0], u.dock[1], u.dock[2] + 1.5];
    const batt = (cat.platforms.get(dronePlat)?.power as any)?.runtime_min * 60 || 1680;
    const swapS = ((cat.platforms.get(dronePlat)?.power as any)?.swap_min ?? 3) * 60;
    let route = dronePlacer.route(u.body, v.base);
    if (!route) {
      if (ENV.DEBUG_NAV) say(`  ${u.id}: no route ${u.body.map((x) => x.toFixed(1))} -> ${v.base.map((x) => x.toFixed(1))}`);
      if (v.seed >= 0) surf.looks[v.seed] = Math.max(surf.looks[v.seed], 3);
      planner.markFrontierLooked(v.frontier);
      for (const dp of dronePlanners.values()) dp.markFrontierLooked(v.frontier);
      return false;
    }
    if (!u.airborne) takeoff(u);
    // battery: the view plus a flight home must fit, with a 2 min reserve
    const home = dronePlacer.route(v.base, pad);
    const need = dronePlacer.flightTime(route) + 3 + (home ? dronePlacer.flightTime(home) : 120) + 120;
    if (u.airUsed + need > batt) {
      returnAndLand(u);
      u.clock += swapS;
      u.airUsed = 0;
      u.swaps++;
      emit({ type: 'swap', unit: u.id, t: u.clock });
      u.traj.push({ t: u.clock, swap: true, body: stationTop(u) });
      takeoff(u);
      route = dronePlacer.route(u.body, v.base);
      if (!route) return false;
    }
    const tFly = dronePlacer.flightTime(route);
    if (fleetBlocks(u, route.map((q) => [...q]), tFly, 30)) return false;
    emit({ type: 'move', unit: u.id, t0: u.clock, t1: u.clock + tFly, path: route.map((q) => [...q]) });
    flyRoute(u, route);
    u.clock += tFly;
    u.airUsed += tFly;
    u.body = [v.base[0], v.base[1], v.base[2]];
    // hover: vision-positioning error ~5 cm, gimbal pointing error ~0.3 deg (PnP measures both)
    const hoverErr: [number, number, number] = [rng.gauss(0.05), rng.gauss(0.05), rng.gauss(0.03)];
    const trueSensor = perturbAbout(v.sensorPose, [rng.gauss(0.3 * D2R), rng.gauss(0.3 * D2R), rng.gauss(0.3 * D2R)], hoverErr);
    const bodyTrue: [number, number, number] = [v.base[0] + hoverErr[0], v.base[1] + hoverErr[1], v.base[2] + hoverErr[2]];
    const ev = checkDrone(u.id, bodyTrue, [trueSensor.t[0], trueSensor.t[1], trueSensor.t[2]], DG.rotorR, u.clock, truthTargets);
    if (ev.length) { collisions.push(...ev); for (const e of ev) emit({ type: "collision", ev: e }); }
    u.traj.push({ t: u.clock, body: bodyTrue, est: u.body, route });
    // residual motion between the (hardware-synchronised) pose-camera exposure and the Zivid
    // capture on a gimbal-stabilised hovering drone: modelled as 0.7 mm / 0.02 deg per capture
    const camInstant = perturbAbout(trueSensor, [rng.gauss(0.02 * D2R), rng.gauss(0.02 * D2R), rng.gauss(0.02 * D2R)], [rng.gauss(0.0007), rng.gauss(0.0007), rng.gauss(0.0007)]);
    const capT = 0.6;
    u.airUsed += capT + 1;
    const head: Head = v.head === 1 && u.top ? u.top : { zivid: u.zivid, poseCam: u.poseCam, extrinsicTrue: u.extrinsicTrue, extrinsicCal: u.extrinsicCal };
    return doCapture(u, v, trueSensor, v.sensorPose, camInstant, head);
  }

  /** a drone that must wait climbs to a 6 m holding height, above every ground robot */
  function holdHigh(u: UnitState) {
    if (!u.airborne || u.body[2] >= 5.9) return;
    const up: [number, number, number] = [u.body[0], u.body[1], 6];
    const r = dronePlacer.route(u.body, up);
    if (!r) return;
    const t = dronePlacer.flightTime(r);
    emit({ type: 'move', unit: u.id, t0: u.clock, t1: u.clock + t, path: r.map((q) => [...q]) });
    flyRoute(u, r);
    u.clock += t;
    u.airUsed += t;
    u.body = up;
  }

  /** vertical take-off from the swap station to the 1.5 m departure point */
  function takeoff(u: UnitState) {
    const st = stationTop(u), pad: [number, number, number] = [u.dock[0], u.dock[1], u.dock[2] + 1.5];
    const t = (pad[2] - st[2]) / 0.5 + 2; // spin-up + climb at 0.5 m/s
    emit({ type: 'move', unit: u.id, t0: u.clock, t1: u.clock + t, path: [st, pad] });
    u.clock += t;
    u.airUsed += t;
    u.body = [...pad];
    u.airborne = true;
    u.traj.push({ t: u.clock, takeoff: true, body: pad });
  }
  /** fly back over the station and land on it */
  function returnAndLand(u: UnitState) {
    const st = stationTop(u), pad: [number, number, number] = [u.dock[0], u.dock[1], u.dock[2] + 1.5];
    const blocked = (r: [number, number, number][] | null) => !!r && fleet.wouldConflict(u.id, 'drone', u.clock, u.clock + dronePlacer.flightTime(r), r.map((q) => [...q]), u.clock + dronePlacer.flightTime(r) + 30);
    let back = dronePlacer.route(u.body, pad);
    for (let tries = 0; blocked(back) && tries < 30; tries++) {
      // another robot is in the way: climb to a 6 m transit height, cross above the ground robots and
      // descend over the station; if that is blocked too, hover and try again
      const zT = Math.max(6, u.body[2]);
      const l1 = dronePlacer.route(u.body, [u.body[0], u.body[1], zT]), l2 = dronePlacer.route([u.body[0], u.body[1], zT], [pad[0], pad[1], zT]), l3 = dronePlacer.route([pad[0], pad[1], zT], pad);
      const high = l1 && l2 && l3 ? [...l1, ...l2.slice(1), ...l3.slice(1)] : null;
      if (high && !blocked(high)) { back = high; break; }
      u.clock += 20;
      u.airUsed += 20;
    }
    const tBack = back ? dronePlacer.flightTime(back) : 90;
    if (back) {
      emit({ type: 'move', unit: u.id, t0: u.clock, t1: u.clock + tBack, path: back.map((q) => [...q]) });
      flyRoute(u, back);
    }
    u.clock += tBack;
    const tLand = (pad[2] - st[2]) / 0.4 + 2;
    emit({ type: 'move', unit: u.id, t0: u.clock, t1: u.clock + tLand, path: [pad, st] });
    u.clock += tLand;
    u.body = [...pad];
    u.airborne = false;
    u.traj.push({ t: u.clock, landed: true, body: st });
  }

  function flyRoute(u: UnitState, route: [number, number, number][]) {
    let t = u.clock;
    for (let i = 1; i < route.length; i++) {
      const a = route[i - 1], b = route[i];
      const L = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
      const n = Math.max(1, Math.ceil(L / 0.4));
      for (let s = 0; s <= n; s++) {
        const p: [number, number, number] = [a[0] + ((b[0] - a[0]) * s) / n, a[1] + ((b[1] - a[1]) * s) / n, a[2] + ((b[2] - a[2]) * s) / n];
        const ev = checkDrone(u.id, p, null, DG.rotorR, t + (s / n) * (L / DG.speed), truthTargets);
        if (ev.length) { collisions.push(...ev); for (const e of ev) emit({ type: "collision", ev: e }); }
      }
      t += L / DG.speed;
    }
  }

  // ---------------------------------------------------------------------------
  function doCapture(u: UnitState, v: PlannedView, trueSensor: Pose, odomSensor: Pose, poseCamSensor: Pose, hd: Head): boolean {
    const sp = v.sensorPose.t;
    // capture: Zivid + pose camera at the same instant
    const rays = generateRays(hd.zivid.spec, { decimate: opt.zividDecimate }, rng.fork(200 + stats.captures));
    const { scan, truthLabels } = measure(truth, hd.zivid.spec, hd.zivid.inst, trueSensor, rays, u.clock, rng.fork(300 + stats.captures));
    let est = odomSensor, sT = 0.02, sR = 0.2 * D2R, pnpOk = false, pnpInfo: any = null;
    if (hd.poseCam && cam) {
      const camTrue = compose(poseCamSensor, hd.extrinsicTrue);
      const obs = observeTargets(truth, cam, camTrue, targetsTrue, 0.3, 12, 45, rng.fork(400 + stats.captures));
      if (hd.rigTrue) for (const o of observeTargets(truth, cam, compose(camTrue, hd.rigTrue), targetsTrue, 0.3, 12, 45, rng.fork(450 + stats.captures))) obs.push({ ...o, cam: 1 });
      const r = solvePnP(cam, survey, obs, compose(odomSensor, hd.extrinsicCal), 0.3, hd.rigCal ? [hd.rigCal] : []);
      // accept the PnP pose only if its geometry is strong: enough targets, a clean fit and a
      // predicted point error (translation + rotation lever arm at ~1.2 m) within budget
      const predErr = r ? Math.sqrt((r.cov[21] + r.cov[28] + r.cov[35]) / 3) + Math.sqrt((r.cov[0] + r.cov[7] + r.cov[14]) / 3) * 1.3 : Infinity;
      if (r && r.nTargets >= 6 && r.rmsPx < 0.8 && predErr < 0.0025) {
        est = compose(r.pose, invert(hd.extrinsicCal));
        sT = Math.sqrt((r.cov[21] + r.cov[28] + r.cov[35]) / 3) + 0.0002;
        sR = Math.sqrt((r.cov[0] + r.cov[7] + r.cov[14]) / 3) + 0.01 * D2R;
        pnpOk = true;
        pnpInfo = { n: r.nObs, targets: r.nTargets, rms: +r.rmsPx.toFixed(2) };
        if (ENV.DEBUG_PNP) {
          const a = transformPoint(r.pose, 0, 0, 0), b = transformPoint(camTrue, 0, 0, 0);
          const a1 = transformPoint(r.pose, 1, 0, 0), b1 = transformPoint(camTrue, 1, 0, 0);
          say(`  pnp ${u.id}: cam t err ${(Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) * 1000).toFixed(2)} mm, 1m-probe err ${(Math.hypot(a1[0] - b1[0], a1[1] - b1[1], a1[2] - b1[2]) * 1000).toFixed(2)} mm, predErr ${(predErr * 1000).toFixed(2)}, obs ${r.nObs} tg ${r.nTargets} iters ${(r as any).iters ?? '?'}`);
        }
      } else {
        u.pnpFails++;
        if (ENV.DEBUG_CRAWLER && u.kind === 'crawler') say(`  ${u.id} pnp reject: obs ${obs.length} ${r ? `tg ${r.nTargets} rms ${r.rmsPx.toFixed(2)} predErr ${(predErr * 1000).toFixed(2)} mm` : 'no solution'}`);
      }
    }
    u.clock += hd.zivid.spec.pattern.type === 'pinhole' ? hd.zivid.spec.pattern.capture_s : 0.6;
    let added = 0;
    if (pnpOk || !hd.poseCam) added = ingest(scan, hd.zivid.spec, est, sT, sR, { precise: true, occStride: 17, t: u.clock });
    else {
      // no trustworthy pose: use the capture only to update free space; do not retry the same surfels forever
      for (const id of v.predicted) surf.looks[id]++;
      lastFloor = null;
    }
    // every surfel this view was meant to see counts one look, whether or not it actually returned
    // points (occluded, too oblique...), so no surfel can trap the planner in endless retries
    if (pnpOk || !hd.poseCam) for (const id of v.predicted) surf.looks[id]++;
    planner.markFrontierLooked(v.frontier);
    for (const dp of dronePlanners.values()) dp.markFrontierLooked(v.frontier);
    for (const id of v.predicted) reserved.delete(id);
    if (ENV.DEBUG_CRAWLER && u.kind === 'crawler') say(`  ${u.id} crawler capture t=${(u.clock / 60).toFixed(1)} min pnp ${pnpOk ? JSON.stringify(pnpInfo) : 'FAILED'} added ${added} predicted ${v.predicted.length}`);
    u.sensorEst = [sp[0], sp[1], sp[2]];
    u.captures++;
    stats.captures++;
    emit({ type: 'capture', unit: u.id, t: u.clock, sensorT: [...trueSensor.t], sensorR: [...trueSensor.R], base: u.kind === 'drone' ? [...u.body] : [...u.trueBase], head: v.head ?? 0, ok: pnpOk || !hd.poseCam, product: hd.zivid.spec.id, stroke: v.stroke });
    if (stats.captures % 10 === 0) emit({ type: 'progress', simT: u.clock, captures: stats.captures, fused: fusion.size, wall: (performance.now() - wall0) / 1000 });
    let objHits = 0;
    for (let i = 0; i < truthLabels.length; i++) if (truthLabels[i] === LABEL_OBJECT) objHits++;
    // true pose error of the estimate at 1.1 m in front of the sensor (truth-side diagnostic for the log only)
    const estUsed = lastFloor ? floorCorrection(scanToPoints(scan, est))!.pose(est) : est;
    const probe = transformPoint(trueSensor, 1.1, 0, 0), probeEst = transformPoint(estUsed, 1.1, 0, 0);
    const poseErrMm = Math.hypot(probe[0] - probeEst[0], probe[1] - probeEst[1], probe[2] - probeEst[2]) * 1000;
    u.traj.push({ t: u.clock, capture: true, head: v.head ?? 0, sensor_true: { R: [...trueSensor.R], t: [...trueSensor.t] }, stroke: v.stroke, gain: v.gain, added, objHits, pnp: pnpOk ? pnpInfo : null, floor: lastFloor, pose_err_mm: +poseErrMm.toFixed(2) });
    if (stats.captures % 50 === 0) say(`  capture ${stats.captures}: t=${(u.clock / 60).toFixed(1)} min, fused ${fusion.size} pts, surfels ${surf.n}, wall ${((performance.now() - wall0) / 1000).toFixed(0)} s`);
    return true;
  }

  function finish() {
    const simTime = Math.max(opt.fixedDwell_s, ...units.map((u) => u.clock));
    // after the last capture: drones fly home and land on their stations (shown and collision-checked;
    // the scan is already complete, so this is not part of the time to full scan)
    for (const u of units) if (u.kind === 'drone' && u.airborne) returnAndLand(u);
    for (const c of fleet.finish()) { collisions.push(c); emitOut({ type: 'collision', ev: c }); }
    for (const u of units) {
      const caps = u.traj.filter((t) => t.capture);
      const errs = caps.filter((c) => c.pnp || !u.poseCam).map((c) => c.pose_err_mm).sort((a: number, b: number) => a - b);
      log.units.push({ id: u.id, kind: u.kind, swaps: u.swaps, charges: u.charges, runtime_min: isFinite(u.battS) ? +(u.battS / 60).toFixed(0) : null, mean_load_w: u.loadW || null, captures: u.captures, pnp_fails: u.pnpFails, clock_s: u.clock, pose_err_mm_median: errs[Math.floor(errs.length / 2)] ?? null, pose_err_mm_p90: errs[Math.floor(errs.length * 0.9)] ?? null, traj: u.traj });
    }
    log.collisions = collisions;
    log.sim_time_s = simTime;
    (log as Record<string, unknown>).route_reorder_saved_s = Math.round([planner, ...dronePlanners.values(), crawlerPlanner].reduce((s, p) => s + (p?.routeSaved_s ?? 0), 0));
    log.stats = { ...stats, fused: fusion.size, surfels: surf.n };
    // output filter: drop coarse lidar points where precise coverage exists
    const lidarClass = qualityClass(0.005);
    // drop a coarse (lidar) point if any precise surface lies within one surfel (10 cm) of it
    const r = surf.res;
    const filter = (x: number, y: number, z: number, q: number) => {
      if (q < lidarClass) return true;
      // a coarse point near any precise surface is noise there (it only adds RMS error)
      for (let dx = -2 * r; dx <= 2 * r; dx += r)
        for (let dy = -2 * r; dy <= 2 * r; dy += r)
          for (let dz = -2 * r; dz <= 2 * r; dz += r) {
            const id = surf.get(x + dx, y + dy, z + dz);
            if (id >= 0 && surf.precise[id] >= 3) return false;
          }
      return true;
    };
    return { fusion, filter, simTime_s: simTime, log, collisions };
  }
}

function pointAlong(path: [number, number][], s: number): [number, number] {
  for (let i = 1; i < path.length; i++) {
    const L = Math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
    if (s <= L) {
      const t = L > 0 ? s / L : 0;
      return [path[i - 1][0] + (path[i][0] - path[i - 1][0]) * t, path[i - 1][1] + (path[i][1] - path[i - 1][1]) * t];
    }
    s -= L;
  }
  return path[path.length - 1];
}
