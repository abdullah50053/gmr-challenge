import { readFileSync } from 'node:fs';
import { parseSTL } from '../src/common/stl.js';
import { TruthScene } from '../src/truth/scene.js';
import { observeTargets } from '../src/truth/fiducialObs.js';
import { solvePnP } from '../src/pipeline/pnp.js';
import { hangarTargetLayout, cameraModel, type Target } from '../src/common/fiducials.js';
import { lookAlong, perturb, transformPoint, type Pose } from '../src/common/pose.js';
import { Rng } from '../src/common/rng.js';

const scene = new TruthScene(parseSTL(readFileSync('assets/Hangar_model.stl')), parseSTL(readFileSync('assets/sample/b787_10.stl')));
const layoutArg = JSON.parse(process.argv[2] ?? '{"floorSpacing":2,"floorSize":0.3,"wallSpacing":6,"wallSize":1.0,"roofSpacing":8,"roofSize":1.2}');
const targets = hangarTargetLayout(layoutArg);
const rng = new Rng(7);
const survey = new Map<number, Target>(targets.map((t) => [t.id, { ...t, center: [t.center[0] + rng.gauss(0.0005), t.center[1] + rng.gauss(0.0005), t.center[2] + rng.gauss(0.0005)] as [number, number, number] }]));
const cam = cameraModel(4096, 3000, Number(process.env.HFOV ?? 61));
const errs: number[] = [];
let fails = 0;
for (let trial = 0; trial < 200; trial++) {
  const pos: [number, number, number] = [rng.uniform(-35, 35), rng.uniform(-31, 31), rng.uniform(0.5, 3.5)];
  const az = rng.uniform(0, 2 * Math.PI), el = rng.uniform(-60, 10) * Math.PI / 180;
  const fwd: [number, number, number] = [Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)];
  // pose camera looks backwards and 30 deg down relative to the Zivid boresight
  const back: [number, number, number] = [-fwd[0], -fwd[1], -Number(process.env.DOWN ?? 0.5)];
  const camPose = lookAlong(pos, back);
  const obs = observeTargets(scene, cam, camPose, targets, 0.3, 12, 45, rng);
  const init: Pose = perturb(camPose, [rng.gauss(0.004), rng.gauss(0.004), rng.gauss(0.004)], [rng.gauss(0.02), rng.gauss(0.02), rng.gauss(0.02)]);
  const r = solvePnP(cam, survey, obs, init, 0.3);
  if (!r) { fails++; continue; }
  // error of a point 1.1 m in front of the Zivid, i.e. 1.1 m BEHIND the pose camera
  const pt = [pos[0] + fwd[0] * 1.1, pos[1] + fwd[1] * 1.1, pos[2] + fwd[2] * 1.1];
  const { invert } = await import('../src/common/pose.js');
  const local = transformPoint(invert(camPose), pt[0], pt[1], pt[2]);
  const est = transformPoint(r.pose, local[0], local[1], local[2]);
  errs.push(Math.hypot(est[0] - pt[0], est[1] - pt[1], est[2] - pt[2]) * 1000);
}
errs.sort((a, b) => a - b);
const q = (p: number) => errs[Math.floor(p * (errs.length - 1))].toFixed(2);
console.log(`layout ${JSON.stringify(layoutArg)} targets ${targets.length}`);
console.log(`solved ${errs.length}/200 (fail ${fails}); point error mm: median ${q(0.5)} p90 ${q(0.9)} p99 ${q(0.99)} max ${q(1)}`);
