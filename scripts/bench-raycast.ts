import { readFileSync } from 'node:fs';
import { parseSTL } from '../src/common/stl.js';
import { TruthScene } from '../src/truth/scene.js';
import { poseFromXYZRPY } from '../src/common/pose.js';
const h = parseSTL(readFileSync('assets/Hangar_model.stl'));
const o = parseSTL(readFileSync('assets/sample/b787_10.stl'));
let t0 = performance.now();
const scene = new TruthScene(h, o);
console.log('BVH build ms', (performance.now() - t0).toFixed(0));
const n = 1_000_000;
const dirs = new Float32Array(n * 3);
for (let i = 0; i < n; i++) { const az = Math.random() * 2 * Math.PI, el = Math.asin(Math.random() * 2 - 1); dirs.set([Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)], i * 3); }
const pose = poseFromXYZRPY(0, -33, 8);
t0 = performance.now();
const r = scene.cast(pose, dirs, n, 130);
const dt = (performance.now() - t0) / 1000;
let obj = 0; for (let i = 0; i < n; i++) if (r.label[i] === 2) obj++;
console.log(`rays ${n} in ${dt.toFixed(2)} s = ${(n / dt / 1e6).toFixed(2)} Mrays/s; object hits ${obj}`);
