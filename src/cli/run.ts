/**
 * Local full-simulation run:  npm run sim -- --object path/to/object.stl [--system configs/systems/x.yaml]
 * Reads the hangar STL (the map) and the object STL (TRUTH SIDE ONLY: scene + raycasting +
 * collisions), runs the system, and writes the stitched point cloud as binary PLY.
 */
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { dirname } from 'node:path';
import { parseArgs } from 'node:util';
import { parseSTL } from '../common/stl.js';
import { buildHangarBVH } from '../pipeline/hangarMap.js';
import { loadAndValidate } from '../executor/loadConfig.js';
import { runSystem } from '../executor/run.js';
import { writeFusionPly } from '../executor/writePly.js';
import { runMission } from '../executor/mission.js';

const { values: a } = parseArgs({
  options: {
    object: { type: 'string' },
    hangar: { type: 'string', default: 'assets/Hangar_model.stl' },
    system: { type: 'string', default: 'configs/systems/baseline_1u1d2t1c.yaml' },
    out: { type: 'string', default: 'runs/latest/scan.ply' },
    log: { type: 'string' },
    seed: { type: 'string', default: '1' },
    dwell: { type: 'string', default: '10' },
    'max-sim': { type: 'string', default: '10800' },
    'max-wall': { type: 'string', default: '10800' }, // a full-size 787 needs ~6,900 s of compute on an M5 Pro
    decimate: { type: 'string', default: '6' },
  },
});
if (!a.object) {
  console.error('usage: npm run sim -- --object <object.stl> [--system <system.yaml>] [--out scan.ply]');
  process.exit(2);
}
const t0 = performance.now();
const hangar = parseSTL(readFileSync(a.hangar!));
const v = loadAndValidate('configs', a.system!, buildHangarBVH(hangar));
for (const e of v.errors) console.error('CONFIG ERROR', e);
if (!v.ok || !v.system) process.exit(1);
const object = parseSTL(readFileSync(a.object)); // handed to the truth side only
const res = v.system.units.length
  ? runMission(hangar, object, v.system, v.catalog, {
      seed: Number(a.seed),
      fixedDwell_s: Number(a.dwell),
      maxSimTime_s: Number(a['max-sim']),
      maxWall_s: Number(a['max-wall']),
      viewsPerRound: 8,
      zividDecimate: Number(a.decimate),
      targetLayout: { floorSpacing: 1.0, floorSize: 0.4, wallSpacing: 6, wallSize: 1.0, roofSpacing: 8, roofSize: 1.2 },
      log: (m) => console.log(m),
    })
  : { ...runSystem(hangar, object, v.system, v.catalog, { seed: Number(a.seed), dwell_s: Number(a.dwell), fixedCalib: { t_m: 0.001, r_deg: 0.005 }, log: (m) => console.log(m) }), filter: undefined };
mkdirSync(dirname(a.out!), { recursive: true });
const n = await writeFusionPly(res.fusion, a.out!, res.filter);
const logPath = a.log ?? a.out!.replace(/\.ply$/, '') + '.run.json';
writeFileSync(logPath, JSON.stringify({ ...res.log, output_points: n, wall_time_s: (performance.now() - t0) / 1000 }, null, 1));
console.log(`wrote ${n} points to ${a.out} (sim time ${res.simTime_s.toFixed(1)} s, wall ${((performance.now() - t0) / 1000).toFixed(1)} s); log ${logPath}`);
