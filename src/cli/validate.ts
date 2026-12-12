import { readFileSync } from 'node:fs';
import { parseSTL } from '../common/stl.js';
import { buildHangarBVH } from '../pipeline/hangarMap.js';
import { loadAndValidate } from '../executor/loadConfig.js';

const sys = process.argv[2];
if (!sys) {
  console.error('usage: npm run validate -- configs/systems/<system>.yaml');
  process.exit(2);
}
const hangar = buildHangarBVH(parseSTL(readFileSync('assets/Hangar_model.stl')));
const r = loadAndValidate('configs', sys, hangar);
for (const w of new Set(r.warnings)) console.warn('WARN ', w);
for (const e of r.errors) console.error('ERROR', e);
console.log(`${r.ok ? 'VALID' : 'INVALID'}: ${r.perceptionSensorCount} perception sensors`);
process.exit(r.ok ? 0 : 1);
