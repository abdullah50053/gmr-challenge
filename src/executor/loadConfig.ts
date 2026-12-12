/** File I/O for configs (allowed here; the executor/CLI side may touch the filesystem). */
import { readFileSync, readdirSync, existsSync } from 'node:fs';
import { join } from 'node:path';
import YAML from 'yaml';
import { parseCatalog, validateSystem } from '../hw/validate.js';
import type { MeshBVH } from 'three-mesh-bvh';

function readDir(dir: string): unknown[] {
  if (!existsSync(dir)) return [];
  return readdirSync(dir).filter((f) => /\.ya?ml$/.test(f)).map((f) => YAML.parse(readFileSync(join(dir, f), 'utf8')));
}

export function loadAndValidate(configRoot: string, systemFile: string, hangar: MeshBVH | null) {
  const errors: string[] = [];
  const cat = parseCatalog(
    { sensors: readDir(join(configRoot, 'sensors')), platforms: readDir(join(configRoot, 'platforms')), fiducials: readDir(join(configRoot, 'fiducials')) },
    errors,
  );
  const report = validateSystem(YAML.parse(readFileSync(systemFile, 'utf8')), cat, hangar, errors);
  return { catalog: cat, ...report };
}
