/** Browser-safe config validation: the same checks as loadConfig, from already-parsed YAML. */
import YAML from 'yaml';
import type { MeshBVH } from 'three-mesh-bvh';
import { parseCatalog, validateSystem } from '../hw/validate.js';

export function validateFromText(files: { sensors: string[]; platforms: string[]; fiducials: string[] }, systemYaml: string, hangar: MeshBVH | null) {
  const errors: string[] = [];
  const cat = parseCatalog(
    { sensors: files.sensors.map((t) => YAML.parse(t)), platforms: files.platforms.map((t) => YAML.parse(t)), fiducials: files.fiducials.map((t) => YAML.parse(t)) },
    errors,
  );
  const report = validateSystem(YAML.parse(systemYaml), cat, hangar, errors);
  return { catalog: cat, ...report };
}
