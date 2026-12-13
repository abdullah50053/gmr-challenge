/**
 * Hard validator for a system configuration (pure, no file I/O).
 *  - schema validation of every sensor, platform, fiducial and system
 *  - <= 20 perception sensors (Rule 4); every sensor product counts 1, fiducials count 0
 *  - every referenced id exists
 *  - fixed mounts lie on allowed hangar structure (walls, catwalks, crane, roof): inside the
 *    hangar interior, within 1 m of hangar geometry, and never as a free-standing floor fixture
 *  - docks within 1.5 m of a wall, so a large object cannot spawn on the fleet
 */
import { SensorSpec, PlatformSpec, FiducialSpec, SystemSpec, MAX_PERCEPTION_SENSORS } from './schema.js';
import type { MeshBVH } from 'three-mesh-bvh';
import * as THREE from 'three';

export interface Catalog {
  sensors: Map<string, SensorSpec>;
  platforms: Map<string, PlatformSpec>;
  fiducials: Map<string, FiducialSpec>;
}

export interface ValidationReport {
  ok: boolean;
  errors: string[];
  warnings: string[];
  perceptionSensorCount: number;
}

/** Published interior of the hangar (from the hangar STL): x in [-40, 40], y in [-36, 36], z in [0, 31]. */
export const HANGAR_INTERIOR = { xmin: -40, xmax: 40, ymin: -36, ymax: 36, zmin: 0, zmax: 31 };

export function parseCatalog(raw: { sensors: unknown[]; platforms: unknown[]; fiducials: unknown[] }, errors: string[]): Catalog {
  const cat: Catalog = { sensors: new Map(), platforms: new Map(), fiducials: new Map() };
  const load = <T extends { id: string }>(arr: unknown[], schema: { safeParse: (x: unknown) => any }, into: Map<string, T>, kind: string) => {
    for (const r of arr) {
      const p = schema.safeParse(r);
      if (!p.success) errors.push(`${kind} ${(r as any)?.id ?? '?'}: ${p.error.issues.map((i: any) => `${i.path.join('.')}: ${i.message}`).join('; ')}`);
      else into.set(p.data.id, p.data);
    }
  };
  load(raw.sensors, SensorSpec, cat.sensors, 'sensor');
  load(raw.platforms, PlatformSpec, cat.platforms, 'platform');
  load(raw.fiducials, FiducialSpec, cat.fiducials, 'fiducial');
  return cat;
}

export function validateSystem(rawSystem: unknown, cat: Catalog, hangar: MeshBVH | null, preErrors: string[] = []): ValidationReport & { system?: SystemSpec } {
  const errors = [...preErrors];
  const warnings: string[] = [];
  const p = SystemSpec.safeParse(rawSystem);
  if (!p.success) {
    errors.push('system: ' + p.error.issues.map((i) => `${i.path.join('.')}: ${i.message}`).join('; '));
    return { ok: false, errors, warnings, perceptionSensorCount: 0 };
  }
  const sys = p.data;
  const unitIds = new Set(sys.units.map((u) => u.id));
  const ids = new Set<string>();

  for (const s of sys.sensors) {
    if (ids.has(s.id)) errors.push(`duplicate sensor instance id ${s.id}`);
    ids.add(s.id);
    const spec = cat.sensors.get(s.sensor);
    if (!spec) {
      errors.push(`sensor instance ${s.id}: unknown sensor product '${s.sensor}'`);
      continue;
    }
    if (!spec.verified) warnings.push(`sensor ${spec.id}: specs not yet verified against the datasheet`);
    if (s.mount.type === 'platform' && !unitIds.has(s.mount.unit)) errors.push(`sensor instance ${s.id}: unknown unit '${s.mount.unit}'`);
    if (s.mount.type === 'fixed') {
      const [x, y, z] = s.mount.position;
      const I = HANGAR_INTERIOR;
      if (!(x > I.xmin && x < I.xmax && y > I.ymin && y < I.ymax && z > I.zmin && z < I.zmax)) {
        errors.push(`sensor instance ${s.id}: fixed mount ${s.mount.position} is outside the hangar interior`);
      }
      const wallDist = Math.min(x - I.xmin, I.xmax - x, y - I.ymin, I.ymax - y);
      if (z < 3 && wallDist > 1.0) errors.push(`sensor instance ${s.id}: floor-level fixed mount away from walls is not allowed (object could be there)`);
      if (hangar) {
        const target = hangar.closestPointToPoint(new THREE.Vector3(x, y, z));
        if (!target || target.distance > 1.0) errors.push(`sensor instance ${s.id}: fixed mount is ${target?.distance.toFixed(2)} m from hangar structure (max 1.0 m; it must be attached to a wall, catwalk, crane or roof)`);
      }
    }
  }
  for (const u of sys.units) {
    for (const pid of u.platforms) if (!cat.platforms.has(pid)) errors.push(`unit ${u.id}: unknown platform '${pid}'`);
    const [x, y] = u.dock;
    const I = HANGAR_INTERIOR;
    const wallDist = Math.min(x - I.xmin, I.xmax - x, y - I.ymin, I.ymax - y);
    if (wallDist > 1.5 && u.dock[2] < 3) errors.push(`unit ${u.id}: dock is ${wallDist.toFixed(2)} m from the nearest wall (max 1.5 m)`);
  }
  for (const f of sys.fiducials) if (!cat.fiducials.has(f.fiducial)) errors.push(`unknown fiducial '${f.fiducial}'`);

  checkPayloads(sys, cat, errors);

  // Rule 4: every perception sensor product counts as one.
  const count = sys.sensors.filter((s) => cat.sensors.get(s.sensor)?.counts_toward_cap).length;
  if (count > MAX_PERCEPTION_SENSORS) errors.push(`system uses ${count} perception sensors; the limit is ${MAX_PERCEPTION_SENSORS} (Rule 4)`);

  return { ok: errors.length === 0, errors, warnings, perceptionSensorCount: count, system: sys };
}

/** on-board computer and wiring each mobile unit carries (kg) */
const ONBOARD_KG = { ground: 1.5, drone: 0.4 };
/** bracket / quick-release per mounted sensor head (kg) */
const BRACKET_KG = 0.1;

/**
 * Rule 2 (real specifications): every carrier must hold what is mounted on it. Platforms are listed bottom-up
 * per unit; a 'mount' with zero payload (dock, swap station) stays on the floor. Checks the base carrier
 * (AMR, UGV or drone) against everything above it plus its computer, the lift against what rides on it, the
 * arm and the pan-tilt against their tool sensors, and each gimbal against one scanner head.
 */
function checkPayloads(sys: SystemSpec, cat: Catalog, errors: string[]) {
  for (const u of sys.units) {
    const plats = u.platforms.map((id) => cat.platforms.get(id)).filter((p): p is NonNullable<typeof p> => !!p);
    const carried = plats.filter((p) => !(p.type === 'mount' && p.payload_kg === 0));
    if (!carried.length) continue;
    const sens = sys.sensors.filter((s) => s.mount.type === 'platform' && s.mount.unit === u.id);
    const mass = (link: (l: string) => boolean) => sens.filter((s) => s.mount.type === 'platform' && link(s.mount.link)).reduce((m, s) => m + (cat.sensors.get(s.sensor)?.mass_kg ?? 0), 0);
    const nHeads = (link: (l: string) => boolean) => sens.filter((s) => s.mount.type === 'platform' && link(s.mount.link) && ['structured_light', 'tls'].includes(cat.sensors.get(s.sensor)?.category ?? '')).length;
    const all = () => true;
    const base = carried[0];
    const isDrone = base.type === 'drone';
    const load = carried.slice(1).reduce((m, p) => m + p.mass_kg, 0) + mass(all) + nHeads(all) * BRACKET_KG + (isDrone ? ONBOARD_KG.drone : ONBOARD_KG.ground);
    if (load > base.payload_kg) errors.push(`unit ${u.id}: ${base.id} carries ${load.toFixed(2)} kg, over its ${base.payload_kg} kg payload (Rule 2)`);
    const iLift = carried.findIndex((p) => p.type === 'lift');
    if (iLift >= 0) {
      const lift = carried[iLift];
      const onLift = carried.slice(iLift + 1).reduce((m, p) => m + p.mass_kg, 0) + mass((l) => !l.startsWith('mast') && !l.startsWith('body')) + BRACKET_KG;
      if (onLift > lift.payload_kg) errors.push(`unit ${u.id}: ${lift.id} lifts ${onLift.toFixed(2)} kg, over its ${lift.payload_kg} kg payload (Rule 2)`);
    }
    const arm = carried.find((p) => p.type === 'arm');
    if (arm) {
      const tool = mass((l) => l.startsWith('tool0')) + BRACKET_KG;
      if (tool > arm.payload_kg) errors.push(`unit ${u.id}: ${arm.id} tool load ${tool.toFixed(2)} kg, over its ${arm.payload_kg} kg payload (Rule 2)`);
    }
    const iRail = carried.findIndex((p) => p.type === 'rail');
    if (iRail >= 0) {
      const rail = carried[iRail];
      const onRail = carried.slice(iRail + 1).reduce((m, p) => m + p.mass_kg, 0) + mass((l) => l === 'ptu') + BRACKET_KG;
      if (onRail > rail.payload_kg) errors.push(`unit ${u.id}: ${rail.id} carries ${onRail.toFixed(2)} kg, over its ${rail.payload_kg} kg payload (Rule 2)`);
    }
    const ptu = carried.find((p) => p.type === 'pan_tilt');
    if (ptu) {
      const head = mass((l) => l === 'ptu') + BRACKET_KG;
      if (head > ptu.payload_kg) errors.push(`unit ${u.id}: ${ptu.id} carries ${head.toFixed(2)} kg, over its ${ptu.payload_kg} kg payload (Rule 2)`);
    }
    if (isDrone) {
      const gimbals = carried.filter((p) => p.type === 'mount' && p.payload_kg > 0);
      const ports = ['gimbal', 'gimbal_top'].filter((g) => mass((l) => l === g || l === `${g}_back`) > 0);
      for (const [i, g] of ports.entries()) {
        const head = mass((l) => l === g || l === `${g}_back`);
        const gb = gimbals[i];
        if (!gb) errors.push(`unit ${u.id}: scanner head on '${g}' has no gimbal in the unit's platform list (Rule 2)`);
        else if (head + BRACKET_KG > gb.payload_kg) errors.push(`unit ${u.id}: ${gb.id} carries ${(head + BRACKET_KG).toFixed(2)} kg, over its ${gb.payload_kg} kg payload (Rule 2)`);
      }
    }
  }
}
