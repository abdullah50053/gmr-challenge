import { describe, it, expect } from 'vitest';
import { readFileSync } from 'node:fs';
import { parseSTL } from '../src/common/stl.js';
import { TruthScene } from '../src/truth/scene.js';
import { checkDrone } from '../src/truth/collision.js';
import { perturbAbout, poseFromXYZRPY, transformPoint } from '../src/common/pose.js';

describe('regressions', () => {
  it('collision check ignores geometry beyond the radius (closestPointToPoint returns far points too)', () => {
    const hangar = parseSTL(readFileSync('assets/Hangar_model.stl'));
    const t = new TruthScene(hangar, null);
    // 1.4 m from the south wall, 1.5 m above the floor: clear for a 0.72 m rotor radius
    expect(checkDrone('d', [-10, -34.6, 1.5], null, 0.72, 0, [{ name: 'hangar', bvh: t.hangar }])).toHaveLength(0);
    // 0.3 m from the wall: a hit
    expect(checkDrone('d', [-10, -35.7, 1.5], null, 0.72, 0, [{ name: 'hangar', bvh: t.hangar }]).length).toBeGreaterThan(0);
  });

  it('perturbAbout rotates about the sensor, not the world origin', () => {
    const p = poseFromXYZRPY(30, -20, 5, 0, 0, 0);
    const q = perturbAbout(p, [0, 0, 0.02 * Math.PI / 180], [0, 0, 0]);
    const a = transformPoint(p, 0, 0, 0), b = transformPoint(q, 0, 0, 0);
    expect(Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])).toBeLessThan(1e-9);
  });
});
