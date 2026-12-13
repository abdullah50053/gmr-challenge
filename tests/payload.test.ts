import { describe, expect, it } from 'vitest';
import { readFileSync, readdirSync } from 'node:fs';
import YAML from 'yaml';
import { parseCatalog, validateSystem } from '../src/hw/validate.js';

const load = (d: string) => readdirSync(`configs/${d}`).filter((f) => f.endsWith('.yaml')).map((f) => YAML.parse(readFileSync(`configs/${d}/${f}`, 'utf8')));
const cat = parseCatalog({ sensors: load('sensors'), platforms: load('platforms'), fiducials: load('fiducials') }, []);
const sys = (f: string) => YAML.parse(readFileSync(f, 'utf8'));

describe('payload budgets (Rule 2)', () => {
  it('every system in configs/systems fits its carriers', () => {
    for (const f of readdirSync('configs/systems').filter((x) => x.endsWith('.yaml'))) {
      const r = validateSystem(sys(`configs/systems/${f}`), cat, null);
      expect(r.errors, f).toEqual([]);
    }
  });

  it('rejects a second scanner head on the M350 (the earlier design)', () => {
    const s = sys('configs/systems/baseline_1u1d2t1c.yaml');
    s.sensors.push({ id: 'd1_zivid_top', sensor: 'zivid2plus_lr110', mount: { type: 'platform', unit: 'd1', link: 'gimbal_top' } });
    s.sensors.push({ id: 'd1_posecam_top', sensor: 'flir_bfs_pose_cam', mount: { type: 'platform', unit: 'd1', link: 'gimbal_top_back' } });
    const r = validateSystem(s, cat, null);
    expect(r.errors.some((e) => e.includes('dji_m350') && e.includes('payload'))).toBe(true);
  });
});
