import { describe, it, expect } from 'vitest';
import { readFileSync } from 'node:fs';
import YAML from 'yaml';
import { parseCatalog, validateSystem } from '../src/hw/validate.js';
import { plyHeader, plyBodyChunk, parsePlyXYZ } from '../src/common/ply.js';
import { PointFusion } from '../src/pipeline/fusion.js';
import { parseSTL } from '../src/common/stl.js';
import { buildHangarBVH } from '../src/pipeline/hangarMap.js';

const lidar = YAML.parse(readFileSync('configs/sensors/livox_mid360.yaml', 'utf8'));
const hangar = buildHangarBVH(parseSTL(readFileSync('assets/Hangar_model.stl')));

function sys(n: number, pos: [number, number, number] = [0, 34.2, 6.3]) {
  return { name: 't', sensors: Array.from({ length: n }, (_, i) => ({ id: `s${i}`, sensor: 'livox_mid360', mount: { type: 'fixed', position: pos, rpy_deg: [0, 0, 0] } })) };
}

describe('config validator', () => {
  const errs: string[] = [];
  const cat = parseCatalog({ sensors: [lidar], platforms: [], fiducials: [] }, errs);
  it('accepts 20 sensors and rejects 21 (Rule 4)', () => {
    expect(validateSystem(sys(20), cat, hangar).ok).toBe(true);
    const r = validateSystem(sys(21), cat, hangar);
    expect(r.ok).toBe(false);
    expect(r.errors.join()).toMatch(/limit is 20/);
  });
  it('rejects a free-standing floor fixture', () => {
    const r = validateSystem(sys(1, [0, 0, 1.5]), cat, hangar);
    expect(r.ok).toBe(false);
  });
  it('rejects a mount floating in mid-air', () => {
    expect(validateSystem(sys(1, [0, 0, 10]), cat, hangar).ok).toBe(false);
  });
});

describe('PLY output', () => {
  it('is standard binary xyz and round-trips exact world coordinates (Z-up, no rotation)', () => {
    const pts = new Float32Array([1.25, -3.5, 7.125, -39.9, 35.9, 0.001]);
    const body = plyBodyChunk(pts);
    const head = plyHeader(2);
    const buf = new Uint8Array(head.length + body.length);
    buf.set(head);
    buf.set(body, head.length);
    expect(new TextDecoder().decode(head)).toMatch(/format binary_little_endian 1\.0\n.*element vertex 2\nproperty float x\nproperty float y\nproperty float z\nend_header\n$/s);
    expect(Array.from(parsePlyXYZ(buf))).toEqual(Array.from(pts));
  });
});

describe('fusion', () => {
  it('keeps points within half a cell of the input and prefers better sensors', () => {
    const f = new PointFusion(0.004);
    f.insert(new Float32Array([1.0011, 2.0021, 3.0031]), 0.02); // noisy lidar
    f.insert(new Float32Array([1.0012, 2.0022, 3.0032]), 0.0002); // precise
    const out = [...f.chunks()][0];
    expect(f.size).toBe(1);
    expect(Math.abs(out.xyz[0] - 1.0012)).toBeLessThan(0.0001);
    expect(out.q[0]).toBe(1);
  });
});
