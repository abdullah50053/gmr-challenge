/// <reference lib="webworker" />
/**
 * Simulation worker: runs the same TypeScript mission as the Node CLI, posts live events, and
 * streams the fused cloud to OPFS (or memory as a fallback) as a PLY body.
 */
import { parseSTL } from '../../src/common/stl';
import { buildHangarBVH } from '../../src/pipeline/hangarMap';
import { validateFromText } from '../../src/executor/configCore';
import { runMission, type MissionEvent } from '../../src/executor/mission';
import { plyBodyChunk } from '../../src/common/ply';
import hangarUrl from '../../assets/Hangar_model.stl?url';

const raw = (glob: Record<string, unknown>) => Object.values(glob) as string[];
const sensors = raw(import.meta.glob('../../configs/sensors/*.yaml', { query: '?raw', import: 'default', eager: true }));
const platforms = raw(import.meta.glob('../../configs/platforms/*.yaml', { query: '?raw', import: 'default', eager: true }));
const fiducials = raw(import.meta.glob('../../configs/fiducials/*.yaml', { query: '?raw', import: 'default', eager: true }));
// smoke.yaml is a developer smoke test, not a scanning system: kept out of the web app's System list
const systems = Object.fromEntries(Object.entries(import.meta.glob('../../configs/systems/*.yaml', { query: '?raw', import: 'default', eager: true }) as Record<string, string>).filter(([k]) => !k.endsWith('/smoke.yaml')));
const systemByName = Object.fromEntries(Object.entries(systems).map(([k, v]) => [k.split('/').pop()!.replace(/\.yaml$/, ''), v]));

export interface RunRequest {
  type: 'run';
  stl: ArrayBuffer;
  system: string;
  seed: number;
  maxSimMin: number;
  maxWallS: number;
  decimate: number;
}

const post = (m: any, transfer: Transferable[] = []) => (self as DedicatedWorkerGlobalScope).postMessage(m, transfer);

self.onmessage = async (e: MessageEvent) => {
  if (e.data?.type === 'systems') {
    post({ type: 'systems', names: Object.keys(systemByName), yaml: systemByName });
    return;
  }
  if (e.data?.type !== 'run') return;
  const req = e.data as RunRequest;
  try {
    const t0 = performance.now();
    post({ type: 'log', msg: 'loading hangar model' });
    const hangar = parseSTL(await (await fetch(hangarUrl)).arrayBuffer());
    const v = validateFromText({ sensors, platforms, fiducials }, systemByName[req.system], buildHangarBVH(hangar));
    for (const w of new Set(v.warnings ?? [])) post({ type: 'log', msg: 'note: ' + w });
    if (!v.ok || !v.system) {
      post({ type: 'error', msg: 'configuration invalid:\n' + v.errors.join('\n') });
      return;
    }
    const object = parseSTL(req.stl); // truth side only: scene, raycasting, collisions, display
    post({ type: 'log', msg: `object: ${object.triangleCount} triangles; system ${req.system}: ${v.perceptionSensorCount} perception sensors` });
    const onEvent = (ev: MissionEvent) => {
      if (ev.type === 'points') post({ type: 'ev', ev }, [ev.xyz.buffer]);
      else post({ type: 'ev', ev });
    };
    const res = runMission(hangar, object, v.system, v.catalog, {
      seed: req.seed,
      fixedDwell_s: 10,
      maxSimTime_s: req.maxSimMin * 60,
      maxWall_s: req.maxWallS,
      viewsPerRound: 8,
      zividDecimate: req.decimate,
      targetLayout: { floorSpacing: 1.0, floorSize: 0.4, wallSpacing: 6, wallSize: 1.0, roofSpacing: 8, roofSize: 1.2 },
      log: (m) => post({ type: 'log', msg: m }),
      onEvent,
    });
    post({ type: 'log', msg: 'writing point cloud' });
    // stream the PLY body; the exact header is prepended at download time
    let n = 0, storage: 'opfs' | 'memory' = 'memory';
    const mem: Uint8Array[] = [];
    let handle: any = null;
    try {
      const root = await navigator.storage.getDirectory();
      const fh = await root.getFileHandle('scan-body.bin', { create: true });
      handle = await (fh as any).createSyncAccessHandle();
      handle.truncate(0);
      storage = 'opfs';
    } catch {
      handle = null;
    }
    let off = 0;
    for (const { xyz } of res.fusion.chunks(1 << 20, res.filter)) {
      const bytes = plyBodyChunk(xyz);
      if (handle) {
        handle.write(bytes, { at: off });
        off += bytes.byteLength;
      } else mem.push(bytes.slice());
      n += xyz.length / 3;
    }
    if (handle) {
      handle.flush();
      handle.close();
    }
    const log = { ...res.log, output_points: n, wall_time_s: (performance.now() - t0) / 1000 };
    post({ type: 'done', points: n, simT: res.simTime_s, wall: (performance.now() - t0) / 1000, storage, mem: storage === 'memory' ? mem : null, log: JSON.stringify(log) });
  } catch (err: any) {
    post({ type: 'error', msg: String(err?.stack ?? err) });
  }
};
