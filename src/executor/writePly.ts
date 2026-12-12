/** Node-side streaming PLY writer: body to a temp file, then header (exact count) + body. */
import { openSync, writeSync, closeSync, createReadStream, createWriteStream, unlinkSync } from 'node:fs';
import { pipeline } from 'node:stream/promises';
import { plyHeader, plyBodyChunk } from '../common/ply.js';
import type { PointFusion } from '../pipeline/fusion.js';

export async function writeFusionPly(fusion: PointFusion, path: string, filter?: (x: number, y: number, z: number, q: number) => boolean): Promise<number> {
  const tmp = path + '.body.tmp';
  const fd = openSync(tmp, 'w');
  let n = 0;
  for (const { xyz } of fusion.chunks(1 << 20, filter)) {
    writeSync(fd, plyBodyChunk(xyz));
    n += xyz.length / 3;
  }
  closeSync(fd);
  const out = createWriteStream(path);
  out.write(plyHeader(n));
  await pipeline(createReadStream(tmp), out);
  unlinkSync(tmp);
  return n;
}
