/**
 * Binary PLY encoding. The judged output is strictly standard:
 *   format binary_little_endian 1.0 / float x / float y / float z
 * so Open3D, trimesh and plyfile read it without trouble. 12 bytes per point.
 * The header is produced last (exact vertex count), and the body is streamed in chunks,
 * so neither Node nor the browser ever holds the whole file in memory.
 */
export function plyHeader(vertexCount: number, comment = 'GMR Hangar Scan Challenge - stitched point cloud, world frame, metres, Z-up'): Uint8Array {
  const h =
    'ply\n' +
    'format binary_little_endian 1.0\n' +
    `comment ${comment}\n` +
    `element vertex ${vertexCount}\n` +
    'property float x\n' +
    'property float y\n' +
    'property float z\n' +
    'end_header\n';
  return new TextEncoder().encode(h);
}

/** Encode an xyz Float32Array (interleaved) as PLY body bytes (little-endian float32). */
export function plyBodyChunk(xyz: Float32Array): Uint8Array {
  // Float32Array is little-endian on every platform we target (x86, ARM).
  return new Uint8Array(xyz.buffer, xyz.byteOffset, xyz.byteLength);
}

/** Parse a binary little-endian PLY with float x,y,z as the first three properties (used in tests). */
export function parsePlyXYZ(buf: Uint8Array): Float32Array {
  const text = new TextDecoder().decode(buf.subarray(0, Math.min(buf.length, 4096)));
  const end = text.indexOf('end_header\n');
  if (end < 0) throw new Error('no PLY header');
  const n = Number(/element vertex (\d+)/.exec(text)![1]);
  const props = [...text.slice(0, end).matchAll(/property (\w+) (\w+)/g)].map((m) => m[1]);
  const size: Record<string, number> = { float: 4, uchar: 1, uint8: 1, int: 4, double: 8 };
  const stride = props.reduce((s, t) => s + size[t], 0);
  const off = new TextEncoder().encode(text.slice(0, end + 'end_header\n'.length)).length;
  const dv = new DataView(buf.buffer, buf.byteOffset + off);
  const out = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) {
    out[i * 3] = dv.getFloat32(i * stride, true);
    out[i * 3 + 1] = dv.getFloat32(i * stride + 4, true);
    out[i * 3 + 2] = dv.getFloat32(i * stride + 8, true);
  }
  return out;
}
