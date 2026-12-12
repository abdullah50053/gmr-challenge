/** STL parsing (binary + ASCII) into a flat, non-indexed triangle position array (metres). */
export interface TriMesh {
  /** 9 floats per triangle: v0.xyz v1.xyz v2.xyz */
  positions: Float32Array;
  triangleCount: number;
}

export function parseSTL(buf: ArrayBuffer | Uint8Array): TriMesh {
  const bytes = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (bytes.byteLength >= 84) {
    const n = dv.getUint32(80, true);
    if (84 + n * 50 === bytes.byteLength) return parseBinary(dv, n);
  }
  const head = new TextDecoder().decode(bytes.subarray(0, Math.min(512, bytes.byteLength)));
  if (/^\s*solid/.test(head) && /facet|endsolid/.test(new TextDecoder().decode(bytes.subarray(0, Math.min(4096, bytes.byteLength))))) {
    return parseAscii(new TextDecoder().decode(bytes));
  }
  if (bytes.byteLength >= 84) return parseBinary(dv, Math.floor((bytes.byteLength - 84) / 50));
  throw new Error('Unrecognised STL file');
}

function parseBinary(dv: DataView, n: number): TriMesh {
  const positions = new Float32Array(n * 9);
  let o = 84;
  for (let i = 0; i < n; i++) {
    o += 12; // skip normal
    for (let k = 0; k < 9; k++) {
      positions[i * 9 + k] = dv.getFloat32(o, true);
      o += 4;
    }
    o += 2;
  }
  return { positions, triangleCount: n };
}

function parseAscii(text: string): TriMesh {
  const re = /vertex\s+([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)/g;
  const v: number[] = [];
  for (const m of text.matchAll(re)) v.push(+m[1], +m[2], +m[3]);
  const positions = new Float32Array(v.length - (v.length % 9));
  positions.set(v.slice(0, positions.length));
  return { positions, triangleCount: positions.length / 9 };
}

export function meshBounds(m: TriMesh): { min: [number, number, number]; max: [number, number, number] } {
  const min: [number, number, number] = [Infinity, Infinity, Infinity];
  const max: [number, number, number] = [-Infinity, -Infinity, -Infinity];
  const p = m.positions;
  for (let i = 0; i < p.length; i += 3) {
    for (let k = 0; k < 3; k++) {
      if (p[i + k] < min[k]) min[k] = p[i + k];
      if (p[i + k] > max[k]) max[k] = p[i + k];
    }
  }
  return { min, max };
}
