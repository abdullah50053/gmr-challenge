/**
 * PIPELINE SIDE: the hangar map. The hangar STL is the only geometry the pipeline may use
 * (the brief: "The hangar STL is the map"). It is passed in by the executor as parsed triangles.
 */
import * as THREE from 'three';
import { MeshBVH, SAH } from 'three-mesh-bvh';
import type { TriMesh } from '../common/stl.js';

export function buildHangarBVH(hangar: TriMesh): MeshBVH {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(hangar.positions, 3));
  return new MeshBVH(g, { targetLeafSize: 8, strategy: SAH });
}
