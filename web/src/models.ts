/**
 * Product models for the viewer. Meshes come from the manufacturers (converted by py/models/convert.py):
 * UR10e (Universal Robots ROS2 description), MiR250 (DFKI mir_robot), Zivid 2+ (zivid-ros),
 * Livox Mid-360 (Livox download center), DJI Matrice 350 RTK (DJI download center),
 * Clearpath Jackal (jackal_description), FLIR PTU-5 (ros-drivers flir_ptu).
 * Products without a public model are built from their datasheet dimensions:
 * Ewellix LIFTKIT (column), FARO Focus (body 230 x 183 x 103 mm + mirror), FLIR Blackfly S (29 mm cube).
 *
 * The UR10e is a real kinematic chain (official joint offsets) with a small damped-least-squares IK,
 * so the arm moves to every scan pose the simulator reports.
 */
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const base = (import.meta as any).env?.BASE_URL ?? './';
const loader = new GLTFLoader();
const cache = new Map<string, Promise<THREE.Group>>();
function load(name: string): Promise<THREE.Group> {
  if (!cache.has(name)) {
    cache.set(name, loader.loadAsync(`${base}models/${name}.glb`).then((g) => {
      g.scene.traverse((o: any) => {
        if (o.isMesh) {
          const c = o.material?.color ?? new THREE.Color(0xc8ccd2);
          o.material = new THREE.MeshStandardMaterial({ color: c, roughness: 0.55, metalness: 0.15, vertexColors: !!o.geometry.attributes.color });
        }
      });
      return g.scene;
    }));
  }
  return cache.get(name)!;
}
/** a group that fills with the product mesh once it has loaded */
export function product(name: string): THREE.Group {
  const g = new THREE.Group();
  load(name).then((s) => g.add(s.clone()), () => {});
  return g;
}

const mat = (c: number, r = 0.6) => new THREE.MeshStandardMaterial({ color: c, roughness: r, metalness: 0.2 });

/** Ewellix LIFTKIT: telescopic column, carriage on top (stroke 0..0.9 m), base on the AMR deck */
function liftColumn(): { g: THREE.Group; set: (stroke: number) => void } {
  const g = new THREE.Group();
  const outer = new THREE.Mesh(new THREE.BoxGeometry(0.21, 0.27, 0.5), mat(0xd9dde2));
  outer.position.z = 0.25;
  const inner = new THREE.Mesh(new THREE.BoxGeometry(0.17, 0.23, 0.5), mat(0xb9bec5));
  const plate = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.11, 0.02, 24), mat(0x50555c));
  plate.rotation.x = Math.PI / 2;
  g.add(outer, inner, plate);
  const set = (s: number) => {
    inner.position.z = 0.25 + s;
    plate.position.z = 0.5 + s;
  };
  set(0);
  return { g, set };
}

/** FLIR Blackfly S + wide lens (29 x 29 x 30 mm body) */
function poseCam(): THREE.Group {
  const g = new THREE.Group();
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.029, 0.029), mat(0x2a2d33));
  const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.018, 0.03, 20), mat(0x111111, 0.3));
  lens.rotation.z = Math.PI / 2;
  lens.position.x = 0.03;
  g.add(body, lens);
  return g;
}

/** FARO Focus: body 230 x 183 x 103 mm with the rotating mirror unit between two side housings */
function faroFocus(): THREE.Group {
  const g = new THREE.Group();
  const side = (y: number) => {
    const s = new THREE.Mesh(new THREE.BoxGeometry(0.23, 0.04, 0.183), mat(0x3b3f46));
    s.position.set(0, y, 0.0915);
    return s;
  };
  const bottom = new THREE.Mesh(new THREE.BoxGeometry(0.23, 0.103, 0.04), mat(0x3b3f46));
  bottom.position.z = 0.02;
  const mirror = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.06, 24), mat(0x9fb4c8, 0.15));
  mirror.position.set(0, 0, 0.11);
  const accent = new THREE.Mesh(new THREE.BoxGeometry(0.232, 0.006, 0.05), mat(0x2d7ff9));
  accent.position.set(0, 0.052, 0.14);
  g.add(side(0.0315), side(-0.0315), bottom, mirror, accent);
  return g;
}

// ------------------------------------------------------------------ UR10e kinematic chain
const H = Math.PI / 2;
// parent -> child joint origins (default_kinematics.yaml), joints rotate about the child's local z
const UR_JOINTS: { xyz: [number, number, number]; rpy: [number, number, number]; mesh: string }[] = [
  { xyz: [0, 0, 0.1807], rpy: [0, 0, 0], mesh: 'ur10e_shoulder' },
  { xyz: [0, 0, 0], rpy: [H, 0, 0], mesh: 'ur10e_upperarm' },
  { xyz: [-0.6127, 0, 0], rpy: [0, 0, 0], mesh: 'ur10e_forearm' },
  { xyz: [-0.57155, 0, 0.17415], rpy: [0, 0, 0], mesh: 'ur10e_wrist1' },
  { xyz: [0, -0.11985, 0], rpy: [H, 0, 0], mesh: 'ur10e_wrist2' },
  { xyz: [0, 0.11655, 0], rpy: [H, Math.PI, Math.PI], mesh: 'ur10e_wrist3' },
];
const originM: THREE.Matrix4[] = [];
// URDF rpy: R = Rz(yaw) * Ry(pitch) * Rx(roll)
for (let i = 0; i < UR_JOINTS.length; i++) {
  const [r, p, y] = UR_JOINTS[i].rpy;
  const m = new THREE.Matrix4().makeRotationZ(y).multiply(new THREE.Matrix4().makeRotationY(p)).multiply(new THREE.Matrix4().makeRotationX(r));
  m.setPosition(...UR_JOINTS[i].xyz);
  originM.push(m);
}
/** forward kinematics in the UR base_link frame (base_link_inertia is yawed by pi); returns tool0 */
function fk(q: number[], out: THREE.Matrix4[] = []): THREE.Matrix4 {
  let T = new THREE.Matrix4().makeRotationZ(Math.PI);
  for (let i = 0; i < 6; i++) {
    T = T.clone().multiply(originM[i]).multiply(new THREE.Matrix4().makeRotationZ(q[i]));
    out[i] = T;
  }
  return T; // wrist_3 == tool0 orientation (flange/tool0 fixed rotations cancel)
}

/** damped least squares: tool0 position + tool z-axis direction */
function ik(q0: number[], p: THREE.Vector3, z: THREE.Vector3): number[] {
  const q = q0.slice();
  const err = (qq: number[]) => {
    const T = fk(qq);
    const pos = new THREE.Vector3().setFromMatrixPosition(T);
    const zz = new THREE.Vector3().setFromMatrixColumn(T, 2);
    const e1 = p.clone().sub(pos);
    const e2 = z.clone().sub(zz).multiplyScalar(0.5); // vector difference: no stationary point at the flipped pose
    return [e1.x, e1.y, e1.z, e2.x, e2.y, e2.z];
  };
  for (let it = 0; it < 60; it++) {
    const e = err(q);
    if (Math.hypot(...e) < 1e-4) break;
    const J: number[][] = [];
    for (let j = 0; j < 6; j++) {
      const qq = q.slice();
      qq[j] += 1e-4;
      const ej = err(qq);
      J.push(ej.map((v, k) => (e[k] - v) / 1e-4));
    }
    // dq = J^T (J J^T + l^2 I)^-1 e   (J stored column-wise: J[j][k] = de_k/dq_j)
    const A = [...Array(6)].map((_, a) => [...Array(6)].map((__, b) => J.reduce((s, col) => s + col[a] * col[b], 0) + (a === b ? 0.01 : 0)));
    const y = solve(A, e);
    if (!y) break;
    for (let j = 0; j < 6; j++) q[j] += J[j].reduce((s, v, k) => s + v * y[k], 0);
  }
  return q;
}
function solve(A: number[][], b: number[]): number[] | null {
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-12) return null;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  return M.map((r, i) => r[n] / M[i][i]);
}

export interface ArmUnit {
  obj: THREE.Group;
  /** pose the arm so the scanner sits at world pose (T, R row-major, +X boresight), lift at `stroke` */
  reach: (T: number[], R: number[], stroke: number) => void;
  setStroke: (s: number) => void;
}

const DECK = 0.3, LIFT_BASE = 0.5;
const STOW = [0, -2.6, 2.4, -1.4, -H, 0];

/** MiR250 + LIFTKIT + UR10e + Zivid 2+ (front) + pose camera (back) + mast Mid-360 */
export function groundUnit(): ArmUnit {
  const obj = new THREE.Group();
  obj.add(product('mir250'));
  const lift = liftColumn();
  lift.g.position.z = DECK;
  obj.add(lift.g);
  const arm = new THREE.Group(); // UR base_link
  obj.add(arm);
  const links: THREE.Group[] = [];
  const baseMesh = product('ur10e_base');
  baseMesh.rotation.z = Math.PI;
  arm.add(baseMesh);
  for (const j of UR_JOINTS) {
    const l = product(j.mesh);
    l.matrixAutoUpdate = false;
    arm.add(l);
    links.push(l);
  }
  // tool: Zivid along tool z (boresight), pose camera behind it facing back/up
  const tool = new THREE.Group();
  tool.matrixAutoUpdate = false;
  const zivid = product('zivid2plus');
  zivid.rotation.set(0, -H, 0); // Zivid mesh: optical axis -> tool z
  zivid.position.z = 0.06;
  const cam = poseCam();
  cam.rotation.set(0, H + 0.7, 0);
  cam.position.set(0, 0, 0.04);
  tool.add(zivid, cam);
  arm.add(tool);
  const mast = product('mid360');
  mast.position.set(-0.3, 0, 1.95);
  mast.rotation.x = Math.PI;
  obj.add(mast);
  let q = STOW.slice();
  let stroke = 0;
  const apply = () => {
    arm.position.set(0, 0, DECK + LIFT_BASE + stroke);
    lift.set(stroke);
    const Ts: THREE.Matrix4[] = [];
    const T = fk(q, Ts);
    links.forEach((l, i) => l.matrix.copy(Ts[i]));
    tool.matrix.copy(T);
  };
  apply();
  return {
    obj,
    setStroke: (s) => { stroke = s; apply(); },
    reach: (T, R, s) => {
      stroke = s;
      obj.updateMatrixWorld(true);
      arm.position.set(0, 0, DECK + LIFT_BASE + stroke);
      arm.updateMatrixWorld(true);
      const inv = arm.matrixWorld.clone().invert();
      const bore = new THREE.Vector3(R[0], R[3], R[6]); // sensor +X in world
      const flange = new THREE.Vector3(T[0], T[1], T[2]).addScaledVector(bore, -0.15);
      const pLocal = flange.applyMatrix4(inv);
      const zLocal = bore.clone().transformDirection(inv);
      q = ik(q, pLocal, zLocal);
      apply();
    },
  };
}

/** MiR250 + LIFTKIT + FARO Focus Premium Max on the carriage */
export function tlsUnit(): { obj: THREE.Group; setStroke: (s: number) => void } {
  const obj = new THREE.Group();
  obj.add(product('mir250'));
  const lift = liftColumn();
  lift.g.position.z = DECK;
  obj.add(lift.g);
  const head = faroFocus();
  obj.add(head);
  const setStroke = (s: number) => {
    lift.set(s);
    head.position.z = DECK + 0.52 + s;
  };
  setStroke(0);
  return { obj, setStroke };
}

/** DJI M350 RTK with a Zivid 2+ LR110 + pose camera on a Gremsy T3V3 two-axis gimbal (no public gimbal model:
 *  yoke built from its datasheet size, ~0.2 m). heads: 'down' = under the body (the submitted drone), 'up' = on
 *  the upper port, looking level to straight up, 'both' = the evaluated two-head alternative. `point` tilts the
 *  moving head to the scanner's view direction (the body yaws, the gimbal pitches). */
export function droneUnit(heads: 'down' | 'up' | 'both' = 'down'): { obj: THREE.Group; point: (R: number[]) => void } {
  const g = new THREE.Group();
  g.add(product('m350'));
  const metal = new THREE.MeshStandardMaterial({ color: 0x2a2d33, metalness: 0.6, roughness: 0.4 });
  const up = heads === 'up';
  const pivot = new THREE.Vector3(0.3, 0, up ? 0.2 : -0.18);
  // yoke: post from the body to the tilt axis, and the tilt axle across the head
  const post = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.12, 12), metal);
  post.rotation.x = Math.PI / 2;
  post.position.set(pivot.x, pivot.y, pivot.z + (up ? -0.06 : 0.06));
  const axle = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.24, 16), metal);
  axle.position.copy(pivot);
  const tilt = new THREE.Group();
  tilt.position.copy(pivot);
  tilt.rotation.y = up ? -Math.PI / 2 : Math.PI / 2; // stowed looking straight up / down
  const head = product('zivid2plus');
  head.position.set(0.15, 0, 0);
  const cam = poseCam();
  cam.position.set(0.12, 0, up ? 0.12 : -0.12);
  cam.rotation.y = up ? 0.9 + Math.PI / 2 : -0.9 - Math.PI / 2;
  tilt.add(head, cam);
  g.add(post, axle, tilt);
  if (heads === 'both') {
    const top = product('zivid2plus');
    top.rotation.set(0, -H, 0);
    top.position.set(0.25, 0, 0.22);
    const c2 = poseCam();
    c2.position.set(0.14, 0, 0.24);
    c2.rotation.set(0, -0.9, Math.PI);
    g.add(top, c2);
  }
  // elevation of the view direction (column 0 of R) -> gimbal pitch; Ry(a) maps +x to (cos a, 0, -sin a)
  const point = (R: number[]) => {
    tilt.rotation.y = -Math.atan2(R[6], Math.hypot(R[0], R[3]));
  };
  return { obj: g, point };
}

export function fixedLidar(): THREE.Group {
  return product('mid360');
}

/** Clearpath Jackal J100 (Clearpath jackal_description meshes) + FLIR PTU-5 (ros-drivers flir_ptu meshes,
 *  pan and tilt joints from its URDF) + Zivid 2+ M60 + two body pose cameras (forward, left) */
export function crawlerUnit(mast = false, ext = false): { obj: THREE.Group; point: (R: number[], z?: number, reach?: number) => void } {
  const obj = new THREE.Group();
  obj.add(product('jackal'));
  // PTU-5 on the chassis top plate (0.184 m); pan about z, tilt about the axis 97.6 mm above the flange.
  // With the mast (igus drylin SAW-1040 on the front bumper, no public model: profile and carriage from its
  // datasheet size) the PTU is side-mounted on the carriage, pan axis pointing forward, and rides 0.15-0.45 m.
  const ptuPan = product('ptu5_pan');
  ptuPan.position.z = 0.184;
  const ptuTilt = product('ptu5_tilt');
  ptuTilt.position.set(0.00975, 0, 0.0976);
  ptuPan.add(ptuTilt);
  const carriage = new THREE.Group();
  const ptuMount = new THREE.Group();
  if (mast) {
    const alu = mat(0x9aa0a6);
    const rail = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.1, 0.62), alu);
    rail.position.set(0.27, 0, 0.33);
    const motor = new THREE.Mesh(new THREE.BoxGeometry(0.057, 0.057, 0.08), mat(0x2a2d33));
    motor.position.set(0.27, 0, 0.68);
    const plate = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.12, 0.1), alu);
    plate.position.set(0.006, 0, 0);
    carriage.add(plate);
    carriage.position.set(0.29, 0, 0.45);
    if (ext) {
      // horizontal igus axis on the carriage: profile along +x; the PTU mount rides it
      const arm = new THREE.Mesh(new THREE.BoxGeometry(0.56, 0.08, 0.035), alu);
      arm.position.set(0.29, 0, -0.07);
      carriage.add(arm);
    }
    ptuMount.rotation.y = Math.PI / 2; // PTU z (pan) axis -> forward
    ptuPan.position.set(0, 0, 0.012);
    ptuMount.add(ptuPan);
    carriage.add(ptuMount);
    obj.add(rail, motor, carriage);
  } else obj.add(ptuPan);
  const head = new THREE.Group();
  head.position.z = 0.4;
  if (mast) head.position.set(0.32, 0, 0.45);
  const zivid = product('zivid2plus');
  head.add(zivid);
  obj.add(head);
  // pose cameras on short posts at the mounts the simulator uses (crawlerPlacer JACKAL_PTU_GEOMETRY)
  const cam = poseCam();
  cam.position.set(0.22, 0, 0.3);
  cam.rotation.y = -0.14;
  const cam2 = poseCam();
  cam2.position.set(0, 0.19, 0.3);
  cam2.rotation.set(0, -0.14, Math.PI / 2);
  for (const [x, y] of [[0.2, 0], [0, 0.17]]) {
    const post = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.11, 10), mat(0x2a2d33));
    post.rotation.x = Math.PI / 2;
    post.position.set(x, y, 0.235);
    obj.add(post);
  }
  obj.add(cam, cam2);
  const point = (R: number[], z?: number, reach?: number) => {
    const M = new THREE.Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1);
    const local = new THREE.Matrix4().makeRotationZ(-obj.rotation.z).multiply(M);
    head.quaternion.setFromRotationMatrix(local);
    if (mast && z != null) {
      // carriage to the capture height on the mast
      const hz = Math.min(0.45, Math.max(0.15, z));
      carriage.position.z = hz;
      head.position.z = hz;
      // head forward of the rail by the horizontal extension (reach = head distance from the body centre)
      const e = ext && reach != null ? Math.min(0.5, Math.max(0, reach - 0.32)) : 0;
      ptuMount.position.x = e;
      head.position.x = 0.32 + e;
    }
    // drive the PTU joints so its bracket follows the scanner's optical axis (local x of the Zivid model),
    // expressed in the PTU's own frame (side-mounted on the mast: pan axis forward)
    const d = new THREE.Vector3().setFromMatrixColumn(local, 0);
    if (mast) d.applyAxisAngle(new THREE.Vector3(0, 1, 0), -Math.PI / 2);
    ptuPan.rotation.z = Math.atan2(d.y, d.x);
    ptuTilt.rotation.y = Math.atan2(Math.hypot(d.x, d.y), d.z);
  };
  point([0, 0, -1, 0, 1, 0, 1, 0, 0]); // stowed: looking straight up
  return { obj, point };
}
