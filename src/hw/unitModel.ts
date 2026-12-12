/**
 * Kinematic model of one mobile scanning unit (pipeline-safe: built from our own hardware specs):
 *   MiR250 AMR -> Ewellix LIFTKIT (vertical axis) -> UR10e -> Zivid 2+ (front) + pose camera (back)
 * Base pose is (x, y, yaw) on the floor. The UR base sits on top of the lift carriage, at the
 * AMR centre. The sensor must be within the arm's usable reach sphere around the shoulder.
 */
export interface UnitGeometry {
  footprint: { length: number; width: number; height: number };
  radius: number; // circumscribed footprint radius
  deckZ: number;
  liftBaseZ: number; // lift carriage height at stroke 0, above the deck
  liftStroke: number;
  shoulderOffsetZ: number; // UR base -> shoulder
  reach: number; // usable reach to the sensor's optical centre
  minReach: number;
  toolLength: number; // flange -> Zivid optical centre
  speed: number; // AMR m/s
  liftSpeed: number; // m/s
  stowedHeight: number; // height of the stowed unit (for traversal clearance)
}

export const MIR_UR10E_UNIT: UnitGeometry = {
  footprint: { length: 0.8, width: 0.58, height: 0.3 },
  radius: Math.hypot(0.4, 0.29),
  deckZ: 0.3,
  liftBaseZ: 0.5,
  liftStroke: 0.9,
  shoulderOffsetZ: 0.181,
  reach: 1.3 + 0.15 - 0.2, // 1.3 m flange reach + tool, minus a 0.2 m margin for wrist orientation freedom
  minReach: 0.35,
  toolLength: 0.15,
  speed: 0.8,
  liftSpeed: 0.05,
  stowedHeight: 1.75,
};

export function shoulderZRange(g: UnitGeometry): [number, number] {
  const z0 = g.deckZ + g.liftBaseZ + g.shoulderOffsetZ;
  return [z0, z0 + g.liftStroke];
}

/** Lift height (stroke) that puts the shoulder closest to the sensor height, and whether the sensor is reachable. */
export function solveReach(g: UnitGeometry, baseXY: [number, number], sensor: [number, number, number]): { ok: boolean; stroke: number; shoulder: [number, number, number] } {
  const [z0, z1] = shoulderZRange(g);
  const zs = Math.min(z1, Math.max(z0, sensor[2]));
  const shoulder: [number, number, number] = [baseXY[0], baseXY[1], zs];
  const d = Math.hypot(sensor[0] - shoulder[0], sensor[1] - shoulder[1], sensor[2] - shoulder[2]);
  return { ok: d <= g.reach && d >= g.minReach, stroke: zs - z0, shoulder };
}

/** Time for the arm to move between two sensor poses (s): joint-space move at ~60 deg/s effective + settle. */
export function armMoveTime(dPos: number, dAngRad: number): number {
  return 0.8 + Math.max(dPos / 0.5, dAngRad / (60 * Math.PI / 180));
}
