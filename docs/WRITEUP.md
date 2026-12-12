# Write-up: autonomous hangar scanning system

## 1. Problem and what we optimized

The object is unknown: anything from a small bracket to a full 787, at any pose in an 80 × 72 m hangar.
The judged output is one stitched point cloud in the hangar frame. A surface point counts as covered only
if a cloud point lies within **3 mm**. That threshold drives everything:

- **Sensor noise must be sub-millimetre**, so the output points come from close-range structured light
  (Zivid 2+) and a metrology-grade laser scanner (FARO Focus Premium Max) at short range. Lidars only
  search and map.
- **Absolute pose error must be ~1–2 mm across a 60 m object.** Chaining scans with ICP drifts by
  centimetres over that distance. So every scan is registered to a **surveyed target network**: the
  laser scanner measures targets directly; arm and drone scanners carry a back-facing pose camera that
  solves PnP on the targets at the moment of capture.
- **Point spacing must be ~4 mm or better**, so the fused cloud keeps the lowest-noise point per 4 mm cell.

Time is the second lever (20%). A Zivid capture covers ~1 m²; a large aircraft has thousands of m². The
laser scanners do the bulk of the surface in stop-and-go setups (tens of m² per stop), and the precise
units only fill gaps. The mission also stops itself when new coverage dries up.

## 2. Hardware (20 perception sensors)

| Tier | Products | Count toward cap |
|---|---|---|
| Search + coarse map | 8 × Livox Mid-360 (fixed: under the 6 m catwalks, on the crane runway beams) | 8 |
| Bulk surface | 2 × FARO Focus Premium Max on MiR250 + Ewellix LIFTKIT | 2 |
| Detail | 2 × (MiR250 + LIFTKIT + UR10e) with Zivid 2+ LR110 + FLIR Blackfly S pose camera + mast Mid-360 | 6 |
| Heights | DJI M350 RTK with a downward and an upward gimbal, each Zivid 2+ LR110 + pose camera; Hextronics battery-swap station | 4 |
| Reference | ~5,700 surveyed coded targets (floor stickers, wall and roof panels): not sensors | 0 |

Design rules we kept:

- **Nothing on the interior floor.** A 787 at an unknown pose could hit any pillar, so fixed hardware goes
  only on walls, catwalk edges and the crane runway. Docks sit against walls.
- **Robots carry the precise sensors to the object**, not the other way round. Nothing touches or moves the object.
- **Every product is real** and modelled from its datasheet: FOV, range, resolution, noise (range, angular,
  per-capture bias and scale), incidence dropouts, speeds, reach, lift stroke, battery runtime and swap time.

## 3. Autonomy pipeline

1. **Detection.** Fixed lidars scan for 10 s. Points explained by the hangar model (from its STL, which is
   allowed) are removed; the rest are clustered. Components within 3 m of the largest are merged, because an
   aircraft splits into fuselage, wings and tail.
2. **Map.** A 15 cm occupancy grid built only from sensed rays (unknown space is unsafe) and a 10 cm surfel
   model of the object with normals and "precise coverage" counts.
3. **Laser scanner setups.** Candidate parking spots on known-free floor around and under the object are
   scored by the uncovered surfels each can see within 8 m (incidence, line of sight). Setups are chosen
   lazily and greedily by predicted gain per second. Each scan is a window around that surface, at the
   coarsest product resolution that still gives ~3 mm spacing.
4. **Next-best-view for the precise units.** Targets are uncovered surfels and frontier cells. Candidate
   views are reachable (lift + arm inverse kinematics, or a drone hover point), collision-free in the
   occupancy map, and predicted to see at least 6 targets for the pose camera. Views are picked by gain per
   second; the surfaces the laser scanners will cover are reserved for them.
5. **Pose estimation.** No ground-truth poses are used. Laser scanner: SE(3) Gauss-Newton target
   registration with outlier rejection. Arm and drone: PnP on the pose camera's target corners, accepted only
   if ≥6 targets, sub-pixel residuals and predicted error < 2.5 mm; then floor-plane refinement. Scans with a
   rejected pose are not fused.
6. **Fusion and output.** A 4 mm hash grid keeps the lowest-noise point per cell. Lidar points are dropped
   wherever precise points exist; hangar points are cropped. Output: binary PLY, `float x y z`, hangar frame.
7. **Stop.** When no reachable view adds coverage, or the last 10 minutes added less than 3% new surface.

### The disqualification firewall

The object STL goes only to `src/truth/` (ray casting for sensor simulation, collision checks).
`src/pipeline/` cannot import `truth/` or the file system; an import-graph check and an ESLint rule enforce
this in CI. The pipeline gets only what real sensors report: ranges along nominal ray directions, pixel
observations of targets, the surveyed target list, our own hardware specs and the hangar map.

## 4. Simulation fidelity

- Ray casting on a BVH of the hangar and object meshes (three-mesh-bvh, ~1 M rays/s per thread).
- Sensor noise from datasheets; noise grows at grazing incidence; returns are lost beyond each product's
  maximum incidence.
- Robot pose errors: AMR localisation ±15 mm / 0.2°, arm calibration residuals, hand-eye calibration error,
  drone hover error 5 cm / 0.3°, residual motion between pose-camera exposure and capture.
- Collisions (object, hangar, other robots) are checked along every path and at every pose, logged with time
  and parts, and shown in the viewer.

## 5. Results

*(filled in from the final batch run)*

## 6. Limitations and honest notes

- Faces resting on the floor and undersides lower than the Zivid's 0.5 m minimum range cannot be scanned by any unit.
- Some prices are estimates from reseller listings (marked in the BOM) where no list price is published.
