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
| Detail | 1 × (MiR250 + LIFTKIT + UR10e) with Zivid 2+ LR110 + FLIR Blackfly S pose camera + mast Mid-360 | 3 |
| Undersides | Clearpath Jackal + FLIR PTU-5 with Zivid 2+ M60 looking up + two Blackfly S body pose cameras (forward, left) | 3 |
| Heights | DJI M350 RTK with a downward and an upward gimbal, each Zivid 2+ LR110 + pose camera; Hextronics battery-swap station | 4 |
| Reference | ~5,700 surveyed coded targets (floor stickers, wall and roof panels): not sensors | 0 |

Design rules we kept:

- **Nothing on the interior floor.** A 787 at an unknown pose could hit any pillar, so fixed hardware goes
  only on walls, catwalk edges and the crane runway. Docks sit against walls.
- **Robots carry the precise sensors to the object**, not the other way round. **No part of the system touches the
  object by plan**: every robot drives only on the hangar floor and every sensor scans from a distance (0.3 m minimum
  for the crawler's scanner). Any contact with the object is a collision: it is detected, shown and logged.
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
   second; the surfaces the laser scanners will cover are reserved for them. The underbody crawler plans
   the same way, restricted to down-facing surfaces: its scanner sits at a fixed 0.4 m on the pan-tilt, so
   views are generated at that height, need a traversable cell in its own low navigation grid, and need a
   body heading from which both body cameras are predicted to see wall targets.
5. **Pose estimation.** No ground-truth poses are used. Laser scanner: SE(3) Gauss-Newton target
   registration with outlier rejection. Arm and drone: PnP on the pose camera's target corners, accepted only
   if ≥6 targets, sub-pixel residuals and predicted error < 2.5 mm; then floor-plane refinement. Crawler:
   one rigid-rig PnP over both body cameras gives the body pose; the scanner pose adds the pan-tilt angles.
   Scans with a rejected pose are not fused.
6. **Fusion and output.** A 4 mm hash grid keeps the lowest-noise point per cell. Lidar points are dropped
   wherever precise points exist; hangar points are cropped. Output: binary PLY, `float x y z`, hangar frame.
7. **Fleet deconfliction.** The mission computer knows every robot's commanded path and estimated stop. A
   unit may not drive, fly or stop where it would overlap another robot's track or parking spot while it
   works there; it waits (20 s at a time) or picks another view. Ground robots have right of way: a drone
   that has to wait climbs to 6 m, above every ground robot, and a finished drone lands at once. A view
   blocked by a robot that has finished, or after about 5 minutes of waiting, is given up.
8. **Stop.** When no reachable view adds coverage, or the last 10 minutes added less than 3% new surface.

### The disqualification firewall

The object STL goes only to `src/truth/` (ray casting for sensor simulation, collision checks).
`src/pipeline/` cannot import `truth/` or the file system; an import-graph check and an ESLint rule enforce
this (`npm run check`). The pipeline gets only what real sensors report: ranges along nominal ray directions, pixel
observations of targets, the surveyed target list, our own hardware specs and the hangar map.

## 4. Simulation fidelity

- Ray casting on a BVH of the hangar and object meshes (three-mesh-bvh, ~1 M rays/s per thread).
- Sensor noise from datasheets; noise grows at grazing incidence; returns are lost beyond each product's
  maximum incidence.
- Robot pose errors: AMR localisation ±15 mm / 0.2°, arm calibration residuals, hand-eye calibration error,
  drone hover error 5 cm / 0.3°, residual motion between pose-camera exposure and capture.
- Collisions are checked along every path and at every pose, logged with time and parts, and shown in the
  viewer. Object and hangar: robot body, lift column, arm, scanner head, drone body and gimbals against the
  meshes. Other robots: each unit's occupancy (a cylinder sized from its footprint, wider while the arm is
  out) is recorded over time, and every drive, flight and stop is checked against the others.
- Batteries: each ground unit's runtime is its pack energy divided by the mean draw of the platform and
  everything it powers, plus a 40 W PC (MiR250 1.63 kWh with lift, UR10e, scanner and cameras: about 2.6 h;
  Jackal 270 Wh with pan-tilt, scanner and two cameras: about 2 h; laser-scanner units are limited by the FARO
  battery, 4 h). A MiR unit that would cut into a 10 min reserve drives back to its dock and charges (52 min);
  the Jackal, with a 4 h recharge, docks and ends its part of the mission. The drone flies 25 min per battery with its two-scanner payload, then returns, lands on its
  swap station and takes off again after a 3 min automatic swap.

### Viewer and product models

The web app runs the same mission code in the browser and shows the hangar, the fiducials, every robot
with its manufacturer model, scanner frustums while capturing, laser-scan windows, planned (dashed) and
driven paths, battery swaps and collisions. Models: UR10e (Universal Robots ROS 2 description, with the
official joint offsets and an IK solve per scan pose), MiR250 (DFKI mir_robot), Zivid 2+ (zivid-ros),
Clearpath Jackal (jackal_description), FLIR PTU-5 (ros-drivers flir_ptu, pan and tilt joints from its URDF),
Livox Mid-360 and DJI Matrice 350 RTK (manufacturer STEP files). The LIFTKIT column, FARO Focus body,
FLIR Blackfly S and the swap-station deck have no public model and are built from their datasheet
dimensions (the LIFTKIT with its lift stroke).

## 5. Results

All numbers come from our scorer, which reproduces GMR's published sample result (0.13% at 3 mm,
10.9% at 100 mm). Objects: 18 random test objects (6 families × 3 sizes, random pose and position; see
`py/objgen`) plus GMR's full-size 787 sample. One seed, no per-object tuning.

| System | Mean coverage @3 mm | Mean coverage @100 mm | Mean sim time | Mean RMS |
|---|---|---|---|---|
| Arm units + drone (no laser scanners) | 73.4% | 94.3% | 85 min | 1.78 mm |
| + 2 stop-and-go laser scanners, auto-stop (2 arm units) | 78.9% | 94.9% | 28 min (max 51) | 1.16 mm |
| Same with 1 arm unit (cost cut, $599k) | 77.0% | 93.4% | 33 min | 1.01 mm |
| 1 arm unit + underbody crawler, before fleet rules | 82.7% | 95.0% | 39 min (max 69) | 1.03 mm |
| **Final: same, with batteries and fleet deconfliction ($644,634)** | **81.5%** | **94.4%** | **34 min** (max 73) | **1.04 mm** |

Earlier rows were run before two datasheet corrections (Zivid LR110 working range 0.7–1.7 m, Zivid 2+ M60 field of view) and a navigation fix. The last row is the submitted code. Between the two crawler rows we added what the rules require and the earlier code lacked: battery runtimes for every ground unit, robot-to-robot collision checks, and the fleet-manager rule that keeps robots apart. Robots now wait for each other instead of sharing space; that costs 1.2 points of mean coverage. Across the 18 runs: no collision with the object or the hangar; 10 brief robot-to-robot contacts within our conservative robot envelopes in 5 runs, all detected, drawn and logged.

Full-size 787 (2,128 m² of surface), final system: **72.4% within 3 mm, 91.9% within 100 mm, RMS 1.35 mm, 76 min**,
no collisions
(the arm-and-drone system covered 49% / 80% and hit the 3 h limit). The crawler adds little on the real 787:
its belly and wings are 2–5 m up, above the crawler's ~1.5 m reach, and are covered by the laser scanners and drone. For reference, the published field
mean is 73.8% coverage within 100 mm, 8.2 mm RMS and 48 min.

What the underbody crawler changed (see `docs/RESEARCH.md` for the industry survey that led to it):
by the time the laser scanners were in, tops and sides were 94–100% covered and nearly all remaining loss was on
down-facing surfaces. The crawler scans them from below: aircraft-like objects 73% → 94% and 71% → 95%,
scaled 787 70% → 78% and 85% → 91%, table with undercut 55% → 70%. It costs less than the second arm
unit it replaced, but adds about 11 min of mean mission time (28 → 39 min before the fleet rules; field mean 48 min).

What the laser scanners changed: large surfaces are covered in a few minutes, so the arm and drone units
spend their time only on pockets, edges and tops. Tank on stand 62% → 81% (82 → 19 min), overhang frame
51% → 88% (118 → 36 min), scaled 787 75% → 85% (182 → 46 min).

## 6. Limitations and honest notes

- Faces resting on the floor, and undersides with less than ~0.6 m of clearance below them (a shelf 0.2 m off the floor), cannot be scanned by any unit.
- The crawler's scanner reaches undersides up to ~1.5 m; higher bellies and wings are left to the laser scanners and the drone's upward head.
- Small parts vary by seed (67–89% at 3 mm on the small bracket): only a handful of arm captures are made, and a few pose rejections change the result.
- Some prices are estimates from reseller listings (marked in the BOM) where no list price is published.
