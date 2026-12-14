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

## 2. Hardware (18 perception sensors)

| Tier | Products | Count toward cap |
|---|---|---|
| Search + coarse map | 8 × Livox Mid-360 (fixed: under the 6 m catwalks, on the crane runway beams) | 8 |
| Bulk surface | 2 × FARO Focus Premium Max on MiR250 + Ewellix LIFTKIT | 2 |
| Detail | 1 × (MiR250 + LIFTKIT + UR10e) with Zivid 2+ LR110 + FLIR Blackfly S pose camera + mast Mid-360 | 3 |
| Undersides | Clearpath Jackal + FLIR PTU-5 with Zivid 2+ M60 looking up + two Blackfly S body pose cameras (forward, left) | 3 |
| Heights | DJI M350 RTK with a Zivid 2+ LR110 + pose camera on a Gremsy two-axis T3V3 gimbal; Hextronics battery-swap station | 2 |
| Reference | ~5,700 surveyed coded targets (floor stickers, wall and roof panels): not sensors | 0 |

Design rules we kept:

- **Nothing on the interior floor.** A 787 at an unknown pose could hit any pillar, so fixed hardware goes
  only on walls, catwalk edges and the crane runway. Docks sit against walls.
- **Every payload fits its carrier.** The drone carries ~2.3 kg (Zivid 1.0 kg, pose camera and lens ~0.15 kg,
  gimbal 0.745 kg, computer and wiring ~0.4 kg) against the M350's 2.7 kg limit. An earlier design put a second
  scanner on an upward gimbal (~4.5 kg), which the M350 cannot lift. We tested the two-head alternative on a DJI
  M400 (6 kg payload, Infinit Drones swap dock): 81.1% vs 81.0% mean coverage at 3 mm over the 18 objects,
  for ~$15k more, so we kept the cheaper one-head M350.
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
   model of the object with normals and "precise coverage" counts. Below 2.1 m a ray clears a cell only if it
   passes within 9 cm of the cell's centre: a ray that clips a corner says nothing about a thin table leg or a
   car floor filling the rest of it. Near the object a ground robot may only drive where its whole column, up
   to its own height, is known free and no cell in it ever returned a hit (an underside nobody saw from below
   still lies under a roof that was seen). The drone, which flies in open air, also accepts off-centre passes
   through cells that never returned a hit.
3. **Laser scanner setups.** Candidate parking spots on known-free floor around and under the object are
   scored by the uncovered surfels each can see within 16 m (incidence, line of sight; FARO range noise there is
   about 0.7 mm, well inside the 3 mm budget). Setups are chosen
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
   that has to wait climbs to 6 m, above every ground robot, and a finished drone lands at once. The drone's dock
   is against the wall under the 6 m catwalk, so it leaves and returns at pad height, 3.5 m straight out from the
   wall, before climbing. A view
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
  the Jackal, with a 4 h recharge, docks and ends its part of the mission. The drone flies 25 min per battery with its ~2.3 kg payload, then returns, lands on its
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
| Same, with batteries and fleet deconfliction (two-head drone, over its payload) | 81.5% | 94.4% | 34 min (max 73) | 1.04 mm |
| One-head drone within its payload | 81.0% | 94.1% | 31 min (max 71) | 1.04 mm |
| Laser setups planned to 16 m, collision-safe free-space rules | 81.4% | 95.5% | 32 min (max 63) | 1.25 mm |
| **Final: crawler waits for mapped space, shortest stop order ($629,214)** | **84.4%** | **95.9%** | **32 min** (max 69) | **1.24 mm** |

Earlier rows were run before two datasheet corrections (Zivid LR110 working range 0.7–1.7 m, Zivid 2+ M60 field of view) and a navigation fix. The last row is the submitted code. Between the two crawler rows we added what the rules require and the earlier code lacked: battery runtimes for every ground unit, robot-to-robot collision checks, and the fleet-manager rule that keeps robots apart. Robots now wait for each other instead of sharing space; that costs 1.2 points of mean coverage. Dropping the drone's second scanner to stay within its payload cost another 0.5 points.

The last step had two parts. Laser-scanner setups are now planned for surfaces up to 16 m away instead of 8 m (FARO range noise at 16 m is about 0.7 mm): +2.5 points mean and slightly shorter missions on the earlier code. We also found three ways the free-space map let robots into the object, all from rays that pass near but not through an obstacle: a crawler touched a 0.11 m table leg and a 787 tyre, and a lift column drove under a car floor 0.64 m up. The map rules in section 3 fix all three. They cost some coverage on parts that sit low (the robots keep further back), so the two changes together net +0.4 points. RMS rose from 1.04 to 1.25 mm because more of the surface now comes from laser scans at longer range. The final step came from watching the web viewer: on a tank or a car the crawler never left its dock. Its first plan comes 10 s into a mission, before any robot has mapped the space under the object, and an empty first plan retired it for good. It now waits at its dock (charging) and plans again every minute while the other robots map, for up to 45 min. The drone had the same fault on the full-size 787: its first routes failed 10 s in, before the fixed lidars had mapped the airspace between its dock and the plane, and it never flew. Both now wait and plan again instead of retiring. Tank on stand 60% → 95%, small bracket 72% → 90%, crawler captures under the vehicles 0–3 → 11–19. We also reorder each round of stops into the shortest route (2-opt and or-opt on the same travel-time model the planner uses; it saves 0–23 min of planned travel per mission, summed over all robots, and does not change which views are taken), and a robot that starts inside a safety margin may now leave only through cells its body clears, never past an obstacle. Final batch: **no collision with the object or the hangar in any of the 18 runs**; 26 brief robot-to-robot contacts within our conservative robot envelopes in 6 of 18 runs, all detected, drawn and logged.

Full-size 787 (2,128 m² of surface), measured before the final crawler and drone wait fixes: **79.8% within 3 mm, 93.4% within 100 mm, RMS 1.66 mm, 111 min**,
no collisions (63.6% / 91.2% / 87 min before the 16 m laser planning and the map fixes; the arm-and-drone system
covered 49% / 80% and hit the 3 h limit). The longer laser range is what helps here: each FARO stop now covers far
more of the fuselage and wings, so the mission keeps adding precise surface for longer before it stops itself. The crawler adds little on the real 787:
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

### What we tried and dropped

Each variant below was run on the same 18 objects and compared object by object with the system it would replace.

| Variant | Change in mean coverage @3 mm | Time | Cost | Decision |
|---|---|---|---|---|
| One laser-scanner unit instead of two | −1.2 points | +2.5 min | −$136k | Kept two: coverage carries 30% of the score |
| No drone | −4.4 points | −4.4 min | −$95k | Kept the drone: tops of tall parts have no other access |
| Floor targets every 1.5 m (sparser network) | −1.3 points, RMS 1.04 → 1.17 mm | +3.3 min | −$23k | Kept the denser network |
| Two-head drone on a DJI M400 | +0.1 points | same | +$15k | Kept the one-head M350 |
| Second drone (20 sensors) | +0.2 points (se 2.9); 787: 72.5% vs 79.8% | +4.6 min | +$95k | Dropped: no gain for the cost |
| Crawler scanner on a vertical + horizontal igus axis (mast) | −0.5 points (se 1.4) | +1.8 min | +$2k | Dropped (see below) |
| No early stop (run until no reachable view adds coverage) | +0.0 to +1.8 points on the 3 weakest objects | up to 2× longer | none | Kept the stop rule |

The mast was built to reach the low undersides the crawler misses (car floors and table tops 15–50 cm up are
40% of the surface still uncovered). The PTU and scanner ride an igus drylin SAW-1040 lead-screw axis (head
0.2–0.45 m above the floor) on the Jackal's front bumper, with an SLW-1040 horizontal axis on its carriage that
slides the head 0.5 m forward under an overhang. It helped where the part sits close to the floor (machined block
+13 points, tables +5 and +8) but lost 8–10 points under aircraft and cars: with the rail and motor the unit is
0.62 m tall and can no longer drive beneath them, so it scans them only from the side. The parts, configs and
viewer model are kept in `configs/platforms/igus_*.yaml` and `configs/systems/experiments/opt_g2_mastext.yaml`.

## 6. Limitations and honest notes

- Faces resting on the floor, and undersides with less than ~0.6 m of clearance below them (a shelf 0.2 m off the floor), cannot be scanned by any unit.
- The collision-safe map rules are conservative: near the object a ground robot will not drive under anything that was ever hit above it. Low, compact parts lose a few points because the arm robot parks further back (small bracket 85% → 72%, tank on stand 73% → 60% in the final batch).
- The crawler's scanner reaches undersides up to ~1.5 m; higher bellies and wings are left to the laser scanners and the drone, whose gimbal looks up to 30° above horizontal.
- Small parts vary by seed (67–89% at 3 mm on the small bracket): only a handful of arm captures are made, and a few pose rejections change the result.
- Some prices are estimates from reseller listings (marked in the BOM) where no list price is published.
- Robots do not block each other's sensor views in the simulation: rays pass through other robots. The fleet
  rules keep robots apart and out of each other's work areas, so the effect is small. We tried modelling it
  (other robots as ray occluders, their returns masked from the cloud), but the masking also removed
  object returns near robots from the navigation map and caused collisions, so we left it out.
