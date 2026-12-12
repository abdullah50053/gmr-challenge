# Hangar Scan Challenge: build plan (rev 2)

Deadline: **Sun 2026-12-13 about 18:30 PST** (48 h window; 2026-12-11 is a Friday).
Target: submit by **Sun 15:30 PST**, keeping 3 h as a buffer.
Rev 1 was written Fri 2026-12-11 19:15 PST. Rev 2 adds the fixes from the user's audit (see the changelog at the end).

---

## 1. What wins points (and what we optimize)

| Criterion | Weight | What drives it | Our lever |
|---|---|---|---|
| Coverage | 30% | Each surface sample needs a cloud point within **3 mm**; the leaderboard also shows coverage within 100 mm | Close-range precise sensors, accurate **absolute** poses, dense output, views into occluded areas |
| Creative hardware | 25% | Smart, cost-effective use of real products | A design that is optimized, not guessed, and justified with data |
| Time to full scan | 20% | Minutes, compared with cost (field mean 48 min) | Parallel units, little travel |
| Presentation | 15% | Sim UI, write-up, video | Polished web viewer, clear write-up |
| Output quality | 10% | RMS error of points within 100 mm | Leave out noisy points; get registration right |

**Core insight:** the sample reached 10.9% coverage within 100 mm but only 0.13% within 3 mm, because it had 20 mm of pose error and thinned the cloud to a 3 cm grid. The 3 mm metric needs (a) close-range sensors with sub-millimetre noise, (b) **absolute** world-frame accuracy of about 1–2 mm across an object up to 68 m long, and (c) about 4 mm effective point spacing. Long-range scanners alone cannot meet (a) in the middle of the hangar: an RTC360 is about 5 mm 3D at 40 m, with about 10 mm spacing.

**Objective:** `J = w1·cov3mm + w2·cov100mm − w3·time − w4·cost − w5·RMS − collision_penalty`. We explore the Pareto front instead of fixing the weights early.

---

## 2. Architecture

```
gmr-challenge/
  core/            TypeScript core, runs in the browser (Web Worker) and in Node (CLI)
    truth/         ONLY place that may read the object STL: raycasting, collision checks, ground-truth logging
    pipeline/      never imports truth/: perception, occupancy, planning, pose estimation, registration, fusion
    executor/      the single bridge: moves robots, asks truth/ for measurements, feeds pipeline/
    hw/            hardware models (kinematics, battery, speeds) loaded from configs
  configs/
    sensors/*.yaml     datasheet specs and noise models with datasheet links (doubles as the "sensor config file")
    platforms/*.yaml   robots, drones, lifts: reach, payload, joint limits, speed, accel, battery, charge time
    systems/*.yaml     a full system = hardware list + mounts + power, i.e. one experiment candidate
  cli/             node CLI: `run --hangar H.stl --object O.stl --system S.yaml --out scan.ply --log run.json`
  web/             Vite + three.js app: STL upload, live playback with fast-forward, PLY download
  py/
    objgen/        random test-object generator (truth side only)
    score/         judge-equivalent scorer + true-pose error analysis (the ONLY consumer of true poses)
    experiments/   orchestrator, Optuna search, results DB (SQLite), reports
    bom/           BOM and write-up PDF generator (from YAML with prices and sources)
  assets/          hangar STL, sample files, product models (glTF/URDF)
```

**Why the core is TypeScript:** the judge link needs STL upload, PLY download, live and background modes, and 120 h of uptime. A static Vercel site with the simulation in Web Workers (`three-mesh-bvh` raycasting) gives this with no backend. The same code runs in Node for the local run and for experiment batches. Python handles object generation, scoring, optimization, analysis and the BOM PDF. If the raycaster becomes the bottleneck, swap it for Rust/WASM behind the same interface.

### Disqualification firewall (Rules 7 and 12)
- `pipeline/` may not import `truth/`. This is enforced by an ESLint `no-restricted-imports` rule and by a CI test that scans the import graph.
- Measurements reach the pipeline only as sensor-frame data plus **estimated** poses with noise.
- **Every runtime decision uses only self-supervised signals:** ICP residual, inlier ratio, overlap, the pose-graph χ² and covariance. That includes keeping or rejecting a registration block, and the planner's choices.
- Ground-truth poses are logged by `truth/` to the run log, and **only `py/score/` reads them**, after the run, for analysis. Nothing in `core/pipeline` or `core/executor` reads them back.
- The write-up and README document this boundary.

### Config validator (runs at load time and fails hard)
- At most **20 perception sensors**. Each commercial product counts as 1. Fiducials and survey targets count as 0. Optical tracking cameras, laser trackers, lidars and depth cameras each count as 1.
- Every hardware item has: make/model, datasheet URL, price plus source, and a 3D model asset.
- Every powered item declares its power source: a battery with runtime and charge time, or wired (AC/PoE). Wired items need cabling and power supply lines in the BOM.
- Mounts must be on allowed surfaces only (see §4) and must not intersect the hangar geometry.

---

## 3. Simulation fidelity (Rules 2, 3, 15–17)

- **Sensor models** come from datasheets with *realistic*, not best-case, tolerances: range noise as a function of distance, angular noise, incidence-angle dropout, min/max range, FOV, resolution, frame or line rate, and edge/mixed-pixel noise.
- **Pose noise:**
  - Platforms: odometry drift models.
  - Fixed sensors: calibration error from target resection (the solve depends on target geometry).
  - Arms: joint encoder error plus calibration error.
  - Every pose the pipeline uses is an estimate.
- **Kinematics:** joint, velocity and acceleration limits, trapezoidal timing, drone attitude, take-off, landing and charger returns.
- **Batteries:** state of charge is tracked for every battery-powered item; swaps and charges cost time. Fixed scanners default to **wired AC/PoE**, which is listed in the BOM, so they have no battery model. A scanner without a wired option, such as the RTC360 on internal batteries, gets a battery and swap model.
- **Collisions:** every step checks robot link meshes (capsules first for speed) against the hangar BVH, the object BVH (truth side) and the other robots. Each hit is shown in the 3D view and logged with time and parts. The planner keeps a margin from unknown space, so the goal is zero collisions.
- **Visuals (Rule 16, every item):** a real product model for **every robot, platform, sensor, fixed scanner, camera, mount and fiducial**. URDF for robots (ROS-Industrial, Universal Robots, Clearpath and similar official sources) and glTF converted from manufacturer CAD (STEP) for sensors. No primitive stand-ins in the final build. Simple shapes are acceptable only as temporary placeholders during development, and a CI check lists any that remain. Joints animate, paths are drawn (planned and actual), FOV frustums show while capturing.

---

## 4. Hardware design space (what the optimizer searches)

**Mount rule:** no fixtures on the interior floor. The object can be as large as a 787 at an unknown pose (about 4.3 m clearance to the catwalks), so a pillar could intersect it. Fixed mounts go only on **walls, catwalk edges (z = 6 and 12 m), crane runway beams (z ≈ 20 m), the parked crane bridge (as a static structure) and the roof underside**. Verified in the STL: there are no roof trusses; the roof is a plain gable with the ridge at z = 31, and the crane structure is at x ≈ −12. Mobile units start from a staging or charging bay against a wall.

| Role | Candidates | Notes |
|---|---|---|
| **Detection and coarse map** (cheap, fixed, perimeter) | **Livox Mid-360** (about $750), Ouster OS0/OS1, industrial RGB cameras | Finds the object in under 10 s, gives an occupancy map for safe planning and covers within 100 mm. Noise is about 2 cm, so these points do not go into the 3 mm output. Non-repetitive scanning builds up density over time, which helps detect small parts |
| **Global metrology reference** (keeps absolute error at 1–2 mm across 68 m) | (a) **surveyed fiducial network** on walls and catwalks with a pose camera on each mobile unit, (b) **laser tracker** (Leica AT960 + T-Mac 6-DoF, premium, counts as 1 sensor), (c) 1–3 TLS (RTC360 / FARO Focus) as a reference cloud for ICP | Without this, chaining close-range scans drifts by several mm over a large object and 3 mm coverage collapses. The optimizer chooses among a/b/c |
| **Close-range precision scanners** (produce the output points) | Zivid 2+ (M60/M130/LR110), Photoneo MotionCam-3D, LMI Gocator line profilers | 0.1–0.5 mm noise at 0.5–2 m |
| **Mobile platforms** (carry the precision scanners) | **Low-profile AMR + cobot** (e.g. MiR/OTTO/Clearpath + UR10e/UR20, or FANUC CRX), **telescopic or mast lift** for heights (vertical mast on an AMR, Genie/JLG-class platform), **inspection drone** for tops and tails (Flyability Elios 3, Skydio X10, DJI Matrice 350), Spot + Arm as a premium option | A wheeled AMR + cobot costs far less than Spot and fits under low bellies. The lift or drone covers tops up to 17 m+ |

**Baseline hypothesis (to validate with experiments):**
- **Tier 1:** 4–8 Mid-360 on the perimeter (walls, catwalks, runway) for detection, the occupancy map and 100 mm coverage.
- **Tier 2:** 2–4 AMR + cobot units, each with a Zivid, plus 1 lift- or drone-borne scanner for upper surfaces.
- **Global reference:** a fiducial network. A laser tracker or 1–2 TLS units are tested as premium alternatives.

Total perception sensors: about 8–15, under the cap of 20.

---

## 5. Pipeline (test time, the object is unknown)

1. **Detect:**
   - Perimeter lidars sweep. Subtract the known hangar (from the hangar STL, which is allowed). Cluster what remains to get the object region of interest (ROI).
   - **Small-part guarantee:** before the run, compute the minimum hit density over the whole floor volume within the detection time budget. If no cluster passes the threshold, a mobile unit runs a **systematic floor search sweep** with a close-range sensor. A 0.3 m part at 40 m with 2–5 hits must not be missed or dismissed as noise.
2. **Map (kept lean):** a sparse voxel occupancy grid (hashed, 10–15 cm) built from sensed rays only; unknown space is treated as occupied for planning. Frontier and hole extraction uses the voxel grid together with the fused-points hash. **No TSDF.**
3. **Plan:**
   - Mobile units use next-best-view (NBV) planning: candidate views are scored by expected new surface (frontiers and holes) at the target density, minus travel time and battery cost. Selection is greedy and submodular, with views assigned to units in parallel.
   - Paths come from A* / RRT-Connect in sensed-free space with a clearance margin. Arm poses come from IK with joint limits.
4. **Pose estimation:**
   - AMR: odometry with noise, then fiducial pose-camera resection or laser-tracker 6-DoF, depending on the configuration.
   - Arm: forward kinematics plus calibration error.
   - Fixed sensors: target resection.
5. **Registration (kept lean, in TypeScript):**
   - Point-to-plane ICP per block on a **voxel-hashed** neighbour lookup.
   - A small **Gauss-Newton SE(3) pose graph** (6×6 block solves; 10–200 keyframes take milliseconds) joining ICP edges, fiducial and tracker absolute factors, and odometry priors.
   - Keep or reject blocks using only residuals, inlier ratio, overlap and χ² (see §2).
6. **Fusion and output:**
   - Points stream into a spatial hash (chunked `Float32Array`s). Each cell keeps the lowest-noise points up to a per-cell budget, giving an **effective spacing of about 4 mm**. A triangular lattice at 4 mm has a maximum gap of 2.3 mm, which leaves about 0.7 mm for noise and pose error. Real scan points are not a perfect lattice, so we do not run at the 5 mm theoretical limit (2.89 mm gap, no margin).
   - Crop the hangar using the hangar STL and remove outliers.
   - Drop high-noise points (for example lidar points) wherever precise points exist, which protects RMS.
   - Write a binary PLY with `x y z` float32 and an optional `uchar sensor` tag.

### Output size vs browser memory (measured math for a 787, 2128 m²)

| Spacing (hex) | Max gap | Points | PLY (12 B/pt) |
|---|---|---|---|
| 4 mm | 2.31 mm | 154 M | 1.84 GB |
| 5 mm | 2.89 mm | 98 M | 1.18 GB |

Even at 5 mm, a 787 is about 1.2 GB, which is too much to hold in a browser worker. So:
- **Local CLI (Node):** full density with streaming PLY writes; no memory problem.
- **Browser (rev 3, OPFS pattern):**
  - The worker streams fused `Float32Array` chunks into the **Origin Private File System** (`createSyncAccessHandle`, which works in a dedicated worker on Chrome, Edge, Firefox and Safari), so the cloud never sits in RAM.
  - The point count is known only at the end, and `showSaveFilePicker` needs a user click, so the header is not patched in place. When the judge clicks **Download PLY**, we build `new Blob([headerWithExactN, opfsFile])`. An OPFS `File` is backed by disk, so this does not copy it into memory, and the download is a blob URL.
  - If OPFS is unavailable, an adaptive density cap (default 40 M points) applies and the report says so.
- **PLY format is strictly standard:** `format binary_little_endian 1.0`, `float x`, `float y`, `float z`. The sensor tag goes in a separate optional file (`scan_sensors.bin`), not in the judged PLY. A test round-trips the output through Open3D, trimesh and plyfile.
- Small and medium objects (the likely majority of the 10 tests) fit at full density everywhere.

---

## 5b. Implementation guardrails (rev 3)

**Global reference and the sensor cap**
- Every pose camera, tracking camera, laser tracker, lidar and depth camera is **1 sensor**, and the validator counts them automatically. Example: 4 AMR × (Zivid + pose camera) + 6 Mid-360 = 14.
- **The fiducial sensor model is realistic:** PnP uses corner noise of 0.2–0.5 px, the real camera intrinsics, and blur and incidence effects. A 30 cm tag at 30 m gives more than 10 mm translation error, and the simulation must show that rather than hide it.
- **Target design:** large coded or retroreflective targets (0.8–1.2 m) on walls, catwalk faces, the crane and the roof underside, laid out so a mobile unit sees **several wide-baseline targets at 5–15 m** from anywhere it works. Target positions come from a survey, with survey error modelled.
- The experiments measure the absolute error, and the optimizer decides whether 1–2 TLS units or a laser tracker are needed for 787-scale objects.

**Coordinate frame**
- Everything is in metres, **Z-up**, with the floor at z = 0, matching the hangar STL and the output PLY.
- `THREE.Object3D.DEFAULT_UP.set(0, 0, 1)` is set on day 1. No display rotations: the scene stays in world coordinates and the camera's up vector is Z.
- A test checks that an exported PLY point equals its world-frame coordinate exactly.

**Staging and fleet placement**
- Docks and chargers sit **within about 1.5 m of a wall**, under the z = 6 m catwalk overhang where possible. Drone docks can sit **on the catwalks** (z = 6 or 12 m).
- At start-up, the executor checks the staging area against the detection result. If an object occupies a dock's exit corridor, that unit replans its exit or stays out of the run; it never drives through the object.

**Occlusion between robots**
- `truth/` raycasts against hangar + object + **every robot's current link meshes**. Each robot has its own BVH, refit when it moves, and is treated as a dynamic occluder. A sensor never sees through another robot.
- Robots in view are segmented out of the scans by their known self-geometry. This is allowed: it uses our own robots' estimated poses, not ground truth.

**Object assumptions**
- Do not assume the object sits flush on z = 0. The generator includes **objects on stands, elevated parts, overhangs and deep undercuts**.
- **Floor removal is tight:** remove only points within about 3 mm of the known floor plane from the hangar STL, not 25 mm as the sample did. Otherwise the object's lower edges and contact surfaces are thrown away.
- NBV planning treats undersides of elevated objects as first-class targets.

**Packaging**
- The BOM + write-up PDF stays **under 10 MB**. Premium justifications go **only in the Notes column**.
- glTF product models are **Draco-compressed, under 10 MB in total**, and lazy-loaded on Vercel.
- The local CLI runs from a **clean clone** with `npm ci && npm run sim -- --object X.stl`: no API keys, no manual steps. CI checks this on a fresh checkout.

---

## 6. Experiment system

- **Test-object generator (Python, truth side):** procedural boxes with cavities and overhangs, cylinders and tanks, brackets and small parts (down to about 0.2 m), trusses, wing and fuselage lofts, vehicle shapes, and scaled or cropped 787 variants. Random position, yaw and tilt in the free floor volume; overlap with the hangar is rejected; objects are tagged by size class and seeded.
- **Scorer:** Poisson-disk surface samples, a KD-tree, coverage at 3 mm and 100 mm, RMS within 100 mm, a per-region breakdown, plus time, cost and collisions from the log. True-pose error analysis lives here only.
- **Orchestrator:** runs (system × object) in parallel, stores results in SQLite, and produces Pareto plots and failure galleries.
- **Search:**
  1. **Fixed-sensor placement:** max-coverage / set-cover with greedy plus an ILP (OR-Tools) over the allowed mount lattice, across a distribution of training objects.
  2. **Hardware mix and parameters:** Optuna multi-objective search (NSGA-II / TPE) over the counts and types of each tier, the global reference option, NBV budgets and the density target.
  3. A **held-out set of unseen object classes**, mirroring the judges' 10 unseen objects.
- **Compute:** the Mac for quick sweeps; Colab Pro for large sweeps (Node and Python both run there).

---

## 7. Web app (judge-facing link), built early and grown in steps

- Vite + three.js on Vercel. The judge uploads an STL (the hangar is preloaded). The simulation runs in a Web Worker.
- **Live mode:** 3D robots with joint animation, paths, FOV frustums, fiducials, the point cloud growing, a coverage heatmap and collision markers, and a timeline with 1× to 500× fast-forward.
- **Background mode:** run headless at full speed, then stream the PLY to disk plus a run report (collisions, timings, sensor list).
- A **thin version ships right after the first baseline** (upload → worker sim → hangar + cloud view → PLY download) so browser memory or deployment problems show up early.

---

## 8. Deliverables mapping

| Required | Produced by |
|---|---|
| GitHub repo + local run that writes a PLY | `cli/` + README (`npm run sim -- --object X.stl`) |
| Shareable sim link, live 120 h | `web/` on Vercel (static) |
| BOM PDF + premium-hardware notes + write-up | `py/bom/` from `configs/*.yaml` (prices and sources from web research) |
| Sensor config file with datasheet links | `configs/sensors/*.yaml` → `sensor_config.yaml` |
| Collision detection and display | `truth/collision` + viewer markers + run log |
| Demo video (optional) | screen recording of the web app |

---

## 9. Schedule (PST; ★ = milestone)

| Window | Phase | Output |
|---|---|---|
| **Fri** 19:30–23:30 | P0 Scaffold + P1a core | Repo, firewall lint/CI, config validator, BVH raycaster, PLY streaming I/O, Python scorer, object generator |
| **Sat** 00:00–05:00 (you sleep) | P1b baseline | Perimeter lidar + one AMR+cobot+Zivid unit, detection, occupancy, simple NBV, fiducial pose estimation, ICP + pose graph, fusion. ★ **First scored baseline** (787 + 20 random objects) |
| **Sat** 05:00–08:00 | P1c thin web app | Upload → worker sim → view → streamed PLY; deploy to Vercel. ★ **Link live (thin)** |
| **Sat** 08:00–14:00 | P2 Optimize v1 | Placement ILP, Optuna sweeps, Pareto front; choose the global-reference option and unit counts |
| **Sat** 14:00–22:00 | P3 Full system | Lift or drone tier, multi-unit coordination, batteries, collisions, small-part search fallback, real product models. ★ **Full pipeline v1** |
| **Sat** 22:00–**Sun** 04:00 (you sleep) | P4 Web polish + experiments v2 | Live mode with all visuals and fast-forward, background mode, report; Colab sweeps on the full system; held-out validation |
| **Sun** 04:00–12:00 | P5 Docs | Price research, BOM PDF, sensor config, write-up, README, demo video |
| **Sun** 12:00–15:30 | P6 Final checks + submit | Clean-clone local run, link run, firewall CI green, submit |
| **Sun** 15:30–18:30 | Buffer | |

**Cut lines if behind** (in this order): drop the drone or lift tier → drop the laser-tracker and TLS options → one mobile unit type only → a smaller experiment sweep → simplify background mode. **Never cut:** the firewall, the config validator, collision detection, real models, the web link, or the BOM.

---

## 10. Risks

| Risk | Mitigation |
|---|---|
| 3 mm vs 100 mm metric ambiguity | Report both; design for 3 mm |
| Absolute drift over large objects | A global reference (fiducials, tracker or TLS) in the pose graph; measured in experiments |
| Browser out-of-memory on very large objects | File System Access API streaming; adaptive cap as a fallback; full density in the CLI |
| Small parts missed | Detection-density check plus a floor-sweep fallback |
| Too much maths in TypeScript | Lean stack: voxel hash, point-to-plane ICP, small Gauss-Newton pose graph; no TSDF or full bundle adjustment |
| Product models and licences | Official URDFs and manufacturer STEP → glTF; record sources |
| Overfitting to the 787 | Held-out object classes |
| Firewall accidents | Lint rule, import-graph test, true poses read only by `py/score` |

---

## 11. Decisions

1. **Overhead crane:** treated only as static hangar geometry. It can be used as a mount surface, not as a moving system.
2. **No interior-floor fixtures.**
3. **Laser tracker and TLS:** premium options for the optimizer, not part of the baseline.
4. **Metric weighting:** optimize the Pareto front; the final pick favours 3 mm coverage, then time, then cost.

---

## Changelog
- **Rev 3 (user review):**
  - Added §5b guardrails: pose cameras counted toward the cap; realistic PnP noise with large wide-baseline targets.
  - OPFS streaming with an exact header written at download time (no header patching; user click for download).
  - Strictly standard xyz PLY with sensor tags in a separate file.
  - Z-up everywhere.
  - Docks within 1.5 m of walls or on catwalks.
  - Robots raycast as dynamic occluders.
  - Elevated-object support and tight 3 mm floor removal.
  - Packaging limits (PDF under 10 MB, Draco models, clean-clone CLI).
- **Rev 2 (user audit):**
  - Days of the week corrected (Fri/Sat/Sun).
  - No floor pillars; mount surfaces verified against the STL.
  - Runtime gating uses only self-supervised metrics; true poses are read only in `py/score`.
  - Rule 16 models required for every sensor, mount and fiducial.
  - Wired-power or battery modelling for scanners.
  - Hard validator for the 20-sensor cap.
  - Tier 1 is now cheap perimeter lidars; the precise points come from close-range mobile scanners.
  - Added a **global metrology reference** to stop absolute drift. This was not in the audit, but without it the close-range approach fails the 3 mm requirement on large objects.
  - Spacing target is 4 mm, not 5 mm, to leave a noise margin.
  - Browser memory: the audit's 5 mm spacing is still about 1.2 GB for a 787, so the browser streams the PLY to disk and has an adaptive cap.
  - Small-part fallback added; the TypeScript maths is kept lean; the thin web app moved to Sat morning.
