# Autonomous hangar scanning system (GMR Hangar Scan Challenge)

An autonomous, simulated scanning system built only from real commercial hardware (18 perception
sensors). It finds an unknown object anywhere in the 80 × 72 m hangar, scans it and writes one
stitched binary PLY in the hangar (world) frame. The object's STL is used only by the simulator's
truth side (ray casting and collision checks); the pipeline never sees it.

- **Local run:** `npm run sim -- --object my_object.stl` → `runs/latest/scan.ply`
- **Web app:** upload an STL, watch the mission (live or in the background, with fast-forward), download the PLY
- **Configs:** every sensor, robot and target is a YAML file with a datasheet link, price and source (`configs/`)
- **BOM + write-up:** `docs/BOM_and_writeup.pdf` (BOM, write-up, the industry survey in `docs/RESEARCH.md` and the rule-by-rule check in `docs/COMPLIANCE.md`)

## Quick start

Requires Node 20+ (and Python 3.11+ only for scoring, batches and the BOM).

```bash
npm ci
npm run sim -- --object web/public/samples/overhang_frame.stl --out runs/frame/scan.ply
```

For the full-size 787, save `b787_10.stl` from the challenge site's sample-submission page into
`assets/sample/` (GMR's files are not in this repo), then:

```bash
npm run sim -- --object assets/sample/b787_10.stl --out runs/787/scan.ply
```

The run prints progress and writes `scan.ply` (binary little-endian, `float x y z`, metres, hangar
frame) plus `scan.run.json` (poses, paths, collisions, timing). No API keys or network access are needed.

The submitted system (`configs/systems/baseline_1u1d2t1c.yaml`) is the default, so `--system` can be
left out. Useful flags: `--max-sim <s>` (sim-time cap, default 10800), `--max-wall <s>` (compute cap,
default 10800; a full-size 787 needs about 6,900 s on an Apple M5 Pro, so slower machines keep some margin), `--seed <n>`, `--hangar <stl>`.

### Web app

```bash
npm run web          # dev server, http://localhost:5173
npm run web:build    # static build in web/dist (deployable to Vercel as-is, see vercel.json)
```

The whole mission runs in a Web Worker in the browser. Points stream to the browser's private file
system (OPFS), so even a 787-sized cloud does not have to fit in memory. `?sample=overhang_frame&autorun=1`
starts a built-in sample straight away.

### Checks

```bash
npm run check        # firewall + typecheck + lint + tests
npm run validate -- configs/systems/baseline_1u1d2t1c.yaml   # sensor cap, mounts, catalog
```

### Scoring and experiments (Python)

```bash
python3 -m venv .venv && .venv/bin/pip install -r py/requirements.txt
.venv/bin/python -m py.score.score --object obj.stl --ply scan.ply           # coverage @3 mm / 100 mm, RMS
.venv/bin/python -m py.objgen.generate --n 18 --seed 1 --out objects/train    # random test objects
.venv/bin/python -m py.experiments.batch --system configs/systems/baseline_1u1d2t1c.yaml --objects objects/train --out runs/exp/NAME
.venv/bin/python -m py.bom.bom --system configs/systems/baseline_1u1d2t1c.yaml --out docs/bom
.venv/bin/python -m py.bom.pdf --bom docs/bom/bom.json --writeup docs/WRITEUP.md docs/RESEARCH.md docs/COMPLIANCE.md --out docs/BOM_and_writeup.pdf
```

The scorer reproduces GMR's published sample numbers (0.13% at 3 mm, 10.9% at 100 mm), so we use
it as a proxy for the judges' metric.

## The system (baseline_1u1d2t1c, 18 perception sensors, $629,214)

| Tier | Hardware | Job |
|---|---|---|
| Search + coarse map | 8 × Livox Mid-360, fixed under the catwalks and on the crane runway beams | Find the object (any size, any pose) in seconds and build the occupancy map for safe planning |
| Bulk surface | 2 × FARO Focus Premium Max on MiR250 + Ewellix LIFTKIT | Stop-and-go laser scans: tens of m² per stop at ~3 mm spacing; pose from surveyed targets |
| Detail and gaps | 1 × MiR250 + LIFTKIT + UR10e with a Zivid 2+ LR110 and a back-facing pose camera (+ mast Mid-360) | Sub-millimetre scans of pockets, edges and what the laser scanner cannot see |
| Undersides | 1 × Clearpath Jackal + FLIR PTU-5 with a Zivid 2+ M60 looking up and two body pose cameras (forward, left) | Drives under wings, bellies and tables (≥ 0.6 m clearance) and scans them from below; pose from the wall target panels |
| Heights | 1 × DJI M350 RTK with a Zivid 2+ LR110 + pose camera on a Gremsy two-axis gimbal; battery-swap station | Tops out of ground reach (up to ~17 m) |
| Global reference | Surveyed coded targets on the floor, walls and roof (not sensors) | Every scan gets an absolute 1–2 mm pose, so nothing drifts across a 60 m object |

Mean over 18 random test objects: **84.4% coverage within 3 mm, 95.9% within 100 mm, 1.24 mm RMS,
32 min** (max 69) (no object or hangar collisions). GMR's full-size 787 sample: **79.8% within 3 mm, 93.4% within 100 mm, 1.66 mm RMS, 111 min**, no collisions (measured before the final crawler and drone wait fixes; a rerun is in progress). Why the crawler is there, and how the alternatives compare, is in `docs/RESEARCH.md`.

## How it works

1. **Detect.** Fixed lidars scan; the known hangar (from its STL) is subtracted and the rest is
   clustered into the object's region. Nearby components are merged (an aircraft splits into fuselage,
   wings, tail).
2. **Map.** A 15 cm occupancy grid (unknown = not safe) and a 10 cm surfel model of the object.
3. **Plan.** The laser scanners pick parking spots by predicted new surface per second (lazy greedy).
   Arm units and the drone run next-best-view planning on what is still uncovered (frontiers, holes,
   faces at grazing angles), with reach, clearance, line-of-sight and target-visibility checks. Paths:
   A* on known-free floor; 3D routes for the drone.
4. **Pose.** Laser scanner: target registration (SE(3) Gauss-Newton). Arm and drone scanners: PnP
   on surveyed targets seen by the pose camera, with an acceptance gate; floor-plane refinement.
   Scans with a weak pose are not fused.
5. **Fuse and stop.** Points go into a 4 mm hash grid that keeps the lowest-noise point per cell. The mission
   ends when no reachable view adds coverage or when the last 10 minutes added under 3% new
   surface.

## Repository layout

```
src/truth/      simulator truth side: object + hangar scene, sensor measurement, collisions (only place the object STL goes)
src/pipeline/   autonomy: detection, occupancy, planners, registration, fusion (cannot import truth/ or fs; enforced)
src/executor/   mission loop bridging the two; config loading; PLY writing
src/common/     shared geometry, sensor patterns, fiducial layout
src/hw/         config schemas and validator (20-sensor cap, mounts, catalog)
configs/        sensors/, platforms/, fiducials/, systems/  (the sensor configuration file deliverable)
web/            browser app (Vite + three.js, mission in a Web Worker)
py/             scorer, object generator, batch experiments, BOM + PDF
tests/          guardrail and regression tests
```

The truth/pipeline firewall is checked by `npm run firewall` and an ESLint rule.
