# Rule compliance

Each of the 17 rules on the challenge brief and each submission item, with where to check it.

| # | Rule | How we meet it | Evidence |
|---|---|---|---|
| 1 | Real hardware only | Every robot, platform and sensor is a catalog product: MiR250, Ewellix LIFTKIT, UR10e, Clearpath Jackal, FLIR PTU-5, DJI M350 RTK, Gremsy T3V3 gimbal, Hextronics Atlas battery-swap station, Zivid 2+ LR110 / M60, FLIR Blackfly S, FARO Focus Premium Max, Livox Mid-360. | `configs/platforms`, `configs/sensors` (make, model, datasheet link) |
| 2 | Real specifications | Sensors are simulated from their YAML: FOV, range, resolution, noise (range, angular, per-capture bias and scale), incidence limits. Robots: speeds, accelerations, reach, lift stroke, joint limits (UR10e IK), payload (each carrier's payload budget is checked: the drone carries ~2.3 kg of its 2.7 kg), PTU resolution. Values checked against datasheets (`verified: true`); realistic tolerances, not best case. | `configs/sensors/*.yaml` is the sensor configuration file; `src/hw/schema.ts` |
| 3 | Real batteries | Drone: 25 min per battery with its payload, returns, lands and swaps (3 min). Ground units: runtime = pack energy / mean draw of the platform and everything it powers (MiR250 1.63 kWh, about 2.6 h for the arm unit; Jackal 270 Wh, about 2 h; FARO battery 4 h). Before cutting into a 10 min reserve a MiR unit drives home and charges (52 min); the Jackal (4 h recharge) docks for the rest of the mission. | `src/executor/mission.ts` (`groundBattery`, `executeDroneView`); `runtime_min`, `charges`, `swaps` in each run log |
| 4 | At most 20 perception sensors | 18: 9 Livox Mid-360 (8 fixed, 1 mast), 2 Zivid 2+ LR110, 1 Zivid 2+ M60, 4 Blackfly S pose cameras, 2 FARO Focus. Pan-tilt, lift, arm and fiducials are not sensors. The config loader refuses a system over 20. | `configs/systems/baseline_1u1d2t1c.yaml`; `src/hw/validate.ts` |
| 5 | Any combination of platforms | AMRs with lift and arm, stop-and-go laser scanners, an underbody crawler, a drone, fixed lidars. | write-up section 2 |
| 6 | Any simulator; runs behind the link and locally | Own TypeScript simulator (three.js + three-mesh-bvh). The same mission code runs in the browser (web app) and in Node (`npm run sim`), which writes the PLY. | `web/`, `src/cli/run.ts`, README |
| 7 | No STL shortcuts | The object STL goes only to `src/truth/` (ray casting, collision checks). `src/pipeline/`, `src/common/` and `src/hw/` cannot import `truth/` or the file system: checked by `npm run firewall` and ESLint in `npm run check`. Every output point is a simulated sensor return. | `scripts/check-firewall.ts`, `eslint.config.*` |
| 8 | No ground-truth positions | Poses are estimated: laser scanners by registration on surveyed targets; arm, drone and crawler scanners by PnP on the pose cameras' target observations (with a pose-quality gate). True poses are used only to simulate the sensors and for the log. | `src/pipeline/pnp.ts`, `targetReg.ts`; `pose_err_mm` in the log is diagnostic only |
| 9 | You stitch the cloud | Scans are fused into one world-frame cloud with the estimated poses (4 mm grid, lowest-noise point per cell) and written as binary PLY. | `src/pipeline/fusion.ts`, `src/executor/writePly.ts` |
| 10 | Fully autonomous | One system config and one set of settings for every object; no per-object tuning; the mission stops itself. | `configs/systems/baseline_1u1d2t1c.yaml`; batch over 18 random objects |
| 11 | Do not touch the object | No part touches the object by plan; nothing moves it. Contact with it would be a collision (detected, shown, logged). Object and hangar collisions in the final 18-object batch: none. | write-up section 2; run logs |
| 12 | Code review | Full codebase in the repo; the truth/pipeline boundary is explicit in the directory layout and enforced by `npm run check` (import-graph check + ESLint rule). | `src/truth`, `src/pipeline` |
| 13 | Prices for all hardware | BOM with make, model, price, price basis and source for each item, plus structures (target stickers and panels, mounts, docks, swap station, compute, survey). | `docs/bom/bom.md`, `docs/BOM_and_writeup.pdf` |
| 14 | AI tools permitted | Used. | |
| 15 | Open services permitted | Open-source libraries; static web hosting. | `package.json`, `py/requirements.txt` |
| 16 | Show the real system | Manufacturer or official ROS models for UR10e, MiR250, Zivid 2+, Clearpath Jackal, FLIR PTU-5, Livox Mid-360 and DJI M350. LIFTKIT, FARO Focus, Blackfly S, the Gremsy gimbal and the swap-station deck have no public model and are built from datasheet dimensions. Shown: arm joints, lift stroke, pan-tilt, drone gimbal tilt and attitude, drone take-off, flight, landing and battery swaps, planned (dashed) and driven paths of every mobile unit, scanner and lidar fields of view, every fiducial. | web app; `web/src/models.ts` |
| 17 | Collision detection | Robot parts against the object and the hangar along every path and at every pose; robot against robot over time (`src/truth/fleet.ts`). Each collision is drawn in the viewer and logged with time, unit, part and what it hit. A fleet-manager rule, using commanded paths and estimated stops only, keeps the robots apart. Final 18-object batch: no object or hangar collisions; 26 brief robot-to-robot contacts (inside our conservative robot envelopes) in 6 runs, all detected, drawn and logged. Free-space rules that keep robots out of obstacles they only saw partly (thin legs, unseen undersides) are in write-up section 3. Sensor rays are not blocked by other robots (a stated simulator limitation). | `src/truth/collision.ts`, `src/truth/fleet.ts`, `tests/fleet.test.ts` |

## Submission items

| Item | Where |
|---|---|
| BOM PDF with make, model, price and source; structures with tentative prices | `docs/BOM_and_writeup.pdf` |
| Premium-hardware cost justification in the Notes column | same PDF, BOM table |
| Sensor configuration file (FOV, range, resolution, noise, datasheet link) | `configs/sensors/*.yaml` |
| GitHub repo with full code and local run instructions; local run writes a stitched PLY | README, `npm run sim` |
| Shareable sim link: upload STL, download PLY; live mode with fast-forward (1x to 600x and Max) and a background mode | web app (deployed by the team) |
| System write-up appended to the BOM PDF | `docs/WRITEUP.md` (+ `docs/RESEARCH.md`) |
