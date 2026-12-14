# How industry scans whole aircraft in a hangar, and what we took from it

We surveyed how aerospace manufacturers, maintenance organisations and the US Air Force measure large
airframes and spacecraft structures, then compared each method with our system against the challenge's
scoring (3 mm coverage, time, RMS, cost, at most 20 perception sensors). Before choosing, we measured where our
own system was still losing coverage, so the comparison rests on data and not on taste.

## 1. Where our system was losing coverage

Coverage loss by surface direction (final system before this study, 18 test objects):

| Object | 3 mm coverage | Up-facing surfaces | Side surfaces | **Down-facing surfaces** |
|---|---|---|---|---|
| aircraft_like (006) | 73.4% | 94% | 97% | **33%** |
| scaled 787 (008) | 70.1% | 100% | 90% | **24%** |
| table with undercut (003) | 54.6% | 100% | 98% | **0.5%** |
| machined block (010) | 69.6% | 100% | 88% | **0.3%** |

Tops and sides were essentially solved; nearly all remaining loss was on undersides. Some of it can never
be seen (faces resting on the floor, a shelf 0.2 m above the floor). But wing and belly undersides with
at least 0.6 m of clear space below them were worth up to +5.7 points of mean coverage (+21 to +24
points on the aircraft and table objects).

Instrumenting the view planner showed why the arm units could not reach those undersides. For 81% of
down-facing view candidates, the scanner would sit below the arm's lowest reachable point. Or the
backward-facing pose camera, looking down from 0.3 to 0.6 m, sees too few of the 1 m-spaced floor
targets. A UR10e on a lift is the wrong machine for looking straight up from 0.4 m.

## 2. Methods in use, and how each compares

| Method (who uses it) | What it gives | Against our scoring | Decision |
|---|---|---|---|
| **Drone above + ground robot below** (USAF Robins AFB, Asylon *MARIA*: drone for the top, DroneDog quadruped for "underneath the wings and belly"; Lockheed Martin F-35: drone scanner, ground robot planned for underneath; Air-Cobot: wheeled robot for the lower aircraft, drone for the upper) | Splits the airframe by what each platform can see | This is exactly our gap: we had the drone for the tops but no robot built for the undersides | **Adopted**: underbody crawler |
| **Coarse drone/lidar model, then a high-precision terrestrial laser scanner** (Southampton smart-hangar review, 2025) | Fast bulk coverage from a few stations | Already our architecture: perimeter lidar → plan → TLS stop-and-go → close-range scanners | Already in use |
| **Static scanners at the hangar entry + mobile scanner under the aircraft**, registered on the aircraft's shape (US patents 10,408,606 / 10,663,292, "Quality inspection system") | Fixed coverage plus a mobile under-body pass | Confirms the under-body pass. Shape-based registration would need prior knowledge of the object (we have none) | Under-body pass adopted; registration stays target-based |
| **Laser tracker + 6-DoF scanner** (SpaceX: Leica trackers + Verisurf for Starship tooling; Leica AT960 + AS1 / T-Scan robot cells at GKN and Premium Aerotec for A350) | 0.02–0.1 mm absolute accuracy | Our scan error (~1 mm RMS) is already well under the 3 mm coverage threshold, so the tracker raises only the 10% quality score. Line-scan coverage is slow, the tracker needs line of sight, and it costs ~$150–250k plus 1–2 sensors | Rejected |
| **Laser radar** (NASA KSC Optics Field Metrology Lab; Nikon APDIS at Michoud for Ares tank tooling) | 20 µm + 5 µm/m, no targets needed | 500–1,000 points/s: covering a 787 (~2,100 m²) at 3 mm spacing needs ~200 million points, more than 50 hours | Rejected |
| **Photogrammetry and structured light with coded targets** (NASA Marshall: Orion Stage Adapter; photogrammetry targets on SLS) | Very accurate on targets; structured light for local patches | We cannot put targets on an unknown object. We already use the same principle for poses (coded targets on the floor and walls, surveyed once) | Principle already in use |
| **Visual drone inspection** (Airbus Advanced Inspection Drone: A320 in ~30 min; Donecle, with lidar positioning, used by AFI KLM E&M, JAL and Tarmac Aerosave: general visual inspection in under 2 h) | Images for defects, not 3D metrology | Not a 3D sensor. Our drone carries structured-light scanners instead | Not applicable |
| **Indoor localisation: UWB, motion capture, ceiling cameras** (arXiv 2509.20229, smart-hangar techno-economics) | cm (UWB) to sub-mm (mocap) positioning | UWB is too coarse for 3 mm. Mocap needs many cameras that count against the 20-sensor cap. Our surveyed targets + pose cameras give ~1 mm at the cost of printed targets | Kept ours |

## 3. What we built: the underbody crawler

Following the Air Force and Lockheed pattern (a separate low ground robot for the belly and under the
wings), we added one crawler:

- **Clearpath Jackal J100** (508 × 430 × 250 mm): low enough to drive under wings, bellies and tables
  with at least 0.6 m of clearance, where the MiR250 + lift + arm cannot.
- **FLIR PTU-5 pan-tilt** carrying a **Zivid 2+ M60** (570 × 460 mm view at 0.6 m, 0.3–1.1 m range)
  looking up. Its optical centre sits at a fixed 0.4 m, so the planner generates views at that height and
  scans undersides 0.7–1.5 m up, tilting up to ~65° from vertical.
- **Two pose cameras on the body**, forward and left, read the 1 m wall target panels 10–45 m away.
  Under an object the floor targets are almost useless to a camera 0.3 m up: they are seen at grazing
  angles. The wall panels, though, stay visible underneath. One camera alone gave a weak depth estimate
  (predicted error 2.6–6 mm), so most of its captures failed the 2.5 mm pose gate. With a second camera
  at 90°, each camera's weak axis is the other's strong one.
- The scanner pose = body pose from both cameras (one rigid-rig solve) × the PTU angles, with a 0.02°
  residual PTU calibration error. A body heading is chosen so both cameras are predicted to see wall
  targets through known-free space.

## 4. Results

Same 18 random test objects, one seed, no per-object tuning:

| System | Cost | Coverage @3 mm | @100 mm | Mean time | RMS |
|---|---|---|---|---|---|
| 2 arm units + drone + 2 laser scanners | $734k | 78.9% | 94.9% | 28 min | 1.16 mm |
| 1 arm unit + drone + 2 laser scanners | $599k | 77.0% | 93.4% | 33 min | 1.01 mm |
| 1 arm unit + crawler + drone + 2 laser scanners | $645k | 82.7% | 95.0% | 39 min | 1.03 mm |
| Same + batteries + fleet deconfliction | $645k | 81.5% | 94.4% | 34 min | 1.04 mm |
| One-head drone within its payload | $631k | 81.0% | 94.1% | 31 min | 1.04 mm |
| Laser setups planned to 16 m, collision-safe map rules | $629k | 81.4% | 95.5% | 32 min | 1.25 mm |
| **Submitted: crawler waits for mapped space, shortest stop order** | **$629k** | **84.4%** | **95.9%** | **32 min** | **1.24 mm** |

Earlier rows were run before two datasheet corrections (Zivid LR110 working range 0.7–1.7 m, Zivid 2+ M60 field of view) and a navigation fix. The last row adds battery runtimes and the fleet rule that keeps robots apart (see the write-up); robots now wait for each other, which costs 1.2 points. The one-head row drops the drone's second scanner, which the M350 cannot lift (a two-head M400 gave 81.1%, ~$15k more). The submitted row plans laser setups to 16 m and fixes three ways robots could reach into an obstacle they had only partly seen; it has no object or hangar collisions. The submitted row fixes the crawler retiring when its first plan came back empty (nothing under the object is mapped 10 s into a mission), so it now scans under tanks and vehicles; it also visits each round's stops in the shortest order.

Largest crawler gains (before the fleet rules): aircraft-like 73.4% → 94.0% and 71.4% → 95.0%, table with undercut 54.6% → 69.9%,
scaled 787 70.1% → 78.0% and 85.3% → 91.3%. On an aircraft-like object the crawler's median pose error
was 1.8 mm (arm unit 0.7 mm, drone 1.4 mm, laser scanners 0.4–0.5 mm). On GMR's full-size 787 the gain
is small (74.0% → 74.6% before the fleet rules; 79.8% before the crawler and drone wait fixes, 81.3% as submitted, mostly from the longer laser range): its undersides are 2–5 m up, beyond the crawler's reach.

The cost is time: the crawler makes several hundred small captures on an aircraft, so the mean mission
grows from 28 to 39 min (32 min as submitted; field mean 48 min). We kept it because coverage carries 30% of the score
against time's 20%, and because it is cheaper than the second arm unit it replaced.

Two findings along the way:

- **One body camera was not enough.** With far targets in only one direction, depth is weak: 64% of the
  crawler's captures failed the pose gate. A second camera at 90° cut rejections to 5%.
- **Rig calibration matters at range.** A 0.01° error between the two cameras is 5–8 mm at the far wall
  and biased poses by ~7 mm. We model the rig as calibrated at the dock against the surveyed wall network
  (0.002°), which brought the median error to 1.7 mm.

## Sources

- Southampton review of robotics-aided aircraft inspection toward the smart hangar (Aeronautical Journal, 2025): https://eprints.soton.ac.uk/510155/
- US Air Force / Asylon MARIA at Robins AFB (drone + quadruped): https://www.airandspaceforces.com/robins-air-force-depot-humanoid-robots-faster-aircraft-inspections/ and https://aviationweek.com/mro/emerging-technologies/us-air-force-pairs-robot-dogs-drones-aircraft-inspections
- Lockheed Martin F-35 drone-mounted metrology: https://www.designworldonline.com/drone-mounted-inspection-breaks-barriers-for-f-35/ and https://www.aerospacetestinginternational.com/news/defense/f-35-assembly-inspected-by-drones.html
- Air-Cobot: https://en.wikipedia.org/wiki/Air-Cobot
- Quality inspection system patents (entryway scanners + under-aircraft scanner): https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10408606 and .../10663292
- SpaceX laser tracker metrology (job listings, Verisurf): https://www.verisurf.com/blog/article/spacex-demands-precise-positioning/
- NASA photogrammetry and structured light on SLS/Orion: https://blogs.nasa.gov/Rocketology/tag/3-d-structured-light-scanning/ ; KSC Optics Field Metrology Lab: https://www.nasa.gov/kennedy/partnerships/opticsfieldmetrologylaboratoryofml/
- Nikon APDIS laser radar datasheet: https://industry.nikon.com/en-gb/products/laser-radar/apdis-mv4x0/
- Leica AT960 / LAS-20-8 / robot cells: https://hexagon.com/products/leica-absolute-tracker-at960
- Airbus Advanced Inspection Drone and robots in MRO: https://www.aerosociety.com/news/flying-clinging-and-crawling-using-robots-in-mro/
- Donecle drone inspections: https://aviationweek.com/air-transport/maintenance-training/jal-begins-testing-donecle-drones-aircraft-inspections
- Smart hangar localisation techno-economics: https://arxiv.org/pdf/2509.20229
- Clearpath Jackal: https://clearpathrobotics.com/jackal-small-unmanned-ground-vehicle/ ; FLIR PTU-5: https://oem.flir.com/products/ptu-5/ ; Zivid 2+ M60: https://www.zivid.com/zivid-2-plus-m60
