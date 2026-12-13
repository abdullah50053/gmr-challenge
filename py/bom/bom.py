"""Bill of materials from a system config + the hardware catalog (the same YAML the simulator runs).

    python -m py.bom.bom --system configs/systems/baseline_1u1d2t1c.yaml --out docs/bom

Writes bom.json (machine-readable) and bom.md (table). The PDF is built by py.bom.pdf.
Every line traces to a catalog file: make, model, datasheet, price basis and source.
"""
from __future__ import annotations

import argparse
import json
from collections import Counter, OrderedDict
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]

# one-off items that are not perception sensors or robots but a real deployment needs
# (fiducial counts come from the target layout the simulator uses: src/common/fiducials.ts)
FIDUCIAL_COUNTS = {"floor_target": 5460, "wall_target": 224}
EXTRAS = [
    {"item": "Fiducial network survey (laser tracker / total station service, ~5,700 targets)", "qty": 1, "usd": 18000,
     "basis": "estimate", "source": "metrology service day rates x ~4 days (market estimate, Dec 2026)",
     "notes": "Surveys every target to ~0.5 mm once; the scanners then register to this network."},
    {"item": "Fixed-sensor mounts, PoE switch, cabling (8 lidars)", "qty": 1, "usd": 4500,
     "basis": "estimate", "source": "brackets + industrial PoE switch + Cat6 runs (market estimate, Dec 2026)", "notes": ""},
    {"item": "Mission computer (workstation, RTX-class GPU) + Wi-Fi 6 APs", "qty": 1, "usd": 9000,
     "basis": "estimate", "source": "workstation + 3 enterprise APs (market estimate, Dec 2026)",
     "notes": "Runs detection, planning, registration and fusion."},
    {"item": "On-robot compute (fanless industrial PC per ground unit)", "qty": None, "per": "ground", "usd": 2500,
     "basis": "estimate", "source": "fanless i7 IPC list prices (market estimate, Dec 2026)", "notes": "Sensor drivers, logging (~1.5-2 kg, ground units only)."},
    {"item": "Drone onboard computer (NVIDIA Jetson Orin NX 16 GB module on a compact carrier board)", "qty": None, "per": "drone", "usd": 1100,
     "basis": "estimate", "source": "Orin NX 16 GB carrier-board kit list prices, e.g. Seeed reComputer J4012 (market estimate, Dec 2026)",
     "notes": "~0.2 kg, inside the drone's 2.7 kg payload budget (counted in its ~0.4 kg computer and wiring allowance)."},
    {"item": "Charging docks (MiR Charge 48V for each MiR250; charger dock for the Jackal)", "qty": None, "per": "ground", "usd": 4000,
     "basis": "estimate", "source": "MiR charging station list price (market estimate, Dec 2026)", "notes": ""},
]

# premium items: why a cheaper part would not do (BOM Notes column)
NOTES = {
    "livox_mid360": "Cheapest 360-degree lidar that still detects a 0.3 m part across the hangar; search + coarse map only.",
    "zivid2plus_lr110": "Sub-0.3 mm point precision at ~1.1 m: the only way to meet the 3 mm coverage metric on detail and in pockets.",
    "flir_bfs_pose_cam": "12 MP global-shutter camera reading surveyed targets: gives every scan an absolute 1-2 mm pose with no drift.",
    "faro_focus_premium_max": "Premium: one stop covers tens of m2 at ~3 mm spacing and ~1 mm error, ~30x faster than arm scanning on large surfaces; window scans keep stops under a minute.",
    "mir250": "Certified indoor AMR with safety scanners; carries the lift, arm and the stop-and-go laser scanners.",
    "ewellix_liftkit": "Vertical axis so one arm reaches 0.2-3.2 m without a bigger arm.",
    "ur10e": "1.3 m reach cobot with force limiting (safe near the object); widely integrated with the AMR and lift.",
    "dji_m350": "Premium: tops of tall objects (up to ~17 m) are out of reach for ground units; IP55 enterprise drone, 2.7 kg payload carries one scanner head on a two-axis gimbal.",
    "zivid2plus_m60": "Looks up from the crawler at undersides 0.6-1.5 m off the floor; 570 x 460 mm view at 0.6 m with ~0.1 mm precision.",
    "clearpath_jackal": "250 mm tall UGV that drives under wings, bellies and tables, where a MiR + lift + arm cannot place a scanner looking up.",
    "flir_ptu5": "Points the crawler's scanner up to ~65 deg off vertical with 0.005 deg resolution, so one stop covers several underside patches.",
    "gremsy_t3v3_2axis": "Stabilised pitch for the drone scanner; a fixed mount could not look sideways and up under overhangs.",
    "drone_swap_station": "Automatic battery swaps keep the drone working through long missions without an operator.",
}


def load_catalog():
    cat = {}
    for kind in ("sensors", "platforms", "fiducials"):
        for f in sorted((ROOT / "configs" / kind).glob("*.y*ml")):
            d = yaml.safe_load(f.read_text())
            cat[d["id"]] = {**d, "_kind": kind, "_file": str(f.relative_to(ROOT))}
    return cat


def build(system_file: str):
    sysd = yaml.safe_load(Path(system_file).read_text())
    cat = load_catalog()
    counts: Counter[str] = Counter()
    for s in sysd["sensors"]:
        counts[s["sensor"]] += 1
    for u in sysd["units"]:
        for p in u["platforms"]:
            counts[p] += 1
    for fid, n in FIDUCIAL_COUNTS.items():
        counts[fid] += n
    mobile_units = len(sysd["units"])
    ground_units = sum(1 for u in sysd["units"] if not any(cat.get(p, {}).get("type") == "drone" for p in u["platforms"]))
    lines = []
    for pid, n in counts.items():
        c = cat[pid]
        pr = c["price"]
        lines.append(OrderedDict(
            category="perception sensor" if c["_kind"] == "sensors" else ("fiducial" if c["_kind"] == "fiducials" else c.get("type", "platform")),
            item=c["model"] if c["model"].startswith(c["make"]) else f'{c["make"]} {c["model"]}', id=pid, qty=n, unit_usd=pr["usd"], ext_usd=pr["usd"] * n,
            low=pr.get("low"), high=pr.get("high"), basis=pr["basis"], source=pr["source"],
            datasheet=c.get("datasheet_url", ""), verified=c.get("verified", False), notes=NOTES.get(pid, ""), config=c["_file"]))
    for e in EXTRAS:
        q = e["qty"] if e["qty"] is not None else {"ground": ground_units, "drone": mobile_units - ground_units}.get(e.get("per"), mobile_units)
        if q == 0:
            continue
        lines.append(OrderedDict(category="integration", item=e["item"], id="", qty=q, unit_usd=e["usd"], ext_usd=e["usd"] * q,
                                 low=None, high=None, basis=e["basis"], source=e["source"], datasheet="", verified=False, notes=e["notes"], config=""))
    order = {"perception sensor": 0, "amr": 1, "lift": 2, "arm": 3, "pan_tilt": 3, "drone": 4, "mount": 5, "fiducial": 6, "integration": 7}
    lines.sort(key=lambda l: (order.get(l["category"], 5), -l["ext_usd"]))
    total = sum(l["ext_usd"] for l in lines)
    n_sensors = sum(l["qty"] for l in lines if l["category"] == "perception sensor")
    return {"system": sysd["name"], "description": sysd.get("description", ""), "lines": lines, "total_usd": total, "perception_sensors": n_sensors}


def to_md(b) -> str:
    out = [f'# Bill of materials: {b["system"]}', "", b["description"], "",
           f'Perception sensors: **{b["perception_sensors"]} / 20**. Total: **${b["total_usd"]:,.0f}**', "",
           "| Item | Qty | Unit (USD) | Extended (USD) | Price basis / source | Notes |", "|---|---:|---:|---:|---|---|"]
    for l in b["lines"]:
        src = f'{l["basis"]}: {l["source"]}' + (f' ([datasheet]({l["datasheet"]}))' if l["datasheet"] else "")
        out.append(f'| {l["item"]} | {l["qty"]} | {l["unit_usd"]:,.0f} | {l["ext_usd"]:,.0f} | {src} | {l["notes"]} |')
    out.append(f'| **Total** | | | **{b["total_usd"]:,.0f}** | | |')
    return "\n".join(out) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--system", required=True)
    ap.add_argument("--out", default="docs/bom")
    a = ap.parse_args()
    b = build(a.system)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "bom.json").write_text(json.dumps(b, indent=2))
    (out / "bom.md").write_text(to_md(b))
    print(f'{b["system"]}: {b["perception_sensors"]} perception sensors, total ${b["total_usd"]:,.0f}')


if __name__ == "__main__":
    main()
