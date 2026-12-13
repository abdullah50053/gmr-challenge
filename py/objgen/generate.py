"""
Random test-object generator (TRUTH SIDE: these meshes are only ever given to the simulator,
never to the pipeline).

Produces watertight STL meshes of varied classes and sizes at random poses that fit inside the
hangar's clear volume, mirroring the judges' "unknown object, unknown position and orientation".
Classes include small parts, elevated objects on stands, deep undercuts, overhangs, thin
structures and aircraft-like shapes, so we do not overfit to the 787.

usage: python -m py.objgen.generate --n 20 --seed 1 --out objects/train [--classes a,b,...]
"""
from __future__ import annotations
import argparse, json, math, os
import numpy as np
import trimesh
from trimesh import creation as C

# Clear placement volume: 2.5 m from walls (keeps clear of catwalks and docks), below the crane.
XLIM, YLIM, ZMAX = 37.5, 33.5, 19.0


def U(rng, a, b):
    return float(rng.uniform(a, b))


def union(meshes):
    m = meshes[0]
    for o in meshes[1:]:
        m = m.union(o, engine="manifold")
    return m


def diff(a, b):
    return a.difference(b, engine="manifold")


def box(ext, at=(0, 0, 0)):
    m = C.box(extents=ext)
    m.apply_translation(at)
    return m


def cyl(r, h, at=(0, 0, 0), axis="z", sections=48):
    m = C.cylinder(radius=r, height=h, sections=sections)
    if axis == "x":
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
    elif axis == "y":
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    m.apply_translation(at)
    return m


# ---------------- object classes (each returns a mesh whose lowest point is z = 0) ----------------

def small_bracket(rng):
    s = U(rng, 0.15, 0.6)
    t = s * U(rng, 0.08, 0.15)
    a = box((s, s * 0.6, t), (0, 0, t / 2))
    b = box((t, s * 0.6, s * 0.8), (s / 2 - t / 2, 0, s * 0.4))
    m = union([a, b])
    for _ in range(2):
        m = diff(m, cyl(t * 0.8, s * 2, (U(rng, -s / 3, s / 4), 0, s * 0.4), axis="x"))
    return m


def machined_block(rng):
    L, W, H = U(rng, 0.4, 2.0), U(rng, 0.3, 1.5), U(rng, 0.2, 1.0)
    m = box((L, W, H), (0, 0, H / 2))
    m = diff(m, box((L * 0.6, W * 1.2, H * 0.4), (0, 0, H * 0.75)))  # slot (gap)
    m = diff(m, cyl(min(L, W) * 0.15, H * 3, (L * 0.3, 0, 0)))  # through hole
    m = diff(m, box((L * 0.3, W * 0.5, H * 0.3), (-L * 0.25, 0, H * 0.1)))  # undercut pocket at the base
    return m


def tank_on_stand(rng):
    r, L, h = U(rng, 0.5, 2.0), U(rng, 2.0, 8.0), U(rng, 0.8, 2.5)
    body = cyl(r, L, (0, 0, h + r), axis="x")
    caps = [C.icosphere(subdivisions=3, radius=r) for _ in range(2)]
    caps[0].apply_translation((L / 2, 0, h + r))
    caps[1].apply_translation((-L / 2, 0, h + r))
    legs = [box((0.15, 0.15, h + r * 0.5), (sx * L * 0.35, sy * r * 0.7, (h + r * 0.5) / 2)) for sx in (-1, 1) for sy in (-1, 1)]
    return union([body, *caps, *legs])


def table_undercut(rng):
    L, W, H = U(rng, 1.5, 6.0), U(rng, 1.0, 4.0), U(rng, 0.6, 2.0)
    top = box((L, W, 0.08), (0, 0, H))
    legs = [box((0.1, 0.1, H), (sx * (L / 2 - 0.1), sy * (W / 2 - 0.1), H / 2)) for sx in (-1, 1) for sy in (-1, 1)]
    shelf = box((L * 0.9, W * 0.9, 0.05), (0, 0, H * 0.3))
    return union([top, *legs, shelf])


def truss(rng):
    L, H, n = U(rng, 4.0, 15.0), U(rng, 1.0, 3.0), int(rng.integers(4, 10))
    r = U(rng, 0.04, 0.12)
    parts = [cyl(r, L, (0, 0, r), axis="x"), cyl(r, L, (0, 0, H), axis="x")]
    for i in range(n + 1):
        x = -L / 2 + i * L / n
        parts.append(cyl(r, H, (x, 0, H / 2)))
        if i < n:
            p0, p1 = np.array([x, 0, r]), np.array([x + L / n, 0, H])
            d = p1 - p0
            c = cyl(r * 0.8, float(np.linalg.norm(d)))
            c.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], d / np.linalg.norm(d)))
            c.apply_translation((p0 + p1) / 2)
            parts.append(c)
    return union(parts)


def vehicle(rng):
    L, W, H = U(rng, 3.5, 12.0), U(rng, 1.7, 2.6), U(rng, 1.4, 3.5)
    clr = U(rng, 0.2, 0.5)
    body = box((L, W, H * 0.6), (0, 0, clr + H * 0.3))
    cab = box((L * U(rng, 0.25, 0.5), W * 0.95, H * 0.4), (L * U(rng, -0.2, 0.25), 0, clr + H * 0.8))
    wr = clr + 0.15
    wheels = [cyl(wr, 0.3, (sx * L * 0.35, sy * W / 2, wr), axis="y") for sx in (-1, 1) for sy in (-1, 1)]
    return union([body, cab, *wheels])


def aircraft_like(rng):
    """Generic fuselage + wings + tail (not a specific aircraft), with low ground clearance."""
    L = U(rng, 8.0, 40.0)
    R = L * U(rng, 0.045, 0.07)
    clr = U(rng, 0.8, 2.5) * (L / 30)
    zc = clr + R
    fus = cyl(R, L * 0.8, (0, 0, zc), axis="x", sections=64)
    nose = C.icosphere(subdivisions=3, radius=R)
    nose.apply_scale((2.0, 1, 1))
    nose.apply_translation((L * 0.4, 0, zc))
    tail = C.cone(radius=R, height=L * 0.25, sections=64)
    tail.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [0, 1, 0]))
    tail.apply_translation((-L * 0.4, 0, zc))
    span = L * U(rng, 0.8, 1.1)
    chord = L * 0.12
    wing = box((chord, span, R * 0.18), (0, 0, zc - R * 0.5))
    wing.apply_transform(trimesh.transformations.shear_matrix(math.radians(25), [1, 0, 0], [0, 0, 0], [0, 1, 0]) if False else np.eye(4))
    htail = box((chord * 0.6, span * 0.35, R * 0.12), (-L * 0.45, 0, zc))
    fin = box((chord * 0.7, R * 0.12, R * 2.2), (-L * 0.45, 0, zc + R * 1.6))
    nac = [cyl(R * 0.35, chord * 1.2, (chord * 0.3, sy * span * 0.25, zc - R * 1.0), axis="x") for sy in (-1, 1)]
    gear = [box((0.3, 0.3, clr + R * 0.3), (gx, gy, (clr + R * 0.3) / 2)) for gx, gy in ((L * 0.3, 0), (-chord * 0.2, R * 0.8), (-chord * 0.2, -R * 0.8))]
    return union([fus, nose, tail, wing, htail, fin, *nac, *gear])


def overhang_frame(rng):
    """Gantry-like frame: tall posts with a beam, a deep underside to see."""
    W, D, H = U(rng, 3, 12), U(rng, 1.5, 5), U(rng, 2, 8)
    posts = [box((0.3, 0.3, H), (sx * W / 2, sy * D / 2, H / 2)) for sx in (-1, 1) for sy in (-1, 1)]
    beams = [box((W + 0.3, 0.4, 0.5), (0, sy * D / 2, H)) for sy in (-1, 1)]
    deck = box((W, D, 0.15), (0, 0, H - 0.3))
    return union([*posts, *beams, deck])


def scaled_787(rng, path="assets/sample/b787_10.stl"):
    # GMR's sample aircraft, not in the repo: save it from the challenge site's sample-submission page
    import os
    if not os.path.exists(path):
        raise SystemExit(f"scaled_787 needs {path}: save b787_10.stl from the challenge site's sample-submission page")
    m = trimesh.load(path, force="mesh")
    m.apply_scale(U(rng, 0.15, 0.6))
    m.apply_translation((0, 0, -m.bounds[0][2]))
    return m


CLASSES = {
    "small_bracket": small_bracket,
    "machined_block": machined_block,
    "tank_on_stand": tank_on_stand,
    "table_undercut": table_undercut,
    "truss": truss,
    "vehicle": vehicle,
    "aircraft_like": aircraft_like,
    "overhang_frame": overhang_frame,
    "scaled_787": scaled_787,
}


def place(mesh: trimesh.Trimesh, rng, tilt: bool, elevate: float = 0.0) -> tuple[trimesh.Trimesh, dict]:
    """Random yaw (and optional tilt for small parts), random XY that fits the clear volume."""
    for _ in range(200):
        m = mesh.copy()
        yaw = U(rng, 0, 2 * math.pi)
        T = trimesh.transformations.rotation_matrix(yaw, [0, 0, 1])
        if tilt:
            T = T @ trimesh.transformations.rotation_matrix(U(rng, -math.pi, math.pi), [1, 0, 0]) @ trimesh.transformations.rotation_matrix(U(rng, -math.pi, math.pi), [0, 1, 0])
        m.apply_transform(T)
        m.apply_translation((0, 0, -m.bounds[0][2] + elevate))
        ext = m.bounds[1] - m.bounds[0]
        if ext[0] > 2 * XLIM or ext[1] > 2 * YLIM or m.bounds[1][2] > ZMAX:
            continue
        cx = -m.bounds[0][0] - ext[0] / 2 + U(rng, -(XLIM - ext[0] / 2), XLIM - ext[0] / 2)
        cy = -m.bounds[0][1] - ext[1] / 2 + U(rng, -(YLIM - ext[1] / 2), YLIM - ext[1] / 2)
        m.apply_translation((cx, cy, 0))
        return m, {"yaw_deg": math.degrees(yaw), "tilted": tilt, "elevation_m": elevate, "bounds": m.bounds.tolist()}
    raise RuntimeError("could not place object")


def generate(n: int, seed: int, out: str, classes: list[str] | None = None) -> list[dict]:
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(seed)
    names = classes or list(CLASSES)
    manifest = []
    for i in range(n):
        cls = names[i % len(names)] if n >= len(names) else names[int(rng.integers(len(names)))]
        mesh = CLASSES[cls](rng)
        small = cls in ("small_bracket", "machined_block")
        # small parts sometimes sit on an (object-owned) stand: they are part of the object
        elev = 0.0
        if small and rng.random() < 0.4:
            stand = box((0.3, 0.3, U(rng, 0.5, 1.2)))
            stand.apply_translation((0, 0, stand.extents[2] / 2))
            top = stand.bounds[1][2]
            mesh.apply_translation((0, 0, top - mesh.bounds[0][2]))
            mesh = union([stand, mesh])
        mesh, pose = place(mesh, rng, tilt=small and rng.random() < 0.5, elevate=elev)
        path = os.path.join(out, f"{i:03d}_{cls}.stl")
        mesh.export(path)
        manifest.append({"file": path, "class": cls, "area_m2": float(mesh.area), "watertight": bool(mesh.is_watertight), "faces": int(len(mesh.faces)), **pose})
    json.dump(manifest, open(os.path.join(out, "manifest.json"), "w"), indent=1)
    return manifest


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="objects/train")
    ap.add_argument("--classes")
    a = ap.parse_args()
    m = generate(a.n, a.seed, a.out, a.classes.split(",") if a.classes else None)
    for e in m:
        print(f"{e['file']}: area {e['area_m2']:.1f} m2, watertight {e['watertight']}, bounds z {e['bounds'][0][2]:.2f}..{e['bounds'][1][2]:.2f}")
