"""Convert manufacturer models (assets/models_src, not committed: see SOURCES below) into compact
Z-up GLB files for the web viewer (web/public/models).

    python -m py.models.convert

SOURCES (downloaded 2026-12-12):
  UR10e visual meshes + kinematics: github.com/UniversalRobots/Universal_Robots_ROS2_Description (BSD-3-Clause)
  MiR250 base: github.com/DFKI-NI/mir_robot mir_description/meshes/visual/mir_250_base.stl (BSD-3-Clause)
  Zivid 2+: github.com/zivid/zivid-ros zivid_description/meshes/visual/zivid_2_plus.stl (BSD-3-Clause)
  DJI Matrice 350 RTK: dji.com download center, "Matrice 350 RTK - 3D Model" (STEP)
  Livox Mid-360: livoxtech.com download center, "Mid-360 3D Model" (STEP)
  Clearpath Jackal J100: github.com/jackal/jackal jackal_description/meshes (jackal-base, jackal-wheel,
    jackal-fender .stl; BSD-3-Clause), placed with the offsets in jackal_description/urdf/jackal.urdf.xacro
  FLIR PTU-5: github.com/ros-drivers/flir_ptu flir_ptu_description/meshes (flir-ptu5-base, -pan, -tilt .stl;
    BSD-3-Clause), joints from flir_ptu_description/urdf/ptu5.urdf.xacro
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import trimesh
from trimesh.transformations import euler_matrix

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "assets" / "models_src"
OUT = ROOT / "web" / "public" / "models"
D = np.pi / 180

# UR10e visual mesh offsets (visual_parameters.yaml): xyz, rpy
UR_OFFSETS = {
    "base": ((0, 0, 0), (0, 0, 180 * D)),
    "shoulder": ((0, 0, 0), (0, 0, 180 * D)),
    "upperarm": ((0, 0, 0.1762), (90 * D, 0, -90 * D)),
    "forearm": ((0, 0, 0.0393), (90 * D, 0, -90 * D)),
    "wrist1": ((0, 0, -0.135), (90 * D, 0, 0)),
    "wrist2": ((0, 0, -0.12), (0, 0, 0)),
    "wrist3": ((0, -0.0005, -0.1168), (90 * D, 0, 0)),
}
Y_UP_TO_Z_UP = euler_matrix(90 * D, 0, 0)


def simplify(m: trimesh.Trimesh, faces: int) -> trimesh.Trimesh:
    if len(m.faces) <= faces:
        return m
    import fast_simplification

    v, f = fast_simplification.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32), target_reduction=1 - faces / len(m.faces))
    return trimesh.Trimesh(v, f, process=True)


def colored(m: trimesh.Trimesh, rgb) -> trimesh.Trimesh:
    m = m.copy()
    m.visual = trimesh.visual.ColorVisuals(m, face_colors=np.tile(np.array([*rgb, 255], np.uint8), (len(m.faces), 1)))
    return m


def parts(scene_or_mesh) -> list[tuple[trimesh.Trimesh, tuple]]:
    """meshes with their (approximate) colours, transforms applied"""
    if isinstance(scene_or_mesh, trimesh.Trimesh):
        return [(scene_or_mesh, (190, 195, 200))]
    out = []
    for name in scene_or_mesh.graph.nodes_geometry:
        T, g = scene_or_mesh.graph[name]
        m = scene_or_mesh.geometry[g].copy()
        m.apply_transform(T)
        c = (190, 195, 200)
        try:
            mat = m.visual.material
            bc = getattr(mat, "baseColorFactor", None) if mat is not None else None
            if bc is None and mat is not None:
                bc = getattr(mat, "diffuse", None)
            if bc is not None:
                c = tuple(int(x) for x in np.array(bc)[:3])
        except Exception:
            pass
        out.append((m, c))
    return out


def save(meshes: list[tuple[trimesh.Trimesh, tuple]], name: str, faces: int):
    total = sum(len(m.faces) for m, _ in meshes)
    sc = trimesh.Scene()
    for i, (m, c) in enumerate(meshes):
        share = max(200, int(faces * len(m.faces) / max(total, 1)))
        sc.add_geometry(colored(simplify(m, share), c), node_name=f"{name}_{i}")
    p = OUT / f"{name}.glb"
    sc.export(p)
    b = sc.bounds
    print(f"{name}: {sum(len(g.faces) for g in sc.geometry.values())} faces, {p.stat().st_size / 1e3:.0f} kB, bounds {np.round(b, 3).tolist()}")
    return b.tolist()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    info = {}
    for link, (xyz, rpy) in UR_OFFSETS.items():
        sc = trimesh.load(SRC / f"ur10e_{link}.dae")
        T = euler_matrix(*rpy, axes="sxyz")
        T[:3, 3] = xyz
        ps = []
        for m, c in parts(sc):
            m.apply_transform(T)
            ps.append((m, c))
        info[f"ur10e_{link}"] = save(ps, f"ur10e_{link}", 5000)
    m = trimesh.load(SRC / "mir_250_base.stl")
    info["mir250"] = save([(m, (120, 124, 130))], "mir250", 8000)
    m = trimesh.load(SRC / "zivid_2_plus.stl")
    info["zivid2plus"] = save([(m, (70, 74, 82))], "zivid2plus", 3000)
    for src, name, faces, col in [("mid360_raw.glb", "mid360", 4000, (40, 42, 46)), ("m350_rtk_raw.glb", "m350", 40000, (60, 62, 66))]:
        sc = trimesh.load(ROOT / "assets" / "models_src" / src)
        ps = []
        for mm, c in parts(sc):
            mm.apply_transform(Y_UP_TO_Z_UP)
            ps.append((mm, c if c != (190, 195, 200) else col))
        info[name] = save(ps, name, faces)
    info.update(jackal_and_ptu())
    (OUT / "models.json").write_text(json.dumps(info, indent=1))


def jackal_and_ptu() -> dict:
    """Jackal in a ground frame (z = 0 on the floor, origin under base_link); PTU-5 pan and tilt links in
    their own joint frames (pan link: z up from the base flange; tilt link: origin on the tilt axis)."""
    info = {}
    ground = 0.098 - 0.0345  # wheel radius - wheel_vertical_offset: base_link height above the floor
    def T(xyz=(0, 0, 0), rpy=(0, 0, 0)):
        M = euler_matrix(*rpy, axes="sxyz")
        M[:3, 3] = xyz
        return M
    ps = []
    m = trimesh.load(SRC / "jackal-base.stl")
    m.apply_transform(T((0, 0, ground - 0.0655), (90 * D, 0, 90 * D)))
    ps.append((m, (40, 42, 46)))
    for sx in (1, -1):
        for sy in (1, -1):
            w = trimesh.load(SRC / "jackal-wheel.stl")
            w.apply_transform(T((sx * 0.131, sy * 0.375595 / 2, ground + 0.0345), (90 * D, 0, 0)))
            ps.append((w, (25, 25, 25)))
    for yaw in (0, 180 * D):
        f = trimesh.load(SRC / "jackal-fender.stl")
        f.apply_transform(T((0, 0, ground), (0, 0, yaw)))
        ps.append((f, (242, 194, 0)))
    info["jackal"] = save(ps, "jackal", 6000)
    pan = [(trimesh.load(SRC / "flir-ptu5-base.stl"), (60, 62, 66)), (trimesh.load(SRC / "flir-ptu5-pan.stl"), (60, 62, 66))]
    info["ptu5_pan"] = save(pan, "ptu5_pan", 6000)
    info["ptu5_tilt"] = save([(trimesh.load(SRC / "flir-ptu5-tilt.stl"), (80, 84, 90))], "ptu5_tilt", 1500)
    return info


if __name__ == "__main__":
    import sys

    if sys.argv[1:] == ["--jackal-ptu"]:  # only the crawler models; keeps the other GLBs untouched
        OUT.mkdir(parents=True, exist_ok=True)
        info = json.loads((OUT / "models.json").read_text())
        info.update(jackal_and_ptu())
        (OUT / "models.json").write_text(json.dumps(info, indent=1))
    else:
        main()
