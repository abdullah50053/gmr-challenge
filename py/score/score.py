"""
Judge-equivalent scorer (TRUTH SIDE, post-run only).

Mirrors the brief's metric:
  * a ground-truth surface sample is COVERED if a cloud point lies within 3 mm of it;
  * cov100 = fraction of surface samples with a cloud point within 100 mm (the leaderboard metric);
  * points farther than 100 mm from the surface are ignored; points within 100 mm enter the RMS error.
Surface samples are area-uniform, so coverage is area-weighted.

usage: python -m py.score.score --object obj.stl --ply scan.ply [--log run.json] [--out score.json]
"""
from __future__ import annotations
import argparse, json, time
import numpy as np
import trimesh
from plyfile import PlyData
from scipy.spatial import cKDTree


def load_ply_xyz(path: str) -> np.ndarray:
    v = PlyData.read(path)["vertex"].data
    return np.stack([v["x"], v["y"], v["z"]], axis=1).astype(np.float64)


def surface_samples(mesh: trimesh.Trimesh, n: int, seed: int = 0) -> np.ndarray:
    pts, _ = trimesh.sample.sample_surface(mesh, n, seed=seed)
    return pts


def point_to_mesh_distance(mesh: trimesh.Trimesh, pts: np.ndarray, batch: int = 50_000) -> np.ndarray:
    out = np.empty(len(pts))
    pq = trimesh.proximity.ProximityQuery(mesh)
    for i in range(0, len(pts), batch):
        _, d, _ = pq.on_surface(pts[i : i + batch])
        out[i : i + batch] = d
    return out


def score(object_stl: str, ply: str, n_samples: int = 1_000_000, rms_points: int = 200_000, seed: int = 0, regions: bool = False) -> dict:
    t0 = time.time()
    mesh = trimesh.load(object_stl, force="mesh")
    cloud = load_ply_xyz(ply)
    res: dict = {"object": object_stl, "ply": ply, "object_area_m2": float(mesh.area), "cloud_points": int(len(cloud))}
    lo, hi = mesh.bounds[0] - 0.11, mesh.bounds[1] + 0.11
    near = cloud[np.all((cloud >= lo) & (cloud <= hi), axis=1)] if len(cloud) else cloud
    samples = surface_samples(mesh, n_samples, seed)
    if len(near) == 0:
        res.update(cov3mm=0.0, cov100mm=0.0, rms_mm=None, frac_points_within_3mm=0.0, frac_points_within_100mm=0.0)
        return res
    tree = cKDTree(near)
    d, _ = tree.query(samples, k=1, distance_upper_bound=0.1, workers=-1)
    res["cov3mm"] = float(np.mean(d <= 0.003))
    res["cov100mm"] = float(np.mean(d <= 0.1))
    res["cov10mm"] = float(np.mean(d <= 0.01))
    # point errors (subsample for speed; exact point-to-triangle distances)
    rng = np.random.default_rng(seed)
    sub = near if len(near) <= rms_points else near[rng.choice(len(near), rms_points, replace=False)]
    pd = point_to_mesh_distance(mesh, sub)
    frac_all = len(near) / max(1, len(cloud))
    acc = pd[pd <= 0.1]
    res["rms_mm"] = float(np.sqrt(np.mean(acc**2)) * 1000) if len(acc) else None
    res["median_err_mm"] = float(np.median(acc) * 1000) if len(acc) else None
    res["frac_points_within_3mm"] = float(np.mean(pd <= 0.003) * frac_all)
    res["frac_points_within_100mm"] = float(np.mean(pd <= 0.1) * frac_all)
    res["score_time_s"] = round(time.time() - t0, 1)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--object", required=True)
    ap.add_argument("--ply", required=True)
    ap.add_argument("--log")
    ap.add_argument("--out")
    ap.add_argument("--samples", type=int, default=1_000_000)
    a = ap.parse_args()
    r = score(a.object, a.ply, a.samples)
    if a.log:
        L = json.load(open(a.log))
        r["sim_time_s"] = L.get("sim_time_s")
        r["system"] = L.get("system")
    s = json.dumps(r, indent=1)
    print(s)
    if a.out:
        open(a.out, "w").write(s)


if __name__ == "__main__":
    main()
