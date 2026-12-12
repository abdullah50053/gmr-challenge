"""Break down uncovered surface by orientation and by cause (accuracy vs visibility). Truth-side analysis only."""
import sys, numpy as np, trimesh
from scipy.spatial import cKDTree
from py.score.score import load_ply_xyz

def diagnose(obj, ply, n=300_000):
    m = trimesh.load(obj, force="mesh")
    pts, fi = trimesh.sample.sample_surface(m, n, seed=0)
    nz = m.face_normals[fi][:, 2]
    c = load_ply_xyz(ply)
    lo, hi = m.bounds[0] - 0.11, m.bounds[1] + 0.11
    c = c[np.all((c >= lo) & (c <= hi), axis=1)]
    d, _ = cKDTree(c).query(pts, distance_upper_bound=0.1, workers=-1)
    cats = {"top (nz>0.5)": nz > 0.5, "side": np.abs(nz) <= 0.5, "underside (nz<-0.5)": nz < -0.5}
    zc = {"z<0.5": pts[:, 2] < 0.5, "0.5-3.2": (pts[:, 2] >= 0.5) & (pts[:, 2] < 3.2), "z>3.2": pts[:, 2] >= 3.2}
    print(f"== {obj}  cov3 {np.mean(d<=0.003)*100:.1f}%")
    for name, sel in list(cats.items()) + list(zc.items()):
        if sel.sum() == 0: continue
        dd = d[sel]
        print(f"  {name:20s} share {sel.mean()*100:5.1f}%  cov3 {np.mean(dd<=0.003)*100:5.1f}%  3-10mm(accuracy) {np.mean((dd>0.003)&(dd<=0.01))*100:5.1f}%  >10mm(visibility) {np.mean(dd>0.01)*100:5.1f}%")

if __name__ == "__main__":
    out = sys.argv[1]
    import glob, os
    for f in sorted(glob.glob(os.path.join(out, "*", "scan.ply"))):
        name = os.path.basename(os.path.dirname(f))
        obj = glob.glob(f"objects/*/{name}.stl")[0]
        diagnose(obj, f)
