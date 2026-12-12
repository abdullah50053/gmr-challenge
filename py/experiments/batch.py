"""
Batch experiment runner: run one system config over a set of objects in parallel, score each
run with the judge-equivalent scorer, and append results to a JSONL file.

usage: python -m py.experiments.batch --system configs/systems/smoke.yaml --objects objects/train --out runs/exp/smoke [--jobs 8]
"""
from __future__ import annotations
import argparse, glob, json, os, subprocess, time
from concurrent.futures import ProcessPoolExecutor, as_completed
from py.score.score import score


def one(system: str, obj: str, outdir: str, seed: int, extra: list[str]) -> dict:
    name = os.path.splitext(os.path.basename(obj))[0]
    ply = os.path.join(outdir, name, "scan.ply")
    os.makedirs(os.path.dirname(ply), exist_ok=True)
    t0 = time.time()
    p = subprocess.run(["npx", "tsx", "src/cli/run.ts", "--object", obj, "--system", system, "--out", ply, "--seed", str(seed), *extra], capture_output=True, text=True)
    if p.returncode != 0:
        return {"object": obj, "error": p.stderr[-2000:]}
    r = score(obj, ply, n_samples=400_000, rms_points=50_000)
    log = json.load(open(ply.replace(".ply", ".run.json")))
    r.update(system=system, sim_time_s=log.get("sim_time_s"), wall_s=round(time.time() - t0, 1))
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--system", required=True)
    ap.add_argument("--objects", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) // 2))
    ap.add_argument("--seed", type=int, default=1)
    a, extra = ap.parse_known_args()
    objs = sorted(glob.glob(os.path.join(a.objects, "*.stl")))
    os.makedirs(a.out, exist_ok=True)
    results = []
    with ProcessPoolExecutor(a.jobs) as ex:
        futs = [ex.submit(one, a.system, o, a.out, a.seed, extra) for o in objs]
        for f in as_completed(futs):
            r = f.result()
            results.append(r)
            if "error" in r:
                print("ERR", r["object"], r["error"][-300:])
            else:
                print(f"{os.path.basename(r['object']):32s} cov3 {r['cov3mm']*100:6.2f}%  cov100 {r['cov100mm']*100:6.2f}%  rms {r['rms_mm'] or 0:6.1f} mm  pts {r['cloud_points']}")
    with open(os.path.join(a.out, "results.jsonl"), "w") as fh:
        for r in results:
            fh.write(json.dumps(r) + "\n")
    ok = [r for r in results if "error" not in r]
    if ok:
        import statistics as st
        print(f"MEAN over {len(ok)}: cov3 {st.mean(r['cov3mm'] for r in ok)*100:.2f}%  cov100 {st.mean(r['cov100mm'] for r in ok)*100:.2f}%")


if __name__ == "__main__":
    main()
