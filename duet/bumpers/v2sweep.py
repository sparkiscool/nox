"""Sweep of the v2 landing feet (and top domes) on the hard-landing cases (v2land.py), 4 processes; one JSON line per config
in duet/bumpers/runs/v2/<drone>_<tag>.jsonl (appended, done configs skipped).

python3 duet/bumpers/v2sweep.py <drone> <tag> <configs.json>   configs: [{"T": spec kwargs, "B": spec kwargs}, ...]
"""
import json, os, sys, time
from multiprocessing import Pool
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_v] = "1"
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
OUT = os.path.join(HERE, "runs", "v2")


def key(c):
    return json.dumps(c, sort_keys=True)


def one(args):
    drone, c, drops = args
    import warnings; warnings.filterwarnings("ignore")
    from duet.bumpers import v2 as V, v2land as L
    t = time.time()
    sT = V.spec(drone, **c["T"]) if c.get("T") else None
    sB = V.spec(drone, **c["B"]) if c.get("B") else None
    r = L.run(drone, sT, sB, drops=drops)
    row = dict(cfg=c, worst_cm=r["worst_cm"], flat_cm=r["flat_cm"], tilt_min_cm=r["tilt_min_cm"], one_foot_min_cm=r["one_foot_min_cm"],
               worst_case=r["worst_case"]["case"], worst_fail=r["worst_case"]["fail"], worst_where=r["worst_case"]["where"],
               drops=r["drops"], cases=[(c_["case"][:40], c_["h_cm"], c_["fail"], c_["where"][:40]) for c_ in r["cases"]], s=round(time.time() - t, 1))
    if sB is not None:
        row.update(B=dict(top=V.top(sB), proud=round(V.proud(sB), 2), stroke=round(V.stroke(sB), 2), a=round(sB["a"], 2),
                          tpu_g=round(V.mass(sB), 2), part_g=round(V.part_mass(sB), 2), rho=sB["rho"],
                          E_J_300=round(V.energy_J(sB, 300.0), 2), E_J=round(V.energy_J(sB), 2), peak_N=round(V.law_full(sB)[-1][1], 0)))
    if sT is not None:
        row.update(T=dict(top=V.top(sT), proud=round(V.proud(sT), 2), stroke=round(V.stroke(sT), 2), a=round(sT["a"], 2),
                          tpu_g=round(V.mass(sT), 2), part_g=round(V.part_mass(sT), 2)))
    return key(c), row


def main():
    drone, tag, cfgp = sys.argv[1], sys.argv[2], sys.argv[3]
    drops = "--drops" in sys.argv
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, f"{drone}_{tag}.jsonl")
    done = set()
    if os.path.exists(path):
        done = {key(json.loads(l)["cfg"]) for l in open(path) if l.strip()}
    cfgs = [c for c in json.load(open(cfgp)) if key(c) not in done]
    with Pool(4) as p, open(path, "a") as f:
        for k, row in p.imap_unordered(one, [(drone, c, drops) for c in cfgs]):
            f.write(json.dumps(row, default=float) + "\n"); f.flush()
            print(row["worst_cm"], row["worst_case"][:30], row.get("B", {}).get("part_g"), row.get("B", {}).get("proud"), k, flush=True)


if __name__ == "__main__":
    main()
