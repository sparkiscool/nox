"""T4 crashes (14 directions and the corner hits, tests/impact.py) on the v2 model (v2land.model: node-only, sockets x 1.5):
the top domes' case. One JSON line per config in duet/bumpers/runs/v2/<drone>_crash.jsonl (done configs skipped).

python3 duet/bumpers/v2crash.py <drone> <configs.json>     configs: [{"T": spec kwargs | null, "B": spec kwargs | null}, ...]
(T and B null: today's domes, S0)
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
    drone, c = args
    import warnings; warnings.filterwarnings("ignore")
    from duet.bumpers import v2 as V, v2land as L
    t = time.time()
    sT = V.spec(drone, **c["T"]) if c.get("T") else None
    sB = V.spec(drone, **c["B"]) if c.get("B") else None
    r = L.crashes(drone, sT, sB)
    row = dict(cfg=c, **r, s=round(time.time() - t, 1))
    if sT is not None:
        row["T_stats"] = dict(top=V.top(sT), proud=round(V.proud(sT), 2), a=round(sT["a"], 2), part_g=round(V.part_mass(sT), 2),
                              E_J_300=round(V.energy_J(sT, 300.0), 2))
    return key(c), row


def main():
    drone, cfgp = sys.argv[1], sys.argv[2]
    path = os.path.join(OUT, f"{drone}_crash.jsonl")
    done = set()
    if os.path.exists(path):
        done = {key(json.loads(l)["cfg"]) for l in open(path) if l.strip()}
    cfgs = [c for c in json.load(open(cfgp)) if key(c) not in done]
    with Pool(int(os.environ.get("NPROC", "2"))) as p, open(path, "a") as f:
        for k, row in p.imap_unordered(one, [(drone, c) for c in cfgs]):
            f.write(json.dumps(row, default=float) + "\n"); f.flush()
            print(row["worst_cm"], row["top_cm"], row["corner_cm"], row["worst_case"][:40], k, flush=True)


if __name__ == "__main__":
    main()
