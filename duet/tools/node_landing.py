"""Landing heights of a drone with a node's rod-room finalist in place of the drawn node (the coordinator, 4 Dec: rescore the
finalists with the landing model's pick, duet/tests/landing.py --model v2, and report today's number beside it). Every number F.

The frame model (duet/tests/frame.py) sees a printed node through three things only: its mass (the frame's "masses" entry), its
sockets (bore and depth: the rod room's fixed linings keep both) and its print direction (the layer rule). So a finalist changes the
drone's landing through its mass and its print direction; its own body (the webs, the hub) is not in the frame model, which is why
the topology's strength check on the node's own cases is the measure that tells the room setups apart. This tool says how much the
drone-level number moves.

For each entry: a copy of the drone's frame and assembly with the node and its mirror twin given the run's mass (the drawn mass +
the run's change, M) and the run setup's print direction (R_drone_to_print: the print's down, mirrored for the twin), then
landing.py with each model, one at a time at nice 15 (OPENBLAS / OMP / MKL threads 1).

    python3 duet/tools/node_landing.py overseer B1 --run drawn= --run lin26=duet/overseer/topo_runs/B1/rr_lin26_rk2 [--models v1,v2]
        [--out duet/overseer/topo/rodroom/landing_B1.json]
"""
import os, sys, json, argparse, subprocess, tempfile, time
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BASE = {"scout": "duet/scout/scout_duet", "overseer": "duet/overseer/overseer_duet"}
SETUPS = {"scout": "duet/scout/topo", "overseer": "duet/overseer/topo"}


def twin_of(A, name):
    """the node's mirror twin in the assembly: the other cage node at the node's cg with y negated"""
    p = next(q for q in A["parts"] if q["name"] == name)
    c = np.asarray(p["cg"], float) * [1, -1, 1]
    best = None
    for q in A["parts"]:
        if q["name"] == name or q.get("group") != p.get("group") or not q.get("cg"):
            continue
        d = float(np.linalg.norm(np.asarray(q["cg"], float) - c))
        if best is None or d < best[0]:
            best = (d, q["name"])
    return best[1] if best and best[0] < 2.0 else None


def variant(drone, part, run, tmp, label):
    F = json.load(open(os.path.join(ROOT, BASE[drone] + ".frame.json")))
    A = json.load(open(os.path.join(ROOT, BASE[drone] + ".assembly.json")))
    for q in A["parts"]:                                       # meshes: as listed, else this repo's copy
        if q.get("mesh") and not os.path.exists(q["mesh"]):
            loc = os.path.join(ROOT, os.path.dirname(BASE[drone]), "meshes", os.path.basename(q["mesh"]))
            if os.path.exists(loc):
                q["mesh"] = loc
    name = f"node {part}"
    tw = twin_of(A, name)
    info = dict(label=label, node=name, twin=tw)
    if run:
        s = json.load(open(os.path.join(ROOT, run, "summary.json")))
        dm = float(s["mass_topo_g"]) - float(s["mass_drawn_g"])
        pas = os.path.basename(run.rstrip("/")).rsplit("_", 1)[0]
        js = json.load(open(os.path.join(ROOT, SETUPS[drone], pas, part, "setup.json")))
        R = np.asarray(js["R_drone_to_print"], float)
        down = R.T @ np.array([0.0, 0.0, -1.0])                # the print's down in the drone frame
        nn = F["node_names"]
        for nm, mirror in ((name, False), (tw, True)):
            if nm is None:
                continue
            q = next(x for x in A["parts"] if x["name"] == nm)
            q["mass_g"] = round(q["mass_g"] + dm, 3)
            q["print_down"] = (down * ([1, -1, 1] if mirror else 1)).round(4).tolist()
            q["print_down_from"] = f"rod-room run {run} (R_drone_to_print)"
            k = nn.index(nm.split(" ", 1)[1])
            for m in F["masses"]:
                if m["node"] == k and m.get("what") == "cage":
                    m["mass_g"] = round(m["mass_g"] + dm, 3)
        info.update(run=run, mass_change_g=round(dm, 3), mass_topo_g=s["mass_topo_g"], print_down=down.round(4).tolist(),
                    worst_index=s.get("worst_topo"), worst_index_drawn=s.get("worst_drawn"))
    fp = os.path.join(tmp, f"{label}.frame.json"); ap_ = os.path.join(tmp, f"{label}.assembly.json")
    json.dump(F, open(fp, "w")); json.dump(A, open(ap_, "w"))
    return fp, ap_, info


def node_min(r, keys):
    """the lowest height among the cases whose failure names the node or its twin (None when none does)"""
    hs = []
    for c in r.get("cases") or []:
        w = f"{c.get('where', '')} {c.get('fail', '')}"
        if any(k in w for k in keys) and c.get("h_cm") is not None:
            hs.append(float(c["h_cm"]))
    return min(hs) if hs else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("drone", choices=list(BASE)); ap.add_argument("part")
    ap.add_argument("--run", action="append", default=[], help="label=run folder (empty for the drawn node)")
    ap.add_argument("--models", default="v1,v2")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
    out = os.path.join(ROOT, a.out) if a.out else os.path.join(ROOT, SETUPS[a.drone], "rodroom", f"landing_{a.part}.json")
    res = json.load(open(out)) if os.path.exists(out) else dict(drone=a.drone, part=a.part, rows=[])
    tmp = tempfile.mkdtemp(prefix="node_landing_")
    for spec in a.run:
        label, run = spec.split("=", 1)
        fp, asm, info = variant(a.drone, a.part, run.strip() or None, tmp, label)
        keys = [a.part] + ([info["twin"].split(" ", 1)[1]] if info.get("twin") else [])
        for mdl in [m for m in a.models.split(",") if m]:
            t0 = time.time(); oj = os.path.join(tmp, f"{label}_{mdl}.json")
            cmd = ["nice", "-n", "15", sys.executable, os.path.join(ROOT, "duet/tests/landing.py"), fp, asm, "--out", oj]
            if mdl != "v1":
                cmd += ["--model", mdl]
            p = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
            row = dict(info, model=mdl, rc=p.returncode, s=round(time.time() - t0))
            if p.returncode == 0 and os.path.exists(oj):
                r = json.load(open(oj)); s = r["summary"]
                row.update(worst_cm=s.get("worst_cm"), worst_case=s.get("worst_case"), worst_fail=s.get("worst_fail"),
                           flat_cm=s.get("flat_cm"), mass_g=r.get("mass_g"), node_min_cm=node_min(r, keys))
            else:
                row["err"] = (p.stderr or "")[-600:]
            res["rows"] = [x for x in res["rows"] if not (x["label"] == label and x["model"] == mdl)] + [row]
            json.dump(res, open(out, "w"), indent=1, default=float)
            print(json.dumps({k: row.get(k) for k in ("label", "model", "worst_cm", "worst_case", "worst_fail", "node_min_cm",
                                                       "mass_g", "s", "rc")}), flush=True)
    res["note"] = ("landing.py (F) on the drone with the node and its twin at each run's mass and print direction; v1 today's model, "
                   "v2 the pick (duet/LANDING_MODEL.md). node_min_cm: the lowest case whose failure names the node or its twin")
    json.dump(res, open(out, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
