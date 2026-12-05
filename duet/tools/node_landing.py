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

A run spec may end in @k or @k_rod/k_tube: the node's and its twin's socket depths times k in the frame (the 3 mm rods' by k_rod,
the 6 mm tubes' by k_tube), the check for shorter sockets: does any of the node's own sockets then fail below the drone's worst?
Or @<other node>:k,<other node>:k: only the sockets toward those nodes (and the twin's toward their mirrors). Models: v1 (today's),
v2 (the pick, dynamic), v2qs (the pick's quasi-static screen alone, about a minute), l30 (the requirement's drop: landing30.py, v2
dynamic at 30 cm, tilts 0 / 15 / 20 / 30 at 8 azimuths, no corners; node_k_need: the worst of the node's and its twin's sockets).
"""
import os, sys, re, json, argparse, subprocess, tempfile, time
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


def node_sockets(F, node, twin=None):
    """[(member index, end key)] of every socket at the node (and its mirror twin)"""
    nn = F["node_names"]; out = []
    for nm in [node] + ([twin] if twin else []):
        k = nn.index(nm)
        for mi, m in enumerate(F["members"]):
            for e, key in (("i", "socket_i"), ("j", "socket_j")):
                if m[e] == k and m.get(key):
                    out.append((mi, key))
    return out


def variant(drone, part, run, tmp, label, sock=None, down=None):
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
    if down is not None:                                       # a print direction to test (drone frame), the twin's mirrored
        dn = np.asarray(down, float); dn = dn / np.linalg.norm(dn)
        for nm, mirror in ((name, False), (tw, True)):
            if nm is None:
                continue
            q = next(x for x in A["parts"] if x["name"] == nm)
            q["print_down"] = (dn * ([1, -1, 1] if mirror else 1)).round(4).tolist()
            q["print_down_from"] = "node_landing --run ...#down= (a print direction under test)"
        info.update(print_down=dn.round(4).tolist(), print_down_test=True)
    if sock:
        tw_k = tw.split(" ", 1)[1] if tw else None
        nn = F["node_names"]; P = np.asarray(F["nodes"], float)
        per = {}
        if isinstance(sock, dict):                             # by the socket's other node, mirrored for the twin
            for o, k in sock.items():
                per[(part, o)] = k
                if tw_k:
                    pm = P[nn.index(o)] * [1, -1, 1]
                    per[(tw_k, nn[int(np.argmin(np.linalg.norm(P - pm, axis=1)))])] = k
            kr = kt = None
        else:
            kr, kt = sock
        ch = []
        for mi, key in node_sockets(F, part, tw_k):
            sk = F["members"][mi][key]; m = F["members"][mi]
            at = nn[m["i"] if key == "socket_i" else m["j"]]; oth = nn[m["j"] if key == "socket_i" else m["i"]]
            if per:
                k = per.get((at, oth), 1.0)
            else:
                k = kt if float(sk.get("bore_mm", 3.2)) > 4.0 else kr
            sk["depth_mm"] = round(sk["depth_mm"] * k, 2)
            ch.append(f"{F['members'][mi].get('name', mi)}:{sk['depth_mm']}")
        info.update(sock_k_rod=kr, sock_k_tube=kt, sock_depths=ch)
    fp = os.path.join(tmp, f"{label}.frame.json"); ap_ = os.path.join(tmp, f"{label}.assembly.json")
    json.dump(F, open(fp, "w")); json.dump(A, open(ap_, "w"))
    return fp, ap_, info


def node_min(r, keys, F, corners=True):
    """the lowest height among the cases whose failure is at one of the node's (or its twin's) own sockets, read from
    "<check>_<i|j>: <member>" (the end's node; None when none is); corners=False leaves out the one-node corner hits (the
    requirement has none, the coordinator 5 Dec)"""
    nn = F["node_names"]; byname = {(m.get("name") or f"{nn[m['i']]}-{nn[m['j']]}"): m for m in F["members"]}
    hs = []
    for c in r.get("cases") or []:
        if not corners and str(c.get("case") or c.get("name") or "").startswith("corner"):
            continue
        w = f"{c.get('fail') or c.get('check') or ''}: {c.get('where', '')}"   # v1 rows: fail; v2 rows: check
        hit = False
        for chk, e, mem in re.findall(r"(\w+?)_(i|j): (\S+)", w):
            m = byname.get(mem)
            if m is not None and nn[m[e]] in keys:
                hit = True
        if hit and c.get("h_cm") is not None:
            hs.append(float(c["h_cm"]))
    return min(hs) if hs else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("drone", choices=list(BASE)); ap.add_argument("part")
    ap.add_argument("--run", action="append", default=[], help="label=run folder (empty for the drawn node)[@Other:k,...][#down=x,y,z]")
    ap.add_argument("--models", default="v1,v2")
    ap.add_argument("--out", default="")
    ap.add_argument("--base", default="", help="another build's frame and assembly (<dir>/<drone>_duet), e.g. the bare-top build "
                    "(NO_DOME T0 to T7, Spark 5 Dec) before it lands in the repo")
    a = ap.parse_args()
    if a.base:
        BASE[a.drone] = os.path.join(os.path.abspath(a.base), os.path.basename(BASE[a.drone]))
    env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
    out = os.path.join(ROOT, a.out) if a.out else os.path.join(ROOT, SETUPS[a.drone], "rodroom", f"landing_{a.part}.json")
    res = json.load(open(out)) if os.path.exists(out) else dict(drone=a.drone, part=a.part, rows=[])
    tmp = tempfile.mkdtemp(prefix="node_landing_")
    for spec in a.run:
        label, run = spec.split("=", 1)
        sock = None; down = None
        if "#down=" in run:                                    # label=folder@...#down=x,y,z: the node printed with that face down
            run, dv = run.split("#down=", 1); down = [float(x) for x in dv.split(",")]
        if "@" in run:
            run, ks = run.split("@", 1)
            if ":" in ks:
                sock = {o: float(k) for o, k in (t.split(":") for t in ks.split(","))}
            else:
                kr, kt = (float(x) for x in (ks.split("/") if "/" in ks else (ks, ks)))
                sock = (kr, kt)
        fp, asm, info = variant(a.drone, a.part, run.strip() or None, tmp, label, sock, down)
        Fv = json.load(open(fp))
        keys = [a.part] + ([info["twin"].split(" ", 1)[1]] if info.get("twin") else [])
        for mdl in [m for m in a.models.split(",") if m]:
            t0 = time.time(); oj = os.path.join(tmp, f"{label}_{mdl}.json")
            cmd = ["nice", "-n", "15", sys.executable, os.path.join(ROOT, "duet/tests/landing.py"), fp, asm, "--out", oj]
            if mdl == "v2":
                cmd += ["--model", "v2"]
            elif mdl == "v2qs":
                cmd += ["--model", "v2", "--qs-only"]
            elif mdl == "l30":                                  # the requirement's own drop: landing30.py (v2 dyn at 30 cm, no corners)
                cmd = ["nice", "-n", "15", sys.executable, os.path.join(ROOT, "duet/tools/landing30.py"), fp, asm, "--out", oj]
            p = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
            row = dict(info, model=mdl, rc=p.returncode, s=round(time.time() - t0))
            if p.returncode == 0 and os.path.exists(oj) and mdl == "l30":
                r = json.load(open(oj)); s = r["summary"]
                mine = [x for x in r["sockets"] if x["node"] in keys]
                w = max(mine, key=lambda x: x["k_need"]) if mine else None
                row.update(worst_u=s["worst_u"], worst_case=s["worst_case"], worst_fail=s["worst_fail"], passes=s["passes"],
                           mass_g=r.get("mass_g"), node_k_need=w["k_need"] if w else None,
                           node_k_socket=f"{w['member']}@{w['node']} ({w['case'][:50]})" if w else None,
                           node_passes=bool(w is None or w["k_need"] < 1.0))
            elif p.returncode == 0 and os.path.exists(oj):
                r = json.load(open(oj)); s = r["summary"]
                row.update(worst_cm=s.get("worst_cm"), worst_case=s.get("worst_case"), worst_fail=s.get("worst_fail"),
                           flat_cm=s.get("flat_cm"), mass_g=r.get("mass_g"), node_min_cm=node_min(r, keys, Fv),
                           node_min_req_cm=node_min(r, keys, Fv, corners=False))
            else:
                row["err"] = (p.stderr or "")[-600:]
            res["rows"] = [x for x in res["rows"] if not (x["label"] == label and x["model"] == mdl)] + [row]
            json.dump(res, open(out, "w"), indent=1, default=float)
            print(json.dumps({k: row.get(k) for k in ("label", "model", "worst_cm", "worst_case", "worst_fail", "node_min_cm", "node_min_req_cm",
                                                       "worst_u", "passes", "node_k_need", "node_k_socket", "node_passes",
                                                       "mass_g", "s", "rc", "err")}), flush=True)
    res["note"] = ("landing.py (F) on the drone with the node and its twin at each run's mass and print direction; v1 today's model, "
                   "v2 the pick (duet/LANDING_MODEL.md). node_min_cm: the lowest case whose failure names the node or its twin; node_min_req_cm the same without the corner hits")
    json.dump(res, open(out, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
