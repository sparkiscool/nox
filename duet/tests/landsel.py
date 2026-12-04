"""Selective landing depths (Spark 4 Dec, via the coordinator: "look for more fundfental structural gains", so the landing sockets
grow less than the plain 1.5 x; WEIGHT.md "Landing v2"). The landing check (duet/tests/landing.py) on a build with every
landing-path socket at 1.5 x is the baseline: every landing-path socket (sections *_L) from scale 1.0, the ones that limit a landing case deepened
0.1 at a time (to 1.5) until no case reads below the plain 1.5 x build's own height for it. Node ends of a member share a scale
(one section), its core end has its own (design.py LAND_SEL). Optional print directions (orient.json).
  python3 duet/tests/landsel.py <frame> <assembly> <baseline land_fin.json> <out.json> [--orient o.json] [--tol 0.5]"""
import sys, os, json, argparse, time
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_v] = "1"
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import landing as LD
import layers as LY
ap = argparse.ArgumentParser()
ap.add_argument("frame"); ap.add_argument("assembly"); ap.add_argument("baseline"); ap.add_argument("out")
ap.add_argument("--orient"); ap.add_argument("--tol", type=float, default=0.5); ap.add_argument("--step", type=float, default=0.1)
a = ap.parse_args()
BASE_CAPPED = {"R0-CR0": (10.0, 10.0), "R0-CR2": (10.0, 10.0), "B3-CQ": (18.0, 20.0), "B3-CQr": (18.0, 20.0)}
F0 = json.load(open(a.frame))
nn = F0["node_names"]
core = set()
for rb in F0.get("rigid_bodies", []):
    if rb.get("name") == "core" or rb.get("body") == "core":
        core |= {nn[i] if isinstance(i, int) else i for i in rb["nodes"]}
if not core:
    core = {n for n in nn if n.startswith("C")}
pd = None
if a.orient:
    O = json.load(open(a.orient)); pd = LY.print_dirs(a.assembly, F0)
    for b, dn in O["print_down"].items():
        pd[b] = dict(pd[b], build_dir=[-x for x in dn], down_normal=dn)
base_cases = {c["case"]: c["h_cm"] for c in json.load(open(a.baseline))["cases"]}
LM = {}                                        # member -> (k, [(end key, node, kind, base depth)])
for k, m in enumerate(F0["members"]):
    if "_L" not in m["section"]:
        continue
    ends = []
    for e, key in enumerate(("socket_i", "socket_j")):
        s = m.get(key)
        if not s:
            continue
        node = nn[m["ij"[e]]] if isinstance(m.get("ij"[e]), int) else m["name"].split("-")[e]
        kind = "core" if node in core else "node"
        sec0 = m["section"].split("~")[0][:-2]               # the section's own base depth (c_cage 9, c_struct 10, tube64 18)
        if m["name"] in BASE_CAPPED:
            base = BASE_CAPPED[m["name"]][e]
        elif "~" in m["section"] and kind == "node":         # capped by its bare length: the section's own base
            base = {"c_cage": 9.0, "c_struct": 10.0, "tube64": 18.0}[sec0]
        else:
            base = s["depth_mm"] / 1.5
        ends.append((key, node, kind, base, s["depth_mm"]))
    LM[m["name"]] = (k, ends)
scale = {(nm, kind): 1.0 for nm, (k, ends) in LM.items() for _, _, kind, _, _ in ends}


def frame_for(scale):
    F = json.loads(json.dumps(F0))
    if pd is not None:
        F["print_dirs"] = pd
    for nm, (k, ends) in LM.items():
        m = F["members"][k]
        for key, node, kind, base, d15 in ends:
            d = base * scale[(nm, kind)]
            m[key]["depth_mm"] = round(min(d, d15) if nm in BASE_CAPPED else d, 2)
    return F


hist = []
t0 = time.time()
for it in range(40):
    tmp = a.out + ".tmp.frame.json"
    json.dump(frame_for(scale), open(tmp, "w"))
    r = LD.run(tmp, a.assembly, log=lambda *x: None)
    os.remove(tmp)
    below = [c for c in r["cases"] if c["h_cm"] < base_cases.get(c["case"], 0.0) - a.tol]
    bumps = set()
    for c in below:
        nm = c["where"]
        if nm not in LM:
            continue
        fl = c["fail"] or ""
        es = [0] if fl.endswith("_i") else [1] if fl.endswith("_j") else [0, 1]   # a pull-out: both ends
        k, ends = LM[nm]
        for e in es:
            key = ("socket_i", "socket_j")[e]
            kind = next((kd for kk, _, kd, _, _ in ends if kk == key), None)
            if kind and scale[(nm, kind)] < 1.5 - 1e-9:
                bumps.add((nm, kind))
    hist.append(dict(it=it, summary=r["summary"], below=[(c["case"][:40], c["h_cm"], c["fail"], c["where"]) for c in below],
                     bumps=sorted(bumps), s=round(time.time() - t0)))
    print(it, r["summary"]["worst_cm"], r["summary"]["flat_cm"], r["summary"]["tilt_min_cm"], r["summary"]["one_node_min_cm"],
          "below", len(below), "bump", sorted(bumps), round(time.time() - t0), "s", flush=True)
    if not bumps:
        break
    for b in bumps:
        scale[b] = round(min(1.5, scale[b] + a.step), 2)
sel = dict(default=1.0, node={nm: v for (nm, kd), v in scale.items() if kd == "node" and v != 1.0},
           core={nm: v for (nm, kd), v in scale.items() if kd == "core" and v != 1.0})
json.dump(dict(land_sel=sel, final=r["summary"], below_final=hist[-1]["below"], history=hist,
               cases=[(c["case"], c["h_cm"], c["fail"], c["where"]) for c in r["cases"]], orient=a.orient, tag="F"),
          open(a.out, "w"), indent=1)
json.dump(sel, open(a.out.replace(".json", ".sel.json"), "w"), indent=1)
print("sel", json.dumps(sel))
