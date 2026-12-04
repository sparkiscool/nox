"""Duet load map: how hard each rod, printed part and dome is worked, for the page's Load view.

    python3 duet/results/loads.py [scout] [overseer]          (no argument: both)

Reads   duet/<drone>/<drone>_duet.frame.json and .assembly.json (the frame model and its parts), duet/results/<drone>_duet.json
        (T2: each motor's full thrust)
Writes  duet/results/loads_<drone>.json

Load = the peak load ratio over every case the frame model runs (duet/tests/frame.py, the same solver as T3, the print-layer
rule on): 1.0 = the first check fails.
  rod (frame member)  its peak over Euler buckling, rod stress and the socket checks at both its ends (pull-out, side push,
                      bending), as T3's worst_util
  printed part        the peak socket check at its own ends (the collars it holds rods in); "rods_peak" beside it is the
                      peak of the rods it joins
  dome                the share of its crush stroke it uses (travel / stroke; 1.0 = bottomed on its node)
Cases: T3's full set (35 g crashes in 14 directions, 6 g flat, rough and side landings, 35 g corner hits on each hull node)
plus
  hover          1 g, each motor's thrust at its pod (the four set to balance the drone about its CG), the base body held
  full throttle  every motor at its full thrust (T2), the drone accelerating up at T/W - 1 g, the base body held
  swap insert    60 N up on the pack (the XT60 insert push, nox/dimensions.md "XT60 mate", E), held at the feet
  swap pull      50 N down on the pack (the pull-out, same row, E), standing on its feet
The page build (duet/viewer/build.py) reruns this when the frame or assembly file changes (their sha1 is stored).
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, re, time, hashlib
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "duet", "tests"))
import frame as F            # noqa: E402

SWAP_IN_N, SWAP_OUT_N = 60.0, 50.0
CHECK = {"euler": "rod buckling", "stress": "rod stress", "pullout": "socket pull-out", "side": "socket side push",
         "moment": "socket bending"}
KIND = {"crash": "crash", "corner": "corner hit", "landing": "landing", "rough": "landing", "side": "landing",
        "hover": "hover", "throttle": "full throttle", "swap": "swap"}


def sha(path):
    return hashlib.sha1(open(path, "rb").read()).hexdigest()[:12] if os.path.exists(path) else None


def paths(drone):
    d = os.path.join(REPO, "duet", drone)
    return dict(frame=os.path.join(d, f"{drone}_duet.frame.json"), assembly=os.path.join(d, f"{drone}_duet.assembly.json"),
                results=os.path.join(HERE, f"{drone}_duet.json"), out=os.path.join(HERE, f"loads_{drone}.json"))


def stale(drone):
    """True when loads_<drone>.json is missing or was made from another frame or assembly file"""
    p = paths(drone)
    if not os.path.exists(p["frame"]):
        return False
    try:
        L = json.load(open(p["out"]))
    except Exception:  # noqa: BLE001
        return True
    return L.get("frame_sha1") != sha(p["frame"]) or L.get("assembly_sha1") != sha(p["assembly"])


def held(model):
    """the base body's master node held in all six directions (a free drone with balanced loads: the reactions are ~0)"""
    name = model.data.get("base_body") or ("core" if "core" in model.body_by_name else model.bodies[0]["name"])
    m = model.body_by_name[name]["master"]; e = np.eye(3)
    return [(m, e[a]) for a in range(3)] + [(m, e[a], "r") for a in range(3)], name


def thrusts(model, total_N):
    """the motor thrusts (N) along each pod axis that add to total_N and put no moment about the CG (least squares)"""
    pods = model.pods
    A = np.zeros((3, len(pods)))
    for k, p in enumerate(pods):
        a = np.asarray(p.get("axis", [0, 0, 1]), float); a /= np.linalg.norm(a)
        r = model.X[int(p["node"])] - model.cg
        A[0, k] = a[2]; A[1:, k] = np.cross(r, a)[:2]
    b = np.array([total_N, 0.0, 0.0])
    return A.T @ np.linalg.solve(A @ A.T, b)


def flight_case(model, name, kind, accel_g, per_motor_N=None):
    """hover (accel_g 0) or full throttle: thrust at the pods, every mass at (1 + accel) g down"""
    W = model.total_mass * F.G_ACC
    total = W * (1.0 + accel_g)
    T = thrusts(model, total)
    Fv = model.load_vector(1.0 + accel_g, [0, 0, -1.0])
    for t, p in zip(T, model.pods):
        a = np.asarray(p.get("axis", [0, 0, 1]), float); a /= np.linalg.norm(a)
        Fv[6 * int(p["node"]):6 * int(p["node"]) + 3] += t * a
    cons, base = held(model)
    note = f"{np.mean(T) / F.G_ACC:.0f} g a motor" + (f", climbing at {accel_g:.1f} g" if accel_g else "")
    return dict(name=name, kind=kind, F=Fv, cons=cons, note=note)


def swap_case(model, name, up):
    """the pack pushed up (insert) or pulled down (pull-out) with the drone held at its feet"""
    if "pack" not in model.body_by_name or not model.landing_nodes:
        return None
    Fv = model.load_vector(1.0, [0, 0, -1.0])
    m = model.body_by_name["pack"]["master"]
    Fv[6 * m + 2] += (SWAP_IN_N if up else -SWAP_OUT_N)
    touch = [model.contact_nodes.index(i) for i in model.landing_nodes]
    n = np.array([0, 0, 1.0]) if up else np.array([0, 0, -1.0])
    cons = F.case_constraints(model, dict(n=n), touch)
    return dict(name=name, kind="swap", F=Fv, cons=cons)


def solve_fixed(model, c):
    def one(K, F0):
        u, R = model.solve(c["F"], c["cons"], K, F0)
        return dict(u=u, R=R)
    r, st, conv = F.iterate_springs(model, one)
    r["spring_state"] = st; r["spring_converged"] = conv
    return r


def body_parts(body, parts):
    """the assembly parts a frame body (a socket's printed_body or a rigid body) stands for"""
    names = {p["name"] for p in parts}
    if f"node {body}" in names:
        return [f"node {body}"]
    m = re.fullmatch(r"P(\d+)", body)
    if m:
        k = int(m.group(1)) + 1
        return [n for n in (f"motor pod {k}", f"motor plate {k}") if n in names]
    if body in names:
        return [body]
    return [p["name"] for p in parts if (p.get("group") or "") == body and p.get("printed")
            and str(p.get("material") or "").lower() in ("pctg", "pctg_cf", "petg", "petg_cf", "pctg-cf", "petg-cf")]


def dome_strokes(A):
    out = {}
    for k, v in (A.get("domes") or {}).items():
        out[k] = v.get("stroke")
    for k, v in (A.get("tips") or {}).items():
        out.setdefault(k, v.get("stroke"))
    return out


def run(drone, log=print):
    p = paths(drone)
    if not os.path.exists(p["frame"]):
        log(f"  {drone}: no frame model, skipped"); return None
    t0 = time.time()
    data = json.load(open(p["frame"])); A = json.load(open(p["assembly"]))
    model = F.Model(data, layers=True, assembly=p["assembly"])
    R = json.load(open(p["results"])) if os.path.exists(p["results"]) else {}
    tmax = (((R.get("T2") or {}).get("max_thrust_g_per_motor") or {}).get("value"))
    cases = []
    for c in F.build_cases(model, "full"):
        cases.append(dict(c, solver="t3"))
    cases.append(flight_case(model, "hover", "hover", 0.0))
    if tmax:
        acc = 4 * tmax / model.total_mass - 1.0 if len(model.pods) == 4 else len(model.pods) * tmax / model.total_mass - 1.0
        cases.append(flight_case(model, "full throttle", "throttle", acc))
    for c in (swap_case(model, f"swap: pack pushed in, {SWAP_IN_N:.0f} N up", True),
              swap_case(model, f"swap: pack pulled out, {SWAP_OUT_N:.0f} N down", False)):
        if c:
            cases.append(c)
    nm = len(model.members)
    names = [m["name"] for m in model.members]
    socks = [[(m["sock"][e] or {}).get("printed_body") or model.node_names[m["i"] if e == 0 else m["j"]] for e in (0, 1)]
             for m in model.members]
    peak = np.zeros((nm, 8)); peak_case = [[""] * 8 for _ in range(nm)]
    springs = [s for s in model.springs if s["role"] == "bumper"]
    strokes = dome_strokes(A)
    dome_peak = {}
    for c in cases:
        r = F.solve_nonlinear(model, c) if c.get("solver") == "t3" else solve_fixed(model, c)
        f = model.member_forces(r["u"]); U = F.member_utils(model, f)
        up = U > peak
        for k, q in zip(*np.where(up)):
            peak_case[k][q] = c["name"]
        peak = np.maximum(peak, U)
        sp = F.spring_results(model, r["u"], r.get("spring_state"))
        for s, res in zip(model.springs, sp):
            if s["role"] != "bumper":
                continue
            n = model.node_names[s["i"]]
            st = strokes.get(n) or float(s["data"]["curve"][-1][0] if s["data"].get("curve") else 0) or None
            u = res["travel_mm"] / st if st else 0.0
            d = dome_peak.setdefault(n, dict(u=0.0, travel_mm=0.0, force_N=0.0, case="", stroke_mm=st))
            if res["travel_mm"] > d["travel_mm"]:
                d.update(u=u, travel_mm=res["travel_mm"], force_N=res["force_N"], case=c["name"])
        log(f"  {drone} {float(U.max()):6.3f}  {c['name'][:90]}")
    kind_of = {c["name"]: KIND.get(c["kind"], c["kind"]) for c in cases}
    # rods
    members = {}
    for k, m in enumerate(model.members):
        q = int(np.argmax(peak[k])); col = F.UTIL_NAMES[q]
        base = col.split("_")[0]
        where = "" if base in ("euler", "stress") else f" at {socks[k][0 if col.endswith('_i') else 1]}"
        car = next((c for c in A.get("carbon") or [] if c["name"] == m["name"]), {})
        sec = model.sections[m["section"]]
        members[m["name"]] = dict(
            u=round(float(peak[k, q]), 3), check=CHECK[base] + where, case=peak_case[k][q], kind=kind_of.get(peak_case[k][q], ""),
            buckling=round(float(peak[k, 0]), 3), stress=round(float(peak[k, 7]), 3),
            ends=[[round(float(x), 2) for x in e] for e in (car.get("ends") or [model.X[m["i"]].tolist(), model.X[m["j"]].tolist()])],
            od=float(sec.get("d_out") or 3.0), id=float(sec.get("d_in") or 0.0), material=str(sec.get("material") or "carbon"),
            bodies=socks[k])
    # printed parts: the socket checks at their own ends
    by_body = {}
    for k in range(nm):
        for e, cols in ((0, (1, 3, 5)), (1, (2, 4, 6))):
            b = socks[k][e]
            for q in cols:
                v = float(peak[k, q]); o = by_body.setdefault(b, dict(u=0.0, check="", member="", case="", rods=0.0, n=0))
                if v > o["u"]:
                    o.update(u=v, check=CHECK[F.UTIL_NAMES[q].split("_")[0]], member=names[k], case=peak_case[k][q])
            o = by_body[b]; o["rods"] = max(o["rods"], float(peak[k].max())); o["n"] += 1
    parts = {}
    for b, o in by_body.items():
        for pn in body_parts(b, A.get("parts") or []):
            parts[pn] = dict(u=round(o["u"], 3), check=f"{o['check']} ({o['member']})", case=o["case"], kind=kind_of.get(o["case"], ""),
                             body=b, rods_peak=round(o["rods"], 3), sockets=o["n"])
    contact = {model.node_names[s["i"]]: model.node_names[s["j"]] for s in springs}
    # what each hull contact point is, for the page's case names: a dome's crown or a bare node
    hull = {model.node_names[i]: (f"dome {model.node_names[s['i']]}" if s else f"node {model.node_names[i]}")
            for i in model.contact_nodes for s in [next((q for q in springs if q["j"] == i), None)]}
    domes = {}
    for n, d in dome_peak.items():
        pn = f"dome {n}"
        if pn in {q["name"] for q in A.get("parts") or []}:
            domes[pn] = dict(u=round(d["u"], 3), travel_mm=round(d["travel_mm"], 2), stroke_mm=d["stroke_mm"] and round(d["stroke_mm"], 2),
                             force_N=round(d["force_N"], 1), case=d["case"], kind=kind_of.get(d["case"], ""), node=f"node {n}",
                             contact=contact.get(n), check="crush stroke used")
    loaded = [v["u"] for v in list(members.values()) + list(parts.values()) + list(domes.values())]
    rank = sorted(members.items(), key=lambda kv: -kv[1]["u"])
    out = dict(
        drone=drone, generated=time.strftime("%Y-%m-%d %H:%M"), seconds=None,
        frame=os.path.relpath(p["frame"], REPO), assembly=os.path.relpath(p["assembly"], REPO),
        frame_sha1=sha(p["frame"]), assembly_sha1=sha(p["assembly"]),
        measure=("peak load ratio over every case; 1.0 = the first check fails. Rods: buckling, stress and both sockets; printed "
                 "parts: the sockets at their own ends; domes: the share of the crush stroke used (1.0 = bottomed on the node)"),
        tag="E (frame model on C geometry and E masses)",
        cases=[dict(name=c["name"], kind=kind_of[c["name"]], note=c.get("note")) for c in cases], contacts=hull,
        range=dict(min=round(min(loaded), 3), max=round(max(loaded), 3)) if loaded else None,
        most=[dict(name=k, **{q: v[q] for q in ("u", "check", "case")}) for k, v in rank[:3]],
        least=[dict(name=k, **{q: v[q] for q in ("u", "check", "case")}) for k, v in rank[-3:][::-1]],
        members=members, parts=parts, domes=domes)
    out["seconds"] = round(time.time() - t0, 1)
    json.dump(out, open(p["out"], "w"), indent=1)
    log(f"  wrote {os.path.relpath(p['out'], REPO)}: {len(members)} rods, {len(parts)} printed parts, {len(domes)} domes, "
        f"range {out['range']}, {out['seconds']} s")
    return out


if __name__ == "__main__":
    for d in (sys.argv[1:] or ["scout", "overseer"]):
        run(d)
