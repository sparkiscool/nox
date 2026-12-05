"""v3 landings and crashes: v2land's frame models, cases and node-only failure (v2land.py), with each bumper's law taken at
its own load angle (v3.py). The frame model's bumper springs are isotropic, so the pattern's off-axis knockdown enters here:
before each case every bumper gets the law of its part at the angle between its axis and the case's contact normal (5 deg
steps). Every number F (frame model, quasi-static, one event).

    python3 duet/bumpers/v3land.py <drone> <T spec json> <B spec json> [out.json]
"""
import copy, json, math, os, sys
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_v] = "1"
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import numpy as np  # noqa: E402

from duet.bumpers import drones as DR, v3 as V3, v2land as VL  # noqa: E402  (v2land sets impact's checks to node-only)
import frame as FR, impact as IM  # noqa: E402

G0 = 9.81
STEP = 5.0


def zf_table(drone, nodes):
    """v2land's face heights; a node the table lacks (the Overseer's T1, T2, T5, T6 of its 8-top ring, added after the
    table) takes the mean of its own ring (E)"""
    zf = VL.zf_table(drone)
    for n in nodes:
        if n not in zf:
            ring = [v for k, v in zf.items() if k[0] == n[0]]
            zf[n] = float(np.mean(ring))
    return zf


def part_mass(s):
    return V3.mass(s) + (V3.V.plate_mass() if s["drone"] == "overseer" else 0.0) + V3.V.HW_G[s["drone"]]


def model(D, sT, sB, sock=VL.SOCK):
    zf = zf_table(D["name"], D["nodes"])
    laws, masses, reach = {}, {}, {}
    for n, nd in D["nodes"].items():
        s = sB if n.startswith("B") else sT
        laws[n] = V3.law(s, 0.0)
        masses[n] = round(part_mass(s), 3)
        reach[n] = nd["axis"] * (zf[n] + V3.top(s) - 0.2)
    F = DR.frame_with(D, laws, masses, reach)
    F = copy.deepcopy(F)
    for m in F["members"]:
        for k in ("socket_i", "socket_j"):
            if m.get(k):
                m[k]["depth_mm"] = m[k]["depth_mm"] * sock
    M = FR.Model(F, layers=True, assembly=D["asm"])
    M._v3 = []
    for k, s in enumerate(M.springs):
        if s["role"] != "bumper":
            continue
        n = M.node_names[s["i"]][1:]
        if n not in D["nodes"]:
            n = M.node_names[s["j"]][1:]
        ax = np.asarray(D["nodes"][n]["axis"], float)
        M._v3.append(dict(k=k, node=n, axis=ax / np.linalg.norm(ax), spec=(sB if n.startswith("B") else sT)))
    return M


_CACHE = {}


def law_at(s, th):
    key = (json.dumps({k: v for k, v in s.items() if not k.startswith("_")}, sort_keys=True, default=str), th, V3.FREE_DENSIFY)
    if key not in _CACHE:
        _CACHE[key] = V3.law(s, th)
    return _CACHE[key]


def angles(M, n):
    n = np.asarray(n, float); n = n / np.linalg.norm(n)
    return {b["node"]: math.degrees(math.acos(min(1.0, abs(float(b["axis"] @ n))))) for b in M._v3}


def set_laws(M, n, iso=False):
    th = angles(M, n)
    for b in M._v3:
        t = 0.0 if iso else min(90.0, STEP * round(th[b["node"]] / STEP))
        M.springs[b["k"]]["laws"] = [FR.CurveLaw(law_at(b["spec"], t))]
    return th


def run_case(M, c, iso=False):
    th = set_laws(M, c.get("n", c["d"]), iso)
    r = IM.run_case(M, c, v_ref=3.0)
    v = r["v_survive_mps"]; ff = r["first_failure"] or {}
    feet = []
    byk = {b["k"]: b["node"] for b in M._v3}
    for k, x in enumerate(r.get("springs_at_failure", []) or []):          # frame.spring_results: one row a spring, in order
        if k in byk and x["force_N"] >= 1.0:
            nd = byk[k]
            feet.append(dict(node=nd, F=round(x["force_N"], 1), travel=round(x["travel_mm"], 2), theta=round(th.get(nd, float("nan")), 1)))
    feet.sort(key=lambda q: -q["F"])
    return dict(case=c["name"], kind=c.get("_kind", c["kind"]), h_cm=round(100 * v * v / (2 * G0), 1), fail=ff.get("check"),
                where=(ff.get("where") or "")[:80], energy_J=round(r["energy_Nmm"] / 1000, 3), feet=feet[:6])


def landing_cases(M):
    out = []
    for nm, d in VL.landings():
        c = VL._case(M, d, nm); c["_kind"] = "flat" if nm == "flat" else "tilt20"; out.append(c)
    for c in VL.one_foot(M, 30.0):
        c["_kind"] = "one foot 30"; out.append(c)
    return out


def crash_cases(M):
    N = M.contact_X; cg = M.cg; faces = {}; out = []
    for d in FR.crash_dirs():
        touch, nrm = FR.contact(N, d, cg); key = tuple(sorted(touch))
        if key in faces:
            continue
        faces[key] = 1
        out.append(dict(kind="crash", _kind="crash", name="crash (%+.2f %+.2f %+.2f) on " % tuple(d) +
                        "-".join(M.node_names[M.contact_nodes[i]] for i in touch), d=d, n=nrm, g=1.0, touch=touch))
    for c in FR.build_cases(M, "full"):
        if c["kind"] == "corner":
            out.append(dict(c, g=1.0, _kind="corner"))
    return out


def summary(rows):
    mn = lambda k: min((r["h_cm"] for r in rows if r["kind"] == k), default=None)
    w = min(rows, key=lambda r: r["h_cm"])
    return dict(worst_cm=w["h_cm"], worst_case=w["case"], worst_fail=f"{w['fail']}: {w['where']}", flat_cm=mn("flat"),
                tilt20_min_cm=mn("tilt20"), one_foot30_min_cm=mn("one foot 30"), crash_min_cm=mn("crash"), corner_min_cm=mn("corner"))


def run(drone, sT, sB, which="landing", iso=False):
    D = DR.load(drone); M = model(D, sT, sB)
    cs = landing_cases(M) if which == "landing" else crash_cases(M)
    rows = [run_case(M, c, iso) for c in cs]
    return dict(drone=drone, mass_model_g=round(float(M.total_mass), 1), which=which, iso=iso, rows=rows, summary=summary(rows))


if __name__ == "__main__":
    drone = sys.argv[1]
    sT, sB = json.loads(sys.argv[2]), json.loads(sys.argv[3])
    kT, kB = sT.pop("kind"), sB.pop("kind")
    sT, sB = V3.spec(drone, kT, **sT), V3.spec(drone, kB, **sB)
    out = dict(landing=run(drone, sT, sB, "landing"), crash=run(drone, sT, sB, "crash"))
    if len(sys.argv) > 4:
        json.dump(out, open(sys.argv[4], "w"), indent=1, default=float)
    for k in ("landing", "crash"):
        print(k, out[k]["summary"])
