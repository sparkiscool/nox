"""The Conquest core's comparisons (Spark's rule: every choice from a broad tested field, never one or two options). Each family
is run on the frame model (duet/conquest/core/model.py) with the other families at a fixed reference, then the picks together.

    python3 -m duet.conquest.core.compare [family ...]      # arms head cams rear carrier pods hard final (default: all)

Writes duet/conquest/core/results/compare.json (every candidate: mass, worst index per case, modes, pass) and prints a table.
Families (each candidate mirrored left-right, the same on all four arms):
  arms     how the arms carry the motors with no cage (single 6 x 4, single 3 mm, the V2 V, double V, twin splayed, tripods,
           a side rail, printed box and plate arms)
  head     how the L2's head mount is held without the cage's roof and nose ties
  cams     how the side cameras (V2's spot outside the prop discs) are held
  rear     the rear camera
  carrier  the pack carrier without its tie to the cage's rear foot
  pods     the pod node's height under the motor
  hard     where the armor's hard points go (landing and hit through the frame)
"""
import copy, json, math, os, sys, time
import numpy as np

from duet.conquest.core import model as CM

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results")

# core box (C, V2's core_v2: hubs 3 in from the walls): x -55 .. 60, y +-32, z -76 .. -19.5
X1, X0, W, Z0, ZT = 60.0, -55.0, 32.0, -76.0, -22.5
ARMN = {0: ("CA0", "CQF+"), 1: ("CA1", "CKD+"), 2: ("CA2", "CKD-"), 3: ("CA3", "CQF-")}


def sgn(k):
    return (1 if k in (0, 3) else -1), (1 if k in (0, 1) else -1)


def side(sy):
    return "+" if sy > 0 else "-"


# ------------------------------------------------------------------------------------------------------------------ arms
def arm_nodes(c):
    """extra core hubs the arm layouts use: CM (top side middle), CL (side wall at pod height), CS (floor side middle, V2's)"""
    for sy in (1, -1):
        s = side(sy)
        c.node(f"CM{s}", [2.5, sy * (W - 3), ZT], body="core")
        for sx, tag in ((1, "F"), (-1, "R")):
            c.node(f"CL{tag}{s}", [(X1 - 3) if sx > 0 else (X0 + 3), sy * (W - 3), -52.0], body="core")


POD_HUB = dict(r_in=14.0, z_top=-46.0, z_low=-68.0, lat=16.0)


def pod_hubs(c, mode):
    """the pod's socket hubs (slaved to the pod body): "one" V2's single node P (z -52); "vert" a top hub (z -46, under the motor
    plate) and a low hub (z -68), 14 in from the motor axis toward the core; "vert+lat" also two side hubs 16 either side of the
    arm's line at the top hub's height (a splayed pair lands apart)"""
    c.pod_mode = mode
    if mode == "one":
        return
    for k in range(4):
        P = c.nodes[f"P{k}"]; r = np.array([P[0], P[1], 0.0]); r /= np.linalg.norm(r); t = np.array([-r[1], r[0], 0.0])
        b = f"pod{k + 1}"
        c.node(f"P{k}t", [P[0] - POD_HUB["r_in"] * r[0], P[1] - POD_HUB["r_in"] * r[1], POD_HUB["z_top"]], body=b, kind="pod")
        c.node(f"P{k}b", [P[0] - POD_HUB["r_in"] * r[0], P[1] - POD_HUB["r_in"] * r[1], POD_HUB["z_low"]], body=b, kind="pod")
        if mode == "vert+lat":
            for sg, tag in ((1, "u"), (-1, "v")):
                q = P - 10.0 * r + sg * POD_HUB["lat"] * t
                c.node(f"P{k}{tag}", [q[0], q[1], POD_HUB["z_top"]], body=b, kind="pod")


def hub(c, k, which, other=None):
    """the pod node a member lands on: which = top / low / side (side: the lateral hub on the member's side)"""
    m = getattr(c, "pod_mode", "one")
    if m == "one":
        return f"P{k}"
    if which == "top":
        return f"P{k}t"
    if which == "low":
        return f"P{k}b"
    if m == "vert":
        return f"P{k}t"
    P = c.nodes[f"P{k}"]; q = c.nodes[other]
    return min((f"P{k}u", f"P{k}v"), key=lambda n: np.linalg.norm(c.nodes[n] - q))


def set_arms(c, kind, pods="vert+lat"):
    """remove V2's arm members and put this layout's on all four arms; returns a note"""
    arm_nodes(c)
    pod_hubs(c, pods)
    c.drop(*[f"P{k}-{n}" for k in range(4) for n in ARMN[k]])
    for k in range(4):
        sx, sy = sgn(k); s = side(sy); top, low = ARMN[k]
        PT, PB = hub(c, k, "top"), hub(c, k, "low"); P = PT
        lvl = f"CL{'F' if sx > 0 else 'R'}{s}"
        mid_t, mid_l = f"CM{s}", f"CS{s}"
        if kind == "a1 one 6x4 (top)":
            c.member(P, top, "tube64L")
        elif kind == "a2 one 6x4 (level)":
            c.member(f"P{k}", lvl, "tube64L")
        elif kind == "a3 one 3 mm (top)":
            c.member(P, top, "rod3L")
        elif kind == "a4 V2: 6x4 top + 3 mm low":
            c.member(P, top, "tube64L"); c.member(PB, low, "rod3L")
        elif kind == "a5 6x4 top + 6x4 low":
            c.member(P, top, "tube64L"); c.member(PB, low, "tube64L")
        elif kind == "a6 twin 6x4 splayed (top)":
            hs = hub(c, k, "side", mid_t); ho = (hs[:-1] + ("v" if hs[-1] == "u" else "u")) if c.pod_mode == "vert+lat" else PT
            c.member(ho, top, "tube64L"); c.member(hs, mid_t, "tube64L")
        elif kind == "a7 twin 3 mm splayed + 3 mm low":
            hs = hub(c, k, "side", mid_t); ho = (hs[:-1] + ("v" if hs[-1] == "u" else "u")) if c.pod_mode == "vert+lat" else PT
            c.member(ho, top, "rod3L"); c.member(hs, mid_t, "rod3L"); c.member(PB, low, "rod3L")
        elif kind == "a8 twin 6x4 splayed + 3 mm low":
            hs = hub(c, k, "side", mid_t); ho = (hs[:-1] + ("v" if hs[-1] == "u" else "u")) if c.pod_mode == "vert+lat" else PT
            c.member(ho, top, "tube64L"); c.member(hs, mid_t, "tube64L"); c.member(PB, low, "rod3L")
        elif kind == "a9 6x4 top + 3 mm low + 3 mm splayed low":
            c.member(P, top, "tube64L"); c.member(PB, low, "rod3L"); c.member(hub(c, k, "side", mid_l) if c.pod_mode != "vert+lat" else PB, mid_l, "rod3L")
        elif kind == "a10 V2 V + 3 mm side rail":
            c.member(P, top, "tube64L"); c.member(PB, low, "rod3L")
        elif kind == "a11 printed box 24 x 16 (2.4 wall)":
            c.section("box2416", CM._pctg_bar(16, 24, 2.4)); c.member(f"P{k}", lvl, "box2416")
        elif kind == "a12 printed plate 40 x 4":
            c.section("plate404", CM._pctg_bar(40, 4)); c.member(f"P{k}", lvl, "plate404")
        elif kind == "a13 printed plates 30 x 3, top and low":
            c.section("plate303", CM._pctg_bar(30, 3)); c.member(P, top, "plate303"); c.member(PB, low, "plate303")
        elif kind == "a14 6x4 top + 6x4 low + 3 mm splayed top":
            c.member(P, top, "tube64L"); c.member(PB, low, "tube64L"); c.member(hub(c, k, "side", mid_t), mid_t, "rod3L")
        else:
            raise KeyError(kind)
    if kind == "a10 V2 V + 3 mm side rail":
        c.member(hub(c, 0, "low"), hub(c, 1, "low"), "rod3L", "arm"); c.member(hub(c, 3, "low"), hub(c, 2, "low"), "rod3L", "arm")
    return kind


ARMS = ["a1 one 6x4 (top)", "a2 one 6x4 (level)", "a3 one 3 mm (top)", "a4 V2: 6x4 top + 3 mm low", "a5 6x4 top + 6x4 low",
        "a6 twin 6x4 splayed (top)", "a7 twin 3 mm splayed + 3 mm low", "a8 twin 6x4 splayed + 3 mm low",
        "a9 6x4 top + 3 mm low + 3 mm splayed low", "a10 V2 V + 3 mm side rail", "a11 printed box 24 x 16 (2.4 wall)",
        "a12 printed plate 40 x 4", "a13 printed plates 30 x 3, top and low", "a14 6x4 top + 6x4 low + 3 mm splayed top"]


# ------------------------------------------------------------------------------------------------------------------ head
HB_AT = (205.0, 0.0, -82.0)


def set_head(c, kind):
    if kind == "h1 V2 less the cage (HL to CH, CA, the front pod)":
        return kind
    if kind in ("h2 + HL to the floor's front corners (6x4)", "h5 + HL to CQF and HB to CQF"):
        for s in "+-":
            c.member(f"HL{s}", f"CQF{s}", "tube64tL", "boom")
    if kind.startswith("h3") or kind.startswith("h4") or kind.startswith("h5") or kind.startswith("h6"):
        z = -95.0 if kind.startswith("h6") else HB_AT[2]
        c.node("HB", [HB_AT[0], 0.0, z], body="head", kind="head")
        tgt = {"h3": ("CQF+", "CQF-"), "h4": ("CS+", "CS-"), "h5": ("CQF+", "CQF-"), "h6": ("CQF+", "CQF-")}[kind[:2]]
        for t in tgt:
            c.member("HB", t, "tube64tL", "boom")
    return kind


HEAD = ["h1 V2 less the cage (HL to CH, CA, the front pod)", "h2 + HL to the floor's front corners (6x4)",
        "h3 + a bottom head node HB (z -82) to CQF (6x4 V)", "h4 + HB (z -82) to the floor's side middles CS (6x4 V)",
        "h5 + HL to CQF and HB to CQF", "h6 + HB lower (z -95) to CQF (6x4 V)"]


# ------------------------------------------------------------------------------------------------------------------ cameras
def set_cams(c, kind):
    for sy, n, (pf, pr) in ((1, "CML", ("P0", "P1")), (-1, "CMR", ("P3", "P2"))):
        s = side(sy)
        if kind == "c1 tripod 3 mm (front pod, rear pod, CS)":
            c.member(n, pf, "rod3L", "cam"); c.member(n, pr, "rod3L", "cam"); c.member(n, f"CS{s}", "rod3L", "cam")
        elif kind == "c2 tripod 6x4 (front pod, rear pod, CS)":
            c.member(n, pf, "tube64tL", "cam"); c.member(n, pr, "tube64tL", "cam"); c.member(n, f"CS{s}", "tube64tL", "cam")
        elif kind == "c3 core V 6x4 (CS and CM)":
            c.member(n, f"CS{s}", "tube64tL", "cam"); c.member(n, f"CM{s}", "tube64tL", "cam")
        elif kind == "c4 core V 6x4 + 3 mm to both pods":
            c.member(n, f"CS{s}", "tube64tL", "cam"); c.member(n, f"CM{s}", "tube64tL", "cam")
            c.member(n, pf, "rod3L", "cam"); c.member(n, pr, "rod3L", "cam")
        elif kind == "c5 core V 6x4 + 3 mm diagonals to CA front and rear":
            c.member(n, f"CS{s}", "tube64tL", "cam"); c.member(n, f"CM{s}", "tube64tL", "cam")
            c.member(n, "CA0" if sy > 0 else "CA3", "rod3L", "cam"); c.member(n, "CA1" if sy > 0 else "CA2", "rod3L", "cam")
        elif kind == "c6 core V 6x4 + 6x4 to both pods":
            c.member(n, f"CS{s}", "tube64tL", "cam"); c.member(n, f"CM{s}", "tube64tL", "cam")
            c.member(n, pf, "tube64tL", "cam"); c.member(n, pr, "tube64tL", "cam")
        elif kind == "c7 one 6x4 to CS + 3 mm to both pods":
            c.member(n, f"CS{s}", "tube64tL", "cam"); c.member(n, pf, "rod3L", "cam"); c.member(n, pr, "rod3L", "cam")
        else:
            raise KeyError(kind)
    return kind


CAMS = ["c1 tripod 3 mm (front pod, rear pod, CS)", "c2 tripod 6x4 (front pod, rear pod, CS)", "c3 core V 6x4 (CS and CM)",
        "c4 core V 6x4 + 3 mm to both pods", "c5 core V 6x4 + 3 mm diagonals to CA front and rear", "c6 core V 6x4 + 6x4 to both pods",
        "c7 one 6x4 to CS + 3 mm to both pods"]


def set_rear(c, kind):
    if kind == "r1 V2 less the cage (the carrier's KL V)":
        return kind
    if kind == "r2 + 3 mm to the core's top rear (CTR)":
        c.member("CMB", "CTR", "rod3L", "cam")
    elif kind == "r3 + 6x4 to CTR":
        c.member("CMB", "CTR", "tube64tL", "cam")
    elif kind == "r4 + 3 mm V to CKT":
        c.member("CMB", "CKT+", "rod3L", "cam"); c.member("CMB", "CKT-", "rod3L", "cam")
    elif kind == "r5 + 6x4 V to CKT":
        c.member("CMB", "CKT+", "tube64tL", "cam"); c.member("CMB", "CKT-", "tube64tL", "cam")
    elif kind == "r6 + 3 mm to both rear pods":
        c.member("CMB", "P1", "rod3L", "cam"); c.member("CMB", "P2", "rod3L", "cam")
    return kind


REAR = ["r1 V2 less the cage (the carrier's KL V)", "r2 + 3 mm to the core's top rear (CTR)", "r3 + 6x4 to CTR",
        "r4 + 3 mm V to CKT", "r5 + 6x4 V to CKT", "r6 + 3 mm to both rear pods"]


def set_carrier(c, kind):
    if kind == "k1 V2 less the cage (KF, KM, KL ties)":
        return kind
    if kind == "k2 + KB to the core's rear floor corners (6x4)":
        for s in "+-":
            c.member(f"KB{s}", f"CKD{s}", "tube64tL", "tie")
    elif kind == "k3 + KB to the rear pods (6x4)":
        c.member("KB+", "P1", "tube64tL", "tie"); c.member("KB-", "P2", "tube64tL", "tie")
    elif kind == "k4 + KL to CKD (6x4)":
        for s in "+-":
            c.member(f"KL{s}", f"CKD{s}", "tube64tL", "tie")
    elif kind == "k5 KB dropped (its lug off the carrier)":
        c.nodes.pop("KB+"); c.nodes.pop("KB-")
    return kind


CARRIER = ["k1 V2 less the cage (KF, KM, KL ties)", "k2 + KB to the core's rear floor corners (6x4)", "k3 + KB to the rear pods (6x4)",
           "k4 + KL to CKD (6x4)", "k5 KB dropped (its lug off the carrier)"]


# ------------------------------------------------------------------------------------------------------------------ hard points
def hard_points(c, kind):
    """the armor's hard points for a layout: dict(name, node, at, dir, kind)"""
    H = []
    if kind in ("hp1 core box only", "hp4 core landing, pods for the hits"):
        for sx, tag, xn in ((1, "F", X1), (-1, "R", X0)):
            for sy in (1, -1):
                s = side(sy)
                H.append(dict(name=f"L{tag}{s}", node=("CQF" if sx > 0 else "CKD") + s, at=[xn - 6.0 * sx, sy * (W - 6.0), Z0], dir=[0, 0, -1.0], kind="landing"))
    if kind == "hp1 core box only":
        for sy in (1, -1):
            H.append(dict(name=f"S{side(sy)}", node=f"CS{side(sy)}", at=[2.5, sy * W, -48.0], dir=[0, sy, 0.0], kind="side"))
        H.append(dict(name="F", node="CTF", at=[X1, 0.0, -40.0], dir=[1.0, 0, 0], kind="front"))
        H.append(dict(name="R", node="CTR", at=[X0, 0.0, -40.0], dir=[-1.0, 0, 0], kind="rear"))
    if kind == "hp2 pods for landing, core for the hits":
        for k in range(4):
            p = c.nodes[f"P{k}"]
            H.append(dict(name=f"LP{k}", node=f"P{k}", at=[p[0], p[1], -73.0], dir=[0, 0, -1.0], kind="landing"))
    if kind == "hp3 carrier for the rear landing, core front":
        for sy in (1, -1):
            s = side(sy)
            H.append(dict(name=f"LF{s}", node=f"CQF{s}", at=[X1 - 6.0, sy * (W - 6.0), Z0], dir=[0, 0, -1.0], kind="landing"))
            kb = c.nodes[f"KB{s}"]
            H.append(dict(name=f"LR{s}", node=f"KB{s}", at=[kb[0], kb[1], kb[2] - 6.0], dir=[0, 0, -1.0], kind="landing"))
    if kind in ("hp2 pods for landing, core for the hits", "hp3 carrier for the rear landing, core front"):
        for sy in (1, -1):
            H.append(dict(name=f"S{side(sy)}", node=f"CS{side(sy)}", at=[2.5, sy * W, -48.0], dir=[0, sy, 0.0], kind="side"))
        H.append(dict(name="F", node="CTF", at=[X1, 0.0, -40.0], dir=[1.0, 0, 0], kind="front"))
        H.append(dict(name="R", node="CTR", at=[X0, 0.0, -40.0], dir=[-1.0, 0, 0], kind="rear"))
    if kind == "hp4 core landing, pods for the hits":
        for k in range(4):
            p = c.nodes[f"P{k}"]; r = np.array([p[0], p[1], 0.0]); r /= np.linalg.norm(r)
            H.append(dict(name=f"HP{k}", node=f"P{k}", at=[p[0] + 12 * r[0], p[1] + 12 * r[1], -55.0], dir=r.tolist(), kind="hit"))
    return H


HARD = ["hp1 core box only", "hp2 pods for landing, core for the hits", "hp3 carrier for the rear landing, core front",
        "hp4 core landing, pods for the hits"]


# ------------------------------------------------------------------------------------------------------------------ pods
def set_pod_z(c, dz):
    """the arms' node in the pod moved up dz toward the motor (the pod print's column shorter by dz)"""
    for k in range(4):
        c.nodes[f"P{k}"] = c.nodes[f"P{k}"] + np.array([0, 0, dz])
        b = c.bodies[f"pod{k + 1}"]
        b["mass"] -= 0.35 * dz * 0.4 if dz > 0 else 0.0     # the column: about 0.14 g/mm of PCTG off (E)


PODS = [("p1 V2: one node (z -52)", "one"), ("p2 top and low hubs (22 apart)", "vert"), ("p3 top, low and two side hubs", "vert+lat")]


# ------------------------------------------------------------------------------------------------------------------ run
REF = dict(arms="a4 V2: 6x4 top + 3 mm low", head="h5 + HL to CQF and HB to CQF", cams="c3 core V 6x4 (CS and CM)",
           rear="r2 + 3 mm to the core's top rear (CTR)", carrier="k1 V2 less the cage (KF, KM, KL ties)", pods="vert+lat", hard="hp1 core box only")


def layout(**kw):
    o = dict(REF); o.update(kw)
    c = CM.Core()
    set_arms(c, o["arms"], o["pods"]); set_head(c, o["head"]); set_cams(c, o["cams"]); set_rear(c, o["rear"]); set_carrier(c, o["carrier"])
    c.balance()
    c.hard = hard_points(c, o["hard"])
    return c, o


def evaluate(**kw):
    c, o = layout(**kw)
    t = time.time()
    try:
        r = CM.run(c)
    except Exception as e:                       # a mechanism (a member layout that does not hold a node) reads as a fail
        r = dict(error=f"{type(e).__name__}: {str(e)[:120]}", **{"pass": False}, mass_g=round(c.mass_cg()[0], 1))
    r["layout"] = o; r["s"] = round(time.time() - t, 1)
    r["structure_g"] = round(sum(c.member_mass(m) for m in c.members), 1)
    return r


def family(name):
    if name == "arms":
        return [dict(arms=a) for a in ARMS]
    if name == "head":
        return [dict(head=h) for h in HEAD]
    if name == "cams":
        return [dict(cams=x) for x in CAMS]
    if name == "rear":
        return [dict(rear=x) for x in REAR]
    if name == "carrier":
        return [dict(carrier=x) for x in CARRIER]
    if name == "pods":
        return [dict(pods=dz, _label=l) for l, dz in PODS]
    if name == "hard":
        return [dict(hard=h) for h in HARD]
    raise KeyError(name)


def line(r, key):
    cs = r.get("cases", {})
    f = lambda k: (f"{cs[k]['worst']:.2f}" if k in cs else "-")
    return (f"{key[:46]:46s} {r.get('mass_g', 0):7.1f} {r.get('structure_g', 0):6.1f}  fl {f('flight')} la {f('landing')} hit {f('hit')} "
            f"ha {f('handling')}  pods {r.get('pods_hz')} sens {list((r.get('sensors_hz') or {}).values())} "
            f"{'PASS' if r.get('pass') else 'fail'} {r.get('error', '')}")


def main(fams):
    os.makedirs(OUT, exist_ok=True)
    fp = os.path.join(OUT, "compare.json")
    allr = json.load(open(fp)) if os.path.exists(fp) else {}
    for fam in fams:
        rows = []
        for kw in family(fam):
            lab = kw.pop("_label", None)
            r = evaluate(**kw)
            key = lab or list(kw.values())[0]
            print(line(r, str(key)), flush=True)
            rows.append(dict(label=str(key), **{k: v for k, v in r.items() if not k.startswith("_")}))
        allr[fam] = dict(ref=REF, rows=rows)
        json.dump(allr, open(fp, "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))


if __name__ == "__main__":
    main(sys.argv[1:] or ["arms", "head", "cams", "rear", "carrier", "pods", "hard"])
