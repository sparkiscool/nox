"""Row 32, the pack on two rods (Spark 6 Dec: "what if we just had fron and rear stopper and have it be stapped to two rods that way
we can simplify the structure"; "Just switch to it"): the system pass on the frame model (F) and the pack's hold, rated by hand.

The layout: no carrier. The Zeee 4S 5200 is strapped up under two carbon rods that run from the core's rear posts (CKB+ / CKB-) back
to one printed rear stop (RS+ / RS-, its own rigid body); TPU saddles clip on the rods under the straps (anti-slip pads); the front
stop is the core's own front claws and returns; the XT60W-M sleeve and the swap path stay. The frame model splits each rod at its two
straps and hangs the pack's body on a stiff strap spring at each; the straps, saddles and stops are rated here by statics on each
landing (x 2, req_loads' limit 0.5) and hit case's own deceleration.

    python3 duet/overseer/pack_rods.py concept KC --frame <merged build's frame.json> --print-dirs <print_dirs.json> --out <dir>
    python3 duet/overseer/pack_rods.py rate --frame duet/overseer/overseer_duet.frame.json --asm duet/overseer/overseer_duet.assembly.json --out <dir>

concept: one layout built on the merged frame (round 9b, 1c2679b86: carrier on 8 core ties, KB lugs): landing worst, hits, sensor
modes, mass and CG, the rods' and the rear stop's peaks, the hold. rate: the same read-out on a built row 32 frame (design.main)."""
import os
import sys
import json
import copy
import math
import time
import argparse
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
from duet.overseer import req_loads as RL                       # noqa: E402
from duet.lib import materials as MATS                          # noqa: E402
import landing as LD                                            # noqa: E402
import impact as IM                                             # noqa: E402
import frame as FR                                              # noqa: E402

PK = dict(L=138.0, W=47.0, H=48.0, ztop=-80.0, m=475.0)          # Zeee 4S 5200 (brief, M), its top (C)
STRAP_AT = (-35.0, 35.0)                                         # straps' x from the pack's centre (E, the old bars' places)
STRAPS_G, PADS_G, RS_G = 2 * 10.0, 4 * 1.5, 16.0                 # E: two straps, four saddles, the rear stop
Z_STOP = -88.0                                                   # E: where the stops bear on the pack's ends (returns, posts)
CARRIER_TIES = ("KF+-CKB+", "KF--CKB-", "KM+-CA1", "KM--CA2", "KL+-CKT+", "KL--CKT-", "KF+-CTR", "KF--CTR")
KB_TUBES = ("KB+-B3", "KB--B3", "CMB-KB+", "CMB-KB-", "KB+-CA1", "KB--CA2", "KB+-CKD+", "KB--CKD-")
TUBE = dict(tube64=(6.0, 4.0), tube108=(10.0, 8.0))
RHO_C = 1.6e-3                                                   # g / mm3, carbon tube (the frame's tube64: 0.0251 g / mm)


# ------------------------------------------------------------------------------------------------------------ frame edits
def idx(F, n):
    return F["node_names"].index(n)


def body(F, name):
    return next((r for r in F["rigid_bodies"] if r["name"] == name), None)


def add_node(F, n, p, kind):
    F["nodes"].append([float(x) for x in p]); F["node_names"].append(n); F["node_kinds"].append(kind)
    return len(F["node_names"]) - 1


def section(F, key):
    """a carbon tube section from TUBE (E 120 GPa, 600 MPa, as the frame's tube64)"""
    if key not in F["sections"]:
        do, di = TUBE[key]; A = math.pi / 4 * (do ** 2 - di ** 2); I = math.pi / 64 * (do ** 4 - di ** 4)
        F["sections"][key] = dict(F["sections"]["tube64"], A=A, I=I, J=2 * I, g_per_mm=A * RHO_C, d_out=do, d_in=di)
    return key


def sock(F, sec, depth, body_, mat="pctg"):
    return dict(depth_mm=depth, bore_mm=F["sections"][sec]["d_out"] + 0.2, wall_mm=3.0, printed_body=body_, material=mat,
                bearing_MPa=MATS.bearing(mat))


def member(F, a, b, sec, role, sa=None, sb=None, name=None):
    m = dict(i=idx(F, a), j=idx(F, b), section=sec, role=role, name=name or f"{a}-{b}", socket_i=sa, socket_j=sb)
    F["members"].append(m); return m


def drop(F, names):
    F["members"] = [m for m in F["members"] if m["name"] not in set(names)]


def strip_carrier(F):
    """the carrier and its ties off; its nodes ride on the core (massless); the seat spring off"""
    drop(F, CARRIER_TIES)
    F["springs"] = [s for s in F["springs"] if s.get("role") != "seat"]
    car = body(F, "carrier")
    if car is not None:
        body(F, "core")["nodes"] = sorted(set(body(F, "core")["nodes"]) | set(car["nodes"]))
        F["rigid_bodies"] = [b for b in F["rigid_bodies"] if b["name"] != "carrier"]
    return F


def drop_kb(F):
    drop(F, KB_TUBES)
    core = body(F, "core")
    for s in ("+", "-"):
        core["nodes"] = sorted(set(core["nodes"]) | {idx(F, f"KB{s}")})
    F["masses"] = [m for m in F["masses"] if F["node_names"][m["node"]] not in ("KB+", "KB-")]


def pack_rods(F, xp, sec="tube64", y=16.0, depth=(22.0, 18.0), ties=(), front=("CKB+", "CKB-")):
    """the two rods (front[0/1] to RS+ / RS-, split at the straps), the rear stop body (RS and its tie hubs), the strap springs.
    ties: (hub, (x, y, z) or None for RS itself, cage node, section, depth at the hub, depth at the cage node)"""
    pack = body(F, "pack"); pack["mass_g"] = PK["m"] + STRAPS_G + PADS_G
    pn = pack["nodes"][0]
    dx = xp - pack["cg"][0]                                          # the pack moved to xp (balance): its body and node with it
    pack["cg"][0] += dx; F["nodes"][pn][0] += dx
    xr = xp - PK["L"] / 2 - 0.5; xrs = xr - 4.0
    z = F["nodes"][idx(F, front[0])][2]
    rs_nodes = []
    for s, sy, fn in (("+", 1, front[0]), ("-", -1, front[1])):
        rs_nodes.append(add_node(F, f"RS{s}", [xrs, sy * y, z], "core"))
        chain = [fn]
        for k, a_ in enumerate(sorted(STRAP_AT)[::-1]):
            add_node(F, f"S{k + 1}{s}", [xp + a_, sy * y, z], "strap"); chain.append(f"S{k + 1}{s}")
        chain.append(f"RS{s}")
        for k, (a, b) in enumerate(zip(chain[:-1], chain[1:])):
            member(F, a, b, sec, "pack rod", sock(F, sec, depth[0], "core") if k == 0 else None,
                   sock(F, sec, depth[1], "rearstop") if b.startswith("RS") else None, name=f"rod{s} {a}-{b}")
        for k in (1, 2):
            F["springs"].append(dict(i=idx(F, f"S{k}{s}"), j=pn, role="strap", isotropic=True, k_rigid=1.0e5, k_rot=1.0, capacity_N=1.0e6,
                                     note="strap on the rod's saddle (rigid, E), rated by hand"))
    for hub, at, cage, tsec, d_hub, d_cage in ties:
        for s, sy in (("+", 1), ("-", -1)):
            h = f"{hub}{s}"
            if h not in F["node_names"]:
                rs_nodes.append(add_node(F, h, [xrs, sy * at[1], at[2]], "core"))
            c = cage.replace("@", s)
            member(F, h, c, tsec, "tie", sock(F, tsec, d_hub, "rearstop"), sock(F, tsec, d_cage, c, "pctg"), name=f"{h}-{c}")
    X = np.asarray(F["nodes"], float)
    F["rigid_bodies"].append(dict(name="rearstop", mass_g=RS_G, cg=X[rs_nodes].mean(axis=0).tolist(), I_gmm2=None, nodes=rs_nodes))
    return F


# the concepts (row 32's system pass): the rear stop held by the rods alone (cantilevers), or tied to the KB lugs or to the rear cage
TIE6 = "tube64"


def KA(F, xp):
    """the rods (6 x 4) cantilevered from the core; the rear stop tied to nothing; KB lugs kept"""
    return pack_rods(strip_carrier(F), xp)


def KA10(F, xp):
    """the rods 10 x 8 cantilevered from the core (25 deep at the core); KB lugs kept"""
    F = strip_carrier(F); section(F, "tube108")
    return pack_rods(F, xp, sec="tube108", depth=(25.0, 20.0))


def KB(F, xp):
    """KB lugs kept; the rear stop tied out to them (RS-KB, 6 x 4)"""
    return pack_rods(strip_carrier(F), xp, ties=(("RS", (0, 16.0, None), "KB@", TIE6, 18.0, 27.0),))


def KC(F, xp):
    """KB lugs and their 8 tubes gone; the rear stop is the rear cage's tie: RS-B3 and RS-CMB each side (6 x 4)"""
    F = strip_carrier(F); drop_kb(F)
    return pack_rods(F, xp, ties=(("RS", (0, 16.0, None), "B3", TIE6, 18.0, 27.0), ("RS", (0, 16.0, None), "CMB", TIE6, 18.0, 27.0)))


def KC2(F, xp):
    """KC with the cage ties on their own hubs at the rear stop's outer corners (RB low to B3, RC high to CMB), each a through-bore
    so the tie goes in from ahead after the stop is on its rods (no trapped rod)"""
    F = strip_carrier(F); drop_kb(F)
    return pack_rods(F, xp, ties=(("RB", (0, 27.0, -92.0), "B3", TIE6, 18.0, 27.0), ("RC", (0, 27.0, -66.0), "CMB", TIE6, 18.0, 27.0)))


def KE(F, xp):
    """KB lugs gone; the rear stop to B3 only (low hubs, through-bores); CMB on the cage alone"""
    F = strip_carrier(F); drop_kb(F)
    return pack_rods(F, xp, ties=(("RB", (0, 27.0, -92.0), "B3", TIE6, 18.0, 27.0),))


CON = dict(KA=KA, KA10=KA10, KB=KB, KC=KC, KC2=KC2, KE=KE)


# ------------------------------------------------------------------------------------------------------------ read-outs
def mass_cg(F, without=()):
    X = np.asarray(F["nodes"], float); tot = 0.0; mom = np.zeros(3)
    for b in F["rigid_bodies"]:
        if b["name"] in without:
            continue
        tot += b["mass_g"]; mom += b["mass_g"] * np.asarray(b["cg"])
    for m in F["masses"]:
        tot += m["mass_g"]; mom += m["mass_g"] * X[m["node"]]
    for m in F["members"]:
        L = float(np.linalg.norm(X[m["i"]] - X[m["j"]])); g = L * F["sections"][m["section"]]["g_per_mm"]
        tot += g; mom += g * 0.5 * (X[m["i"]] + X[m["j"]])
    return tot, mom / tot


def hold(c, xp, fac, m_kg):
    """the pack's hold in one case (N, on the holds): the pack's inertia m a along the case's direction at its CG; vertical by the
    straps (tension, up on the pack) or the saddles (pressing down), x by the front or rear stop at Z_STOP (its lever taken by the
    two strap stations), y by the front claws and the rear cheeks (split by their x)"""
    d = np.asarray(c["d"], float); d = d / np.linalg.norm(d)
    Fi = fac * m_kg * float(c["g"]) * 9.81 * d
    zc = PK["ztop"] - PK["H"] / 2; a = STRAP_AT[1]
    Rx = -Fi[0]; mz = (Z_STOP - zc) * Rx / (2 * a)
    Rz = [-Fi[2] / 2 + mz, -Fi[2] / 2 - mz]                          # front, rear strap station: + strap tension, - saddles pressed
    xf, xrr = PK["L"] / 2 - 10.0, -PK["L"] / 2 + 7.0
    Ryf = abs(Fi[1]) * (-xrr) / (xf - xrr); Ryr = abs(Fi[1]) - Ryf
    return dict(name=c["name"][:70], g=round(float(c["g"]), 1), fac=fac, strap_front_N=round(max(Rz[0], 0.0), 1),
                strap_rear_N=round(max(Rz[1], 0.0), 1), saddles_front_N=round(max(-Rz[0], 0.0), 1), saddles_rear_N=round(max(-Rz[1], 0.0), 1),
                front_stop_N=round(max(Fi[0], 0.0), 1), rear_stop_N=round(max(-Fi[0], 0.0), 1), claws_side_N=round(Ryf, 1),
                cheeks_side_N=round(Ryr, 1))


def evaluate(F, asm=None, label="", xp=None):
    t0 = time.time()
    M = LD.model(F, asm)
    v = math.sqrt(2 * 9.81 * RL.H_CM / 100.0)
    land = RL.energy_cases(FR, IM, M, RL.landing_dirs(), v, "landing", log=lambda *_: None)
    hit = RL.energy_cases(FR, IM, M, [d for d in RL.hit_dirs() if d[0] in RL.HIT_GATE], RL.V_HIT, "hit", log=lambda *_: None)
    t5 = FR.t5(M); sens = {s["name"]: s.get("first_mode_hz") for s in t5.get("sensors", [])}
    nn = F["node_names"]
    rs_ = {nn[i] for i in (body(F, "rearstop") or {}).get("nodes", [])}
    hf = lambda c: None if c["v_first_fail"] is None else round(100 * c["v_first_fail"] ** 2 / (2 * 9.81), 1)
    fails = [c for c in land if c["v_first_fail"] is not None]
    lw = min(fails, key=lambda c: c["v_first_fail"]) if fails else None
    peaks = {}
    for c in land + hit:
        fac = 2.0 if c["kind"] == "landing" else 1.0
        for m in F["members"]:
            a, b = nn[m["i"]], nn[m["j"]]
            if not (m.get("role") == "pack rod" or a in rs_ or b in rs_):
                continue
            for n, o in ((a, b), (b, a)):
                f, mm, _ = c["nodes"].get(n, {}).get(o, (np.zeros(3), np.zeros(3), None))
                r = peaks.setdefault(f"{m['name']} @{n}", dict(N=0.0, Nm=0.0, case=""))
                fN, mNm = fac * float(np.linalg.norm(f)), fac * float(np.linalg.norm(mm)) / 1000
                if mNm > r["Nm"]:
                    r["Nm"], r["case"] = round(mNm, 2), c["name"][:50]
                r["N"] = max(r["N"], round(fN, 1))
    pk = body(F, "pack"); m_kg = pk["mass_g"] / 1000.0
    xp = pk["cg"][0] if xp is None else xp
    H = [hold(c, xp, 2.0 if c["kind"] == "landing" else 1.0, m_kg) for c in land + hit]
    keys = [k for k in H[0] if k.endswith("_N")]
    tot, cg = mass_cg(F); tot_o, cg_o = mass_cg(F, without=("pack",))
    out = dict(label=label, s=round(time.time() - t0, 1), landing_worst_cm=hf(lw) if lw else None,
               landing_worst=(lw["name"] if lw else None), landing_worst_fail=(lw["first_fail"] if lw else None),
               landings_under_30=sum(1 for c in land if hf(c) is not None and hf(c) < 30.0),
               landing_g_max=round(max(c["g"] for c in land), 1),
               hits={c["name"]: dict(v_first_fail=c["v_first_fail"], first_fail=c["first_fail"], g=round(c["g"], 1)) for c in hit},
               sensors_hz=sens, mass_g=round(tot, 1), cg_pack_in_mm=round(float(np.hypot(cg[0], cg[1])), 2),
               cg_pack_out_mm=round(float(np.hypot(cg_o[0], cg_o[1])), 2), cg_in=np.round(cg, 2).tolist(), cg_out=np.round(cg_o, 2).tolist(),
               peaks=peaks, hold_max={k: max(h[k] for h in H) for k in keys},
               hold_case={k: max(H, key=lambda h: h[k])["name"] for k in keys}, hold=H)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("concept", "rate"))
    ap.add_argument("keys", nargs="*")
    ap.add_argument("--frame", default=os.path.join(HERE, "overseer_duet.frame.json"))
    ap.add_argument("--asm", default=os.path.join(HERE, "overseer_duet.assembly.json"))
    ap.add_argument("--print-dirs", default=None)
    ap.add_argument("--xp", type=float, default=-112.45)
    ap.add_argument("--balance", action="store_true", help="concept: the pack's x solved for the base frame's CG x")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    F0 = json.load(open(a.frame))
    pd = json.load(open(a.print_dirs)) if a.print_dirs else None
    cg0 = mass_cg(F0)[1][0]
    for key in (a.keys if a.what == "concept" else ["built"]):
        F = copy.deepcopy(F0)
        if a.what == "concept":
            xp = a.xp
            for _ in range(3 if a.balance else 0):                  # the pack's x for the merged build's own CG x (its balance)
                F_ = copy.deepcopy(F0); CON[key](F_, xp); tot, cg = mass_cg(F_)
                mov = body(F_, "pack")["mass_g"] + RS_G
                xp = round(xp - (cg[0] - cg0) * tot / mov, 2)
            CON[key](F, xp); a.xp_used = xp
        if pd is not None:
            F["print_dirs"] = pd
        try:
            r = evaluate(F, None if pd is not None else a.asm, label=key, xp=getattr(a, "xp_used", a.xp))
            r["xp"] = getattr(a, "xp_used", a.xp)
            r["doc"] = (CON[key].__doc__ or "").strip() if a.what == "concept" else "the built frame"
        except Exception as e:                                     # noqa: BLE001
            import traceback; traceback.print_exc()
            r = dict(label=key, error=f"{type(e).__name__}: {e}")
        json.dump(r, open(os.path.join(a.out, f"{key}.json"), "w"), indent=1, default=float)
        if "error" not in r:
            hs = " ".join(f"{k.split(' on ')[0].replace('hit wall ', '')}:{v['v_first_fail']}" for k, v in r["hits"].items())
            print(f"{key}: landing {r['landing_worst_cm']} cm ({(r['landing_worst'] or '')[:30]}: {(r['landing_worst_fail'] or '')[:50]}), "
                  f"<30 {r['landings_under_30']} | hits {hs} | L2 {r['sensors_hz'].get('L2 (head)')} | mass {r['mass_g']} cg {r['cg_pack_in_mm']} / "
                  f"{r['cg_pack_out_mm']} | hold {r['hold_max']} | {r['s']} s", flush=True)
        else:
            print(key, "ERROR", r["error"], flush=True)


if __name__ == "__main__":
    main()
