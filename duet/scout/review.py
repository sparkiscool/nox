"""The structure review (3 Dec, WEIGHT.md "Structure review"): frame-model what-ifs on the committed Scout build, no new meshes.

Dome variants: every crush dome's law, mass and crown reach from the bumper column model (duet/lib/bumper.py, the bumper
study's evaluate path, duet/bumpers/drones.py), per ring: R, gyroid share, sink share of the stroke, seat_R (the dome whose
stroke sets the sink: a larger dome on the same node). Setup changes for the next topology pass: a socket's depth, a member's
section (and socket bore), the carbon's modulus. Each case reads T4 with and without the print-layer rule, T3 and the first
free-free mode (duet/tests/frame.py, impact.py).

    python3 -m duet.scout.review [case ...]        # all cases by default; writes duet/scout/structure_review.json
"""
import copy, json, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
from duet.bumpers import drones as DR  # noqa: E402
from duet.lib import bumper as BU, dome_model as DM  # noqa: E402
import frame as FR, impact as IM  # noqa: E402

S2 = dict(R=18.0, rho=0.25, sink=0.5, seat_R=None)              # step 20, the bumper study's pick
F21 = dict(S2, R=21.0, rho=0.20, seat_R=18.0)                   # step 21, the kept floor domes
ARMS = ("P0-CS0", "P1-CS1", "P2-CS2", "P3-CS3")
SPOKES = ("R0-T0", "R0-T2", "R0-T4", "R0-T6")
TIES = ("B3-CQ", "B3-CQr")
HEAD = ("CB0-HL", "CB3-HR")


def arms(mm):
    return {k: ["j", mm] for k in ARMS}                          # the j end of every arm is the core


def floor(**kw):
    return dict(T=S2, B=dict(S2, **kw))


CASES = {
    # floor domes (B ring); S2 elsewhere
    "S2": ("step 20: every dome R 18, 25 %, sunk half its stroke (S2)", dict(T=S2, B=S2), {}),
    "F20": ("floor R 20, 25 %, on S2's seat", floor(R=20.0, seat_R=18.0), {}),
    "F21": ("floor R 21, 25 %, on S2's seat", floor(R=21.0, seat_R=18.0), {}),
    "F22": ("floor R 22, 25 %, on S2's seat", floor(R=22.0, seat_R=18.0), {}),
    "F19r22": ("floor R 19, 22 %, on S2's seat", floor(R=19.0, rho=0.22, seat_R=18.0), {}),
    "F20r22": ("floor R 20, 22 %, on S2's seat", floor(R=20.0, rho=0.22, seat_R=18.0), {}),
    "F20r21": ("floor R 20, 21 %, on S2's seat", floor(R=20.0, rho=0.21, seat_R=18.0), {}),
    "F20r20": ("floor R 20, 20 %, on S2's seat", floor(R=20.0, rho=0.20, seat_R=18.0), {}),
    "F21r22": ("floor R 21, 22 %, on S2's seat", floor(R=21.0, rho=0.22, seat_R=18.0), {}),
    "F21r20": ("floor R 21, 20 %, on S2's seat (step 21)", dict(T=S2, B=F21), {}),
    "F22r22": ("floor R 22, 22 %, on S2's seat", floor(R=22.0, rho=0.22, seat_R=18.0), {}),
    "F22r20": ("floor R 22, 20 %, on S2's seat", floor(R=22.0, rho=0.20, seat_R=18.0), {}),
    "F20r28": ("floor R 20, 28 %, on S2's seat", floor(R=20.0, rho=0.28, seat_R=18.0), {}),
    "Fr30": ("floor R 18, 30 %", floor(rho=0.30), {}),
    "Fr20": ("floor R 18, 20 %", floor(rho=0.20), {}),
    "F20own": ("floor R 20, 25 %, sunk half its own stroke (the node's seat moves)", floor(R=20.0), {}),
    "FS7": ("floor R 18, 25 %, sunk 0.7 of its stroke (the node's seat moves)", floor(sink=0.7), {}),
    "FS3": ("floor R 18, 25 %, sunk 0.3 of its stroke (the node's seat moves)", floor(sink=0.3), {}),
    "T20F20": ("top and floor R 20, 25 %, on S2's seat", dict(T=dict(S2, R=20.0, seat_R=18.0), B=dict(S2, R=20.0, seat_R=18.0)), {}),
    # setup changes for the next topology pass, on step 20's domes and on step 21's
    "S2_arm12": ("step 20, the arms' core sockets 12 deep (were 10)", dict(T=S2, B=S2), dict(depth=arms(12))),
    "S2_arm13": ("step 20, the arms' core sockets 13 deep", dict(T=S2, B=S2), dict(depth=arms(13))),
    "S2_arm15": ("step 20, the arms' core sockets 15 deep", dict(T=S2, B=S2), dict(depth=arms(15))),
    "S2_bar12": ("step 20, rear bars 12 x 12", dict(T=S2, B=S2), dict(section={k: "bar1212" for k in TIES})),
    "S2_arm13_bar12": ("step 20, arm sockets 13 and rear bars 12 x 12", dict(T=S2, B=S2),
                       dict(depth=arms(13), section={k: "bar1212" for k in TIES})),
    "S2_spokes64": ("step 20, the roof spokes 6 x 4 tubes (bores 6.2)", dict(T=S2, B=S2),
                    dict(section={k: "tube64" for k in SPOKES}, bore={k: 6.2 for k in SPOKES})),
    "S2_head64": ("step 20, the head's truss rods 6 x 4 tubes (bores 6.2)", dict(T=S2, B=S2),
                  dict(section={k: "tube64" for k in HEAD}, bore={k: 6.2 for k in HEAD})),
    "S2_e60": ("step 20, carbon at 60 GPa", dict(T=S2, B=S2), dict(E=60000.0)),
    "S2_spokes64_e60": ("step 20, roof spokes 6 x 4, carbon at 60 GPa", dict(T=S2, B=S2),
                        dict(section={k: "tube64" for k in SPOKES}, bore={k: 6.2 for k in SPOKES}, E=60000.0)),
    "F21_arm13": ("step 21, the arms' core sockets 13 deep", dict(T=S2, B=F21), dict(depth=arms(13))),
    "F21_bar12": ("step 21, rear bars 12 x 12", dict(T=S2, B=F21), dict(section={k: "bar1212" for k in TIES})),
    "F21_arm13_bar12": ("step 21, arm sockets 13 and rear bars 12 x 12", dict(T=S2, B=F21),
                        dict(depth=arms(13), section={k: "bar1212" for k in TIES})),
    "F21_e60": ("step 21, carbon at 60 GPa", dict(T=S2, B=F21), dict(E=60000.0)),
}


def spec(nd, v):
    rec = nd["rec"]; th = rec.get("th", rec.get("theta"))
    R = float(v["R"])
    Rs = min(R, float(v["seat_R"] if v.get("seat_R") else R))
    sp0 = BU.dome(Rs, th, 7.0, v["rho"])
    return BU.dome(R, th, 7.0, v["rho"], sink=v["sink"] * BU.stroke(nd, sp0), screw="M2")


def edit(F, ed):
    for k, (end, mm) in (ed.get("depth") or {}).items():
        m = next(m for m in F["members"] if m["name"] == k)
        m["socket_" + end] = dict(m["socket_" + end], depth_mm=float(mm))
    for k, sec in (ed.get("section") or {}).items():
        next(m for m in F["members"] if m["name"] == k)["section"] = sec
    for k, b in (ed.get("bore") or {}).items():
        m = next(m for m in F["members"] if m["name"] == k)
        for e in ("socket_i", "socket_j"):
            if m.get(e):
                m[e] = dict(m[e], bore_mm=float(b))
    if ed.get("E"):
        for v in F["sections"].values():
            if str(v.get("material", "")).startswith("carbon"):
                v["E"] = float(ed["E"]); v["G"] = float(ed["E"]) / 2.6
    return F


def t4(m):
    r = IM.t4(m, "pinned")
    dirs = {tuple(np.round(x["dir"], 2)): x["v_survive_mps"] for x in r["directions"]}
    w = r["v_survive_min_mps"]; co = r.get("corners") or {}
    return dict(worst=round(float(w["value"]), 3), where=(w.get("failure") or {}).get("where"),
                check=(w.get("failure") or {}).get("check"), dir=w.get("dir"), mean=round(float(r["v_survive_mean_mps"]), 3),
                corner=co.get("v_survive_min_mps"), corner_where=(co.get("failure") or {}).get("where"),
                top=dirs.get((0.0, 0.0, 1.0)), down=dirs.get((0.0, 0.0, -1.0)), rear=dirs.get((-1.0, 0.0, 0.0)))


def run(D, name):
    what, rings, ed = CASES[name]
    laws, masses, reach, info = {}, {}, {}, {}
    for n, nd in D["nodes"].items():
        sp = spec(nd, rings.get(nd["group"], S2))
        L = BU.law_full(nd, sp)
        laws[n] = [list(p) for p in DM.thin(L, 12)]
        masses[n] = round(BU.mass(nd, sp, BU.solid(nd, sp)) + BU.SCREWS["M2"]["hw_g"], 3)
        reach[n] = nd["axis"] * (BU.crown(sp) - 0.2)
        info[n] = dict(R=sp["R"], rho=sp["rho"], sink=round(sp["sink"], 2), stroke=round(BU.stroke(nd, sp), 2),
                       proud=round(BU.crown(sp) - nd["hub"], 2), mass=masses[n])
    F = edit(DR.frame_with(D, laws, masses, reach), ed)
    out = dict(what=what, edits=ed, domes_g=round(sum(masses.values()), 2), nodes=info)
    for tag, lay in (("plain", False), ("layers", True)):
        m = FR.Model(F, layers=lay, assembly=D["asm"])
        out[tag] = t4(m)
        if lay:
            r3 = FR.t3(m, "full")
            over = sorted(k for k, v in r3["member_util"].items() if max(v.values()) > 1.0)
            out["t3"] = dict(worst=round(float(r3["worst_util"]["value"]), 3), check=r3["worst_util"]["check"],
                             member=r3["worst_util"]["detail"].get("member"), over_1=over)
            out["first_mode_hz"] = FR.t5(m)["first_elastic_hz"]
    return out


def main():
    names = sys.argv[1:] or list(CASES)
    D = DR.load("scout")
    path = os.environ.get("REVIEW_OUT") or os.path.join(HERE, "structure_review.json")
    res = json.load(open(path)) if os.path.exists(path) else {}
    res.setdefault("cases", {})
    for n in names:
        t = time.time()
        res["cases"][n] = run(D, n)
        c = res["cases"][n]; L, P_ = c["layers"], c["plain"]
        print(f"{n:16s} domes {c['domes_g']:.2f} g | layers {L['worst']} {L['where']} / {L['mean']} / {L['corner']} | plain {P_['worst']} "
              f"{P_['where']} / {P_['mean']} / {P_['corner']} | T3 {c['t3']['worst']} {c['t3']['member']} ({len(c['t3']['over_1'])} over 1) | "
              f"{c['first_mode_hz']} Hz | {time.time() - t:.0f} s", flush=True)
    res["note"] = ("frame-model what-ifs on the committed build (E): dome laws, masses and reach from the bumper column model; "
                   "edits are setup changes for the next topology pass, not drawn geometry (WEIGHT.md, Structure review)")
    json.dump(res, open(path, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
