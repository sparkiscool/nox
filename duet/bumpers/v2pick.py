"""The v2 picks, from the runs in duet/bumpers/runs/v2/*.jsonl: writes duet/bumpers/print_v2/choice.json for v2build.py
(print files, pictures, landing charts, the shape study). Shape and load path first (the form that strokes most per gram),
then its density; every number below is read from a run row (F: frame model, node-only, sockets x 1.5) or computed here
(E: crush and mass model, v2.py). Run from the repo root:

    python3 duet/bumpers/v2pick.py
"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.bumpers import v2 as V  # noqa: E402

RUNS = os.path.join(HERE, "runs", "v2")
OUT = os.path.join(HERE, "print_v2", "choice.json")

# the picks (DEFAULT) and what they are weighed against
PICK = {
    "scout": dict(
        B=dict(kind="dome", R=32, H=12, rho=0.3, law="hex"),                    # DEFAULT foot: flat hex-core dome
        B_alt=dict(kind="column", a=14, H=11, rho=0.3, law="hex"),              # alternative: flat-plateau hex column
        T=dict(kind="column", a=13, H=13, rho=0.28, law="hex"),                 # top dome: hex column
        plain=dict(kind="dome", R=21, H=15, rho=0.3),                           # plainest that meets: gyroid dome
        T_plain=dict(kind="dome", R=21, H=16, rho=0.28),
        T_old=dict(kind="dome", R=18, H=15, rho=0.25)),                         # the landing rows of the forms ran with it
    "overseer": dict(
        B=dict(kind="column", a=14, H=21, rho=0.2, law="hex", cap=5, rho_cap=0.15),   # DEFAULT: dual-rate hex column
        B_alt=dict(kind="column", a=13, H=23, rho=0.22, law="hex"),                   # alternative: one-rate hex column
        T=dict(kind="column", a=13, H=19, rho=0.2, law="hex"),
        plain=dict(kind="dome", R=20, H=21, rho=0.25),                                # plainest tried: it does not meet
        T_plain=dict(kind="dome", R=20, H=17, rho=0.2),
        T_old=dict(kind="dome", R=20, H=17, rho=0.2)),
}
# landing number = k x (the foot's own crush energy to the case's force cap, J) + b: fitted on the full landing runs
# (scratch proxy2.py over runs/v2/<drone>_*.jsonl); used only for the foaming-TPU alternative, which no run covers (E)
PROXY = {"scout": {"one_foot": (975, 40.74, 11.38)},
         "overseer": {"one_foot": (2025, 8.82, 6.84), "flat": (275, 27.2, 23.76), "tilt": (325, 18.37, 21.11)}}
FOAM_WALL = 0.8      # g/cm3, foamed wall (E: foaming TPU printed hot, about 2/3 of solid)
FOAM_RHO_X = 1.97    # infill raised by this for the same plateau stress at that wall density (E, dome_model.foam_stress)


def key(c):
    return json.dumps(c, sort_keys=True)


def rows(drone, tag):
    p = os.path.join(RUNS, f"{drone}_{tag}.jsonl")
    return [json.loads(l) for l in open(p) if l.strip()] if os.path.exists(p) else []


def land(drone, B, T=None, tags=("final", "fin", "cal", "feet1", "feet2", "s0")):
    """the landing row for foot B (and top T if given); None B: today's domes"""
    for t in tags:
        for r in rows(drone, t):
            if key(r["cfg"].get("B")) == key(B) and (T is None or key(r["cfg"].get("T")) == key(T)):
                return r
    raise KeyError(f"{drone}: no landing row for B {B} T {T}")


def crash(drone, T, B=None):
    for r in rows(drone, "crash"):
        if key(r["cfg"].get("T")) == key(T) and (B is None or key(r["cfg"].get("B")) == key(B)):
            return r
    raise KeyError(f"{drone}: no crash row for T {T} B {B}")


def nums(r):
    return dict(worst=r["worst_cm"], flat=r["flat_cm"], tilt=r["tilt_min_cm"], one_foot=r["one_foot_min_cm"],
                worst_case=r["worst_case"], worst_where=r["worst_where"],
                drops={h: dict(broken=d.get("broken"), foot_N=d.get("foot_N"), stroke_used=d.get("stroke_used"),
                               member=d.get("member")) for h, d in r.get("drops", {}).items()})


def e_cap(L, cap):
    E = 0.0; w0, f0 = 0.0, 0.0
    for w, f in L:
        if f >= cap:
            wc = w0 + (cap - f0) / (f - f0) * (w - w0) if f > f0 else w
            return (E + 0.5 * (f0 + cap) * (wc - w0)) / 1000
        E += 0.5 * (f0 + f) * (w - w0); w0, f0 = w, f
    return E / 1000


def g(drone, c):
    return round(V.part_mass(V.spec(drone, **c)), 2)


def proud(drone, c):
    return round(V.proud(V.spec(drone, **c)), 1)


def foam(drone, B):
    c = dict(B, wall_rho=FOAM_WALL, rho=round(B["rho"] * FOAM_RHO_X, 3))
    if B.get("rho_cap"):
        c["rho_cap"] = round(B["rho_cap"] * FOAM_RHO_X, 3)
    s, s0 = V.spec(drone, **c), V.spec(drone, **B)
    L, L0 = V.law(s), V.law(s0)
    pred = {k: round(kk * e_cap(L, cap) + b, 1) for k, (cap, kk, b) in PROXY[drone].items()}
    pred0 = {k: round(kk * e_cap(L0, cap) + b, 1) for k, (cap, kk, b) in PROXY[drone].items()}
    return dict(wall_rho=FOAM_WALL, rho=c["rho"], rho_cap=c.get("rho_cap"), part_g=round(V.part_mass(s), 2),
                tpu_g=round(V.mass(s), 2), part_g_tpu95a=round(V.part_mass(s0), 2), landing_cm_E=pred,
                landing_cm_E_tpu95a_same_proxy=pred0)


def drop_ladder(drone, c, m=1.0, hs=(5, 10, 15, 20, 25, 30)):
    """the drop coupon (seat block on the floor, the foot crown up, a flat striker of m kg on a guide): the foot's peak crush
    (mm) and force (N) for each drop height (cm), from its own crush law (E); 'bottoms' past the law's end (the heads)"""
    L = V.law_full(V.spec(drone, **c))
    W, F, E = [0.0], [0.0], [0.0]
    for w, f in L:
        E.append(E[-1] + 0.5 * (F[-1] + f) * (w - W[-1]) / 1000); W.append(w); F.append(f)
    out = {}
    for h in hs:
        e = m * 9.81 * h / 100
        if e > E[-1]:
            out[str(h)] = "bottoms"; continue
        i = next(k for k in range(1, len(E)) if E[k] >= e)
        t = (e - E[i - 1]) / (E[i] - E[i - 1]) if E[i] > E[i - 1] else 1.0
        out[str(h)] = dict(crush_mm=round(W[i - 1] + t * (W[i] - W[i - 1]), 1), force_N=round(F[i - 1] + t * (F[i] - F[i - 1])))
    return dict(striker_kg=m, crush_to_heads_mm=round(V.stroke(V.spec(drone, **c)), 1), by_height_cm=out)


def line_land(n, drops=True):
    t = f"worst {n['worst']:.0f}, flat {n['flat']:.0f}, tilt {n['tilt']:.0f} cm (F)"
    br = [h for h, d in sorted(n["drops"].items(), key=lambda t: float(t[0])) if d["broken"]]
    if drops and n["drops"]:
        t += "; drop " + (f"breaks at {br[0]} m" if br else "1.5 m whole")
    return t


def entry(drone, name, c=None, stl=None, r=None, text=None, tpu_g=None):
    lines = []
    if c:
        lines.append(f"{g(drone, c):.2f} g fitted (E), proud {proud(drone, c):.0f} (C)")
    if tpu_g is not None:
        lines.append(f"TPU {tpu_g:.2f} g + the M2 screw (E)")
    if r is not None:
        n = nums(r)
        lines += line_land(n).split("; ")
    if text:
        lines += text
    return dict(name=name, cfg=c, stl=stl, lines=lines)


def main():
    ch = {}
    for drone, P in PICK.items():
        S0 = nums(land(drone, None, None, tags=("s0",)))
        d = dict(B=P["B"], B_alt=P["B_alt"], T=P["T"])
        rB, rA = land(drone, P["B"], P["T"]), land(drone, P["B_alt"], P["T"])
        rP = land(drone, P["plain"])
        d["land"] = dict(B=nums(rB), B_alt=nums(rA), plain=nums(rP), S0=S0)
        cT, cTp, c0 = crash(drone, P["T"], P["B"]), crash(drone, P["T_plain"], P["B"]), crash(drone, None)
        cut = lambda r: {k: r[k] for k in ("worst_cm", "worst_case", "worst_fail", "top_cm", "corner_cm", "mean_cm")}
        d["crash"] = dict(T=cut(cT), T_plain=cut(cTp), S0=cut(c0))
        d["grams"] = dict(B=g(drone, P["B"]), B_alt=g(drone, P["B_alt"]), plain=g(drone, P["plain"]), T=g(drone, P["T"]),
                          T_plain=g(drone, P["T_plain"]))
        d["proud"] = dict(B=proud(drone, P["B"]), B_alt=proud(drone, P["B_alt"]), plain=proud(drone, P["plain"]),
                          T=proud(drone, P["T"]), T_plain=proud(drone, P["T_plain"]))
        d["foam"] = foam(drone, P["B"])
        fc = dict(P["B"], wall_rho=FOAM_WALL, rho=d["foam"]["rho"])
        if d["foam"].get("rho_cap"):
            fc["rho_cap"] = d["foam"]["rho_cap"]
        d["drop_coupon_E"] = dict(B=drop_ladder(drone, P["B"]), B_alt=drop_ladder(drone, P["B_alt"]), foam=drop_ladder(drone, fc))
        d["chart_ref"] = S0["worst"]
        gr = d["grams"]
        s0g = dict(scout=2.18, overseer=3.28)[drone]                  # coupons/README.md, TPU only (E)
        d["chart"] = [(f"today (S0)\nTPU {s0g} g + M2", S0),
                      ("plainest: gyroid dome\n" + ("(meets) " if drone == "scout" else "(fails flat, tilt) ") + f"{gr['plain']} g", nums(rP)),
                      ("DEFAULT: " + ("hex dome" if drone == "scout" else "dual-rate hex\ncolumn") + f" {gr['B']} g", nums(rB)),
                      (f"alternative: hex\ncolumn {gr['B_alt']} g", nums(rA))]
        ch[drone] = d
    # the shape study: each form at its lightest that meets (or the nearest tried), cut through its axis
    s, o = PICK["scout"], PICK["overseer"]
    TS, TO = s["T_old"], o["T_old"]
    no_s1 = ["not run: sinking it needs the slots", "round the socket collars; the pick", "is one full uncut dome"]
    no_cw = ["not run: a PCTG cup round the dome", "adds node mass and no stroke;", "the face is the node worker's"]
    ch["study"] = {
        "scout": [
            entry("scout", "S0 today (sunk, slotted)", stl="duet/bumpers/coupons/scout_b0_bumper_tpu.stl", r=land("scout", None, tags=("s0",)), tpu_g=2.18),
            entry("scout", "S1 sunk + chimney", text=no_s1),
            entry("scout", "L lifted: gyroid dome", s["plain"], r=land("scout", s["plain"], TS)),
            entry("scout", "F flat spheroid", dict(kind="spheroid", A=20, C=8, H=13, rho=0.3),
                  r=land("scout", dict(kind="spheroid", A=20, C=8, H=13, rho=0.3), TS)),
            entry("scout", "E elongated spheroid", text=["none meets 100 cm one foot", "inside the footprint (E: 672", "tried on the crush proxy)"]),
            entry("scout", "RG ring", dict(kind="ring", R=40, H=13, rho=0.3), r=land("scout", dict(kind="ring", R=40, H=13, rho=0.3), TS)),
            entry("scout", "BW bellows", dict(kind="bellows", a=11, H=14, wall=1.6), r=land("scout", dict(kind="bellows", a=11, H=14, wall=1.6), TS)),
            entry("scout", "CW cup on the node", text=no_cw),
            entry("scout", "gyroid column", dict(kind="column", a=13, H=14, rho=0.3), r=land("scout", dict(kind="column", a=13, H=14, rho=0.3), TS)),
            entry("scout", "dual-rate hex dome", dict(kind="dome", R=40, H=12, rho=0.3, law="hex", cap=3, rho_cap=0.15),
                  r=land("scout", dict(kind="dome", R=40, H=12, rho=0.3, law="hex", cap=3, rho_cap=0.15), TS)),
            entry("scout", "ALT hex column", s["B_alt"], r=land("scout", s["B_alt"], s["T"])),
            entry("scout", "DEFAULT hex dome", s["B"], r=land("scout", s["B"], s["T"])),
        ],
        "overseer": [
            entry("overseer", "S0 today (sunk, slotted)", stl="duet/bumpers/coupons/overseer_b1_bumper_tpu.stl", r=land("overseer", None, tags=("s0",)), tpu_g=3.28),
            entry("overseer", "S1 sunk + chimney", text=no_s1),
            entry("overseer", "L lifted: gyroid dome", o["plain"], r=land("overseer", o["plain"], TO)),
            entry("overseer", "F flat spheroid", dict(kind="spheroid", A=14, C=10, H=20, rho=0.28),
                  r=land("overseer", dict(kind="spheroid", A=14, C=10, H=20, rho=0.28), TO)),
            entry("overseer", "E elongated spheroid", dict(kind="spheroid", A=14, C=22, H=23, rho=0.28),
                  r=land("overseer", dict(kind="spheroid", A=14, C=22, H=23, rho=0.28), TO)),
            entry("overseer", "RG ring", dict(kind="ring", R=20, H=21, rho=0.3), r=land("overseer", dict(kind="ring", R=20, H=21, rho=0.3), TO)),
            entry("overseer", "BW bellows", dict(kind="bellows", a=13, H=21, wall=1.2), r=land("overseer", dict(kind="bellows", a=13, H=21, wall=1.2), TO)),
            entry("overseer", "CW cup on the node", text=no_cw),
            entry("overseer", "gyroid column", dict(kind="column", a=15, H=19, rho=0.25), r=land("overseer", dict(kind="column", a=15, H=19, rho=0.25), TO)),
            entry("overseer", "dual-rate hex dome", dict(kind="dome", R=20, H=21, rho=0.2, law="hex", cap=2, rho_cap=0.1),
                  r=land("overseer", dict(kind="dome", R=20, H=21, rho=0.2, law="hex", cap=2, rho_cap=0.1), TO)),
            entry("overseer", "ALT hex column", o["B_alt"], r=land("overseer", o["B_alt"], o["T"])),
            entry("overseer", "DEFAULT dual-rate column", o["B"], r=land("overseer", o["B"], o["T"])),
        ],
    }
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    json.dump(ch, open(OUT, "w"), indent=1, default=float)
    for drone in PICK:
        c = ch[drone]
        print(drone, "grams", c["grams"], "proud", c["proud"])
        print("  land B", {k: c["land"]["B"][k] for k in ("worst", "flat", "tilt")}, "S0", {k: c["land"]["S0"][k] for k in ("worst", "flat", "tilt")})
        print("  crash T", c["crash"]["T"]["worst_cm"], c["crash"]["T"]["top_cm"], c["crash"]["T"]["corner_cm"], "S0",
              c["crash"]["S0"]["worst_cm"], c["crash"]["S0"]["top_cm"], c["crash"]["S0"]["corner_cm"])
        print("  foam", c["foam"])


if __name__ == "__main__":
    main()
