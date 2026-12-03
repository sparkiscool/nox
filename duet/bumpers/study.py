"""Bumper design study (Duet, 3 Dec): every concept on both drones through the same checks.

Spark 3 Dec: "i want to start designing the actual model of the bumpers lets do another design and study checks on it to make
sure we have the optimal design and i want it to be more seamless with the nodes".

Each concept is a rule giving every bumpered node its bumper spec (duet/lib/bumper.py) from the node's own hub, collars and
axis. Per variant: the crush law of every node (column model), mass (bumpers, the PCTG boss they need, the drone's change),
proud of the node's hub, crush stroke, peak force and energy, hover time (propulsion T2 with the cage's measured wash loss),
and crash survival T4 (duet/tests/impact.py on a copy of the drone's frame model with every bumper's law, mass and crown
replaced; print-layer rule on). The Scout's roof-hub dome R0 is left out of every Scout row (being removed, Spark 3 Dec: "what
is the point of the top bumper on the scout it will never hit anything"); its node takes a hit as a bare hub.

usage: python3 duet/bumpers/study.py <scout|overseer> [variant ...]   -> duet/bumpers/runs/<drone>.json
"""
import json, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from duet.bumpers import drones as DR  # noqa: E402
from duet.lib import bumper as BU, dome_model as DM  # noqa: E402


def dome_rule(R, rho_T, rho_B, sink_frac, rs=None, core=None, screw=None):
    """the research dome on its PCTG cone boss; sink_frac of its height (crown to boss apex) moved into the node"""
    def f(D, nd):
        rec = nd["rec"]
        th = rec.get("th", rec.get("theta"))
        r_s = rs if rs is not None else (7.0 if D["name"] == "scout" else rec["rs"])
        RR = R if R is not None else rec["R"]
        rho = rho_T if nd["group"] == "T" else rho_B
        sp = BU.dome(RR, th, r_s, rho)
        sp["sink"] = sink_frac * BU.stroke(nd, sp)
        sp["screw"] = screw
        if core:
            sp["core"] = core
        return sp
    return f


def cap_rule(proud_T, proud_B, rho_T, rho_B, core_T=None, core_B=None, mat="tpu", sleeves=False):
    """the node cap: R = hub + proud (so every node keeps the same stroke over its hub); core (r over the pocket, rho)"""
    def f(D, nd):
        T = nd["group"] == "T"
        R = nd["hub"] + (proud_T if T else proud_B)
        core = core_T if T else core_B
        c = (nd["hub"] + BU.GAP + core[0], core[1]) if core else None
        return BU.cap(R, rho_T if T else rho_B, core=c, mat=mat, sleeves=sleeves)
    return f


# name: (concept, one line, rule)
VARIANTS = {
    "A0": ("A0", "today's research dome, proud: R as built on its PCTG cone boss", dome_rule(None, 0.20, 0.25, 0.0)),
    "A1": ("A1", "the sunk dome (Scout build): same dome and boss moved in half its height, collar slots", dome_rule(None, 0.20, 0.25, 0.5)),
    "A2a": ("A2", "sunk dome, tuned: R 16, denser top (T 30 %, B 20 %)", dome_rule(16.0, 0.30, 0.20, 0.5)),
    "A2b": ("A2", "sunk dome, tuned: R 17, T 30 %, B 20 %", dome_rule(17.0, 0.30, 0.20, 0.5)),
    "A2c": ("A2", "sunk dome, tuned: R 18, T 25 %, B 20 %", dome_rule(18.0, 0.25, 0.20, 0.5)),
    "Ba": ("B", "node cap: ball round the hub, snaps over its equator, no boss; 9 mm proud, T 30 %, B 20 %", cap_rule(9.0, 9.0, 0.30, 0.20)),
    "Bb": ("B", "node cap 10 mm proud, T 30 %, B 20 %", cap_rule(10.0, 10.0, 0.30, 0.20)),
    "Bc": ("B", "node cap 11 mm proud, T 25 %, B 15 %", cap_rule(11.0, 11.0, 0.25, 0.15)),
    "Ca": ("C", "boot: node cap Bb plus 2 mm TPU sleeves over every collar, in two bonded halves", cap_rule(10.0, 10.0, 0.30, 0.20, sleeves=True)),
    "Da": ("D", "graded cap: 9 mm proud, dense core over the hub (45 % T, 35 % B) in a sparse ball (15 % T, 10 % B)",
           cap_rule(9.0, 9.0, 0.15, 0.10, core_T=(2.0, 0.45), core_B=(1.0, 0.35))),
    "Db": ("D", "graded cap: 10 mm proud, core 45 % / 35 %, ball 15 % / 10 %", cap_rule(10.0, 10.0, 0.15, 0.10, core_T=(2.0, 0.45), core_B=(1.0, 0.35))),
    "Dc": ("D", "graded cap: 8 mm proud, core 45 % / 35 %, ball 20 % / 10 %", cap_rule(8.0, 8.0, 0.20, 0.10, core_T=(2.0, 0.45), core_B=(1.0, 0.35))),
    "Bd": ("B", "node cap 10 mm proud, T 30 %, B 30 %", cap_rule(10.0, 10.0, 0.30, 0.30)),
    "Be": ("B", "node cap 11 mm proud, T 30 %, B 25 %", cap_rule(11.0, 11.0, 0.30, 0.25)),
    "Bf": ("B", "node cap 12 mm proud, T 25 %, B 25 %", cap_rule(12.0, 12.0, 0.25, 0.25)),
    "Bg": ("B", "node cap 11 mm proud, T 25 %, B 30 %", cap_rule(11.0, 11.0, 0.25, 0.30)),
    # the centre screw (Spark 3 Dec): the dome counterbored, an M2 button head and washer deep on the boss's face, an insert
    "S1": ("S", "today's sunk dome (R 20, T 20 %, B 25 %) held by a centre M2 screw sunk on the node", dome_rule(None, 0.20, 0.25, 0.5, screw="M2")),
    "S2": ("S", "sunk dome R 18, T 25 %, B 25 %, centre M2 screw", dome_rule(18.0, 0.25, 0.25, 0.5, screw="M2")),
    "S3": ("S", "sunk dome R 18, T 25 %, B 20 %, centre M2 screw", dome_rule(18.0, 0.25, 0.20, 0.5, screw="M2")),
    "S4": ("S", "sunk dome R 19, T 22 %, B 25 %, centre M2 screw", dome_rule(19.0, 0.22, 0.25, 0.5, screw="M2")),
    "OS1": ("S", "sunk dome R 20 on an rs 7 boss, sunk a quarter, T 20 %, B 25 %, centre M2 screw",
            dome_rule(20.0, 0.20, 0.25, 0.25, rs=7.0, screw="M2")),
    "OS2": ("S", "sunk dome R 22 on an rs 7 boss, sunk a quarter, T 20 %, B 25 %, centre M2 screw",
            dome_rule(22.0, 0.20, 0.25, 0.25, rs=7.0, screw="M2")),
    "OS3": ("S", "sunk dome R 20 on an rs 7 boss, sunk a quarter, T 25 %, B 30 %, centre M2 screw",
            dome_rule(20.0, 0.25, 0.30, 0.25, rs=7.0, screw="M2")),
    "Bh": ("B", "node cap: top 11 mm proud 25 %, bottom 10 mm proud 30 %", cap_rule(11.0, 10.0, 0.25, 0.30)),
    "Bi": ("B", "node cap: top 11 mm proud 22 %, bottom 10 mm proud 28 %", cap_rule(11.0, 10.0, 0.22, 0.28)),
    "A2d": ("A2", "sunk dome, tuned: R 18, T 25 %, B 25 %", dome_rule(18.0, 0.25, 0.25, 0.5)),
    "A2e": ("A2", "sunk dome, tuned: R 17, T 30 %, B 30 %", dome_rule(17.0, 0.30, 0.30, 0.5)),
    "Ec": ("E", "PCTG lattice cap: 11 mm proud, T 12 %, B 12 %", cap_rule(11.0, 11.0, 0.12, 0.12, mat="pctg")),
    # the Overseer's own rows (its build: R 26, T 20 %, B 25 %, rs 12 boss)
    "OA2a": ("A2", "sunk dome, smaller: R 20 on an rs 7 boss, T 20 %, B 25 %", dome_rule(20.0, 0.20, 0.25, 0.5, rs=7.0)),
    "OBa": ("B", "node cap 11 mm proud, T 20 %, B 25 %", cap_rule(11.0, 11.0, 0.20, 0.25)),
    "OBb": ("B", "node cap 12 mm proud, T 25 %, B 30 %", cap_rule(12.0, 12.0, 0.25, 0.30)),
    "OBc": ("B", "node cap 14 mm proud, T 20 %, B 25 %", cap_rule(14.0, 14.0, 0.20, 0.25)),
    "OCa": ("C", "boot: node cap OBb plus 2 mm TPU sleeves, two bonded halves", cap_rule(12.0, 12.0, 0.25, 0.30, sleeves=True)),
    "ODa": ("D", "graded cap 11 mm proud: core 45 % / 45 % over the hub in a 15 % / 20 % ball",
            cap_rule(11.0, 11.0, 0.15, 0.20, core_T=(2.0, 0.45), core_B=(2.0, 0.45))),
    "OEa": ("E", "PCTG lattice cap: 12 mm proud, T 10 %, B 12 %", cap_rule(12.0, 12.0, 0.10, 0.12, mat="pctg")),
    "Ea": ("E", "PCTG lattice cap (single use): 10 mm proud, gyroid T 12 %, B 8 %", cap_rule(10.0, 10.0, 0.12, 0.08, mat="pctg")),
    "Eb": ("E", "PCTG lattice cap: 9 mm proud, T 12 %, B 8 %", cap_rule(9.0, 9.0, 0.12, 0.08, mat="pctg")),
}


def current_bumper_mass(D):
    """g of the bumpers and their PCTG bosses in the build today (R0 kept for the Scout: it goes in another job)"""
    k = D["cfg"]["key"]
    m = sum(r["mass"] for n, r in D["A"][k].items() if n not in D["cfg"]["drop"])
    return m


def evaluate(D, rule, run_t4=True):
    laws, masses, reach, ndm, rows = {}, {}, {}, {}, {}
    for n, nd in D["nodes"].items():
        sp = rule(D, nd)
        so = BU.solid(nd, sp)
        L = BU.law_full(nd, sp)
        m = BU.mass(nd, sp, so) + (BU.SCREWS[sp["screw"]]["hw_g"] if sp.get("screw") else 0.0)
        sm = BU.seat_mass(nd, sp)
        laws[n] = [list(p) for p in DM.thin(L, 12)]
        masses[n] = round(m, 3)
        reach[n] = nd["axis"] * (BU.crown(sp) - 0.2)
        rows[n] = dict(spec={k: v for k, v in sp.items() if k != "kind"} | dict(kind=sp["kind"]), mass_g=round(m, 2),
                       seat_g=round(sm, 2), proud_mm=round(BU.crown(sp) - nd["hub"], 2), crown_mm=round(BU.crown(sp), 2),
                       stroke_mm=round(BU.stroke(nd, sp), 2), peak_N=round(L[-1][1], 0),
                       F_at_half_stroke_N=round(float(np.interp(0.5 * BU.stroke(nd, sp), *zip(*L))), 0),
                       E_J={str(F): round(DM.energy(L, F), 3) for F in (135, 300, 500, 700)}, volume_mm3=round(so.volume(), 0),
                       screw=BU.screw_report(nd, sp), insert_wall_overlap_mm3=BU.insert_check(nd, sp),
                       law=laws[n])
        ndm[n] = sm
    out = dict(nodes=rows, bumpers_g=round(sum(masses.values()), 2), seats_g=round(sum(ndm.values()), 2))
    # the boss the build has today (cone boss on every node): the change in PCTG is this concept's seats less today's
    base = DR.CFG[D["name"]]
    if run_t4:
        seat_now = {n: BU.seat_mass(nd, A1_SPEC(D, nd)) for n, nd in D["nodes"].items()} if D["name"] == "scout" else \
            {n: BU.seat_mass(nd, BU.dome(nd["rec"]["R"], nd["rec"]["theta"], nd["rec"]["rs"], nd["rec"]["infill"]))
             for n, nd in D["nodes"].items()}
        dn = {n: ndm[n] - seat_now[n] for n in ndm}
        F = DR.frame_with(D, laws, masses, reach, dn)
        t = time.time()
        out["t4"] = DR.t4(D, F)
        out["t4"]["s"] = round(time.time() - t, 1)
        out["seat_change_g"] = round(sum(dn.values()), 2)
    return out


def A1_SPEC(D, nd):
    return VARIANTS["A1"][2](D, nd)


def main():
    d = sys.argv[1]
    names = sys.argv[2:] or list(VARIANTS)
    D = DR.load(d)
    path = os.path.join(HERE, "runs", f"{d}.json")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    res = json.load(open(path)) if os.path.exists(path) else {}
    now = current_bumper_mass(D)
    for v in names:
        c, line, rule = VARIANTS[v]
        r = evaluate(D, rule)
        r.update(concept=c, what=line)
        dm = r["bumpers_g"] - now + r.get("seat_change_g", 0.0)
        r["drone_change_g"] = round(dm, 2)         # against today's build without the Scout's R0 dome
        r["drone_g"] = round(D["A"]["mass_total_g"] - sum(D["A"][D["cfg"]["key"]][n]["mass"] for n in D["cfg"]["drop"]) + dm, 1)
        r["hover_min"] = round(DR.hover(D, r["drone_g"]), 2)
        res[v] = r
        print(v, c, "bumpers", r["bumpers_g"], "seats", r["seats_g"], "drone", r["drone_change_g"], "hover", r["hover_min"],
              "T4", r["t4"], flush=True)
        json.dump(res, open(path, "w"), indent=1)


if __name__ == "__main__":
    main()
