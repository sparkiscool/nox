"""The joint study's field (duet/joints/STUDY.md, 4 Dec): the geometry candidates (own dynamic solves) and the capacity probes
(read off the same solves) for each V2 drone, and the stages that drop them. Every number E unless marked.

Mirror: every edit names both mirror members (CLAUDE.md, perfect left-right symmetry); a print direction on a centre node lies
in its x-z plane so both mirror sockets see the same layers.
"""
import math, itertools

S2 = 1 / math.sqrt(2)
SIN = lambda a: math.sin(math.radians(a))   # noqa: E731
COS = lambda a: math.cos(math.radians(a))   # noqa: E731

# ------------------------------------------------------------------------------------------------------------------ stages
STAGES = {
    "overseer": {
        # the governing tilt and one foot (ring pull-out at B7), then what governs once the ring holds: corner XB7 (T7-T0),
        # one foot XB1 (B1-CS+ moment), the pack strap (flat), one mirror side (confirm data, F). A drop takes 25 to 45 s on
        # this box (M), so five cases at three heights
        "A": dict(cases=["tilt20 az135 ", "one foot XB2 ", "corner hit 35 g on XB7", "one foot XB1 ", "flat "],
                  heights=[14.0, 26.0, 48.0]),
        "T": dict(cases=["tilt20 az135 "], heights=[17.2, 22.0]),           # the smoke
    },
    "scout": {
        # the slap (az180) and the boom's other cases, then the roof tie (flat, R0-CR0) and the pods (az315, one foot UB4)
        "A": dict(cases=["tilt20 az180 ", "one foot UB3 ", "flat ", "one foot UB4 ", "tilt20 az315 "],
                  heights=[16.0, 30.0, 55.0]),
        "T": dict(cases=["tilt20 az180 "], heights=[23.1, 30.0]),           # the smoke
    },
}

# -------------------------------------------------------------------------------------------------------- geometry field
GEOM = {"overseer": {}, "scout": {}}
O, S = GEOM["overseer"], GEOM["scout"]

O["o0"] = dict(edits=[], what="today's V2 (overseer_duet_topo.frame.json)")
O["o_ring64"] = dict(edits=[("section", "B7-B0", "tube64tL", 18.0, 3.0), ("section", "B6-B7", "tube64tL", 18.0, 3.0)],
                     what="ring B6-B7-B0 as 6 x 4 tubes, sockets 18 / 3.0 (as HL-B0); a cross pin possible")
O["o_through"] = dict(edits=[("move", ["B7", "XB7"], [3.0, 0.0, 0.0], None), ("through", "B7", "B6-B7", "B7-B0", 40.0)],
                      what="B7 3.0 forward onto the line B0-B6 (row 30's move, NA-B7 kept), the ring one 3 mm rod through a "
                           "40 mm bore in B7")
O["o_twin"] = dict(edits=[("member", "B7", "B0", "rod3L", "cage", 22.5, 3.0, "B7-B0b"),
                          ("member", "B6", "B7", "rod3L", "cage", 22.5, 3.0, "B6-B7b")],
                   what="a second 3 mm ring rod beside each (8 apart in z, E), 22.5 / 3.0 sockets")
O["o_tieB0"] = dict(edits=[("member", "B0", "CQF+", "rod3L", "arm", 22.5, 3.0), ("member", "B6", "CQF-", "rod3L", "arm", 22.5, 3.0)],
                    what="a 3 mm tie B0 to the core's front quad (CQF), sharing B0's outward push with the ring")

S["s0"] = dict(edits=[], what="today's V2 (scout_duet.frame.json)")
S["s_brace"] = dict(edits=[("node", "HT", (92.0, 0.0, 2.0), "head"), ("member", "HT", "CR0", "c_struct", "head", 10.0, 2.0)],
                    what="a 3 mm brace from a new socket on the head frame's top (92, 0, 2) to the core's roof-tie node CR0: "
                         "boom and brace a truss (24 deep at the core)")
S["s_brace_d"] = dict(edits=[("node", "HT", (92.0, 0.0, 2.0), "head"), ("member", "HT", "CR0", "c_struct", "head", 15.0, 3.0)],
                      what="the brace with 15 / 3.0 sockets")
S["s_brace64"] = dict(edits=[("node", "HT", (92.0, 0.0, 2.0), "head"), ("member", "HT", "CR0", "tube64", "head", 18.0, 3.1)],
                      what="the brace as a 6 x 4 tube, 18 / 3.1 sockets")
S["s_diag"] = dict(edits=[("member", "HB", "CR0", "c_struct", "head", 10.0, 2.0)],
                   what="a 3 mm diagonal from the boom's head socket HB to CR0 (no new head node)")
S["s_strut64"] = dict(edits=[("section", "CB0-HL", "tube64", 18.0, 3.1), ("section", "CB3-HR", "tube64", 18.0, 3.1)],
                      what="the two head struts CB0-HL, CB3-HR as 6 x 4 tubes, 18 / 3.1")
S["s_chup"] = dict(edits=[("move", ["CH"], [0.0, 0.0, 12.0], None)],
                   what="the boom's core socket CH 12 up (z 0): boom and struts 18 apart at the core instead of 6")
S["s_back10"] = dict(edits=[("move", ["HB", "HL", "HR"], [-10.0, 0.0, 0.0], "head")],
                     what="the head 10 back (shorter boom); the camera's field to check")
S["s_servo"] = dict(edits=[("body_mass", "head", -9.0, "CH")],
                    what="the tilt servo (9 g) off the head into the core (a pushrod tilt), a layout change")
S["s_hbb7"] = dict(edits=[("member", "HB", "B7", "c_struct", "head", 10.0, 2.0)],
                   what="a 3 mm tie from HB to the cage's front bottom node B7 (below the camera: its field to check)")
# the full run put the tie's B7 socket first in the corner hit on UB7 (moment, 19.4 cm, F): the tie with 15 / 3.0 sockets
S["s_tie15"] = dict(edits=[("member", "HB", "B7", "c_struct", "head", 15.0, 3.0)],
                    what="the HB-B7 tie with 15 / 3.0 sockets (moment capacity x 2.25 at each end)")

# the finalists with their socket changes in the frame (so the dynamic solve has the deeper sockets' end stiffness too)
T70_13 = [("sock", "T7-T0", "*", dict(depth=13.5, wall=3.0))]
RING_B0_30 = [("sock", "B7-B0", "j", dict(depth=30.0)), ("sock", "B6-B7", "i", dict(depth=30.0))]
O["o_f1"] = dict(edits=O["o_through"]["edits"] + T70_13 + RING_B0_30,
                 what="through B7, T7-T0 13.5 / 3.0, the ring's B0 / B6 sockets 30")
O["o_f2"] = dict(edits=O["o_through"]["edits"] + T70_13, what="through B7, T7-T0 13.5 / 3.0")
# o_f2's full run: one foot XB1 at 30 deg (B1-CS+ moment) 30.9 cm, the ring's B0 end next: the margin needs both (F)
O["o_f4"] = dict(edits=O["o_f2"]["edits"] + RING_B0_30 + [("sock", "B1-CS+", "*", dict(depth=24.0)),
                                                         ("sock", "B5-CS-", "*", dict(depth=24.0))],
                 what="through B7, T7-T0 13.5 / 3.0, the ring's B0 / B6 sockets 30, B1-CS+ / B5-CS- sockets 24")
O["o_f3"] = dict(edits=[("print_dir", "B7", (0.0, 0.0, 1.0))] + T70_13 +
                 [("sock", "B7-B0", "*", dict(depth=30.0)), ("sock", "B6-B7", "*", dict(depth=30.0))],
                 what="B7 printed dish up (build dir z), T7-T0 13.5 / 3.0, the ring sockets 30")
# the in-flight check (T4, 1.5 m/s) on the pick: the nose's two 3 mm rods to the top ring buckle first (today 1.28 m/s, the
# pick 1.49); a pointer only, T4 alone (not a landing candidate)
O["o_f2_na64"] = dict(edits=O["o_f2"]["edits"] + [("section", "NA-T0", "tube64t", 18.0, 3.0),
                                                  ("section", "NA-T7", "tube64t", 18.0, 3.0)],
                      what="o_f2 with the nose rods NA-T0 / NA-T7 as 6 x 4 tubes, 18 / 3.0 (T4 only)")
for L in (20.0, 22.0, 24.0, 26.0):
    S[f"s_c{L:g}"] = dict(edits=[("sock", "CH-HB", "i", dict(depth=L))], what=f"the boom's core socket {L:g} deep (from 18)")
S["s_c24_r15"] = dict(edits=[("sock", "CH-HB", "i", dict(depth=24.0)), ("sock", "R0-CR0", "*", dict(depth=15.0)),
                             ("sock", "R0-CR2", "*", dict(depth=15.0))], what="boom core socket 24, roof ties 15")

# combinations of geometries (the probes combine on top of each)
O["o_through_tie"] = dict(edits=O["o_through"]["edits"] + O["o_tieB0"]["edits"], what="o_through + o_tieB0")
S["s_brace_chup"] = dict(edits=S["s_chup"]["edits"] + S["s_brace"]["edits"], what="s_chup + s_brace")
S["s_brace_strut"] = dict(edits=S["s_brace"]["edits"] + S["s_strut64"]["edits"], what="s_brace + s_strut64")


# ----------------------------------------------------------------------------------------------------------- probe field
def sock(pairs, depth=None, wall=None):
    """{(member, end): dict(depth, wall)} for a list of (member, end)"""
    d = {}
    for p in pairs:
        s = {}
        if depth is not None:
            s["depth"] = depth
        if wall is not None:
            s["wall"] = wall
        d[p] = s
    return d


def merge(*ds):
    out = {}
    for d in ds:
        for k, v in d.items():
            out.setdefault(k, {}).update(v)
    return out


RING_B7 = [("B7-B0", "i"), ("B6-B7", "j")]
RING = [("B7-B0", "*"), ("B6-B7", "*")]
T70 = [("T7-T0", "*")]
B1CS = [("B1-CS+", "*"), ("B5-CS-", "*")]
NAB = [("NA-B0", "*"), ("NA-B6", "*")]
B7DIRS = {"today": None, "z": (0.0, 0.0, 1.0), "x": (1.0, 0.0, 0.0)}
for a in (15, 30, 45, 60, 75):
    B7DIRS[f"xz{a}"] = (SIN(a), 0.0, COS(a))
    B7DIRS[f"-xz{a}"] = (-SIN(a), 0.0, COS(a))

PO = {"c0": dict(what="the V2 capacities (CAP_V2)"),
      "cap3d": dict(caps=dict(bond_cap_d=3.0), what="glue bond capped at 3 d (shear lag, research 3.4): a sensitivity")}
for k, b in B7DIRS.items():
    if b:
        PO[f"b7_{k}"] = dict(bdir={"B7": b}, what=f"B7 printed with build direction {tuple(round(v, 3) for v in b)}")
PO["b7_y"] = dict(bdir={"B7": (0.0, 1.0, 0.0)}, what="B7 printed along y (both ring sockets across layers): the worst")
for L in (9.0, 13.5, 18.0, 30.0, 36.0, 45.0):
    PO[f"ringB7_{L:g}"] = dict(sock=sock(RING_B7, L), what=f"ring sockets at B7 {L:g} deep")
    PO[f"ring_{L:g}"] = dict(sock=sock(RING, L), what=f"ring sockets both ends {L:g} deep")
    PO[f"ring_{L:g}_cap3d"] = dict(sock=sock(RING, L), caps=dict(bond_cap_d=3.0), what=f"ring {L:g} deep, bond capped at 3 d")
for w in (2.0, 4.0, 5.0, 6.0):
    PO[f"ringwall_{w:g}"] = dict(sock=sock(RING, wall=w), wall_model=True, what=f"ring socket walls {w:g} (Lame on bearing)")
PO["sleeveB7"] = dict(sleeve={("B7-B0", "i"): dict(Ls_in=18.0, Ls=40.0), ("B6-B7", "j"): dict(Ls_in=18.0, Ls=40.0)},
                      what="a 6 x 4 sleeve 40 long glued over the ring rod at B7, 18 of it in a 6.2 socket")
PO["sleeve_all"] = dict(sleeve={(m, e): dict(Ls_in=18.0, Ls=40.0) for m in ("B7-B0", "B6-B7") for e in "ij"},
                        what="the sleeve at both ends of both ring rods")
for L in (13.5, 18.0, 22.5):
    PO[f"t70_{L:g}"] = dict(sock=sock(T70, L, 3.0), what=f"T7-T0 sockets {L:g} / 3.0 (from 9 / 2.0)")
for L in (24.0, 30.0):
    PO[f"b1cs_{L:g}"] = dict(sock=sock(B1CS, L), what=f"B1-CS+ / B5-CS- sockets {L:g} deep (from 18)")
PO["nab_13.5"] = dict(sock=sock(NAB, 13.5, 3.0), what="NA-B0 / NA-B6 sockets 13.5 / 3.0 (from 9 / 2.0)")
# the combinations: B7's print direction x ring depth x the next joints (T7-T0, B1-CS+)
for bk, rd, td, bd in itertools.product(["today", "z", "x", "xz45", "-xz45"], [22.5, 30.0, 36.0], [9.0, 13.5, 18.0, 22.5],
                                        [18.0, 24.0, 30.0]):
    spec = dict(sock=merge(sock(RING, rd) if rd != 22.5 else {}, sock(T70, td, 3.0) if td != 9.0 else {},
                           sock(B1CS, bd) if bd != 18.0 else {}))
    if B7DIRS[bk]:
        spec["bdir"] = {"B7": B7DIRS[bk]}
    spec["what"] = f"B7 {bk}, ring {rd:g}, T7-T0 {td:g}/3, B1-CS {bd:g}"
    PO[f"k_{bk}_r{rd:g}_t{td:g}_b{bd:g}"] = spec

CHHB_I = [("CH-HB", "i")]
CHHB = [("CH-HB", "*")]
R0C = [("R0-CR0", "*"), ("R0-CR2", "*")]
STR = [("CB0-HL", "*"), ("CB3-HR", "*")]
PS = {"c0": dict(what="the V2 capacities (CAP_V2)"),
      "cap3d": dict(caps=dict(bond_cap_d=3.0), what="glue bond capped at 3 d: a sensitivity")}
for L in (24.0, 30.0, 36.0):
    PS[f"chhbI_{L:g}"] = dict(sock=sock(CHHB_I, L), what=f"the boom's core socket {L:g} deep (from 18): a boss forward of the core")
    PS[f"chhb_{L:g}"] = dict(sock=sock(CHHB, L), what=f"both boom sockets {L:g} deep")
for w in (4.0, 5.0, 6.0):
    PS[f"chhbwall_{w:g}"] = dict(sock=sock(CHHB, wall=w), wall_model=True, what=f"boom socket walls {w:g} (Lame on bearing)")
for k, b in {"hub_xz45": (S2, 0.0, S2), "hub_-xz45": (-S2, 0.0, S2), "hub_x": (1.0, 0.0, 0.0)}.items():
    PS[k] = dict(bdir_sock={("CH-HB", "i"): b}, dm=5.0,
                 what=f"the boom's core socket in its own hub printed with build direction {tuple(round(v, 3) for v in b)}, "
                      "screwed to the core (5 g E)")
for L in (15.0, 20.0):
    PS[f"r0c_{L:g}"] = dict(sock=sock(R0C, L), what=f"roof ties R0-CR0 / R0-CR2 sockets {L:g} (from 10)")
PS["strut_15"] = dict(sock=sock(STR, 15.0, 3.0), what="head struts' sockets 15 / 3.0 (from 10 / 2.0)")
for cd, rd in itertools.product([18.0, 24.0, 30.0, 36.0], [10.0, 15.0, 20.0]):
    PS[f"k_c{cd:g}_r{rd:g}"] = dict(sock=merge(sock(CHHB_I, cd) if cd != 18.0 else {}, sock(R0C, rd) if rd != 10.0 else {}),
                                    what=f"boom core socket {cd:g}, roof ties {rd:g}")
# the 30 cm target (Spark 4 Dec, via the coordinator, DEFAULT): the least depth that clears it, in finer steps
for L in (19.0, 20.0, 21.0, 22.0, 26.0, 28.0):
    PS[f"chhbI_{L:g}"] = dict(sock=sock(CHHB_I, L), what=f"the boom's core socket {L:g} deep (from 18)")
for cd, rd in itertools.product([20.0, 22.0, 26.0, 28.0], [12.5, 15.0]):
    PS[f"k_c{cd:g}_r{rd:g}"] = dict(sock=merge(sock(CHHB_I, cd), sock(R0C, rd)), what=f"boom core socket {cd:g}, roof ties {rd:g}")
PS["chhbJ_24"] = dict(sock=sock([("CH-HB", "j")], 24.0), what="the boom's head socket 24 deep (from 18)")
PS["tie15"] = dict(sock=sock([("HB-B7", "*")], 15.0, 3.0), what="the HB-B7 tie's sockets 15 / 3.0 (on s_hbb7: s_tie15's capacities)")
PROBES = {"overseer": PO, "scout": PS}

# the carbon check (a sensitivity, not the pick's model: --model v2 keeps the rods surviving, Spark's crashes): |N| / A + M c / I
# over the section's strength (landing_model rods "bend"); a stronger socket can move the first failure into the rod or tube
RODS_FOR = {"overseer": ["c0", "b7_z", "t70_13.5", "ring_30", "k_today_r30_t13.5_b18", "k_z_r30_t13.5_b18", "k_today_r30_t13.5_b24"],
            "scout": ["c0", "chhbI_20", "chhbI_22", "chhbI_24", "chhbI_26", "chhbI_30", "chhbI_36", "k_c24_r15", "r0c_15", "tie15"]}
for _d, _P in PROBES.items():
    for _n in RODS_FOR[_d]:
        _s = dict(_P[_n]); _s["caps"] = dict(_s.get("caps", {}), rods="bend"); _s["what"] = _P[_n]["what"] + " (carbon bend check)"
        _P[f"{_n}_rods"] = _s

# the sources' bracket (duet/tests/landing_field.py v2 low / v2 high) on chosen probes: name@low, name@high
BRACKET = {"low": dict(tau=4.0, rate=1.0, bearing=30.0), "high": dict(tau=8.0, rate=1.4)}
BRACKET_FOR = {"overseer": ["c0", "b7_z", "ring_36", "sleeveB7", "ring_30", "t70_13.5", "t70_18", "k_z_r22.5_t13.5_b18", "k_z_r30_t13.5_b18", "k_z_r30_t18_b24",
                            "k_today_r30_t13.5_b18", "k_today_r36_t18_b18", "k_today_r36_t18_b24", "k_today_r30_t13.5_b24"],
               "scout": ["c0", "chhbI_20", "chhbI_22", "chhbI_24", "chhbI_26", "chhbI_28", "chhbI_30", "chhbI_36",
                         "k_c24_r15", "k_c26_r15", "k_c28_r15", "k_c30_r15", "r0c_15", "tie15"]}
for _d, _P in PROBES.items():
    for _n in BRACKET_FOR[_d]:
        if _n not in _P:
            continue
        for _b, _cv in BRACKET.items():
            _s = dict(_P[_n]); _s["caps"] = dict(_s.get("caps", {}), **_cv); _s["what"] = _P[_n]["what"] + f" ({_b} bracket)"
            _P[f"{_n}@{_b}"] = _s
