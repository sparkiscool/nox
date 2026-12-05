"""The joint study's candidate list (the field as reported, duet/joints/STUDY.md) and the picks drawn on their frames.
A candidate is a geometry of duet/joints/field.py GEOM (its own dynamic solves) with a capacity probe of PROBES on it.
kind: base, socket, print, member, layout, combo."""

C = lambda label, geom, probe, kind, what: dict(label=label, geom=geom, probe=probe, kind=kind, what=what)   # noqa: E731

CANDIDATES = {
    "overseer": [
        C("today", "o0", "c0", "base", "V2 as built"),
        C("B7 print z", "o0", "b7_z", "print", "B7 printed dish up like B0 / B6 (build dir z): the ring sockets in the layers"),
        C("B7 print x", "o0", "b7_x", "print", "B7 printed nose down (build dir x)"),
        C("B7 print xz45", "o0", "b7_xz45", "print", "B7 printed at 45 deg in x-z"),
        C("ring 30", "o0", "ring_30", "socket", "ring sockets 22.5 -> 30, both ends"),
        C("ring 36", "o0", "ring_36", "socket", "ring sockets 22.5 -> 36 (12 d), both ends"),
        C("ring 45", "o0", "ring_45", "socket", "ring sockets 22.5 -> 45 (15 d), both ends"),
        C("ring 36 at B7", "o0", "ringB7_36", "socket", "ring sockets at B7 only 36"),
        C("ring walls 5", "o0", "ringwall_5", "socket", "ring socket walls 3.0 -> 5.0 (Lame)"),
        C("ring sleeve at B7", "o0", "sleeveB7", "socket", "6 x 4 sleeve 40 long over the rod at B7, 18 in a 6.2 socket"),
        C("ring sleeves", "o0", "sleeve_all", "socket", "the sleeve at all four ring ends"),
        C("ring 6x4", "o_ring64", "c0", "member", "ring rods as 6 x 4 tubes, 18 / 3.0 (a cross pin possible)"),
        C("ring twin", "o_twin", "c0", "member", "a second 3 mm rod beside each ring rod"),
        C("B0 tie", "o_tieB0", "c0", "member", "3 mm tie B0 to the core's front quad CQF (and mirror)"),
        C("through B7", "o_through", "c0", "member", "B7 3 forward onto the line, the ring one rod through a 40 bore in B7"),
        C("T7-T0 18/3", "o0", "t70_18", "socket", "T7-T0 sockets 9 / 2 -> 18 / 3 (the next joint)"),
        C("B1-CS 24", "o0", "b1cs_24", "socket", "B1-CS+ / B5-CS- sockets 18 -> 24 (the one after)"),
        C("through + B0 30", "o_through", "ring_30", "combo", "through B7, the ring's B0 / B6 sockets 30"),
        C("through + B0 36", "o_through", "ring_36", "combo", "through B7, the ring's B0 / B6 sockets 36"),
        C("through + B0 30 + T7-T0 13.5", "o_through", "k_today_r30_t13.5_b18", "combo", "and T7-T0 13.5 / 3"),
        C("through + B0 36 + T7-T0 18", "o_through", "k_today_r36_t18_b18", "combo", "and T7-T0 18 / 3"),
        C("through + B0 36 + T7-T0 18 + B1-CS 24", "o_through", "k_today_r36_t18_b24", "combo", "and B1-CS 24"),
        C("through + tie", "o_through_tie", "c0", "combo", "through B7 and the B0 ties"),
        C("print z + ring 30 + T7-T0 18 + B1-CS 24", "o0", "k_z_r30_t18_b24", "combo", "B7 print z with the next joints"),
        C("ring 36 + T7-T0 18 + B1-CS 24", "o0", "k_today_r36_t18_b24", "combo", "no through, sockets only"),
    ],
    "scout": [
        C("today", "s0", "c0", "base", "V2 as built"),
        C("boom core 24", "s0", "chhbI_24", "socket", "boom socket at the core 18 -> 24 (a boss forward of the core)"),
        C("boom core 30", "s0", "chhbI_30", "socket", "boom socket at the core 18 -> 30"),
        C("boom core 36", "s0", "chhbI_36", "socket", "boom socket at the core 18 -> 36"),
        C("boom both 30", "s0", "chhb_30", "socket", "both boom sockets 30"),
        C("boom walls 5", "s0", "chhbwall_5", "socket", "boom socket walls 3.1 -> 5 (Lame)"),
        C("boom hub 45", "s0", "hub_xz45", "print", "the boom's core socket in its own hub printed at 45 deg (5 g E)"),
        C("brace 3mm", "s_brace", "c0", "member", "3 mm brace head top (92, 0, 2) to CR0: boom and brace a truss"),
        C("brace 3mm 15/3", "s_brace_d", "c0", "member", "the brace with 15 / 3.0 sockets"),
        C("brace 6x4", "s_brace64", "c0", "member", "the brace as a 6 x 4 tube"),
        C("diagonal HB-CR0", "s_diag", "c0", "member", "3 mm diagonal from the boom's head end HB to CR0"),
        C("struts 6x4", "s_strut64", "c0", "member", "head struts CB0-HL / CB3-HR as 6 x 4"),
        C("tie HB-B7", "s_hbb7", "c0", "member", "3 mm tie HB to the cage's front bottom B7 (below the camera)"),
        C("CH up 12", "s_chup", "c0", "layout", "the boom's core socket 12 up"),
        C("head back 10", "s_back10", "c0", "layout", "the head 10 back"),
        C("servo to core", "s_servo", "c0", "layout", "the 9 g tilt servo off the head"),
        C("roof ties 15", "s0", "r0c_15", "socket", "R0-CR0 / R0-CR2 sockets 10 -> 15 (the next joint)"),
        C("boom 30 + roof 15", "s0", "k_c30_r15", "combo", "boom core socket 30, roof ties 15"),
        C("boom 36 + roof 20", "s0", "k_c36_r20", "combo", "boom core socket 36, roof ties 20"),
        C("brace + roof 15", "s_brace", "r0c_15", "combo", "the 3 mm brace, roof ties 15"),
        C("brace + roof 20", "s_brace", "r0c_20", "combo", "the 3 mm brace, roof ties 20"),
        C("brace + boom 24 + roof 15", "s_brace", "k_c24_r15", "combo", "the brace, boom core 24, roof ties 15"),
        C("brace 15/3 + roof 15", "s_brace_d", "r0c_15", "combo", "the brace 15 / 3, roof ties 15"),
        C("boom core 20", "s0", "chhbI_20", "socket", "boom socket at the core 18 -> 20"),
        C("boom core 22", "s0", "chhbI_22", "socket", "boom socket at the core 18 -> 22"),
    ],
}
# sensitivity rows (not candidates): the 3 d bond cap on today and on the leaders
SENS = {"overseer": [("o0", "cap3d"), ("o_through", "cap3d")], "scout": [("s0", "cap3d"), ("s_brace", "cap3d")]}

# the finalists: a geometry with its sockets in the frame (field.py GEOM), its full --model v2 run with the 30 deg faces, and
# the stage A candidate (geom, probe) its bracket and carbon check are read from
F_ = lambda name, label, geom, ladder, what: dict(name=name, label=label, geom=geom, probe="c0", ladder=ladder, what=what)  # noqa: E731
FINAL = {
    "overseer": [
        F_("today", "today", "o0", ("o0", "c0"), "V2 as built"),
        F_("f2", "through B7 + T7-T0 13.5", "o_f2", ("o_through", "t70_13.5"),
           "B7 3 forward onto the B0-B6 line, the ring one 3 mm rod through a 40 mm bore in B7; T7-T0 sockets 9 / 2.0 -> 13.5 / 3.0"),
        F_("f1", "through B7 + T7-T0 13.5 + ring 30", "o_f1", ("o_through", "k_today_r30_t13.5_b18"),
           "f2 and the ring's sockets at B0 / B6 22.5 -> 30"),
        F_("f3", "B7 print z + T7-T0 13.5 + ring 30", "o_f3", ("o0", "k_z_r30_t13.5_b18"),
           "B7 printed dish up (no move, no through-bore), T7-T0 13.5 / 3.0, the ring sockets 30 at both ends"),
    ],
    "scout": [
        F_("today", "today", "s0", ("s0", "c0"), "V2 as built"),
        F_("tie", "3 mm tie HB-B7", "s_hbb7", ("s_hbb7", "c0"),
           "a 3 mm tie (c_struct, sockets 10 / 2.0) from the boom's head socket HB down to the cage's front bottom node B7"),
        F_("tie15", "3 mm tie HB-B7, sockets 15", "s_tie15", ("s_hbb7", "tie15"),
           "the tie with 15 / 3.0 sockets (its B7 socket governed the corner hit on UB7 at 10 / 2.0)"),
        F_("brace", "3 mm brace HT-CR0", "s_brace", ("s_brace", "c0"),
           "a 3 mm brace (c_struct, 10 / 2.0) from a new socket on the head frame's top (92, 0, 2) to the core's roof node CR0"),
        F_("boom22", "boom core socket 22", "s_c22", ("s0", "chhbI_22"), "the boom's socket in the core 18 -> 22 deep"),
    ],
}

# the picks drawn on their frames (edits as duet/joints/frames.py PICKS)
from duet.joints.frames import PICKS as _P   # noqa: E402
PICK_SPECS = {
    "overseer": {
        "through": dict(edits=_P["overseer_through"], title="the ring one rod through B7, T7-T0 sockets 13.5 / 3.0",
                        highlight=["B6-B7", "B7-B0", "T7-T0"], zoom=((60.0, 320.0), (-280.0, 280.0), (-150.0, 80.0))),
        "through_ring30": dict(edits=_P["overseer_through_ring30"], title="and the ring's B0 / B6 sockets 30",
                               highlight=["B6-B7", "B7-B0", "T7-T0"], zoom=((60.0, 320.0), (-280.0, 280.0), (-150.0, 80.0))),
    },
    "scout": {
        "brace": dict(edits=_P["scout_brace"], title="a 3 mm brace from the head frame's top (HT) to the core's roof node CR0",
                      highlight=["CH-HB", "HT-CR0"], nodes=["HB", "CR0"], zoom=((-80.0, 180.0), (-120.0, 120.0), (-80.0, 60.0))),
        "tie": dict(edits=_P["scout_tie"], title="a 3 mm tie from the boom's head socket HB to the cage's front bottom node B7",
                    highlight=["CH-HB", "HB-B7"], nodes=["B7"], zoom=((-80.0, 180.0), (-120.0, 120.0), (-80.0, 60.0))),
    },
}
