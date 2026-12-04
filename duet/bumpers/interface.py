"""Writes duet/bumpers/interface.json: the raised PCTG face every bumpered node carries for its v2 dome or foot (rdome.py),
per drone and per node, for the node workers (they draw the face on their nodes; this folder draws the domes, feet and
plates). Run from the repo root: python3 duet/bumpers/interface.py"""
import json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from duet.bumpers import drones as DR, rdome as RD  # noqa: E402

SHELF = 2.4          # Scout: the TPU shelf under the washer (release 4 MPa x pi x 12 x 2.4 = 362 N, E)
SQUEEZE = 0.2        # the washer squeezes the shelf this much before it lands on the PCTG ring
PLATE = dict(d=24.0, t=1.5, cover=2.5, under=0.6, standoff_od=7.0, hole=3.4)


def node_rec(D, n):
    nd = D["nodes"][n]; Rm = nd["Rm"]
    f = RD.face(D, n)
    ring = RD.RINGS[D["name"]][n[0]]
    rec = D["nodes"][n]["rec"]
    crown_now = float(rec.get("crown", rec["R"] - rec["sink"]))
    zf = f["z_f"]
    ins_w = [np.round(nd["p"] + Rm @ np.array([x, y, zf]), 3).tolist() for x, y in f["inserts_local"]]
    return dict(
        node=n, centre_world=np.round(nd["p"], 3).tolist(), axis_world=np.round(nd["axis"], 4).tolist(),
        local_x_world=np.round(Rm[:, 0], 4).tolist(),
        z_f=zf, z_b=f["z_b"], set_by=f["set_by"],
        inserts=dict(count=len(f["inserts_local"]), local_xy=f["inserts_local"], top_world=ins_w),
        lowest_if_sockets_move=f["lowest"],
        z_b_needed_by_dome=f["z_b_needed_by_dome"], z_f_needed_by_floor=f["z_f_needed_by_floor"],
        dome_keep_out=dict(r=round(ring["a"] + 0.5, 2), z=[f["z_b"], round(f["z_b"] + ring["H"] + 0.5, 2)]),
        crown_over_centre=round(f["z_b"] + ring["H"], 2), crown_now=round(crown_now, 2),
        prouder_by=round(f["z_b"] + ring["H"] - crown_now, 2),
        crown_if_lowest=round(f["lowest"]["z_b"] + ring["H"], 2),
        prouder_by_if_lowest=round(f["lowest"]["z_b"] + ring["H"] - crown_now, 2))


def main():
    out = dict(
        what="v2 bumper face spec (bumper research pick, 4 Dec): one full uncut TPU dome or foot per bumpered node on a raised "
             "PCTG face beside the socket collars. The node workers draw the face, cup, lip, inserts' bosses and (Scout) "
             "the washer ring on their nodes; duet/bumpers draws the domes, feet and plates. Frame per node: origin the node "
             "centre, z the bumper axis (axis_world, away from the drone), x local_x_world. Tags: C drawn, E estimate.",
        face=dict(
            z_f="cup floor height over the node centre (C, per node)", z_b="rim top = the dome's base plane = z_f + 2.0 (C)",
            face_r=RD.R_FACE, pocket_r=RD.R_POCKET, cup_depth=RD.H_CUP,
            lip=dict(overhang=RD.LIP, inner_r_at_top=round(RD.R_POCKET - RD.LIP, 2),
                     profile="the pocket wall is vertical (r %.1f) from the floor up to z_b - 1.0, then a 45 deg undercut "
                             "closes it to r %.1f at z_b: the lip's underside is the 45 deg face, it prints face up with no "
                             "support; the dome's plug (r %.1f, 45 deg bevel on its top edge) snaps under it"
                             % (RD.R_POCKET, RD.R_POCKET - RD.LIP, RD.R_POCKET - RD.PLUG_GAP)),
            pedestal="from the rim (r %.1f at z_b) straight down 1.0, then a 45 deg cone in to the node body; it may merge "
                     "with the hub and the collars' tops (more wall there is welcome) but never past a socket's mouth or "
                     "over a vent's exit; nothing of the node above z_b inside dome_keep_out (C)" % RD.R_FACE,
            clear="z_b is at least 0.5 over every collar (today's walls on top nodes, wall 3.0 and depth x 1.5 on bottom "
                  "nodes, as the research picks) inside the dome's footprint, so no dome is ever cut (C)",
        ),
        insert=dict(part="Ruthex M3 x 5.7 brass heat-set (on hand, nox/parts-list.md, P)", pilot_d=RD.PILOT_D,
                    pilot_depth=RD.PILOT_L, top="flush with the cup floor z_f", boss_wall=RD.BOSS_WALL,
                    rule="3.0 of PCTG round the pilot to every surface and every socket bore (Hard rule: boss wall >= 3)"),
        floor_over_bores=RD.FLOOR_OVER_BORE,
        choice="z_f works with today's socket starts. lowest_if_sockets_move gives the face the dome alone needs and the socket "
               "starts (bore start from the node centre, along the socket) that must move out for the insert's 3.0 wall: the "
               "node worker picks either per node (or between); every mm lower is a mm less proud (crown = z_b + H). Tell "
               "duet/bumpers (main) which z_f each node got.",
        scout=dict(
            retention="one M3 x 8 button head (ISO 7380) on the axis through an M3 x 12 x 1 steel washer (CHECK on hand) on a "
                      "solid TPU shelf %.1f thick; the washer lands on a PCTG ring on the floor (the stop), squeezing the "
                      "shelf %.1f; release when the washer punches the shelf: 4 MPa x pi x 12 x %.1f = %.0f N (E, range "
                      "3 to 6 MPa: %.0f to %.0f N; target 250 to 455 N, design 350 N); insert about 910 N (E), the dome "
                      "goes first" % (SHELF, SQUEEZE, SHELF, 4 * np.pi * 12 * SHELF, 3 * np.pi * 12 * SHELF, 6 * np.pi * 12 * SHELF),
            washer_ring=dict(od=8.0, bore=RD.PILOT_D, height_over_floor=round(SHELF - SQUEEZE, 2),
                             note="PCTG ring on the cup floor round the insert (the insert goes in through its Ø4.0 bore); "
                                  "its wall 2.0 carries only the clamp, the insert's 3.0 wall is under the floor (C)"),
            nodes=[node_rec(DR.load("scout"), n) for n in ("T0", "T2", "T4", "T6", "B0", "B1", "B2", "B3", "B4", "B5", "B6", "B7")]),
        overseer=dict(
            retention="two M3 x 8 button heads through a printed PCTG perforated plate Ø%.0f x %.1f captured in the dome "
                      "(pause and place), the plate's two standoffs (od %.1f) landing on the cup floor (the stop); %.1f solid "
                      "TPU over the plate's rim; release when the plate shears out: 4 MPa x pi x 24 x 2.5 = %.0f N (E, 3 to 6 "
                      "MPa: %.0f to %.0f N; target 700 to 910 N, design 800 N); two inserts about 1820 N (E)"
                      % (PLATE["d"], PLATE["t"], PLATE["standoff_od"], PLATE["cover"], 4 * np.pi * 24 * 2.5,
                         3 * np.pi * 24 * 2.5, 6 * np.pi * 24 * 2.5),
            plate=PLATE,
            nodes=[node_rec(DR.load("overseer"), n) for n in ("T0", "T3", "T4", "T7", "B0", "B1", "B2", "B3", "B4", "B5", "B6", "B7")]),
        domes=dict({f"{d}_{k}": v for d in RD.RINGS for k, v in RD.RINGS[d].items()},
                   note="R sphere, H crown over z_b, a footprint radius (45 deg chamfer down to it), rho gyroid infill (C, "
                        "DEFAULT; H may move by +-2 after the landing study, the face does not)"),
    )
    json.dump(out, open(os.path.join(HERE, "interface.json"), "w"), indent=1)
    for d in ("scout", "overseer"):
        for r in out[d]["nodes"]:
            lo = r["lowest_if_sockets_move"]
            print(d, r["node"], "z_f", r["z_f"], "z_b", r["z_b"], r["set_by"][:20], "| lowest z_f", lo["z_f"], "moves",
                  [(b["socket"], b["stop_now"], b["stop_needed"]) for b in lo["sockets_to_move"]],
                  "| crown", r["crown_over_centre"], "now", r["crown_now"], "+", r["prouder_by"])


if __name__ == "__main__":
    main()
