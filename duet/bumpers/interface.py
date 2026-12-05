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
            change="v2 of this spec (after 5fb2346d): the cup with a lip became a 45 deg dish. A TPU plug under a lip leaves the "
                   "dome's base overhanging flat over the bed (supports under TPU); the dish lets the dome print crown up on its "
                   "own flat bottom with every underside at 45 deg, and its cone in the dish's cone takes side hits. z_f, the "
                   "inserts and the Scout washer ring are unchanged.",
            z_f="the floor's height over the node centre along the axis (C, per node): the dome's flat bottom sits on it",
            z_b="the face edge's top, z_f + 2.0 (C)",
            dish=dict(floor_r=RD.R_FLOOR, rise=RD.H_CUP, face_r=RD.R_FACE_D,
                      profile="flat floor r <= floor_r at z_f, then a 45 deg cone up and out to face_r at z_b, then the "
                              "pedestal's side straight down 1.0 and a 45 deg cone in to the node body (C); no lip"),
            pedestal="it may merge with the hub and the collars' tops (more wall there is welcome) but never past a socket's "
                     "mouth or over a vent's exit; nothing of the node above the dome's underside (flat to floor_r, then 45 deg "
                     "up and out) inside dome_keep_out (C)",
            clear="outside the face the dome's 45 deg underside is at least 0.5 over every collar (today's walls on top nodes, "
                  "wall 3.0 and depth x 1.5 on bottom nodes) inside its footprint; inside the face the floor is at least 2.0 "
                  "over every bore; no dome is ever cut (C)",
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
            chosen_by_scout_worker=dict(T0=1.5, T2=1.5, T4=1.5, T6=1.5, B0=3.25, B2=3.25, B3=3.25, B4=3.25, B6=3.25, B7=3.25,
                                        B1=3.75, B5=3.75, note="their z_f (message, 4 Dec): the first spec's lowest, all at or "
                                                               "over this spec's lowest, so they stand"),
            washer_ring=dict(od=8.0, bore=RD.PILOT_D, height_over_floor=round(SHELF - SQUEEZE, 2),
                             note="PCTG ring on the cup floor round the insert (the insert goes in through its Ø4.0 bore); "
                                  "its wall 2.0 carries only the clamp, the insert's 3.0 wall is under the floor (C)"),
            nodes=[node_rec(DR.load("scout"), n) for n in ("T0", "T2", "T4", "T6", "B0", "B1", "B2", "B3", "B4", "B5", "B6", "B7")]),
        overseer=dict(
            retention="two M3 x 12 button heads (ISO 7380) at +-5.0 on every node (one dome for all) through a printed "
                      "PCTG stadium plate 21 x 11 x 2.4 (radius 5.5 round each screw) with two Ø7.4 bosses 3.8 long under it; "
                      "the plate lies on a solid TPU shelf 4.0 thick in a stadium pocket, the bosses go down through the shelf "
                      "and land on the floor (the stop, PCTG on PCTG, the shelf squeezed 0.2); the cover printed over the plate "
                      "after a pause at 6.4 captures it (dome and plate are one part); release when the shelf under the plate "
                      "rim punches out: 796 N at 4 MPa (E, 3 to 6 MPa: 597 to 1195 N; target 700 to 910 N, design 800 N); "
                      "plate bending about 25 MPa at the release (E); two inserts about 1820 N (E). The face (dish, floor, "
                      "inserts at +-5.0) is unchanged from the first v2 spec (C)",
            plate=dict(shape="stadium, radius 5.5 round each screw at +-5.0 (21 x 11)", t=2.4, bosses="2 x Ø7.4 x 3.8 under it",
                       holes="2 x Ø3.4 at +-5.0", on="a solid TPU shelf 4.0 over the floor; the bosses land on the floor",
                       material="PCTG, 100 %", file="duet/bumpers/print_v2/overseer/overseer_plate_pctg.stl"),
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
