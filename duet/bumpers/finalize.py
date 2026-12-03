"""Collects the study (duet/bumpers/runs/<drone>.json), runs the geometry and print checks on each concept's rows, draws each
concept's side section on its node, makes the print-test coupons for the pick and writes duet/results/bumper_study.json.

usage: python3 duet/bumpers/finalize.py            (both drones)
"""
import json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from duet.bumpers import drones as DR, checks as CK, study as ST  # noqa: E402
from duet.lib import bumper as BU, geom as G  # noqa: E402

SCRATCH = os.environ.get("BUMPER_SCRATCH", "/tmp/bumper_study_stl")

# the pick per drone and one line why; every other row's one line why it lost (written from the rows below)
PICK = dict(scout="S2", overseer="OS1")
WHY = json.load(open(os.path.join(HERE, "why.json")))
COUPON_NODES = dict(scout=("T0", "B0", "B1"), overseer=("T0", "B1"))   # a top node, a rod foot, a tube hub (Scout)
REPS = dict(scout=("T0", "B0", "B1"), overseer=("T0", "B0", "B1"))


def row(D, v, r, base):
    c, line, rule = ST.VARIANTS[v]
    nodes = r["nodes"]
    t = r["t4"]
    reps = {}
    for n in REPS[D["name"]]:
        x = nodes[n]
        reps[n] = dict(mass_g=x["mass_g"], seat_g=x["seat_g"], proud_mm=x["proud_mm"], stroke_mm=x["stroke_mm"], peak_N=x["peak_N"],
                       E_J=x["E_J"], screw=x.get("screw"), insert_wall_overlap_mm3=x.get("insert_wall_overlap_mm3"))
    return dict(variant=v, concept=c, what=line, bumpers_total_g=r["bumpers_g"], seats_total_g=r["seats_g"],
                drone_change_g=r["drone_change_g"], drone_g=r["drone_g"], hover_min=r["hover_min"],
                t4=dict(worst=t["worst"], mean=t["mean"], corner=t["corner"], top=t["top"], worst_case=t["worst_case"]),
                nodes=reps, geometry=CK.geometry(D, rule, base), pick=(v == PICK[D["name"]]), why=WHY[D["name"]].get(v, ""))


def best_per_concept(rows):
    out = {}
    for r in rows:
        c = r["concept"]
        if r["pick"] or c not in out or (not out[c]["pick"] and r["t4"]["worst"] + r["t4"]["corner"] - 0.02 * r["drone_change_g"] >
                                         out[c]["t4"]["worst"] + out[c]["t4"]["corner"] - 0.02 * out[c]["drone_change_g"]):
            out[c] = r
    return out


def coupons(D, v):
    rule = ST.VARIANTS[v][2]
    out = []
    cdir = os.path.join(HERE, "coupons")
    os.makedirs(cdir, exist_ok=True)
    for n in COUPON_NODES[D["name"]]:
        nd = D["nodes"][n]
        sp = rule(D, nd)
        node, vents = BU.node_solid(nd, sp)
        tn = G.to_trimesh(node)
        tn.apply_translation([0, 0, -tn.bounds[0][2]])
        pn = os.path.join(cdir, f"{D['name']}_{n.lower()}_node_pctg.stl")
        tn.export(pn)
        vn, ln = CK.solid_check(pn)
        pb = os.path.join(cdir, f"{D['name']}_{n.lower()}_bumper_tpu.stl")
        pr = CK.printed(nd, sp, pb)
        for p_, ok_ in ((pn, vn == "PASS"), (pb, pr.get("solid_check") == "PASS")):
            if not ok_:                     # the gate: a file that does not PASS is not saved
                os.remove(p_)
        out.append(dict(node=n, node_file=os.path.relpath(pn, DR.ROOT), node_solid_check=vn, node_line=ln,
                        node_mass_g=round(node.volume() * BU.RHO_PCTG * 1e-3, 2), node_extent_mm=np.round(tn.extents, 1).tolist(),
                        sockets=vents, bumper=pr, bumper_mass_g=round(BU.mass(nd, sp), 2), spec={k: v_ for k, v_ in sp.items()},
                        screw=BU.screw_report(nd, sp), insert_wall_overlap_mm3=BU.insert_check(nd, sp), interface=BU.interface(nd, sp)))
    return out


def main():
    os.makedirs(SCRATCH, exist_ok=True)
    res = dict(title="Bumper study (Duet, 3 Dec)", method=dict(
        crush="column model over the bumper (duet/lib/bumper.py): each column parallel to the axis from the outer sphere to the "
              "first hard surface under it (hub, collar, boss, screw head), gyroid plateau law of dome_model.py (TPU 95A / "
              "foaming TPU printed unfoamed, impact rate x1.5, E); a column with nothing hard under it carries 0.5 of the plateau (E)",
        t4="duet/tests/impact.py T4 on a copy of each drone's frame model (print-layer rule on) with every bumper's law, mass and "
           "crown replaced; the Scout's R0 roof dome left out of every row (its hub takes a top hit bare)",
        hover="duet/tests/propulsion.py T2 at the drone's mass, the cage's measured wash loss",
        note="today's rows are re-run with the same model, so every row compares like with like; the build's own credited "
             "numbers (its domes' law) differ from these"), drones={})
    for d in ("scout", "overseer"):
        D = DR.load(d)
        runs = json.load(open(os.path.join(HERE, "runs", f"{d}.json")))
        base = CK.base_points(D)
        rows = [row(D, v, r, base) for v, r in runs.items()]
        best = best_per_concept(rows)
        for c, r in best.items():          # print checks and the side section on each concept's best row
            rule = ST.VARIANTS[r["variant"]][2]
            r["print"] = {}
            for n in REPS[d]:
                nd = D["nodes"][n]
                r["print"][n] = CK.printed(nd, rule(D, nd), os.path.join(SCRATCH, f"{d}_{r['variant']}_{n}.stl"))
            nd = D["nodes"]["T0"]
            r["section_T0"] = BU.section(nd, rule(D, nd))
        pick = [r for r in rows if r["pick"]][0]
        sp0 = ST.VARIANTS[pick["variant"]][2](D, D["nodes"]["T0"])
        g = BU.screw_geo(sp0)
        nb = len(D["nodes"])
        res["drones"][d] = dict(pick=pick["variant"], pick_why=pick["why"], rows=rows,
                                hardware=dict(count=nb, screw=f"{sp0['screw']} x {g['screw_L']:g} button head ISO 7380, A2 steel (E)",
                                              washer=f"{sp0['screw']} wide washer {g['washer_od']:g} x {g['washer_t']:g} (E)",
                                              insert=f"{sp0['screw']} brass heat-set insert, {g['insert_L']:g} long, pilot {g['pilot_d']:g} x "
                                                     f"{g['insert_L'] + 1.0:g} deep (E)",
                                              grams_per_bumper=g["hw_g"], note="one set per bumper"),
                                coupons=coupons(D, pick["variant"]),
                                today=dict(mass_total_g=D["A"]["mass_total_g"], note="the build as merged (R0 dome included)"))
        print(d, "pick", pick["variant"], pick["t4"], pick["drone_change_g"], flush=True)
    path = os.path.join(DR.DUET, "results", "bumper_study.json")
    json.dump(res, open(path, "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    print("wrote", path)


if __name__ == "__main__":
    main()
