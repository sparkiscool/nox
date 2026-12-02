"""Export the Overseer's frame model (Spark's repo, tools/cage_loads.py build(), read-only) as a Duet SPEC frame JSON.

The model is the repo's own: the cage of systems/overseer.cage.json (54 tubes 6/4, the links as 3.0 rods), the core a rigid
body at its CG on the core-tie and bay-tie hub ends and the four arm roots (the repo's STIFF links become exact rigid-body
slaving), the head (L2, cameras, mount) a rigid body on node 17 and the two head-rod ends, the arms as beams (two 6/4 tubes
A 31.4 I 1200 on spoked arms 1 / 4; the printed PETG cantilever A 300 I 2.5e4 on arms 2 / 3), masses lumped as the repo
lumps them (nodes, tubes and rods half to each end, motor + prop at the motor, half an arm at each end, rear camera at 21).
Masses (--masses):
  record   (default) the masses of the repo's own record, systems/overseer.cage_loads.json "model.masses_g" (29 Oct: core 1369.4 g
           at (-15.0, 2.1, -25.9), head 336.2 g at (399.6, 0, 61.4), arms 12 / 40 / 40 / 12 g, motors + props 91 g each), per-node
           masses from the assembly (their sum 268.2 g = the record's). This reproduces the repo's published worst numbers.
  current  the masses tools/cage_loads.py reads from today's systems/overseer.assembly.json, as that code stands (it still adds
           PACK_G 750 g for a pack that now has its own 475 g mesh in the assembly, and the arm pads fall into the core):
           3658 g. Exported for the validation only.
Repo assumptions kept: every link (spokes, core ties, bay ties, head rods) a 3.0 solid carbon rod; joints rigid; the core and
head rigid; rotary inertia m r^2 with r 5 mm at every lumped mass and body (I_gmm2 null); sockets 15 deep (6.2 bore) on the
tubes and 10 deep (3.2 bore) on the rods at every end (dimensions.md O Node requirements); arm beams continuous (no socket).
The geometry is today's overseer.cage.json (the 30 Oct bay-tie hub ends at z -9.0; the record was computed at -5.1).
Run (from anywhere): python3 duet/baseline/export_overseer.py [--masses record|current] [--out path]
"""
import json, os, sys, argparse
import numpy as np

REPO = "/home/claude/sparkiscool/noxen"
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(REPO, "tools"))
import cage_loads as cl                                       # noqa: E402  (read-only import)

PROP_Z, PROP_HALF_H, PROP_R = 82.0, 7.0, 127.0                # parts/prop_*/part.stl bounds: z 75.0..89.0, 254 dia (M)
GUARD = 20.3                                                  # overseer.assembly.json guard_offsets: shell tubes to prop disks (G)


def record_masses(cage):
    rec = json.load(open(os.path.join(REPO, "systems", "overseer.cage_loads.json")))["model"]["masses_g"]
    rows = cl.mass_rows(); cur = cl.masses(rows, cage)
    assert abs(sum(cur["nodes"].values()) - rec["cage_nodes"]) < 0.5
    arms = {int(k) - 1: dict(arm=v["arm"], motor=v["motor"]) for k, v in rec["arms"].items()}
    return dict(core=(rec["core"], np.asarray(rec["core_cg"], float)), head=(rec["head"], np.asarray(rec["head_cg"], float)),
                arms=arms, cam21=rec["camera_rear"], nodes=cur["nodes"], tubes=rec["tubes"], rods=rec["rods"])


def sec(d, name, material, strength, d_out, d_in):
    E, A, I = float(d["E"]), float(d["A"]), float(d["I"])
    return dict(E=E, A=A, I=I, J=2 * I, G=E / 2.6, g_per_mm=None, d_out=d_out, d_in=d_in, material=material, strength_MPa=strength)


def export(masses="record"):
    cage = json.load(open(cl.CAGE_PATH))
    mg = record_masses(cage) if masses == "record" else cl.masses(cl.mass_rows(), cage)
    fr, load, lengths, nnode = cl.build(cage, mg)
    pts = [np.asarray(p, float) for p in fr.pts]
    secs = {"tube6x4": sec(cl.TUBE, "tube6x4", "carbon", 600.0, 6.0, 4.0),
            "rod3": sec(cl.RODS, "rod3", "carbon", 1000.0, 3.0, 0.0),
            "arm_2tubes": sec(cl.ARM, "arm_2tubes", "carbon", 600.0, 6.0, 4.0),
            "arm_petg": sec(cl.PETG_ARM, "arm_petg", "petg", 45.0, 19.5, 0.0)}
    secs["tube6x4"]["g_per_mm"] = round(mg["tubes"] / sum(lengths[f"tube {a}-{b}"] for a, b in cage["rods"]), 5)
    secs["rod3"]["g_per_mm"] = 0.011
    key = {id(cl.TUBE): "tube6x4", id(cl.RODS): "rod3", id(cl.ARM): "arm_2tubes", id(cl.PETG_ARM): "arm_petg"}
    TUBE_S = dict(depth_mm=15.0, bore_mm=6.2, wall_mm=2.5); ROD_S = dict(depth_mm=10.0, bore_mm=3.2, wall_mm=2.5)
    core_g, core_c = mg["core"]; head_g, head_c = mg["head"]
    ic = fr.node(core_c, tol=1e-6); ih = fr.node(head_c, tol=1e-6)
    members, core_nodes, head_nodes = [], {ic}, {ih}
    for m in fr.members:
        if m["kind"] == "stiff":
            a, b = m["i"], m["j"]
            (core_nodes if a == ic else head_nodes).add(b if a in (ic, ih) else a)
            continue
        s = key[id(m["sec"])]
        role = {"tube": "cage", "link": "tie", "arm": "arm"}[m["kind"]]
        if m["kind"] == "link" and m["name"].startswith("spoke"):
            role = "truss"
        if m["kind"] == "link" and m["name"].startswith("head"):
            role = "boom"
        sk = TUBE_S if s == "tube6x4" else ROD_S if s == "rod3" else None
        members.append(dict(i=int(m["i"]), j=int(m["j"]), section=s, role=role, name=m["name"], socket_i=sk, socket_j=sk))
    masses = []
    for i, g in sorted(load.items()):
        if i == ic:
            g -= core_g
        if i == ih:
            g -= head_g
        if abs(g) > 1e-9:
            masses.append(dict(node=int(i), mass_g=round(float(g), 4), what="lumped (repo cage_loads.build)"))
    names = [f"N{i}" for i in range(nnode)] + [f"p{i}" for i in range(nnode, len(pts))]
    arm_motor = {}
    for k in range(4):
        M = np.r_[cage["motors_xy"][k], cl.Z_MOTOR]; arm_motor[k] = fr.node(M); names[arm_motor[k]] = f"motor{k + 1}"
    names[ic] = "core_cg"; names[ih] = "head_cg"
    protected = [dict(name=f"prop {k + 1}", node=arm_motor[k], clearance_mm=GUARD,
                      disc=dict(centre=[cage["motors_xy"][k][0], cage["motors_xy"][k][1], PROP_Z], axis=[0, 0, 1], r_mm=PROP_R, half_h_mm=PROP_HALF_H))
                 for k in range(4)]
    data = dict(name="overseer_baseline" + ("" if masses == "record" else "_current"),
                note=f"Spark's Overseer frame model, exported from tools/cage_loads.py build() (repo commit 3390ad1), masses: {masses}. "
                     "Repo assumptions kept: links 3.0 rods, rigid joints, rigid core and head, rotary inertia m x 25 (r 5), sockets 15 / 10 deep.",
                source="tools/cage_loads.py build(), systems/overseer.cage.json, systems/overseer.cage_loads.json (masses), systems/overseer.assembly.json",
                rot_r_mm=5.0, nodes=[np.round(p, 4).tolist() for p in pts], node_names=names, sections=secs, members=members, springs=[],
                rigid_bodies=[dict(name="core", mass_g=round(float(core_g), 3), cg=np.round(core_c, 4).tolist(), I_gmm2=None, nodes=sorted(int(x) for x in core_nodes)),
                              dict(name="head", mass_g=round(float(head_g), 3), cg=np.round(head_c, 4).tolist(), I_gmm2=None, nodes=sorted(int(x) for x in head_nodes))],
                masses=masses, contact_nodes=list(range(nnode)), landing_nodes=list(cl.BASE), protected=protected,
                capacities=dict(socket_shear_MPa=10.0, socket_bearing_MPa=40.0, node_MPa=40.0, decoupler_N=None),
                pods=[dict(name=f"motor {k + 1}", node=arm_motor[k], axis=[0, 0, 1]) for k in range(4)],
                sensors=[dict(name="head (L2 + 2 cameras)", body="head", min_hz=100), dict(name="FC (on the core)", body="core", min_hz=100)],
                tags=dict(geometry="C", masses="E", loads="F"))
    return data


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--masses", default="record", choices=["record", "current"])
    ap.add_argument("--out", default=None); a = ap.parse_args()
    d = export(a.masses)
    out = a.out or os.path.join(HERE, "overseer.frame.json" if a.masses == "record" else "overseer_current.frame.json")
    json.dump(d, open(out, "w"), indent=1)
    tot = sum(m["mass_g"] for m in d["masses"]) + sum(b["mass_g"] for b in d["rigid_bodies"])
    print(f"wrote {out}: {len(d['nodes'])} nodes, {len(d['members'])} members, {tot:.1f} g")
