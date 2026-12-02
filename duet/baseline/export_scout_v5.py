"""Export Scout v5's frame model (Spark's repo, tools/scout_v5_shape.py frame_check() -> tools/scout_cage_loads.py build(),
read-only) as a Duet SPEC frame JSON.

The model is the repo's own: every cage node of scout_v5_shape.NODES but the head's six stay sockets, every rod of RODS but the
four head stays (frame_check leaves them to tools/scout_v5_head_mount.py), each a 3.0 solid carbon beam with rigid joints; the
core (chassis, keel, pack, electronics, head: everything but the cage rods and nodes) one rigid body at its CG on the printed
sockets of the chassis and the keel (the repo's STIFF links become exact rigid-body slaving); every cage node 5 g, rods 0.011
g/mm, half to each end. Core mass and CG from the repo's record systems/scout_v5.cage_loads.json model (596.8 g at
(1.4, 0.2, -4.4), as rounded there; the exact value needs the meshes scout_v5_shape writes).
Sockets: each end's depth and wall from the record's "sockets" table (scout_v5_shape.sockets, sized from the frame model's own
loads), bore 3.2. Repo assumptions kept: rigid joints, rigid core (arms and motor pads in it: the pods have no frame mode),
rotary inertia m r^2 with r 5 at every mass and the core (I_gmm2 null), contact on the hull of every cage node (the printed
sockets included), the landing on the hubs K0..K3.
Protected: the four swept prop discs on the core (r 64.7, prop plane z 26.2 +- 4, the cage rule's band), 12 mm rule.
Sensors: the camera head's first mode is the repo's own head mount model's (tools/scout_v5_head_mount.py, 81 Hz: the boom and
ties, core clamped), carried as first_mode_hz_external since this frame model holds the head in the rigid core.
Run: python3 duet/baseline/export_scout_v5.py [--out path]
"""
import json, os, sys, argparse, io, contextlib
import numpy as np

REPO = "/home/claude/sparkiscool/noxen"
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(REPO, "tools")); sys.path.insert(0, REPO)


def setup():
    """scout_cage set up exactly as scout_v5_shape.frame_check does; returns (S5, sc, sl, core)"""
    with contextlib.redirect_stdout(io.StringIO()):
        import scout_v5_shape as S5, scout_cage as sc, scout_cage_loads as sl
    sc.NODES = {("K%d" % S5.BELLY.index(k) if k in S5.BELLY else k): v for k, v in S5.NODES.items() if k not in S5.HEAD_PRINTED}
    sc.RODS = [r for r in S5.RODS if r not in S5.HEAD_RODS]; sc.TIES = []; sc.TIE_ROOTS = {}
    sc.PRINTED = dict(S5.PRINTED); sc.BASE = {}
    sc.BRIDGES = []; sc.GROUPS = sc._groups(); sc.GROUP_OF = {k: g for g in sc.GROUPS for k in g}; sc.RODS_CARBON = list(sc.RODS)
    rec = json.load(open(os.path.join(REPO, "systems", "scout_v5.cage_loads.json")))
    core = (rec["model"]["core_g"], np.asarray(rec["model"]["core_cg"], float))
    sl.core_mass = lambda: core
    return S5, sc, sl, core, rec


def head_mode():
    """the camera head's first mode from the repo's own head mount model (the frame model holds the head in the rigid core);
    that module sets cage_loads.NU = 11 at import, so it is restored afterwards"""
    import cage_loads as cl
    nu = cl.NU
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            import scout_v5_head_mount as HM
            r = HM.analyse()
        return round(min(m["hz"] for m in r["modes"]), 1)
    finally:
        cl.NU = nu


def export():
    S5, sc, sl, core, rec = setup()
    fr, load, pid, keys = sl.build(sc.NODES, sc.RODS, sc.TIES, core)
    pts = [np.asarray(p, float) for p in fr.pts]
    ic = fr.node(core[1], tol=1e-6)
    import cage_loads as cl
    secs = {"rod3": dict(E=cl.RODS["E"], A=cl.RODS["A"], I=cl.RODS["I"], J=2 * cl.RODS["I"], G=cl.RODS["E"] / 2.6, g_per_mm=sl.ROD_G_MM,
                         d_out=3.0, d_in=0.0, material="carbon", strength_MPa=1000.0)}
    socks = rec["sockets"]
    members, core_nodes = [], {ic}
    for m in fr.members:
        if m["kind"] == "stiff":
            core_nodes.add(m["j"] if m["i"] == ic else m["i"]); continue
        a, b = m["name"].split("-")
        def S(k):
            s = socks.get(f"{k} {m['name']}")
            return None if s is None else dict(depth_mm=float(s["depth"]), bore_mm=3.2, wall_mm=float(s["wall"]))
        members.append(dict(i=int(m["i"]), j=int(m["j"]), section="rod3", role="cage", name=m["name"], socket_i=S(a), socket_j=S(b)))
    masses = []
    for i, g in sorted(load.items()):
        if i == ic:
            g -= core[0]
        if abs(g) > 1e-9:
            masses.append(dict(node=int(i), mass_g=round(float(g), 5), what="lumped (repo scout_cage_loads.build)"))
    names = [None] * len(pts)
    for k, i in pid.items():
        names[i] = k
    names[ic] = "core_cg"
    names = [n or f"p{i}" for i, n in enumerate(names)]
    contact = [pid[k] for k in keys]
    landing = [pid[k] for k in ("K0", "K1", "K2", "K3")]
    protected = [dict(name=f"prop {n + 1}", body="core", clearance_mm=S5.KEEP,
                      disc=dict(centre=[mx, my, S5.Z_PROP], axis=[0, 0, 1], r_mm=S5.PROP_R, half_h_mm=S5.Z_SWEEP))
                 for n, (mx, my) in enumerate(S5.MOTORS)]
    data = dict(name="scout_v5_baseline",
                note="Spark's Scout v5 frame model, exported from tools/scout_v5_shape.py frame_check -> tools/scout_cage_loads.py build() "
                     "(repo commit 3390ad1). Repo assumptions kept: 3.0 rods, rigid joints, rigid core (chassis, arms, keel, pack, head), "
                     "rotary inertia m x 25 (r 5), head stays excluded (tools/scout_v5_head_mount.py's).",
                source="tools/scout_v5_shape.py, tools/scout_cage_loads.py, systems/scout_v5.cage_loads.json (core mass, sockets)",
                rot_r_mm=5.0, nodes=[np.round(p, 4).tolist() for p in pts], node_names=names, sections=secs, members=members, springs=[],
                rigid_bodies=[dict(name="core", mass_g=float(core[0]), cg=core[1].tolist(), I_gmm2=None, nodes=sorted(int(x) for x in core_nodes))],
                masses=masses, contact_nodes=contact, landing_nodes=landing, protected=protected,
                capacities=dict(socket_shear_MPa=10.0, socket_bearing_MPa=40.0, node_MPa=40.0, decoupler_N=None),
                pods=[dict(name=f"motor {n + 1}", body="core", axis=[0, 0, 1]) for n in range(4)],
                sensors=[dict(name="camera head (on the core in this model)", body="core", min_hz=100, first_mode_hz_external=head_mode(),
                              external_source="tools/scout_v5_head_mount.py analyse(): boom + ties, core clamped (repo, E)"),
                         dict(name="FC (on the core)", body="core", min_hz=100)],
                tags=dict(geometry="C", masses="E", loads="F"))
    return data


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=os.path.join(HERE, "scout_v5.frame.json")); a = ap.parse_args()
    d = export()
    json.dump(d, open(a.out, "w"), indent=1)
    tot = sum(m["mass_g"] for m in d["masses"]) + sum(b["mass_g"] for b in d["rigid_bodies"])
    print(f"wrote {a.out}: {len(d['nodes'])} nodes, {len(d['members'])} members, {tot:.1f} g")
