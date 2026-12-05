"""Calibration coupons for the landing model (duet/LANDING_MODEL.md, REDO item 1): print files, the solid gate, pictures.

python3 duet/coupons/landing_model/build.py      -> the STLs here, pics/<file>.png, coupons.json (sizes, gate results)

Every part is PCTG, 180 bed (Bambu A1 mini), bores 3.2 (3 mm rod) and 6.2 (6 x 4 tube), each socket drawn as the frame
models draw it (depth and wall from duet/scout/scout_duet.frame.json and duet/overseer/overseer_duet_topo.frame.json: C).
Print frame: +z up as printed, z = 0 the bed. Tags: C drawn, E estimate.
"""
import json, math, os, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, ROOT)
import numpy as np  # noqa: E402
import trimesh  # noqa: E402

from duet.lib import geom as G  # noqa: E402
from duet.bumpers import v2 as V, v2pics as P, rdome as RD  # noqa: E402

SEG = 48
CORD = 5.0          # cross hole for a steel pin or cord (C)
PCTG_RHO = 1.27     # g/cm3 (E)


def teardrop_x(cx, cz, r, y0, y1):
    """a hole along y (a pin or cord across the base), teardrop roof so it prints without support"""
    a, b = [cx, y0, cz], [cx, y1, cz]
    zr = cz + r * math.sqrt(2)
    return G.hull([G.cyl(a, b, r, seg=SEG), G.cyl([cx, y0, zr], [cx, y1, zr], 0.05, seg=8)])


def sleeve_x(x0, x1, zc, r):
    """a sleeve lying along x on the bed: the round with a 45 deg keel down to the bed (no overhang past 45 deg)"""
    w0 = r * math.tan(math.radians(22.5))
    keel = G.box([min(x0, x1), -w0, 0.0], [max(x0, x1), w0, 0.2])
    return G.hull([G.cyl([x0, 0, zc], [x1, 0, zc], r, seg=SEG), keel])


def socket_vertical(bore, depth, wall, base_w, base_h, pin):
    """pull coupon: a square base with a cross hole for the pin, a socket sleeve (bore, depth, wall as the frame model) up
    from it, a 2.0 fillet cone at the sleeve's root (rule 31); the bore's floor is the base"""
    od = bore + 2 * wall
    h = base_w / 2
    base = G.box([-h, -h, 0.0], [h, h, base_h])
    sleeve = G.cyl([0, 0, base_h - 0.01], [0, 0, base_h + depth], od / 2, seg=SEG)
    fillet = G.cyl([0, 0, base_h - 0.01], [0, 0, base_h + 2.0], od / 2 + 2.0, od / 2, seg=SEG)
    body = G.union([base, sleeve, fillet])
    bore_c = G.cyl([0, 0, base_h], [0, 0, base_h + depth + 1.0], bore / 2, seg=SEG)
    hole = teardrop_x(0.0, pin / 2 + 2.5, pin / 2, -h - 1, h + 1)
    return G.diff(body, [bore_c, hole])


def bend_z(bore, depth, wall, w=24.0, hb=10.0):
    """side-bending coupon, socket axis Z as printed (the layers across the rod): a square base with vise flats, the sleeve
    up from it"""
    od = bore + 2 * wall
    h = w / 2
    base = G.box([-h, -h, 0.0], [h, h, hb])
    sleeve = G.cyl([0, 0, hb - 0.01], [0, 0, hb + depth], od / 2, seg=SEG)
    fillet = G.cyl([0, 0, hb - 0.01], [0, 0, hb + 2.0], od / 2 + 2.0, od / 2, seg=SEG)
    return G.diff(G.union([base, sleeve, fillet]), [G.cyl([0, 0, hb], [0, 0, hb + depth + 1], bore / 2, seg=SEG)])


def bend_xy(bore, depth, wall, w=24.0, hb=16.0):
    """side-bending coupon, socket axis in the bed plane (the layers along the rod): the block on the bed, the sleeve lying
    on the bed (tangent at z = 0 with a 45 deg keel, wall 2.0 kept all round), out along +x"""
    od = bore + 2 * wall
    h = w / 2
    zc = od / 2
    blk = G.box([-h, -h, 0.0], [h, h, hb])
    sleeve = sleeve_x(h - 0.01, h + depth, zc, od / 2)
    fillet = G.hull([G.cyl([h - 0.01, 0, zc], [h + 2.0, 0, zc], od / 2 + 2.0, od / 2, seg=SEG), sleeve_x(h - 0.01, h + 2.0, zc, od / 2 + 2.0)])
    fillet = G.diff(fillet, [G.box([h - 1, -h - 5, -10.0], [h + 3, h + 5, 0.0])])
    bore_c = G.cyl([h, 0, zc], [h + depth + 1, 0, zc], bore / 2, seg=SEG)
    return G.diff(G.union([blk, sleeve, fillet]), [bore_c])


def node_drop(drone, bore, depth, wall):
    """node drop coupon: the drone's own foot face (the v2 seat block: dish, insert pilots, the Scout's washer ring) with two
    sockets out along +-x, lying on the bed (the bottom ring's near-level members). Hung by its two rod stubs on the cradle,
    struck on the foot's crown"""
    seat = V.seat_coupon(drone)
    half = RD.R_FACE_D[drone] + 7.0
    od = bore + 2 * wall; zc = od / 2
    parts = [seat]
    cuts = []
    for s in (1, -1):
        a, b = [s * (half - 0.01), 0, zc], [s * (half + depth), 0, zc]
        parts.append(sleeve_x(a[0], b[0], zc, od / 2))
        fil = G.hull([G.cyl(a, [s * (half + 2.0), 0, zc], od / 2 + 2.0, od / 2, seg=SEG), sleeve_x(a[0], s * (half + 2.0), zc, od / 2 + 2.0)])
        parts.append(G.diff(fil, [G.box([-200, -200, -10.0], [200, 200, 0.0])]))
        cuts.append(G.cyl([s * half, 0, zc], [s * (half + depth + 1), 0, zc], bore / 2, seg=SEG))
    return G.diff(G.union(parts), cuts), half, zc


def cradle(span, groove_z, w=22.0, plate=5.0):
    """the node drop's cradle: a plate with two posts, a 90 deg V groove on each, the groove bottoms `span` apart at
    `groove_z` over the bed (the rod stubs rest in them); the node hangs 10 mm over the plate"""
    L = span + 30.0
    base = G.box([-L / 2, -w / 2, 0.0], [L / 2, w / 2, plate])
    posts, cuts = [], []
    for s in (1, -1):
        x = s * span / 2
        posts.append(G.box([x - 7, -w / 2, 0.0], [x + 7, w / 2, groove_z + 6.0]))
        v = G.hull([G.cyl([x, -w, groove_z], [x, w, groove_z], 0.05, seg=8),
                    G.cyl([x - 7.5, -w, groove_z + 7.5], [x - 7.5, w, groove_z + 7.5], 0.05, seg=8),
                    G.cyl([x + 7.5, -w, groove_z + 7.5], [x + 7.5, w, groove_z + 7.5], 0.05, seg=8)])
        cuts.append(v)
    return G.diff(G.union([base] + posts), cuts)


# --------------------------------------------------------------------------------------------------------- the set
# (name, builder, count, what it settles, notes); sockets from the frame models (C)
L_S = {"scout": 8.0, "overseer": 25.0}      # mouth to the cradle's groove, mm (C)


def parts():
    out = []
    add = lambda nm, m, n, what, extra=None: out.append(dict(name=nm, mesh=m, count=n, what=what, **(extra or {})))  # noqa: E731
    add("pull_rod3_d9_w2", socket_vertical(3.2, 9.0, 2.0, 20.0, 12.0, CORD), 3,
        "glue shear tau, 3 mm rod, the common 9 mm socket (c_cage, rod3d)")
    add("pull_rod3_d13_w3", socket_vertical(3.2, 13.5, 3.0, 20.0, 12.0, CORD), 3,
        "tau at 13.5 mm (c_cage_L, rod3dL): with d9, whether pull-out grows with depth (bond length cap)")
    add("pull_rod3_anchor", socket_vertical(3.2, 22.5, 3.0, 20.0, 12.0, CORD), 6,
        "the far end of each 3 mm pull specimen (rod3L depth 22.5): holds while the test end lets go")
    add("pull_tube64_d12_w2", socket_vertical(6.2, 12.0, 2.0, 26.0, 14.0, 6.0), 3,
        "tau, 6 x 4 tube, the common 12 mm socket (tube64t); or the sleeve breaking across layers first")
    add("pull_tube64_anchor", socket_vertical(6.2, 30.0, 3.0, 26.0, 14.0, 6.0), 3,
        "the far end of each tube pull specimen")
    add("bend_rod3_z", bend_z(3.2, 9.0, 2.0), 3,
        "socket moment capacity, layers across the rod: bearing x layer factor (Z)")
    add("bend_rod3_xy", bend_xy(3.2, 9.0, 2.0), 3,
        "socket moment capacity, layers along the rod: bearing (XY); the ratio to bend_rod3_z is the layer factor")
    add("bend_tube64_z", bend_z(6.2, 18.0, 3.0, w=28.0), 3,
        "socket moment capacity for the 6 x 4 tube (tube64tL), layers across")
    for drone, bore, depth, wall in (("scout", 3.2, 13.5, 3.0), ("overseer", 6.2, 18.0, 3.0)):
        m, half, zc = node_drop(drone, bore, depth, wall)
        span = 2 * (half + depth + L_S[drone])
        add(f"node_drop_{drone}", m, 3, f"the {drone} foot and node under impact: the bumper rate factor (with the print_v2 seat "
            "drop) and the sockets' impact moment (bearing x strength rate x layer)",
            dict(half=half, zc=zc, depth=depth, bore=bore, span=span))
        groove = zc + 10.0 + bore / 2                # node bottom 10 mm over the bed when the stubs rest (C)
        add(f"node_drop_cradle_{drone}", cradle(span, groove), 1, "fixture: holds the node drop by its stubs at L_s",
            dict(span=span, groove_z=groove))
    return out


def gate(path):
    r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), path], capture_output=True, text=True)
    last = (r.stdout.strip().splitlines() or [""])[-1]
    return ("PASS" in r.stdout and r.returncode == 0), last


def main():
    os.makedirs(os.path.join(HERE, "pics"), exist_ok=True)
    rec = []
    for p in parts():
        stl = os.path.join(HERE, p["name"] + ".stl")
        t = G.save(p["mesh"], stl)
        ok, line = gate(stl)
        ext = (t.bounds[1] - t.bounds[0]).round(1).tolist()
        g = round(t.volume / 1000 * PCTG_RHO, 2)
        lines = [p["what"], f"PCTG, {p['count']} off; {ext[0]} x {ext[1]} x {ext[2]} mm (M); {g} g solid (E); "
                 f"solid_check {'PASS' if ok else 'FAIL'}"]
        P.sheet(stl, os.path.join(HERE, "pics", p["name"] + ".png"), p["name"] + ".stl", lines, col=P.COL["pctg"])
        r = {k: v for k, v in p.items() if k != "mesh"}
        r.update(size_mm=ext, solid_g=g, gate="PASS" if ok else "FAIL", gate_line=line[:160], watertight=bool(t.is_watertight))
        rec.append(r)
        print(p["name"], ext, g, "g", "PASS" if ok else "FAIL", flush=True)
    json.dump(rec, open(os.path.join(HERE, "coupons.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
