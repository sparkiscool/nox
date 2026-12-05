"""Soft core mount coupons (duet/SOFT_MOUNT.md, REDO item 3): the isolator the study picks, drawn as printable parts, its
rates from a beam model of its TPU spokes, the solid gate, pictures, and the parts in place for the section picture.

    python3 duet/coupons/landing_model/softmount_build.py   -> iso_*.stl here, pics/iso_*.png, softmount.json

The isolator: a TPU 95A spoke ring between the member's socket (a PCTG ferrule glued on the carbon as every socket is, its
hub caught in a groove between two flanges) and a PCTG cup on the stiff side (the core, the head or the foot). Three spiral
spokes give the same rate along the member and across it (the study's "tpu_flex" family); the cup's floor and the cap's bore
are the hard stops (travel along and across). Spark 4 Dec opened TPU or another elastomer for the isolators (CLAUDE.md
otherwise keeps TPU to feet, skids and strips): the ring is TPU 95A, every other part PCTG, nothing under 2.0 mm but the
spokes (flexures). Bores 3.2 (3 mm rod) and 6.2 (6 x 4 tube). Tags: C drawn, E estimate, F the beam model, M mesh.
Print frame: +z up as printed, z = 0 the bed.
"""
import json, math, os, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, ROOT)
import numpy as np  # noqa: E402

from duet.lib import geom as G  # noqa: E402
from duet.bumpers import v2pics as P  # noqa: E402

SEG = 48
PCTG_RHO, TPU_RHO = 1.27, 1.21      # g/cm3 (E)
E_TPU, NU_TPU = 9.2, 0.45           # MPa, TPU 95A (repo materials; Platek et al. 2020: 9.4) (E)
WALL = 2.0                          # PCTG and the ring's hub and rim (C)
FL = 2.0                            # flange and floor thickness (C)


# ------------------------------------------------------------------------------------------------- the spoke ring's rates
def _beam_k(E, Gm, A, Iy, Iz, J, L):
    """12 x 12 local beam stiffness, local y in plane (bending about local z: Iz), local z out of plane (about y: Iy)"""
    k = np.zeros((12, 12)); a = E * A / L; t = Gm * J / L
    k[0, 0] = k[6, 6] = a; k[0, 6] = k[6, 0] = -a
    k[3, 3] = k[9, 9] = t; k[3, 9] = k[9, 3] = -t
    for u, r, s, I in ((1, 5, 1.0, Iz), (2, 4, -1.0, Iy)):
        b1, b2, b3, b4 = 12 * E * I / L ** 3, 6 * E * I / L ** 2, 4 * E * I / L, 2 * E * I / L
        k[u, u] = k[u + 6, u + 6] = b1; k[u, u + 6] = k[u + 6, u] = -b1
        k[r, r] = k[r + 6, r + 6] = b3; k[r, r + 6] = k[r + 6, r] = b4
        k[u, r] = k[r, u] = s * b2; k[u, r + 6] = k[r + 6, u] = s * b2
        k[u + 6, r] = k[r, u + 6] = -s * b2; k[u + 6, r + 6] = k[r + 6, u + 6] = -s * b2
    return k


def spiral(r0, r1, th0, sweep, n):
    t = np.linspace(0, 1, n + 1); r = r0 + (r1 - r0) * t; th = th0 + sweep * t
    return np.c_[r * np.cos(th), r * np.sin(th), np.zeros_like(t)]


def ring_rates(r_hub, r_rim, w, h, sweep_deg=110.0, n_sp=3, n_el=14, E=E_TPU, nu=NU_TPU):
    """(k across, k along, k tilt) of the spoke ring: the hub rigid, the rim held, spokes as curved beams (F, E TPU).
    N/mm, N/mm, N mm/rad"""
    Gm = E / (2 * (1 + nu)); A = w * h
    b, t = max(w, h), min(w, h); J = b * t ** 3 / 3.0 * (1 - 0.63 * t / b)
    nodes = [np.zeros(3)]                                   # 0: the hub's centre (its master)
    elems = []                                              # (i, j, rigid)
    for s in range(n_sp):
        P_ = spiral(r_hub, r_rim, 2 * math.pi * s / n_sp, math.radians(sweep_deg), n_el)
        ids = []
        for p in P_:
            nodes.append(p); ids.append(len(nodes) - 1)
        elems.append((0, ids[0], True))
        for a, c in zip(ids[:-1], ids[1:]):
            elems.append((a, c, False))
        fixed = ids[-1]
        elems.append((fixed, None, None))                   # marks the rim end (held)
    X = np.array(nodes); n = len(X); K = np.zeros((6 * n, 6 * n)); held = []
    for i, j, rig in elems:
        if j is None:
            held.append(i); continue
        d = X[j] - X[i]; L = float(np.linalg.norm(d))
        x = d / L; z = np.array([0, 0, 1.0]); y = np.cross(z, x); y /= np.linalg.norm(y); z = np.cross(x, y)
        R = np.vstack([x, y, z]); T = np.kron(np.eye(4), R)
        f = 1e4 if rig else 1.0
        kl = _beam_k(E * f, Gm * f, A, w * h ** 3 / 12, h * w ** 3 / 12, J, L)
        kg = T.T @ kl @ T; ix = np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]
        K[np.ix_(ix, ix)] += kg
    free = [q for q in range(6 * n) if q // 6 not in held]
    Kf = K[np.ix_(free, free)]
    out = []
    for dof in (0, 2, 3):                                   # across (x), along (z), tilt (about x)
        F = np.zeros(6 * n); F[dof] = 1.0
        u = np.linalg.solve(Kf, F[free]); out.append(1.0 / u[free.index(dof)])
    return dict(k_across=round(out[0], 2), k_along=round(out[1], 2), k_tilt=round(out[2], 1))


# ------------------------------------------------------------------------------------------------- the parts
def ferrule(bore, depth, h):
    """the member's socket as its own part: bore, depth, wall 2.0; the hub's groove (height h) between two flanges at the
    stiff-side end. Printed upright, the back flange on the bed"""
    od = bore + 2 * WALL; fo = od + 2 * 1.0 + 2.0       # flange: the groove's lip 1.0 over the hub's bore, + 2.0
    ch = (fo - od) / 2                                   # the front flange's underside at 45 deg (prints upright, no support)
    z0 = 0.0
    parts = [G.cyl([0, 0, z0], [0, 0, z0 + FL], fo / 2, seg=SEG),                     # back flange (axial stop face)
             G.cyl([0, 0, z0 + FL - 0.01], [0, 0, z0 + FL + h + 0.01], od / 2 + 0.0, seg=SEG),
             G.cyl([0, 0, z0 + FL + h], [0, 0, z0 + FL + h + ch + 0.01], od / 2, fo / 2, seg=SEG),   # 45 deg under it
             G.cyl([0, 0, z0 + FL + h + ch], [0, 0, z0 + 2 * FL + h + ch], fo / 2, seg=SEG),     # front flange
             G.cyl([0, 0, z0 + 2 * FL + h + ch - 0.01], [0, 0, z0 + 2 * FL + h + ch + depth], od / 2, seg=SEG)]
    body = G.union(parts)
    top = 2 * FL + h + ch + depth
    bore_c = G.cyl([0, 0, top - depth], [0, 0, top + 1.0], bore / 2, seg=SEG)
    return G.diff(body, [bore_c]), dict(od=od, flange_od=fo, length=top, front=FL + h + ch + FL)


def ring(r_hub_in, r_rim_in, w, h, sweep_deg=110.0, n_sp=3, n_seg=16, mirror=False):
    """the TPU spoke ring: hub (wall 2.0), three spiral spokes (width w, height h), rim (wall 2.0). Printed flat"""
    r_hub = r_hub_in + WALL
    hub = G.diff(G.cyl([0, 0, 0], [0, 0, h], r_hub, seg=SEG), [G.cyl([0, 0, -1], [0, 0, h + 1], r_hub_in, seg=SEG)])
    rim = G.diff(G.cyl([0, 0, 0], [0, 0, h], r_rim_in + WALL, seg=SEG * 2), [G.cyl([0, 0, -1], [0, 0, h + 1], r_rim_in, seg=SEG * 2)])
    sp = []
    sgn = -1.0 if mirror else 1.0
    for s in range(n_sp):
        Pp = spiral(r_hub - 0.6, r_rim_in + 0.6, 2 * math.pi * s / n_sp, sgn * math.radians(sweep_deg), n_seg)
        for a, b in zip(Pp[:-1], Pp[1:]):
            sp.append(G.hull([G.cyl([a[0], a[1], 0], [a[0], a[1], h], w / 2, seg=16), G.cyl([b[0], b[1], 0], [b[0], b[1], h], w / 2, seg=16)]))
    return G.union([hub, rim] + sp), dict(r_hub=r_hub, r_rim_in=r_rim_in, od=2 * (r_rim_in + WALL))


def cup(rim_od, h, g_ax, flange_od, g_lat=3.0, base=True, w_base=None):
    """the stiff side's cup (coupon: on a square base with vise flats): the rim's pocket (height h), under it a well for
    the back flange and its travel (FL + g_ax: the floor is the stop pushing in). Printed upright, the base on the bed"""
    ro = rim_od / 2 + 0.1 + WALL
    well = FL + g_ax
    zf = 3.0 if base else FL                                 # floor
    hb = zf + well + h
    parts = [G.cyl([0, 0, 0], [0, 0, hb], ro, seg=SEG * 2)]
    if base:
        wb = w_base or (2 * ro + 8.0)
        parts.append(G.box([-wb / 2, -wb / 2, 0.0], [wb / 2, wb / 2, zf]))
    body = G.union(parts)
    cuts = [G.cyl([0, 0, zf + well], [0, 0, hb + 1.0], rim_od / 2 + 0.1, seg=SEG * 2),             # the rim's pocket
            G.cyl([0, 0, zf], [0, 0, zf + well + 0.5], flange_od / 2 + g_lat + 0.5, seg=SEG)]   # the well (the cap is the stop across)
    return G.diff(body, cuts), dict(height=hb, od=2 * ro, z_rim=zf + well)


def cap(rim_od, cup_od, g_ax, g_lat, od_ferrule, flange_od):
    """the cap: clamps the rim down, a recess over the front flange for its travel (pulling out: the stop) and the bore
    round the ferrule (g_lat: the stop across). Glued on the cup's rim (PCTG to PCTG). Printed top face down"""
    rec = FL + g_ax + 2.0                                # the front flange, its 45 deg underside's height (2.0) and the travel
    t = rec + FL
    body = G.cyl([0, 0, 0], [0, 0, t], cup_od / 2, seg=SEG * 2)
    cuts = [G.cyl([0, 0, FL], [0, 0, t + 1.0], max(flange_od / 2 + 1.0 + g_lat, od_ferrule / 2 + g_lat + 0.5), seg=SEG),
            G.cyl([0, 0, -1.0], [0, 0, t + 1.0], od_ferrule / 2 + g_lat, seg=SEG)]
    return G.diff(body, cuts), dict(t=t)               # as printed: the top plate on the bed, the recess up


# ------------------------------------------------------------------------------------------------- the set
# the sizes: (name, bore, socket depth, the ring's height h, spoke width w, the travel across g_lat and along g_ax): C
SIZES = [("rod3", 3.2, 13.5, 6.0, 2.0, 3.0, 3.0), ("tube64", 6.2, 18.0, 7.0, 2.4, 3.0, 3.0)]


def design(name, bore, depth, h, w, g_lat, g_ax, sweep=110.0):
    fe, fi = ferrule(bore, depth, h)
    r_hub_in = fi["od"] / 2                                  # the hub's bore on the groove
    r_rim_in = r_hub_in + WALL + g_lat + w + 1.5             # the annulus: travel + a spoke + 1.5 (C)
    rg, ri = ring(r_hub_in, r_rim_in, w, h, sweep)
    cp, ci = cup(ri["od"], h, g_ax, fi["flange_od"], g_lat)
    ca, cai = cap(ri["od"], ci["od"], g_ax, g_lat, fi["od"], fi["flange_od"])
    rates = ring_rates(r_hub_in + WALL, r_rim_in, w, h, sweep)
    return dict(ferrule=(fe, fi), ring=(rg, ri), cup=(cp, ci), cap=(ca, cai), rates=rates,
                dims=dict(bore=bore, depth=depth, h=h, w=w, g_lat=g_lat, g_ax=g_ax, sweep=sweep, r_hub_in=r_hub_in, r_rim_in=r_rim_in))


def gate(path):
    r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), path], capture_output=True, text=True)
    last = (r.stdout.strip().splitlines() or [""])[-1]
    return ("PASS" in r.stdout and r.returncode == 0), last


def main(sizes=SIZES):
    os.makedirs(os.path.join(HERE, "pics"), exist_ok=True)
    rec, asm = [], []
    for nm, bore, depth, h, w, gl, ga in sizes:
        D = design(nm, bore, depth, h, w, gl, ga)
        fi, ri, ci, cai = D["ferrule"][1], D["ring"][1], D["cup"][1], D["cap"][1]
        files = {}
        for part, mat, cnt, what in (("ferrule", "pctg", 3, "the member's socket with the hub's groove (glued on the carbon as any socket)"),
                                     ("ring", "tpu", 3, "the TPU 95A spoke ring: the isolator's spring"),
                                     ("cup", "pctg", 3, "the stiff side's cup on a vise base (in a drone: drawn into the core or foot)"),
                                     ("cap", "pctg", 3, "clamps the ring, the stops along (recess) and across (bore)")):
            fn = f"iso_{nm}_{part}"
            stl = os.path.join(HERE, fn + ".stl")
            t = G.save(D[part][0], stl)
            ok, line = gate(stl)
            ext = (t.bounds[1] - t.bounds[0]).round(1).tolist()
            g = round(t.volume / 1000 * (TPU_RHO if mat == "tpu" else PCTG_RHO), 2)
            lines = [what, f"{mat.upper()}, {cnt} off; {ext[0]} x {ext[1]} x {ext[2]} mm (M); {g} g (M x density E); "
                           f"solid_check {'PASS' if ok else 'FAIL'}"]
            if part == "ring":
                lines.append(f"spokes {w} wide x {h} high, sweep {D['dims']['sweep']:.0f} deg; rates (F, TPU E {E_TPU} MPa): "
                             f"{D['rates']['k_across']} N/mm across, {D['rates']['k_along']} along, {D['rates']['k_tilt']} N mm/rad tilt")
            P.sheet(stl, os.path.join(HERE, "pics", fn + ".png"), fn + ".stl", lines,
                    col=P.COL["tpu"] if mat == "tpu" else P.COL["pctg"])
            rec.append(dict(name=fn, size=nm, part=part, material=mat, count=cnt, what=what, size_mm=ext, g=g,
                            gate="PASS" if ok else "FAIL", gate_line=line[:160], watertight=bool(t.is_watertight)))
            files[part] = (fn + ".stl", g)
            print(fn, ext, g, "g", "PASS" if ok else "FAIL", flush=True)
        # the parts in place (cup on the bed, axis z): ring in the pocket, ferrule's hub in the ring, cap on top
        zr = ci["z_rim"]
        pose = dict(cup=np.eye(4), ring=np.eye(4), ferrule=np.eye(4), cap=np.eye(4))
        pose["ring"][2, 3] = zr
        pose["ferrule"][2, 3] = zr - FL
        pose["cap"] = np.array([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, ci["height"] + cai["t"]], [0, 0, 0, 1.0]])
        base_g = (ci["od"] + 8.0) ** 2 * 3.0 / 1000 * PCTG_RHO - math.pi / 4 * ci["od"] ** 2 * FL / 1000 * PCTG_RHO
        boss_g = math.pi / 4 * ((bore + 6.0) ** 2 - bore ** 2) * depth / 1000 * PCTG_RHO      # today's socket, wall 3.0
        m_iso = files["ferrule"][1] + files["ring"][1] + files["cup"][1] - base_g + files["cap"][1]
        asm.append(dict(name=nm, title=f"{nm}: bore {bore}, travel {gl} across, {ga} along (C)",
                        parts=[dict(file=files[p][0], material=("tpu" if p == "ring" else "pctg"), pose=pose[p].tolist())
                               for p in ("cup", "ring", "ferrule", "cap")],
                        rates=D["rates"], dims=D["dims"],
                        mass=dict(ferrule=files["ferrule"][1], ring=files["ring"][1], cup_in_drone=round(files["cup"][1] - base_g, 2),
                                  cap=files["cap"][1], isolator=round(m_iso, 2), socket_today=round(boss_g, 2),
                                  added_per_joint=round(m_iso - boss_g, 2), tag="M x density (E)"),
                        od_mm=round(ci["od"], 1), height_mm=round(ci["height"] - 3.0 + FL + cai["t"], 1)))
    json.dump(dict(parts=rec, assemblies=asm), open(os.path.join(HERE, "softmount.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
