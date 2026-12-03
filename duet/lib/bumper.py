"""Bumpers on cage nodes (Duet, 3 Dec): the crush cap that sits on a node's own hub, and the dome it replaces.

Spark 3 Dec: "i want to start designing the actual model of the bumpers ... make sure we have the optimal design and i want
it to be more seamless with the nodes"; "the bumpers stick out too much ... the numper sink into the nodes more".

One module builds every bumper the study (duet/bumpers/) compares, from a node's centre, its bumper axis, its hub radius and
its socket collars (direction, outer radius, mouth distance), all in the node's local frame (axis +z, node centre at the
origin):

  kind "cap"  (the pick, duet/bumpers/STUDY.md): a foaming-TPU sphere cap concentric with the node, its pocket the node's own
              hub (0.3 clear, a 45 deg cone roof so it prints crown up with no supports, open down to the foot so it slides on),
              a flat foot just under the hub's equator (it snaps over it), and a slot up into it over every socket collar it meets
              (open at the foot, a 45 deg tent roof). No
              boss on the node: the cap is keyed against spin by the collars in its slots and bonded (CA) on the hub and the
              slot faces. Optional graded core (a denser cylinder round the axis, a slicer modifier) and PCTG lattice option.
  kind "dome" the research dome (domegeo.py profile: crown, 45 deg chamfer, 2 mm foot ring, 45 deg cone pocket) on its PCTG
              cone boss, optionally sunk along its axis (the Scout build's DOME_SINK) with the same collar slots.

Crush law: a column model over a grid across the bumper (every column parallel to the axis, its own height from the outer
sphere down to the first hard surface under it: the hub, a collar, the boss), each column in the gyroid's plateau law
(dome_model.foam_stress, TPU; or the PCTG lattice law below); a column with nothing under it inside the bumper (the cap's
free rim between collars) carries K_FREE of the plateau (E). An axial hit; off-axis hits are taken as the same law (the
frame model's isotropic spring). Mass from the solid's own volume and surface (skin 0.45 mm at the wall density, core at the
infill). Every number from here is E until the drop test (duet/bumpers/coupons/README.md).
"""
import numpy as np
import manifold3d as mf

from . import dome_model as DM, domegeo as DG, geom as G

K_FREE = 0.5          # a column with no hard surface under it carries this share of the plateau (it shears out; E)
GAP = 0.3             # pocket clearance over the hub (mm)
SLOT_GAP = 0.4        # slot clearance round a collar (mm)
SKIN = 0.45           # one wall plus top shells (mm), domes.skin(1)
RHO_TPU = 1.20        # g/cm3, foaming TPU printed unfoamed (190 to 200 C), as TPU 95A (research/print_materials.md)
RHO_PCTG = 1.21
PCTG_SY = 0.5 * (35.9 + 21.0)   # MPa, PCTG yield, mean of XY and Z (materials.py), for the lattice option
SEG = 64
SNAP = 0.4            # the cap's mouth is this much under the hub radius: it snaps over the hub's equator (mm)


# ---------------------------------------------------------------------------------------------------------- the node
def local_node(p, axis, collars, hub):
    """node in its bumper frame: collars [(dir (world), r_out, s_mouth)] -> local dirs; returns dict used by everything here"""
    Rm = G._rot_z_to(axis)
    cl = [(Rm.T @ (np.asarray(d, float) / np.linalg.norm(d)), float(r), float(s)) for d, r, s in collars]
    return dict(p=np.asarray(p, float), axis=np.asarray(axis, float) / np.linalg.norm(axis), Rm=Rm, collars=cl, hub=float(hub))


def node_top(nd, x, y, hub=True):
    """z of the highest node surface (hub sphere, collar cylinders, their mouth discs) over each column (x, y), -inf if none
    (hub False: the hub is clipped under the boss, so only the collars can stand over the dome's underside)"""
    z = np.full(x.shape, -np.inf)
    rr = x * x + y * y
    h = nd["hub"]
    m = rr < h * h
    if hub:
        z[m] = np.sqrt(h * h - rr[m])
    for d, c, s1 in nd["collars"]:
        dz = d[2]; ad = x * d[0] + y * d[1]
        A = 1.0 - dz * dz; B = -2.0 * dz * ad; C = rr - ad * ad - c * c
        if A > 1e-9:
            disc = B * B - 4 * A * C
            ok = disc >= 0
            zr = np.where(ok, (-B + np.sqrt(np.where(ok, disc, 0.0))) / (2 * A), -np.inf)
            t = ad + np.where(ok, zr, 0.0) * dz
            good = ok & (t >= 0.0) & (t <= s1)
            z = np.where(good, np.maximum(z, zr), z)
        if abs(dz) > 1e-9:                       # the mouth disc at t = s1
            ze = (s1 - ad) / dz
            P = np.stack([x, y, ze], -1)
            rad = np.linalg.norm(P - s1 * d[None, :], axis=-1)
            z = np.where(rad <= c, np.maximum(z, ze), z)
    return z


# ------------------------------------------------------------------------------------------------------- the specs
def cap(R, rho=0.20, core=None, mat="tpu", sleeves=False, snap=SNAP):
    """the node cap: a ball concentric with the node that wraps the hub's top half and snap mm past its equator.
    core = (r_core, rho_core): a denser cylinder of radius r_core round the axis (graded core, a slicer modifier); mat 'tpu'
    or 'pctg' (single-use lattice); sleeves: 2 mm TPU sleeves over the collars outside the cap (the boot)"""
    return dict(kind="cap", R=float(R), rho=float(rho), core=core, mat=mat, sleeves=sleeves, snap=float(snap), sink=0.0)


def foot(nd, spec):
    """the cap's foot plane (z, node frame): where its pocket (the hub + GAP) closes to the hub radius less the snap"""
    rp = nd["hub"] + GAP
    return -float(np.sqrt(max(rp * rp - (nd["hub"] - spec["snap"]) ** 2, 0.0)))


def dome(R, th, rs, rho, sink=0.0, screw=None):
    """the research dome on its PCTG cone boss, sunk mm along its axis; screw: 'M3' / 'M2.5' / 'M2' (SCREWS) holds it on"""
    return dict(kind="dome", R=float(R), th=float(th), rs=float(rs), rho=float(rho), sink=float(sink), core=None, mat="tpu",
                sleeves=False, screw=screw)


# Spark 3 Dec: "design it so we can fit a screw in the middle"; "sink it in a lot so the bumper is still able to flex".
# A button head through the dome's centre into a brass heat-set insert in the node's boss. The boss's cone is cut flat at
# the radius the insert needs (pilot + 2.0 wall): the washer lands on that PCTG face (the compression stop) and its rim
# clamps a TPU shelf 0.2 proud of the face (0.2 squeeze, E); the dome is counterbored from that shelf through its crown
# (washer + 0.5 a side) so the head and washer sit deep, at the node's hub, and the dome crushes round them. Sizes E
# (catalogue values of common parts; the insert's pilot and boss from duet/research/materials_and_joints.md 38: M2 hole
# 3.2 x 4.0 deep for a 3.0 insert, boss od 7.2 = 2 x the insert's od): head d, head h, washer od, washer t,
# insert pilot d, insert length, hex key.
SCREWS = {
    "M3": dict(head_d=5.7, head_h=1.65, washer_od=12.0, washer_t=1.0, pilot_d=4.0, insert_L=4.0, key=2.0, clear_d=3.4, hw_g=1.45),
    "M2.5": dict(head_d=4.7, head_h=1.5, washer_od=10.0, washer_t=0.8, pilot_d=3.6, insert_L=4.0, key=1.5, clear_d=2.9, hw_g=0.95),
    "M2": dict(head_d=3.5, head_h=1.3, washer_od=8.0, washer_t=0.6, pilot_d=3.2, insert_L=3.0, key=1.3, clear_d=2.4, hw_g=0.49),
}
STD_L = (3, 4, 5, 6, 8, 10)   # stock screw lengths; hw_g: screw + insert + washer, steel and brass (E)
SHELF = 0.2           # the TPU shelf under the washer's rim stands this far proud of the PCTG face (its squeeze, mm)


def screw_geo(spec):
    """the screw stack in the dome's own frame (before the sink): face z and radius, counterbore, head top, insert"""
    sc = SCREWS[spec["screw"]]
    sh = DG.shape(spec["R"], spec["th"], spec["rs"])
    r_face = sc["pilot_d"] / 2 + 2.0
    z_face = sh["apex"] - r_face
    return dict(sc, r_face=r_face, z_face=z_face, r_cb=sc["washer_od"] / 2 + 0.5, z_head_top=z_face + sc["washer_t"] + sc["head_h"],
                z_pilot_bot=z_face - sc["insert_L"] - 1.0,      # blind pilot: insert + 1.0 (the inserts' maker, research [57])
                screw_L=max(L for L in STD_L if L <= sc["washer_t"] + sc["insert_L"] + 0.4))   # tip short of the pilot's end


def rho_at(spec, r):
    if spec.get("core"):
        rc, rhoc = spec["core"]
        return np.where(r <= rc, rhoc, spec["rho"])
    return np.full(np.shape(r), spec["rho"])


def stress(spec, eps, rho):
    if spec["mat"] == "pctg":                    # bending-dominated lattice (Gibson-Ashby 0.3 sy rel^1.5), no rate gain (E)
        s = 0.3 * PCTG_SY * rho ** 1.5; ed = 1.0 - 1.4 * rho
        out = np.where(eps < 0.03, s * eps / 0.03, s)
        dens = s * np.exp(np.clip(8.0 * (eps - ed) / (1 - ed), 0, 50))
        return np.where(eps > ed, dens, out)
    s = DM.sigma_pl(rho)                         # dome_model.foam_stress, vectorised over rho
    ed = np.minimum(0.75, 1.0 - 1.4 * DM.rel(rho))
    out = np.where(eps < 0.04, s * eps / 0.04, s * (1 + 0.25 * (eps - 0.04) / (ed - 0.04)))
    dens = s * 1.25 * np.exp(np.clip(8.0 * (eps - ed) / (1 - ed), 0, 50))
    return np.where(eps > ed, dens, out)


def plateau(spec, rho):
    return 0.3 * PCTG_SY * rho ** 1.5 if spec["mat"] == "pctg" else DM.sigma_pl(rho)


# -------------------------------------------------------------------------------------------------------- columns
def columns(nd, spec, n=90):
    """the column grid: x, y, dA, outer z, bottom z, hard (a hard surface under it), rho"""
    R, s = spec["R"], spec["sink"]
    g = np.linspace(-R, R, n); dx = g[1] - g[0]
    x, y = np.meshgrid(g, g); x = x.ravel(); y = y.ravel()
    r = np.hypot(x, y)
    keep = r < R
    x, y, r = x[keep], y[keep], r[keep]
    zo = np.sqrt(R * R - r * r) - s
    zn = node_top(nd, x, y, hub=not (spec["kind"] == "dome" and spec.get("screw")))   # a screwed dome's node: hub clipped
    if spec["kind"] == "dome":
        sh = DG.shape(R, spec["th"], spec["rs"])
        zb, xb, ap = sh["zb"], sh["xb"], sh["apex"]
        xf = xb + DG.FOOT
        a_max = R * np.sin(np.radians(spec["th"]))
        zu = np.where(r <= xb, ap - r, np.where(r <= xf, zb, zb + (r - xf))) - s     # cone pocket, foot ring, chamfer
        hard_u = r <= xf                                                                # on the boss
        inside = (r <= max(a_max, xf)) & (zo > zu)
        if spec.get("screw"):                                                           # the counterbore: no TPU there
            inside &= r >= screw_geo(spec)["r_cb"]
    else:
        rp = nd["hub"] + GAP
        zf = foot(nd, spec)
        roof = np.where(r < rp, np.maximum(np.sqrt(np.maximum(rp * rp - r * r, 0)), rp * np.sqrt(2) - r), -np.inf)
        zu = np.where(r < rp, np.maximum(roof, zf), zf)
        hard_u = (r < rp) & (roof >= zf)
        inside = zo > zu
    # a collar above the designed underside: the slot takes the TPU under the collar's top, the column bottoms on it
    over = zn > zu
    zb_ = np.where(over, zn, zu)
    hard = hard_u | over
    inside &= zo > zb_ + 0.05
    return dict(x=x[inside], y=y[inside], r=r[inside], dA=dx * dx, zo=zo[inside], zb=zb_[inside], hard=hard[inside],
                rho=rho_at(spec, r[inside]))


def crown(spec):
    return spec["R"] - spec["sink"]


def law_full(nd, spec, n_w=70):
    c = columns(nd, spec)
    zc = crown(spec)
    H = c["zo"] - c["zb"]
    i0 = int(np.argmin(c["r"]))
    w_end = 0.95 * H[i0] + (zc - c["zo"][i0])
    w_head = head_clear(spec)
    if w_head is not None:
        w_end = min(w_end, w_head)
    out = []
    for w in np.linspace(0.0, w_end, n_w)[1:]:
        d = w - (zc - c["zo"])
        m = d > 0
        eps = np.clip(np.where(m, d / H, 0.0), 0.0, 0.99)
        sig = np.where(c["hard"], stress(spec, eps, c["rho"]), np.minimum(stress(spec, eps, c["rho"]),
                                                                           K_FREE * plateau(spec, c["rho"])))
        out.append((float(w), float(np.sum(np.where(m, sig, 0.0)) * c["dA"])))
    return out


def head_clear(spec):
    """the wall's travel from the crown to the screw head's top (None: no screw); the law stops there"""
    if not spec.get("screw"):
        return None
    g = screw_geo(spec)
    return float(spec["R"] - g["z_head_top"])


def screw_report(nd, spec):
    """does the head stay behind the crush: travel to the head vs the travel at which the innermost ring of TPU (round the
    counterbore) is crushed to its densification strain"""
    if not spec.get("screw"):
        return None
    g = screw_geo(spec)
    c = columns(nd, spec)
    i0 = int(np.argmin(c["r"]))
    rho0 = float(c["rho"][i0])
    ed = min(0.75, 1.0 - 1.4 * DM.rel(rho0)) if spec["mat"] == "tpu" else 1.0 - 1.4 * rho0
    w_dens = (crown(spec) - c["zo"][i0]) + ed * (c["zo"][i0] - c["zb"][i0])
    w_head = head_clear(spec)
    return dict(screw=f"{spec['screw']} x {g['screw_L']:g} button head (ISO 7380), {g['key']:g} mm hex key",
                washer=f"{spec['screw']} x {g['washer_od']:g} x {g['washer_t']:g} (steel, wide)",
                insert=f"{spec['screw']} brass heat-set, {g['insert_L']:g} long, pilot {g['pilot_d']:g}",
                head_top_from_node_mm=round(g["z_head_top"] - spec["sink"], 2), counterbore_d=round(2 * g["r_cb"], 1),
                face_r=round(g["r_face"], 2), travel_to_head_mm=round(w_head, 2), travel_crushed_mm=round(float(w_dens), 2),
                head_behind_stroke_mm=round(w_head - float(w_dens), 2))


def law(nd, spec, n=12):
    """[(mm, N), ...] for the frame model's CurveLaw (impact rate, the last point the bumper bottomed)"""
    return [list(p) for p in DM.thin(law_full(nd, spec), n)]


def stroke(nd, spec):
    """crown to the hard surface under it on the axis (mm)"""
    c = columns(nd, spec)
    i0 = int(np.argmin(c["r"]))
    st = float(crown(spec) - c["zb"][i0])
    w_head = head_clear(spec)
    return st if w_head is None else min(st, w_head)


# --------------------------------------------------------------------------------------------------------- solids
def _slots(nd, z_lo, R):
    out = []
    for d, c, s1 in nd["collars"]:
        p0, p1 = d * 0.0, d * (s1 + 2.0)
        dn = np.array([0.0, 0.0, z_lo - R - 2.0])
        up = np.array([0.0, 0.0, (c + SLOT_GAP) * np.sqrt(2.0)])     # a 45 deg tent over the collar: no roof past 45 deg
        out.append(G.hull([G.cyl(p0, p1, c + SLOT_GAP, seg=24), G.cyl(p0 + dn, p1 + dn, c + SLOT_GAP, seg=24),
                           G.cyl(p0 + up, p1 + up, 0.05, seg=6)]))
    return out


def solid(nd, spec):
    """the bumper in the node's local frame (axis +z, node centre at the origin), slots cut; prints crown up on its foot"""
    R = spec["R"]
    if spec["kind"] == "dome":
        from . import domes as DD
        body = DD.solid(R, spec["th"], spec["rs"], seg=SEG)
        if spec.get("screw"):
            g = screw_geo(spec)
            body = G.diff(body, [G.cyl([0, 0, g["z_face"] + SHELF], [0, 0, R + 1.0], g["r_cb"], seg=48),
                                 G.cyl([0, 0, g["z_face"] - 6.0], [0, 0, g["z_face"] + SHELF + 0.01], g["r_face"] + GAP, seg=48)])
        body = body.translate([0.0, 0.0, -spec["sink"]])
        z_lo = DG.shape(R, spec["th"], spec["rs"])["zb"] - spec["sink"]
        return G.diff(body, [c for c in _slots(nd, z_lo, R) if c.volume() > 0 and not (body ^ c).is_empty()])
    zf = foot(nd, spec)
    ball = mf.Manifold.sphere(R, SEG)
    body = ball ^ mf.Manifold.cube([4 * R, 4 * R, 2 * R]).translate([-2 * R, -2 * R, zf])
    rp = nd["hub"] + GAP
    pocket = G.hull([G.sphere([0, 0, 0], rp, 48), G.sphere([0, 0, rp * np.sqrt(2) - 0.05], 0.05, 8)])
    body = G.diff(body, [pocket] + _slots(nd, zf, R))
    if spec.get("sleeves"):
        sl = []
        for d, c, s1 in nd["collars"]:
            a = d * max(R - 2.0, 0.0)
            if s1 > R - 1.0:
                sl.append(G.cyl(a, d * (s1 - 0.5), c + GAP + 2.0, seg=24))
        if sl:
            body = G.diff(G.union([body] + sl), [node_body(nd, GAP), pocket])
    return body


def node_body(nd, grow=0.0):
    """hub + collars (no bores): the hard node the bumper sits on, local frame (grow: every radius and mouth out by this)"""
    return G.union([G.sphere([0, 0, 0], nd["hub"] + grow, 32)] +
                   [G.cyl([0, 0, 0], d * (s1 + grow), c + grow, seg=24) for d, c, s1 in nd["collars"]])


def seat(nd, spec, t=2.2):
    """the PCTG on the node the bumper needs beyond the bare node: the dome's cone boss (sunk with it); a cap needs none"""
    if spec["kind"] != "dome":
        return None
    from . import domes as DD
    if not spec.get("screw"):
        return DD.seat(spec["th"], spec["rs"], t=t, seg=SEG, root="sphere").translate([0.0, 0.0, -spec["sink"]])
    # the screwed seat, drawn in the node frame: its root is a sphere about the NODE centre, so every socket collar leaves it
    # square on (the domes.py root is centred on the dome's frame, which the sink moves off the node centre: there two
    # Overseer collars grazed it and left loose slivers), then the cone, the foot ring, the flat face and the insert boss
    s_ = spec["sink"]
    sh = DG.shape(1.0e3, spec["th"], spec["rs"])
    zb, xb, ap = sh["zb"] - s_, sh["xb"], sh["apex"] - s_
    xf = xb + DG.FOOT
    zr = max(sh["zb"] - t, 0.5) - s_
    if zr < zb - 0.5:
        corner, tail = (xb, zr), [(xf, zr), (xf, zb), (xb, zb), (0.0, ap)]
    else:
        corner, tail = (xf, zb), [(xb, zb), (0.0, ap)]
    rho = float(np.hypot(*corner)); a1 = float(np.arctan2(corner[0], -corner[1]))
    prof = [(rho * np.sin(a), -rho * np.cos(a)) for a in np.linspace(0.0, a1, 17)][:-1] + [corner] + tail
    cs = mf.CrossSection([prof])
    if cs.area() < 0:
        cs = mf.CrossSection([prof[::-1]])
    st = mf.Manifold.revolve(cs, SEG, 360.0)
    g = screw_geo(spec)
    zf = g["z_face"] - s_
    st = st ^ mf.Manifold.cube([200, 200, 100]).translate([-100, -100, zf - 100])
    boss = G.cyl([0, 0, g["z_pilot_bot"] - s_ - 2.0], [0, 0, zf], g["r_face"], seg=48)
    return G.diff(G.union([st, boss]), [pilot(spec)])


def _root_r(spec, t=2.2):
    """radius of the screwed seat's root sphere about the node centre (to the foot ring's underside corner)"""
    sh = DG.shape(1.0e3, spec["th"], spec["rs"])
    s_ = spec["sink"]
    zb = sh["zb"] - s_
    zr = max(sh["zb"] - t, 0.5) - s_
    return float(np.hypot(sh["xb"], zr) if zr < zb - 0.5 else np.hypot(sh["xb"] + DG.FOOT, zb))


def pilot(spec, sunk=True, grow=0.0):
    """the insert's pilot hole (grow: plus a wall all round), node frame when sunk"""
    g = screw_geo(spec)
    z0 = -spec["sink"] if sunk else 0.0
    return G.cyl([0, 0, z0 + g["z_pilot_bot"] - grow], [0, 0, z0 + g["z_face"] + 1.0], g["pilot_d"] / 2 + grow, seg=32)


def mass(nd, spec, m=None):
    """grams: core at the infill (or graded), skin SKIN at the wall density"""
    m = m if m is not None else solid(nd, spec)
    V, A = m.volume(), m.surface_area()
    rw = (RHO_PCTG if spec["mat"] == "pctg" else RHO_TPU) * 1e-3
    rho = spec["rho"]
    if spec.get("core"):                         # the graded core's share of volume (column estimate)
        c = columns(nd, spec)
        L = c["zo"] - c["zb"]
        rho = float(np.sum(L * c["rho"]) / max(np.sum(L), 1e-9))
    skin = min(A * SKIN, V)
    return float(rw * (skin + (V - skin) * rho))


def seat_mass(nd, spec):
    s = seat(nd, spec)
    if s is None:
        return 0.0
    extra = s - node_body(nd)
    return float(extra.volume() * RHO_PCTG * 1e-3)


def outer_points(nd, spec, n=900):
    """world points on the bumper's outer sphere inside its footprint (Fibonacci), for hulls and first-hit sweeps"""
    R, s = spec["R"], spec["sink"]
    k = np.arange(n) + 0.5
    ph = np.arccos(1 - 2 * k / n); th = np.pi * (1 + 5 ** 0.5) * k
    P = R * np.stack([np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)], 1)
    if spec["kind"] == "dome":
        lim = np.radians(spec["th"])
        P = P[ph <= lim]
        P[:, 2] -= s
    else:
        P = P[P[:, 2] >= foot(nd, spec)]
    zn = node_top(nd, P[:, 0], P[:, 1])
    P = P[zn < P[:, 2] - 0.5]                     # not over a collar sticking out through it
    return nd["p"] + P @ nd["Rm"].T


def section(nd, spec, ref=None):
    """side section through the axis and the nearest collar (or ref, a local direction): bumper and node outlines, mm, in
    the section plane (u along the plane, z along the axis)"""
    import trimesh
    if ref is None:
        ds = [d for d, c, s1 in nd["collars"]]
        ref = min(ds, key=lambda d: abs(d[2] - 0.0)) if ds else np.array([1.0, 0.0, 0.0])
    e1 = np.array([ref[0], ref[1], 0.0]); e1 = e1 / (np.linalg.norm(e1) or 1.0)
    nrm = np.cross(e1, [0.0, 0.0, 1.0])
    out = {}
    parts = dict(bumper=solid(nd, spec), node=node_body(nd))
    s = seat(nd, spec)
    if s is not None:
        parts["seat"] = s - node_body(nd)
    for k, m in parts.items():
        tm = G.to_trimesh(m)
        sec = tm.section(plane_origin=[0, 0, 0], plane_normal=nrm)
        if sec is None:
            continue
        loops = []
        for e in sec.discrete:
            uv = np.stack([e @ e1, e[:, 2]], 1)
            step = max(1, len(uv) // 80)
            loops.append(np.round(uv[::step], 2).tolist())
        out[k] = loops
    return out


# ------------------------------------------------------------------------------------------- the node's drawn interface
LEAD_IN = 0.6         # socket mouth chamfer, 45 deg (Spark 3 Dec: every tube slides in easily for gluing)
VENT_D = 1.0          # vent from each socket's blind end (air and extra epoxy out)
HORIZ_EXTRA = 0.1     # a socket whose axis lies within 30 deg of the print bed: bore + 0.1, teardrop roof


def _perp_down(d, k):
    """the k-th of 12 unit vectors square to d, starting from the one pointing most down (-z)"""
    z = np.array([0.0, 0.0, 1.0])
    e = -(z - (z @ d) * d)
    if np.linalg.norm(e) < 1e-6:
        e = np.cross(d, [1.0, 0.0, 0.0])
    e = e / np.linalg.norm(e); f = np.cross(d, e)
    a = np.radians(30.0 * ((k + 1) // 2) * (1 if k % 2 else -1))
    return np.cos(a) * e + np.sin(a) * f


def keep_out(nd, spec):
    """(centre, radius, z of its lowest plane) of the bumper's own volume on the node, node frame"""
    if spec["kind"] == "dome":
        return np.array([0.0, 0.0, -spec["sink"]]), spec["R"] + 0.5, DG.shape(spec["R"], spec["th"], spec["rs"])["zb"] - spec["sink"] - 2.5
    return np.zeros(3), spec["R"] + 0.5, foot(nd, spec) - 0.5


def _seg_dist(a0, a1, b0, b1, n=24):
    """least distance between two segments (sampled)"""
    t = np.linspace(0.0, 1.0, n)[:, None]
    A = a0 + t * (a1 - a0); B = b0 + t * (b1 - b0)
    return float(np.min(np.linalg.norm(A[:, None, :] - B[None, :, :], axis=-1)))


def sockets(nd, spec=None):
    """per socket: bore (teardrop where near horizontal in print, the bumper axis up), mouth chamfer and blind-end vent,
    the vent turned until its exit clears the bumper's keep-out and it keeps 1.0 of wall to every other bore and vent
    (two bottom sockets' vents met under the hub and left a loose sliver, Scout B0); returns (cutters, vents info)"""
    cuts, info = [], []
    kc, kr, kz = keep_out(nd, spec) if spec else (None, None, None)
    axes = [(np.asarray(d, float) / np.linalg.norm(d), b, st, dp) for d, b, w, dp, st in nd["sockets"]]
    vents = []
    for i, (d, b, w, dp, st) in enumerate(nd["sockets"]):
        d = axes[i][0]
        horiz = abs(d[2]) < 0.5
        r = b / 2 + (HORIZ_EXTRA / 2 if horiz else 0.0)
        p0, p1 = d * st, d * (st + dp + 1.0)
        bore = G.cyl(p0, p1, r, seg=32)
        if horiz:
            e = np.array([0.0, 0.0, 1.0]) - d[2] * d; e /= np.linalg.norm(e)
            bore = G.hull([bore, G.cyl(p0 + e * r * np.sqrt(2), p1 + e * r * np.sqrt(2), 0.05, seg=6)])
        mouth = d * (st + dp)
        cham = G.cyl(mouth - d * LEAD_IN, mouth + d * 0.01, r, r + LEAD_IN + 0.01, seg=32)
        ro = b / 2 + w
        best = None
        for k in range(12):
            v = _perp_down(d, k)
            exit_ = p0 + d * 0.5 + v * (ro + 0.5)
            clear = True
            if spec is not None:
                clear = not (np.linalg.norm(exit_ - kc) < kr and exit_[2] > kz)
            a0, a1 = p0 + d * 0.5 + v * r, p0 + d * 0.5 + v * (ro + 1.0)
            for j, (dj, bj, sj, pj) in enumerate(axes):
                if j != i and _seg_dist(a0, a1, dj * sj, dj * (sj + pj)) < bj / 2 + 0.05 * bj + VENT_D / 2 + 1.0:
                    clear = False
            for q0, q1 in vents:
                if _seg_dist(a0, a1, q0, q1) < VENT_D + 1.0:
                    clear = False
            if clear:
                best = (v, exit_, True); break
        if best is None:
            v = _perp_down(d, 0); best = (v, p0 + d * 0.5 + v * (ro + 0.5), False)
        v, exit_, sep = best
        vents.append((p0 + d * 0.5 + v * r, p0 + d * 0.5 + v * (ro + 1.0)))
        vent = G.cyl(p0 + d * 0.5 - v * 0.2, p0 + d * 0.5 + v * (ro + 1.0), VENT_D / 2, seg=12)
        cuts += [bore, cham, vent]
        info.append(dict(dir=np.round(d, 3).tolist(), bore=round(2 * r, 2), teardrop=bool(horiz), vent_exit=np.round(exit_, 2).tolist(),
                         vent_clear_of_bumper=bool(spec is None or not (np.linalg.norm(exit_ - kc) < kr and exit_[2] > kz)),
                         vent_clear_of_other_sockets=bool(sep)))
    return cuts, info


def under_boss(spec):
    """the space under a sunk dome's underside (the 45 deg cone, the foot ring's plane), node frame: a screwed dome's node
    keeps its hub inside it, so the hub never stands into the dome (a tube hub, r 6.2, stood 0.6 over the cone's apex)"""
    sh = DG.shape(spec["R"], spec["th"], spec["rs"])
    s_ = spec["sink"]
    zb, xb, ap = sh["zb"] - s_, sh["xb"], sh["apex"] - s_
    prof = [(0.0, -60.0), (60.0, -60.0), (60.0, zb), (xb, zb), (0.0, ap)]
    cs = mf.CrossSection([prof])
    if cs.area() < 0:
        cs = mf.CrossSection([prof[::-1]])
    return mf.Manifold.revolve(cs, SEG, 360.0)


def node_solid(nd, spec=None):
    """the PCTG node in the bumper frame (axis +z, centre at the origin; it prints this way up, the insert face on top):
    hub, socket collars, the bumper's boss and insert boss, then the sockets, vents and the insert's pilot cut"""
    hub = G.sphere([0, 0, 0], nd["hub"], 48)
    if spec is not None and spec["kind"] == "dome" and spec.get("screw"):
        hub = hub ^ under_boss(spec)
    body = [hub] + [G.cyl([0, 0, 0], d * (st + dp), b / 2 + w, seg=32) for d, b, w, dp, st in nd["sockets"]]
    s_ = seat(nd, spec) if spec else None
    if s_ is not None:
        body.append(s_)
    cuts, info = sockets(nd, spec)
    if spec is not None and spec.get("screw"):
        g = screw_geo(spec)
        zf = g["z_face"] - spec["sink"]
        cuts += [pilot(spec), G.cyl([0, 0, zf], [0, 0, zf + 60.0], g["r_cb"], seg=48)]   # the face is the node's top there
    return G.diff(G.union(body), cuts), info


def insert_check(nd, spec):
    """the insert's pilot with a 2.0 wall all round must not reach any socket bore, chamfer or vent: overlap mm3 (0 = ok)"""
    if not spec.get("screw"):
        return None
    cuts, _ = sockets(nd, spec)
    walled = pilot(spec, grow=2.0)
    ov = sum((walled ^ c).volume() for c in cuts)
    return round(float(ov), 3)


def interface(nd, spec):
    """what the topology engine must keep on this node for the bumper, in the bumper frame (axis +z, node centre origin):
    drawn faces the bumper sits on, the lock, the keep-out the bumper fills, and the node's free design room"""
    if spec["kind"] == "dome" and spec.get("screw"):
        sh = DG.shape(spec["R"], spec["th"], spec["rs"])
        g = screw_geo(spec); s_ = spec["sink"]
        zf = g["z_face"] - s_
        return dict(
            kind="sunk dome on a PCTG cone boss, centre screw",
            frame="bumper frame: z along the bumper axis (node centre at the origin, away from the drone positive)",
            drawn=dict(hub_sphere_r=round(nd["hub"], 2),
                       hub_clip="the hub is kept only under the boss's cone and the foot ring's plane (under_boss): it never "
                                "stands into the dome",
                       boss=dict(cone_deg=45, apex_z=round(sh["apex"] - s_, 2), face_z=round(zf, 2), face_r=round(g["r_face"], 2),
                                 foot_ring_z=round(sh["zb"] - s_, 2), foot_ring_r=[round(sh["xb"], 2), round(sh["xb"] + DG.FOOT, 2)],
                                 ring_t=2.2, root_sphere_r=round(_root_r(spec), 2),
                                 root="a sphere about the node centre (every collar leaves it square on) from the axis to the "
                                      "foot ring's underside"),
                       insert_boss=dict(r=round(g["r_face"], 2), z=[round(g["z_pilot_bot"] - 2.0 - s_, 2), round(zf, 2)]),
                       pilot=dict(d=g["pilot_d"], z=[round(g["z_pilot_bot"] - s_, 2), round(zf, 2)], wall_min=2.0),
                       sockets="every socket collar as drawn (bore 3.2 rod / 6.2 tube, wall 2.0, 0.6 x 45 lead-in, 1.0 vent from the blind end clear of the dome)"),
            contact=dict(dome_on_boss="the 45 deg cone and the 2 mm foot ring (the dome's crush stop and side bearing)",
                         washer_on_face="the flat face (washer od %.0f on r %.1f): the compression stop" % (g["washer_od"], g["r_face"]),
                         shelf="the dome's TPU shelf under the washer rim, %.1f proud of the face (its squeeze)" % SHELF),
            lock=dict(screw=f"{spec['screw']} x {g['screw_L']} button head, washer {g['washer_od']:g} x {g['washer_t']:g}, brass insert {g['insert_L']:g} long",
                      key="the collars in the dome's slots stop spin"),
            keep_out=dict(sphere_R=round(spec["R"] + 0.5, 2), centre_z=round(-s_, 2), above_z=round(sh["zb"] - s_ - 2.5, 2),
                          counterbore=dict(r=round(g["r_cb"], 2), from_z=round(zf, 2)),
                          note="no node material in the dome's ball or over the face inside the counterbore; the driver reaches the head down it"),
            free_design_room="the node outside the drawn seat (root sphere r %.2f about the node centre, cone, foot ring, insert "
                             "boss), the clipped hub and the collars, and below the keep-out (z < %.2f along the bumper axis): "
                             "webs, gussets and fillets between the collars go there; the topology may add, never cut, inside "
                             "the drawn seat" % (_root_r(spec), sh["zb"] - s_ - 2.5))
    if spec["kind"] != "cap":
        sh = DG.shape(spec["R"], spec["th"], spec["rs"])
        return dict(kind="dome on its PCTG cone boss", drawn=["hub sphere r %.2f" % nd["hub"], "every socket collar",
                    "cone boss apex %.2f, foot ring z %.2f r %.2f to %.2f (sunk %.2f)" % (sh["apex"] - spec["sink"], sh["zb"] - spec["sink"],
                                                                                    sh["xb"], sh["xb"] + DG.FOOT, spec["sink"])],
                    lock="CA on the boss cone and foot ring; collar slots key it", keep_out_R=spec["R"] - spec["sink"])
    rp = nd["hub"] + GAP
    zf = foot(nd, spec)
    phi = float(np.degrees(np.arccos(zf / nd["hub"])))
    zone = 2 * np.pi * nd["hub"] * (nd["hub"] - zf)                  # hub sphere zone from the top to the foot plane
    slot_faces, meets = 0.0, []
    for k, (d, c, s1) in enumerate(nd["collars"]):
        P = np.linspace(0.0, s1, 40)[:, None] * d[None, :]
        inside = (np.linalg.norm(P, axis=1) < spec["R"]) & (P[:, 2] > zf)
        if inside.any():
            L = float(np.ptp(np.linspace(0.0, s1, 40)[inside])) if inside.sum() > 1 else 0.0
            if L > 0.5:
                meets.append(dict(collar=k, dir_local=np.round(d, 3).tolist(), length_in_cap_mm=round(L, 1)))
                slot_faces += np.pi * c * L                           # the upper half of the collar faces the slot
    return dict(
        kind="node cap (snap-on ball round the hub)",
        drawn=dict(hub_sphere_r=round(nd["hub"], 2), hub_zone_deg=[0.0, round(phi + 8.0, 1)],
                   note="keep the hub a true sphere from the bumper axis to %.0f deg off it (the cap's seat and its snap band, "
                        "+8 deg margin); every socket collar stays as drawn (wall 2.0, bore 3.2 rod / 6.2 tube)" % (phi + 8.0)),
        contact=dict(hub_zone_mm2=round(zone, 0), slot_faces_mm2=round(slot_faces, 0), collars_in_slots=meets,
                     pocket_r=round(rp, 2), gap=GAP),
        lock=dict(snap_mm=spec["snap"], mouth_r=round(nd["hub"] - spec["snap"], 2), foot_z=round(zf, 2),
                  key="collars in the cap's slots stop spin where the cap meets any; a cap that meets none is a ball on a ball "
                      "(spin is harmless, the CA holds it)",
                  bond="CA (401) with 770 primer on the hub zone and slot faces; side hits bear on the hub past its equator "
                       "(the snap wrap), the bond only resists pull-off"),
        keep_out=dict(sphere_R=round(spec["R"] + 0.5, 2), above_z=round(zf - 0.5, 2),
                      note="no node material inside the cap's ball above its foot plane except the drawn hub and collars"),
        free_design_room="the node below the cap's foot plane (z < %.2f along the bumper axis) outside the drawn hub and collars: "
                         "webs, gussets and fillets between the collars go there" % (zf - 0.5),
    )
