"""Rod room (Spark 4 Dec: "So right now we have a base shape and topology only builds on top of it that can't be optimal right it
should grow around the rods instead"): a node's topology setup where only the true interfaces are fixed and the material may grow
round and between the rod sockets.

Why the old setup only grew the base (duet/scout/topo_prep.py, which the Overseer's imports): Setup.collar drew each socket's whole
collar fixed (bore / 2 + wall all round, plus its floor), star_room gave each socket only the hull of that collar grown 3 to 5 mm
with a hub ball, and the mouth cut stopped everything at the mouth plane. The design room was a thin shell over locked collars
plus the ball at the centre: no room between neighbouring sockets for a web and none along a rod. On the Overseer the fixed
parts were 84 to 95 % of each node (C), so 12 nodes were not run.

The rod room (DEFAULT, 4 Dec):
  fixed  each socket's bore lining only: bore_cut / 2 out to bore_cut / 2 + LINING (2.0, the wall rule) over the socket depth,
         with a LINING floor behind the bore and every finished cut kept (bore, teardrop roof, lead-in, vent). A teardropped bore
         gets its roof's rise on top (Scout 0.1, Overseer tear_top 0.5), so the lining is 2.0 over the roof too. The face or seat
         and the screw / insert bosses exactly as each drone's setup holds them (the Scout with --seat-exact: the washer ring out of
         the dome's room cut, the land held flat). Nothing else is drawn: the rest of each collar and the hub are room.
  room   a hub ball (HUB_FRAC x the longest socket reach, HUB_MIN at least) hulled with each socket's envelope (a cylinder from 2
         behind the bore floor to the mouth, at the old collar's radius + GROW), plus the hull of each pair of neighbouring
         sockets' envelopes (neighbours: the edges of the convex hull of the socket axes on the unit sphere, under NEIGH_DEG apart),
         plus each other fixed body hulled with the hub. Optional sleeve (SLEEVE mm past the mouth, the bore cut through): off by
         default, because no load region of either drone's setup loads it (the rod's end force acts on the lining over the socket
         depth and its end moment as a couple across the mouth and floor thirds, all inside the socket), so it could only add
         grid. Every keep-out of the drone's own setup is kept (other parts, rods, prop discs + wash, sensor fields, swap, access
         and slide paths, the bumper and its slide-on path, each rod's own path and the mouth cut round it).
  loads  each drone's own cases, unchanged.

Used by duet/scout/topo_prep.py and duet/overseer/topo_prep.py behind --rod-room: one call, install(module), before the parts are
set up. It swaps four of that module's functions for the run (the collar, the Overseer's socket interfaces, the room, the write),
each a wrapper round the module's own, so the rest of each setup (cuts, keep-outs, loads, mirror) is the module's.
"""
import math
import numpy as np

LINING = 2.0          # DEFAULT: the fixed wall round each bore (the 2.0 wall rule); its floor behind the bore the same
TEAR_SCOUT = 0.1      # the Scout's teardrop roof sits 0.1 over the bore (topo_prep.add_socket_cuts)
TEAR_OS = 0.5         # the Overseer's (design.SOCKET_FX tear_top)
GROW = 6.0            # DEFAULT: each socket's envelope at the old collar's radius + 6
HUB_FRAC, HUB_MIN = 0.65, 9.0   # the hub ball (the Scout's pass 5 numbers)
NEIGH_DEG = 120.0     # DEFAULT: neighbouring sockets for a web, at most this far apart
SLEEVE = 0.0          # DEFAULT off: room along the rod past the mouth (see above)
WEBS = True           # the pair webs (hull of each pair of neighbouring envelopes)
FULL_HULL = False     # the room as one convex hull of the hub and every envelope (Arup / Galjaard's node domain)
SOCK_K = {}           # the Overseer: {other node: k}, that socket k of its depth (its floor and the rod's end stay, the mouth moves in:
                      # no cut list change); only where the frame model's bond and bearing still pass (node_landing.py's scan)
BOND_K = {}           # the Overseer: {other node: k}, the lining fixed only over k of that socket's depth from its floor (the bonded
                      # length); the bore stays full depth and its wall past the bonded length is room; the rod's loads act there
VARIANT = "base"
_LIN = []             # this process's bore linings (kept out of the "each other fixed body with the hub" hulls)
_FIELDS = []          # this process's sensor fields as the setup keeps them out: (name, manifold), for the field check
_NAMES = []           # the Scout's field names, in the order its main() makes the cones

# the field of room setups compared on both B1s (Spark 4 Dec: research and test each design choice, not one or two structures)
VARIANTS = dict(
    base=dict(),                                        # lining 2.0, envelope + 6, pair webs, hub 0.65 x reach
    e3=dict(grow_mm=3.0),                               # envelope + 3 (close to the old star room's 3 to 5)
    e10=dict(grow_mm=10.0),                             # envelope + 10
    nowebs=dict(webs=False),                            # hub + each socket only, no pair webs
    hull=dict(full_hull=True),                          # one convex hull of the hub and every envelope (+ 6)
    hull10=dict(full_hull=True, grow_mm=10.0),          # the same at + 10
    lin25=dict(lining_mm=2.5),                          # lining 2.5
    lin26=dict(lining_mm=2.6),                          # lining 2.6: the Scout's WALL_MIN (the 2.0 rule as solid_check reads it at
                                                        # erode 1.0; a lining of 2.0 left islands at the mouths, rr_base_rk wall2)
    lin30=dict(lining_mm=3.0),                          # lining 3.0: the Overseer's drawn socket wall
    hub45=dict(hub_frac=0.45),                          # a smaller hub ball
    # the room shapes again at lining 2.6 (the lining that can pass the wall check), lin26 their reference
    s_e3=dict(lining_mm=2.6, grow_mm=3.0),
    s_e10=dict(lining_mm=2.6, grow_mm=10.0),
    s_nowebs=dict(lining_mm=2.6, webs=False),
    s_hub45=dict(lining_mm=2.6, hub_frac=0.45),
    s_hull=dict(lining_mm=2.6, full_hull=True),
    # the Overseer's B1 (the coordinator, 4 Dec: its linings and seat are ~87 % of the node, so the grams go to the collars and no
    # web forms): sockets shortened where the frame model's bond and bearing still pass, or the lining over the bonded length only
    # (the ratios come from duet/tools/node_landing.py's socket scan; the gen x 1.3 / x 1.6 runs use lin26 with --gen-scale)
    # B1's sockets toward T1 (half depth), B2 and CS+ (two thirds) keep the drone's landing on today's model (40.5 cm) and the
    # pick's screen (36.4); shorter, or toward B0 and T2 (today's model) or CML (both), B1's own socket governs lower
    # (duet/overseer/topo/rodroom/landing_sockets_B1.json, F)
    o_short=dict(lining_mm=2.6, sock_k={"T1": 0.5, "B2": 0.667, "CS+": 0.667}),
    o_bond=dict(lining_mm=2.6, bond_k={"T1": 0.5, "B2": 0.667, "CS+": 0.667}),
)


def params():
    return dict(variant=VARIANT, lining_mm=LINING, tear_scout_mm=TEAR_SCOUT, tear_overseer_mm=TEAR_OS, grow_mm=GROW, hub_frac=HUB_FRAC,
                hub_min_mm=HUB_MIN, neigh_deg=NEIGH_DEG, webs=WEBS, full_hull=FULL_HULL, sleeve_mm=SLEEVE, sock_k=SOCK_K,
                bond_k=BOND_K)


def set_variant(name, **over):
    """set this process's room numbers to one entry of VARIANTS (over the DEFAULTs), with any overrides"""
    global LINING, GROW, HUB_FRAC, HUB_MIN, NEIGH_DEG, WEBS, FULL_HULL, SLEEVE, VARIANT, SOCK_K, BOND_K
    kw = dict(VARIANTS.get(name, {}), **over)
    SOCK_K = dict(kw.get("sock_k") or {}); BOND_K = dict(kw.get("bond_k") or {})
    LINING = float(kw.get("lining_mm", 2.0)); GROW = float(kw.get("grow_mm", 6.0)); HUB_FRAC = float(kw.get("hub_frac", 0.65))
    HUB_MIN = float(kw.get("hub_min_mm", 9.0)); NEIGH_DEG = float(kw.get("neigh_deg", 120.0)); WEBS = bool(kw.get("webs", True))
    FULL_HULL = bool(kw.get("full_hull", False)); SLEEVE = float(kw.get("sleeve_mm", 0.0)); VARIANT = name
    return params()


PARAMS = params()


L2_OPT_H = 40.0       # E: the L2's optical centre above its base face (duet/tests/l2_field.py OPT_H)
L2_NEG_DEG = 3.0      # the L2's negative-angle mode: 3 deg below its base plane all round (dimensions.md M; l2_field.py NEG_DEG)


def l2_field(A, lo, hi):
    """the L2's real field as a solid inside the box lo..hi (drone frame; the L2 study, 4 Dec, duet/tests/l2_field.py and
    l2_members.rays): every direction from the optical centre (the L2 base + 40 along its up axis, tilted by design_params L2 tilt)
    within 90 + 3 = 93 deg of that axis, i.e. the half-space ahead of the base plane tilted 3 deg back. Built as the box less the
    87 deg cone behind the optical centre (the cone's facets sit inside the true cone, so the field read here is a hair larger,
    the safe side). Returns (field, optical centre, axis); field None when the box lies wholly behind the field"""
    from duet.lib import geom as G
    L2 = A["design_params"]["L2"]; t = math.radians(L2["tilt"])
    ax = np.array([math.cos(t), 0.0, -math.sin(t)])
    O = np.asarray(L2["base"], float) + L2_OPT_H * ax
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    C = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    B = G.box(lo, hi)
    depth = float(((O - C) @ ax).max())                 # how far the box reaches behind the optical centre
    if depth <= 0:
        return B, O, ax
    L = depth + 5.0
    back = G.cyl(O, O - ax * L, 0.001, L * math.tan(math.radians(90.0 - L2_NEG_DEG)), seg=192)
    f = B - back
    return (None if f.is_empty() else f), O, ax


def l2_angle(A, p):
    """a point's angle off the L2's axis seen from its optical centre (deg): inside the field at 93 or less"""
    L2 = A["design_params"]["L2"]; t = math.radians(L2["tilt"])
    ax = np.array([math.cos(t), 0.0, -math.sin(t)])
    d = np.asarray(p, float) - (np.asarray(L2["base"], float) + L2_OPT_H * ax)
    return float(np.degrees(np.arccos(np.clip(d @ ax / np.linalg.norm(d), -1, 1))))


def _U(ms):
    import manifold3d as mf
    ms = [m for m in ms if m is not None and not m.is_empty()]
    return mf.Manifold.batch_boolean(ms, mf.OpType.Add) if ms else mf.Manifold()


def neighbours(axes, max_deg=None):
    """pairs of sockets whose axes are neighbours: the edges of the convex hull of the unit axes (a triangulation of the sphere
    round the node), at most max_deg apart; all pairs within max_deg where the hull cannot be taken (under 4 axes, coplanar)"""
    max_deg = NEIGH_DEG if max_deg is None else max_deg
    k = len(axes)
    U_ = np.asarray([np.asarray(a, float) / np.linalg.norm(a) for a in axes])
    cosmax = np.cos(np.radians(max_deg))
    pairs = set()
    try:
        from scipy.spatial import ConvexHull
        if k < 4:
            raise ValueError
        for s in ConvexHull(U_).simplices:
            for i in range(3):
                a, b = sorted((int(s[i]), int(s[(i + 1) % 3])))
                pairs.add((a, b))
    except Exception:                                              # noqa: BLE001
        pairs = {(i, j) for i in range(k) for j in range(i + 1, k)}
    return sorted((i, j) for i, j in pairs if float(U_[i] @ U_[j]) >= cosmax - 1e-9)


def room(G, c, socks, drawn, linings=()):
    """the rod room of a node: the hub hulled with each socket's envelope, the hull of each pair of neighbouring envelopes, each
    other fixed body hulled with the hub, and the sleeves (if any). socks: {name: dict(c, u, stop, depth, ro)}"""
    c = np.asarray(c, float)
    qs = list(socks.values())
    reach = max(q["stop"] + q.get("_rr_depth0", q["depth"]) for q in qs)   # (shortened sockets keep the drawn hub)
    hub = G.sphere(c, max(HUB_MIN, HUB_FRAC * reach))
    env = []
    for q in qs:
        u = np.asarray(q["u"], float) / np.linalg.norm(q["u"]); qc = np.asarray(q["c"], float)
        env.append(G.cyl(qc + u * max(q["stop"] - 2.0, 0.0), qc + u * (q["stop"] + q["depth"]), q["ro"] + GROW, seg=32))
    if FULL_HULL:
        parts = [G.hull([hub] + env)]
    else:
        parts = [hub] + [G.hull([hub, e]) for e in env]
        if WEBS:
            for i, j in neighbours([q["u"] for q in qs]):
                parts.append(G.hull([env[i], env[j]]))
    if SLEEVE > 0:
        for q in qs:
            u = np.asarray(q["u"], float) / np.linalg.norm(q["u"]); m_ = np.asarray(q["c"], float) + u * (q["stop"] + q["depth"])
            parts.append(G.cyl(m_ - u * 0.5, m_ + u * SLEEVE, q.get("rl_lin", q["ro"]) + 3.0, seg=32))
    lin_ids = {id(x) for x in list(linings) + _LIN}
    parts += [G.hull([d, hub]) for d in drawn if id(d) not in lin_ids and not d.is_empty()]
    return _U(parts)


def install(mod, drone):
    """put the rod room into a topo_prep module (duet.scout.topo_prep or duet.overseer.topo_prep), for this process"""
    import json, os as _os
    from duet.lib import geom as G
    if _os.environ.get("NODE_ROOM"):                       # a variant for this run: NODE_ROOM=<name> or a JSON of numbers
        v = _os.environ["NODE_ROOM"]
        if v.strip().startswith("{"):
            kw = json.loads(v); set_variant(kw.pop("variant", "custom"), **kw)
        else:
            set_variant(v)
    del _LIN[:]; del _FIELDS[:]
    _NAMES[:] = ["camera field (30 deg)", "flow field (20 deg)"] if drone == "scout" else []
    Setup = mod.Setup
    TP = __import__("duet.scout.topo_prep", fromlist=["Setup"])

    if not getattr(Setup, "_rr_installed", False):
        orig_collar = Setup.collar

        def collar(self, nm, c, u, stop, depth, bore_draw, wall, bore_cut, floor=2.0):
            """the Scout's socket: the module's own collar (cuts, regions, mouth), its drawn collar swapped for the bore lining"""
            s = orig_collar(self, nm, c, u, stop, depth, bore_draw, wall, bore_cut, floor)
            uu = np.asarray(s["u"], float)
            rl = bore_cut / 2.0 + LINING + TEAR_SCOUT
            a = s["c"] + uu * max(stop - LINING, 0.0); m_ = s["c"] + uu * (stop + depth)
            lin = G.cyl(a, m_, rl, seg=40)
            self.drawn[-1] = lin                                      # (the module's collar appends its collar last)
            self.__dict__.setdefault("_rr_lin", []).append(lin); _LIN.append(lin)
            s["rl_lin"] = rl
            if SLEEVE > 0:
                s["mouth"] = G.cyl(m_ + uu * SLEEVE, m_ + uu * 40.0, s["ro"] + 2.0, seg=40)
            return s
        Setup.collar = collar
        Setup._rr_installed = True

    if hasattr(mod, "socket_interfaces") and not getattr(mod.socket_interfaces, "_rr", False):
        orig_si = mod.socket_interfaces

        def socket_interfaces(S, socks, orig):
            """the Overseer's sockets: the module's own interfaces (holes as built, bore past the mouth, vent, regions, mouth
            cut), each drawn collar (the part's material within the collar) swapped for the part's material within the lining.
            SOCK_K {other node: k}: that socket k deep (its floor and the rod's end stay, its mouth moves in; the envelope and
            the mouth cut follow). BOND_K {other node: k}: the lining and the rod's load regions over k of the depth from the
            floor only; the bore stays full depth and its wall past the bonded length is room"""
            for q in socks:
                k = float(SOCK_K.get(q["other"], 1.0))
                if k < 1.0 and not q.get("_rr_k"):
                    u = np.asarray(q["u"], float)
                    q["_rr_depth0"] = q["depth"]; q["depth"] = q["depth"] * k
                    q["a1"] = np.asarray(q["a0"], float) + u * q["depth"]; q["mid"] = np.asarray(q["a0"], float) + u * q["depth"] / 2
                    q["_rr_k"] = k
            n0 = len(S.drawn)
            orig_si(S, socks, orig)
            if len(S.drawn) - n0 != len(socks):
                raise RuntimeError(f"rod room: {len(S.drawn) - n0} drawn bodies for {len(socks)} sockets")
            for k, q in enumerate(socks):
                u = np.asarray(q["u"], float)
                rl = q["R"] + LINING + (TEAR_OS if q.get("horiz") else 0.0)
                top = q["a1"]
                kb = float(BOND_K.get(q["other"], 1.0))
                if kb < 1.0:                                        # the bonded length from the floor: lining and loads there only
                    Lb = q["depth"] * kb; a0 = np.asarray(q["a0"], float); top = a0 + u * Lb
                    L3 = Lb / 3.0; rr = q["R"] + 1.0
                    S.region(q["nm"], G.cyl(a0 - u * 0.6, top, rr, seg=40))
                    S.region(q["nm"] + ":mouth", G.cyl(top - u * L3, top, rr, seg=40))
                    S.region(q["nm"] + ":floor", G.cyl(a0 - u * 0.6, a0 + u * L3, rr, seg=40))
                    q["bond_mm"] = round(Lb, 2)
                cyl = G.cyl(q["a0"] - u * LINING, top, rl, seg=40)
                S.drawn[n0 + k] = orig ^ cyl
                S.__dict__.setdefault("_rr_lin", []).append(S.drawn[n0 + k]); _LIN.append(S.drawn[n0 + k])
                q["rl_lin"] = rl
                if SLEEVE > 0:
                    a1 = np.asarray(q["a1"], float)
                    q["mouth"] = G.cyl(a1 + u * SLEEVE, a1 + u * 40.0, q["ro"] + 2.0, seg=40)
        socket_interfaces._rr = True
        mod.socket_interfaces = socket_interfaces

    orig_cone = getattr(mod.cone, "_rr_orig", mod.cone)  # every field cone the setup's main() keeps out, named in that order

    def cone(*a_, **k_):
        m = orig_cone(*a_, **k_)
        k = len(_FIELDS)
        _FIELDS.append((_NAMES[k] if k < len(_NAMES) else f"field {k}", m))
        return m
    cone._rr_orig = orig_cone
    mod.cone = cone

    if hasattr(mod, "part_setup") and drone == "overseer" and not getattr(mod.part_setup, "_rr", False):
        orig_ps = mod.part_setup

        def part_setup(D, A, name, key, cases, keep_all, swap, rods_all, solids, hold):
            """the Overseer's part setup; on a node, every sensor field kept out of its room (Spark 4 Dec, via the coordinator:
            the L2's above all): the setup keeps the L2's and the cameras' cones; the flow sensor's (straight down, 40 deg), which
            main() leaves out with the pack's, is added here for the nodes"""
            S, orig = orig_ps(D, A, name, key, cases, keep_all, swap, rods_all, solids, hold)
            if not _FIELDS or not str(_FIELDS[0][0]).startswith("L2"):     # name the cones main() made (its openings, in order)
                ops = [o for o in A["openings"] if o["part"] in solids and not o["part"].startswith(("battery", "flow"))]
                for k, o in enumerate(ops[:len(_FIELDS)]):
                    _FIELDS[k] = (f"{o['part'].replace('Unitree ', '')} field ({min(o['half_angle_deg'], 80.0):g} deg)", _FIELDS[k][1])
            if name.startswith("node "):
                bb = np.asarray(S.env.bounding_box(), float)
                from duet.scout.topo_prep import box
                clip = box(bb[:3] - 2, bb[3:] + 2)
                for o in A["openings"]:
                    if not o["part"].startswith("flow") or o["part"] not in solids:
                        continue
                    ax = np.asarray(o["axis"], float); ax /= np.linalg.norm(ax)
                    b2 = np.asarray(solids[o["part"]].bounding_box(), float)
                    f = orig_cone((b2[:3] + b2[3:]) / 2 + ax * 10.0, ax, min(o["half_angle_deg"], 80.0), 300.0)
                    if not any(nm.startswith(o["part"]) for nm, _ in _FIELDS):
                        _FIELDS.append((f"{o['part']} field ({min(o['half_angle_deg'], 80.0):g} deg)", f))
                    S.keep = [_U(S.keep + [f ^ clip]) - _U(S.drawn)]
                    S.notes.append(f"rod room: the {o['part']} field ({o['half_angle_deg']:g} deg) kept out of the node's room too")
                # the L2's real field (the L2 study, 4 Dec, via the coordinator): the half-space ahead of its base plane tilted 3 deg
                # back (93 deg), not main()'s 75 deg cone; the rods from T0 / T7, B0 / B6 and B7 to NA cross the 80 to 93 deg band
                # the cone leaves open. Kept out of every node's room (an empty piece where the node sits wholly behind it)
                if "L2" in (A.get("design_params") or {}):
                    f, O, ax = l2_field(A, bb[:3] - 2, bb[3:] + 2)
                    nm = f"L2 field ({90 + L2_NEG_DEG:g} deg half-space)"
                    _FIELDS[:] = [x for x in _FIELDS if x[0] != nm]
                    if f is not None:
                        _FIELDS.append((nm, f))
                        S.keep = [_U(S.keep + [f]) - _U(S.drawn)]
                        S.notes.append(f"rod room: the L2's whole field (93 deg from its axis, a half-space; the node's centre "
                                       f"{l2_angle(A, (bb[:3] + bb[3:]) / 2):.1f} deg off it) kept out of the node's room")
                    else:
                        _FIELDS.append((nm, G.box([0, 0, 0], [1e-3, 1e-3, 1e-3]).translate([1e6, 1e6, 1e6])))
            return S, orig
        part_setup._rr = True
        mod.part_setup = part_setup

    def star_room(G_, c, socks, drawn):
        return room(G_, c, socks, drawn)
    mod.star_room = star_room
    if mod is not TP and drone == "scout":
        TP.star_room = star_room

    orig_write = getattr(mod.write, "_rr_orig", mod.write)

    def write(S, outdir, *a, **k):
        """the module's write, with the rod room's own numbers in setup.json: the fixed bodies (linings and the rest), the room,
        and the face / seat / boss material inside the cuts (must read 0)"""
        D = _U(S.drawn); B = _U(S.bores); C = _U(S.bores + S.keep)
        lin = _U(getattr(S, "_rr_lin", []))
        lin_net = lin - C
        rest = D - lin                                    # the face or seat, the bosses, held skins, any bridge
        rest_in_cuts = float((rest ^ C).volume()) if not rest.is_empty() else 0.0
        rest_in_bores = float((rest ^ B).volume()) if not rest.is_empty() else 0.0
        room_v = float(((S.env + D) - D - C).volume())
        fixed = float((D - C).volume())
        S.notes.append(f"rod room (duet/lib/node_room.py): fixed {fixed:.0f} mm3 (bore linings {float(lin_net.volume()):.0f}, the rest "
                       f"{float((rest - C).volume()):.0f}), room {room_v:.0f} mm3; face / seat / bosses inside the cuts {rest_in_cuts:.1f} mm3")
        js = orig_write(S, outdir, *a, **k)
        js["rod_room"] = dict(params(), drone=drone, fixed_mm3=round(fixed, 1), lining_mm3=round(float(lin_net.volume()), 1),
                              rest_fixed_mm3=round(float((rest - C).volume()), 1), rest_in_cuts_mm3=round(rest_in_cuts, 2),
                              rest_in_bores_mm3=round(rest_in_bores, 2), room_mm3=round(room_v, 1),
                              room_share=round(room_v / max(room_v + fixed, 1e-9), 3), sockets=len(getattr(S, "socks", {}) or {}))
        import os
        json.dump(js, open(os.path.join(outdir, "setup.json"), "w"), indent=1)
        # the field check (Spark 4 Dec): no room, and so no grown material, in any sensor field; the fixed bodies in a field are
        # reported (they are the drawn part's own and were there before). Written beside the part's folder (not in it: the setup's
        # hash, and so the drawn part's cached strength, stay the setup's own)
        R = _U([S.env, D]) - D - C
        rows = []
        for nm, f in _FIELDS:
            rows.append(dict(field=nm, room_in_field_mm3=round(float((R ^ f).volume()), 3),
                             fixed_in_field_mm3=round(float(((D - C) ^ f).volume()), 2),
                             env_in_field_mm3=round(float((S.env ^ f).volume()), 1)))
        chk = dict(part=S.name, key=S.key, variant=VARIANT, fields=rows, rest_in_cuts_mm3=round(rest_in_cuts, 2), rest_in_bores_mm3=round(rest_in_bores, 2),
                   fixed_mm3=round(fixed, 1), lining_mm3=round(float(lin_net.volume()), 1), room_mm3=round(room_v, 1))
        json.dump(chk, open(os.path.join(os.path.dirname(outdir), f"rod_room_{S.key}.json"), "w"), indent=1)
        print(f"rod room {S.key}: " + json.dumps(chk), flush=True)
        return js
    write._rr_orig = orig_write
    mod.write = write
    if mod is not TP and drone == "scout":
        TP.write = write
    return params()
