"""Duet Scout topology setups for the three big printed parts: the core, the head frame and the camera cradle (topo_prep.py
calls setup(); the method is that file's docstring). Interfaces here are the part's contact skins (its drawn material within SKIN of
each bought part it holds), its sockets as collars, screw bosses and the pivot / horn pads."""
import numpy as np
import manifold3d as mf

from duet.scout.topo_prep import U, box, to_man, grow_box_mesh, SMALL_BORE, CASES_PER_PART, SKIN, ROOM_GROW, xf
G_ACC = 9.81e-3


def _bb(m, g=0.0):
    b = np.asarray(m.bounding_box(), float)
    return box(b[:3] - g, b[3:] + g)


def _rot_about(m, axis_pt, axis, deg):
    from duet.scout.topo_prep import rot_to
    a = np.radians(deg); k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
    M = np.zeros((3, 4)); M[:, :3] = R; M[:, 3] = np.asarray(axis_pt) - R @ np.asarray(axis_pt)
    return m.transform(M)


def _skin(orig, D, name, g=SKIN):
    t = D.solids[name]
    gb = grow_box_mesh(t, g)
    if gb is None:                     # not a box (the SG90 with its tabs, pass 5): its hull grown, against the part's own material
        gb = _hull_grow(to_man(t), g)
    s = orig ^ gb
    return None if s.is_empty() or s.volume() < 1.0 else s


def _case_pick(per, k):
    from duet.scout.topo_prep import pick_cases          # pass 8: the landing share as the nodes' pick
    return pick_cases(per, k)


def setup(key, name, DS, D, p, cases, keepout, Setup):
    from duet.lib import geom as G
    from duet.scout import domes_geo as DG2
    orig = to_man(D.solids[name])
    if key == "core" and CORE_V2:
        return core_setup(DS, D, p, cases, keepout, Setup)
    if key == "core":                                  # v1 (kept for the record: failed at h 3.0, see core_setup)
        S = Setup("core", "core", print_down=[0, 0, -1.0])
        socks = {}
        core_nodes = [n for n, v in D.nodes.items() if v["body"] == "core"] + ["R0"]
        for n in core_nodes:
            c = D.nodes[n]["p"]
            for k, u, sec in D.dirs_at(n, printed=False):
                m = D.members[k]; other = m["b"] if m["a"] == n else m["a"]
                st = D.stops.get((k, n), 4.0)
                socks[(n, other)] = S.collar(f"sock {n}-{other}", c, u, st, sec["depth"], sec["bore"], sec["wall"],
                                             SMALL_BORE if sec["d_out"] < 3.3 else sec["bore"])
        # R0's dome seat, the dome and its slide-on path
        if DS.capped("R0"):
            g = D.extra["domes"]["R0"]; u = DS.cap_dir("R0", D.nodes["R0"]["p"]); c = D.nodes["R0"]["p"]
            T4 = np.eye(4); T4[:3, :3] = G._rot_z_to(u); T4[:3, 3] = c - u * g.get("sink", 0.0)
            root = "sphere" if "R0" in (D.extra.get("seat_sphere_root") or []) else "cone"
            seat = DG2.seat(g["th"], p["R_S"], root=root).transform(T4[:3, :])
            S.drawn.append(seat); S.region("seat R0", seat)
            dome = to_man(D.solids["dome R0"])
            S.keep += [dome, U([dome, dome.translate((u * 40.0).tolist())]).hull() - G.sphere(c, 4.0)]
        # contact skins on every bought part the core holds, and their loads
        held = {}
        for nm, mass in (("FC MicoAir743 AIO", 10.0), ("Radxa Zero 3W", 10.0), ("UBEC 5 V", 15.0), ("XR2 receiver", 1.0),
                         ("battery 4S 1500", 180.0), ("XT60E1-M (drone side)", 6.0), ("XT60E1-M pins and cups", 2.0),
                         ("light switch", 2.0), ("flow MTF-02P", 1.5)):
            if nm not in D.solids:
                continue
            g_ = 4.0 if nm.startswith("battery") else SKIN
            s = _skin(orig, D, nm, g_)
            if s is None:
                S.notes.append(f"{nm}: no core face within {g_} mm (held elsewhere)")
                continue
            S.drawn.append(s); held[nm] = (S.region(f"held {nm}", s), mass)
        # FC posts (M3) and the XT60 plate's two M2.5
        z1, z0 = p["CORE"]["z1"], p["CORE"]["z0"]
        for sx in (1, -1):
            for sy in (1, -1):
                q = [sx * 12.75, sy * 12.75]
                S.drawn.append(G.cyl([q[0], q[1], z1 - 2], [q[0], q[1], z1 + 2], 4.0))
                S.bores.append(G.cyl([q[0], q[1], z1 - 3], [q[0], q[1], z1 + 4], 1.6))
                S.keep.append(G.cyl([q[0], q[1], z1 - 14], [q[0], q[1], z1 - 2.0], 3.0))   # the screw's tip and a nut below
        if DS.STRAP:
            St = p["STRAP"]; xt = St["xt"]
            for sy in (1, -1):
                S.drawn.append(G.cyl([xt, sy * 10.25, z0 - 2.5], [xt, sy * 10.25, z0 + 0.5], 1.1 + SKIN))
                S.bores.append(G.cyl([xt, sy * 10.25, z0 - 3.5], [xt, sy * 10.25, z0 + 1.5], 1.1))
                S.keep.append(G.cyl([xt, sy * 10.25, z0 - 40], [xt, sy * 10.25, z0 - 2.5], 2.6))   # the screwdriver from below
            S.keep.append(box([xt - 4.3, -8.0, z0 - 3.5], [xt + 4.3, 8.0, z0 + 1.5]))
            PK = p["PACK"]; xs, L, W, zt = PK["x"], PK["L"], PK["W"], PK["ztop"]
            X0, X1 = xs - L / 2, xs + L / 2; zbar = zt + St["strip"] + St["bar_t"]; zb = zt - PK["H"]
            ry = St["rib_y"][0] - 0.2
            S.keep.append(box([X0 - 4.0, -ry, zbar], [X1 + 4.0, ry, z0 - 0.01]))               # the strap's channel over the bars
            for xe, sgn in ((X0, -1), (X1, 1)):
                S.keep.append(box([min(xe, xe + sgn * 4.6), -11.0, zb - 6.0], [max(xe, xe + sgn * 4.6), 11.0, zbar + 0.5]))   # its end runs
        # room: the core's box grown, and a tube along each R0 bar
        room = [_bb(orig, ROOM_GROW) - box([-1e3, -1e3, D.nodes["R0"]["p"][2] - 200], [1e3, 1e3, p["CORE"]["z1"] + 12.0])
                if False else None]
        cb = np.asarray(orig.bounding_box(), float)
        zcap = p["CORE"]["z1"] + 12.0
        room = [box(cb[:3] - ROOM_GROW, [cb[3] + ROOM_GROW, cb[4] + ROOM_GROW, min(cb[5] + ROOM_GROW, zcap)])]
        for t in ("CR0", "CR2"):
            room.append(G.hull([G.sphere(D.nodes["R0"]["p"], 9.0), G.sphere(D.nodes[t]["p"], 9.0)]))
        room.append(U([d_ for d_ in S.drawn]).hull() ^ box(cb[:3] - 50, cb[3:] + 50) if False else G.sphere(D.nodes["R0"]["p"], 16.0))
        S.env = U(room + S.drawn)
        S.keep.append(keepout)
        for s in socks.values():
            S.keep.append(s["mouth"] - U([G.cyl(q["c"] + q["u"] * max(q["stop"] - 2.0, 0), q["c"] + q["u"] * (q["stop"] + q["depth"]), q["ro"] + 0.3)
                                          for q in socks.values() if q is not s]))
        # loads: every socket's member end (core nodes and R0), the held masses at their skins, the part's own weight (accel)
        per = []
        for cs in cases:
            pieces = []; score = 0.0
            for (n, other), s in socks.items():
                fm = cs["nodes"].get(n, {}).get(other)
                if fm is None:
                    continue
                pieces += S.socket_load(s, fm[0], fm[1]); score += np.linalg.norm(fm[0])
            for nm, (rg, mass) in held.items():
                pieces.append((rg, mass * G_ACC * cs["g"] * cs["d"]))
            per.append((cs, pieces, score))
        # the support: the socket with the largest load over the kept cases
        kept = _case_pick(per, CASES_PER_PART)
        tot = {}
        for cs, pcs, _ in kept:
            for rg, F in pcs:
                if rg.startswith("sock") and ":" not in rg:
                    tot[rg] = tot.get(rg, 0.0) + float(np.linalg.norm(F))
        S.support = max(tot, key=tot.get)
        S.notes.append(f"support {S.support} (largest summed socket load over the kept cases)")
        for cs, pcs, score in kept:
            S.cases.append(dict(name=cs["name"][:90], cls="crash" if cs["kind"] in ("crash", "corner", "landing", "slap") else "misuse", support="default",
                                pieces=[(rg, F) for rg, F in pcs if not (rg == S.support or rg.startswith(S.support + ":"))],
                                accel=(cs["d"] * cs["g"]).tolist(), score=round(score, 1)))
        return S

    import duet.scout.topo_prep as TP
    if key in ("head", "cradle") and TP.V5:
        return head_v2(key, D, p, cases, keepout, Setup, orig)
    H, CAM = p["HEAD"], p["CAM"]
    cx0, cx1, zc = CAM["x1"] - CAM["L"], CAM["x1"], CAM["zc"]
    tx, xr = H["tilt_x"], H["xr"]
    tilt_pt, tilt_ax = [tx, 0.0, zc], [0, 1.0, 0]
    cam = to_man(D.solids["camera Arducam 12MP (metal case)"])
    m_cam, m_servo = 45.0, 10.0
    m_cradle = float(next(r["mass_g"] for r in D.parts if r["name"] == "camera cradle"))
    if key == "head":
        S = Setup("head", "head frame", print_down=[0, 0, -1.0])
        socks = {}
        for n, other in (("HB", "CH"), ("HL", "CB0"), ("HR", "CB3")):
            c = D.nodes[n]["p"]; o = D.nodes[other]["p"]; u = (o - c) / np.linalg.norm(o - c)
            k = next(i for i, m in enumerate(D.members) if {m["a"], m["b"]} == {n, other})
            sec = __import__("duet.lib.design", fromlist=["SECTIONS"]).SECTIONS[D.members[k]["section"]]
            socks[n] = S.collar(f"sock {n}", c, u, 0.0, sec["depth"], sec["bore"], sec["wall"],
                                SMALL_BORE if sec["d_out"] < 3.3 else sec["bore"], floor=1.5)
            socks[n]["other"] = other
        saddle = box([max(xr, tx - 14.0), -11.4, zc - 22.0 - SKIN], [tx + 4.0, 11.4, zc - 22.0])
        S.drawn.append(saddle); S.region("saddle", saddle)
        boss = G.cyl([tx, -23.0, zc], [tx, -20.6, zc], 1.1 + SKIN)
        S.drawn.append(boss); S.region("pivot", boss)
        S.bores.append(G.cyl([tx, -24.0, zc], [tx, -19.0, zc], 1.1))
        S.keep.append(G.cyl([tx, -23.0, zc], [tx, -70.0, zc], 2.6))                           # the pin goes in from the right
        crad = to_man(D.solids["camera cradle"]); servo = to_man(D.solids["tilt servo SG90"])
        S.keep += [_rot_about(U([crad, cam]), tilt_pt, tilt_ax, a) for a in (-25, -12.5, 12.5, 25)]   # the cradle's nod
        S.keep += [servo.translate([0, 0, 0.0])]
        S.env = _bb(orig, ROOM_GROW) + U(S.drawn)
        S.keep.append(keepout)
        for s in socks.values():
            S.keep.append(s["mouth"] - U([G.cyl(q["c"] + q["u"] * -1.5, q["c"] + q["u"] * q["depth"], q["ro"] + 0.3) for q in socks.values() if q is not s]))
        S.support = "sock HB"
        per = []
        for cs in cases:
            pieces = []; score = 0.0
            for n, s in socks.items():
                fm = cs["nodes"].get(n, {}).get(s["other"])
                if fm is None:
                    continue
                score += np.linalg.norm(fm[0])
                if n != "HB":
                    pieces += S.socket_load(s, fm[0], fm[1])
            a = G_ACC * cs["g"] * cs["d"]
            pieces.append(("saddle", (m_servo + 0.5 * (m_cam + m_cradle)) * a))
            pieces.append(("pivot", 0.5 * (m_cam + m_cradle) * a))
            per.append((cs, pieces, score))
        for cs, pcs, score in _case_pick(per, CASES_PER_PART):
            S.cases.append(dict(name=cs["name"][:90], cls="crash" if cs["kind"] in ("crash", "corner", "landing", "slap") else "misuse", support="default",
                                pieces=pcs, accel=(cs["d"] * cs["g"]).tolist(), score=round(score, 1)))
        S.notes.append("held at the boom socket; the truss rods' ends, the servo (with half the camera and cradle) on the saddle, the "
                       "other half on the pivot boss")
        return S

    if key == "cradle":
        S = Setup("cradle", "camera cradle", print_down=[-1.0, 0, 0])
        sk = _skin(orig, D, "camera Arducam 12MP (metal case)", SKIN)
        S.drawn.append(sk); S.region("camera", sk)
        horn = G.cyl([tx, 18.6, zc], [tx, 20.6, zc], 6.0)
        pivot = G.cyl([tx, -20.6, zc], [tx, -18.6, zc], 1.1 + SKIN)
        S.drawn += [horn, pivot]
        S.region("hold", U([horn, pivot]))
        S.bores.append(G.cyl([tx, -21.0, zc], [tx, -18.0, zc], 1.1))
        S.bores.append(G.cyl([tx, 18.0, zc], [tx, 21.0, zc], 1.0))                            # the horn's centre screw
        S.keep.append(G.cyl([tx, 20.6, zc], [tx, 60.0, zc], 2.6))                              # its driver from the left
        S.keep.append(G.cyl([tx, -18.6, zc], [tx, -70.0, zc], 2.6))                            # the pin from the right
        head = to_man(D.solids["head frame"]); servo = to_man(D.solids["tilt servo SG90"])
        S.keep += [_rot_about(head, tilt_pt, tilt_ax, a) for a in (-25, -12.5, 0, 12.5, 25)]   # the head frame seen from the nodding cradle
        S.keep += [_rot_about(servo, tilt_pt, tilt_ax, a) for a in (-25, 0, 25)]
        S.env = _bb(orig, ROOM_GROW) + U(S.drawn)
        S.keep.append(keepout)
        S.support = "hold"
        lever = (0.5 * (cx0 + cx1) - tx)
        for d, nm in (([1, 0, 0], "+x"), ([-1, 0, 0], "-x"), ([0, 1, 0], "+y"), ([0, -1, 0], "-y"), ([0, 0, 1], "+z"), ([0, 0, -1], "-z")):
            d = np.asarray(d, float)
            S.cases.append(dict(name=f"crash 35 g {nm}: the camera on the cradle", cls="crash", support="default",
                                pieces=[("camera", m_cam * G_ACC * 35.0 * d)], accel=(35.0 * d).tolist(), score=0))
        S.cases.append(dict(name="nod hard stop: SG90 stall 0.18 Nm into the stop + 6 g", cls="misuse", support="default",
                            pieces=[("camera", [0, 0, 180.0 / lever + m_cam * G_ACC * 6.0])], accel=[0, 0, 6.0], score=0))
        S.notes.append("held at the servo horn and the pivot pin; the camera's inertia on its contact skins")
        return S
    raise KeyError(key)


# ---------------------------------------------------------------------------------------------------------- the core, v2
# 3 Dec (core v1 failed at h 3.0: the room was the core's whole bounding box with its lugs, 825 cm3, and the drawn interfaces were
# 20 small bodies, every 2 mm contact skin under a cell, so the beta-16 field read 81 bodies with 80 drawn ones off the main body).
# v2, read from design.py so the mounts pass (new UBEC / XR2 / XT60 clamp / heatsink / LED pockets) changes it by itself:
#   drawn   each core node as design.py builds it (D.node_solids: hub + collars, one body each), the FC's four M3 posts, the XT60
#           plate's M2.5 bosses, and per bought part the core holds (every non-printed part whose solid comes within GRAB of the
#           core) its contact patches thickened by THICK all round (a Minkowski sum with a small ball), so no interface is under a cell
#   room    the core's own box grown ROOM_GROW, plus the drawn core outside that box (lugs, the flow shelf, the tray, the roof hub
#           and its bars) cube by cube (CORE_CHUNK), each cube's piece hulled and grown ROOM_GROW, never one hull of the whole
#   loads   one region per node (its sockets' bore linings together) with the node's summed rod-end forces, and one per held part
#           with its mass x the case's acceleration: ~25 regions (v1: 67); rod end moments left out (DEFAULT: 3 mm rods in epoxied
#           sockets, the frame model's end moments are small beside the axial forces)
#   support the node with the largest summed load over the kept cases
CORE_V2 = True
SOCKET_MOMENTS = False    # pass 3 (--pass3): each core socket's end moment as a couple (the arm sockets fail in end moment, P3-CS3)
FORCE_DOWN = False        # pass 3: the straight-down hit on the eight floor domes always a core case
CORE_GRAB = 0.6       # a bought part within this of the core is held by it (the patch is the core's material this close to it)
CORE_GRAB_PACK = 1.6  # the pack: its 1 mm anti-slip strip lies between it and the tray's ceiling bars
CORE_CHUNK = 15.0     # the room outside the core's box: each 15 mm cube of the drawn core there, hulled and grown (a hull of the whole
                      # tray and lugs read 316 cm3, 3 Dec)
CORE_THICK = 2.0      # each contact patch grown by this all round (pass 2, 3 Dec: 1.25 left drawn patch walls of 0.7 to 1.5 the gate failed, core pass 1 b)
CORE_THICK_V4 = 2.8   # pass 4: the 2.0 wall rule as solid_check reads it at erode 1.0 (pass 3's audit: drawn walls of 1.0 to 1.1 after cuts)
CORE_THICK_V6 = 2.2   # pass 6 (step 23 core: at 2.8 all round the held patches and collars were 100 % of the drawn core, gen 0 at
                      # equal mass, ref 82 cm3 = +36 %). A patch is the core's CORE_GRAB layer on the part's face grown this all round,
                      # less the 0.2 clearance: 0.6 + 2.2 - 0.2 = WALL_MIN 2.6 off the face (1.2 left 1.6 plates the smoke's gate failed)
CORE_ROOM_V4 = 6.0    # pass 4: the room round the drawn core outside its box, and round each socketed node (was ROOM_GROW 3)
CORE_PART_SKIP = ("carbon", "head ", "dome ", "motor ", "prop ", "camera ", "tilt servo", "screws", "hook-and-loop", "anti-slip")


def head_v2(key, D, p, cases, keepout, Setup, orig):
    """pass 5 (3 Dec): the head frame and the camera cradle as design.py draws them now (duet/scout/mounts.py head(): the SG90 on
    a floor between two ear bosses, the cradle on the servo's horn (+y arm) and an M3 idler turning in the frame's journal (-y)).
    Passes 1 to 4 set both parts up from the first head (a saddle and an M2 pin cheek at y -23..-20.6 that the frame no longer has:
    the pin's boss sat 1.2 mm off the room, so every head run left it a loose body and failed the gate).
      head    drawn: the three sockets (collars, WALL_MIN), the frame's skin on the SG90 (its floor and ear-boss faces), each ear
              pilot's boss (WALL_MIN round the slotted pilot over its depth, inside the drawn frame), the journal's ring (WALL_MIN
              round the 3.3 bore through the journal wall); loads: the frame's rod-end forces at HL / HR, the servo with half the
              camera and cradle on its skin, the other half on the journal; support HB (the boom). Kept out: the SG90, the cradle,
              camera and horn swept through the nod (-20 .. +45 deg, every 5), the ear screws' heads and drivers, the idler screw.
      cradle  drawn: the camera's contact skin with each rail WALL_MIN thick outward from the case (design.py: 2.0), the +y arm's
              paddle on the horn (channel and the two M1.6 holes, as drawn), the -y arm's idler boss (WALL_MIN round the M3 tap,
              arm face to boss end); support: horn paddle and idler boss (the tilt axis); loads: the camera's 45 g at 35 g in six
              directions and the SG90 stall (0.18 Nm) at the hard stop with 6 g. Kept out: the camera, the head frame and the SG90
              seen from the nodding cradle (-20 .. +45), the horn, every screw's head and driver (the horn's centre screw through
              the arm too)"""
    from duet.lib import geom as G
    from duet.scout import mounts as MT
    import duet.scout.topo_prep as TP
    W = TP.WALL_MIN
    H, CAM = p["HEAD"], p["CAM"]
    cx0, cx1, zc = CAM["x1"] - CAM["L"], CAM["x1"], CAM["zc"]
    tx, xr = H["tilt_x"], H["xr"]
    t = np.array([tx, 0.0, zc]); ty = [0, 1.0, 0]
    SG, SO, YS, YB, CLR = MT.SG, MT.SO, MT.YS, MT.YB, MT.CLR
    rho = {r["name"]: float(r.get("mass_g") or 0.0) for r in D.parts}
    m_cam = rho.get("camera Arducam 12MP (metal case)", 45.0)
    m_servo = rho.get("tilt servo SG90", 9.0)
    m_cradle, m_horn = rho.get("camera cradle", 8.0), rho.get("SG90 horn (E)", 0.4)
    cam = to_man(D.solids["camera Arducam 12MP (metal case)"])
    servo = to_man(D.solids["tilt servo SG90"])
    hn = to_man(D.solids["SG90 horn (E)"]) if "SG90 horn (E)" in D.solids else None
    nod = [float(a) for a in np.arange(MT.NOD[0], MT.NOD[1] + 1e-6, 5.0)]

    def turned(m, deg):                                  # mounts.nod_sweep's sign: + nose up
        return _rot_about(m, t, ty, -deg)
    if key == "head":
        S = Setup("head", "head frame", print_down=[0, 0, -1.0])
        socks = {}
        for n, other in (("HB", "CH"), ("HL", "CB0"), ("HR", "CB3")):
            c = D.nodes[n]["p"]; o = D.nodes[other]["p"]; u = (o - c) / np.linalg.norm(o - c)
            k = next(i for i, m in enumerate(D.members) if {m["a"], m["b"]} == {n, other})
            sec = __import__("duet.lib.design", fromlist=["SECTIONS"]).SECTIONS[D.members[k]["section"]]
            socks[n] = S.collar(f"sock {n}", c, u, 0.0, sec["depth"], sec["bore"], sec["wall"],
                                SMALL_BORE if sec["d_out"] < 3.3 else sec["bore"], floor=1.5)
            socks[n]["other"] = other
        sk = _skin(orig, D, "tilt servo SG90", SKIN)
        S.drawn.append(sk); S.region("servo", sk)
        x0b = SG["x"]; ye = YS - SG["tab_y"][1] - CLR
        hl = SG["zc"] - SG["holes"] / 2; hu = SG["zc"] + SG["holes"] / 2
        for h_ in (hl, hu):                               # the ear pilots: 1.6 slotted +-0.5 along z, 10 deep along -y
            boss = orig ^ G.hull([G.cyl([tx, ye + 0.5, zc + h_ + d_], [tx, ye - 10.5, zc + h_ + d_], 0.8 + W) for d_ in (-0.5, 0.5)])
            S.drawn.append(boss)
            S.bores.append(G.hull([G.cyl([tx, ye + 0.5, zc + h_ + d_], [tx, ye - 10.0, zc + h_ + d_], 0.8) for d_ in (-0.5, 0.5)]))
        yj0, yj1 = -13.4, YB - CLR
        ring = orig ^ G.cyl([tx, yj0 - 0.5, zc], [tx, yj1 + 0.5, zc], 1.65 + W + 0.4)
        S.drawn.append(ring)
        S.bores.append(G.cyl([tx, yj0 - 1.0, zc], [tx, yj1 + 1.0, zc], 1.65))
        S.region("journal", G.cyl([tx, yj0 - 0.5, zc], [tx, yj1 + 0.5, zc], 1.65 + 1.0))
        moving = U([cam, to_man(D.solids["camera cradle"])] + ([hn] if hn is not None else []))
        S.keep += [turned(moving, a) for a in nod]
        S.keep.append(servo)
        S.keep.append(G.cyl([tx, yj1 + 0.5, zc], [tx, -SO - 30.0, zc], 3.0) - orig)    # the idler screw's way (it turns in the journal)
        S.env = _bb(orig, ROOM_GROW) + U(S.drawn)
        S.keep.append(keepout)
        for s in socks.values():
            S.keep.append(s["mouth"] - U([G.cyl(q["c"] + q["u"] * -1.5, q["c"] + q["u"] * q["depth"], q["ro"] + 0.3) for q in socks.values() if q is not s]))
        S.support = "sock HB"
        per = []
        half = 0.5 * (m_cam + m_cradle + m_horn)
        for cs in cases:
            pieces = []; score = 0.0
            for n, s in socks.items():
                fm = cs["nodes"].get(n, {}).get(s["other"])
                if fm is None:
                    continue
                score += np.linalg.norm(fm[0])
                if n != "HB":
                    pieces += S.socket_load(s, fm[0], fm[1])
            a = G_ACC * cs["g"] * np.asarray(cs["d"], float)
            pieces.append(("servo", (m_servo + half) * a))
            pieces.append(("journal", half * a))
            per.append((cs, pieces, score))
        for cs, pcs, score in _case_pick(per, CASES_PER_PART):
            S.cases.append(dict(name=cs["name"][:90], cls="crash" if cs["kind"] in ("crash", "corner", "landing", "slap") else "misuse", support="default",
                                pieces=pcs, accel=(np.asarray(cs["d"]) * cs["g"]).tolist(), score=round(score, 1)))
        S.notes.append("head v2 (mounts.head): held at the boom socket; the truss rods' ends at HL / HR, the SG90 with half the camera, "
                       "cradle and horn on its skin (floor, ear bosses), the other half on the idler's journal; the cradle, camera and "
                       f"horn swept through the nod {MT.NOD} kept out")
        return S
    # the cradle
    S = Setup("cradle", "camera cradle", print_down=[0, -1.0, 0])
    yi, zr = SO - 2.0, 7.0
    sk = _skin(orig, D, "camera Arducam 12MP (metal case)", SKIN)
    rails = [box([cx0 - 1.0, sy * yi if sy > 0 else -(yi + W), zc - zr], [cx0 + 16.0, yi + W if sy > 0 else -yi, zc + zr]) for sy in (1, -1)]
    cam_sk = U([sk] + rails) - cam
    S.drawn.append(cam_sk); S.region("camera", cam_sk)
    paddle = orig ^ box([tx - 6.5, SO - MT.ARM_P, zc - MT.HORN["arm_r"] - 2.5], [tx + 6.5, SO, zc + 6.0])
    boss = orig ^ G.cyl([tx, -SO, zc], [tx, -13.9, zc], 1.3 + W + 0.6)
    S.drawn += [paddle, boss]
    a_ = SO - MT.ARM_P + MT.CH
    hb = G.box([tx - MT.CHW / 2 - 1.0, SO - MT.ARM_P - 0.5, zc - MT.HORN["arm_r"] - 1.6], [tx + MT.CHW / 2 + 1.0, a_ + 1.0, zc + 1.0])
    ib = G.cyl([tx, -SO, zc], [tx, -13.9, zc], 1.3 + 1.0)
    if TP.V6:
        # pass 6 (cradle pass 5 smoke: three bodies, each arm held on its own support, so nothing joined the two arms): held at the
        # horn paddle only; the idler boss bears its share of every load (half, reversed: its reaction), so the load from the idler
        # side crosses the cradle to the horn
        S.region("hold", hb ^ paddle)
        S.region("idler", ib ^ boss)
    else:
        S.region("hold", U([hb, ib]) ^ U([paddle, boss]))
    S.bores += [G.cyl([tx, -SO - 1.0, zc], [tx, -13.0, zc], 1.3),                              # the M3 tap
                G.cyl([tx, a_ - 0.1, zc], [tx, SO + 1.0, zc], 2.3)]                            # the horn centre screw's way through the arm
    S.keep.append(G.cyl([tx, SO, zc], [tx, SO + 30.0, zc], 2.3))                                # ... and its driver from +y
    S.keep.append(cam)
    frame = to_man(D.solids["head frame"])
    S.keep += [turned(frame, -a) for a in nod] + [turned(servo, -a) for a in nod[::2]]          # the frame seen from the nodding cradle
    if hn is not None:
        S.keep.append(hn - U([paddle]))
    S.env = _bb(orig, ROOM_GROW) + U(S.drawn)
    S.keep.append(keepout)
    S.support = "hold"
    lever = 0.5 * (cx0 + cx1) - tx
    for d, nm in (([1, 0, 0], "+x"), ([-1, 0, 0], "-x"), ([0, 1, 0], "+y"), ([0, -1, 0], "-y"), ([0, 0, 1], "+z"), ([0, 0, -1], "-z")):
        d = np.asarray(d, float)
        S.cases.append(dict(name=f"crash 35 g {nm}: the camera on the cradle", cls="crash", support="default",
                            pieces=[("camera", m_cam * G_ACC * 35.0 * d)], accel=(35.0 * d).tolist(), score=0))
    S.cases.append(dict(name="nod hard stop: SG90 stall 0.18 Nm into the stop + 6 g", cls="misuse", support="default",
                        pieces=[("camera", [0, 0, 180.0 / lever + m_cam * G_ACC * 6.0])], accel=[0, 0, 6.0], score=0))
    if TP.V6:
        for c in S.cases:
            c["pieces"] = c["pieces"] + [("idler", (-0.5 * np.asarray(F, float)).tolist()) for nm_, F in c["pieces"] if nm_ == "camera"]
        S.notes.append("pass 6: held at the horn paddle alone; the idler boss bears half of each load reversed (its reaction), so the "
                       "two arms are joined by a load path")
    S.notes.append(f"cradle v2 (mounts.head): held at the horn paddle and the idler boss (the tilt axis); the camera's inertia on its skin, "
                   f"its rails {W} thick outward (design.py 2.0); the head frame and SG90 seen through the nod {MT.NOD} kept out")
    return S


def _ball(r):
    return mf.Manifold.sphere(r, 8)


def _hull_grow(m, g):
    return m.hull().minkowski_sum(_ball(g))


def core_setup(DS, D, p, cases, keepout, Setup):
    from duet.lib import geom as G
    from duet.scout.topo_prep import CASES_PER_PART, ROOM_GROW
    orig = to_man(D.solids["core"])
    S = Setup("core", "core", print_down=[0, 0, -1.0])
    C = p["CORE"]; x0, x1 = DS.core_x0(p), C["x1"]; cy, z0, z1 = C["y"], C["z0"], C["z1"]
    core_box = box([x0, -cy, z0], [x1, cy, z1])
    # nodes
    merged = [n for n, _ in (p.get("CORE_MERGE") or ())]
    core_nodes = [n for n, v in D.nodes.items() if v["body"] == "core" and D.dirs_at(n, printed=False)] + merged
    node_reg, socks, sock_geo = {}, {}, {}
    import duet.scout.topo_prep as TP
    v4 = TP.V4
    for n in core_nodes:
        c = D.nodes[n]["p"]
        if not v4 or DS.capped(n):            # pass 4: a capped node (R0, its dome seat) as built; every other one its collars only
            S.drawn.append(to_man(D.node_solids[n]))
        lin = []
        for k, u, sec in D.dirs_at(n, printed=False):
            m = D.members[k]; other = m["b"] if m["a"] == n else m["a"]
            st = D.stops.get((k, n), 4.0)
            bc = SMALL_BORE if sec["d_out"] < 3.3 else sec["bore"]
            if v4 and not DS.capped(n):
                S.collar(f"col {n}-{other}", c, u, st, sec["depth"], sec["bore"], sec["wall"], bc)
            S.bores.append(G.cyl(c + u * st, c + u * (st + sec["depth"] + 60.0), bc / 2, seg=32))
            lin.append(G.cyl(c + u * (st - 0.6), c + u * (st + sec["depth"]), bc / 2 + 1.0, seg=32))
            socks[(n, other)] = n
            mouth = c + u * (st + sec["depth"])
            if SOCKET_MOMENTS:                          # pass 3: the rod's end moment as a couple across the mouth and floor thirds
                L3 = sec["depth"] / 3.0; rl = bc / 2 + 1.0
                S.region(f"sock {n}-{other}:mouth", G.cyl(mouth - u * L3, mouth, rl, seg=32))
                S.region(f"sock {n}-{other}:floor", G.cyl(c + u * (st - 0.6), c + u * (st + L3), rl, seg=32))
                sock_geo[(n, other)] = (u, sec["depth"])
            S.keep.append(G.cyl(mouth + u * 0.01, mouth + u * 40.0, bc / 2 + sec["wall"] + 2.0, seg=32))
        node_reg[n] = S.region(f"node {n}", U(lin))
    if DS.capped("R0") and "R0" in core_nodes:
        g = D.extra["domes"]["R0"]; u = DS.cap_dir("R0", D.nodes["R0"]["p"]); c = D.nodes["R0"]["p"]
        dome = to_man(D.solids["dome R0"])
        S.keep += [dome, U([dome, dome.translate((u * 40.0).tolist())]).hull() - G.sphere(c, 4.0)]
    # design.py's interfaces on the core (the mounts pass: posts, inserts, pockets); without them the FC posts as drawn before
    from duet.scout.topo_prep import add_interfaces
    n_itf = add_interfaces(S, D, orig)
    for sx in (1, -1) if not n_itf else ():
        for sy in (1, -1):
            q = [sx * 12.75, sy * 12.75]
            S.drawn.append(G.cyl([q[0], q[1], z1 - 2], [q[0], q[1], z1 + 2], 4.0))
            S.bores.append(G.cyl([q[0], q[1], z1 - 3], [q[0], q[1], z1 + 4], 1.6))
            S.keep.append(G.cyl([q[0], q[1], z1 - 14], [q[0], q[1], z1 - 2.0], 3.0))
    if DS.STRAP:
        St = p["STRAP"]; xt = St["xt"]
        for sy in (1, -1):
            S.drawn.append(G.cyl([xt, sy * 10.25, z0 - 2.5], [xt, sy * 10.25, z0 + 0.5], 1.1 + 2.5))
            S.bores.append(G.cyl([xt, sy * 10.25, z0 - 3.5], [xt, sy * 10.25, z0 + 1.5], 1.1))
            S.keep.append(G.cyl([xt, sy * 10.25, z0 - 40], [xt, sy * 10.25, z0 - 2.5], 2.6))
        S.keep.append(box([xt - 4.3, -8.0, z0 - 3.5], [xt + 4.3, 8.0, z0 + 1.5]))
        PK = p["PACK"]; xs, L, zt = PK["x"], PK["L"], PK["ztop"]
        X0, X1 = xs - L / 2, xs + L / 2; zbar = zt + St["strip"] + St["bar_t"]; zb = zt - PK["H"]
        ry = St["rib_y"][0] - 0.2
        S.keep.append(box([X0 - 4.0, -ry, zbar], [X1 + 4.0, ry, z0 - 0.01]))
        for xe, sgn in ((X0, -1), (X1, 1)):
            S.keep.append(box([min(xe, xe + sgn * 4.6), -11.0, zb - 6.0], [max(xe, xe + sgn * 4.6), 11.0, zbar + 0.5]))
    # held parts: every bought part within CORE_GRAB of the core (read from design.py's rows)
    held = {}
    for row in D.parts:
        nm = row["name"]
        if row.get("printed") or nm not in D.solids or nm.lower().startswith(CORE_PART_SKIP) or not (row.get("mass_g") or 0) > 0.3:
            continue
        pm = to_man(D.solids[nm])
        grab = CORE_GRAB_PACK if nm.startswith("battery") else CORE_GRAB
        gb = grow_box_mesh(D.solids[nm], grab)
        gb = gb if gb is not None else _hull_grow(pm, grab)
        patch = orig ^ gb
        if patch.is_empty() or patch.volume() < 2.0:
            continue
        pieces = [q for q in patch.decompose() if q.volume() > 5.0]
        if not pieces:
            continue
        ct = CORE_THICK_V6 if TP.V6 else CORE_THICK_V4 if v4 else CORE_THICK
        thick = U([q.minkowski_sum(_ball(ct)) for q in pieces]) ^ gb.minkowski_sum(_ball(ct))
        clear = grow_box_mesh(D.solids[nm], 0.2)
        clear = clear if clear is not None else _hull_grow(pm, 0.2)
        thick = thick - clear
        if thick.is_empty():
            continue
        S.drawn.append(thick)
        S.keep.append(clear)
        held[nm] = (S.region(f"held {nm}", thick), float(row["mass_g"]))
        S.notes.append(f"held {nm}: {len(pieces)} patch(es), {thick.volume():.0f} mm3 drawn, {row['mass_g']} g")
    # room: the core's box grown, and each drawn-core piece outside it as its hull grown
    room = [box([x0 - ROOM_GROW, -cy - ROOM_GROW, z0 - ROOM_GROW], [x1 + ROOM_GROW, cy + ROOM_GROW, z1 + ROOM_GROW])]
    out = orig - box([x0 - 0.5, -cy - 0.5, z0 - 0.5], [x1 + 0.5, cy + 0.5, z1 + 0.5])
    bo = np.asarray(out.bounding_box(), float)
    for xa in np.arange(bo[0], bo[3], CORE_CHUNK):
        for ya in np.arange(bo[1], bo[4], CORE_CHUNK):
            for za in np.arange(bo[2], bo[5], CORE_CHUNK):
                q = out ^ box([xa, ya, za], [xa + CORE_CHUNK, ya + CORE_CHUNK, za + CORE_CHUNK])
                if not q.is_empty() and q.volume() > 0.5:
                    room.append(_hull_grow(q, CORE_ROOM_V4 if v4 else ROOM_GROW))
    if v4:
        # pass 4 (core pass 3 split at the arm sockets on necks under 3 mm: 3 mm of room round 13 deep sockets): each socketed node's
        # collars hulled with a ball at the node (reach + CORE_ROOM_V4) and with the core box face nearest it, so every socket has a
        # thick root into the body; the room is held inside the drawn core's own x extent + 1 (the 180 bed)
        cbx = np.asarray(orig.bounding_box(), float)
        for n in core_nodes:
            c = np.asarray(D.nodes[n]["p"], float)
            near = np.clip(c, [x0, -cy, z0], [x1, cy, z1])
            room.append(G.hull([G.sphere(c, 7.0 + CORE_ROOM_V4), G.sphere(near, 7.0 + CORE_ROOM_V4)]))
        if TP.V6:
            # pass 6 (core pass 4 smoke: four interface posts left as loose bodies): every drawn body with room round it, its hull
            # grown CORE_ROOM_V4 (keep-outs still win), so the engine can reach each one
            for d_ in S.drawn:
                for q in d_.decompose():
                    if q.volume() > 1.0:
                        room.append(_hull_grow(q, CORE_ROOM_V4))
        room = [U(room) ^ box([cbx[0] - 1.0, -1e3, -1e3], [cbx[3] + 1.0, 1e3, 1e3])]
        if TP.V5:
            # pass 5 (core pass 4 smoke 180.3 long, the envelope 185): the thickened held patches and the collars stood up to 2.0
            # past the drawn core's own ends; the drawn and the room both held inside its x extent (177.6), so the print fits 180
            xs = box([cbx[0], -1e3, -1e3], [cbx[3], 1e3, 1e3])
            S.drawn = [d_ ^ xs for d_ in S.drawn]
            S.drawn = [d_ for d_ in S.drawn if not d_.is_empty()]
            room = [room[0] ^ xs]
            S.notes.append(f"drawn and room held inside the core's own x extent {cbx[0]:.1f} .. {cbx[3]:.1f} (the 180 bed)")
    S.env = U(room + S.drawn)
    S.keep.append(keepout)
    # loads
    core_set = set(core_nodes)
    per = []
    for cs in cases:
        pieces, score = [], 0.0
        for n in core_nodes:
            F = np.zeros(3)
            for other, fm in (cs["nodes"].get(n) or {}).items():
                if (n, other) in socks or (other not in core_set and D.nodes.get(other, {}).get("body") != "core"):
                    F += np.asarray(fm[0], float)       # (a printed member out of the core, the rear foot's strut, bears there too)
                if (n, other) in sock_geo:
                    u_, dp = sock_geo[(n, other)]
                    Mv = np.asarray(fm[1], float); Mp = Mv - u_ * (Mv @ u_); r_ = u_ * (dp * 2.0 / 3.0)
                    if np.linalg.norm(Mp) > 1e-6:
                        Fc = np.cross(Mp, r_) / (r_ @ r_)
                        pieces += [(f"sock {n}-{other}:mouth", Fc), (f"sock {n}-{other}:floor", -Fc)]
            if np.linalg.norm(F) > 1e-6:
                pieces.append((node_reg[n], F)); score += float(np.linalg.norm(F))
        for nm, (rg, mass) in held.items():
            pieces.append((rg, mass * G_ACC * cs["g"] * np.asarray(cs["d"], float)))
        per.append((cs, pieces, score))
    kept = _case_pick(per, CASES_PER_PART)
    if FORCE_DOWN:                                  # pass 3 (structure review, 3 Dec): the straight-down hit on the eight floor domes
        down = [t for t in per if t[0]["kind"] == "crash" and np.allclose(np.asarray(t[0]["d"], float), [0, 0, -1.0], atol=1e-3)
                and t[0]["name"].count("UB") >= 8]
        if down and not any(t[0]["name"] == down[0][0]["name"] for t in kept):
            kept = kept[:CASES_PER_PART - 1] + [down[0]]
        S.notes.append(f"straight-down hit kept as a case ({down[0][0]['name'][:70] if down else 'not found'}); the engine rates it "
                       f"across the layers (the arm sockets' end moments as couples on their mouth and floor thirds)")
    tot = {}
    for cs, pcs, _ in kept:
        for rg, F in pcs:
            if rg.startswith("node "):
                tot[rg] = tot.get(rg, 0.0) + float(np.linalg.norm(F))
    S.support = max(tot, key=tot.get)
    S.notes.append(f"support {S.support} (largest summed node load over the kept cases); {len(core_nodes)} nodes, {len(held)} held parts")
    for cs, pcs, score in kept:
        S.cases.append(dict(name=cs["name"][:90], cls="crash" if cs["kind"] in ("crash", "corner", "landing", "slap") else "misuse", support="default",
                            pieces=[(rg, F) for rg, F in pcs if rg != S.support], accel=(np.asarray(cs["d"]) * cs["g"]).tolist(),
                            score=round(score, 1)))
    return S
