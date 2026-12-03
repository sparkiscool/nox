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
    if gb is None:
        return None
    s = orig ^ gb
    return None if s.is_empty() or s.volume() < 1.0 else s


def _case_pick(per, k):
    return sorted(per, key=lambda t: -t[2])[:k]


def setup(key, name, DS, D, p, cases, keepout, Setup):
    from duet.lib import geom as G
    from duet.scout import domes_geo as DG2
    orig = to_man(D.solids[name])
    if key == "core":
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
            S.cases.append(dict(name=cs["name"][:90], cls="crash" if cs["kind"] in ("crash", "corner") else "misuse", support="default",
                                pieces=[(rg, F) for rg, F in pcs if not (rg == S.support or rg.startswith(S.support + ":"))],
                                accel=(cs["d"] * cs["g"]).tolist(), score=round(score, 1)))
        return S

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
            S.cases.append(dict(name=cs["name"][:90], cls="crash" if cs["kind"] in ("crash", "corner") else "misuse", support="default",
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
