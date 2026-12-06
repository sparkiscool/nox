"""Duet Overseer: topology setups for every printed rigid part, system first (Spark's v2 engine, duet/topo, run by
duet/overseer/topo_run.py). The method is the Scout's (duet/scout/topo_prep.py; its geometry helpers are imported, read only).

One build of the Overseer (design.main, the committed row) and two load sets on its frame model give, per part:
  drawn  interfaces only, as built (each read off the drawn part, so every finish stays): each socket's collar (the part's material
         within the collar's radius from 2 behind the bore's floor to the mouth), each dome face (floor plate, rim and the two
         insert bosses, b0be70a8), each screw's boss where its shank goes into the part (5 round it over its length + 2), each
         bought part's contact skin (the part's material within SKIN of the bought part's box).
  room   nodes and pods: the Scout's star room (each collar's hull with a hub ball, each drawn body's hull with the ball); the core,
         head mount, carrier and rear stop: the drawn part's 30 mm chunks, each hulled and grown ROOM_GROW. Never into a keep-out.
  cuts   every hole as built: the empty space of the drawn part inside each collar's wall (bore, teardrop roof, lead-in, the vent's
         way in), each screw's pilot or insert hole, the face's dish, pilots and the dome's room; the bore past each mouth; each
         vent's way out (12 past its exit); every other part of the drone (printed and bought) and every rod; each prop's band
         + WASH (the layout's DEFAULT 2.0 for printed bodies); the sensors' fields (the assembly's openings, L2 75 deg capped at
         80, cameras 55); the pack's swap path (straight down 150); every access path and slide-in path the assembly lists
         (system_check's access); each screw's head room and a 60 mm straight driver path.
  loads  landing first (Spark 4 Dec): every case of duet/tests/landing.py (flat, eight tilts 20, the one-node corners, one foot
         at 30 deg toward each foot) at the load factor where that case's first printed part gives (node-only, v2land), the
         member-end forces and moments as the frame then holds them; then frame.py's T3 "full" set. Each socket's rod end force on
         its collar and its end moment as a couple across the mouth and floor thirds; each bought part's inertia on the skin of the
         printed part that holds it most (one holder per bought part: no load counted twice); the dome's reaction on its face
         (the support). Per part the LAND_KEEP worst landing cases by interface load, the governing landing case (GOVERN) where
         it loads the part, then T3 cases to CASES_PER_PART.
Mirror twins (the shell is mirror-exact) are not run: the base's result is mirrored (MIRROR) or posed (POSE) by topo_swap.
Every geometry is written in the PRINT frame (build axis +z) with R (drone -> print) saved; topo_run takes results back with R^T.
Run: python3 -m duet.overseer.topo_prep [--pass pass1] [--only core,T1] (repo root) -> duet/overseer/topo/<pass>/<part>/
"""
import os, sys, json, time, argparse
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import manifold3d as mf                                         # noqa: E402
import trimesh                                                  # noqa: E402
from duet.scout.topo_prep import Setup, U, box, to_man, to_tm, xf, star_room, write, cone   # noqa: E402  (read only)

SKIN = 2.5
ROOM_GROW = 3.0
BODY_ROOM = 0.0     # pass2 (--body-room 8): room round every drawn body, each grown this much (axis offsets), so no socket, boss or
#                     skin is boxed in: pass1's head left socket HU+-RC unjoined, pod 1 a motor-plate boss, the core a 10 x 7 mm column
HSET = {}           # --h key=mm overrides
STRAP_SKIN = 2.5    # a strap's skin: the part within this of the strap (pass2 --strap-skin 5: 2.5 left 0.5 mm slivers on the carrier)
SLIDE_DIRS = None   # pass3 (--slide-first, 1): only each slide's first direction is kept clear, the one its build stage names (a
#                     slide's other directions are alternatives system_check tries in turn): the FC's +z alternative took 6,253 of RC's
#                     7,097 mm3 of free material (round 2), and RC's legs close the top by design
CHUNK = 30.0
WASH = 2.0                        # printed bodies off each prop's band (the layout's WASH_MIN, DEFAULT)
CASES_PER_PART = 10
LAND_KEEP = 5
GOVERN = "one foot XB1 tilt 30"   # today's landing limit (40.5 cm, the core's B1-CS+ socket), kept wherever it loads the part
G_ACC = 9.81e-3                   # N per g per gram
MAX_THRUST_N = 13.0               # T/W 2.26 x 2354 g / 4 (duet/results/overseer_duet.json, E)
PACK_STOP_N = 450.0               # the frame model's pack hold, the rear stop's pair (design.py carrier note, E)
REQ = False         # pass5 (--req, Spark 5 Dec): the requirement's cases (duet/overseer/req_loads.py) in place of the landing at failure
#                     and T3: each case's loads go in x 1 / its limit (landing and thrust x 2), so every case passes at index 1.0
REQ_KEEP = dict(landing=8, hit=3, handling=3)   # per part the worst of each family by interface load (DEFAULT; the alternative,
#                     every case: 17 + 6 + 544, the run's cost goes with the cases)
PLATES = False      # pass5 (--plates): the motor plate is run too (plate 1; 2 to 4 are its posed copies)
PLATE_HOLD = {}     # what motor plate 1 holds (its motor), set in main before the pods take the plate's load
PARAMS = {}         # the build's design parameters (main): the pack's holds (pack_holds)
ROOM_K = {}         # --room key=body,grow: one part's body room and chunk growth (pass5: one build for every part)
LINING = {}         # pass6 (--lining key=mm): that part's socket collars drawn this much thicker than built, so a 2.0 collar wall with
#                     0.5 resin grooves keeps 2.0 at the grooves (pass5's audit: the core's and the head's collars read 1.0 to 1.5)
PATCH_FIT = False   # pass6 (--patch-fit): each held skin (and the rear stop's bond) grown into its part by the least of 0, 2, 4.5, 7 mm
#                     that leaves no wall under 2.0 in it by the gate's own rule (topo.audit.drawn_walls): a skin's box or a strap's skin
#                     cut a wall into a 0.8 to 1.5 mm slice (pass6's first audit: the core's front wall under the UBEC's box 1,032 mm3 at
#                     1.5, the L2's skin on the head 1.41, the carrier's bars under the straps 3,739 mm3 at 1.5, the bond 0.8, the rear
#                     camera's on CMB 1.5). One fixed growth (2.0) left 1.5 where the box face sat 0.5 short of a wall; an axis opening
#                     broke the shelf's skins into 0.5 mm layers (manifold on coplanar copies)
FIT_STEPS = (0.0, 2.0, 4.5, 7.0)
CLIP = {}           # pass6 (--clip key=mm): that part's room clipped to its drawn part's box + mm a side (the whole core: 189 mm of room
#                     on a 180 bed, over the grid's 300,000 cells at h 2.2)
NODE_PICKS = None   # pass6 (--node-picks json): the node worker's picked results (duet/overseer/topo/node_picks.json) kept out as built
# mirror twins: (base, how). mirror: the base's result mirrored in y, its own print file (B4, B6 and CMR too: the drawn manifest
# poses the base's file with a y-mirror, which a topology result, not mirror-symmetric in itself, cannot share)
TWIN_OF = {"node T7": ("node T0", "mirror"), "node T6": ("node T1", "mirror"), "node T5": ("node T2", "mirror"),
           "node T4": ("node T3", "mirror"), "node B5": ("node B1", "mirror"), "node B6": ("node B0", "mirror"),
           "node B4": ("node B2", "mirror"), "node CMR": ("node CML", "mirror"),
           "motor pod 4": ("motor pod 1", "mirror"), "motor pod 3": ("motor pod 2", "mirror")}
HIS = ("flow clip", "motor plate")            # his mounts as he drew them: not run
CHUNK_ROOM = ("node RC",)   # nodes that take the bodies' room (the part's own 30 mm chunks grown 3), not the star room along their rods: RC's
# star room left 1,688 of its 1,844 cells joined to no support and three drawn bodies with no room on their surface (4 Dec)
BODY = {"core": "core", "head mount": "head", "pack carrier": "carrier"}
H = dict(core=2.5, head=2.5, carrier=2.5, RC=1.3)   # mm per cell (DEFAULT; RC: its chunk room at 2.3 kept 1,064 design cells); every other part h_of(): its room over ROOM_CELLS cells, 1.0 at
# least, 0.05 steps
ROOM_CELLS = 10000       # E: the direct solve's memory goes with the room's cells, not the grid's: B1 at h 1.0 (50,160 mm3 of room,
# 200,704 grid cells) held 7.7 GB when the box killed it, the core at 2.5 (34,700 room cells) 3.0 GB; and the time: B1 at h 1.3 (22,800
# room cells, a 5-cell filter) took 160 to 470 s an iteration on a shared box, the core at 2.5 55 s. 10,000 room cells: h 1.0 to 2.3
# on the nodes and pods (the Scout's nodes ran at 1.1 to 2.0), every member still 6.25 mm or more (the gate's erosion rule)


def h_of(key, env_mm3):
    return H.get(key) or max(1.0, float(np.ceil((env_mm3 / ROOM_CELLS) ** (1 / 3) * 20 - 1e-9) / 20))


def key_of(name):
    return {"core": "core", "head mount": "head", "pack carrier": "carrier", "pack rear stop": "rearstop", "motor plate 1": "plate1"}.get(name) or \
        name.replace("node ", "").replace("motor pod ", "pod")


def run_parts(A):
    out = {}
    for p in A["parts"]:
        nm = p["name"]
        if PLATES and nm == "motor plate 1":
            out["plate1"] = nm; continue
        if not p.get("printed") or not p.get("material", "").startswith("pctg") or nm in TWIN_OF or nm.startswith(HIS):
            continue
        out[key_of(nm)] = nm
    return out


def part_nodes(D, name):
    if name.startswith("node "):
        return [name[5:]] if name[5:] in D.nodes else name[5:].split("+")
    if name.startswith("motor pod "):
        return [f"P{int(name.split()[-1]) - 1}"]
    b = BODY.get(name)
    return [n for n, v in D.nodes.items() if v.get("body") == b] if b else []


# ------------------------------------------------------------------------------------------------ loads
def _node_forces(model, f):
    names = model.node_names; out = {}
    for k, m in enumerate(model.members):
        Rm = m["R"]
        for e, n in ((0, m["i"]), (1, m["j"])):
            Fg = -(Rm.T @ f[k, 6 * e:6 * e + 3]); Mg = -(Rm.T @ f[k, 6 * e + 3:6 * e + 6])
            other = m["j"] if e == 0 else m["i"]
            out.setdefault(names[n], {})[names[other]] = (Fg, Mg, m["name"])
    return out


def frame_loads(frame, assembly):
    """landing.py's cases at each one's first failure, then T3 full: [dict(name, kind, d, g, nodes, ...)]"""
    import landing as LD                       # (imports v2land, which sets impact's checks to node-only)
    import impact as IM
    import frame as FR
    from duet.bumpers import v2land as VL
    rec = dict(best=None); orig = IM._utils_at

    def wrapped(model, st, lam, *a, **k):      # the state at first failure: the lowest load factor that reads >= 1
        r = orig(model, st, lam, *a, **k)
        if r[0] >= 1.0 and (rec["best"] is None or lam < rec["best"][1]):
            rec["best"] = (st, float(lam))
        return r
    IM._utils_at = wrapped
    t0 = time.time(); cases = []
    M = LD.model(frame, assembly)
    lc = [VL._case(M, d, nm) for nm, d in VL.landings()] + LD.corners(M) + list(VL.one_foot(M, LD.TILT_ONE))
    for c in lc:
        rec["best"] = None
        r = IM.run_case(M, c, v_ref=3.0)
        if rec["best"] is None:
            continue
        st, lam = rec["best"]
        ff = r["first_failure"] or {}
        base = c["name"].split(" on ")[0] if c["name"].startswith("one foot") else c["name"][:48]
        cases.append(dict(name=f"landing {base}: {LD.h_cm(r['v_survive_mps'])} cm ({ff.get('check')}: {(ff.get('where') or '')[:30]})",
                          kind="drop", base=base, d=np.asarray(c["d"], float), g=lam, h_cm=LD.h_cm(r["v_survive_mps"]),
                          nodes=_node_forces(M, st["f0"] + lam * st["fF"])))
    IM._utils_at = orig
    print(f"landing: {len(cases)} cases at failure in {time.time() - t0:.0f} s; lowest "
          f"{min(c['h_cm'] for c in cases)} cm", flush=True)
    t0 = time.time()
    Mt = FR.Model(json.load(open(frame)), layers=True, assembly=assembly)
    out = FR.t3(Mt, case_set="full", keep=True)
    for r in out["_raw"]:
        c = r["case"]
        cases.append(dict(name=c["name"], kind=c["kind"], d=np.asarray(c["d"], float), g=float(c["g"]), nodes=_node_forces(Mt, r["f"])))
    print(f"T3: {out['n_cases']} cases in {time.time() - t0:.0f} s, worst {out['worst_util']['value']}", flush=True)
    return cases


# ------------------------------------------------------------------------------------------------ geometry
def chunk_room(orig, g=ROOM_GROW, chunk=CHUNK):
    b = np.asarray(orig.bounding_box(), float); parts = []
    mv = [(g, 0, 0), (-g, 0, 0), (0, g, 0), (0, -g, 0), (0, 0, g), (0, 0, -g)]
    for xa in np.arange(b[0], b[3], chunk):
        for ya in np.arange(b[1], b[4], chunk):
            for za in np.arange(b[2], b[5], chunk):
                q = orig ^ box([xa, ya, za], [xa + chunk, ya + chunk, za + chunk])
                if q.is_empty() or q.volume() < 0.5:
                    continue
                h = q.hull()
                parts.append(U([h.translate(list(v)) for v in mv]).hull())
    return U(parts)


def fit_patch(orig, patch):
    """the skin grown into the part (nudged, inside orig) by the least of FIT_STEPS that leaves no wall under 2.0 in it by the gate's
    rule (topo.audit.drawn_walls on the skin alone): (skin, growth mm). If none is clean, the part's whole section in the skin's box
    ("box": a strap's U skin round a bar stayed 1.5 to 1.8 thick at every growth; the bar's own section there has no thin wall)"""
    from duet.topo.audit import drawn_walls
    for g_ in FIT_STEPS:
        p_ = patch if g_ == 0 else orig ^ nudged(patch, g_)
        try:
            if not drawn_walls(p_, mf.Manifold()):
                return p_, g_
        except Exception:                                   # noqa: BLE001  (an empty or degenerate skin: take the next step)
            continue
    bb = np.asarray(patch.bounding_box(), float)
    return orig ^ box(bb[:3] - 0.01, bb[3:] + 0.01), "box"


def nudged(m, t):
    """m moved +-t along each axis, unioned (a cheap offset for contact patches)"""
    return U([m.translate((s * t * e).tolist()) for e in np.eye(3) for s in (1.0, -1.0)])


def sockets(D, nodes, orig, down):
    """each carbon socket of the part as design.socket_features built it (SOCKET_FX): axis, floor, mouth, radii, and the vent's
    direction (the first of its 12 candidates round the print's up whose hole the drawn part has open), so every finish is kept"""
    from duet.overseer import design as DS
    from duet.lib import geom as G
    from duet.lib.design import SECTIONS
    F = DS.SOCKET_FX
    dn = np.asarray(down, float); dn /= np.linalg.norm(dn); up = -dn
    raw = []
    for n in nodes:
        c = np.asarray(D.nodes[n]["p"], float)
        for k, m in enumerate(D.members):
            # this end's own socket (design.py SOCK_AT -> sec_at), else the member's: nodes12 (5 Dec) found S0's setups cut 9 mm bores
            # where the drawn S0 has 22.5 (S0:NA, S0:B0), so the room could fill the rod's bore past 9 mm
            sec = (m.get("sec_at") or {}).get(n, m["section"])
            if n not in (m["a"], m["b"]) or (k, n) not in D.stops or SECTIONS[sec].get("printed"):
                continue
            other = m["b"] if m["a"] == n else m["a"]
            u = np.asarray(D.nodes[other]["p"], float) - c; u /= np.linalg.norm(u)
            raw.append((n, other, m["name"], c, u, D.stops[(k, n)], SECTIONS[sec]))
    out = []
    for n, other, mname, c, u, rs, S in raw:
        R0, w, L = S["bore"] / 2, S["wall"], S["depth"]
        horiz = abs(float(u @ dn)) < F["horiz_cos"]
        pu = up - u * float(u @ up)
        if np.linalg.norm(pu) < 0.3:
            oth = sum((r_[4] for r_ in raw if r_[0] == n), np.zeros(3)) - u
            pu = -(oth - u * float(u @ oth))
            if np.linalg.norm(pu) < 1e-3:
                pu = np.cross(u, [0.0, 0.0, 1.0]) if abs(u[2]) < 0.9 else np.cross(u, [1.0, 0.0, 0.0])
        pu /= np.linalg.norm(pu); sd = np.cross(pu, u); sd /= np.linalg.norm(sd)
        R = R0 + (F["horiz_add"] / 2 if horiz else 0.0)
        a0, a1 = c + u * rs, c + u * (rs + L)
        ro = R0 + w + ((F["grow"] + F["ecc"]) if horiz else 0.0)
        vb = a0 + u * (F["vent_d"] / 2 + 0.2); vlen = R + w + F["ecc"] + 1.0; vent = None
        for t in np.radians([0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180]):
            d_ = np.cos(t) * pu + np.sin(t) * sd
            probe = G.cyl(vb + d_ * (R + 0.4), vb + d_ * (R0 + w - 0.4), 0.25, seg=8)
            if float((orig ^ probe).volume()) < 0.02:
                vent = d_; break
        out.append(dict(node=n, other=other, member=mname, c=c, u=u, stop=rs, depth=L, R0=R0, R=R, w=w, ro=ro, a0=a0, a1=a1,
                        horiz=horiz, vent=vent, vb=vb, vlen=vlen, nm=f"sock {n}-{other}", mid=c + u * (rs + L / 2)))
    return out


def socket_interfaces(S, socks, orig, lining=0.0):
    from duet.lib import geom as G
    for q in socks:
        u, a0, a1 = q["u"], q["a0"], q["a1"]
        S.drawn.append(orig ^ G.cyl(a0 - u * 2.0, a1, q["ro"] + 0.3, seg=40))
        if lining > 0:                         # the collar this much thicker (LINING); its bore, grooves and vent cut below as built
            ln_ = G.cyl(a0 - u * 0.3, a1, q["R0"] + q["w"] + lining, seg=40) - G.cyl(a0 - u * 1.0, a1 + u * 1.0, q["R"], seg=40)
            if q["vent"] is not None:          # the vent's own keep (from the collar's face out) stays clear
                ln_ = ln_ - G.cyl(q["vb"], q["vb"] + q["vent"] * (q["vlen"] + 13.0), 1.05, seg=12)
            S.drawn.append(ln_)
        S.bores.append(G.cyl(a0 - u * 0.3, a1 + u * 0.5, q["R0"] + q["w"] - 0.6, seg=40) - orig)   # every hole as built
        S.bores.append(G.cyl(a1 - u * 0.2, a1 + u * 60.0, q["R"] + 0.9, seg=32))                     # bore and lead-in past the mouth
        if q["vent"] is not None:
            tip = q["vb"] + q["vent"] * q["vlen"]
            S.bores.append(G.cyl(q["vb"], tip + q["vent"] * 0.5, 0.5, seg=12))
            S.keep.append(G.cyl(tip - q["vent"] * 1.0, tip + q["vent"] * 12.0, 1.0, seg=12))
        L3 = q["depth"] / 3.0; rl = q["R"] + 1.0
        S.region(q["nm"], G.cyl(a0 - u * 0.6, a1, rl, seg=40))
        S.region(q["nm"] + ":mouth", G.cyl(a1 - u * L3, a1, rl, seg=40))
        S.region(q["nm"] + ":floor", G.cyl(a0 - u * 0.6, a0 + u * L3, rl, seg=40))
        q["mouth"] = G.cyl(a1 - u * 0.01, a1 + u * 40.0, q["ro"] + 2.0, seg=40)
    for q in socks:                            # nothing grows on along a rod past its mouth (but the part's other collars)
        S.keep.append(q["mouth"] - U([G.cyl(o["a0"] - o["u"] * 2.0, o["a1"], max(o["ro"] + 0.3, o["R0"] + o["w"] + lining + 0.1))
                                       for o in socks if o is not q]))


def face_interface(S, D, n, q, orig):
    """the b0be70a8 face as built: the floor plate and rim and the two insert bosses drawn; the dish, the dome's room, its slide-on
    path and the pilots cut; the support is the floor plate's top 1.5 (the dome's crush reaction)"""
    from duet.lib import geom as G
    from duet.overseer import v2 as V2
    f = q["face"]; zf, zb = f["z_f"], f["z_b"]
    v = np.asarray(q["v"], float); c = np.asarray(D.nodes[n]["p"], float); A = G._affine(G._rot_z_to(v), c)
    rb = V2.FACE["pilot_d"] / 2 + V2.FACE["boss_wall"]
    body = [G.cyl([0, 0, zf - 3.0], [0, 0, max(zb, zf) + 0.5], V2.FACE["ped_r"] + 0.3, seg=72).transform(A)]
    body += [G.cyl([x, y, zf - V2.FACE["pilot_l"] - 1.5], [x, y, zf + 0.5], rb + 0.3, seg=32).transform(A) for x, y in f["inserts_local"]]
    S.drawn.append(orig ^ U(body))
    _, cuts = V2.face_solids(D, n, q)
    S.bores += cuts
    if f"dome {n}" in D.solids:
        dome = to_man(D.solids[f"dome {n}"])
        S.keep += [dome, U([dome, dome.translate((v * 40.0).tolist())]).hull() - G.sphere(c, 4.0)]
    S.region("face", orig ^ G.cyl([0, 0, zf - 1.5], [0, 0, zf + 0.1], V2.FACE["r_floor"], seg=72).transform(A))
    S.support = "face"
    S.notes.append(f"face (z_f {zf}) drawn as built: floor plate, rim, insert bosses; the dome's reaction held on its floor")


def screw_interfaces(S, D, orig):
    """every screw whose shank goes into this part: its boss drawn (5 round it over its length + 2) and its hole as built cut; every
    screw within 3 of the part: its head's room and a 60 mm straight driver path kept out"""
    from duet.lib import geom as G
    om = to_tm(orig); nb = nk = 0
    for sc in D.extra.get("screws") or ():
        seat = np.asarray(sc["seat"], float); out = np.asarray(sc["out"], float); out /= np.linalg.norm(out)
        try:
            L = float(sc["size"].split(" x ")[1])
        except (IndexError, ValueError):
            L = 8.0
        near = float(np.abs(trimesh.proximity.signed_distance(om, np.array([seat, seat - out * L * 0.6]))).min())
        if near > 3.0:
            continue
        ring = G.cyl(seat - out * L, seat - out * 0.5, 4.0, seg=24) - G.cyl(seat - out * (L + 1), seat, 1.6, seg=16)
        if float((orig ^ ring).volume()) > 0.3 * float(ring.volume()):   # the part's material round the shank: it goes into this part
            boss = orig ^ G.cyl(seat - out * (L + 2.0), seat + out * 0.5, 5.0, seg=24)
            if not boss.is_empty() and boss.volume() > 1.0:
                S.drawn.append(boss); nb += 1
            S.bores.append(G.cyl(seat - out * (L + 2.0), seat + out * 0.5, 2.7, seg=20) - orig)
        hh = float(sc.get("head_h", 2.5)) + float(sc.get("washer_t") or 0.0)
        hd = max(float(sc.get("head_d", 5.5)), float(sc.get("washer_d") or 0.0))
        S.keep.append(G.cyl(seat + out * 0.01, seat + out * (hh + 0.3), hd / 2 + 0.3, seg=20))
        S.keep.append(G.cyl(seat + out * hh, seat + out * (hh + 60.0), max(2.0, hd / 2 - 0.5), seg=16))
        nk += 1
    if nk:
        S.notes.append(f"{nk} screws: head room and driver path kept out; {nb} bosses drawn with their holes as built")


def holders(D, solids, printed, only=None):
    """bought part (or, with only, that one part) -> the printed part that holds it (the largest contact patch within SKIN):
    {part: (holder, mass g)}"""
    out = {}
    for row in D.parts:
        nm = row["name"]
        if only is not None and nm != only:
            continue
        if only is None and (row.get("printed") or nm not in solids or nm.startswith(("carbon", "prop")) or not (row.get("mass_g") or 0) > 0.3):
            continue
        bb = np.asarray(solids[nm].bounding_box(), float)
        gb = box(bb[:3] - SKIN, bb[3:] + SKIN)
        best = (None, 0.0)
        for pn in printed:
            pb = np.asarray(solids[pn].bounding_box(), float)
            if np.any(pb[:3] > bb[3:] + SKIN) or np.any(pb[3:] < bb[:3] - SKIN):
                continue
            v = float((solids[pn] ^ gb).volume())
            if v > best[1]:
                best = (pn, v)
        if best[0] and best[1] > 2.0:
            out[nm] = (best[0], float(row["mass_g"]))
    return out


HOLD_D = 1.5        # mm of each bearing face's feature drawn as its hold (pass6 --hold-depth 3: 1.5 left the core's 5 mm returns and the
#                     carrier's 4 mm guides a 1.5 slice drawn, under the 2.0 wall)


def pack_holds(name, orig, solids):
    """pass5, the carrier's system pass (5 Dec; three setups failed: the pack's whole inertia on a box skin round it, the contact
    skin, the strap patches unjoined): where the pack bears (design._strap_pack_v5): up on the strap bars' feet (through the TPU
    pads), down on the straps round the bars, sideways on the bars' guides, back on the rear stop (bonded under the aft bar), forward
    on the claws' returns, which V2 hangs from the core's floor. The pack is a stiff body on two bars: its CG (the pack's centre) is
    ahead of both (x -10 and -46 from it), so a load along z or y goes to the fore bar's hold at 1.28 x and the aft bar's opposite
    hold at 0.28 x (the lever rule; the core's claws' sideways share is left to the carrier's guides, DEFAULT, on the safe side).
    Returns ({region: geometry} on this part, levers)"""
    from duet.overseer import design as DS
    pp = PARAMS; PK = pp["PACK"]; xp = pp["XP"]; L, W, zt = PK["L"], PK["W"], PK["ztop"]; S_ = DS.STRAP
    yi = W / 2 + S_["gap"]; yo = yi + S_["gt"]
    bars = [(xp + a_ - S_["bar"] / 2, xp + a_ + S_["bar"] / 2) for a_ in S_["at"]]          # aft, fore
    out = {}
    if name == "pack carrier":
        for (b0, b1), nm in zip(bars, ("aft", "fore")):
            xm = (b0 + b1) / 2
            out[f"foot {nm}"] = orig ^ box([xm - S_["foot"] / 2 - 0.5, -W / 2 + 1.0, zt + S_["pad"] - 0.5],
                                           [xm + S_["foot"] / 2 + 0.5, W / 2 - 1.0, zt + S_["pad"] + HOLD_D])
            for sy, sn in ((1, "+y"), (-1, "-y")):
                ya, yb = sorted((sy * (yi - 0.5), sy * (yi + HOLD_D)))
                out[f"guide {nm} {sn}"] = orig ^ box([b0, ya, zt - S_["gd"]], [b1, yb, zt])
        if "pack rear stop" in solids:
            out["bond"] = orig ^ nudged(solids["pack rear stop"], 0.8)
            if PATCH_FIT:                      # the 0.8 skin alone is a 0.8 slice (pass6's audit): grown to a clean 2.0
                out["bond"] = fit_patch(orig, out["bond"])[0]
    elif name == "core":
        xf = xp + L / 2 + S_["gap"]
        for sy, sn in ((1, "+y"), (-1, "-y")):
            ra, rb = sorted((sy * (W / 2 - S_["ret"]), sy * yo))
            out[f"return {sn}"] = orig ^ box([xf - 0.5, ra, zt - S_["gd"]], [xf + HOLD_D, rb, zt - S_["ret_top"]])
    out = {k: v for k, v in out.items() if not v.is_empty() and v.volume() > 3.0}
    xa, xf_ = [(b0 + b1) / 2 for b0, b1 in bars]
    return out, dict(x_cg=float(xp), x_aft=float(xa), x_fore=float(xf_), mass=float(PK["m"]))


def part_setup(D, A, name, key, cases, keep_all, swap, rods_all, solids, hold):
    from duet.lib import geom as G
    row = next(r for r in D.parts if r["name"] == name)
    orig = solids[name]
    pd = row.get("print_down") or [0, 0, -1.0]
    S = Setup(key, name, print_down=pd, material="PCTG-CF" if row.get("material") == "pctg_cf" else "PCTG")   # its own material (6 Dec: the plates too)
    nodes = part_nodes(D, name)
    socks = sockets(D, nodes, orig, pd)
    socket_interfaces(S, socks, orig, LINING.get(key, 0.0))
    by = {(q["node"], q["other"]): q for q in socks}
    tips = D.extra.get("tips", {})
    for n in nodes:
        if (tips.get(n) or {}).get("face"):
            face_interface(S, D, n, tips[n], orig)
    held = {}
    for nm, (pn, mg) in dict(hold, **(PLATE_HOLD if name.startswith("motor plate") else {})).items():
        if pn != name:
            continue
        if REQ and name == "pack carrier" and nm.startswith("battery"):   # pass5: the pack bears on its holds (pack_holds)
            continue
        bb = np.asarray(solids[nm].bounding_box(), float)
        if "strap" in nm:      # a strap wraps the part: its box holds the part's whole section there (the carrier's light run hung
            patch = orig ^ nudged(solids[nm], STRAP_SKIN)     # that skin's ends on 3 mm necks), so only the part near the strap
        else:
            patch = orig ^ box(bb[:3] - SKIN, bb[3:] + SKIN)
        if patch.is_empty():
            continue
        if PATCH_FIT:                               # no slice under 2.0 left drawn at the skin's faces
            patch, g_ = fit_patch(orig, patch)
            S.notes.append(f"held {nm}: skin grown {g_} mm into the part (no wall under 2.0 in it)")
        S.drawn.append(patch)
        held[nm] = (S.region(f"held {nm}", patch), mg)
        S.notes.append(f"held {nm}: {patch.volume():.0f} mm3 skin, {mg} g")
    screw_interfaces(S, D, orig)
    if name.startswith("motor plate"):         # held on its pod by four M3 x 8 from the top: the plate's material round them holds
        k_ = name.split()[-1]
        pb_ = [orig ^ G.cyl(np.asarray(sc["seat"], float) - np.asarray(sc["out"], float) * 4.0,
                            np.asarray(sc["seat"], float) + np.asarray(sc["out"], float) * 0.5, 6.0, seg=32)
               for sc in D.extra.get("screws") or () if str(sc.get("name", "")).startswith(f"plate {k_} to pod")]
        pb_ = U([m for m in pb_ if not m.is_empty()])
        S.drawn.append(pb_); S.region("pod bosses", pb_); S.support = "pod bosses"
        S.notes.append(f"support: the plate within 6 of its four pod screws ({pb_.volume():.0f} mm3)")
    if name == "pack rear stop":               # bonded under the carrier's aft bar: the bond holds; the pack bears on its posts
        bond = orig ^ nudged(solids["pack carrier"], 0.8)
        S.drawn.append(bond); S.region("bond", bond); S.support = "bond"
        bat = next(nm for nm in solids if nm.startswith("battery"))
        bb = np.asarray(solids[bat].bounding_box(), float)
        patch = orig ^ box(bb[:3] - SKIN, bb[3:] + SKIN)
        S.drawn.append(patch)
        held[bat] = (S.region(f"held {bat}", patch), float(next(r["mass_g"] for r in D.parts if r["name"] == bat)))
        S.notes.append("support: the bond to the carrier's aft bar (its material within 0.8 of the carrier); the pack's push back on "
                       "the posts (its x component only)")
    pk = None
    if REQ and name in ("pack carrier", "core"):
        rg_, lev_ = pack_holds(name, orig, solids)
        for k_, m_ in rg_.items():
            S.drawn.append(m_); S.region(f"pack {k_}", m_)
        pk = lev_
        S.notes.append(f"the pack's holds on this part (pass5 system pass): {sorted(rg_)}; levers {lev_}")
    brm, rgw = ROOM_K.get(key, (BODY_ROOM, ROOM_GROW))
    if name.startswith(("node ", "motor pod")) and name not in CHUNK_ROOM:
        c = np.asarray(D.nodes[nodes[0]]["p"], float)
        S.env = U([star_room(G, c, {q["nm"]: q for q in socks}, S.drawn), U(S.drawn)]) if socks else U([chunk_room(orig, rgw), U(S.drawn)])
    else:
        S.env = U([chunk_room(orig, rgw), U(S.drawn)])
    if brm > 0:
        S.env = U([S.env] + [nudged(d, brm) for d in S.drawn])
        S.notes.append(f"room: + every drawn body grown {brm} mm (body room), chunks grown {rgw}")
    if key in CLIP:
        ob = np.asarray(orig.bounding_box(), float)
        S.env = S.env ^ box(ob[:3] - CLIP[key], ob[3:] + CLIP[key])
        S.notes.append(f"room: within the drawn part's box + {CLIP[key]} mm a side (the bed and the grid)")
    bb = np.asarray(S.env.bounding_box(), float); clip = box(bb[:3] - 2, bb[3:] + 2)
    others = [m ^ clip for nm, m in solids.items() if nm != name and not nm.startswith("carbon")]
    S.keep += [U(others), rods_all ^ clip, keep_all ^ clip]
    if name != "pack rear stop":
        S.keep.append(swap ^ clip)
    for ac in A.get("access") or ():               # system_check's access paths (plugs, the pack's swap) and the slide-in paths
        if not ac.get("from") or not isinstance(ac.get("tool"), dict):
            continue
        d_ = np.asarray(ac["dir"], float); wa = np.asarray(ac["tool"]["w_axis"], float); ha = np.cross(d_, wa)
        T = np.zeros((3, 4)); T[:, :3] = np.column_stack([d_, wa, ha]); T[:, 3] = ac["from"]
        bx = box([0.0, -ac["tool"]["w"] / 2, -ac["tool"]["h"] / 2], [ac["length_mm"], ac["tool"]["w"] / 2, ac["tool"]["h"] / 2])
        S.keep.append(bx.transform(T) ^ clip)
    for sl in A.get("slides") or ():
        for pn in sl["parts"]:
            if pn not in solids:
                continue
            m0 = solids[pn].translate(list(sl.get("lift") or [0, 0, 0]))
            for d_ in sl["dirs"][:SLIDE_DIRS]:
                S.keep.append(U([m0, m0.translate((np.asarray(d_, float) * sl["travel"]).tolist())]).hull() ^ clip)
    # loads
    per = []
    hands = {}
    for cs in cases:
        pieces, score = [], 0.0
        fac = float(cs.get("factor", 1.0))
        for n in nodes:
            for other, (Fv, Mv, _) in (cs["nodes"].get(n) or {}).items():
                q = by.get((n, other))
                if q is None:
                    continue
                pieces += S.socket_load(q, Fv * fac, Mv * fac)
                score = max(score, fac * float(np.linalg.norm(Fv) + np.linalg.norm(Mv) / max(q["depth"], 1.0)))
        for nm, (rg, mg) in held.items():
            Fh = mg * G_ACC * cs["g"] * cs["d"] * fac
            if name == "pack rear stop":           # the stop only pushes the pack forward: its share is the pack's push back
                Fh = np.array([min(Fh[0], 0.0), 0.0, 0.0])
            pieces.append((rg, Fh)); score = max(score, float(np.linalg.norm(Fh)))
        for n, P in (cs.get("ext") or {}).items():  # a hand on this part's own node: on the part's material round the node
            if n not in nodes:
                continue
            if n not in hands:
                hub = orig ^ G.sphere(np.asarray(D.nodes[n]["p"], float), 6.0)
                hands[n] = None if hub.is_empty() or hub.volume() < 5.0 else S.region(f"hand {n}", hub)
                if hands[n]:
                    S.drawn.append(hub)
            if hands[n]:
                pieces.append((hands[n], np.asarray(P, float) * fac)); score = max(score, fac * float(np.linalg.norm(P)))
        if pk is not None and cs["g"]:            # the pack's inertia on its holds (pack_holds)
            Fp = pk["mass"] * G_ACC * cs["g"] * np.asarray(cs["d"], float) * fac
            if name == "pack carrier":
                rf = (pk["x_cg"] - pk["x_aft"]) / (pk["x_fore"] - pk["x_aft"]); sh = dict(fore=rf, aft=1.0 - rf)
                for e, s_ in sh.items():
                    fz = Fp[2] * s_                    # down with a positive share: that bar's strap; a negative share: its foot
                    if abs(fz) > 1e-9:
                        rg = f"held velcro strap {e}" if (Fp[2] < 0) == (s_ >= 0) else f"pack foot {e}"
                        if rg in S.regions:
                            pieces.append((rg, np.array([0.0, 0.0, fz])))
                    fy = Fp[1] * s_
                    if abs(fy) > 1e-9 and f"pack guide {e} {'+y' if fy > 0 else '-y'}" in S.regions:
                        pieces.append((f"pack guide {e} {'+y' if fy > 0 else '-y'}", np.array([0.0, fy, 0.0])))
                if Fp[0] < 0 and "pack bond" in S.regions:
                    pieces.append(("pack bond", np.array([Fp[0], 0.0, 0.0])))
            elif Fp[0] > 0:                           # the core: forward on the claws' returns, half each
                rr = [r for r in ("pack return +y", "pack return -y") if r in S.regions]
                for r in rr:
                    pieces.append((r, np.array([Fp[0] / len(rr), 0.0, 0.0])))
            score = max(score, float(np.linalg.norm(Fp)))
        per.append((cs, pieces, score))
    if S.support is None:                     # no face: the interface with the largest load over every case holds
        tot = {}
        for cs, pieces, _ in per:
            for nm, Fv in pieces:
                if ":" not in nm:
                    tot[nm] = tot.get(nm, 0.0) + float(np.linalg.norm(Fv))
        if not tot:
            bb0 = np.asarray(orig.bounding_box(), float); cc = (bb0[:3] + bb0[3:]) / 2
            hub = orig ^ G.sphere(cc, 4.0); S.drawn.append(hub); S.region("hub", hub); tot = {"hub": 1.0}
        sup = max(tot, key=tot.get)
        S.support = sup
        S.notes.append(f"support: {sup} (the largest interface load over the cases)")
    sup = S.support
    per = [(cs, [(nm, Fv) for nm, Fv in pieces if nm != sup and not nm.startswith(sup + ":")], sc) for cs, pieces, sc in per]
    if REQ:
        chosen = []
        for fam, k in REQ_KEEP.items():
            chosen += sorted([t for t in per if t[0]["kind"] == fam and t[2] > 0], key=lambda t: -t[2])[:k]
        for cs, pieces, score in chosen:
            fac = float(cs.get("factor", 1.0))
            S.cases.append(dict(name=(cs["name"][:96] + f" [x{fac:g}, limit {cs['limit']:g}]"), cls=cs["cls"], support="default",
                                pieces=pieces, accel=(cs["d"] * cs["g"] * fac).tolist() if cs["g"] else None, score=round(score, 1)))
    else:
        land = sorted([t for t in per if t[0]["kind"] == "drop" and t[2] > 0], key=lambda t: -t[2])
        keep_l = land[:LAND_KEEP]
        gov = [t for t in land if t[0].get("base") == GOVERN and all(t is not k for k in keep_l)][:1]
        rest = sorted([t for t in per if t[0]["kind"] != "drop" and t[2] > 0], key=lambda t: -t[2])
        chosen = keep_l + gov + rest[:max(CASES_PER_PART - len(keep_l) - len(gov), 3)]
        for cs, pieces, score in chosen:
            S.cases.append(dict(name=cs["name"][:110], cls="crash", support="default", pieces=pieces, accel=(cs["d"] * cs["g"]).tolist(),
                                score=round(score, 1)))
    rp = next((r for nm, (r, _) in held.items() if nm.startswith("motor plate")), None)
    if rp is None and name.startswith("motor plate"):
        rp = next((r for nm, (r, _) in held.items() if nm.startswith("motor ")), None)
    if rp:
        tf = 2.0 if REQ else 1.0
        S.cases.append(dict(name=f"max thrust {MAX_THRUST_N} N on the motor {'plate' if name.startswith('motor pod') else 'skin'}"
                                 + (f" [x{tf:g}, limit 0.5]" if REQ else ""), cls="flight", support="default",
                            pieces=[(rp, [0, 0, MAX_THRUST_N * tf])], accel=None, score=0))
    if name == "pack rear stop" and not REQ:
        rg = next((r for nm, (r, _) in held.items() if nm.startswith("battery")), None)
        if rg:
            S.cases.append(dict(name=f"pack back {PACK_STOP_N} N (the frame model's hold)", cls="crash", support="default",
                                pieces=[(rg, [-PACK_STOP_N, 0, 0])], accel=None, score=PACK_STOP_N))
    S.keep = [U(S.keep) - U(S.drawn)]
    S.socks = socks
    return S, orig


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--only", default="")
    ap.add_argument("--build", default=os.path.join("/tmp", "duet_overseer_topo_build"))
    ap.add_argument("--body-room", type=float, default=BODY_ROOM)
    ap.add_argument("--room-grow", type=float, default=ROOM_GROW)
    ap.add_argument("--strap-skin", type=float, default=STRAP_SKIN)
    ap.add_argument("--slide-first", action="store_true", help="keep only each slide's first direction clear (pass3)")
    ap.add_argument("--h", action="append", default=[], help="key=mm: that part's grid (pass2: head=2.25, the finest under the 300,000 cells)")
    ap.add_argument("--req", action="store_true", help="the requirement's cases (pass5, Spark 5 Dec: duet/overseer/req_loads.py)")
    ap.add_argument("--plates", action="store_true", help="run motor plate 1 too (2 to 4 its posed copies)")
    ap.add_argument("--room", action="append", default=[], help="key=body,grow: that part's body room and chunk growth")
    ap.add_argument("--lining", action="append", default=[], help="key=mm: that part's socket collars this much thicker (pass6)")
    ap.add_argument("--patch-fit", action="store_true", help="each held skin grown into its part until no wall under 2.0 (pass6)")
    ap.add_argument("--hold-depth", type=float, default=1.5, help="mm of each pack bearing feature drawn as its hold (pass6: 3)")
    ap.add_argument("--clip", action="append", default=[], help="key=mm: that part's room within its drawn box + mm a side (pass6)")
    ap.add_argument("--node-picks", help="the node worker's picks JSON: picked node results kept out as built (pass6)")
    ap.add_argument("--rod-room", action="store_true", help="nodes: only the bore linings, face and bosses fixed, room round and between "
                    "the sockets (duet/lib/node_room.py, Spark 4 Dec)")
    a = ap.parse_args()
    globals().update(BODY_ROOM=a.body_room, ROOM_GROW=a.room_grow, STRAP_SKIN=a.strap_skin, SLIDE_DIRS=1 if a.slide_first else None,
                     HSET={k: float(v) for k, v in (x.split("=") for x in a.h)}, REQ=a.req, PLATES=a.plates,
                     ROOM_K={k: tuple(float(t) for t in v.split(",")) for k, v in (x.split("=") for x in a.room)},
                     LINING={k: float(v) for k, v in (x.split("=") for x in a.lining)}, PATCH_FIT=a.patch_fit, NODE_PICKS=a.node_picks,
                     CLIP={k: float(v) for k, v in (x.split("=") for x in a.clip)}, HOLD_D=a.hold_depth)
    if a.plates:
        TWIN_OF.update({f"motor plate {k}": ("motor plate 1", "pose") for k in (2, 3, 4)})
    if a.rod_room:
        from duet.lib import node_room
        node_room.install(sys.modules[__name__], "overseer")
    only = [s for s in a.only.split(",") if s]
    from duet.overseer import design as DS
    from duet.lib import geom as G
    from duet.lib.design import SECTIONS
    t0 = time.time()
    D, p = DS.main(DS.P, outdir=a.build, quiet=True)
    PARAMS.update(p)
    print(f"system: Overseer built in {time.time() - t0:.0f} s, {D.mass_cg()[0]:.1f} g", flush=True)
    asm = os.path.join(a.build, "overseer_duet.assembly.json"); frm = os.path.join(a.build, "overseer_duet.frame.json")
    A = json.load(open(asm))
    if REQ:
        from duet.overseer.req_loads import req_cases
        cases = req_cases(frm, asm)
    else:
        cases = frame_loads(frm, asm)
    keep = []
    for pr in A["props"]:
        c = np.asarray(pr["centre"], float); ht = pr.get("half_t_mm", 7.0)
        keep.append(G.cyl(c + [0, 0, -ht - WASH], c + [0, 0, ht + WASH], pr["r_mm"] + WASH, seg=96))
    solids = {nm: to_man(t) for nm, t in D.solids.items()}
    if NODE_PICKS:                                 # the picked node results, unioned with the drawn node, kept out of every room
        npk = json.load(open(NODE_PICKS))["nodes"]
        for n_, v_ in npk.items():
            pk_, nm_ = v_.get("pick"), f"node {n_}"
            fn_ = os.path.join(HERE, "topo_runs", n_, str(pk_), f"{n_}_drone.stl")
            if not pk_ or pk_ == "drawn" or nm_ not in solids or not os.path.exists(fn_):
                continue
            solids[nm_] = U([solids[nm_], to_man(trimesh.load(fn_, force="mesh"))])
            print(f"node pick {n_}: {pk_} kept out", flush=True)
    for o in A["openings"]:
        if o["part"] not in solids or o["part"].startswith(("battery", "flow")):
            continue
        ax = np.asarray(o["axis"], float); ax /= np.linalg.norm(ax)
        bb = np.asarray(solids[o["part"]].bounding_box(), float)
        keep.append(cone((bb[:3] + bb[3:]) / 2 + ax * 10.0, ax, min(o["half_angle_deg"], 80.0), 300.0))
    keep_all = U(keep)
    bat = next(nm for nm in solids if nm.startswith("battery"))
    swap = U([solids[bat], solids[bat].translate([0, 0, -150.0])]).hull()
    rods_all = U([G.cyl(np.asarray(r["ends"][0]), np.asarray(r["ends"][1]), SECTIONS[r["section"]]["bore"] / 2 + 0.05, seg=20)
                  for r in D.carbon()])
    keys = run_parts(A)
    printed = [r["name"] for r in D.parts if r.get("printed") and r["name"] in solids and not r["name"].startswith("dome")]
    hold = holders(D, solids, printed)
    PLATE_HOLD.update({k: v for k, v in hold.items() if v[0] == "motor plate 1"})
    print("motor plate 1 holds:", PLATE_HOLD, flush=True)
    mine = [solids_nm for solids_nm in printed if not solids_nm.startswith(HIS)]
    for hp in [nm for nm in printed if nm.startswith(HIS)]:        # his mounts: their own mass and what they hold, on the part they sit on
        hm = holders(D, solids, mine, only=hp)
        if hp in hm:
            extra = sum(m for bn, (pn, m) in hold.items() if pn == hp)
            hold[hp] = (hm[hp][0], hm[hp][1] + extra)
    hold = {k: v for k, v in hold.items() if not v[0].startswith(HIS)}
    print("holders:", {k: v[0] for k, v in hold.items()}, flush=True)
    out0 = os.path.join(HERE, "topo", a.pas); os.makedirs(out0, exist_ok=True)
    pj = os.path.join(out0, "prep.json")
    summary = json.load(open(pj)).get("parts", {}) if (only and os.path.exists(pj)) else {}
    for key, name in keys.items():
        if only and key not in only:
            continue
        t1 = time.time()
        try:
            S, orig = part_setup(D, A, name, key, cases, keep_all, swap, rods_all, solids, hold)
        except Exception as e:                                         # noqa: BLE001
            import traceback; traceback.print_exc()
            summary[key] = dict(name=name, fail=f"{type(e).__name__}: {e}"); continue
        od = os.path.join(out0, key)
        js = write(S, od)
        to_tm(xf(orig, S.R)).export(os.path.join(od, "orig.stl"))
        js["orig_mm3"] = round(float(orig.volume()), 1)
        js["h"] = HSET.get(key) or h_of(key, js["env_mm3"])
        json.dump(js, open(os.path.join(od, "setup.json"), "w"), indent=1)
        summary[key] = dict(name=name, cases=len(js["cases"]), support=js["support"], drawn_mm3=js["drawn_mm3"], env_mm3=js["env_mm3"],
                            orig_mm3=js["orig_mm3"], case_names=[c["name"][:70] for c in js["cases"]], s=round(time.time() - t1, 1))
        print(key, {k: v for k, v in summary[key].items() if k != "case_names"}, flush=True)
    json.dump(dict(parts=summary, twins=TWIN_OF, his=HIS, wash_mm=WASH, govern=GOVERN, n_cases=len(cases), req=REQ,
                   landing=[dict(name=c["name"], g=round(c["g"], 2), h_cm=c.get("h_cm"), after_failure=c.get("after_failure"))
                            for c in cases if c["kind"] in ("drop", "landing", "hit")],
                   holders={k: v[0] for k, v in hold.items()}), open(pj, "w"), indent=1)


if __name__ == "__main__":
    main()
