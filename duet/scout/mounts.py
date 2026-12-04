"""Step 16, electronics mounts (Spark 3 Dec: "make sure all the electronics are actually mountable"): the drawn mounts the
Scout's design.py adds to the core, the pods, the head and the boom, and the list of every screw with the room its head and
its driver need (duet/scout/screwcheck.py probes that list on the built meshes).

Sizes: dimensions.md M and A (bought parts), the Radxa from section H, the SG90 from Spark's own head library (the DORHEA SG90,
Amazon B0DFKPVRC2, the one he bought: "typical drawing and the DORHEA listing", E), the rest E and flagged where they are drawn.
Units mm, x nose, y left, z up.
"""
import numpy as np

from duet.lib import geom as G

# ---- fasteners (E unless the parts list says on hand): name -> (head diameter, head height, grams each)
HW = {
    "M2 x 6 SHCS": (3.8, 2.0, 0.33), "M2 x 6 washer 6 x 0.5": (6.0, 0.5, 0.10), "M3 x 10 SHCS": (5.5, 3.0, 1.10),
    "M3 heat-set insert": (4.0, 5.7, 0.35), "M2 x 6 pan head": (3.5, 1.3, 0.25), "M2.5 x 8 pan head": (4.5, 1.6, 0.45),
    "M3 x 6 SHCS": (5.5, 3.0, 0.75), "M1.6 x 6 self-tapping": (3.0, 1.0, 0.08), "SG90 ear self-tapper (bag)": (4.0, 1.2, 0.20),
    "SG90 horn screw (bag)": (3.5, 1.2, 0.10), "M2 x 4 camera side screw": (3.8, 1.3, 0.20), "2.5 mm zip tie": (0.0, 0.0, 0.30),
    "M2.5 x 6 pan head": (5.0, 1.75, 0.35),        # ISO 7045 (E)
    "M3 x 8 SHCS": (5.5, 3.0, 0.85),               # ISO 4762: O5.5 x 3.0, 2.5 key (research scout_parts_maker 12)
    "M3 x 10 button": (5.7, 1.65, 0.80),           # ISO 7380: O5.7 x 1.65, 2.0 key (the same)
    "M2 x 4 button (ISO 7380)": (3.5, 1.3, 0.17),  # the domes' centre screw (bumper study S2): 1.3 key (E)
    "M2 washer 8 x 0.6": (8.0, 0.6, 0.22),         # wide steel washer under it (E)
    "M2 brass insert 3.0": (3.2, 3.0, 0.10),       # heat-set, 3.0 long, 3.2 x 4.0 pilot (E); the three 0.49 g (bumper.SCREWS)
    "M3 x 8 button (ISO 7380)": (5.7, 1.65, 0.65), # the v2 domes' centre screw (duet/bumpers/interface.json): 2.0 key (E)
    "M3 washer 12 x 1": (12.0, 1.0, 0.82),         # steel, 12 x 3.2 x 1.0 (E: 7.85 g/cm3), the v2 domes' washer
}
TOOL_D, TOOL_L = 4.0, 60.0                # the motor screws' driver path: 4 across, 60 long (a 1.5 hex key, Spark 3 Dec)
ACCESS = {"M1.6": 17.0, "M2": 17.0, "M2.5": 20.0, "M3": 22.0}   # straight key room over a head (research 12: about 17 over an M2,
                                                                # 22 over an M3; M2.5 between, E): the other screws' required path


def obox(o, ex, ey, ez, lo, hi):
    """a box [lo, hi] in the frame (ex, ey, ez) at o"""
    R = np.column_stack([np.asarray(ex, float), np.asarray(ey, float), np.asarray(ez, float)])
    return G.box(lo, hi).transform(G._affine(R, np.asarray(o, float)))


def screw(name, part, seat, axis, kind, tool=True, excl=(), note="", washer=None, length=TOOL_L, clamps=(), squeeze=0.0):
    """one screw: `seat` the point where its head (or its washer) bears, `axis` the direction it goes in (head to tip); the
    head room is a cylinder from the seat back along -axis, the driver's path goes on from the head's top for `length`.
    `clamps`: the parts the screw clamps under its washer with a designed squeeze (`squeeze` mm over the seat before it is
    tightened, as the v2 domes' TPU shelf, 0.2): their head room starts that far back from the seat (the driver's path does not
    change)"""
    d, h, g = HW[kind]
    if washer:
        wd, wt, _ = HW[washer]
    else:
        wd, wt = 0.0, 0.0
    return dict(name=name, part=part, seat=[round(float(v), 3) for v in seat], axis=[round(float(v), 4) for v in np.asarray(axis, float) / np.linalg.norm(axis)],
                kind=kind, washer=washer, head_d=max(d, wd), head_h=round(h + wt, 2), tool=tool, tool_d=TOOL_D, tool_l=length,
                exclude=list(excl), note=note, **(dict(clamps=list(clamps), squeeze=round(float(squeeze), 3)) if clamps else {}))


# ---- motor pads: the bolt pattern turned on the pad to keep each screw's driver path clear of the pod's sockets and rods
def pad_angle(mc, hub, members, R=8.49, step=0.5):
    """members: (unit direction, collar radius, collar length, rod radius, length) from the hub; the pattern angle (deg, the
    first hole's angle about the motor's axis) that keeps the four driver paths (4 across, straight down from the pad) the
    farthest from every collar and rod in plan, and that least margin (mm)"""
    best = (-1e9, 0.0)
    for th in np.arange(0.0, 90.0, step):
        worst = 1e9
        for k in range(4):
            a = np.radians(th + 90.0 * k)
            q = np.asarray(mc[:2], float) + R * np.array([np.cos(a), np.sin(a)])
            for w, rc, Lc, rr, L in members:
                u = np.asarray(w[:2], float)
                if np.linalg.norm(u) < 1e-9:
                    continue
                for r_, l_ in ((rc, Lc), (rr, L)):
                    a_, b_ = np.asarray(hub[:2], float), np.asarray(hub[:2], float) + u * l_
                    ab = b_ - a_; t = np.clip(np.dot(q - a_, ab) / max(np.dot(ab, ab), 1e-12), 0, 1)
                    worst = min(worst, float(np.linalg.norm(q - (a_ + t * ab))) - r_ - TOOL_D / 2)
        if worst > best[0]:
            best = (worst, float(th))
    return best[1], round(best[0], 3)


# ---- the SG90 (DORHEA, B0DFKPVRC2), Spark's head library numbers (noxen parts/scout_v5_head_lib.py, E): in its own frame,
# shaft along +y on the tilt axis, its long side along z
SG = dict(x=6.25, body_z=(-16.4, 6.0), body_y=22.8, tab_z=(-21.2, 11.6), tab_y=(6.0, 8.5), holes=27.7, zc=-5.2, spline_r=2.4)
HORN = dict(hub_r=3.5, arm_w=6.6, arm_t=1.5, arm_r=16.0, reach=4.2)   # single-arm horn: hub O7, arm 6.6 x 1.5 to r 16, its
                                                                      # arm's outer face 4.2 off the output face (E)
CH, CHW, ARM_P = 1.0, 7.6, 3.9          # the horn's channel in the +y arm (1.0 deep, 7.6 wide), that arm's thickness (Spark's)
SO = 20.6                               # the cradle's outer faces (the case 36 wide + 0.6 a side + 2.0 rails)
YS = SO - ARM_P + CH - HORN["reach"]    # 13.5: the SG90's output face
YB = YS - SG["body_y"]                  # -9.3: its back
CLR = 0.3
RT = 3.6                                # the cradle's bar over the case and its two posts (the arms' joint), thick
NOD = (-20.0, 45.0)                     # the camera's nod range (Spark's v5 head: -20 .. +45, + up, parked level)


def sg90(t):
    """the SG90 posed: body, tabs, the output boss (E) round the spline; t = the tilt axis point (x, 0, z)"""
    x0, (z0, z1), (a0, a1), (ty0, ty1) = SG["x"], SG["body_z"], SG["tab_z"], SG["tab_y"]
    tx, tz = t[0], t[2]
    body = G.box([tx - x0, YB, tz + z0], [tx + x0, YS, tz + z1])
    tabs = G.box([tx - x0, YS - ty1, tz + a0], [tx + x0, YS - ty0, tz + a1])
    return G.union([body, tabs])


def horn(t, ys=YS):
    """the horn on the spline, its arm down (-z in the cradle at nod 0: up, its tip stood 10 from the front prop disc), riding in
    the +y arm's channel"""
    tx, tz = t[0], t[2]
    a = SO - ARM_P + CH                                 # 17.7: the arm's outer face, on the channel's floor
    return G.union([G.cyl([tx, ys + 0.25, tz], [tx, a, tz], HORN["hub_r"]),
                    G.box([tx - HORN["arm_w"] / 2, a - HORN["arm_t"], tz - HORN["arm_r"]], [tx + HORN["arm_w"] / 2, a, tz]),
                    G.cyl([tx, a - 0.01, tz], [tx, a + 1.4, tz], 2.0)])   # the centre screw's head in the arm's slot


def head(H, CAM, cols, rod_tie):
    """the head frame (fixed: boom and truss sockets, the SG90's two ear bosses, the idler's journal) and the camera cradle
    (tilts: rails each side of the case, the horn's arm (+y) and the idler's arm (-y)); returns the solids, the screws and the
    geometry the checks read"""
    tx, zc = H["tilt_x"], CAM["zc"]
    t = np.array([tx, 0.0, zc])
    cx0, cx1 = CAM["x1"] - CAM["L"], CAM["x1"]
    xr = H["xr"]
    x0b, (z0b, z1b), (a0, a1) = SG["x"], SG["body_z"], SG["tab_z"]
    zf1 = zc + a0 - CLR                                  # the floor's top, under the lower ear
    zf0 = zf1 - 2.2
    yj0, yj1 = -13.4, YB - CLR                           # the journal wall behind the SG90's back
    ye = YS - SG["tab_y"][1] - CLR                       # the ear bosses' face, 0.3 behind the ears
    hl = SG["zc"] - SG["holes"] / 2; hu = SG["zc"] + SG["holes"] / 2    # the ear holes (z off the axis): -19.05, 8.65
    frame = G.union([c for c, _ in cols] + [rod_tie,
        G.rbox([xr, -8.0, zf0], [xr + 5.0, 8.0, H["zb"] + 5.0], 1.5),                         # rear wall: boom collar to the floor
        G.rbox([xr, yj0, zf0], [tx + x0b + CLR, YS - 0.3, zf1], 1.0),                        # floor under the SG90
        G.rbox([xr, yj0, zf0], [tx + 4.7, yj1, zc + a1 + 0.4], 1.0),                         # journal wall (the idler's bore)
        G.rbox([tx - x0b, yj0, zc + z0b - 0.3 - 4.8], [tx + x0b, ye, zc + z0b - CLR], 1.0),     # lower ear boss, under the body
        G.rbox([tx - x0b, yj0, zc + z1b + CLR], [tx + x0b, ye, zc + a1 + 0.4], 1.0),           # upper ear boss, over the body
    ])
    pil = [G.hull([G.cyl([tx, ye + 0.5, zc + h_ + d_], [tx, ye - 10.0, zc + h_ + d_], 0.8) for d_ in (-0.5, 0.5)])
           for h_ in (hl, hu)]                   # tap 1.6 for the ear self-tappers, slotted +-0.5 along z (clones: 27.2 to 28 apart)
    journal = G.cyl([tx, yj0 - 1.0, zc], [tx, yj1 + 1.0, zc], 1.65)                          # 3.3: the M3 turns free in it
    frame = G.diff(frame, [b_ for _, b_ in cols] + pil + [journal])
    # the cradle
    yi = SO - 2.0                                       # 18.6: the rails' inner faces (0.6 a side)
    zr = 7.0                                            # the rails' half height
    plus = G.union([G.rbox([tx - 6.0, SO - ARM_P, zc - 6.0], [cx0, SO, zc + 6.0], 1.0),         # +y arm, axis to the case's back
                    G.rbox([tx - 6.5, SO - ARM_P, zc - HORN["arm_r"] - 2.5], [tx + 6.5, SO, zc + 6.0], 1.0),   # its paddle over the horn's
                                     # arm, hanging down (2.7 a side of the channel: at 1.2 the gate read a neck; up, it stood 7.5 off the prop disc)
                    G.rbox([cx0 - 1.0, yi, zc - zr], [cx0 + 16.0, SO, zc + zr], 1.0)])          # +y rail along the case
    minus = G.union([G.rbox([tx - 6.0, -SO, zc - 6.0], [cx0, -(SO - ARM_P), zc + 6.0], 1.0),
                     G.cyl([tx, -(SO - ARM_P) + 0.01, zc], [tx, -13.9, zc], 6.0),              # idler boss, 0.5 off the journal wall
                     G.rbox([cx0 - 1.0, -SO, zc - zr], [cx0 + 16.0, -yi, zc + zr], 1.0)])
    a = SO - ARM_P + CH
    chan = [G.box([tx - CHW / 2, SO - ARM_P - 0.5, zc - HORN["arm_r"] - 0.6], [tx + CHW / 2, a, zc]),
            G.cyl([tx, SO - ARM_P - 0.5, zc], [tx, a, zc], CHW / 2),
            G.cyl([tx, a - 0.1, zc], [tx, SO + 1.0, zc], 2.3)]                                  # the centre screw's head, reached from +y
    hs = [G.cyl([tx, a - 0.5, zc - r_], [tx, SO + 1.0, zc - r_], 0.95) for r_ in (10.0, 14.0)]   # the horn screws, 1.9 free
    slots = [G.hull([G.cyl([x_, sy * (yi - 0.5), zc], [x_, sy * (SO + 0.5), zc], 1.2) for x_ in (cx0 + 5.0, cx0 + 12.0)])
             for sy in (1, -1)]                                                                # the case's own side screws (E)
    tap = G.cyl([tx, -SO - 1.0, zc], [tx, -13.0, zc], 1.3)                                     # M3 tap 2.6 in the idler boss
    # a bar over the case on two gusseted posts joins the two arms: one print, the tilt axis true. Over the case, not under it
    # (under it, it swung into the frame's floor past 25 deg nose down). The bar 7.5 ahead of the case's back: behind it (posts
    # behind the case, in line with the arms) its top corners stood 8.8 off the front prop discs (rule 12). Beside the case there
    # is only the rail's 2.0 (0.6 clear of the case to SO), and the gate's neck rule fails a 3.9 arm hanging on 2.0 (2.4 level),
    # so each arm reaches the bar through 4.0: a band along the rail's top, 2.0 outboard of it (from 8 behind the case's back,
    # over the arm, to the post; 1.0 over the case's side screws' heads and drivers), and the post and the bar's ends the same
    # 4.0 out to SO + 2 (that far forward they stay 12 off the discs)
    zs = zc + CAM["H"] / 2 + 0.3
    xb0, SB = cx0 + 7.5, SO + 2.0
    strap = []
    for sy in (1, -1):
        lo_, hi_ = sorted([sy * yi, sy * SB])
        strap += [G.rbox([cx0 - 8.0, lo_, zc + 3.0], [xb0 + RT + 3.0, hi_, zc + zr], 0.8),
                  G.hull([G.box([cx0 + 1.0, lo_, zc + zr - 2.0], [xb0 + RT + 3.0, hi_, zc + zr]),
                          G.box([xb0, lo_, zs], [xb0 + RT, hi_, zs + RT])])]
    strap.append(G.rbox([xb0, -SB, zs], [xb0 + RT, SB, zs + RT], 1.0))
    cradle = G.diff(G.union([plus, minus] + strap), chan + hs + slots + [tap])
    servo = sg90(t)
    hn = horn(t)
    scr = [screw("SG90 ear, lower", "head frame", [tx, YS - SG["tab_y"][0], zc + hl], [0, -1, 0], "SG90 ear self-tapper (bag)",
                 excl=["camera cradle", "SG90 horn (E)"], length=ACCESS["M2"], note="through the lower ear into the boss under the body (tap 1.6)"),
           screw("SG90 ear, upper", "head frame", [tx, YS - SG["tab_y"][0], zc + hu], [0, -1, 0], "SG90 ear self-tapper (bag)",
                 excl=["camera cradle", "SG90 horn (E)"], length=ACCESS["M2"], note="through the upper ear into the boss over the body"),
           screw("horn centre", "SG90 horn (E)", [tx, a + 1.4, zc], [0, -1, 0], "SG90 horn screw (bag)", excl=["camera cradle", "SG90 horn (E)"], length=ACCESS["M2"],
                 note="on the bench (assembly step 1), reached again through the arm's 4.6 hole"),
           screw("horn to arm, inner", "camera cradle", [tx, SO, zc - 10.0], [0, -1, 0], "M1.6 x 6 self-tapping", excl=["camera cradle"], length=ACCESS["M1.6"]),
           screw("horn to arm, outer", "camera cradle", [tx, SO, zc - 14.0], [0, -1, 0], "M1.6 x 6 self-tapping", excl=["camera cradle"], length=ACCESS["M1.6"]),
           screw("idler", "camera cradle", [tx, -SO, zc], [0, 1, 0], "M3 x 6 SHCS", excl=["camera cradle"], length=ACCESS["M3"],
                 note="threads into the -y arm's boss (tap 2.6), turns free in the frame's 3.3 journal"),
           screw("camera side, left", "camera cradle", [cx0 + 8.5, SO, zc], [0, -1, 0], "M2 x 4 camera side screw", excl=["camera cradle"], length=ACCESS["M2"],
                 note="the case's own side screw (E: its holes are not published) through the rail's slot"),
           screw("camera side, right", "camera cradle", [cx0 + 8.5, -SO, zc], [0, 1, 0], "M2 x 4 camera side screw", excl=["camera cradle"],
                 length=ACCESS["M2"])]
    info = dict(tilt_axis=[round(float(v), 2) for v in t], output_face_y=round(YS, 2), servo_back_y=round(YB, 2), nod_deg=list(NOD),
                ear_holes_z=[round(zc + hl, 2), round(zc + hu, 2)], horn_screws_z=[round(zc - 10.0, 2), round(zc - 14.0, 2)], horn_arm="down",
                case_back_from_axis=round(cx0 - tx, 2), servo_front_from_axis=SG["x"],
                sg90=dict(SG, src="Spark's head library (noxen parts/scout_v5_head_lib.py): the DORHEA SG90 listing and the typical drawing (E)"),
                horn=dict(HORN, src="the same (E): single-arm horn from its bag"))
    return frame, cradle, servo, hn, scr, info


def nod_sweep(frame, servo, cradle, camera, hn, t, rng=NOD, step=5.0):
    """the cradle, the camera and the horn turned about the tilt axis through the nod range: the overlap (mm3) with the head
    frame and the SG90 at each angle (0: they clear)"""
    fixed = G.union([frame, servo])
    moving = G.union([cradle, camera, hn])
    out = []
    for d in np.arange(rng[0], rng[1] + 1e-6, step):
        a = -np.radians(d)                               # v5's sign (tools/scout_v5_shape.NOD: + up): -20 nose down .. +45 nose up
        R = np.array([[np.cos(a), 0.0, np.sin(a)], [0.0, 1.0, 0.0], [-np.sin(a), 0.0, np.cos(a)]])
        tt = np.asarray(t, float)
        m = moving.transform(G._affine(R, tt - R @ tt))
        out.append((round(float(d), 1), round(float((m ^ fixed).volume()), 2)))
    return out
