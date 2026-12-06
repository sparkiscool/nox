"""V1's bought electronics models on V2's mounts (Spark 5 Dec 04:11Z: "make sure that the electronics match the v1 overseer like I
want the details on the electronics to be the same the pi dosent look the same on v1 and v2 right now").

The models are V1's own, copied (not imported) from Spark's noxen tools/bought_meshes.py (30 Oct and 15 Nov; that repo stays read
only and this one depends on no file outside it): the Pi 5 board with its ports, GPIO header, SoC, RAM and PMIC and the Active
Cooler (fins and fan) as its own part; the MicoAir 55A 4-in-1 (FETs, caps, pads, MCU) under the MicoAir743-Lite (USB-C, gyro, baro,
MCU, plug rows) on four posts; the ESC's electrolytic; the UBEC in heatshrink with its tails; the buck board; the XR2 with its
antenna; the MTF-02P face down; the DECXIN 2633V2 camera. Each *_v1() draws a model in V1's frame exactly as bought_meshes.py does
before its placement; each place function below sets it on V2's own mount (duet/overseer/elec_layout.py's places and posts,
unchanged). Where V2's mount differs from V1's the model is turned or moved to it, never the mount to the model; MOUNTS lists each
difference. Masses and CGs stay V2's (the design's balance and pack place do not move for a drawing).

  python3 duet/overseer/elec_v1_models.py      # prints each placed model's bounds (a quick look; the design draws them)
"""
import numpy as np
import manifold3d as mf

from duet.overseer import elec_layout as EL

PCB = 1.6
V1_COL, V1_COOLER = "#1c1c1c", "#b8bcc0"     # V1's colours (noxen systems/overseer.assembly.json): every board black, the cooler grey


# ---------------------------------------------------------------- V1's primitives (bought_meshes.py)
def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cbox(cx, cy, cz, lx, ly, lz):
    return box(cx - lx / 2, cx + lx / 2, cy - ly / 2, cy + ly / 2, cz - lz / 2, cz + lz / 2)


def cyl(x, y, z0, z1, r, n=48):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def cylx(x0, x1, y, z, r, n=48):
    return mf.Manifold.cylinder(x1 - x0, r, r, n).rotate([0, 90, 0]).translate([x0, y, z])


def union(ms):
    return mf.Manifold.batch_boolean(ms, mf.OpType.Add)


def rotz(m, deg):
    return m.rotate([0, 0, deg])


def frame(m, o, ex, ey, ez):
    """m drawn in a local frame (x, y, z) -> placed with axes ex, ey, ez at origin o"""
    T = np.array([[ex[0], ey[0], ez[0], o[0]], [ex[1], ey[1], ez[1], o[1]], [ex[2], ey[2], ez[2], o[2]]], float)
    return m.transform(T)


# ---------------------------------------------------------------- V1's models, in V1's frame
def camera_v1():
    """local x across, y up, z forward; lens glass front at z 0, board back at z -12"""
    bb = -12.0
    board = cbox(0, 0, bb + PCB / 2, 38, 38, PCB)
    holes = [cyl(sx * 14, sy * 14, bb - 1, bb + PCB + 1, 1.3) for sx in (-1, 1) for sy in (-1, 1)]
    holder = cbox(0, 0, bb + PCB + 3.5, 16, 16, 7.0)
    barrel = cyl(0, 0, bb + PCB + 7.0, -1.2, 6.0)
    ring = cyl(0, 0, -4.0, -1.2, 7.0, 24)
    glass_cut = cyl(0, 0, -0.5, 0.5, 4.0)
    front = cyl(0, 0, -1.2, 0.0, 6.0)
    plug = cbox(-6, 12, bb - 1.6, 9, 4, 3.2)
    chips = [cbox(0, -11, bb - 0.8, 7, 7, 1.6), cbox(9, 5, bb - 0.6, 5, 4, 1.2), cbox(-9, 6, bb - 0.6, 4, 4, 1.2)]
    return union([board, holder, barrel, ring, front, plug] + chips) - union(holes + [glass_cut])


def esc_v1(z0):
    """the 55A 4-in-1 (44 x 43.5) with its FETs, caps, pads and MCU, square (V1 turns the whole stack 45 deg), board underside z0"""
    esc = cbox(0, 0, z0 + PCB / 2, 44, 43.5, PCB)
    fets = [cbox(sx * 14, sy * 14, z0 + PCB + 0.9, 6.5, 5.0, 1.8) for sx in (-1, 1) for sy in (-1, 1)]
    caps = [cyl(sx * 17, 0, z0 + PCB, z0 + PCB + 3.4, 2.5) for sx in (-1, 1)]
    pads = [cbox(0, sy * 19, z0 + PCB + 0.3, 12, 4, 0.6) for sy in (-1, 1)]
    mcu = cbox(0, 6, z0 + PCB + 0.6, 7, 7, 1.2)
    holes = [cyl(sx * 15.25, sy * 15.25, z0 - 1, z0 + PCB + 1, 2.0) for sx in (-1, 1) for sy in (-1, 1)]
    return union([esc, mcu] + fets + caps + pads) - union(holes)


def fc_v1(z0, z1):
    """the MicoAir743-Lite (36 x 36) with USB-C, gyro, baro, MCU and plug rows, board underside z1, on V1's four M3 posts from the
    4-in-1's top (z0 + 1.6) up to it"""
    posts = [cyl(sx * 15.25, sy * 15.25, z0 + PCB, z1, 2.75, 6) for sx in (-1, 1) for sy in (-1, 1)]
    fc = cbox(0, 0, z1 + PCB / 2, 36, 36, PCB)
    usb = cbox(14, -12, z1 + PCB + 1.6, 9, 7.5, 3.2)
    gyro = cbox(0, 0, z1 + PCB + 0.5, 3, 3, 1.0); baro = cbox(-8, 8, z1 + PCB + 0.6, 3, 3, 1.2); mcu2 = cbox(6, 6, z1 + PCB + 0.6, 8, 8, 1.2)
    plugs = [cbox(-14, 0, z1 + PCB + 2.0, 4, 18, 4.0), cbox(0, 14, z1 + PCB + 2.0, 18, 4, 4.0), cbox(0, -14, z1 + PCB + 2.0, 14, 4, 4.0)]
    holes = [cyl(sx * 15.25, sy * 15.25, z0 - 1, z1 + PCB + 1, 2.0) for sx in (-1, 1) for sy in (-1, 1)]
    return union([fc, usb, gyro, baro, mcu2] + posts + plugs) - union(holes)


def esc_cap_v1():
    """Ø10 x 20 along x (x -62 to -42, axis y 0, z 51.6), two leads out its +x end"""
    return union([cylx(-62, -42, 0, 51.6, 5.0), cylx(-42, -38, 1.5, 48.5, 0.5, 12), cylx(-42, -38, -1.5, 48.5, 0.5, 12)])


def _pi_side_v1():
    """V1's USB-C and two micro HDMI on the board's long edge (y -28 in V1's frame), drawn 2.0 past it (E)"""
    x0, z0 = -53.5, 8.0
    return [cbox(x0 + 12, -28 + 1.5, z0 + PCB + 1.6, 9, 7, 3.2), cbox(x0 + 27, -28 + 1.5, z0 + PCB + 1.6, 7, 7, 3.2),
            cbox(x0 + 41, -28 + 1.5, z0 + PCB + 1.6, 7, 7, 3.2)]


def pi5_v1():
    """(board with its parts, the Active Cooler): ports edge x -53.5 (ports aft), board underside z 8.0"""
    x0, x1, z0 = -53.5, 31.5, 8.0
    board = box(x0, x1, -28, 28, z0, z0 + PCB)
    holes = [cyl(x, y, z0 - 1, z0 + PCB + 1, 1.35) for x in (-30, 28) for y in (-24.5, 24.5)]
    ports = [box(x0 - 3.0, x0 + 14.6, -28 + 47.0 - 6.55, -28 + 47.0 + 6.55, z0 + PCB, z0 + PCB + 15.6),
             box(x0 - 3.0, x0 + 14.6, -28 + 29.1 - 6.55, -28 + 29.1 + 6.55, z0 + PCB, z0 + PCB + 15.6),
             box(x0 - 3.0, x0 + 19.0, -28 + 10.2 - 7.7, -28 + 10.2 + 7.7, z0 + PCB, z0 + PCB + 13.5)]
    side = _pi_side_v1()
    gpio = box(x0 + 27.5, x0 + 78.5, 28 - 6.5, 28 - 1.5, z0 + PCB, z0 + PCB + 8.5)
    soc = cbox(x0 + 47, 3, z0 + PCB + 0.7, 15, 15, 1.4); ram = cbox(x0 + 47, -14, z0 + PCB + 0.6, 12, 12, 1.2)
    pmic = cbox(x0 + 70, 10, z0 + PCB + 0.5, 6, 6, 1.0)
    body = union([board, gpio, soc, ram, pmic] + ports + side) - union(holes)
    cx, cy, zc = x0 + 47.0, 0.0, z0 + PCB + 0.01
    base = cbox(cx, cy, zc + 1.5, 63.5, 42.5, 3.0)
    fins = [cbox(cx - 31.75 + 2.0 + i * 3.5, cy, zc + 3.0 + 5.35, 1.5, 42.5, 10.7) for i in range(18)]
    fan_house = cbox(cx + 14, cy, zc + 3.0 + 5.35, 32, 32, 10.7); fan_cut = cyl(cx + 14, cy, zc + 3.0, zc + 13.7 + 1, 14.5)
    hub = cyl(cx + 14, cy, zc + 4.0, zc + 12.5, 5.0)
    blades = union([rotz(cbox(0, 0, 0, 26, 3, 1.2), a) for a in range(0, 180, 36)]).translate([cx + 14, cy, zc + 8.5])
    cooler = union([base] + fins) - fan_cut
    cooler = union([cooler, fan_house - fan_cut, hub, blades])
    return body, cooler


def ubec_v1():
    """heatshrunk brick 48 x 20 x 8 along x, centre (58, -8, 11), tails out both x ends"""
    ubec = union([cbox(58, -8, 11.0, 44, 18, 8), cbox(58, -8, 11.0, 48, 20, 6)])
    return union([ubec, cylx(34, 36, -11, 11, 0.9, 12), cylx(34, 36, -5, 11, 0.9, 12), cylx(80, 84, -11, 11, 0.9, 12),
                  cylx(80, 84, -5, 11, 0.9, 12)])


def buck_v1():
    """board 20 x 16 at (45, 13), underside z 6.5: inductor, cap, IC, the two terminal strips at its x ends"""
    z = 6.5
    return union([cbox(45, 13, z + PCB / 2, 20, 16, PCB), cyl(49, 13, z + PCB, z + PCB + 5.0, 4.0), cyl(39, 9, z + PCB, z + PCB + 5.5, 2.0),
                  cbox(39, 17, z + PCB + 0.6, 5, 4, 1.2), cbox(36.5, 13, z + PCB + 1.0, 3, 10, 2.0), cbox(53.5, 13, z + PCB + 1.0, 3, 10, 2.0)])


def rx_v1():
    """board 12 x 16 x 1 flat at (-24, 32), underside z 46.6, the ceramic antenna stub up at its y 40 end"""
    z = 46.6
    return union([cbox(-24, 32, z + 0.5, 12, 16, 1.0), cbox(-24, 32, z + 1.0 + 1.0, 5, 5, 2.0), cbox(-24, 26, z + 1.0 + 0.6, 8, 3, 1.2),
                  cylx(-25, -23, 40, z + 1.0, 0.5, 12), cyl(-24, 40, z + 1.0, z + 6.0, 0.5, 12)])


def flow_v1():
    """MTF-02P face down at (94, 0), board back (top) at z -4.6: ToF block and windows, lens module, SH1.0 socket at its -x end"""
    zt = -4.6
    board = cbox(94, 0, zt - 0.5, 21.6, 16, 1.0)
    tof = cbox(98.0, 4.3, zt - 1.0 - 2.75, 6.8, 6.0, 5.5)
    tofw = [cyl(x, 4.3, zt - 1.0 - 5.5 - 0.3, zt - 1.0 - 5.5 + 1.5, 1.3, 24) for x in (96.3, 99.7)]
    lensm = cbox(98.0, -2.5, zt - 1.0 - 1.75, 7.0, 7.0, 3.5); barrel = cyl(98.0, -2.5, zt - 1.0 - 4.5, zt - 1.0 - 3.5, 2.5, 32)
    sock = cbox(94 - 10.8 + 2.0, 0, zt - 1.0 - 1.6, 6.0, 6.0, 3.2)
    chips = [cbox(91, 0, zt - 1.0 - 0.6, 4, 4, 1.2), cbox(100, -6, zt - 1.0 - 0.4, 2, 3, 0.8)]
    return union([board, tof, lensm, barrel, sock] + chips) - union(tofw + [cyl(98.0, -2.5, zt - 1.0 - 4.6, zt - 1.0 - 4.0, 1.5, 24)])


# ---------------------------------------------------------------- on V2's mounts
X, Y, Z = np.eye(3)


def pi5(z_board=EL.Z_PI):
    """(board, cooler) on V2's four posts: ports edge at PI_X0 facing PI_DIR (V1's face aft, so V2's forward ports turn it 180 deg)"""
    body, cooler = pi5_v1()
    if EL.PI_DIR > 0:
        o, ex, ey = [EL.PI_X0 - 53.5, 0.0, z_board - 8.0], -X, -Y
    else:
        o, ex, ey = [EL.PI_X0 + 53.5, 0.0, z_board - 8.0], X, Y
    return frame(body, o, ex, ey, Z), frame(cooler, o, ex, ey, Z)


def pi_side_jacks(z_board=EL.Z_PI):
    """the USB-C and micro HDMI bounds on V2's posts, [(lo, hi)] (the core's +y wall relief, 5 Dec)"""
    if EL.PI_DIR > 0:
        o, ex, ey = [EL.PI_X0 - 53.5, 0.0, z_board - 8.0], -X, -Y
    else:
        o, ex, ey = [EL.PI_X0 + 53.5, 0.0, z_board - 8.0], X, Y
    out = []
    for s in _pi_side_v1():
        b = np.asarray(frame(s, o, ex, ey, Z).bounding_box(), float)
        out.append((b[:3].tolist(), b[3:].tolist()))
    return out


def power_board():
    """V1's 55A 4-in-1 on V2's studs (30.5 square, the stack's centre at x 0), its underside on the shelf's 3.0 insert bosses (Z_PB), with
    V1's four posts up to the FC (V2's 10 standoffs and grommets: 11.0 tall, V1's 7.9); the posts go with the 4-in-1 so the two rows
    do not overlap (V1's one stack part holds both; its posts run 28 mm3 into the 4-in-1's FETs)"""
    z0, z1 = EL.Z_PB, EL.Z_FC
    posts = [cyl(sx * 15.25, sy * 15.25, z0 + PCB, z1, 2.75, 6) for sx in (-1, 1) for sy in (-1, 1)]
    holes = [cyl(sx * 15.25, sy * 15.25, z0 - 1, z1 + 0.01, 2.0) for sx in (-1, 1) for sy in (-1, 1)]
    return union([esc_v1(z0)] + posts) - union(holes)


def fc():
    """V1's FC on V2's studs: its underside at Z_FC"""
    z1 = EL.Z_FC
    full = fc_v1(EL.Z_PB, z1)
    return full - box(-30, 30, -30, 30, EL.Z_PB - 2, z1)          # V1's posts stay with the 4-in-1 (power_board)


def _on(lo, hi, m, o_v1, ex, ey, ez, at):
    """model m with its V1 point o_v1 mapped to `at` and its axes to ex, ey, ez (x the V2 shelf box (lo, hi) is the mount)"""
    R = np.column_stack([ex, ey, ez]).astype(float)
    t = np.asarray(at, float) - R @ np.asarray(o_v1, float)
    T = np.c_[R, t]
    return m.transform(T)


def esc_cap(lead_end=+1):
    """the cap along y in V2's shelf box (V1 lays it along x), the body centred in the box, its leads out the +y (lead_end 1) or the
    -y end (lead_end -1)"""
    lo, hi = EL.shelf_box("ESC cap")
    at = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2] + 5.0]
    ex = Y * lead_end; ey = np.cross(Z, ex)
    return _on(lo, hi, esc_cap_v1(), [-52.0, 0.0, 51.6], ex, ey, Z, at)


def ubec(tail_end=+1):
    """the brick across the shelf's front bay (V2 crosswise, V1 along x), on the shelf, its long tails out the +y (1) or -y end"""
    lo, hi = EL.shelf_box("UBEC 5 V")
    at = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2] + 4.0]
    ex = Y * tail_end; ey = np.cross(Z, ex)
    return _on(lo, hi, ubec_v1(), [58.0, -8.0, 11.0], ex, ey, Z, at)


def buck(z0=None, turn=+1):
    """the board in V2's floor bay (16 along x, 20 along y: V1's turned 90 deg), its underside on the bay's floor"""
    zb = (EL.FLOOR_Z0 + EL.FLOOR_T - EL.BUCK_SINK) if z0 is None else z0
    ex = Y * turn; ey = np.cross(Z, ex)
    return _on(None, None, buck_v1(), [45.0, 13.0, 6.5], ex, ey, Z, [41.0, 0.0, zb])


def rx():
    """on its side in V2's front -y strip (16 along x, 6 along y, 12 tall): the board's back on the strip's +y face, the parts and
    the antenna out toward the open -y side, the antenna at the rear end"""
    lo, hi = EL.shelf_box("RX XR2")
    # V1 x (12, across) -> up, V1 y (16, along) -> -x, V1 z (out of the parts' face) -> -y (det +1: (Z x -X) . -Y = 1); V1's corner
    # (x -30, y 24, the board's underside) on the strip's (x high, y high, the shelf)
    return _on(lo, hi, rx_v1(), [-30.0, 24.0, 46.6], Z, -X, -Y, [hi[0], hi[1], lo[2]])


def flow(z0):
    """face down in V2's clip under the floor (the board's back 0.3 under the floor, z0), turned 180 deg so its plug faces the clip's
    nose notch (V1's clip v3 takes it out the tail)"""
    fc_ = EL.FLOW_C
    return _on(None, None, flow_v1(), [94.0, 0.0, -4.6], -X, -Y, Z, [fc_[0], fc_[1], z0 - 0.3])


def camera(cm, cam_front):
    """V1's camera on V2's node: the board's front face on V2's (cam_front behind the view apex c), V1's frame for its front cameras
    (local x = up x forward)"""
    a = np.asarray(cm["a"], float); s = np.cross(Z, a); s /= np.linalg.norm(s); up = np.cross(a, s)
    o = np.asarray(cm["c"], float) + a * (10.4 - cam_front)
    return frame(camera_v1(), o, np.cross(up, a), up, a)


# ---------------------------------------------------------------- every mount that differs from V1's (the report lists them)
MOUNTS = [
    ("Pi 5 + Active Cooler", "turned 180 deg (ports forward, V1 aft), on V2's four Ø7 x 8.5 posts (V1 8 over the plate); the GPIO "
     "header on the -y edge and the USB-C and micro HDMI on +y (V1 the other way round)"),
    ("Pi 5 Active Cooler (fins and fan)", "with the Pi (V1's place on the board, 47 from the ports edge; V2's envelope had it 2 past "
     "the SoC end)"),
    ("power board (V1: the 55A 4-in-1 of the FC stack)", "square on V2's studs (V1 turned 45 deg), its underside on the shelf's "
     "3.0 insert bosses (V1 on the hub deck); V2 keeps its 60 x 60 x 10 keep-out (the board not on hand) as a ghost"),
    ("FC MicoAir743-Lite", "square (V1 45 deg), 11.0 over the 4-in-1's top on 10 standoffs and grommets (V1 7.9 posts)"),
    ("ESC cap", "along y on the shelf behind the power board (V1 along x on the top plate behind the ESC)"),
    ("UBEC 5 V", "crosswise in the shelf's front bay (V1 along x in its bay ahead of the Pi on the hub deck)"),
    ("buck 12 V", "turned 90 deg in the floor's bay under the Pi's front, sunk 1.5 (V1 along x on the hub deck)"),
    ("RX XR2", "on its side in the front bay's -y strip, antenna out the open -y side (V1 flat on the top plate beside the stack)"),
    ("flow MTF-02P", "in Spark's clip v1 at (56, 0) under the floor, turned 180 deg so the plug faces the clip's nose notch (V1 at "
     "(94, 0) in his clip v3, plug aft)"),
    ("camera left / right / rear", "on V2's nodes CML / CMR / CMB at their view apexes (V1 on the head mount and node 21), the board "
     "on four Ø12 x 8 bosses (V1 Ø5.6 posts)"),
]


if __name__ == "__main__":
    def bb(m):
        b = np.asarray(m.bounding_box(), float); return np.round(b[:3], 1).tolist(), np.round(b[3:], 1).tolist()
    b, c = pi5()
    for nm, m in (("pi body", b), ("cooler", c), ("power board", power_board()), ("fc", fc()), ("cap", esc_cap()), ("ubec", ubec()),
                  ("buck", buck()), ("rx", rx()), ("flow", flow(EL.FLOOR_Z0))):
        print(nm, bb(m), round(m.volume(), 1))
