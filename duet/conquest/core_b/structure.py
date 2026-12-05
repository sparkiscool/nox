"""The Conquest core's structure: a broad comparison of how the motors, ducts, pods and the side bumpers' hard points are held
(frame model frame3d.py, F; masses E). Common to every option: the pack tower (three collars on four 3 mm corner rods), the
duct rings (printed skins, bonded where two ducts meet: the junctions), two levels of 6 x 4 spines from the tower's collars to the
four junctions, the front pod (L2) and back pod (electronics) on two 6 x 4 spines each from their junctions, the side cameras on
printed brackets at the side junctions.

Cases (DEFAULT, from core A's set, duet/conquest/core/model.py, with Spark's 5 Dec side bumpers in place of landing plates):
  flight    13 N a motor along a thrust axis tilted 0 / 25 deg (8 headings), 0.25 N m yaw each, inertia relief; index <= 0.5
  bumper    711 N (E, the oil shocks bottomed: duet/research/offroad_suspension.md) into one side hard point at a time,
            in the side plane: straight in, 30 deg up, 30 deg down; inertia relief; index <= 0.5 (the bumpers' routine hits)
  handling  50 N at any outer node (junctions, splices, pods, motors), 6 directions, the tower held; index <= 1.0
  modes     free-free; a motor's mount: the lowest mode in which the motors carry 10 % of the kinetic energy, above 1.15 x the
            full-thrust 1P (175 Hz, duet/tests/motor_tables.json excitation) = 201 Hz, or below 0.85 x the hover 1P (DEFAULT: the
            band hover to full thrust 1P widened 15 %, the repo's research 3.3); the L2 and cameras >= 100 Hz (Spark's rule)
Wash: the length of every member inside a prop's disc (in plan, below the props) x its width; loss = 0.87 x blocked share
(drag Cd 1.2 at the wake's dynamic pressure 0.72 T / A a third of a diameter down, momentum theory, E).

    python3 -m duet.conquest.core_b.structure  -> results/structure.json
"""
import json, math, os, itertools
import numpy as np

from duet.conquest.core_b import geom as G
from duet.conquest.core_b import frame3d as F3
from duet.conquest.core_b import aero

HERE = os.path.dirname(os.path.abspath(__file__))
F_HIT, THRUST, YAW = 711.0, 13.0, 250.0                # N, N, N mm
LIM = dict(flight=0.5, bumper=0.5, handling=1.0)
MAX_1P = 175.0                                          # Hz (motor_tables.json, x2216_880_1045 excitation max_1P high end)
Z_RING = (G.Z_THROAT + G.Z_DBOT) / 2                    # -10, the duct section's middle
Z_TOP = 3.0                                             # upper spine level


def ring_section(lip=G.LIP, h=G.H_DUCT):
    """the duct skin as a curved beam: rectangles (radial y, vertical z): the skin and the lip as an L (E)"""
    R = [(1.0, 0.0, 2.0, h)]
    if lip > 0:
        R += [(1.0, h / 2 + lip * 0.3, 2.0, lip * 0.6), (lip * 0.55, h / 2 + lip - 1, lip * 0.9, 2.0)]
    A = sum(w * hh for _, _, w, hh in R)
    yc = sum(y * w * hh for y, _, w, hh in R) / A; zc = sum(z * w * hh for _, z, w, hh in R) / A
    Iz = sum(hh * w ** 3 / 12 + w * hh * (y - yc) ** 2 for y, _, w, hh in R)
    Iy = sum(w * hh ** 3 / 12 + w * hh * (z - zc) ** 2 for _, z, w, hh in R)
    cy = max(abs(y - yc) + w / 2 for y, _, w, _ in R); cz = max(abs(z - zc) + hh / 2 for _, z, _, hh in R)
    return dict(name="duct ring", E=F3.E_PCTG, G=F3.E_PCTG / 2.7, A=A, Iy=Iy, Iz=Iz, J=sum(max(w, hh) * min(w, hh) ** 3 / 3 for _, _, w, hh in R),
                c=max(cy, cz), cy=cy, cz=cz, strength=F3.S_PCTG, g_per_mm=0.0, carbon=False)


RING = ring_section()
VANE = F3.rect(8.0, 8.0, "printed vane 8 x 8")
SECS = {"6x4": F3.TUBE64, "3": F3.ROD3, "8x6": F3.TUBE86, "10x8": F3.TUBE108}

# masses (g, E; design.py carries the drawn ones)
M = dict(motor=81 + 10 + 4.19 + 14.0, duct=aero.duct_mass(G.RI, *aero.PICK[1:]), pack=475.0, collar=12.0, junction=14.0,
         splice=8.0, l2=230.0 + 48.0, back=262.0, camera=15.0 + 8.0)

OPTIONS = {
    "A1 X arms 6x4": dict(x="6x4"),
    "A2 X arms 8x6": dict(x="8x6"),
    "A3 X arms 10x8": dict(x="10x8"),
    "A4 X arms 3 mm": dict(x="3"),
    "B1 X 6x4 + struts to both junctions 3 mm": dict(x="6x4", junc="3"),
    "B2 X 6x4 + struts to both junctions 6x4": dict(x="6x4", junc="6x4"),
    "C1 X 6x4 + radial strut to the side splice 3 mm": dict(x="6x4", side="3"),
    "C2 X 6x4 + side and end splice struts 3 mm": dict(x="6x4", side="3", end="3"),
    "D1 grid 6x4 (junctions and splices, no X)": dict(junc="6x4", side="6x4", end="6x4"),
    "D2 grid 3 mm": dict(junc="3", side="3", end="3"),
    "D3 grid 8x6": dict(junc="8x6", side="8x6", end="8x6"),
    "E1 X 6x4 + under-brace 3 mm to the low collar": dict(x="6x4", under="3"),
    "E2 X 8x6 + under-brace 6x4": dict(x="8x6", under="6x4"),
    "E3 X 6x4 + under-brace 6x4 + junction struts 3 mm": dict(x="6x4", under="6x4", junc="3"),
    "E4 X 6x4 + under-brace 6x4 + junction struts 6x4": dict(x="6x4", under="6x4", junc="6x4"),
    "C3 X 6x4 + side and end struts 6x4": dict(x="6x4", side="6x4", end="6x4"),
    "C4 X 6x4 + under-brace 6x4 + side and end struts 3 mm": dict(x="6x4", under="6x4", side="3", end="3"),
    "C5 X 6x4 + under-brace 6x4 + side and end struts 6x4": dict(x="6x4", under="6x4", side="6x4", end="6x4"),
    "C6 X 8x6 + under-brace 6x4 + side and end struts 3 mm": dict(x="8x6", under="6x4", side="3", end="3"),
    "F1 ducts only: 3 printed vanes a motor": dict(vanes=True),
    "F2 ducts only + under-brace 6x4": dict(vanes=True, under="6x4"),
    "G1 X 8x6 + junction struts 6x4 + under-brace 6x4": dict(x="8x6", under="6x4", junc="6x4"),
}
POD_BRACES = {"P0 spines only": None, "P1 + braces to the end splices 3 mm": "3", "P2 + braces to the end splices 6x4": "6x4"}


def build(opt, pod="3", ring=RING, tower_rods="3"):
    f = F3.Frame()
    a = G.A
    zc = G.Z_COLLAR
    # the tower: collar centres (node 0 the mid collar, held in the static solves), corners at +-26
    for k in ("mid", "low", "top"):
        f.node(f"C_{k}", (0, 0, zc[k]), M["collar"], 30)
    pc = f.node("pack", (0, 0, (G.Z_PACK_BOT + G.Z_PACK_TOP) / 2), M["pack"], 45)
    for k in ("low", "top"):
        f.member("pack", f"C_{k}", F3.STIFF, f"pack seat {k}", sock=(False, False))
    for k in ("mid", "low", "top"):
        for i, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
            f.node(f"C_{k}_{i}", (26 * sx, 26 * sy, zc[k]), 0.0)
            f.member(f"C_{k}", f"C_{k}_{i}", F3.STIFF, f"collar {k}", sock=(False, False))
    for i in range(4):
        f.member(f"C_low_{i}", f"C_mid_{i}", SECS[tower_rods], f"tower rod {i} low")
        f.member(f"C_mid_{i}", f"C_top_{i}", SECS[tower_rods], f"tower rod {i} high")
    # duct rings: 16-gon each at the section's middle, shared junction nodes
    ring_nodes = {}
    for d, (mx, my) in enumerate(G.MOTORS):
        ids = []
        for q in range(16):
            th = 2 * math.pi * q / 16
            p = np.array([mx + G.A * math.cos(th), my + G.A * math.sin(th), Z_RING])
            hit = None
            for jn, (jx, jy) in G.J.items():
                if math.hypot(p[0] - jx, p[1] - jy) < 3.0:
                    hit = f"J_{jn}"
            if hit and hit in f.names:
                ids.append(f.idx(hit)); continue
            name = hit or f"R{d}_{q}"
            ids.append(f.node(name, p, M["duct"] / 16, 5))
        ring_nodes[d] = ids
        for q in range(16):
            f.member(ids[q], ids[(q + 1) % 16], ring, f"duct {d + 1} ring", sock=(False, False),
                     up=(0, 0, 1))
    # junction and splice feet / tops (printed blocks spanning the duct's depth)
    def block(base_name, xy, mass):
        bi = f.idx(base_name); f.mass[bi] += mass
        lo = f.node(base_name + "_foot", (xy[0], xy[1], G.Z_ARM), 0.0)
        hi = f.node(base_name + "_top", (xy[0], xy[1], Z_TOP), 0.0)
        f.member(bi, lo, F3.STIFF, base_name + " block", sock=(False, False))
        f.member(bi, hi, F3.STIFF, base_name + " block", sock=(False, False))
    for jn, xy in G.J.items():
        block(f"J_{jn}", xy, M["junction"])
    for d, (mx, my) in enumerate(G.MOTORS):
        for lab, qq in (("end", 0 if mx > 0 else 8), ("side", 4 if my > 0 else 12)):
            f.names[ring_nodes[d][qq]] = f"S{lab}{d}"
            block(f"S{lab}{d}", tuple(f.X[ring_nodes[d][qq]][:2]), M["splice"])
    # spines, two levels, tower to junctions (6 x 4)
    for i, jn in enumerate(("front", "left", "back", "right")):
        ci = {"front": (0, 3), "left": (0, 1), "back": (1, 2), "right": (2, 3)}[jn]
        jx, jy = G.J[jn]
        for lev, zk in (("foot", "mid"), ("top", "top")):
            sn = f.node(f"sp_{jn}_{lev}", (jx * 26 / a, jy * 26 / a, G.Z_ARM if lev == "foot" else Z_TOP), 0.0)
            for c in ci:
                f.member(f"C_{zk}_{c}", sn, F3.STIFF, "collar lug", sock=(False, False))
            f.member(sn, f"J_{jn}_{lev}", F3.TUBE64, f"spine {jn} {lev}")
    # motors
    mot = []
    for d, (mx, my) in enumerate(G.MOTORS):
        mf = f.node(f"Mf{d}", (mx, my, G.Z_ARM), 0.0)
        mc = f.node(f"M{d}", (mx, my, -24.0), M["motor"], 15)
        f.member(mf, mc, F3.STIFF, "motor mount", sock=(False, False))
        mot.append(mc)
        sx, sy = np.sign(mx), np.sign(my)
        cidx = {(1, 1): 0, (-1, 1): 1, (-1, -1): 2, (1, -1): 3}[(sx, sy)]
        if opt.get("x"):
            f.member(f"C_mid_{cidx}", mf, SECS[opt["x"]], f"arm {d + 1}")
        if opt.get("under"):
            f.member(f"C_low_{cidx}", mf, SECS[opt["under"]], f"under-brace {d + 1}")
        if opt.get("junc"):
            f.member(mf, f"J_{'front' if sx > 0 else 'back'}_foot", SECS[opt["junc"]], f"junction strut {d + 1} x")
            f.member(mf, f"J_{'left' if sy > 0 else 'right'}_foot", SECS[opt["junc"]], f"junction strut {d + 1} y")
        if opt.get("side"):
            f.member(mf, f"Sside{d}_foot", SECS[opt["side"]], f"side strut {d + 1}")
        if opt.get("end"):
            f.member(mf, f"Send{d}_foot", SECS[opt["end"]], f"end strut {d + 1}")
        if opt.get("vanes"):
            for q in ((8 if sx > 0 else 0), (12 if sy > 0 else 4), {(1, 1): 2, (-1, 1): 6, (-1, -1): 10, (1, -1): 14}[(sx, sy)]):
                rn = ring_nodes[d][q]
                vn = f.node(f"V{d}_{q}", (f.X[rn][0], f.X[rn][1], -30.0), 0.0)
                f.member(rn, vn, F3.STIFF, "vane root", sock=(False, False))
                f.member(vn, mc, VANE, f"vane {d + 1}", sock=(False, False))
    # pods
    for side, sgn, m in (("front", 1, M["l2"]), ("back", -1, M["back"])):
        px = sgn * (G.A + 140.0)
        pn = f.node(f"pod_{side}", (px, 0, -28.0), m, 40)
        for lev, z in (("foot", G.Z_ARM), ("top", Z_TOP)):
            pb = f.node(f"pod_{side}_{lev}", (sgn * (G.A + 95.0), 0, z), 0.0)
            f.member(pn, pb, F3.STIFF, f"{side} pod", sock=(False, False))
            f.member(f"J_{side}_{lev}", pb, F3.TUBE64, f"{side} pod spine {lev}")
        if pod:
            for d in range(4):
                if np.sign(G.MOTORS[d][0]) == sgn:
                    f.member(f"pod_{side}_foot", f"Send{d}_foot", SECS[pod], f"{side} pod brace {d + 1}")
    # side cameras on printed brackets at the side junctions
    for side, sgn in (("left", 1), ("right", -1)):
        cn = f.node(f"cam_{side}", (0, sgn * 225.0, -43.0), M["camera"], 15)
        f.member(f"J_{side}_foot", cn, F3.rect(10, 16, "camera bracket"), f"camera bracket {side}", sock=(False, False))
        f.member(f"J_{side}", cn, F3.rect(10, 16, "camera bracket"), f"camera bracket {side} upper", sock=(False, False))
    f.assemble()
    return f, mot


def hard_points(f):
    """the side bumpers' hard points: side splices top and foot, end splices top (y-facing), each with its inward normal"""
    hp = []
    for d, (mx, my) in enumerate(G.MOTORS):
        sy = np.sign(my)
        for lev in ("top", "foot"):
            hp.append((f"Sside{d}_{lev}", np.array([0, -sy, 0.0])))
        hp.append((f"Send{d}_top", np.array([0, -sy, 0.0])))
    return hp


def wash(f):
    """blocked share of the four discs (plan view, members under the props) and its loss (E)"""
    area = 0.0
    for e in f.el:
        if e["sec"] is F3.STIFF or e["sec"]["name"] in ("duct ring", "collar lug"):
            continue
        a, b = f.X[e["i"]], f.X[e["j"]]
        if max(a[2], b[2]) > -8:
            continue
        w = e["sec"].get("d", 8.0)
        t = np.linspace(0, 1, 200); P = a[None, :2] + t[:, None] * (b - a)[None, :2]
        inside = np.zeros(len(t), bool)
        for mx, my in G.MOTORS:
            r = np.hypot(P[:, 0] - mx, P[:, 1] - my)
            inside |= (r < G.R) & (r > 16.0)          # the motor's own shadow left out
        area += w * np.linalg.norm((b - a)[:2]) * inside.mean()
    share = area / (4 * math.pi * G.R ** 2)
    return share, 0.87 * share


def run(opt, pod="3", label=""):
    f, mot = build(opt, pod)
    res = dict(label=label)
    worst = {}
    # flight
    rows_all = []
    for th, ph in [(0, 0)] + [(25, p) for p in range(0, 360, 45)]:
        t = np.array([math.sin(math.radians(th)) * math.cos(math.radians(ph)), math.sin(math.radians(th)) * math.sin(math.radians(ph)), math.cos(math.radians(th))])
        Fe = {}
        for d, m in enumerate(mot):
            yaw = YAW * (1 if d in (0, 2) else -1)
            Fe[m] = np.r_[THRUST * t, 0, 0, yaw]
        u = f.solve(Fe)
        U = f.utils(u)
        w = max(U, key=lambda r: r["util"]); rows_all.append((w["util"], w, f"thrust {th} deg, heading {ph}"))
    w = max(rows_all, key=lambda r: r[0]); worst["flight"] = dict(index=round(w[0], 3), member=w[1]["label"], check=w[1]["check"], case=w[2])
    # bumper hits
    rows_all = []
    for name, nrm in hard_points(f):
        k = f.idx(name)
        for ang in (0, 30, -30):
            dvec = nrm * math.cos(math.radians(ang)) + np.array([0, 0, -1.0]) * math.sin(math.radians(ang))
            u = f.solve({k: F_HIT * dvec})
            U = f.utils(u)
            ww = max(U, key=lambda r: r["util"]); rows_all.append((ww["util"], ww, f"{name} {ang:+d} deg"))
    w = max(rows_all, key=lambda r: r[0]); worst["bumper"] = dict(index=round(w[0], 3), member=w[1]["label"], check=w[1]["check"], case=w[2])
    # handling
    rows_all = []
    outer = [n for n in f.names if n.startswith(("J_", "Sside", "Send", "pod_", "M")) and not n.startswith("Mf")]
    held = [f.idx(f"C_{k}") for k in ("mid",)]
    for n in outer:
        for dvec in np.vstack([np.eye(3), -np.eye(3)]):
            u = f.solve_held({f.idx(n): 50.0 * dvec}, held)
            U = f.utils(u)
            ww = max(U, key=lambda r: r["util"]); rows_all.append((ww["util"], ww, f"50 N at {n}"))
    w = max(rows_all, key=lambda r: r[0]); worst["handling"] = dict(index=round(w[0], 3), member=w[1]["label"], check=w[1]["check"], case=w[2])
    # modes
    fr, V, Md = f.modes(40)
    el = [x for x in fr if x > 1.0]
    res["first_elastic_hz"] = round(el[0], 1) if el else None
    res["motor_mount_hz"] = round(f.mode_of(mot, fr, V, Md, 0.10), 1)
    res["l2_hz"] = round(f.mode_of([f.idx("pod_front")], fr, V, Md, 0.10), 1)
    res["back_pod_hz"] = round(f.mode_of([f.idx("pod_back")], fr, V, Md, 0.10), 1)
    res["camera_hz"] = round(f.mode_of([f.idx("cam_left"), f.idx("cam_right")], fr, V, Md, 0.10), 1)
    sh, loss = wash(f)
    res["wash_blocked_pct"] = round(100 * sh, 2); res["wash_loss_pct"] = round(100 * loss, 2)
    res["members_g"] = round(f.member_mass_g(), 1)
    res["carbon_g"] = round(f.member_mass_g(carbon_only=True), 1)
    n_sock = sum(sum(e["sock"]) for e in f.el if e["sec"].get("carbon"))
    res["sockets"] = n_sock
    vanes = sum(1 for e in f.el if e["sec"] is VANE)
    res["frame_g"] = round(res["carbon_g"] + n_sock * (0.08 + 1.2) + vanes * 0.0 + f.member_mass_g() - res["carbon_g"], 1)
    res["worst"] = worst
    res["pass_strength"] = all(worst[k]["index"] <= LIM[k] for k in LIM)
    hover_1p = None
    res["pass_mount"] = res["motor_mount_hz"] >= 1.15 * MAX_1P
    res["pass_sensors"] = min(res["l2_hz"], res["camera_hz"]) >= 100.0
    res["pass"] = res["pass_strength"] and res["pass_mount"] and res["pass_sensors"]
    return res


def main():
    out = dict(tags="F frame model on C geometry, masses E", limits=LIM, mount_target_hz=round(1.15 * MAX_1P, 1),
               ring_section={k: round(v, 1) for k, v in RING.items() if isinstance(v, float)}, masses_g=M)
    rows = []
    for name, opt in OPTIONS.items():
        r = run(opt, "3", name); rows.append(r)
        print(f"{name[:52]:52s} fl {r['worst']['flight']['index']:.2f} bu {r['worst']['bumper']['index']:.2f} ha {r['worst']['handling']['index']:.2f} "
              f"mot {r['motor_mount_hz']:6.1f} L2 {r['l2_hz']:6.1f} cam {r['camera_hz']:6.1f} wash {r['wash_loss_pct']:.2f} carbon {r['carbon_g']:5.1f} "
              f"{'PASS' if r['pass'] else ''}  {r['worst']['bumper']['member']} / {r['worst']['flight']['member']}", flush=True)
    out["arms"] = rows
    json.dump(out, open(os.path.join(HERE, "results/structure.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
