"""Builds the v2 bumper print files, coupons, pictures and results from duet/bumpers/print_v2/choice.json (written by hand
from the sweeps, runs/v2/*.jsonl): every STL through nox/solid_check.py (the gate), one picture per print file, the section of
each drone's foot on its node face, the landing chart and the shape comparison. Run from the repo root:

    python3 duet/bumpers/v2build.py [--no-land]
"""
import json, math, os, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

from duet.bumpers import v2 as V, v2pics as P, rdome as RD  # noqa: E402
from duet.lib import geom as G  # noqa: E402

OUT = os.path.join(HERE, "print_v2")
PICS = os.path.join(OUT, "pics")
BRASS = (196, 160, 60)


def gate(path):
    r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), path], capture_output=True, text=True)
    line = (r.stdout.strip().splitlines() or ["?"])[-1]
    return "PASS" if " PASS " in line + " " and r.returncode == 0 else "FAIL", line[:300]


def save(m, path):
    G.save(m, path)
    return path


def tm(m):
    return G.to_trimesh(m)


def shift(m, dz=0.0, dx=0.0):
    return m.translate([dx, 0.0, dz])


def inserts(drone):
    pts = [(0.0, 0.0)] if drone == "scout" else [(V.OS["screw_x"], 0.0), (-V.OS["screw_x"], 0.0)]
    return [G.diff(G.cyl([x, y, -5.7], [x, y, 0.0], 2.3, seg=32), [G.cyl([x, y, -6], [x, y, 1], 1.5, seg=24)]) for x, y in pts]


def screws(drone):
    """installed: the dome squeezed 0.2 onto its stop; heads, shanks, the Scout's washer; node frame z = 0 on the floor"""
    out = []
    if drone == "scout":
        zw = 2.2
        out.append(G.diff(G.cyl([0, 0, zw], [0, 0, zw + 1.0], 6.0, seg=48), [G.cyl([0, 0, zw - 1], [0, 0, zw + 2], 1.6, seg=24)]))
        zh = zw + 1.0; pts = [(0.0, 0.0)]; L = V.SC["screw_L"]
    else:
        zh = V.OS["boss_h"] + V.OS["plate_t"]; pts = [(V.OS["screw_x"], 0.0), (-V.OS["screw_x"], 0.0)]; L = V.OS["screw_L"]
    for x, y in pts:
        out.append(G.cyl([x, y, zh], [x, y, zh + 1.65], 2.85, seg=32))
        out.append(G.cyl([x, y, zh - L], [x, y, zh + 0.01], 1.5, seg=24))
    return out


def seat_section(drone, s, out, title):
    """the foot on its node face, cut through the axis (and both screws), installed"""
    seat = shift(V.seat_coupon(drone), -(RD.PILOT_L + RD.BOSS_WALL))
    body, zone = V.solid(s)
    sq = -0.2
    items = [(tm(seat), P.COL["node"])]
    items += [(tm(m), BRASS) for m in inserts(drone)]
    items += [(tm(shift(body, sq)), P.COL["tpu"]), (tm(shift(zone, sq)), P.COL["zone"])]
    if drone == "overseer":
        pl = V.plate().mirror([0, 0, 1]).translate([0, 0, V.OS["boss_h"] + V.OS["plate_t"]])
        items.append((tm(pl), P.COL["pctg"]))
    items += [(tm(m), P.COL["steel"]) for m in screws(drone)]
    img = Image.new("RGB", (1300, 760), P.BG)
    P.text(img, (24, 16), [title], size=22)
    P.text(img, (40, 60), ["through the screw" + ("" if drone == "scout" else "s")], size=14)
    s_ = P.draw_section(img, (30, 90, 650, 700), items)
    P.text(img, (670, 60), ["across" + (" (the same: round)" if drone == "scout" else ", between the screws: the shelf under the plate")], size=14)
    P.draw_section(img, (660, 90, 1280, 700), items, scale=s_, normal=(1, 0, 0))
    P.text(img, (24, 712), ["orange: node face (PCTG, drawn by the node worker); gold: M3 insert; dark blue: TPU printed solid (modifier); "
                            "blue: TPU gyroid; grey: PCTG plate; black: screw" + (" and washer" if drone == "scout" else "") +
                            "; 10 mm = %.0f px" % (10 * s_)], size=12, fill=(90, 90, 90))
    img.save(out)
    return out


def bar_chart(out, title, groups, keys, labels, unit="cm", ref=None, w=1200, h=520):
    """groups: [(name, {key: value})]; one bar per key per group"""
    img = Image.new("RGB", (w, h), P.BG); dr = ImageDraw.Draw(img); f = P.font(13)
    P.text(img, (24, 14), [title], size=20)
    x0, y0, x1, y1 = 70, 70, w - 30, h - 90
    vmax = max([v for _, g in groups for v in g.values() if v is not None] + [1.0]) * 1.1
    cols = [(64, 140, 200), (28, 84, 150), (120, 190, 120), (232, 168, 70)]
    gw = (x1 - x0) / len(groups); bw = gw * 0.8 / len(keys)
    dr.line([(x0, y1), (x1, y1)], fill=P.INK)
    for t in np.linspace(0, vmax, 6):
        y = y1 - (y1 - y0) * t / vmax
        dr.line([(x0 - 4, y), (x1, y)], fill=(230, 230, 230)); dr.text((10, y - 7), f"{t:.0f}", fill=P.INK, font=f)
    if ref is not None:
        y = y1 - (y1 - y0) * ref[0] / vmax
        dr.line([(x0, y), (x1, y)], fill=(220, 60, 50), width=2); dr.text((x0 + 6, y - 18), ref[1], fill=(220, 60, 50), font=f)
    for i, (nm, g) in enumerate(groups):
        for j, k in enumerate(keys):
            v = g.get(k)
            if v is None:
                continue
            xa = x0 + i * gw + gw * 0.1 + j * bw
            dr.rectangle([xa, y1 - (y1 - y0) * v / vmax, xa + bw - 3, y1], fill=cols[j % 4])
        for li, ln in enumerate(nm.split("\n")):
            dr.text((x0 + i * gw + 6, y1 + 8 + 16 * li), ln, fill=P.INK, font=f)
    for j, lb in enumerate(labels):
        dr.rectangle([x0 + j * 190, h - 26, x0 + j * 190 + 14, h - 12], fill=cols[j % 4]); dr.text((x0 + j * 190 + 20, h - 28), lb, fill=P.INK, font=f)
    dr.text((10, y0 - 22), unit, fill=P.INK, font=f)
    img.save(out)
    return out


def main():
    ch = json.load(open(os.path.join(OUT, "choice.json")))
    os.makedirs(PICS, exist_ok=True)
    res = dict(what="v2 bumpers (bumper research pick, Spark 4 Dec): print files, gate, masses, laws, retention. Tags: C drawn, "
                    "E estimate, M mesh, F frame model.", drones={})
    for drone in ("scout", "overseer"):
        c = ch[drone]
        d = os.path.join(OUT, drone); os.makedirs(d, exist_ok=True)
        rec = dict(files={}, parts={})
        for role in ("foot", "top"):
            s = V.spec(drone, **c["B" if role == "foot" else "T"])
            body, zone = V.solid(s)
            f = save(body, os.path.join(d, f"{drone}_{role}_tpu.stl"))
            fz = save(zone, os.path.join(d, f"{drone}_{role}_tpu_solid_modifier.stl"))
            g, line = gate(f)
            m = V.mass(s, (body, zone))
            L = V.law_full(s)
            rec["parts"][role] = dict(spec={k: v for k, v in s.items() if not k.startswith("_")}, file=os.path.relpath(f, ROOT),
                                      modifier=os.path.relpath(fz, ROOT), gate=g, gate_line=line,
                                      tpu_g_E=round(m, 2), part_g_E=round(V.part_mass(s, (body, zone)), 2),
                                      crown_over_floor_C=round(V.top(s), 2), proud_over_face_edge_C=round(V.proud(s), 2),
                                      footprint_r_C=round(s["a"], 2), stroke_to_heads_C=round(V.stroke(s), 2),
                                      law_E=V.law(s), energy_J_E={str(F): round(V.energy_J(s, F), 2) for F in (150, 300, 500, 800)},
                                      J_per_g_300N_E=round(V.energy_J(s, 300.0) / m, 3), peak_N_E=round(L[-1][1], 0),
                                      volume_mm3_M=round(body.volume(), 0), modifier_mm3_M=round(zone.volume(), 0),
                                      size_mm_M=np.round(tm(body).extents, 1).tolist())
            lines = [f"{drone.capitalize()} {role} ({'8, one per bottom node' if role == 'foot' else '4, top corners'}): TPU 95A, "
                     f"{s['law']} {round(100 * s['rho'])} %, 1 wall, the dark zone 100 % (modifier file)",
                     f"crown {V.top(s):.1f} over the floor, {V.proud(s):.1f} over the face edge; footprint r {s['a']:.1f}; stroke to "
                     f"the screw head{'s' if drone == 'overseer' else ''} {V.stroke(s):.1f} (C)",
                     f"TPU {m:.2f} g, as fitted {V.part_mass(s, (body, zone)):.2f} g with the hardware (E); solid check {g}"]
            P.sheet(f, os.path.join(PICS, f"{drone}_{role}_tpu.png"), f"{drone}_{role}_tpu.stl", lines,
                    extra=[(tm(zone), P.COL["zone"])])
            rec["files"][f"{drone}_{role}_tpu.stl"] = g
            if role == "foot":
                seat_section(drone, s, os.path.join(PICS, f"{drone}_foot_section.png"),
                             f"{drone.capitalize()} foot on its node face, installed, cut through the axis")
        if drone == "overseer":
            pl = V.plate(); f = save(pl, os.path.join(d, "overseer_plate_pctg.stl")); g, line = gate(f)
            rec["parts"]["plate"] = dict(file=os.path.relpath(f, ROOT), gate=g, gate_line=line, g_E=round(V.plate_mass(), 2),
                                         size_mm_M=np.round(tm(pl).extents, 1).tolist())
            P.sheet(f, os.path.join(PICS, "overseer_plate_pctg.png"), "overseer_plate_pctg.stl",
                    ["Overseer plate (12: one in every foot and top dome): PCTG, 100 %, top face on the bed, bosses up, no supports",
                     f"stadium 21 x 11 x {V.OS['plate_t']}, bosses Ø{V.OS['boss_d']} x {V.OS['boss_h']} at +-{V.OS['screw_x']}, "
                     f"{V.plate_mass():.2f} g (E); solid check {g}"], col=P.COL["pctg"])
            rec["files"]["overseer_plate_pctg.stl"] = g
        for nm, m, col, what in ((f"{drone}_seat_coupon_pctg.stl", V.seat_coupon(drone), P.COL["node"], "seat block (PCTG): the node face"),
                                 (f"{drone}_pull_puck_tpu.stl", V.pull_puck(drone), P.COL["tpu"], "pull puck (TPU 95A, 100 %)")):
            f = save(m, os.path.join(d, nm)); g, line = gate(f)
            rec["files"][nm] = g
            P.sheet(f, os.path.join(PICS, nm.replace(".stl", ".png")), nm,
                    [f"coupon: {what}; {m.volume() * (1.21 if 'pctg' in nm else 1.20) * 1e-3:.1f} g solid (E); solid check {g}"], col=col)
        rec["release_N_E"] = dict(zip(("tau 3 MPa", "tau 4 MPa", "tau 6 MPa"), V.release_N(drone)))
        rec["hardware"] = V.SC["screw"] + " + M3 x 12 x 1 steel washer" if drone == "scout" else V.OS["screw"]
        rec["hardware_g_E"] = V.HW_G[drone]
        res["drones"][drone] = rec
    json.dump(res, open(os.path.join(OUT, "results.json"), "w"), indent=1, default=float)
    for drone, rec in res["drones"].items():
        print(drone, rec["files"])


if __name__ == "__main__":
    main()
