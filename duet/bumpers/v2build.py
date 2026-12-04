"""Builds the v2 bumper print files, coupons, pictures and results from duet/bumpers/print_v2/choice.json (written by
v2pick.py from the runs, runs/v2/*.jsonl): every STL through nox/solid_check.py (the gate), one picture per print file, the
section of each drone's foot on its node face, the landing chart and the shape comparison. Run from the repo root:

    python3 duet/bumpers/v2pick.py && python3 duet/bumpers/v2build.py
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
SPEC_KEYS = ("kind", "H", "rho", "R", "a", "A", "C", "r_in", "law", "wall_rho", "wall", "name", "cap", "rho_cap")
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
    if s.get("cap"):
        items.append((tm(shift(V.cap_modifier(s, (body, zone)), sq)), P.COL["cap"]))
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
                            "blue: TPU " + s["law"] + (" core; light blue: soft cap" if s.get("cap") else "") +
                            ("; black: screw and washer" if drone == "scout" else "; grey: PCTG plate; black: screws") +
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
    if ref is not None:
        y = y1 - (y1 - y0) * ref[0] / vmax
        dr.line([(x0, y), (x1, y)], fill=(220, 60, 50), width=2)
        xl = x0 + len(labels) * 190 + 40
        dr.line([(xl, h - 19), (xl + 24, h - 19)], fill=(220, 60, 50), width=2); dr.text((xl + 30, h - 28), ref[1], fill=(220, 60, 50), font=f)
    dr.text((10, y0 - 22), unit, fill=P.INK, font=f)
    img.save(out)
    return out


def landing_chart(drone, rows, ref, out):
    """rows: [(name, {worst, flat, tilt, one_foot})]: the hard-landing heights (F) of today's domes and the v2 picks"""
    groups = [(nm, {k: r.get(k) for k in ("worst", "flat", "tilt", "one_foot")}) for nm, r in rows]
    return bar_chart(out, f"{drone.capitalize()}: hard landings, the height each survives (cm, F: frame model, node-only, sockets x 1.5)",
                     groups, ["worst", "flat", "tilt", "one_foot"], ["worst case", "flat", "20 deg tilt (min)", "one foot first, 30 deg (min)"],
                     ref=(ref, f"today's worst {ref:.1f}"))


def shape_study(study, out):
    """one picture: every shape of the study cut through its axis on one scale per drone, with its grams and landing numbers"""
    drones = [d for d in ("scout", "overseer") if d in study]
    ncol = 6
    cw, rh = 250, 330
    nrow = {d: math.ceil(len(study[d]) / ncol) for d in drones}
    img = Image.new("RGB", (40 + cw * ncol, 70 + sum(rh * nrow[d] + 40 for d in drones)), P.BG)
    P.text(img, (20, 14), ["Shape study: each form at its lightest that meets the landing target, or the nearest tried",
                           "cut through the axis, one scale per drone; blue TPU, dark 100 %, light the soft cap; grams with "
                           "the hardware (Overseer: with its plate)"], size=18)
    yd = 76
    for d in drones:
        P.text(img, (20, yd), [d.capitalize() + " (one foot each; F frame model, E estimate, C drawn)"], size=18)
        meshes = []
        for e in study[d]:
            if e.get("stl"):
                meshes.append([(trimesh.load(os.path.join(ROOT, e["stl"]), force="mesh"), P.COL["tpu"])])
            elif e.get("cfg"):
                sp = V.spec(d, **{k: v for k, v in e["cfg"].items() if k in SPEC_KEYS})
                b, z = V.solid(sp)
                it = [(tm(b), P.COL["tpu"]), (tm(z), P.COL["zone"])]
                if sp.get("cap"):
                    it.append((tm(V.cap_modifier(sp, (b, z))), P.COL["cap"]))
                meshes.append(it)
            else:
                meshes.append(None)
        ext = max(np.ptp(np.vstack([m.vertices for m, _ in it]), axis=0)[[0, 2]].max() for it in meshes if it)
        sc = 0.9 * (cw - 20) / ext
        for j, (e, it) in enumerate(zip(study[d], meshes)):
            x0 = 20 + (j % ncol) * cw
            y0 = yd + 30 + (j // ncol) * rh
            if it:
                P.draw_section(img, (x0, y0, x0 + cw - 12, y0 + 180), it, scale=sc, axis_line=False)
            lines = [e["name"]] + [ln for ln in e.get("lines", [])]
            P.text(img, (x0, y0 + 190), lines, size=12)
        yd += rh * nrow[d] + 40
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
        roles = [("foot", "B", "8, one per bottom node"), ("foot_alt", "B_alt", "the alternative foot, 8"),
                 ("top", "T", "4, top corners")]
        for role, key, count in roles:
            if key not in c:
                continue
            s = V.spec(drone, **{k: v for k, v in c[key].items() if k in SPEC_KEYS})
            body, zone = V.solid(s)
            f = save(body, os.path.join(d, f"{drone}_{role}_tpu.stl"))
            fz = save(zone, os.path.join(d, f"{drone}_{role}_tpu_solid_modifier.stl"))
            extra = [(tm(zone), P.COL["zone"])]
            fc = None
            if s.get("cap"):
                cm = V.cap_modifier(s, (body, zone))
                fc = save(cm, os.path.join(d, f"{drone}_{role}_tpu_cap_modifier.stl"))
                extra = [(tm(cm), P.COL["cap"])] + extra
            g, line = gate(f)
            m = V.mass(s, (body, zone))
            L = V.law_full(s)
            core = f"{s['law']} {round(100 * s['rho'])} %" + (f", the top {s['cap']:.0f} mm {round(100 * s['rho_cap'])} % (cap modifier)"
                                                              if s.get("cap") else "")
            rec["parts"][role] = dict(spec={k: v for k, v in s.items() if not k.startswith("_")}, file=os.path.relpath(f, ROOT),
                                      modifier=os.path.relpath(fz, ROOT), cap_modifier=os.path.relpath(fc, ROOT) if fc else None,
                                      z_split_C=round(V.z_split(s), 2) if s.get("cap") else None, gate=g, gate_line=line,
                                      tpu_g_E=round(m, 2), part_g_E=round(V.part_mass(s, (body, zone)), 2),
                                      crown_over_floor_C=round(V.top(s), 2), proud_over_face_edge_C=round(V.proud(s), 2),
                                      footprint_r_C=round(s["a"], 2), stroke_to_heads_C=round(V.stroke(s), 2),
                                      law_E=V.law(s), energy_J_E={str(F): round(V.energy_J(s, F), 2) for F in (275, 325, 975, 2025)},
                                      J_per_g_E={str(F): round(V.energy_J(s, F) / V.part_mass(s, (body, zone)), 3) for F in (275, 975, 2025)},
                                      peak_N_E=round(L[-1][1], 0), volume_mm3_M=round(body.volume(), 0),
                                      modifier_mm3_M=round(zone.volume(), 0), size_mm_M=np.round(tm(body).extents, 1).tolist(),
                                      landing_cm_F=c.get("land", {}).get(key),
                                      crash_cm_F=c.get("crash", {}).get(key))
            lines = [f"{drone.capitalize()} {role.replace('_', ' ')} ({count}): TPU 95A, {core}, 1 wall, the dark zone 100 % "
                     f"(solid modifier)",
                     f"crown {V.top(s):.1f} over the floor, {V.proud(s):.1f} over the face edge; footprint r {s['a']:.1f}; stroke to "
                     f"the screw head{'s' if drone == 'overseer' else ''} {V.stroke(s):.1f} (C)",
                     f"TPU {m:.2f} g, as fitted {V.part_mass(s, (body, zone)):.2f} g with the hardware (E); solid check {g}"]
            if drone == "overseer":
                lines.append("red from below: the cover's underside at 6.4, printed onto the plate after the pause (README), "
                             "not a free overhang")
            P.sheet(f, os.path.join(PICS, f"{drone}_{role}_tpu.png"), f"{drone}_{role}_tpu.stl", lines, extra=extra)
            rec["files"][f"{drone}_{role}_tpu.stl"] = g
            if role == "foot":
                seat_section(drone, s, os.path.join(PICS, f"{drone}_foot_section.png"),
                             f"{drone.capitalize()} foot on its node face, installed, cut through the axis")
                # the foaming-TPU alternative: the same solid, its own profile (README); a file of its own for the slicer
                ff = save(body, os.path.join(d, f"{drone}_foot_foam_alt.stl")); gf, lf = gate(ff)
                fo = c.get("foam", {})
                rec["parts"]["foot_foam_alt"] = dict(file=os.path.relpath(ff, ROOT), gate=gf, gate_line=lf, **fo)
                rec["files"][f"{drone}_foot_foam_alt.stl"] = gf
                P.sheet(ff, os.path.join(PICS, f"{drone}_foot_foam_alt.png"), f"{drone}_foot_foam_alt.stl",
                        [f"{drone.capitalize()} foot, foaming-TPU alternative: the same solid as {drone}_foot_tpu.stl, printed foamed "
                         f"(wall about {fo.get('wall_rho', 0.8)} g/cm3, E)",
                         f"infill raised to {fo.get('rho', '?')} (core) for the same crush force (E, no measured foam crush data); "
                         f"{fo.get('part_g', '?')} g as fitted (E)",
                         f"drop coupon first (README): swap only if it beats the TPU 95A foot; solid check {gf}"],
                        col=P.COL["foam"], extra=[(tm(zone), P.COL["zone"])])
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
        for k in ("grams", "proud", "land", "crash", "drop_coupon_E"):
            rec[k] = c.get(k)
        res["drones"][drone] = rec
    for drone in ("scout", "overseer"):
        if ch[drone].get("chart"):
            landing_chart(drone, ch[drone]["chart"], ch[drone]["chart_ref"], os.path.join(PICS, f"{drone}_landing.png"))
    if ch.get("study"):
        shape_study(ch["study"], os.path.join(PICS, "shape_study.png"))
    json.dump(res, open(os.path.join(OUT, "results.json"), "w"), indent=1, default=float)
    for drone, rec in res["drones"].items():
        print(drone, rec["files"])


if __name__ == "__main__":
    main()
