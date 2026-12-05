"""Springs for the Conquest left side bumper's DRX shocks (5 Dec): the rate and load each shock's spring must carry, whether
a stock catalogue spring fits the DRX body, and the wound spec when none does.

Method (C unless tagged): the pick's rate k and preload per shock come from bumper.json. The spring is loaded hardest when
its shock bottoms: F = preload + k x (rest length - compressed length). A round wire coil spring with mean diameter D,
wire d and n active coils has rate G d^4 / (8 D^3 n) and shear stress 8 F D Kw / (pi d^3) (Wahl factor Kw). Music wire
(ASTM A228): tensile strength 2211 / d^0.145 MPa (d in mm) and static shear limit 0.45 of it (S1). The coil's inside
must clear the 14 mm DRX body (P, S2) by 0.6 mm (E) and its outside stay under 20.5 mm to seat on the collar (E). The
spring's space is the shock's eye to eye length less END (E, measure it on the shocks before ordering). Closed and
ground ends: two dead coils.

    python3 duet/conquest/side_bumper/springs.py      # reads bumper.json, writes springs.json

S1 Shigley spring constants, music wire A = 2211 MPa mm^m, m = 0.145, Ssy = 0.45 Sut (solutions, ch. 10):
   https://www.secs.oakland.edu/~latcha/ME4300/SM_PDF/CH10.pdf
S2 INJORA DRX 80 to 120 mm (BZ-05BS): 14 mm body, travel 18 to 38 mm: https://www.bigsquidrc.com/injora-80-120mm-dual-rate-shocks-for-1-10-scale-crawlers/
Stock springs looked at: see STOCK (each with its page).
"""
import json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
G_MW, RHO = 79300.0, 7.85e-3          # MPa, g/mm3 music wire (E, the usual handbook values)
A_MW, M_MW, SSY = 2211.0, 0.145, 0.45  # S1
BODY = 14.0                            # mm, DRX body (P, S2)
ID_MIN, OD_MAX = BODY + 0.6, 20.5      # mm (E)
OD_WASHER = 23.0                       # mm: a fatter spring seats on a 15 mm bore washer at each end, up to this OD (E, leg clearance)
END = 30.0                             # mm, eye to eye less the spring's space (E: rod end, top eye and cap, collar, lower seat)
WIRES = (1.8, 2.0, 2.2, 2.3, 2.4, 2.5, 2.6, 2.8, 3.0)   # mm, common music wire sizes (E)
LBIN = 0.175127                        # N/mm per lb/in
IN = 25.4
# stock springs near the size (each from its own page, read 5 Dec; P): OD, ID, wire, free length, solid (SPEC: the compressed
# length at its listed load), rate, load at solid
STOCK = [
    dict(name="SPEC C08750921500M (Associated Spring), music wire", od=0.875 * IN, id=0.70 * IN, d=0.092 * IN, L0=1.5 * IN,
         solid=0.76 * IN, k=44.9 * LBIN, F_solid=33.39 * 4.448,
         url="https://www.zoro.com/spec-compression-spring-music-wire-pk5-c08750921500m-c08750921500m/i/G501845046/"),
    dict(name="SPEC C08750921750M (Associated Spring), music wire", od=0.875 * IN, id=0.70 * IN, d=0.092 * IN, L0=1.75 * IN,
         solid=0.86 * IN, k=37.7 * LBIN, F_solid=33.39 * 4.448,
         url="https://www.zoro.com/spec-compression-spring-music-wire-pk5-c08750921750m-c08750921750m/i/G101845026"),
    dict(name="SPEC C08750922000M (Associated Spring), music wire", od=0.875 * IN, id=0.70 * IN, d=0.092 * IN, L0=2.0 * IN,
         solid=0.97 * IN, k=32.5 * LBIN, F_solid=33.39 * 4.448,
         url="https://www.zoro.com/spec-compression-spring-music-wire-pk1171-c08750922000m/i/G201845087/"),
    dict(name="SPEC C08750923063M (Associated Spring), music wire", od=0.875 * IN, id=0.70 * IN, d=0.092 * IN, L0=3.0625 * IN,
         solid=1.43 * IN, k=20.5 * LBIN, F_solid=33.39 * 4.448,
         url="https://www.zoro.com/spec-compression-spring-music-wire-pk5-c08750923063m-c08750923063m/i/G201845667"),
    dict(name="SPEC C08750924000M (Associated Spring), music wire", od=0.875 * IN, id=0.70 * IN, d=0.092 * IN, L0=4.0 * IN,
         solid=1.84 * IN, k=15.5 * LBIN, F_solid=33.4 * 4.448,
         url="https://www.zoro.com/spec-compression-spring-music-wire-pk5-c08750924000m-c08750924000m/i/G001845324/"),
    dict(name="Lee Spring LC 085L 0 S, stainless", od=24.64, id=20.32, d=2.16, L0=22.23, solid=7.92, k=9.85, F_solid=140.8,
         url="https://www.leespring.com/product/compression-spring-lc085l0s-stainless-steel"),
    dict(name="Century Spring 71754CS, music wire", od=15.24, id=12.24, d=1.5, L0=19.05, solid=6.86, k=7.35, F_solid=75.62,
         url="https://www.mwcomponents.com/shop/71754cs"),
    dict(name="Lee Spring LC 095N 07 M, music wire", od=30.94, id=26.11, d=2.41, L0=57.15, solid=15.8, k=3.468, F_solid=143.38,
         url="https://www.leespring.com/product/compression-spring-lc095n07m-music-wire"),
]


def wahl(C):
    return (4 * C - 1) / (4 * C - 4) + 0.615 / C


def duty(leg, k):
    """what one shock's spring must do: rate, preload at rest, force when the shock bottoms, the space it lives in"""
    ext, stroke, L = leg["ext"], leg["stroke"], leg["L"]
    comp = ext - stroke
    return dict(shock=f"DRX {ext:.0f} mm", k=k, preload=leg["preload"], F_comp=leg["preload"] + k * (L - comp),
                S_rest=L - END, S_ext=ext - END, S_comp=comp - END, L_rest=L)


def wound(du):
    """the lightest music wire spring that carries the bottoming force within the static shear limit and stays off
    coil bind before the shock's own stop"""
    best = None
    for d in WIRES:
        D = ID_MIN + d
        if D + d > OD_MAX:
            break
        C = D / d; Kw = wahl(C)
        tau = 8 * du["F_comp"] * D * Kw / (math.pi * d ** 3)
        ssy = SSY * A_MW / d ** M_MW
        na = G_MW * d ** 4 / (8 * D ** 3 * du["k"]); nt = na + 2
        solid = nt * d; L0 = du["S_rest"] + du["preload"] / du["k"]
        g = RHO * math.pi / 4 * d ** 2 * math.pi * D * nt
        ok = tau <= ssy and solid <= du["S_comp"] - 0.1 * (L0 - du["S_comp"]) and na >= 3
        r = dict(wire_mm=d, od_mm=round(D + d, 2), id_mm=round(D - d, 2), mean_d_mm=round(D, 2), index=round(C, 2),
                 active=round(na, 2), total=round(nt, 2), free_length_mm=round(L0, 1), solid_mm=round(solid, 1),
                 rate_N_mm=du["k"], F_comp_N=round(du["F_comp"], 1), tau_MPa=round(tau), limit_MPa=round(ssy), mass_g=round(g, 1), ok=ok)
        if ok and best is None:
            best = r
    return best


def stock_check(du):
    out = []
    for s in STOCK:
        why = []
        if s["id"] < ID_MIN:
            why.append(f"ID {s['id']:.1f} under {ID_MIN:.1f} (rubs the 14 mm body)")
        notes = []
        if s["od"] > OD_WASHER:
            why.append(f"OD {s['od']:.1f} over {OD_WASHER} (too fat beside the shell, E)")
        elif s["od"] > OD_MAX:
            notes.append("a 15 mm bore seat washer at each end")
        if abs(s["k"] / du["k"] - 1) > 0.1:
            why.append(f"rate {s['k']:.2f} N/mm, not {du['k']:.0f}")
        if s["F_solid"] < du["F_comp"]:
            why.append(f"load at solid {s['F_solid']:.0f} N under the {du['F_comp']:.0f} N it must carry")
        if s["solid"] > du["S_comp"]:
            why.append(f"solid {s['solid']:.0f} mm over the {du['S_comp']:.0f} mm left when the shock bottoms")
        need = du["S_rest"] + du["preload"] / s["k"]                 # free length that gives the preload at rest at its own rate
        if need - s["L0"] > 1:
            notes.append(f"a {need - s['L0']:.0f} mm spacer under it")
        out.append(dict(name=s["name"], url=s["url"], fits=not why, why=why, note="; ".join(notes)))
    return out


def picture(out, rows, k, verdict):
    """each shock with its wound spring drawn to scale at rest, the spec beside it, and the stock springs looked at"""
    import sys
    from PIL import Image, ImageDraw, ImageFont
    sys.path.insert(0, os.path.dirname(HERE))
    import render3d as R3
    f15, f17 = ImageFont.truetype(R3.FONT, 15), ImageFont.truetype(R3.FONT, 17)
    W = 1500; H = 130 + 190 * len(rows) + 30 * len(STOCK) + 60
    im = Image.new("RGB", (W, H), (255, 255, 255)); dr = ImageDraw.Draw(im)
    sc = 4.0
    y = 120
    for r in rows:
        du, w = r["duty"], r["wound"]
        L = du["L_rest"]; x0 = 40; yc = y + 70
        X = lambda mm: x0 + mm * sc
        dr.ellipse([X(-4), yc - 4 * sc, X(4), yc + 4 * sc], outline=(60, 60, 60), width=3)                # top eye
        body = 0.55 * (L + 10)
        dr.rectangle([X(4), yc - 7 * sc, X(body), yc + 7 * sc], fill=(185, 190, 200), outline=(90, 90, 100))  # 14 mm body
        dr.rectangle([X(body), yc - 1.5 * sc, X(L - 4), yc + 1.5 * sc], fill=(150, 150, 155))               # shaft
        dr.ellipse([X(L - 4), yc - 4 * sc, X(L + 4), yc + 4 * sc], outline=(60, 60, 60), width=3)            # rod end
        a, b = END / 2, L - END / 2                                                                          # collar and lower seat
        for xx in (a, b):
            dr.rectangle([X(xx - 2), yc - 11 * sc, X(xx), yc + 11 * sc], fill=(90, 90, 100))
        if w:
            nt = w["total"]; R_ = w["mean_d_mm"] / 2; dw = w["wire_mm"]
            n_seg = int(nt * 2)
            pts = [(a + (b - a) * j / n_seg, (-1) ** j * R_) for j in range(n_seg + 1)]
            for j in range(n_seg):
                (xa, ya), (xb, yb) = pts[j], pts[j + 1]
                col = (205, 45, 45) if j % 2 == 0 else (235, 160, 160)
                dr.line([X(xa), yc + ya * sc, X(xb), yc + yb * sc], fill=col, width=max(2, int(dw * sc)))
            txt = [f"{du['shock']} at rest, {L:.1f} mm eye to eye; spring space {du['S_rest']:.1f} mm (E)",
                   f"music wire {w['wire_mm']} mm, OD {w['od_mm']}, ID {w['id_mm']} (body 14), {w['active']} active / {w['total']} total coils, "
                   f"closed and ground",
                   f"free length {w['free_length_mm']} mm, solid {w['solid_mm']} mm, {k:.0f} N/mm, preload {du['preload']:.0f} N",
                   f"{w['F_comp_N']:.0f} N when the shock bottoms: {w['tau_MPa']} MPa of {w['limit_MPa']} allowed; {w['mass_g']} g each"]
        else:
            txt = [f"{du['shock']}: no music wire size fits {ID_MIN}-{OD_MAX} mm and carries {du['F_comp']:.0f} N"]
        for n, t in enumerate(txt):
            dr.text((X(L + 14), y + 18 + 26 * n), t, fill=(30, 30, 30), font=f17)
        y += 190
    dr.text((40, y), "Stock springs looked at (each from its catalogue page):", fill=(20, 20, 20), font=f17); y += 30
    for st in rows[0]["stock"]:
        dr.text((60, y), ("fits: " if st["fits"] else "no: ") + st["name"] + (": " + "; ".join(st["why"]) if st["why"] else "")
                + (f" (with {st['note']})" if st["fits"] and st["note"] else ""),
                fill=(40, 120, 60) if st["fits"] else (170, 40, 40), font=f15); y += 30
    R3.title(im, f"Springs for the bumper's DRX shocks, {k:.0f} N/mm", verdict)
    im.save(out, optimize=True)


def main():
    J = json.load(open(os.path.join(HERE, "bumper.json")))
    k = J["pick"]["k"]
    legs = []
    for l in J["pick"]["legs"]:
        if l["kind"] != "shock":
            continue
        ext = float(l["shock"].split()[-2]) if "mm" in l["shock"] else None
        legs.append(dict(name=l["name"], ext=ext, stroke=l["stroke"], L=l["L"], preload=l["preload"]))
    seen, rows = set(), []
    for l in legs:
        key = (l["ext"], round(l["L"], 1), round(l["preload"], 1))
        if key in seen:
            continue
        seen.add(key)
        du = duty(l, k)
        rows.append(dict(duty={k_: (round(v, 1) if isinstance(v, float) else v) for k_, v in du.items()}, wound=wound(du),
                         stock=stock_check(du), legs=[x["name"] for x in legs if (x["ext"], round(x["L"], 1), round(x["preload"], 1)) == key]))
    any_stock = any(s["fits"] for r in rows for s in r["stock"])
    out = dict(title="Conquest side bumper springs (5 Dec)", k=k, end_mm=END, id_min_mm=ID_MIN, od_max_mm=OD_MAX, springs=rows,
               verdict=("a stock spring fits" if any_stock else "no stock spring looked at fits: wind to the spec (music wire, "
                        "closed and ground ends, the free length after measuring the DRX spring space)"),
               mass_g=round(sum(r["wound"]["mass_g"] * len(r["legs"]) for r in rows if r["wound"]), 1))
    json.dump(out, open(os.path.join(HERE, "springs.json"), "w"), indent=1)
    os.makedirs(os.path.join(HERE, "pics"), exist_ok=True)
    picture(os.path.join(HERE, "pics", "springs.png"), rows, k, out["verdict"])
    for r in rows:
        print(r["duty"]); print("  wound:", r["wound"])
        for s in r["stock"]:
            print("  stock:", s["name"], ("FITS " + s["note"]) if s["fits"] else "; ".join(s["why"]))
    print(out["verdict"], "; wound springs a side", out["mass_g"], "g")
    return out


if __name__ == "__main__":
    main()
