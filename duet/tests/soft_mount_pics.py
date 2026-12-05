"""Pictures for the soft core mount study (duet/SOFT_MOUNT.md): the field, each pick in place, the section through an
isolator. PIL only (no matplotlib), the assembly renderer of duet/viewer/assembly_png.py. Every number on them F or as tagged.

    python3 duet/tests/soft_mount_pics.py field                     -> duet/results/soft_mount_field.png
    python3 duet/tests/soft_mount_pics.py pick scout S25            -> duet/results/soft_mount_scout_pick.png
    python3 duet/tests/soft_mount_pics.py section                   -> duet/results/soft_mount_section.png (coupon meshes)
"""
import os, sys, json, math
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "duet", "viewer"))
import numpy as np                                  # noqa: E402
from PIL import Image, ImageDraw, ImageFont         # noqa: E402

RES = os.path.join(ROOT, "duet", "results")
FAM = {"none": (20, 20, 20), "full": (40, 90, 200), "pods": (120, 150, 220), "ties": (120, 150, 220), "lower": (120, 150, 220),
       "head": (200, 60, 40), "carrier": (150, 60, 160), "feet": (230, 140, 30), "pack": (40, 150, 90), "combo": (120, 70, 20)}


def font(sz):
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/dejavu/DejaVuSans.ttf"):
        if os.path.exists(f):
            return ImageFont.truetype(f, sz)
    return ImageFont.load_default()


def fam(r):
    if r.get("feet_k") and r["place"] not in ("feet",):
        return "combo"
    return r["place"]


# ------------------------------------------------------------------------------------------------- the field
def field(out=os.path.join(RES, "soft_mount_field.png"), H_T=30.0):
    W, Hh = 1400, 640
    im = Image.new("RGB", (W, Hh), (255, 255, 255)); dr = ImageDraw.Draw(im)
    F, Fs, Fb = font(16), font(13), font(20)
    dr.text((30, 12), "Every candidate dropped at 30 cm on its drone's worst cases: the height it would survive (30 / u^2, F) "
                      "against the grams it adds (E)", fill=(20, 20, 20), font=Fb)
    for p, drone in enumerate(("scout", "overseer")):
        f = os.path.join(RES, f"soft_mount_{drone}_screen.json")
        if not os.path.exists(f):
            continue
        S = json.load(open(f)); rows = [r for r in S["rows"] if "error" not in r]
        x0, x1, y0, y1 = 80 + p * 680, 640 + p * 680, 70, 560
        gmax = max([r["added_g"] for r in rows] + [20]) * 1.08
        hmax = 70.0
        dr.rectangle((x0, y0, x1, y1), outline=(160, 160, 160))
        dr.text((x0, y0 - 26), f"{drone.capitalize()} ({len(rows)} forms)", fill=(30, 30, 30), font=F)
        X = lambda g: x0 + (x1 - x0) * g / gmax                     # noqa: E731
        Y = lambda h: y1 - (y1 - y0) * min(h, hmax) / hmax          # noqa: E731
        for h in range(0, int(hmax) + 1, 10):
            dr.line((x0 - 5, Y(h), x0, Y(h)), fill=(120, 120, 120)); dr.text((x0 - 34, Y(h) - 8), f"{h}", fill=(80, 80, 80), font=Fs)
        step = 20 if gmax > 80 else 10
        for g in range(0, int(gmax) + 1, step):
            dr.line((X(g), y1, X(g), y1 + 5), fill=(120, 120, 120)); dr.text((X(g) - 8, y1 + 8), f"{g}", fill=(80, 80, 80), font=Fs)
        dr.text(((x0 + x1) // 2 - 80, y1 + 28), "grams added (E)", fill=(40, 40, 40), font=Fs)
        dr.text((x0 + 4, y0 + 4), "landing height survived, cm (F)", fill=(40, 40, 40), font=Fs)
        for xx in range(x0, x1, 12):
            dr.line((xx, Y(H_T), xx + 6, Y(H_T)), fill=(0, 0, 0), width=2)
        dr.text((x1 - 200, Y(H_T) - 20), "target 30 cm (DEFAULT)", fill=(0, 0, 0), font=Fs)
        for r in rows:
            h = 30.0 / max(max(x["u"] for x in r["drops"][:3]), 1e-3) ** 2
            c = FAM.get(fam(r), (90, 90, 90)); x, y = X(r["added_g"]), Y(h)
            dr.ellipse((x - 6, y - 6, x + 6, y + 6), fill=c, outline=(255, 255, 255))
            dr.text((x + 7, y - 7), r["id"][1:], fill=c, font=Fs)
    lx = 80
    for k, c in FAM.items():
        dr.ellipse((lx, 606, lx + 12, 618), fill=c); dr.text((lx + 16, 603), k, fill=(40, 40, 40), font=Fs); lx += 110
    im.save(out, optimize=True)
    return out


# ------------------------------------------------------------------------------------------------- a pick in place
def pick(drone, cid, out=None):
    import soft_mount as SM, soft_mount_field as SF, trimesh
    import assembly_png as AP
    out = out or os.path.join(RES, f"soft_mount_{drone}_pick.png")
    c = next(x for x in SF.candidates(drone) if x["id"] == cid)
    d, inf = SF.build(drone, c)
    nn = d["node_names"]
    pts = [np.asarray(d["nodes"][i], float) for i, n in enumerate(nn) if "~" in n]
    _, parts = AP.load(os.path.join(ROOT, SM.FRAMES[drone][1]))
    r = 7.0 if drone == "scout" else 11.0
    for p in pts:
        s = trimesh.creation.icosphere(subdivisions=2, radius=r); s.apply_translation(p)
        parts.append((s, (240, 120, 20)))
    views = [("iso", (1.0, -1.3, 0.9)), ("side", (0.0, -1.0, 0.0)), ("below", (0.6, -0.8, -0.9))]
    ims = [AP.render(parts, v, 620).convert("RGB") for _, v in views]
    W = 620 * len(ims) + 40; H = 620 + 90
    S = Image.new("RGB", (W, H), (255, 255, 255)); dr = ImageDraw.Draw(S)
    for q, (nm, _) in enumerate(views):
        S.paste(ims[q], (20 + 620 * q, 80)); dr.text((30 + 620 * q, 60), nm, fill=(60, 60, 60), font=font(15))
    T = SF.TYPES.get(c.get("type") or "tpu_flex")
    what = (f"{len(pts)} isolators (orange): " + (f"{c['type']} k {c['k']} N/mm a joint along the member, "
            f"{c['k'] * T['ratio']:.0f} across" if c.get("type") else "") + (f"; feet k {c['feet_k']} N/mm" if c.get("feet_k") else "")
            + f"; +{inf['added_g']} g (E)")
    dr.text((20, 12), f"{drone.capitalize()} {cid}, {c['place']}: {what}", fill=(20, 20, 20), font=font(19))
    dr.text((20, 38), T["label"] if c.get("type") else "series springs under the feet' bumpers", fill=(70, 70, 70), font=font(14))
    S.save(out, optimize=True)
    return out


# ------------------------------------------------------------------------------------------------- the isolator section
def section(out=os.path.join(RES, "soft_mount_section.png"), names=None):
    """the coupon's parts in place (duet/coupons/landing_model/softmount.json), cut through the axis (y = 0)"""
    import trimesh
    base = os.path.join(ROOT, "duet", "coupons", "landing_model")
    J = json.load(open(os.path.join(base, "softmount.json")))
    sets = [s for s in J["assemblies"] if not names or s["name"] in names]
    W = 560 * len(sets) + 40; H = 640
    S = Image.new("RGB", (W, H), (255, 255, 255)); dr = ImageDraw.Draw(S)
    dr.text((20, 12), "Section through the isolator (coupon parts in place, cut through the member's axis; C)", fill=(20, 20, 20), font=font(19))
    cols = dict(pctg=(200, 200, 196), tpu=(64, 140, 200), carbon=(30, 30, 32))
    for q, s in enumerate(sets):
        polys = []
        for p in s["parts"]:
            m = trimesh.load(os.path.join(base, p["file"]), force="mesh")
            T = np.asarray(p.get("pose", np.eye(4)), float); m.apply_transform(T)
            sec = m.section(plane_origin=[0, 0, 0], plane_normal=[0, 1, 0])
            if sec is None:
                continue
            P2, _ = sec.to_2D(to_2D=np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float))
            for poly in P2.polygons_full:
                polys.append((poly, cols.get(p["material"], (150, 150, 150))))
        if s.get("rod"):
            L, rr = s["rod"]
            import shapely.geometry as sg
            polys.append((sg.box(-rr, -5.0, rr, L), cols["carbon"]))
        allb = np.array([pl.bounds for pl, _ in polys]) if polys else np.zeros((1, 4))
        lo, hi = allb[:, :2].min(0), allb[:, 2:].max(0)
        sc = 480 / max(hi - lo)
        ox, oy = 40 + 560 * q, 90

        def tr(x, y):
            return (ox + (x - lo[0]) * sc, oy + 480 - (y - lo[1]) * sc)
        for pl, c in polys:
            dr.polygon([tr(*xy) for xy in pl.exterior.coords], fill=c, outline=(60, 60, 60))
            for hole in pl.interiors:
                dr.polygon([tr(*xy) for xy in hole.coords], fill=(255, 255, 255), outline=(60, 60, 60))
        dr.text((ox, 60), s["title"], fill=(40, 40, 40), font=font(15))
        dr.text((ox, 590), f"{(hi - lo)[0]:.0f} x {(hi - lo)[1]:.0f} mm (C)", fill=(80, 80, 80), font=font(13))
    lx = 20
    for k, c in cols.items():
        dr.rectangle((lx, 620, lx + 14, 634), fill=c); dr.text((lx + 20, 618), k, fill=(40, 40, 40), font=font(13)); lx += 110
    S.save(out, optimize=True)
    return out


if __name__ == "__main__":
    w = sys.argv[1]
    if w == "field":
        print(field())
    elif w == "pick":
        print(pick(sys.argv[2], sys.argv[3]))
    elif w == "section":
        print(section())
