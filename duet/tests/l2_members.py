"""T9c, the L2's whole field by member (Spark 4 Dec: "Can we also make sure the guard for the lidar blocks as little of its viewing
range as possible"). The same field, rays and blocked share as duet/tests/l2_field.py (the L2's real field at its seat: the
hemisphere ahead of its base plane, normal mode from 0 deg, negative mode from -3 deg; equal-area rays from the optical centre), but
each blocked ray is put on the member it meets first: a carbon member by name (frame json, e.g. "NA-B7"), or a printed part (e.g.
"node NA", "dome B7"). Carbon members are drawn as their tubes (od from the frame's section, 16 sides) between their nodes, so a
candidate frame can be read before its meshes are built: --drop / --add / --move change the members and nodes, a moved or added
node is a ball of --node-r (E) in place of its mesh.

    python3 duet/tests/l2_members.py <assembly.json> <frame.json> --out <json> [--png <png>] [--title text] [--daz 2]
        [--drop NA-T0,NA-B7] [--add "NA:B0:3,X:Y:6"] [--move "NA=400,0,-40"] [--node-r 8] [--no-node NA]

The PNG is a polar map of the field drawn from the geometry (straight ahead in the middle, the base plane the solid ring, -3 deg the
dashed ring; up in the picture is the drone's up), each blocking member in its colour and named. Tags: meshes M (bought envelopes
C), carbon from the frame C, the optical centre height E, a ball node E.
"""
import os, sys, json, argparse, math
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import l2_field as LF   # noqa: E402

PALETTE = [(214, 40, 40), (247, 127, 0), (0, 119, 182), (106, 76, 147), (42, 157, 143), (231, 111, 81), (38, 70, 83),
           (233, 196, 106), (181, 23, 158), (0, 150, 199), (144, 190, 109), (120, 120, 120)]


def _cyl(p0, p1, r, sections=16):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    L = float(np.linalg.norm(p1 - p0))
    m = trimesh.creation.cylinder(radius=r, height=L, sections=sections)
    T = trimesh.geometry.align_vectors([0, 0, 1], (p1 - p0) / L)
    T[:3, 3] = (p0 + p1) / 2
    m.apply_transform(T)
    return m


def frame_members(F):
    N = F["node_names"]; P = {n: np.asarray(F["nodes"][i], float) for i, n in enumerate(N)}
    out = []
    for m in F["members"]:
        s = F["sections"][m["section"]]
        if "carbon" not in s.get("material", ""):
            continue
        out.append(dict(name=m.get("name") or f"{N[m['i']]}-{N[m['j']]}", a=N[m["i"]], b=N[m["j"]], od=float(s["d_out"])))
    return P, out


def parse_edits(drop, add, move):
    drop = [x for x in (drop or "").split(",") if x]
    adds = []
    for t in (add or "").split(","):
        if t:
            a, b, od = t.split(":"); adds.append(dict(name=f"{a}-{b}", a=a, b=b, od=float(od)))
    mv = {}
    for t in (move or "").split(";"):
        if t:
            n, v = t.split("="); mv[n] = np.array([float(x) for x in v.split(",")])
    return drop, adds, mv


def scene(A, asm_path, F, drop=(), adds=(), move=None, node_r=8.0, no_node=(), skip=("Unitree L2",)):
    """(mesh, owner names, owner kinds, members, node points): every meshed part but the carbon (as l2_field.scene), the carbon as
    tubes by member"""
    move = move or {}
    P, mem = frame_members(F)
    P = dict(P); P.update({k: np.asarray(v, float) for k, v in move.items()})
    mem = [m for m in mem if m["name"] not in drop and f"{m['b']}-{m['a']}" not in drop] + list(adds)
    ms, own, kind = [], [], []
    for p in A["parts"]:
        if p["name"] in skip or not p.get("mesh") or p.get("material") == "carbon":
            continue
        nm = p["name"]
        if nm.startswith("node ") and (nm[5:] in move or nm[5:] in no_node):
            continue                                    # a moved node is drawn as a ball below; a removed one not at all
        if nm.startswith("dome ") and nm[5:] in no_node:
            continue
        f = LF.resolve(p["mesh"], asm_path)
        if f is None:
            continue
        try:
            m = trimesh.load(f, force="mesh")
        except Exception:
            continue
        if p.get("pose"):
            m.apply_transform(np.asarray(p["pose"], float))
        ms.append(m); own += [nm] * len(m.faces); kind += [LF.kind_of(nm, p)] * len(m.faces)
    for n, q in move.items():
        if n in no_node:
            continue
        b = trimesh.creation.icosphere(subdivisions=2, radius=node_r); b.apply_translation(q)
        ms.append(b); own += [f"node {n}"] * len(b.faces); kind += ["nodes"] * len(b.faces)
    for m in mem:
        c = _cyl(P[m["a"]], P[m["b"]], m["od"] / 2)
        ms.append(c); own += [m["name"]] * len(c.faces); kind += ["3 mm rods" if m["od"] < 4.5 else "6 x 4 tubes"] * len(c.faces)
    for k, pr in enumerate(A.get("props", [])):
        d = trimesh.creation.cylinder(radius=pr["r_mm"], height=2 * pr.get("half_t_mm", 4.0), sections=64)
        d.apply_translation(pr["centre"]); ms.append(d); own += [f"prop {k + 1} disc"] * len(d.faces); kind += ["props"] * len(d.faces)
    return trimesh.util.concatenate(ms), np.array(own), np.array(kind), mem, P


def rays(A, d_az=2.0, base=None, axis=None):
    """l2_field.run's grid exactly: optical centre, directions, elevation (deg), and the L2's frame"""
    L2 = A["design_params"]["L2"]; t = math.radians(L2["tilt"])
    base = np.asarray(L2["base"], float) if base is None else np.asarray(base, float)
    axis = np.array([math.cos(t), 0.0, -math.sin(t)]) if axis is None else np.asarray(axis, float)
    a, e1, e2 = LF.frame(axis)
    O = base + LF.OPT_H * a
    n_az = int(round(360.0 / d_az)); s0 = math.sin(math.radians(-LF.NEG_DEG))
    n_el = int(round((1.0 - s0) / math.radians(d_az)))
    s = s0 + (np.arange(n_el) + 0.5) * (1.0 - s0) / n_el
    el = np.arcsin(s); az = np.radians((np.arange(n_az) + 0.5) * d_az)
    E, Z = np.meshgrid(el, az, indexing="ij")
    D = (np.cos(E)[..., None] * (np.cos(Z)[..., None] * e1 + np.sin(Z)[..., None] * e2) + np.sin(E)[..., None] * a).reshape(-1, 3)
    return O, D, np.degrees(E.ravel()), (a, e1, e2)


def run(asm_path, frm_path, d_az=2.0, drop=(), adds=(), move=None, node_r=8.0, no_node=(), label=None, png=None, title=None):
    A = json.load(open(asm_path)); F = json.load(open(frm_path))
    O, D, elv, fr = rays(A, d_az)
    S, own, kind, mem, P = scene(A, asm_path, F, drop, adds, move, node_r, no_node)
    tri = S.ray.intersects_first(np.tile(O, (len(D), 1)), D)
    hit = tri >= 0
    who = np.full(len(D), "", dtype=object); who[hit] = own[tri[hit]]
    knd = np.full(len(D), "", dtype=object); knd[hit] = kind[tri[hit]]
    out = dict(assembly=os.path.relpath(os.path.abspath(asm_path)), frame=os.path.relpath(os.path.abspath(frm_path)), label=label,
               optical_centre=O.round(2).tolist(), axis=fr[0].round(4).tolist(), rays=int(len(D)), d_az_deg=d_az,
               edits=dict(drop=list(drop), add=[f"{m['a']}-{m['b']} od {m['od']:g}" for m in adds],
                          move={k: np.round(v, 2).tolist() for k, v in (move or {}).items()}, node_r_mm=node_r if move else None,
                          no_node=list(no_node)),
               tags="meshes M (bought envelopes C), carbon tubes from the frame C, optical centre height E, ball nodes E",
               note="share of the L2's field (solid angle) whose first hit is that member; equal-area rays as duet/tests/l2_field.py")
    for mode, lo in (("normal", 0.0), ("negative", -LF.NEG_DEG)):
        sel = elv >= lo; n = int(sel.sum()); b = hit & sel
        by = {}
        for w in who[b]:
            by[w] = by.get(w, 0) + 1
        out[mode] = dict(elev_from_deg=lo, rays=n, blocked_pct=round(100.0 * b.sum() / n, 2),
                         by_member={k: round(100.0 * v / n, 2) for k, v in sorted(by.items(), key=lambda x: -x[1])},
                         by_kind={k: round(100.0 * int(((knd == k) & b).sum()) / n, 2) for k in LF.KINDS if ((knd == k) & b).any()})
    if png:
        draw_polar(png, S, own, mem, P, O, fr, out, title or label)
        out["png"] = os.path.relpath(os.path.abspath(png))
    return out


def _font(sz):
    from PIL import ImageFont
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/opentype/inter/Inter-Regular.otf"):
        if os.path.exists(f):
            return ImageFont.truetype(f, sz)
    return ImageFont.load_default(size=sz)


def draw_polar(png, S, own, mem, P, O, fr, out, title, px=440, legend_w=250):
    """the field as a disc, drawn from the geometry (not the rays): straight ahead in the middle, radius = angle off the axis (90 deg
    the base plane, solid ring; 93 deg the negative mode, dashed). Up in the picture is the drone's up. Rods are drawn as their
    tubes (width = the angle they subtend), printed parts as their triangles, far first; the legend reads each member's share
    (normal mode, from the rays)"""
    from PIL import Image, ImageDraw
    a = fr[0]
    up = np.array([0.0, 0.0, 1.0]); up = up - a * (up @ a); up /= np.linalg.norm(up); rt = np.cross(a, up)   # seen from the L2: +y (left) on the left
    ss = 3; W = (px + legend_w) * ss; H = (px + 64) * ss
    img = Image.new("RGB", (W, H), (255, 255, 255)); dr = ImageDraw.Draw(img)
    cx, cy, R = (px // 2) * ss, (px // 2 + 44) * ss, (px // 2 - 16) * ss
    k = R / 93.0
    dr.ellipse([cx - R, cy - R, cx + R, cy + R], fill=(232, 241, 248))
    r90 = 90 * k
    dr.ellipse([cx - r90, cy - r90, cx + r90, cy + r90], fill=(245, 249, 252))
    for deg in (30, 60):
        rr = deg * k; dr.ellipse([cx - rr, cy - rr, cx + rr, cy + rr], outline=(200, 208, 216), width=ss)

    def proj(Q):
        V = np.atleast_2d(Q) - O; d = np.linalg.norm(V, axis=1); U = V / d[:, None]
        th = np.degrees(np.arccos(np.clip(U @ a, -1, 1))); ph = np.arctan2(U @ up, U @ rt)
        return cx + th * k * np.cos(ph), cy - th * k * np.sin(ph), th, d

    names = [n for n, _ in sorted(out["negative"]["by_member"].items(), key=lambda x: -x[1])]
    col = {n: PALETTE[i % len(PALETTE)] for i, n in enumerate(names)}
    items = []                                                      # (distance, what to draw)
    rods = {m["name"]: m for m in mem}
    for n in names:
        if n in rods:
            m = rods[n]; t = np.linspace(0, 1, 500)[:, None]; Q = P[m["a"]] + t * (P[m["b"]] - P[m["a"]])
            x, y, th, d = proj(Q)
            w = np.degrees(np.arcsin(np.clip(m["od"] / 2 / d, 0, 1))) * k
            for i in np.nonzero(th <= 94.0)[0]:
                items.append((d[i], ("c", x[i], y[i], max(w[i], 0.6 * ss), col[n])))
        else:
            fi = np.nonzero(own == n)[0]
            if not len(fi):
                continue
            T = S.triangles[fi]; x, y, th, d = proj(T.reshape(-1, 3))
            x, y, th, d = (v.reshape(-1, 3) for v in (x, y, th, d))
            for j in range(len(fi)):
                if th[j].min() <= 94.0 and th[j].max() < 120:
                    items.append((d[j].mean(), ("p", list(zip(x[j], y[j])), col[n])))
    for _, it in sorted(items, key=lambda z: -z[0]):
        if it[0] == "c":
            _, x_, y_, w_, c_ = it; dr.ellipse([x_ - w_, y_ - w_, x_ + w_, y_ + w_], fill=c_)
        else:
            dr.polygon(it[1], fill=it[2], outline=it[2])
    mask = Image.new("L", (W, H), 0); ImageDraw.Draw(mask).ellipse([cx - R, cy - R, cx + R, cy + R], fill=255)
    img = Image.composite(img, Image.new("RGB", (W, H), (255, 255, 255)), mask); dr = ImageDraw.Draw(img)
    dr.ellipse([cx - r90, cy - r90, cx + r90, cy + r90], outline=(30, 30, 30), width=2 * ss)
    for t in range(0, 360, 8):
        dr.arc([cx - R, cy - R, cx + R, cy + R], t, t + 4, fill=(80, 80, 80), width=ss)
    f1, f2, f3 = _font(14 * ss), _font(12 * ss), _font(11 * ss)
    for n in names:                                                 # each member named at its patch
        if n in rods:
            m = rods[n]; t = np.linspace(0, 1, 200)[:, None]; Q = P[m["a"]] + t * (P[m["b"]] - P[m["a"]])
            x, y, th, d = proj(Q); keep = th <= 80
            if not keep.any():
                keep = th <= 93
            if not keep.any():
                continue
            ii = np.nonzero(keep)[0]; i = ii[len(ii) // 2]; X, Y = x[i], y[i]
        else:
            T = S.triangles[np.nonzero(own == n)[0]].reshape(-1, 3); x, y, th, d = proj(T); keep = th <= 93
            if not keep.any():
                continue
            X, Y = float(np.mean(x[keep])), float(np.mean(y[keep]))
        tw = dr.textlength(n, font=f3)
        dr.rectangle([X + 5 * ss, Y - 8 * ss, X + 8 * ss + tw, Y + 6 * ss], fill=(255, 255, 255))
        dr.text((X + 6 * ss, Y - 8 * ss), n, fill=(0, 0, 0), font=f3)
    dr.text((10 * ss, 6 * ss), title or "", fill=(0, 0, 0), font=f1)
    dr.text((10 * ss, 24 * ss), f"blocked {out['normal']['blocked_pct']:.2f} % of the field (E)", fill=(60, 60, 60), font=f2)
    dr.text((cx - 9 * ss, cy - R - 15 * ss), "up", fill=(90, 90, 90), font=f3)
    dr.text((cx - 16 * ss, cy + R + 1 * ss), "down", fill=(90, 90, 90), font=f3)
    dr.text((cx + R - 8 * ss, cy - R + 4 * ss), "right", fill=(90, 90, 90), font=f3)
    dr.text((cx - R + 2 * ss, cy - R + 4 * ss), "left", fill=(90, 90, 90), font=f3)
    x0 = (px + 10) * ss; y0 = 52 * ss
    dr.text((x0, y0 - 20 * ss), "first hit, % of the field", fill=(0, 0, 0), font=f2)
    for n in names[:14]:
        v = out["normal"]["by_member"].get(n, 0.0)
        dr.rectangle([x0, y0 + 3 * ss, x0 + 11 * ss, y0 + 14 * ss], fill=col[n])
        dr.text((x0 + 16 * ss, y0), f"{n}  {v:.2f}", fill=(0, 0, 0), font=f2); y0 += 18 * ss
    if not names:
        dr.text((x0, y0), "nothing of the drone", fill=(0, 0, 0), font=f2)
    yb = H - 56 * ss
    for s_ in ("seen from the L2, up is up", "middle: straight ahead", "solid ring: base plane (90 deg)", "dashed ring: -3 deg mode"):
        dr.text((x0, yb), s_, fill=(90, 90, 90), font=f3); yb += 13 * ss
    img = img.resize((W // ss, H // ss), Image.LANCZOS)
    os.makedirs(os.path.dirname(os.path.abspath(png)), exist_ok=True)
    img.save(png, optimize=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("assembly"); ap.add_argument("frame"); ap.add_argument("--out", required=True); ap.add_argument("--png")
    ap.add_argument("--label"); ap.add_argument("--title"); ap.add_argument("--daz", type=float, default=2.0)
    ap.add_argument("--drop"); ap.add_argument("--add"); ap.add_argument("--move"); ap.add_argument("--node-r", type=float, default=8.0)
    ap.add_argument("--no-node", default="")
    a = ap.parse_args()
    drop, adds, mv = parse_edits(a.drop, a.add, a.move)
    r = run(a.assembly, a.frame, a.daz, drop, adds, mv, a.node_r, [x for x in a.no_node.split(",") if x], a.label, a.png, a.title)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(r, open(a.out, "w"), indent=1)
    print(json.dumps({k: dict(blocked_pct=r[k]["blocked_pct"], by_member=r[k]["by_member"]) for k in ("normal", "negative")}))


if __name__ == "__main__":
    main()
