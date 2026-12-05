"""add the node room test to the page's overnight block (content.json "overnight", top): Spark 4 Dec, "it should grow around the
rods instead", and 5 Dec, "It looks like the full tube for the rid is till there I thought we are not using base geometrical shapes
to grow from" (the skin room: only the bonded skin of each bore, the seat face and the insert bosses fixed; duet/lib/node_room.py).

Visuals only (Spark 5 Dec: "too much data on that page no data just visuals"): one card, per test node one picture (what is fixed,
the drawn node and each picked run, one view and one scale, and below each a cut through the sockets with the fixed skin in orange)
and a one-line label. Every number lives in duet/overseer/NOTES.md and duet/scout/WEIGHT.md, "Node room (rod room)".

The picture follows the pick (<runs>/<part>/rr_pick.json: {"variant", "setup" (the setup pass, default rr_<variant>), "why",
"caption" (the one-line label), "runs": [[folder, label], ...]}); without one, the first rod-room runs (rodroom_g100, _g80, _g60). A
node with no pick and no runs (NA: no room, wholly in the L2's view) shows its drawn node and what is fixed. Reads only committed files: each node's setup (duet/<drone>/topo/<pass>/<part>/:
orig.stl, drawn.stl, cuts.stl, setup.json) and runs (summary.json, <part>_drone.stl). Pictures: PIL only, PNG data URIs.
    python3 duet/viewer/content_nodes.py
"""
import base64, html, io, json, os
import numpy as np
import trimesh
from PIL import Image, ImageDraw

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
P = os.path.join(ROOT, "duet/viewer/content.json")
TITLE = "Nodes grown to the requirement (5 Dec)"
OLD = ("Nodes grown round the rods (4 Dec)", "Nodes grown round the rods (5 Dec)")          # cards this one replaces
PAS = "rodroom"
NODES = [  # (drone label, setup dir, runs dir, part, frame json); the Overseer only (Spark 4 Dec: "we dont ned to work on the scout")
    ("Overseer", "duet/overseer/topo", "duet/overseer/topo_runs", p, "duet/overseer/overseer_duet.frame.json")
    for p in ("B0", "B1", "B2", "B3", "B7", "T0", "T1", "T2", "T3", "CML", "RB", "NA", "S0", "RC")
]
SCALES = (("g100", "equal mass"), ("g80", "x 0.8"), ("g60", "x 0.6"))
TILE = 230
BLUE, GREY, FIX, BG = (64, 140, 200), (150, 150, 150), (226, 120, 40), (255, 255, 255)


def load_drone(path, R=None):
    m = trimesh.load(os.path.join(ROOT, path), force="mesh")
    if R is not None:                                   # print frame -> drone frame
        T = np.eye(4); T[:3, :3] = np.asarray(R, float).T
        m.apply_transform(T)
    return m


def frame_node(fj, part):
    f = json.load(open(os.path.join(ROOT, fj)))
    nn = f["node_names"]; i = nn.index(part)
    c = np.asarray(f["nodes"][i], float)
    axes = []
    for m in f["members"]:
        if i in (m["i"], m["j"]) and (m.get("socket_i" if m["i"] == i else "socket_j") or {}).get("printed_body") == part:
            o = m["j"] if m["i"] == i else m["i"]
            d = np.asarray(f["nodes"][o], float) - c
            if np.linalg.norm(d) > 1e-6:
                axes.append(d / np.linalg.norm(d))
    return c, axes


def cut_plane(c, axes):
    """the plane through the node that holds its socket axes best: the pair's normal with the least sum |n . u| over the axes"""
    best = None
    for a in range(len(axes)):
        for b in range(a + 1, len(axes)):
            n = np.cross(axes[a], axes[b])
            if np.linalg.norm(n) < 0.2:
                continue
            n /= np.linalg.norm(n)
            s = sum(abs(float(n @ u)) for u in axes)
            if best is None or s < best[0]:
                best = (s, n, axes[a])
    n = best[1]
    if n @ (c - np.array([0.0, 0.0, c[2]])) < 0:        # seen from outside the drone
        n = -n
    return n


def basis(view):
    d = np.asarray(view, float); d /= np.linalg.norm(d)
    up = np.array([0.0, 0.0, 1.0]) if abs(d[2]) < 0.95 else np.array([1.0, 0.0, 0.0])
    r = np.cross(up, d); r /= np.linalg.norm(r)
    return d, r, np.cross(d, r)


def draw_mesh(m, c, view, s, fill):
    d, r, u = basis(view)
    P = m.vertices - c
    a, b, z = P @ r, P @ u, P @ d
    ss = 2; W = TILE * ss
    X = W / 2 + a * s * ss; Y = W / 2 - b * s * ss
    F = m.faces
    lit = np.array([0.35, -0.45, 0.82]); lit = lit / np.linalg.norm(lit)
    L = lit[0] * r + lit[1] * u + lit[2] * d
    sh = 0.35 + 0.65 * np.clip(m.face_normals @ L, 0, 1)
    vis = (m.face_normals @ d) > -0.05
    order = np.argsort(z[F].mean(1))
    im = Image.new("RGB", (W, W), BG); dr = ImageDraw.Draw(im)
    for k in order:
        if not vis[k]:
            continue
        col = tuple(int(ch * sh[k] + 20 * (1 - sh[k])) for ch in fill)
        dr.polygon([(X[i], Y[i]) for i in F[k]], fill=col)
    return im.resize((TILE, TILE), Image.LANCZOS)


def draw_cut(m, fixed, c, n, e1, s):
    """the section of m (and of the fixed bodies over it) by the plane through c with normal n, in (e1, n x e1)"""
    e2 = np.cross(n, e1)
    ss = 2; W = TILE * ss
    im = Image.new("RGB", (W, W), BG); dr = ImageDraw.Draw(im)

    to2 = np.linalg.inv(np.column_stack([np.r_[e1, 0], np.r_[e2, 0], np.r_[n, 0], np.r_[c, 1]]))   # world -> (e1, e2, n) at c

    def fill_section(mesh, col):
        if mesh is None:
            return
        sec = mesh.section(plane_origin=c, plane_normal=n)
        if sec is None:
            return
        for ent in sec.entities:
            pts = sec.vertices[ent.points] - c
            xy = [(W / 2 + float(p @ e1) * s * ss, W / 2 - float(p @ e2) * s * ss) for p in pts]
            if len(xy) >= 3:
                dr.polygon(xy, outline=col, fill=None)
        try:
            p2, _ = sec.to_planar(to_2D=to2, check=False)
            for poly in p2.polygons_full:
                ext = [(W / 2 + x * s * ss, W / 2 - y * s * ss) for x, y in np.asarray(poly.exterior.coords)]
                dr.polygon(ext, fill=col)
                for h in poly.interiors:
                    dr.polygon([(W / 2 + x * s * ss, W / 2 - y * s * ss) for x, y in np.asarray(h.coords)], fill=BG)
        except Exception:                                  # noqa: BLE001  (an open section: outlines only)
            pass
    fill_section(m, BLUE)
    fill_section(fixed, FIX)
    return im.resize((TILE, TILE), Image.LANCZOS)


def label(im, txt):
    dr = ImageDraw.Draw(im)
    dr.rectangle([0, 0, TILE, 16], fill=(245, 245, 245))
    dr.text((4, 2), txt, fill=(30, 30, 30))
    return im


def pick_of(rdir, part):
    f = os.path.join(ROOT, rdir, part, "rr_pick.json")
    return json.load(open(f)) if os.path.exists(f) else None


def node_picture(drone, sdir, rdir, part, fj):
    pk = pick_of(rdir, part)
    sd = os.path.join(sdir, (pk.get("setup") or f"rr_{pk['variant']}") if pk else PAS, part)
    js = json.load(open(os.path.join(ROOT, sd, "setup.json")))
    R = js["R_drone_to_print"]
    drawn = load_drone(os.path.join(sd, "orig.stl"), R)
    fixed = load_drone(os.path.join(sd, "drawn.stl"), R)
    cuts = load_drone(os.path.join(sd, "cuts.stl"), R)
    try:                                               # the fixed bodies as the part keeps them (less every cut)
        import manifold3d as mf
        to = lambda t: mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))  # noqa: E731
        fm = (to(fixed) - to(cuts)).to_mesh()
        fixed = trimesh.Trimesh(np.asarray(fm.vert_properties)[:, :3], np.asarray(fm.tri_verts))
    except Exception:                                  # noqa: BLE001
        pass
    c, axes = frame_node(fj, part)
    n = cut_plane(c, axes)
    e1 = axes[0] - n * float(n @ axes[0]); e1 /= np.linalg.norm(e1)
    meshes = [("fixed: skins and bosses", fixed, None), ("drawn", drawn, None)]
    runs = [tuple(x) for x in pk["runs"]] if pk else [(f"{PAS}_{tag}", f"{tag} ({nm})") for tag, nm in SCALES]
    for folder, nm in runs:
        f = os.path.join(rdir, part, folder, f"{part}_drone.stl")
        sm = os.path.join(ROOT, rdir, part, folder, "summary.json")
        if os.path.exists(os.path.join(ROOT, f)) and os.path.exists(sm):
            meshes.append((nm, load_drone(f), json.load(open(sm))))
    ext = max(float(np.max(np.abs(m.vertices - c))) for _, m, _ in meshes)
    s = 0.46 * TILE / ext
    top = [label(draw_mesh(m, c, n, s, (FIX, GREY)[k] if k < 2 else BLUE), nm) for k, (nm, m, _) in enumerate(meshes)]
    bot = [label(draw_cut(None if k == 0 else m, fixed, c, n, e1, s), "cut") for k, (_, m, _) in enumerate(meshes)]
    W = Image.new("RGB", (TILE * len(meshes) + 6 * (len(meshes) - 1), TILE * 2 + 6), (225, 225, 225))
    for k, (a, b) in enumerate(zip(top, bot)):
        W.paste(a, (k * (TILE + 6), 0)); W.paste(b, (k * (TILE + 6), TILE + 6))
    buf = io.BytesIO(); W.save(buf, "PNG", optimize=True)
    return buf.getvalue(), meshes, js


def main():
    C = json.load(open(P))
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if str(g.get("title", "")) not in (TITLE,) + OLD]
    figs = []
    E = html.escape
    for drone, sdir, rdir, part, fj in NODES:
        try:
            png, meshes, js = node_picture(drone, sdir, rdir, part, fj)
        except (FileNotFoundError, ValueError):          # S0: not in the committed frame until the split build lands
            continue
        open(os.path.join(ROOT, rdir, part, f"{PAS}_picture.png"), "wb").write(png)
        u = "data:image/png;base64," + base64.b64encode(png).decode()
        pk = pick_of(rdir, part) or {}
        cap = pk.get("caption") or f"{drone} {part}: fixed skins in orange, drawn in grey, grown in blue; cuts through the sockets below"
        figs.append(f'<figure style="margin:4px 0"><img src="{u}" alt="{E(cap)}" style="width:100%;max-width:1200px;height:auto;'
                    f'display:block;margin:0 auto;background:#fff;border-radius:6px"><figcaption style="font-size:12px">{E(cap)}'
                    f'</figcaption></figure>')
    ov["groups"][0:0] = [dict(title=TITLE, wide=True, svg="".join(figs))]
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("nodes card:", len(figs), "pictures,", sum(len(f) for f in figs) // 1024, "KB")


if __name__ == "__main__":
    main()
