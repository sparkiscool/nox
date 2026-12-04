"""add the rod-room node test to the page's overnight block (content.json "overnight", top): Spark 4 Dec, "I'm wondering why
topology so far seems to just grow the base of the node and never webbing around the rod inserts that stick out why is that" and
"it should grow around the rods instead". One card: per test node a picture (the drawn node beside each topology run, one view and
one scale, and a cut through its sockets with the fixed bore linings and seat marked), a table of grams (M) and worst index (F),
and the line on why the old setup only grew the base.

Reads only committed files: each node's setup (duet/<drone>/topo/rodroom/<part>/: orig.stl, drawn.stl, setup.json) and runs
(rodroom_g100, _g80, _g60: summary.json, <part>_drone.stl). Pictures: PIL only, embedded as PNG data URIs.
    python3 duet/viewer/content_nodes.py
"""
import base64, io, json, os
import numpy as np
import trimesh
from PIL import Image, ImageDraw

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
P = os.path.join(ROOT, "duet/viewer/content.json")
TITLE = "Nodes grown round the rods (4 Dec)"
PAS = "rodroom"
NODES = [  # (drone label, setup dir, runs dir, part, frame json)
    ("Overseer", "duet/overseer/topo", "duet/overseer/topo_runs", "B1", "duet/overseer/overseer_duet.frame.json"),
    ("Scout", "duet/scout/topo", "runs/duet_scout_topo", "B1", "duet/scout/scout_duet.frame.json"),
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


def node_picture(drone, sdir, rdir, part, fj):
    sd = os.path.join(sdir, PAS, part)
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
    meshes = [("drawn", drawn, None)]
    for tag, nm in SCALES:
        f = os.path.join(rdir, part, f"{PAS}_{tag}", f"{part}_drone.stl")
        sm = os.path.join(ROOT, rdir, part, f"{PAS}_{tag}", "summary.json")
        if os.path.exists(os.path.join(ROOT, f)) and os.path.exists(sm):
            meshes.append((f"{tag} ({nm})", load_drone(f), json.load(open(sm))))
    ext = max(float(np.max(np.abs(m.vertices - c))) for _, m, _ in meshes)
    s = 0.46 * TILE / ext
    top = [label(draw_mesh(m, c, n, s, GREY if k == 0 else BLUE), f"{drone} {part}: {nm}") for k, (nm, m, _) in enumerate(meshes)]
    bot = [label(draw_cut(m, fixed, c, n, e1, s), "cut through the sockets") for _, m, _ in meshes]
    W = Image.new("RGB", (TILE * len(meshes) + 6 * (len(meshes) - 1), TILE * 2 + 6), (225, 225, 225))
    for k, (a, b) in enumerate(zip(top, bot)):
        W.paste(a, (k * (TILE + 6), 0)); W.paste(b, (k * (TILE + 6), TILE + 6))
    buf = io.BytesIO(); W.save(buf, "PNG", optimize=True)
    return buf.getvalue(), meshes, js


def main():
    C = json.load(open(P))
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if str(g.get("title", "")) != TITLE]
    figs, rows = [], []
    for drone, sdir, rdir, part, fj in NODES:
        try:
            png, meshes, js = node_picture(drone, sdir, rdir, part, fj)
        except FileNotFoundError:
            continue
        out = os.path.join(ROOT, rdir, part, f"{PAS}_picture.png")
        open(out, "wb").write(png)
        u = "data:image/png;base64," + base64.b64encode(png).decode()
        figs.append(f'<figure style="margin:4px 0"><img src="{u}" alt="{drone} {part}: drawn node beside each rod-room run, and a cut '
                    f'through its sockets" style="width:100%;max-width:960px;height:auto;display:block;margin:0 auto;'
                    f'background:#fff;border-radius:6px"><figcaption style="font-size:12px">{drone} {part}. Top: drawn (grey) and each run '
                    f'(blue), same view and scale. Bottom: the cut through the sockets, the fixed bore linings and seat in orange.'
                    f'</figcaption></figure>')
        rr = js.get("rod_room") or {}
        s0 = next((sm for _, _, sm in meshes[1:] if sm), {})
        rows.append([f"{drone} {part}", "drawn", f"{s0.get('mass_drawn_g', '')}", f"{s0.get('worst_drawn', '')}", "", ""])
        for nm, _, sm in meshes[1:]:
            g = sm.get("gate") or {}
            ok = (g.get("gate") or {}).get("ok") and (g.get("wall2") or {}).get("ok")
            why = "; ".join(str(x) for x in (sm.get("accept_fail") or []))
            rows.append(["", nm, f"{sm.get('mass_topo_g')}", f"{sm.get('worst_topo')}", "PASS" if ok else "FAIL",
                         "yes" if sm.get("accepted") else ("no: " + why if why else "no")])
        rows.append(["", f"fixed {rr.get('fixed_mm3', 0) / 1000:.2f} cm3 (C) of {js.get('orig_mm3', 0) / 1000:.2f}", "", "",
                     "", f"room {rr.get('room_mm3', 0) / 1000:.1f} cm3 (C)"])
    card = dict(
        title=TITLE, wide=True, svg="".join(figs),
        text=("Why the old runs only grew the base: each socket's whole collar was fixed, and the room was a thin shell over those "
              "collars plus a ball at the centre, so there was no room between sockets or round them. Now only a 2 mm lining round "
              "each bore, the seat and the screw bosses are fixed (C); the rest of the node is room round and between the sockets, "
              "with every rod, prop disc, sensor view and bumper path kept clear. Same loads as before (F)."),
        headers=["Node", "Part", "g (M)", "Worst index (F)", "Solid check", "Taken"], rows=rows,
        note=("Worst index: the highest strength index over the node's own landing and crash cases on the same grid (F); 1 is the "
              "limit, lower is stronger. A run is taken only if it is no weaker than drawn, passes the solid check on the exact file, "
              "has no wall under 2 mm and fits the 180 bed. Setup: duet/lib/node_room.py (--rod-room)."))
    ov["groups"][0:0] = [card]
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("nodes card:", len(figs), "pictures,", sum(len(f) for f in figs) // 1024, "KB")


if __name__ == "__main__":
    main()
