"""one node up close (4 Dec): the drawn node next to the node grown round its rods, in 3D, for each drone, with the rods in their
sockets. Spark (4 Dec): "Can I see what one newly generated node looks like".

Writes duet/viewer/site/data/node_<drone>_<node>.json (both meshes decimated and packed like build.py _pack, the rods as stubs,
the node at the origin, drone frame, z up) and the card "Nodes grown round the rods: one node up close (4 Dec)" at the top of
content.json "overnight" (shown in its own band, build.py NODES). Reads the drawn node from duet/<drone>/meshes/node_<n>.stl and
the grown one from the rod-room ranking run (runs/duet_scout_topo/<N>/<run>/<N>_drone.stl, duet/overseer/topo_runs/<N>/<run>/
<N>_drone.stl and its summary.json) under SRC (default the repo root; NODE_SRC overrides it while the run is still in a worktree).

    python3 duet/viewer/content_node_preview.py [repo root]
"""
import base64, html, json, os, sys
import numpy as np
import trimesh

ROOT = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("NOX_ROOT", os.path.abspath(os.path.join(os.path.dirname(__file__), "../..")))
SRC = os.environ.get("NODE_SRC", ROOT)
P = os.path.join(ROOT, "duet/viewer/content.json")
DATA = os.path.join(ROOT, "duet/viewer/site/data")
TITLE = "Nodes grown round the rods: one node up close (4 Dec)"
NODE, RUN = "B1", "rr_lin26_rk2"
DRONES = {
    "scout": dict(name="Scout", frame="duet/scout/scout_duet.frame.json", drawn="duet/scout/meshes/node_b1.stl",
                  run=f"runs/duet_scout_topo/{NODE}/{RUN}"),
    "overseer": dict(name="Overseer", frame="duet/overseer/overseer_duet.frame.json", drawn="duet/overseer/meshes/node_b1.stl",
                     run=f"duet/overseer/topo_runs/{NODE}/{RUN}"),
}
TARGET = {"drawn": 2200, "grown": 4200}          # triangles on the page (the page must stay under 10 MB)
OS_FIXED = round(100 * 9818 / 11348)               # the Overseer B1 fixed share: drawn 11348 mm3, fixed 9818 (C, the run log)


def b64(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()


def pack(V, F):
    """the same packing as build.py _pack: int16 positions over the box, u16 indices"""
    mn = V.min(0).astype(np.float64); sp = np.maximum(V.max(0).astype(np.float64) - mn, 1e-6)
    q = np.clip(np.round((V - mn) / sp * 65535) - 32768, -32768, 32767).astype("<i2")
    it = 16 if len(V) < 65536 else 32
    return {"mn": [round(float(v), 4) for v in mn], "sp": [round(float(v), 5) for v in sp], "p": b64(q),
            "i": b64(F.astype("<u2" if it == 16 else "<u4")), "it": it, "nv": int(len(V)), "nt": int(len(F))}


def decimate(V, F, target):
    """manifold edge collapse, the tolerance raised until the count is near the target (build.py decimate, in short)"""
    if len(F) <= target:
        return V, F
    import manifold3d as mf
    M = mf.Manifold(mf.Mesh(vert_properties=np.asarray(V, np.float32), tri_verts=np.asarray(F, np.uint32)))
    if M.status() != mf.Error.NoError:
        m = trimesh.Trimesh(V, F, process=True); m.merge_vertices()
        M = mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
    diag = float(np.linalg.norm(V.max(0) - V.min(0)))
    S, tol, n = M, diag * 2e-4, M.num_tri()
    for _ in range(60):
        if n <= target or tol > diag * 0.03:
            break
        S2 = S.simplify(tol); n2 = S2.num_tri()
        if n2 == 0:
            break
        if n2 < target * 0.7 and n > target * 1.1:
            tol /= 1.25; continue
        if n2 > n * 0.97:
            tol *= 1.5
        if n2 < n:
            S, n = S2, n2
    mm = S.to_mesh()
    return np.asarray(mm.vert_properties[:, :3], np.float64), np.asarray(mm.tri_verts, np.int64)


def rods(frame, V):
    """each rod at the node as [x0, y0, z0, x1, y1, z1, r]: from the bottom of its socket to 20 mm past the mouth (C)"""
    J = json.load(open(os.path.join(ROOT, frame)))
    N, names = np.array(J["nodes"], float), J["node_names"]
    i = names.index(NODE)
    out = []
    for m in J["members"]:
        if i not in (m["i"], m["j"]):
            continue
        o = m["j"] if m["i"] == i else m["i"]
        s = m.get("socket_i" if m["i"] == i else "socket_j") or {}
        u = N[o] - N[i]; u /= np.linalg.norm(u)
        t = V @ u; rad = np.linalg.norm(V - np.outer(t, u), axis=1)
        bore, wall = float(s.get("bore_mm", 3.2)), float(s.get("wall_mm", 3.0))
        near = rad <= bore / 2 + wall + 0.8
        mouth = float(t[near].max()) if near.any() else 10.0
        a, b = (mouth - float(s.get("depth_mm", 10))) * u, (mouth + 20.0) * u
        r = 3.0 if bore > 5 else 1.5
        out.append([round(float(x), 2) for x in (*a, *b)] + [r])
    return out


def load(path, at):
    m = trimesh.load(path, force="mesh")
    return np.asarray(m.vertices, np.float64) - at, np.asarray(m.faces, np.int64)


def one(drone):
    d = DRONES[drone]
    J = json.load(open(os.path.join(ROOT, d["frame"])))
    at = np.array(J["nodes"][J["node_names"].index(NODE)], float)
    run = os.path.join(SRC, d["run"])
    S = json.load(open(os.path.join(run, "summary.json")))
    Vd, Fd = load(os.path.join(ROOT, d["drawn"]), at)
    Vg, Fg = load(os.path.join(run, f"{NODE}_drone.stl"), at)
    full = {"drawn": (Vd, Fd), "grown": (Vg, Fg)}
    parts = {}
    for k, (V, F) in full.items():
        V2, F2 = decimate(V, F, TARGET[k])
        parts[k] = pack(V2.astype(np.float32), F2)
    mark = None
    w = ((S.get("gate") or {}).get("wall2") or {})
    if w and not w.get("ok"):
        # the wall check reads the engine-frame file; carry its point into the drone frame by the fit between the two files
        A = trimesh.load(os.path.join(run, f"{NODE}.stl"), force="mesh").vertices
        B = trimesh.load(os.path.join(run, f"{NODE}_drone.stl"), force="mesh").vertices
        if len(A) == len(B):
            M = np.linalg.lstsq(np.c_[A, np.ones(len(A))], B, rcond=None)[0]
            import ast
            line = w["line"]; rec = ast.literal_eval(line[line.index("{"):])
            tw = (rec.get("thin_walls") or [{}])[0]
            if tw.get("at"):
                p = np.r_[tw["at"], 1.0] @ M - at
                mark = {"at": [round(float(x), 2) for x in p], "mm": tw.get("thick_mm")}
    g_grown = S.get("mass_topo_g") or S.get("mass_engine_g")
    info = dict(drone=drone, name=d["name"], node=NODE, g_drawn=S.get("mass_drawn_g"), g_grown=g_grown,
                worst_drawn=S.get("worst_drawn"), worst_grown=S.get("worst_topo"), case=str(S.get("worst_topo_case", "")).split(":")[0],
                gate=bool(((S.get("gate") or {}).get("gate") or {}).get("ok")), wall2=bool(w.get("ok", True)),
                tri_full={k: int(len(v[1])) for k, v in full.items()})
    out = dict(info=info, parts=parts, rods=rods(d["frame"], Vd), mark=mark)
    os.makedirs(DATA, exist_ok=True)
    fn = os.path.join(DATA, f"node_{drone}_{NODE}.json")
    json.dump(out, open(fn, "w"), separators=(",", ":"))
    print(f"{fn}: {os.path.getsize(fn) // 1024} kB, drawn {parts['drawn']['nt']} / grown {parts['grown']['nt']} tris, mark {mark}")
    return info


def poster(drone):
    """a still of the 3D view's first frame (node_poster.py), shown while it loads and kept where WebGL cannot start"""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import node_poster, tempfile
    fp = os.path.join(tempfile.mkdtemp(prefix="nodeposter-"), f"{drone}.jpg")
    node_poster.poster(os.path.join(DATA, f"node_{drone}_{NODE}.json"), fp)
    return "data:image/jpeg;base64," + base64.b64encode(open(fp, "rb").read()).decode()


def viewer(info):
    return (f'<figure class="nodev" data-src="data/node_{info["drone"]}_{NODE}.json" role="group" '
            f'aria-label="{html.escape(info["name"])} node {NODE} in 3D: drawn in grey, grown round its rods in green">'
            f'<div class="nodestage"><img class="nodeposter" alt="" src="{poster(info["drone"])}">'
            f'<p class="nodemsg">Loading the {html.escape(info["name"])} node in 3D</p></div>'
            f'<figcaption><span class="nk nkd">drawn</span> and <span class="nk nkg">grown round the rods</span> side by side, '
            f'<span class="nk nkr">rods</span> in their sockets. Drag to turn, scroll to zoom.</figcaption></figure>')


def main():
    infos = [one(dr) for dr in ("scout", "overseer")]
    C = json.load(open(P))
    ov = C.setdefault("overnight", dict(lede="", groups=[]))
    ov["groups"] = [g for g in ov.get("groups", []) if g.get("title") != TITLE]
    sc, os_ = infos
    rows = []
    for x in infos:
        note = "passes" if x["gate"] and x["wall2"] else ("one wall under 2 mm, not fixed yet" if x["gate"] else "fails the solid check")
        rows.append([x["name"] + " " + NODE, f'{x["g_drawn"]:.1f}', f'{x["g_grown"]:.1f}', f'{x["worst_drawn"]:.2f}',
                     f'{x["worst_grown"]:.2f}', note])
    fixed = OS_FIXED
    svg = (f'<p style="margin:2px 0 8px"><b>The same node twice: as drawn, and grown by topology with room all round its rods. '
           f'The {sc["name"]} one grew webs between its sockets: the same weight and about '
           f'{round(100 * (1 - sc["worst_grown"] / sc["worst_drawn"]))} % less loaded in its worst landing. The {os_["name"]} one '
           f'barely did, see under its view.</b></p>'
           + '<p style="margin:8px 0 2px"><b>Scout B1</b></p>' + viewer(sc)
           + '<p style="margin:8px 0 2px"><b>Overseer B1</b></p>' + viewer(os_)
           + f'<p style="margin:2px 0 8px">The {os_["name"]} node grew almost no web: the 2 mm lining over its deep sockets (13.5 to 22.5 mm) '
           f'and the bumper seat are about {fixed} % of the node (C), so at the drawn weight only about 2 g was free to place and it '
           f'went into the collars. Runs with more grams, a lining only over the bonded length, and shorter sockets are being '
           f'compared next. The red dot is one wall 1.4 mm thick, under the 2 mm minimum.</p>')
    g = dict(title=TITLE, wide=True, svg=svg,
             text=("The old setup drew each socket's whole collar and the hub as fixed and only let topology add a thin shell on "
                   "top, so it could only grow the base. This one fixes just a 2 mm lining round each rod bore and the bumper seat; "
                   "the rest of the collars, the hub and the space between neighbouring sockets are room, so material can run out "
                   "along the rods and web between them. One node per drone so far; the other variants are still being ranked, "
                   "then the winner runs on every node."),
             headers=["Node", "Drawn g (M)", "Grown g (M)", "Drawn worst (F)", "Grown worst (F)", "Solid check"], rows=rows,
             note=("Worst: the highest strength use over the node's landing and 35 g crash cases, 1.0 breaks (F, frame model); "
                   f"both worst cases are one foot first at 30 deg. The page shows each node cut down to a few thousand triangles; "
                   f"the print files keep every one. Run {RUN} on the branch."))
    ov["groups"].insert(0, g)
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("node card written:", len(json.dumps(g)) // 1024, "kB")


if __name__ == "__main__":
    main()
