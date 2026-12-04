"""The L2 guard field (4 Dec, Spark: "make sure the guard for the lidar blocks as little of its viewing range as possible"; SPEC 0:
a broad field, not two structures). Every guard layout on one built frame (row 29, the nose and NA taken off, the layout's rods
as 3.0 tubes, its apex a 12 mm ball, E): the L2 field blocked (normal mode and -3 deg, equal-area rays as l2_field.py, by
member), the shell (system_check.cage_shell on the edited rod list and openings), cage first on the convex hull (the L2 anywhere
and outside 93 deg, the props, the rest), every new rod's gap to the prop bands (rod surface to the swept disc), the nose-down
angle where the apex touches before any other cage point (any heading in the front half), carbon change (g, E) and nose length.
    python3 duet/tests/l2_guard_field.py <assembly> <frame> <out.json> [name prefix]
The figures: duet/tests/l2_guard_figs.py. The notes: duet/overseer/NOTES.md, The L2 field."""
import os, sys, json, itertools
import numpy as np, trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import l2_members as LM, l2_field as LF, mesh_common as mc   # noqa: E402
mc.repo_tools()
import system_check as SC   # noqa: E402
asm, frm = sys.argv[1], sys.argv[2]
A = json.load(open(asm)); F = json.load(open(frm))
NOSE = ["NA-T0", "NA-T7", "NA-B0", "NA-B6", "NA-B7"]
GPM = 0.008482                       # 3.0 x 1.5 carbon g per mm (frame section, C)
NODE_G = 5.07                        # node NA as built (M)
O, D, elv, fr = LM.rays(A, 2.0); a = fr[0]
Pf, mem_all = LM.frame_members(F)
P0 = {k: np.asarray(v, float) for k, v in Pf.items()}


def fib(n):
    k = np.arange(n) + 0.5; ph = np.arccos(1 - 2 * k / n); th = np.pi * (1 + 5 ** 0.5) * k
    return np.column_stack([np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)])


DIRS = np.vstack([fib(3000), np.eye(3), -np.eye(3)])
meshes = {}
for p in A["parts"]:
    if p.get("mesh") and (p.get("role") == "cage" and p.get("material") != "carbon" or p.get("protect")):
        m = trimesh.load(LF.resolve(p["mesh"], asm), force="mesh")
        if p.get("pose"):
            m.apply_transform(np.asarray(p["pose"], float))
        meshes[p["name"]] = (p, m.convex_hull.vertices if len(m.vertices) > 50 else m.vertices)
props = A["props"]
cs0 = A["cage_shell"]
scenes = {}


def get_scene(move_base):
    """the base scene without the nose (and with base nodes moved), cached"""
    key = json.dumps({k: list(v) for k, v in move_base.items()})
    if key not in scenes:
        drop = list(NOSE)
        scenes[key] = LM.scene(A, asm, F, drop=drop, move={k: np.asarray(v, float) for k, v in move_base.items()},
                               node_r=12.0, no_node=["NA"])
    return scenes[key]


def blocked(L):
    S0, own0, kind0, mem0, Pp = get_scene(L.get("move_base", {}))
    ms = [S0]; own = list(own0)
    for nm, p, q in L["rods_xyz"]:
        c = LM._cyl(p, q, 1.5); ms.append(c); own += [nm] * len(c.faces)
    for nm, q in L["balls"].items():
        b = trimesh.creation.icosphere(2, L.get("ball_r", 12.0)); b.apply_translation(q); ms.append(b); own += ["node " + nm] * len(b.faces)
    S = trimesh.util.concatenate(ms); own = np.array(own)
    tri = S.ray.intersects_first(np.tile(O, (len(D), 1)), D); hit = tri >= 0
    who = np.full(len(D), "", dtype=object); who[hit] = own[tri[hit]]
    out = {}
    for mode, lo in (("normal", 0.0), ("negative", -3.0)):
        sel = elv >= lo; n = sel.sum(); b = hit & sel; by = {}
        for w in who[b]:
            by[w] = by.get(w, 0) + 1
        out[mode] = round(100 * b.sum() / n, 2)
        if mode == "normal":
            out["by"] = {k: round(100 * v / n, 2) for k, v in sorted(by.items(), key=lambda x: -x[1])[:8]}
    return out


def band_gap(p, q):
    t = np.linspace(0, 1, max(2, int(np.linalg.norm(q - p)))); X = p + t[:, None] * (q - p); g = 1e9
    for pr in props:
        c = np.asarray(pr["centre"], float); rho = np.hypot(X[:, 0] - c[0], X[:, 1] - c[1])
        d = np.hypot(np.maximum(rho - pr["r_mm"], 0), np.maximum(np.abs(X[:, 2] - c[2]) - pr["half_t_mm"], 0))
        g = min(g, float(d.min()) - 1.5)
    return round(g, 1)


def evaluate(L):
    P = dict(P0); P.update({k: np.asarray(v, float) for k, v in L.get("move_base", {}).items()})
    P.update({k: np.asarray(v, float) for k, v in L["balls"].items()})
    L["rods_xyz"] = [(f"{x}-{y}", P[x], P[y]) for x, y in L["rods"]]
    out = dict(name=L["name"], family=L["family"], nodes={k: list(map(float, v)) for k, v in L["balls"].items()},
               move_base=L.get("move_base", {}), rods=[f"{x}-{y}" for x, y in L["rods"]], extra_drop=L.get("drop", []))
    out.update(blocked(L))
    # carbon and nodes (E)
    lens = [float(np.linalg.norm(p - q)) for _, p, q in L["rods_xyz"]]
    base_len = sum(float(np.linalg.norm(P0[x] - P0[y])) for x, y in (n.split("-") for n in NOSE))
    dropped_len = sum(float(np.linalg.norm(P0[m["a"]] - P0[m["b"]])) for m in mem_all if m["name"] in L.get("drop", []))
    out["carbon_mm"] = round(sum(lens), 0)
    out["d_g"] = round((sum(lens) - base_len - dropped_len) * GPM + NODE_G * (len(L["balls"]) - 1), 1)
    out["band_gap_min"] = min([band_gap(p, q) for _, p, q in L["rods_xyz"]], default=None)
    # cage hull: cage meshes (moved / removed nodes out) + balls + every frame rod as a tube
    skip = set(L.get("move_base", {})) | {"NA"}
    pts = [v for nm, (p, v) in meshes.items() if p.get("role") == "cage" and p.get("material") != "carbon"
           and not (nm.startswith(("node ", "dome ")) and nm.split(" ", 1)[1] in skip)]
    for n in list(L.get("move_base", {})) + list(L["balls"]):
        pts.append(trimesh.creation.icosphere(2, L.get("ball_r", 12.0)).vertices + P[n])
    rods_all = [(m["a"], m["b"], m["od"]) for m in mem_all if m["name"] not in NOSE + L.get("drop", [])]
    rods_all += [(x, y, 3.0) for x, y in L["rods"]]
    for x, y, od in rods_all:
        pts.append(LM._cyl(P[x], P[y], od / 2, 8).vertices)
    C = np.vstack(pts); hc = (C @ DIRS.T).max(0)
    cf = {}
    for nm, (p, v) in meshes.items():
        if not p.get("protect"):
            continue
        mg = hc - (v @ DIRS.T).max(0)
        if nm == "Unitree L2":
            ang = np.degrees(np.arccos(np.clip(DIRS @ a, -1, 1)))
            cf["L2 anywhere"] = round(float(mg.min()), 1); cf["L2 outside 93"] = round(float(mg[ang > 93].min()), 1)
        elif nm.startswith("prop"):
            cf.setdefault("props", []).append(round(float(mg.min()), 1))
        else:
            cf["others min"] = min(cf.get("others min", 1e9), round(float(mg.min()), 1))
    out["cage_first"] = cf
    # apex first touch, nose down (any heading in the front half): ball bottoms against every other cage point
    apex = list(L["balls"])
    if apex:
        Bp = np.vstack([trimesh.creation.icosphere(2, L.get("ball_r", 12.0)).vertices + P[n] for n in apex])
        Op = np.vstack([v for nm, (p, v) in meshes.items() if p.get("role") == "cage" and p.get("material") != "carbon"
                        and not (nm.startswith(("node ", "dome ")) and nm.split(" ", 1)[1] in skip)]
                       + [trimesh.creation.icosphere(2, 12.0).vertices + P[n] for n in L.get("move_base", {})])
        best = 90.0
        for ph in np.radians(np.arange(-90, 91, 10)):
            u = np.array([np.cos(ph), np.sin(ph), 0])
            for th in np.radians(np.arange(0, 60.01, 0.5)):
                h = lambda X: X[:, 2] * np.cos(th) - (X @ u) * np.sin(th)
                if h(Bp).min() < h(Op).min():
                    best = min(best, float(np.degrees(th))); break
        out["apex_first_deg"] = best
    else:
        out["apex_first_deg"] = None
    out["nose_x"] = round(float(max([P[n][0] for n in L["balls"]] + [0]) + (L.get("ball_r", 12.0) if L["balls"] else 0)), 1)
    # shell: the base shell with the edits (rods as node names), openings as rings
    names = list(cs0["node_names"]); N = [list(x) for x in cs0["nodes"]]
    rods = [(names[i], names[j]) for i, j in cs0["rods"]]
    rods = [r for r in rods if "NA" not in r and f"{r[0]}-{r[1]}" not in L.get("drop", []) and f"{r[1]}-{r[0]}" not in L.get("drop", [])]
    keep = [n for n in names if n != "NA"]
    for n, q in list(L.get("move_base", {}).items()):
        N[names.index(n)] = list(q)
    newN = [N[names.index(n)] for n in keep] + [list(L["balls"][n]) for n in L["balls"]]
    newnames = keep + list(L["balls"])
    ix = {n: i for i, n in enumerate(newnames)}
    rods += [tuple(r) for r in L["rods"]] + [tuple(r) for r in L.get("shell_rods", [])]
    opens = [dict(ring=[ix[names[k]] for k in o["ring"]]) for o in cs0["open"]] + [dict(ring=[ix[n] for n in r]) for r in L.get("open", [])]
    spec_ = dict(nodes=newN, rods=[[ix[x], ix[y]] for x, y in rods], open=opens, rod_r_mm=1.5)
    sh = SC.cage_shell(dict(cage_shell=spec_, machine="overseer"), [dict(role="cage")])
    out["shell"] = dict(closed=sh["closed"], mirror=sh["mirror"], gap_share=sh["gap_share"], rods=sh["rods"])
    return out


def layouts():
    L = []
    nose5 = lambda n: [(n, "T0"), (n, "T7"), (n, "B0"), (n, "B6"), (n, "B7")]
    nose4 = lambda n: [(n, "T0"), (n, "T7"), (n, "B0"), (n, "B6")]
    for x, z in itertools.product((360, 380, 400, 420, 440, 470), (-50, -34, -20, -5, 10)):
        L.append(dict(name=f"A 5-rod NA({x},{z})", family="A: one apex, five rods", balls={"NA": (x, 0, z)}, rods=nose5("NA")))
    for x, z in ((360, -34), (400, -20), (420, -5), (440, -34)):     # B: no NA-B7; B0-B6 closes the bottom, B7 back 30 so it clears
        L.append(dict(name=f"B 4-rod NA({x},{z}) + B0-B6, B7 back 30", family="B: one apex, four rods, B0-B6 chord",
                      balls={"NA": (x, 0, z)}, rods=nose4("NA") + [("B0", "B6")], move_base={"B7": (178.5, 0, -121)}))
    for x, z, w in ((380, -20, 40), (420, -20, 40), (420, -20, 80), (380, -34, 80)):   # C: a ridge, two apexes
        n1, n2 = "NA+", "NA-"
        L.append(dict(name=f"C ridge NA({x},+-{w},{z})", family="C: ridge, two apexes", balls={n1: (x, w, z), n2: (x, -w, z)},
                      rods=[(n1, n2), (n1, "T0"), (n1, "B0"), (n1, "B7"), (n1, "T7"), (n2, "T7"), (n2, "B6"), (n2, "B7"), (n2, "T0")]))
    for x, z in ((360, -34), (360, -20), (380, -20), (380, -5), (400, -5), (400, 10), (420, -5), (420, 10), (440, 10), (440, -5), (470, 10)):
        L.append(dict(name=f"B2 4-rod NA({x},{z}), rim B0-B7-B6 straight", family="B2: one apex, four rods, straight rim",
                      balls={"NA": (x, 0, z)}, rods=nose4("NA"), move_base={"B7": (211.5, 0, -121)}, shell_rods=[("B0", "B6")]))
    for x, z in ((360, -28), (360, -12), (370, -15)):       # B2 round the pick, finer
        L.append(dict(name=f"B2f 4-rod NA({x},{z}), rim B0-B7-B6 straight", family="B2: one apex, four rods, straight rim",
                      balls={"NA": (x, 0, z)}, rods=nose4("NA"), move_base={"B7": (211.5, 0, -121)}, shell_rods=[("B0", "B6")]))
    for x, z in ((360, -34), (400, -5)):
        L.append(dict(name=f"W 4-rod NA({x},{z}), bottom window open", family="W: one apex, four rods, window under the nose",
                      balls={"NA": (x, 0, z)}, rods=nose4("NA")))
    L.append(dict(name="D no nose (front ring open)", family="D: guarded from behind", balls={}, rods=[],
                  open=[["T0", "B0", "B7", "B6", "T7"]]))
    L.append(dict(name="E three-rod front T0-B7, T7-B7", family="E: flat front", balls={}, rods=[("T0", "B7"), ("T7", "B7")]))
    L.append(dict(name="E' flat front T0-B6, T7-B0 (X)", family="E: flat front", balls={}, rods=[("T0", "B6"), ("T7", "B0")]))
    return L


if __name__ == "__main__":
    out = sys.argv[3]
    only = sys.argv[4] if len(sys.argv) > 4 else None
    rows = []
    for L in layouts():
        if only and not L["name"].startswith(only):
            continue
        r = evaluate(L); rows.append(r)
        print(r["name"], "|", r["normal"], r["negative"], "| shell", r["shell"]["closed"], r["shell"]["mirror"]["rods_unmatched"],
              "| cf", r["cage_first"], "| band", r["band_gap_min"], "| apex", r["apex_first_deg"], "| dg", r["d_g"], "| x", r["nose_x"],
              "|", list(r["by"].items())[:4], flush=True)
        json.dump(rows, open(out, "w"), indent=1, default=float)
