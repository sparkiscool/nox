"""Wall hits (the bumper research's second case, project folder duet/bumper-research README "Walls and balance", sim/attitude.py,
4 Dec): for each wall direction (elevation -20 to 20 in 10 deg steps, azimuth every 5 deg) the drone's first contact, from the
assembly's own meshes (every part's vertices, every carbon rod's surface, the props' swept discs): covered when it is a crush
dome or the wall band, and nothing protected (props, electronics, camera, pack) within 3 mm of the wall. For each level hit at
2 m/s, the arm from the CG to the contact and the frictionless spin rate after it (rigid-body impulse, restitution 0.3 on a
dome, 0.6 on a rod or the band), and the angle the flight controller needs to arrest it at full roll authority. All E.

  python3 duet/tests/walls.py duet/scout/scout_duet.assembly.json duet/scout/scout_duet.frame.json --out duet/results/scout_walls.json
"""
import os, re, sys, json, math, argparse
import numpy as np
import trimesh

E_REST = dict(dome=0.3, band=0.6, rod=0.6, node=0.4, other=0.4)   # restitution (the research's values, E)
MARGIN = 3.0
ARM_MM, THRUST_KG = 72.0, 0.975                                  # Scout motor offset (dimensions), max thrust per motor (E)


def load(asm_path, frame_path):
    A = json.load(open(asm_path)); F = json.load(open(frame_path))
    base = os.path.dirname(os.path.abspath(asm_path))
    pts, tags = [], []
    for p in A["parts"]:
        if not p.get("mesh") or p["name"].startswith("carbon rods"):   # the rods: each on its own below
            continue
        fn = p["mesh"] if os.path.isabs(p["mesh"]) else os.path.join(base, p["mesh"])
        if not os.path.exists(fn):                                 # a path from another checkout: the assembly's own meshes
            fn = os.path.join(base, "meshes", os.path.basename(p["mesh"]))
        m = trimesh.load(fn, force="mesh")
        if p.get("pose") is not None:                              # a twin's shared file, mirrored into place (4 Dec: without the
            m.apply_transform(np.asarray(p["pose"], float))        # pose every -y twin sat on its +y twin, the right side bare)
        v = np.asarray(m.vertices)
        if len(v) > 4000:
            v = v[np.random.default_rng(0).choice(len(v), 4000, replace=False)]
        nm = p["name"]
        tag = ("dome" if nm.startswith("dome ") else "band" if p.get("group") == "wall band" or re.fullmatch(r"node W\d", nm) else
               "protect" if p.get("protect") or p.get("role") == "bought" else "node")
        pts.append(v); tags += [(tag, nm)] * len(v)
    for c in A.get("carbon", []):                                 # each rod as its surface: points round its axis
        a, b = np.asarray(c["ends"][0], float), np.asarray(c["ends"][1], float)
        r = 3.0 if c["section"].startswith("tube64") else 1.5
        d = b - a; L = np.linalg.norm(d); d /= L
        e1 = np.cross(d, [0, 0, 1.0]); e1 = e1 / np.linalg.norm(e1) if np.linalg.norm(e1) > 1e-6 else np.array([1.0, 0, 0])
        e2 = np.cross(d, e1)
        t = np.linspace(0, L, max(int(L / 3), 2)); ph = np.linspace(0, 2 * np.pi, 12, endpoint=False)
        P = a[None, None, :] + t[:, None, None] * d + r * (np.cos(ph)[None, :, None] * e1 + np.sin(ph)[None, :, None] * e2)
        tag = "band" if c.get("role") == "band" or re.search(r"(^|-)W\d($|-)", c["name"]) else "rod"   # the band's rods and fins
        pts.append(P.reshape(-1, 3)); tags += [(tag, c["name"])] * (P.shape[0] * P.shape[1])
    for pr in A["props"]:                                           # the swept discs
        c = np.asarray(pr["centre"], float); th = np.linspace(0, 2 * np.pi, 120, endpoint=False)
        for dz in (-pr["half_t_mm"], pr["half_t_mm"]):
            P = c + np.stack([pr["r_mm"] * np.cos(th), pr["r_mm"] * np.sin(th), np.full_like(th, dz)], 1)
            pts.append(P); tags += [("protect", "prop " + pr.get("motor", ""))] * len(P)
    X = np.vstack(pts)
    # mass and inertia from the frame model (lumped masses and rigid bodies, as the research)
    N = np.asarray(F["nodes"], float); mp, Iex = [], np.zeros((3, 3))
    for m in F["masses"]:
        mp.append((N[m["node"]], m["mass_g"]))
    for rb in F["rigid_bodies"]:
        mp.append((np.asarray(rb["cg"], float), rb["mass_g"]))
        if rb.get("I_gmm2"):
            Iex += np.diag(rb["I_gmm2"]) if np.ndim(rb["I_gmm2"]) == 1 else np.asarray(rb["I_gmm2"])
    M = sum(w for _, w in mp); cg = sum(p * w for p, w in mp) / M
    I = Iex.copy()
    for p, w in mp:
        r = p - cg; I += w * (r @ r * np.eye(3) - np.outer(r, r))
    return dict(X=X, tags=tags, M=M / 1000.0, cg=cg, I=I * 1e-9)


def impulse(D, r, n, u, e):
    """frictionless rigid-body impact at r (m, from the CG), wall normal n, velocity u (m/s): the spin after it (rad/s)"""
    m, I = D["M"], D["I"]; Ii = np.linalg.inv(I)
    rx = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
    K = np.eye(3) / m - rx @ Ii @ rx
    un = u @ n
    Pn = -(1 + e) * un / (n @ K @ n)
    return Ii @ np.cross(r, Pn * n)


def run(asm_path, frame_path, v=2.0):
    D = load(asm_path, frame_path)
    X, tags, cg = D["X"], D["tags"], D["cg"]
    W = D["M"] * 9.81; a_rp = ARM_MM / 1000 * W / max(D["I"][0, 0], D["I"][1, 1])
    rows = []
    for el in (-20, -10, 0, 10, 20):
        for az in range(0, 360, 5):
            a, b = math.radians(az), math.radians(el)
            d = np.array([math.cos(b) * math.cos(a), math.cos(b) * math.sin(a), math.sin(b)])
            h = X @ d; i = int(np.argmax(h)); hmax = h[i]
            tag, what = tags[i]
            prot = [k for k in np.where(h > hmax - MARGIN)[0] if tags[k][0] == "protect"]
            first = "protect" if prot else tag
            near = np.where(h > hmax - 1.0)[0]; cp = X[near].mean(0)
            r = (cp - cg) / 1000.0
            w = impulse(D, r, -d, v * d, E_REST.get(tag, 0.4))
            rp = float(np.hypot(w[0], w[1]))
            rows.append(dict(el=el, az=az, first=first, part=what if not prot else tags[prot[0]][1], arm_mm=round(float(np.linalg.norm(np.cross(cp - cg, d))), 1),
                             spin_degs=round(math.degrees(rp), 1), arrest_deg=round(math.degrees(rp * rp / (2 * a_rp)), 1)))
    lvl = [r for r in rows if r["el"] == 0]
    q = lambda k, rs, p: round(float(np.percentile([r[k] for r in rs], p)), 1)   # noqa: E731
    cov = lambda rs: round(sum(r["first"] in ("dome", "band") for r in rs) / len(rs), 3)   # noqa: E731
    firsts = {}
    for r in rows:
        firsts[r["first"]] = firsts.get(r["first"], 0) + 1
    return dict(covered=cov(rows), covered_level=cov(lvl), firsts=firsts, arm_level_med_mm=q("arm_mm", lvl, 50),
                spin_level_p95_degs=q("spin_degs", lvl, 95), arrest_level_p95_deg=q("arrest_deg", lvl, 95),
                spin_p95_degs=q("spin_degs", rows, 95), mass_kg=round(D["M"], 3), cg=np.round(cg, 1).tolist(),
                roll_authority_degs2=round(math.degrees(a_rp)), v_mps=v, tag="E",
                uncovered=[dict(el=r["el"], az=r["az"], first=r["first"], part=r["part"]) for r in rows if r["first"] not in ("dome", "band")],
                rows=rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("assembly"); ap.add_argument("frame"); ap.add_argument("--out")
    a = ap.parse_args()
    r = run(a.assembly, a.frame)
    print(json.dumps({k: v for k, v in r.items() if k not in ("rows", "uncovered")}))
    print("uncovered by part:", sorted({u["part"] for u in r["uncovered"]})[:12])
    if a.out:
        json.dump(r, open(a.out, "w"), indent=1)
