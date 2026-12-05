"""The core one piece at a time on a finer grid (round 2, the controller 4 Dec): the whole core fits the engine's 300,000 cells only
at h 2.5; cut in two across x it runs at h 2.0. The cut goes where the drawn section is small and no socket crosses it.

  python3 duet/overseer/topo_piece.py prep --pass pass2 --part core --at -15 --h 2.0     # -> topo/<pass>/coreA, coreB
  python3 duet/overseer/topo_piece.py join --pass pass2 --part core --a <run A> --b <run B> [--tag t]  # -> topo_runs/core/<pass>_pieces[_t]

prep: each piece is the part's setup on its side of the cut plus a SLAB mm slab across it; the slab's drawn section (the drawn part
there, I) is drawn in both pieces, so the two results meet on the drawn part's own section. Every load splits by the share of its region
on each side. The piece that holds the part's support (S) keeps it; the other (F) is held on I (clamped: the rest of the part behind
it). F's loads and its drawn half's inertia, summed with their moment about I's centre, go onto S on I's patches (10 mm squares),
spread like a beam's section (least squares weighted by each patch's volume), so S carries everything the whole part carries.
join: the two results unioned in the drone frame, the solid gate on the exact file, and the joined part's strength on the WHOLE
part's setup (its own grid h and cases, the same as the drawn part's index on it); accepted on the same rule as topo_run.
"""
import os, sys, json, argparse, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, DUET)
sys.path.insert(0, ROOT)
import trimesh                                                              # noqa: E402
import manifold3d as mf                                                     # noqa: E402
from duet.scout.topo_prep import to_man, to_tm, box                         # noqa: E402  (read only)
from duet.scout.topo_run import load_man, make_setup, gate, drawn_strength  # noqa: E402  (read only)

SLAB = 4.0          # mm across the cut (two cells at h 2.0)
PATCH = 10.0        # mm: I's load patches on S
MINV = 30.0         # mm3: a region's (or patch's) least piece, about 4 cells at h 2.0 (a sliver held no cell: 'empty region')
BED_MARGIN = 7.0    # E: the room within the drawn part's x span + 7 a side (the env grown 8 read 181.1 mm, over the 180 bed)
RHO = 1.21e-3       # g / mm3, PCTG
G_ACC = 9.81e-3     # N per g per gram (topo_prep)
BIG = 2000.0


def half(axis, lo, hi):
    a, b = np.full(3, -BIG), np.full(3, BIG)
    a[axis], b[axis] = lo, hi
    return box(a, b)


def vol(m):
    return 0.0 if m.is_empty() else float(m.volume())


def centroid(m):
    t = to_tm(m)
    return np.asarray(t.center_mass if t.is_volume else t.bounds.mean(0), float)


def patches(I, axis, c, size=PATCH):
    """I cut into size x size squares in the cut plane: [(manifold, centroid, volume)]"""
    b = np.asarray(I.bounding_box(), float); o = [k for k in range(3) if k != axis]; out = []
    for u in np.arange(b[o[0]], b[o[0] + 3], size):
        for v in np.arange(b[o[1]], b[o[1] + 3], size):
            lo, hi = b[:3] - 1.0, b[3:] + 1.0
            lo[o[0]], hi[o[0]], lo[o[1]], hi[o[1]] = u, u + size, v, v + size
            q = I ^ box(lo, hi)
            if vol(q) > MINV:
                out.append((q, centroid(q), vol(q)))
    return out


def spread(F, M, pts, w, c):
    """forces f_j at pts summing to F with moment M about c, least squares weighted by w (a beam section's stress, linear)"""
    k = len(pts); A = np.zeros((6, 3 * k))
    for j, p in enumerate(pts):
        d = p - c
        A[:3, 3 * j:3 * j + 3] = np.eye(3)
        A[3:, 3 * j:3 * j + 3] = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
    W = np.repeat(np.asarray(w, float) / np.mean(w), 3)
    f = W * (A.T @ np.linalg.solve((A * W) @ A.T, np.r_[F, M]))
    return f.reshape(k, 3)


def prep(a):
    sd = os.path.join(HERE, "topo", a.pas, a.part)
    js = json.load(open(os.path.join(sd, "setup.json")))
    ax = "xyz".index(a.axis); c = a.at; s2 = SLAB / 2
    drawn, cuts, env, orig = (load_man(os.path.join(sd, f"{k}.stl")) for k in ("drawn", "cuts", "env", "orig"))
    ob = np.asarray(orig.bounding_box(), float)
    env = env ^ half(ax, ob[ax] - BED_MARGIN, ob[ax + 3] + BED_MARGIN)
    regs = {nm: load_man(os.path.join(sd, f)) for nm, f in js["regions"].items()}
    I = (orig ^ half(ax, c - s2, c + s2)) - cuts     # the drawn section less what the setup cuts (a lid sliver under a keep-out
    #                                                   held no cell at -15: 'empty region')
    cI = centroid(I)
    side = dict(A=dict(box=half(ax, c - s2, BIG), strict=half(ax, c, BIG)), B=dict(box=half(ax, -BIG, c + s2), strict=half(ax, -BIG, c)))
    fr = {}
    for nm, r in regs.items():                  # a region's share on each side; a sliver under MINV goes whole to the other side
        vA, vt = vol(r ^ side["A"]["strict"]), max(vol(r), 1e-9)
        fr[nm] = 0.0 if vA < MINV else 1.0 if vt - vA < MINV else vA / vt
    S = "A" if fr[js["support"]] >= 0.5 else "B"; Fp = "B" if S == "A" else "A"
    pts = patches(I, ax, c)
    mF = vol(orig ^ side[Fp]["strict"]) * RHO; cF = centroid(orig ^ side[Fp]["strict"])
    info = dict(axis=a.axis, at=c, slab=SLAB, h=a.h, support_piece=S, clamped_piece=Fp, section_mm2=round(vol(I) / SLAB, 1),
                patches=len(pts), free_mass_drawn_g=round(mF, 2), from_setup=os.path.relpath(sd, ROOT))
    print("piece", info, flush=True)
    for p in ("A", "B"):
        od = os.path.join(HERE, "topo", a.pas, a.part + p); os.makedirs(os.path.join(od, "regions"), exist_ok=True)
        for f in os.listdir(os.path.join(od, "regions")):
            os.remove(os.path.join(od, "regions", f))
        bx, st = side[p]["box"], side[p]["strict"]
        e_p, d_p, o_p = (env ^ bx) + I, (drawn ^ bx) + I, orig ^ bx
        rmap, keep = {}, {}
        for nm, r in regs.items():
            q = r ^ st
            if (fr[nm] if p == "A" else 1.0 - fr[nm]) > 0.0:
                keep[nm] = q
        if p == Fp:
            keep["cut"] = I
        else:
            for j, (q, _, _) in enumerate(pts):
                keep[f"cut:{j}"] = q
        for i, (nm, q) in enumerate(keep.items()):
            fn = f"regions/r{i:02d}.stl"; to_tm(q).export(os.path.join(od, fn)); rmap[nm] = fn
        cases = []
        for cs in js["cases"]:
            pcs, Fsum, Msum = [], np.zeros(3), np.zeros(3)
            for nm, F in cs["pieces"]:
                F = np.asarray(F, float); f_ = fr[nm] if p == "A" else 1.0 - fr[nm]
                if nm in keep and f_ > 1e-6:
                    pcs.append([nm, (F * f_).round(4).tolist()])
                if p == S and f_ < 1.0 - 1e-6:                 # the other side's share goes through the cut
                    Fo = F * (1.0 - f_); ro = centroid(regs[nm] ^ side[Fp]["strict"])
                    Fsum += Fo; Msum += np.cross(ro - cI, Fo)
            if p == S:
                if cs.get("accel") is not None:                 # F's own inertia (its drawn half's mass)
                    Fi = mF * G_ACC * np.asarray(cs["accel"], float); Fsum += Fi; Msum += np.cross(cF - cI, Fi)
                fj = spread(Fsum, Msum, [q[1] for q in pts], [q[2] for q in pts], cI)
                pcs += [[f"cut:{j}", f.round(4).tolist()] for j, f in enumerate(fj) if np.linalg.norm(f) > 1e-4]
            cases.append(dict(cs, pieces=pcs, transfer=dict(F=Fsum.round(2).tolist(), M=Msum.round(1).tolist()) if p == S else None))
        to_tm(e_p).export(os.path.join(od, "env.stl")); to_tm(d_p).export(os.path.join(od, "drawn.stl"))
        to_tm(cuts).export(os.path.join(od, "cuts.stl")); to_tm(o_p).export(os.path.join(od, "orig.stl"))
        jp = dict(js, key=a.part + p, name=f"{js['name']} piece {p} ({a.axis} {'>=' if p == 'A' else '<='} {c - s2 if p == 'A' else c + s2})",
                  support=js["support"] if p == S else "cut", regions=rmap, cases=cases, h=a.h, orig_mm3=round(vol(o_p), 1),
                  drawn_mm3=round(vol(d_p), 1), env_mm3=round(vol(e_p), 1), piece=dict(info, side=p),
                  notes=js["notes"] + [f"piece {p} of {a.part}: {a.axis} cut at {c} (slab {SLAB}); " +
                                       ("the support's piece: the other piece's loads and inertia on the cut's patches" if p == S else
                                        "held on the cut (the drawn section there)")])
        json.dump(jp, open(os.path.join(od, "setup.json"), "w"), indent=1)
        print(p, dict(orig_mm3=jp["orig_mm3"], drawn_mm3=jp["drawn_mm3"], env_mm3=jp["env_mm3"], regions=len(rmap), support=jp["support"]), flush=True)
        if a.check:
            setup, _ = make_setup(od, log=lambda *x: print("  ", *x, flush=True))
            part = setup(a.h)
            print(p, "grid", part.shape, part.nel, "design", int(part.design.sum()), "cases", len(part.cases), flush=True)
            del part


def join(a):
    from topo import Settings
    from duet.overseer.topo_run import PART_CAPS, BIG as BIGP
    sd = os.path.join(HERE, "topo", a.pas, a.part)
    js = json.load(open(os.path.join(sd, "setup.json")))
    out = os.path.join(HERE, "topo_runs", a.part, a.pas + "_pieces" + (("_" + a.tag) if a.tag else ""))
    os.makedirs(out, exist_ok=True)
    R = np.asarray(js["R_drone_to_print"], float)
    runs = []
    for p, d in (("A", a.a), ("B", a.b)):
        d = d if os.path.isabs(d) else os.path.join(ROOT, d)
        runs.append(dict(piece=p, run=os.path.relpath(d, ROOT), summary=json.load(open(os.path.join(d, "summary.json")))))
    ms = [to_man(trimesh.load(os.path.join(ROOT, r["run"], f"{a.part}{r['piece']}_drone.stl"), force="mesh")) for r in runs]
    U = ms[0] + ms[1]
    dr = to_tm(U); dr.export(os.path.join(out, f"{a.part}_drone.stl"))
    T = np.eye(4); T[:3, :3] = R
    pr = dr.copy(); pr.apply_transform(T); pr.export(os.path.join(out, f"{a.part}.stl"))
    pp = pr.copy(); pp.apply_translation([0, 0, -pp.bounds[0][2]]); pp.export(os.path.join(out, f"{a.part}_print.stl"))
    g = gate(os.path.join(out, f"{a.part}.stl"))
    print("gate", g, flush=True)
    log = lambda *x: print(*x, flush=True)
    setup, _ = make_setup(sd, log=lambda *x: None)
    h = js["h"]; p0 = setup(h)
    solid_mm3 = float(p0.solid.sum()) * h ** 3; room_mm3 = float(p0.design.sum()) * h ** 3
    gen = round(max(js["orig_mm3"] - solid_mm3, (0.03 if a.part in BIGP else 0.1) * room_mm3) / 1000.0, 2); del p0
    s = Settings(audit="warn", backend="direct", **PART_CAPS.get(a.part, {}))
    t0 = time.time()
    st = drawn_strength(setup, h, gen, s, os.path.join(out, f"{a.part}.stl"), log)
    dw = json.load(open(os.path.join(sd, "drawn_strength.json")))
    summ = dict(part=a.part, name=js["name"], pas=a.pas, tag="pieces" + (("_" + a.tag) if a.tag else ""), pieces=runs, h_whole=h,
                mass_drawn_g=round(js["orig_mm3"] * RHO, 2), mass_topo_g=round(float(dr.volume) * RHO, 2),
                worst_topo=st.get("worst"), worst_topo_case=st.get("worst_case"), worst_topo_at=st.get("worst_at"), rows=st.get("rows"),
                worst_drawn=dw.get("worst"), worst_drawn_case=dw.get("worst_case"), strength_s=round(time.time() - t0), gate=g,
                print_extent_mm=np.round(pp.extents, 1).tolist(), bodies=len(dr.split(only_watertight=False)))
    wt, wd = summ["worst_topo"], summ["worst_drawn"]
    summ["accepted"] = bool(g["gate"]["ok"] and g["wall2"]["ok"] and wt is not None and wd is not None and wt <= wd + 1e-9
                            and max(summ["print_extent_mm"]) <= 180)
    json.dump(dict(name=a.part, R_drone_to_print=R.tolist(), joined_from=[r["run"] for r in runs], strength=st, solid_ok=g["gate"]["ok"],
                   mass_g=summ["mass_topo_g"]), open(os.path.join(out, "result.json"), "w"), indent=1, default=str)
    json.dump(summ, open(os.path.join(out, "summary.json"), "w"), indent=1, default=str)
    print("SUMMARY", json.dumps({k: v for k, v in summ.items() if k not in ("rows", "pieces")}, default=str), flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["prep", "join"])
    ap.add_argument("--pass", dest="pas", default="pass2")
    ap.add_argument("--part", default="core")
    ap.add_argument("--axis", default="x")
    ap.add_argument("--at", type=float, default=-15.0)
    ap.add_argument("--h", type=float, default=2.0)
    ap.add_argument("--check", action="store_true", help="prep: build each piece's grid (cells, design cells) as the engine will")
    ap.add_argument("--a"); ap.add_argument("--b"); ap.add_argument("--tag", default="")
    a = ap.parse_args()
    prep(a) if a.what == "prep" else join(a)


if __name__ == "__main__":
    main()
