"""TPU2 print files and drop coupons (5 Dec): the field's pick into duet/overseer/print_tpu2/ (V2's feet when TPU2=pick; the top
ring is bare, Spark 5 Dec; a per-node foot gets a file of its own)
and the pick's and the best runner-up's drop coupons into duet/bumpers/print_v3/, every STL (modifiers included) through
nox/solid_check.py, a picture of each body (v2pics.sheet) and the drop table (crush and force per striker height, E).

    python3 duet/overseer/tpu2_build.py            # pick, runner-up, results.json in both folders
"""
import json, math, os, re, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import warnings  # noqa: E402
warnings.filterwarnings("ignore")
import numpy as np  # noqa: E402

from duet.overseer import tpu2 as T2  # noqa: E402

PRINT = os.path.join(HERE, "print_tpu2")
COUP = os.path.join(ROOT, "duet", "bumpers", "print_v3")
STRIKER_KG = 1.0
HEIGHTS = [5, 10, 15, 20, 25, 30, 40, 50]


def slug(name):
    return re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")


def clean(sp):
    return {k: v for k, v in sp.items() if not k.startswith("_")}


def drop_table(p):
    """[(h cm, crush mm, force N)] for the striker dropped on the part flat on its seat (the part's own law along the axis, E):
    the crush where the work under the law equals m g h"""
    L = T2.law_full(p)
    w = np.array([0.0] + [a for a, _ in L]); f = np.maximum.accumulate(np.array([0.0] + [b for _, b in L]))
    W = np.concatenate([[0.0], np.cumsum(0.5 * (f[1:] + f[:-1]) * np.diff(w)) / 1000.0])
    out = []
    for h in HEIGHTS:
        e = STRIKER_KG * 9.81 * h / 100.0
        if e >= W[-1]:
            out.append((h, None, None))
            continue
        x = float(np.interp(e, W, w)); out.append((h, round(x, 1), round(float(np.interp(x, w, f)), 0)))
    return out


def export(p, stem, title, pics):
    """the body, its solid modifier and its infill modifiers, each gated; a picture of the body. -> dict(files, gates, ...)"""
    from duet.bumpers import v2build as VB, v2pics as P2
    from duet.lib import geom as G
    p = clean(p)
    b, z = T2.body(p)
    mods = T2.modifiers(p)
    files = {stem + ".stl": (b, "body", T2.main_rho(p))}
    for name, m, rho in mods:
        files[stem + "_" + slug(name.replace(" %", "")) + "_modifier.stl"] = (m, name, rho)
    out = dict(files=[], spec=p)
    extra = []
    for fpath, (m, name, rho) in files.items():
        VB.save(m, fpath)
        g, line = VB.gate(fpath)
        out["files"].append(dict(file=os.path.relpath(fpath, ROOT), what=name, infill=rho, gate=g, gate_line=line))
        if name != "body":
            extra.append((VB.tm(m), P2.COL["zone"] if name == "solid" else P2.COL["cap"]))
    gr = T2.grams(p)
    L = T2.law(p)
    out.update(tpu_g_E=gr["tpu"], part_g_E=gr["part"], crown_over_floor_C=round(T2.top(p), 2), stroke_mm_E=L[-2][0],
               size_mm_M=[round(float(v), 1) for v in VB.tm(b).extents], drop_E=drop_table(p), law_E=L)
    if pics:
        f0 = stem + ".stl"
        gl = next(x["gate"] for x in out["files"] if x["what"] == "body")
        P2.sheet(f0, os.path.join(pics, os.path.basename(stem) + ".png"), os.path.basename(f0), title + [f"solid check {gl}"],
                 extra=extra)
    return out


def seat_block(p, stem):
    """a seat block for a part whose node face differs from today's (its r_face); today's faces use print_v2's block"""
    from duet.bumpers import v2 as V, v2build as VB
    with T2._Face(clean(p)):
        blk = V.seat_coupon("overseer")
    VB.save(blk, stem + ".stl")
    g, line = VB.gate(stem + ".stl")
    return dict(file=os.path.relpath(stem + ".stl", ROOT), gate=g, gate_line=line)


def stance(parts):
    """how the drone stands on its feet, today and with these parts (V2 as drawn, overseer_duet.assembly.json; the feet's
    columns stretched along their axes as tpu2_pics draws them), mm, C: the ground under the lowest crown; the gap from the
    ground to the lowest part that is not a foot (the pack's underside: what the pack swap from below and any landing pad clear);
    the CG over the ground; the tip-over angle (the CG over the nearest edge of the feet's footprint, from above)"""
    from duet.overseer import tpu2_pics as TP
    bare = TP.ASM_BARE if TP.ASM_BARE and os.path.exists(TP.ASM_BARE) else None   # the pick stands on V2 with the top ring bare
    out = {}
    for nm, sp in (("today", {}), ("pick", parts)):
        asm = bare if (nm == "pick" and bare) else TP.ASM
        cg = np.array(json.load(open(asm))["cg"], float)
        feet, other = [], []
        for name, m, _ in TP.assembly(asm, os.path.join(os.path.dirname(asm), "meshes")):
            if name.startswith("dome B"):
                if sp.get("feet"):
                    m = TP.stretch(m, T2.TODAY["B"]["H"], float(sp["feet"]["H"]))
                feet.append(m)
            elif not name.startswith("dome "):
                other.append((name, m))
        g = min(float(m.vertices[:, 2].min()) for m in feet)
        low = min(other, key=lambda q: q[1].vertices[:, 2].min())
        P = np.array([m.vertices[np.argmin(m.vertices[:, 2])][:2] for m in feet])
        P = P[np.argsort(np.arctan2(P[:, 1] - P[:, 1].mean(), P[:, 0] - P[:, 0].mean()))]   # the feet ring, in order
        d = []
        for a, b in zip(P, np.roll(P, -1, axis=0)):
            t = np.clip(np.dot(cg[:2] - a, b - a) / max(np.dot(b - a, b - a), 1e-9), 0.0, 1.0)
            d.append(float(np.linalg.norm(cg[:2] - (a + t * (b - a)))))
        edge = min(d)
        h_cg = float(cg[2] - g)
        mid = [q for q in other if not q[0].startswith("node ")]                     # the pack, its straps, the core
        lowm = min(mid, key=lambda q: q[1].vertices[:, 2].min())
        out[nm] = dict(ground_z=round(g, 1), lowest_other=low[0], gap_under_mm=round(float(low[1].vertices[:, 2].min()) - g, 1),
                       lowest_middle=lowm[0], gap_under_middle_mm=round(float(lowm[1].vertices[:, 2].min()) - g, 1),
                       cg_over_ground_mm=round(h_cg, 1), tip_deg=round(math.degrees(math.atan2(edge, h_cg)), 1))
    out["rise_mm"] = round(out["today"]["ground_z"] - out["pick"]["ground_z"], 1)
    out["tag"] = "C (drawn V2, columns stretched along their axes)"
    return out


def foot_sets(parts):
    """[(file tag, spec, nodes)]: the main foot on every node no feet_at entry names, then each per-node spec on its nodes"""
    at = parts.get("feet_at") or {}
    out = []
    if parts.get("feet"):
        out.append(("foot", parts["feet"], sorted(n for n in (f"B{i}" for i in range(8)) if n not in at)))
    for sp in {json.dumps(v, sort_keys=True): v for v in at.values()}.values():
        nodes = sorted(n for n, v in at.items() if json.dumps(v, sort_keys=True) == json.dumps(sp, sort_keys=True))
        out.append(("foot_" + "_".join(n.lower() for n in nodes), sp, nodes))
    return out


def main():
    J = json.load(open(T2.FIELD))
    pk = J["pick"]
    rows = {r["id"]: r for r in J["rows"]}
    os.makedirs(os.path.join(PRINT, "pics"), exist_ok=True); os.makedirs(os.path.join(COUP, "pics"), exist_ok=True)
    res = dict(source="duet/overseer/tpu2_build.py (TPU2 field, 5 Dec)", pick=pk["id"], parts={}, rings={})
    # the pick's print files (V2 with TPU2=pick)
    for nm, sp0, nodes in foot_sets(pk["parts"]):
        sp = dict(clean(sp0), role="B")
        res["parts"][nm] = export(sp, os.path.join(PRINT, f"overseer_v2_{nm}_tpu2"),
                                  [f"Overseer V2 {nm.replace('_', ' ')}, TPU2 pick {pk['id']}", "TPU 95A, 1 wall, honeycomb"],
                                  os.path.join(PRINT, "pics"))
        res["parts"][nm]["nodes"] = nodes
        if sp.get("r_face"):
            res["parts"][nm]["seat_block"] = seat_block(sp, os.path.join(PRINT, f"overseer_v2_{nm}_tpu2_seat_coupon_pctg"))
        if nm == "foot":
            res["rings"]["B"] = T2.ring_entry(clean(sp0), "B")
    res["stance"] = stance(pk["parts"])
    json.dump(res, open(os.path.join(PRINT, "results.json"), "w"), indent=1, default=float)
    # the rings go into the field file so v2.py's hook reads them without recomputing
    J["pick"]["rings"] = {k: {kk: vv for kk, vv in v.items() if kk != "tpu2"} for k, v in res["rings"].items()}
    json.dump(J, open(T2.FIELD, "w"), indent=1, default=float)
    # coupons: the pick's foot and the best runner-up's foot (a runner-up that changes only tops or placement: its first part)
    cres = dict(source="duet/overseer/tpu2_build.py (TPU2 field, 5 Dec)", coupons=[])
    todo = [("pick", pk["id"], pk["parts"])]
    for r in J["runners_up"]:
        sp_r = rows[r["id"]]["spec"]
        if sp_r.get("feet"):
            todo.append(("runner-up", r["id"], sp_r))
            break
    for kind, cid, parts in todo:
        for nm, sp0, nodes in foot_sets(parts):
            sp = dict(clean(sp0), role="B")
            stem = os.path.join(COUP, f"overseer_{nm}_{cid.lower()}")
            e = export(sp, stem, [f"Overseer V2 {nm.replace('_', ' ')} coupon, {kind} {cid}", "TPU 95A, 1 wall"],
                       os.path.join(COUP, "pics"))
            e.update(kind=kind, id=cid, label=rows[cid]["label"], role=nm, nodes=nodes)
            if sp.get("r_face"):
                e["seat_block"] = seat_block(sp, stem + "_seat_coupon_pctg")
            cres["coupons"].append(e)
    cres["control"] = dict(file="duet/bumpers/print_v2/overseer/overseer_foot_tpu.stl", drop_E=drop_table(dict(T2.TODAY["B"], role="B")))
    json.dump(cres, open(os.path.join(COUP, "results.json"), "w"), indent=1, default=float)
    bad = [f for x in list(res["parts"].values()) + cres["coupons"] for f in x["files"] if f["gate"] != "PASS"]
    bad += [x["seat_block"] for x in list(res["parts"].values()) + cres["coupons"] if x.get("seat_block") and x["seat_block"]["gate"] != "PASS"]
    n = sum(len(x["files"]) for x in list(res["parts"].values()) + cres["coupons"])
    print(f"{n} files, {len(bad)} fail the solid check")
    for f in bad:
        print("FAIL", f["file"], f["gate_line"])
    return res, cres


if __name__ == "__main__":
    main()
