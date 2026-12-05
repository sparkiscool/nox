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
    out["mirror"] = mirror_check(b, stem)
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


def mirror_check(b, stem):
    """the body's mirror (x to -x, the drone's left-right) for the other node of a mirror pair: when it is the body itself to
    0.01 mm (M) the same file prints both sides and the mirrored copy is gated in a temp folder; otherwise it is saved next to the
    body as <stem>_mirror.stl and gated there"""
    import tempfile
    from scipy.spatial import cKDTree
    from duet.bumpers import v2build as VB
    m = VB.tm(b)
    mm = m.copy()
    mm.apply_transform(np.diag([-1.0, 1.0, 1.0, 1.0]))
    mm.invert()                                            # a reflection turns the faces inside out
    dev = float(max(cKDTree(m.vertices).query(mm.vertices)[0].max(), cKDTree(mm.vertices).query(m.vertices)[0].max()))
    same = dev < 0.01
    if same:
        path = os.path.join(tempfile.mkdtemp(prefix="tpu2_mirror_"), os.path.basename(stem) + "_mirror.stl")
    else:
        path = stem + "_mirror.stl"
    mm.export(path)
    g, line = VB.gate(path)
    if same:
        import shutil
        shutil.rmtree(os.path.dirname(path), ignore_errors=True)
    return dict(self_mirror=same, dev_mm_M=round(dev, 4), file=None if same else os.path.relpath(path, ROOT), gate=g,
                gate_line=line)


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
                       cg_over_ground_mm=round(h_cg, 1), tip_deg=round(math.degrees(math.atan2(edge, h_cg)), 1),
                       swap=swap_path(asm, dict(other), feet, g))
    out["rise_mm"] = round(out["today"]["ground_z"] - out["pick"]["ground_z"], 1)
    out["tag"] = "C (drawn V2, columns stretched along their axes)"
    return out


def swap_path(asm, parts, feet, g):
    """the pack's swap from below with the drone standing on its feet (V2: velcro straps, the pack's XT60W pulled down off the
    drone's XT60W-M, the receiver; the assembly's access path 'swap opening: the receiver + 30 a side under the pack'), mm, C:
    the gap from the ground to the pack's underside and to the receiver; how far the pack must drop before its top clears the
    carrier's guides (then it slides out sideways); the receiver + 30 a side box's clearance to the nearest foot, from above"""
    man = json.load(open(asm))
    acc = {a["name"]: a for a in man.get("access", [])}
    box = next((a for a in acc.values() if a["name"].startswith("swap opening")), None)
    pk = parts.get("battery Zeee 4S 5200")
    if pk is None or box is None:
        return None
    lo, hi = pk.vertices.min(axis=0), pk.vertices.max(axis=0)
    guide_z = None
    for nm in ("pack carrier", "pack rear stop"):                  # the carrier's lowest point beside or over the pack's plan
        m = parts.get(nm)
        if m is None:
            continue
        v = m.vertices
        k = (v[:, 0] > lo[0] - 2) & (v[:, 0] < hi[0] + 2) & (np.abs(v[:, 1]) < hi[1] + 8)
        if k.any():
            z = float(v[k, 2].min()); guide_z = z if guide_z is None else min(guide_z, z)
    c = np.array(box["from"][:2], float); hx, hy = box["tool"]["h"] / 2.0, box["tool"]["w"] / 2.0   # w along y, h along x
    clr = []
    for m in feet:
        v = m.vertices[:, :2] - c
        dx = np.maximum(np.abs(v[:, 0]) - hx, 0.0); dy = np.maximum(np.abs(v[:, 1]) - hy, 0.0)
        clr.append(float(np.sqrt(dx ** 2 + dy ** 2).min()))
    rx = parts.get("XT60W-M (drone side)")
    return dict(pack_gap_mm=round(float(lo[2]) - g, 1),
                receiver_gap_mm=round(float(rx.vertices[:, 2].min()) - g, 1) if rx is not None else None,
                drop_to_clear_guides_mm=round(float(hi[2]) - guide_z, 1) if guide_z is not None else None,
                opening_box_mm=[round(2 * hx, 1), round(2 * hy, 1)],
                opening_to_foot_mm=round(min(clr), 1))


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


def slicer_line(f):
    """one file's slicer settings (TPU 95A body or a modifier on it)"""
    w = f["what"]
    if w == "body":
        return f"the part: honeycomb {round(100 * f['infill'])} %"
    if w == "solid":
        return "modifier at 100 % (the zone under the plate)"
    if w.startswith("stop"):
        return f"modifier: honeycomb {round(100 * f['infill'])} % (the stop, a cylinder low in the column)"
    return f"modifier: honeycomb {round(100 * f['infill'])} % ({w})"


def readme(J, res, cres):
    """duet/bumpers/print_v3/README.md: what the coupons are, the print order, the files, pre-crush, the drop table, the decision and
    the slicing prompt, every number from results.json (E, M)"""
    HEAD = T2._v3()[2].OS["head_top"]                 # the screw heads' top over the floor (C)
    pk = J["pick"]
    ctl = dict(T2.TODAY["B"], role="B")
    cg = T2.grams(ctl)
    cols = [("today's foot (control)", cres["control"]["drop_E"], T2.top(ctl) - HEAD)]
    for e in cres["coupons"]:
        cols.append((f"{e['id']} {e['role'].replace('_', ' ')}", e["drop_E"], e["crown_over_floor_C"] - HEAD))
    n_feet = len(cres["coupons"]) + 1
    files = [(f, e) for e in cres["coupons"] for f in e["files"]]
    n_pass = sum(f["gate"] == "PASS" for f, _ in files)
    seats = [e["seat_block"]["file"] for e in cres["coupons"] if e.get("seat_block")]
    sets = [(nm, x) for nm, x in res["parts"].items()]
    L = [f"# Overseer V2 TPU2 drop coupons: the pick and its runner-up (5 Dec)", "",
         f"The TPU2 field's pick, **{pk['id']}: {pk['label']}**, and its best runner-up as drop coupons, so the bench checks each "
         "foot's plateau and stop before the eight feet are printed. Why these feet: `duet/overseer/TPU_V2.md`. Made by "
         f"`duet/overseer/tpu2_build.py`; every STL here, modifiers included, reads PASS on `nox/solid_check.py` ({n_pass} of "
         f"{len(files)}). Tags: C drawn, E estimate (each foot's crush law, `duet/overseer/tpu2.py`), M mesh.", "",
         "## Print order", "",
         f"1. PCTG plates: `../print_v2/overseer/overseer_plate_pctg.stl` x {n_feet + 1} (one for each coupon foot and the "
         "control, one spare). 100 %, top face on the bed, bosses up, 0.16 mm; 2.4 mm thick or under at the stadium.",
         "2. Seat block: " + (", ".join(f"`{os.path.relpath(os.path.join(ROOT, s), COUP)}`" for s in seats) if seats else
                              "`../print_v2/overseer/overseer_seat_coupon_pctg.stl` x 1 (every foot here sits on today's face)")
         + "; block bottom on the bed, dish up, 4 walls, 40 % gyroid; heat-set two Ruthex M3 flush with the floor.",
         "3. The control, today's foot: `../print_v2/overseer/overseer_foot_tpu.stl` with its solid and cap modifiers (print_v2 "
         "README), x 1. If it was printed for the 4 Dec coupons, reuse it.",
         "4. The coupons below, one each, the pick's first.",
         "5. Pre-crush and drop every foot (below), then decide.",
         "6. Only after the decision: the set, `../../overseer/print_tpu2/` (" +
         "; ".join(f"`{os.path.basename(x['files'][0]['file'])}` x {len(x['nodes'])} on {', '.join(x['nodes'])}" for nm, x in sets)
         + "), with 8 plates, 16 M3 x 12 button heads and 16 Ruthex M3. The top ring stays bare (Spark 5 Dec).", "",
         "## Files", "",
         "Every TPU part: TPU 95A, 0.2 mm layers, 1 wall, 3 top / 2 bottom layers, 20 to 30 mm/s, fan low, crown up as saved (do not "
         "re-orient), no supports; load each `_modifier.stl` on its part (same origin) at the setting below; a pause at the layer "
         "whose top is 6.6 mm (drop a plate in, bosses down, flush with the pocket, resume). Dry the TPU 70 C for 8 h.", "",
         "| File | Coupon | Slicer | TPU g (E) | Fitted g (E) | Size mm (M) |", "|---|---|---|---|---|---|"]
    for f, e in files:
        first = f["what"] == "body"
        L.append(f"| `{os.path.basename(f['file'])}` | {e['kind']} {e['id']}, {e['role'].replace('_', ' ')} on "
                 f"{', '.join(e['nodes'])} | {slicer_line(f)} | {e['tpu_g_E'] if first else ''} | {e['part_g_E'] if first else ''} | "
                 f"{' x '.join(str(v) for v in e['size_mm_M']) if first else ''} |")
    L += [f"| `../print_v2/overseer/overseer_foot_tpu.stl` + 2 modifiers | control, today's foot | print_v2 README | "
          f"{cg['tpu']} | {cg['part']} | 28.0 x 28.0 x 21.0 |", "",
          "Weigh each TPU part: within 10 % of its TPU grams, or the flow is off.", "",
          "## Pre-crush, then drop", "",
          "**Pre-crush every foot 30 times** by hand (a flat board, body weight, about half the column each time) before the first "
          "drop and before fitting: printed TPU honeycombs soften 10 to 40 % over their first 15 to 30 crushes, then hold "
          "(Gavazzoni 2021, Bustihan 2025: TPU_V2.md section 3); the crush laws are the settled ones.", "",
          "**Rig** (as the 4 Dec coupons): the seat block flat on concrete, the foot on it with its plate and two M3 x 12, crown up; a "
          "1.0 kg flat steel striker on a vertical guide (a tube over the foot, or a rod), dropped from each height. **Witness:** fill "
          "the counterbores over the screw heads with modelling clay level with the crown; after each drop measure the clay left over "
          "a head with the caliper's depth rod: crush = (crown to head) minus clay left. Refill between drops. Stop a foot at the first "
          "height where the clay is flattened to a head.", "",
          "**Expected, flat** (crush mm, force N, E: each foot's own law, the striker's energy m g h):", "",
          "| Height cm | " + " | ".join(c[0] for c in cols) + " |", "|---" * (len(cols) + 1) + "|",
          "| crown to head | " + " | ".join(f"{c[2]:.1f}" for c in cols) + " |"]
    for i, h in enumerate(HEIGHTS):
        cells = []
        for _, tab, _ in cols:
            x = tab[i]
            cells.append("bottoms" if x[1] is None else f"{x[1]}, {int(x[2])}")
        L.append(f"| {h} | " + " | ".join(cells) + " |")
    L += ["", "**Decision.**",
          "- At 10 and 15 cm each coupon's crush lands within about 1 mm of its column: the plateau is right. Further off: that "
          "density's plateau is off; refit the law (`duet/overseer/tpu2.py`, from `duet/bumpers/v3.py`) and rerun "
          "`python3 duet/overseer/tpu2_field.py screen <id>` before the set is printed.",
          "- A foot with a stop: past the height where its force jumps in the table, the crush grows by under 1 mm a step (the stop "
          "holds); if it runs on, the stop's density is too low.",
          "- At 30 cm (the design landing) no foot here flattens the clay to a head. The pick's set is printed only when its coupons "
          "pass both checks; if the pick fails and the runner-up passes, the runner-up's set is printed instead (its files: "
          "`python3 duet/overseer/tpu2_build.py` after the pick moves in `duet/results/overseer_v2_tpu_field.json`).",
          "- Write each height's crush and how the foot ended in `duet/bumpers/STATUS.md`.", "",
          "## Slicing prompt", "", "```",
          "Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then git fetch "
          "origin claude/duet-version-u2vinb && git checkout FETCH_HEAD -- duet/bumpers/print_v3 duet/bumpers/print_v2 "
          "duet/overseer/print_tpu2 (the files only; stay on main).",
          f"Parts: Overseer V2 TPU2 drop coupons, files duet/bumpers/print_v3/ (all solid_check PASS), print order as its README: "
          f"{n_feet + 1} x print_v2/overseer/overseer_plate_pctg.stl, 1 x " + (", ".join(os.path.basename(s) for s in seats) if seats
                                                                              else "print_v2/overseer/overseer_seat_coupon_pctg.stl")
          + ", 1 x print_v2/overseer/overseer_foot_tpu.stl (the control, unless already printed), then 1 each of " +
          ", ".join(os.path.basename(e["files"][0]["file"]) for e in cres["coupons"]) + ".",
          "Bambu Studio, A1 mini. Import as saved (crown up, do not re-orient), no supports.",
          "TPU 95A parts: 0.2 mm layers, 1 wall, 3 top / 2 bottom, 20-30 mm/s, fan low; each part's honeycomb density and each "
          "*_modifier.stl's setting from the README Files table (load each modifier on its part, same origin); the control as the "
          "print_v2 README. Every TPU part: a pause at the 6.6 mm layer (plate drop-in, bosses down).",
          "PCTG: plates 100 % top face down, 0.16 mm; seat block 4 walls 40 % gyroid, dish up.",
          "Ctrl+R slice; report time, filament g per part against the README TPU grams (within 10 %), that the pause sits at 6.6 mm "
          "with the pocket open to 6.4, and that each stop modifier sits low in the column (from the plate cover up). No support "
          "anywhere.",
          "Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.",
          "```", ""]
    open(os.path.join(COUP, "README.md"), "w").write("\n".join(L))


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
    readme(J, res, cres)
    bad =[f for x in list(res["parts"].values()) + cres["coupons"] for f in x["files"] if f["gate"] != "PASS"]
    bad += [x["seat_block"] for x in list(res["parts"].values()) + cres["coupons"] if x.get("seat_block") and x["seat_block"]["gate"] != "PASS"]
    n = sum(len(x["files"]) for x in list(res["parts"].values()) + cres["coupons"])
    for nm, x in list(res["parts"].items()) + [(c["id"] + " " + c["role"], c) for c in cres["coupons"]]:
        mi = x["mirror"]
        print(f"mirror {nm}: {'the body itself' if mi['self_mirror'] else mi['file']} (dev {mi['dev_mm_M']} mm) {mi['gate']}")
        if mi["gate"] != "PASS":
            bad.append(dict(file=f"{nm} mirror", gate_line=mi["gate_line"]))
    print(f"{n} files, {len(bad)} fail the solid check")
    for f in bad:
        print("FAIL", f["file"], f["gate_line"])
    return res, cres


if __name__ == "__main__":
    main()
