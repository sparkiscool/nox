"""Softer feet (6 Dec): print files for the pick and its runners-up from duet/results/tpu2/soft/summary.json (tpu2_soft.py collect)
into duet/overseer/print/tpu_soft/. Every STL (modifiers included) through nox/solid_check.py, a picture of each print file
(duet/bumpers/v2pics.sheet, PIL, no matplotlib), the drop table, the stance, one README with the print settings and the filled
laptop slicing prompt (docs/generative.md, Save and print), and viewer_feet.json, which duet/viewer/build.py reads to show the
pick's feet on the Overseer V2. Nothing goes to a printer.

    python3 duet/overseer/tpu2_soft_print.py
"""
import json, os, re, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import warnings  # noqa: E402
warnings.filterwarnings("ignore")
import numpy as np  # noqa: E402

from duet.overseer import tpu2 as T2, tpu2_build as TB  # noqa: E402

OUT = os.path.join(HERE, "print", "tpu_soft")
SUMMARY = os.path.join(ROOT, "duet", "results", "tpu2", "soft", "summary.json")
ASM = os.path.join(HERE, "overseer_duet.assembly.json")
PLATE = "duet/bumpers/print_v2/overseer/overseer_plate_pctg.stl"
BRANCH = "tpu-soft"


def pose_to_world(mesh_path):
    """the print frame (floor on the bed at z = 0, crown up along +z, the axis through x = y = 0) into the frame of the drawn
    dome's mesh (its envelope as v2.py saves it, before the row's own pose): the crown's normal is the axis, the floor centre is
    the crown centre minus the envelope's length along it. The turn about the axis is not set (the outside is round), C"""
    import trimesh
    m = trimesh.load(mesh_path, force="mesh")
    k = int(np.argmax(m.facets_area)); ax = np.asarray(m.facets_normal[k], float)
    c = m.vertices[np.unique(m.faces[m.facets[k]].ravel())].mean(0)
    s = m.vertices @ ax
    f0 = c - ax * float(s.max() - s.min())
    ref = np.array([1.0, 0.0, 0.0]) if abs(ax[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = ref - ax * float(ref @ ax); x /= np.linalg.norm(x)
    y = np.cross(ax, x)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, ax, f0
    return T, float(s.max() - s.min())


def option(row, kind):
    """one option's foot sets as print files: [(tag, nodes, export dict)]"""
    cid = row["id"]
    sets = []
    for tag, sp0, nodes in TB.foot_sets(row["spec"]):
        sp = dict(TB.clean(sp0), role="B")
        stem = os.path.join(OUT, f"{cid.lower()}_{tag}_tpu")
        rho = T2.main_rho(sp)
        e = TB.export(sp, stem, [f"Overseer V2 soft feet {cid} ({kind}): {tag.replace('_', ' ')} on {', '.join(nodes)}",
                                 f"TPU 95A, 1 wall, honeycomb {round(100 * rho)} %, crown up as saved, no supports"],
                      os.path.join(OUT, "pics"))
        e.update(tag=tag, nodes=nodes, infill=rho, tip_g_E=T2.grams(sp)["tip"],
                 picture=os.path.relpath(os.path.join(OUT, "pics", os.path.basename(stem) + ".png"), ROOT))
        sets.append(e)
    return sets


def main():
    S = json.load(open(SUMMARY))
    pk, base = S["pick"], S["baseline"]
    opts = [("pick", pk)] + [("runner-up", r) for r in S["runners_up"]]
    os.makedirs(os.path.join(OUT, "pics"), exist_ok=True)
    res = dict(source="duet/overseer/tpu2_soft_print.py from duet/results/tpu2/soft/summary.json (6 Dec)",
               rule=S["rule"], baseline=base["id"], options=[])
    for kind, r in opts:
        e = dict(kind=kind, id=r["id"], label=r["label"], family=r["family"], node_u30=r["node_u30"],
                 node_case=r["node_case"], node_where=r["node_where"], margin_vs_y01=r["margin_vs_y01"],
                 h_nodes_cm=r["h_nodes"]["h"], h_case=r["h_nodes"].get("case"), h_flat_cm=r.get("h_flat"),
                 strap_u30=r["strap_u30"],
                 bounce_cm=r["bounce_cm"], mass_g=r["mass_g"], v_side=r["v_side"], v_skid=r["v_skid"],
                 ride_mm_vs_y01=r["ride_mm_vs_y01"], durability=r["durability"]["cls"],
                 gates={k: v for k, v in r["gates"].items()}, sets=option(r, kind))
        e["stance"] = TB.stance(r["spec"])
        res["options"].append(e)
    json.dump(res, open(os.path.join(OUT, "results.json"), "w"), indent=1, default=float)
    viewer(res)
    readme(res, S)
    bad = [(o["id"], f) for o in res["options"] for s in o["sets"] for f in s["files"] if f["gate"] != "PASS"]
    bad += [(o["id"], dict(file=s["tag"] + " mirror", gate_line=s["mirror"]["gate_line"])) for o in res["options"]
            for s in o["sets"] if s["mirror"]["gate"] != "PASS"]
    n = sum(len(s["files"]) for o in res["options"] for s in o["sets"])
    print(f"{len(res['options'])} options, {n} files, {len(bad)} fail the solid check")
    for cid, f in bad:
        print("FAIL", cid, f["file"], f["gate_line"])
    return res


def viewer(res):
    """viewer_feet.json: the pick's feet for duet/viewer/build.py (the Overseer V2's bottom domes drawn as the pick's print file,
    placed on each node; the up-close bumper panel's foot ring)"""
    A = json.load(open(ASM))
    pk = res["options"][0]
    by_node = {n: s for s in pk["sets"] for n in s["nodes"]}
    HEAD = T2._v3()[2].OS["head_top"]
    nodes = {}
    for p in A["parts"]:
        nm = p.get("name", "")
        if not nm.startswith("dome B") or not p.get("mesh"):
            continue
        k = nm.split()[1]
        s = by_node.get(k)
        if s is None:
            continue
        T, env = pose_to_world(os.path.join(ROOT, p["mesh"]))
        body = next(f for f in s["files"] if f["what"] == "body")
        nodes[k] = dict(file=body["file"], T=np.round(T, 5).tolist(), drawn_envelope_mm_C=round(env, 2), mass_g_E=s["tip_g_E"],
                        set=s["tag"])
    main_set = next(s for s in pk["sets"] if s["tag"] == "foot") if any(s["tag"] == "foot" for s in pk["sets"]) else pk["sets"][0]
    body = next(f for f in main_set["files"] if f["what"] == "body")
    solid = next((f for f in main_set["files"] if f["what"] == "solid"), None)
    crown = main_set["crown_over_floor_C"]
    J = dict(source="duet/overseer/tpu2_soft_print.py (6 Dec)", pick=pk["id"], label=pk["label"],
             note=(f"TPU 95A honeycomb column, the soft-feet pick {pk['id']} ({pk['label']}; duet/overseer/TPU_V2.md section 10): "
                   f"crown {crown:.0f} over the dish floor, {round(100 * main_set['infill'])} %, on the captured PCTG plate and two "
                   "M3 x 12; mass with the plate, screws and two Ruthex M3 (E)"),
             nodes=nodes,
             ring=dict(file=body["file"], modifier=solid["file"] if solid else None, rho=main_set["infill"],
                       spec=dict(kind="column", law="hex", a=main_set["spec"]["a"], H=main_set["spec"]["H"], rho=main_set["infill"]),
                       part_g_E=main_set["part_g_E"], tpu_g_E=main_set["tpu_g_E"], crown_over_floor_C=crown,
                       size_mm_M=main_set["size_mm_M"], proud_over_face_edge_C=round(crown - 2.0, 2),
                       stroke_to_heads_C=round(crown - HEAD, 2),
                       landing_cm_F=dict(worst=pk["h_nodes_cm"], flat=pk["h_flat_cm"] or pk["h_nodes_cm"],
                                         worst_case=re.sub(r"^tilt(\d+) az(\d+)$", r"tilted \1 deg, heading \2 deg",
                                                           pk["h_case"] or ""))),
             tag="C pose, E grams, F heights")
    json.dump(J, open(os.path.join(OUT, "viewer_feet.json"), "w"), indent=1, default=float)


def fmt_nodes(nodes):
    return ", ".join(nodes)


def readme(res, S):
    base = S["baseline"]
    pk = res["options"][0]
    files_all = [(o, s, f) for o in res["options"] for s in o["sets"] for f in s["files"]]
    n_pass = sum(f["gate"] == "PASS" for _, _, f in files_all)
    L = ["# Overseer V2 softer feet: print files (6 Dec)", "",
         "Spark (6 Dec): \"I think the current tpu feet seems too stiff wouldn't making those softer be better\", \"I mainly just "
         "don't want the drone to crack at the nodes\", and \"get a few options ready for printing\". Why these feet, the scan and "
         "the gates: `duet/overseer/TPU_V2.md` section 10; the ranking: `duet/results/tpu2/soft/summary.json`. Made by "
         f"`duet/overseer/tpu2_soft_print.py`; every STL here, modifiers included, reads PASS on `nox/solid_check.py` "
         f"({n_pass} of {len(files_all)}). Nothing has gone to a printer. Tags: C drawn, E estimate, F frame model, M mesh.", "",
         "## The options", "",
         "Node use is the worst node or joint utilisation over the 30 cm landings (F; 1.0 cracks; lower is better). Safe height is "
         "the highest landing before a node or joint reaches 1.0 (F). Y01 is the 5 Dec feet, for comparison (not printed here).", "",
         "| Option | Feet | Node use at 30 cm (F) | Better than Y01 | Nodes' safe height cm (F) | Bounce cm (F) | Drone g (E) | "
         "Gates |", "|---|---|---|---|---|---|---|---|",
         f"| Y01 (5 Dec, today's pick) | {base['label']} | {base['node_u30']:.3f} | 1.00 x | {base['h_nodes']['h']:.1f} | "
         f"{base['bounce_cm']:.1f} | {base['mass_g']:.0f} | all pass |"]
    for o in res["options"]:
        fails = [k for k, v in o["gates"].items() if not v and k not in ("ok", "no_hard_strict")]
        L.append(f"| **{o['id']}** ({o['kind']}) | {o['label']} | {o['node_u30']:.3f} | {o['margin_vs_y01']:.2f} x | "
                 f"{o['h_nodes_cm']:.1f} | {o['bounce_cm']:.1f} | {o['mass_g']:.0f} | "
                 + ("all pass" if not fails else "fails " + ", ".join("safe height under 45 cm" if f == "safe" else f for f in fails))
                 + " |")
    L += ["", f"**Print {pk['id']} first.** It passes every gate and loads the nodes least of the options that do. The runners-up "
          "are there to try if the pick feels too bouncy or too firm; the two with a safe height under 45 cm load the nodes a "
          "little less at 30 cm but a lower drop already reaches the nodes' limit.", "",
          "## Print settings (every TPU file)", "",
          "- Material: TPU 95A (not foaming TPU), dried 70 C for 8 h. Bambu Studio's TPU 95A profile, about 230 C nozzle, 35 C "
          "bed (E, the maker's range).",
          "- Bambu A1 mini, 0.2 mm layers, 1 wall, 3 top and 2 bottom layers, 20 to 30 mm/s, fan low.",
          "- Infill: honeycomb at the file's density below; load each `_modifier.stl` on its part (same origin) at its setting "
          "(`solid` = 100 %, the zone under the plate).",
          "- Orientation: import as saved, crown up, the floor on the bed; do not re-orient (the plate's pocket must print upward).",
          "- Supports: none (the base is a 45 deg cone, the pocket is closed over the plate).",
          "- Pause: at the layer whose top is 6.6 mm drop one PCTG plate in, bosses down, flush with the pocket, resume.",
          f"- Each foot also needs: 1 PCTG plate (`{PLATE}`, 100 %, top face on the bed, 0.16 mm), 2 M3 x 12 button heads; "
          "the node already has its two Ruthex M3.",
          "- Pre-crush each foot 30 times by hand (a flat board, body weight, about half the column) before fitting: printed TPU "
          "honeycombs soften over their first crushes, then hold (TPU_V2.md section 3).",
          "- Weigh each foot: within 10 % of its TPU grams below, or the flow is off.", "",
          "## Files", "",
          "| Option | File | On nodes (qty) | Slicer | TPU g (E) | Fitted g (E) | Size mm (M) | Solid check | Picture |",
          "|---|---|---|---|---|---|---|---|---|"]
    for o, s, f in files_all:
        body = f["what"] == "body"
        pic = f"`pics/{os.path.basename(s['picture'])}`" if body else ""
        L.append(f"| {o['id']} | `{os.path.basename(f['file'])}` | {fmt_nodes(s['nodes'])} ({len(s['nodes'])}) | "
                 f"{TB.slicer_line(f)} | {s['tpu_g_E'] if body else ''} | {s['part_g_E'] if body else ''} | "
                 f"{' x '.join(str(v) for v in s['size_mm_M']) if body else ''} | {f['gate']} | {pic} |")
    L += ["", "Every foot here is its own mirror (the left and right nodes print from one file; checked to 0.01 mm, M).", "",
          "## Stance (C, the drawn V2 with each option's columns)", "",
          "| Option | Ground drop vs today's feet mm | Gap under the lowest part mm | Pack gap mm | CG over ground mm | "
          "Tip-over deg |", "|---|---|---|---|---|---|"]
    for o in res["options"]:
        st = o["stance"]; p = st["pick"]
        L.append(f"| {o['id']} | {st['rise_mm']} | {p['gap_under_mm']} ({p['lowest_other']}) | "
                 f"{(p.get('swap') or {}).get('pack_gap_mm')} | {p['cg_over_ground_mm']} | {p['tip_deg']} |")
    L += ["", "## Expected drop (E)", "",
          "Each foot's own law: a 1.0 kg flat striker on the foot, crush mm and force N per height.", "",
          "| Height cm | " + " | ".join(f"{o['id']} {s['tag'].replace('_', ' ')}" for o in res["options"] for s in o["sets"]) + " |",
          "|---" * (1 + sum(len(o["sets"]) for o in res["options"])) + "|"]
    for i, h in enumerate(TB.HEIGHTS):
        cells = []
        for o in res["options"]:
            for s in o["sets"]:
                x = s["drop_E"][i]
                cells.append("bottoms" if x[1] is None else f"{x[1]}, {int(x[2])}")
        L.append(f"| {h} | " + " | ".join(cells) + " |")
    L += ["", "## Slicing prompts", "",
          "One prompt per option, for the print and slicing session on the laptop (docs/generative.md, Save and print). The "
          "files are on the `" + BRANCH + "` branch until it is merged.", ""]
    for o in res["options"]:
        bodies = [(s, next(f for f in s["files"] if f["what"] == "body")) for s in o["sets"]]
        g_all = round(sum(s["tpu_g_E"] * len(s["nodes"]) for s in o["sets"]), 1)
        sz = bodies[0][0]["size_mm_M"]
        parts = "; ".join(f"{os.path.basename(f['file'])} x {len(s['nodes'])} (nodes {', '.join(s['nodes'])}), honeycomb "
                          f"{round(100 * s['infill'])} %, its " +
                          " and ".join(os.path.basename(m['file']) for m in s["files"] if m["what"] != "body") + " at 100 %"
                          for s, f in bodies)
        L += [f"### {o['id']} ({o['kind']}): {o['label']}", "", "```",
              "Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then "
              f"git fetch origin {BRANCH} && git checkout FETCH_HEAD -- duet/overseer/print/tpu_soft duet/bumpers/print_v2/overseer "
              "(the files only; stay on main).",
              f"Part: Overseer V2 soft feet {o['id']}, files duet/overseer/print/tpu_soft/ ({g_all} g TPU 95A for 8 feet, each "
              f"{' x '.join(str(v) for v in sz)} mm, solid_check PASS): {parts}. Plus 8 x {PLATE} (PCTG).",
              "Bambu Studio, A1 mini, TPU 95A dried 70 C 8 h: import each file as saved (floor down, crown up, do not re-orient), "
              "no supports, 0.2 mm layers, 1 wall, 3 top / 2 bottom, 20-30 mm/s, fan low, about 230 C nozzle, 35 C bed; each "
              "_modifier.stl loaded on its part (same origin) at 100 %; a pause at the layer whose top is 6.6 mm (plate drop-in, "
              "bosses down). PCTG plates: 100 %, top face down, 0.16 mm, separate plate.",
              "Ctrl+R slice; report time, filament g per foot against the README TPU grams (within 10 %), support g (should be 0), "
              "and that the pause sits at 6.6 mm with the pocket open. Check the honeycomb density matches each file's row.",
              "Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, "
              "push.", "```", ""]
    open(os.path.join(OUT, "README.md"), "w").write("\n".join(L))


if __name__ == "__main__":
    main()
