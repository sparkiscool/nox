"""Short rods merged into printed bodies (step 15, Spark 3 Dec: "a ton of super short carbon rods ... those nodes that are so
close together to be one body") as built, into duet/results/scout_merged_rods.json (the page's merged-rods block,
duet/viewer/content_merged.py).

Every carbon member's exposed length (centre to centre less what either end's printed body holds) is measured on the build
before the merge (duet/scout/rodspan.py, on the posed meshes, M). The merged ones are design.py's CORE_MERGE (a node printed
with the core, its ties to the core's bosses printed bars); the rest under 50 mm exposed are listed as kept, with why. Each
merged body: its size and grams (M, the mesh), the solid gate on its file (duet/results/scout_duet.mesh.json T8), the members
now inside it, and the impact point it holds (a dome on a merged node: the hit it takes first, from the frame model's T4).

usage: python3 duet/scout/mergedrods.py <before assembly.json> <after assembly.json> <after mesh.json> <after results.json> [out.json]
"""
import json, os, sys
import numpy as np, trimesh

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from duet.scout.swapcheck import load                                  # noqa: E402
from duet.scout.rodspan import spans                                   # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT = os.path.join(ROOT, "duet/results/scout_merged_rods.json")
BED = 180.0
SIZE = lambda bar: "%s x %s" % (bar[3], bar[4]) if bar.startswith("bar") and len(bar) == 5 else bar   # bar88: 8 x 8
LIMIT = 33.0                                    # the break-even exposed length (CLAUDE.md "Carbon where its length earns it")
CONSIDER = 50.0                                 # Spark's 40 to 50: looked at, merged only where it can be one print


def frame_of(ap):
    return json.load(open(ap.replace(".assembly.json", ".frame.json")))


def kept_reason(r, meshes, parts):
    """why a short rod between two printed bodies stays carbon: the two bodies as one print, its size against the bed, their
    materials, a dome on either end"""
    a, b = r["body_a"], r["body_b"]
    if a is None or b is None or a not in meshes or b not in meshes:
        return dict(why="one end is not a printed body", together_mm=None)
    lo = np.minimum(meshes[a].bounds[0], meshes[b].bounds[0]); hi = np.maximum(meshes[a].bounds[1], meshes[b].bounds[1])
    ext = sorted((hi - lo).round(1).tolist(), reverse=True)
    mats = sorted({parts[a]["material"], parts[b]["material"]})
    why = []
    if ext[0] > BED:
        why.append(f"together {ext[0]:.0f} x {ext[1]:.0f} x {ext[2]:.0f} mm, over the A1 mini's {BED:.0f} bed")
    if len(mats) > 1:
        why.append(f"two materials ({' and '.join(mats)})")
    dome = [n for n in (r["a"], r["b"]) if n[0] in "BT" and n[1:].isdigit()]
    if dome:
        why.append(f"{dome[0]} carries a crush dome (an impact point)")
    return dict(why="; ".join(why) or "fits as one print: not merged (see the note)", together_mm=ext, materials=mats)


def main(bp, ap, mp, rp, out):
    B, bparts = load(os.path.abspath(bp)); A, aparts = load(os.path.abspath(ap))
    FB = frame_of(os.path.abspath(bp))
    R = json.load(open(rp)); M = json.load(open(mp))
    S = spans(B, bparts, FB)
    by = {x["rod"]: x for x in S}
    bmesh = {p["name"]: m for p, m in bparts}; bpart = {p["name"]: p for p, _ in bparts}
    amesh = {p["name"]: m for p, m in aparts}; apart = {p["name"]: p for p, _ in aparts}
    groups = A.get("core_merge") or []
    fails = set(M["t8"].get("solid_check_fail") or []) | set(M["t8"].get("stored_solid_fail") or [])
    items, merged_rods = [], set()
    for g in groups:
        for t, Lb in zip(g["ties"], g["bars_mm"]):
            nm = next(k for k in (f"{g['node']}-{t}", f"{t}-{g['node']}") if k in by)
            r = by[nm]; merged_rods.add(nm)
            items.append(dict(rod=nm, exposed_mm=r["exposed_mm"], centre_mm=r["centre_mm"], merged_into=g["into"],
                              carbon_g_removed=r["carbon_g"], ends=r["ends"], section_before=r["section"], cut_mm_before=r["cut_mm"],
                              now=f"a drawn {SIZE(g['bar'])} PCTG bar ({g['bar']}) inside the {g['into']}, {Lb:.1f} mm node to node, no sockets",
                              bodies_before=[r["body_a"], r["body_b"]]))
    kept = []
    for r in S:
        if r["rod"] in merged_rods or r["exposed_mm"] >= CONSIDER:
            continue
        kr = kept_reason(r, bmesh, bpart)
        kept.append(dict(rod=r["rod"], exposed_mm=r["exposed_mm"], centre_mm=r["centre_mm"], section=r["section"],
                         bodies=[r["body_a"], r["body_b"]], under_break_even=bool(r["exposed_mm"] < LIMIT), **kr))
    bodies = []
    top = [d for d in R["T4"]["directions"] if d["d"] == [0.0, 0.0, 1.0]]
    top = min(top, key=lambda d: d["v_survive_mps"]) if top else None
    for g in groups:
        nm = g["into"]; m = amesh[nm]; q = apart[nm]
        inside = [it["rod"] for it in items if it["merged_into"] == nm]
        dome = A.get("domes", {}).get(g["node"])
        imp = None
        if dome:
            touch = [d for d in R["T4"]["directions"] if f"U{g['node']}" in d.get("touch", []) or f"U{g['node']}" in d["name"]]
            w = min(touch, key=lambda d: d["v_survive_mps"]) if touch else None
            imp = dict(node=g["node"], dome=f"dome {g['node']}", crown_axis=dome["axis"], dome_R_mm=dome["R"],
                       note=(f"the roof hub's own dome: the top hit lands on it (and the top ring's domes beside it); the dome crushes "
                             f"first and the two printed bars carry what passes down to the core (the frame model checks the bars "
                             f"as {SIZE(g['bar'])} PCTG beams, the print-layer rule on)"),
                       hits=len(touch),
                       worst_hit=None if w is None else dict(case=w["name"], v_survive_mps=w["v_survive_mps"],
                                                             first_failure=w["first_failure"].get("where")),
                       top_hit=None if top is None else dict(case=top["name"], v_survive_mps=top["v_survive_mps"],
                                                             first_failure=top["first_failure"].get("where")),
                       avoidable=False, why="the merged node is the roof hub itself, the drone's highest point")
        bodies.append(dict(name=nm, size_mm=[round(float(v), 1) for v in m.extents], grams=q["mass_g"],
                           solid="FAIL" if nm in fails else "PASS", members_inside=inside, impact_point=imp,
                           nodes=[g["node"]] + list(g["ties"]), material=q["material"], print_down=q.get("print_down"),
                           fits_bed=bool(max(m.extents) <= BED), merged_node_g=g["node_g"], bars_g=g["bars_g"]))
    mb = round(sum(p["mass_g"] for p in B["parts"]), 1); ma = round(sum(p["mass_g"] for p in A["parts"]), 1)
    gp = lambda X, n: next((p["mass_g"] for p in X["parts"] if p["name"] == n), 0.0)
    res = dict(
        note=("Step 15 (Spark 3 Dec): every carbon member's exposed length measured on the build before (duet/scout/rodspan.py, "
              "M); under the 33 mm break-even only the roof hub's two ties to the core, so the hub R0 prints as part of the core on "
              f"two {SIZE(groups[0]['bar']) if groups else ''} printed bars. The rest under 50 mm stay carbon (kept, with why). Sizes and grams M (meshes), crash numbers E "
              "(frame model, print-layer rule on)."),
        limit_mm=LIMIT, considered_mm=CONSIDER, items=items, kept=kept, bodies=bodies,
        mass_before_g=mb, mass_after_g=ma,
        grams_detail=dict(core_before=gp(B, "core"), core_after=gp(A, "core"),
                          node_before={g["node"]: gp(B, f"node {g['node']}") for g in groups},
                          carbon_before=round(sum(p["mass_g"] for p in B["parts"] if p["material"] == "carbon"), 2),
                          carbon_after=round(sum(p["mass_g"] for p in A["parts"] if p["material"] == "carbon"), 2),
                          rods_removed_g=round(sum(it["carbon_g_removed"] for it in items), 2)),
        rods_before=len(B["carbon"]), rods_after=len(A["carbon"]))
    json.dump(res, open(out, "w"), indent=1)
    print(json.dumps(dict(items=[(i["rod"], i["exposed_mm"]) for i in items], kept=[(k["rod"], k["exposed_mm"], k["why"]) for k in kept],
                          bodies=[(b["name"], b["size_mm"], b["grams"], b["solid"]) for b in bodies], mass=(mb, ma)), indent=1))
    return res


if __name__ == "__main__":
    a = sys.argv[1:]
    main(a[0], a[1], a[2], a[3], a[4] if len(a) > 4 else OUT)
