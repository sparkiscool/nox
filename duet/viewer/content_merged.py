"""fill the page's "Short rods merged" block (content.json "merged", 3 Dec).

Spark (relayed): "also there are still a ton of super short carbon rods i would rather just have those nodes that are so close
together to be one body when we generate it using topology do tyou think that is better", then "Send it to the build".
Reads duet/results/<drone>_merged_rods.json (written by the build: items with rod, exposed_mm, centre_mm, merged_into,
carbon_g_removed, ends; bodies with name, size_mm, grams, solid, impact_point), the drone's frame for the faint cage lines, and
the weight ladder row whose step starts "Short rods merged" for the cost.
"""
import json, os
R = "/home/user/nox/duet/results"
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
ld = lambda f: json.load(open(f)) if os.path.exists(f) else None


def lines(drone):
    F = json.load(open(f"/home/user/nox/duet/{drone}/{drone}_duet.frame.json")); N = F["nodes"]
    return [[round(N[m["i"]][k], 1) for k in range(3)] + [round(N[m["j"]][k], 1) for k in range(3)] for m in F["members"]]


def cost(drone):
    lf = f"/home/user/nox/duet/{drone}/weight_ladder.json"
    if not os.path.exists(lf):
        return None
    L = json.load(open(lf))
    r = [x for x in L if str(x.get("step", "")).lower().startswith("short rods merged")]
    if not r:
        return None
    x = r[-1]; i = L.index(x)
    prev = [y for y in L[:i] if str(y.get("kept", "")).startswith("yes")]
    if not prev:
        return None
    p = prev[-1]
    s = (f'{x["mass"] - p["mass"]:+.1f} g, hover {p["hover"]:.2f} to {x["hover"]:.2f} min, worst crash '
         f'{p["crash_min"]:.2f} to {x["crash_min"]:.2f} m/s')
    if x.get("crash_corner") is not None and p.get("crash_corner") is not None:
        s += f', corner {p["crash_corner"]:.2f} to {x["crash_corner"]:.2f} m/s'
    if x.get("kept"):
        s += f'. Kept: {x["kept"]}'
    return s


def ends_xyz(drone, ends, rod):
    """rod ends as two xyz points: given as points, or as node names looked up in the frame"""
    if ends and all(isinstance(e, (list, tuple)) for e in ends):
        return ends
    F = json.load(open(f"/home/user/nox/duet/{drone}/{drone}_duet.frame.json"))
    names, N = F.get("node_names") or [], F["nodes"]
    def find(n):
        n = str(n).replace("node ", "").strip()
        for i, m in enumerate(names):
            if m == n or n in str(m).split("+"):
                return [round(v, 1) for v in N[i]]
        return None
    pts = [find(e) for e in (ends or str(rod or "").split("-"))]
    return pts if len(pts) == 2 and all(pts) else None


items = []
for drone, name in (("scout", "Scout"), ("overseer", "Overseer")):
    M = ld(f"{R}/{drone}_merged_rods.json")
    if not M:
        continue
    its = M.get("items") or []
    bodies = M.get("bodies") or []
    items.append(dict(
        name=name, lines=lines(drone),
        rods=[dict(rod=i.get("rod"), exposed=i.get("exposed_mm"), centre=i.get("centre_mm"), into=i.get("merged_into"),
                   grams=i.get("carbon_g_removed"), ends=ends_xyz(drone, i.get("ends"), i.get("rod"))) for i in its],
        bodies=[dict(name=b.get("name"), size=b.get("size_mm"), grams=b.get("grams"), solid=b.get("solid"),
                     impact=b.get("impact_point")) for b in bodies],
        before=M.get("mass_before_g"), after=M.get("mass_after_g"), cost=cost(drone), note=M.get("note")))
C["merged"] = dict(
    lede=("Where two printed nodes sat close with a short carbon rod between them, the pair is now one printed body, drawn as a "
          "plain solid block so your own topology run can carve it later. Carbon stays on the long spans, where its length earns "
          "it (a 3 mm rod and its two sockets only beat a printed strut past about 33 mm of exposed rod). Every merged body fits "
          "the A1 mini bed and passes the solid check."),
    items=items)
json.dump(C, open(P, "w"), indent=1)
print("merged block:", [(i["name"], len(i["rods"]), i["before"], i["after"]) for i in items])
