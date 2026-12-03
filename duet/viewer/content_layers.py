"""fill the page's "Print layers" block (content.json "layers", 3 Dec).

Spark (relayed): "lets make sure we account for that", on PCTG-CF being weaker between print layers than along them. Reads
duet/results/layers_<drone>.json (duet/tests/layers.py, M: each printed part's print orientation, its worst socket or bar
utilisation along the layers and with the across-layer rule, the fix where one fails, its top load directions; T3 and T4 before
and with the rule).
"""
import json, os
R = "/home/user/nox/duet/results"
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))
ld = lambda f: json.load(open(f)) if os.path.exists(f) else None
AX = [("+x", "nose"), ("-x", "tail"), ("+y", "left"), ("-y", "right"), ("+z", "top"), ("-z", "bottom")]
VEC = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}


def face(n):
    """a down-face normal in words: the side of the drone that lies on the bed"""
    if not n:
        return "n/a"
    best = max(AX, key=lambda a: sum(x * y for x, y in zip(n, VEC[a[0]])))
    dot = sum(x * y for x, y in zip(n, VEC[best[0]]))
    if dot > 0.966:                                                  # within 15 deg of a main axis
        return f"{best[1]} side down"
    return "angled face down (" + ", ".join(f"{x:+.2f}" for x in n) + ")"


def dirs(p):
    out = []
    for l in (p.get("loads") or [])[:3]:
        d = l.get("dir") or []
        out.append(dict(dir=[round(x, 2) for x in d], dir_print=[round(x, 2) for x in (l.get("dir_print") or [])],
                        value=l.get("value"), unit=l.get("unit") or "N"))
    return out


items = []
for drone, name in (("scout", "Scout"), ("overseer", "Overseer")):
    L = ld(f"{R}/layers_{drone}.json")
    if not L:
        continue
    rows, topo = [], []
    for p in L["parts"]:
        if p.get("util_layer") is None:
            continue
        sg = p.get("suggest") or {}
        fix = None
        if not p.get("ok"):
            if sg.get("util_layer") is not None and sg["util_layer"] < 1:
                fix = f'print with the {face(sg.get("down_normal"))}: {sg["util_layer"]:.2f}'
            else:
                fix = "no way up passes: needs more socket depth or wall" + (
                    f' (best {sg["util_layer"]:.2f})' if sg.get("util_layer") is not None else "")
        rows.append(dict(part=p["name"], material={"pctg": "PCTG", "pctg_cf": "PCTG-CF"}.get(p["material"], p["material"]),
                         face=face(p.get("down_normal")), inplane=p.get("util_in_plane"), layer=p.get("util_layer"),
                         ok=bool(p.get("ok")), feature=p.get("feature"), fix=fix))
        if p.get("group") not in ("cage nodes", "crush domes", "crushers") or "merged" in str(p.get("group", "")).lower():
            topo.append(dict(part=p["name"], face=face(p.get("down_normal")), size=p.get("size_mm"), loads=dirs(p)))
    rows.sort(key=lambda r: -(r["layer"] or 0))
    items.append(dict(name=name, rows=rows, topo=topo, t3=[L.get("t3_before"), L.get("t3_layer")],
                      crash=[L.get("crash_before"), L.get("crash_layer")], fails=L["summary"].get("fail_layer_names") or []))
C["layers"] = dict(
    lede=("A print is weaker between its layers than along them: PCTG holds about 59 % across the layers of what it holds along "
          "them, PCTG-CF about 64 %. Every printed part now has a print orientation (the side that lies on the bed), and every "
          "socket and printed bar is checked with the share of its load that crosses the layers taken at the weaker strength. "
          "Under 1 holds. The numbers are the worst case across every load case and the crash test's first failure."),
    items=items)
json.dump(C, open(P, "w"), indent=1)
print("layers block:", [(i["name"], len(i["rows"]), i["fails"], i["t3"]) for i in items])
