"""Which part a crash meets first, over every hit direction (M, meshes as posed; Spark 3 Dec, the bottom domes as feet).

For a hit from direction d (the ground's normal pointing into the drone is -d), the first part to touch is the one whose
mesh reaches farthest along d (its support value max(v . d) over its vertices). A crush dome first is the design; a printed or
carbon part first is a hard hit. Directions: a Fibonacci sphere (n points, equal solid angle). Reports, per band of the
direction's angle below the horizontal (the top half, horizontal +-10, 10 to 50 below, more than 50 below), the share of
directions a dome meets first, the worst margin (dome reach minus the farthest other part's; - a hard part leads) with the part
and the direction, and the share where the leading dome is met on its cap (the hit within its half-angle of its crown: on the
crush law) rather than on its rim.

usage: python3 duet/scout/domefirst.py <assembly.json> [out.json] [n]
"""
import json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from duet.scout.swapcheck import load                                  # noqa: E402

BANDS = (("top half", 10.0, 90.0), ("horizontal +-10", -10.0, 10.0), ("10 to 50 below", -50.0, -10.0), ("over 50 below", -90.0, -50.0))


def sphere(n):
    k = np.arange(n) + 0.5
    z = 1 - 2 * k / n; r = np.sqrt(1 - z * z); t = np.pi * (1 + 5 ** 0.5) * k
    return np.stack([r * np.cos(t), r * np.sin(t), z], 1)


def domefirst(A, parts, n=4000, skip=("battery", "pack", "XT60 plug")):
    D = sphere(n)
    dome = np.full(n, -np.inf); hard = np.full(n, -np.inf); who = np.empty(n, object); oncap = np.zeros(n, bool)
    G = A.get("domes") or {}
    for p, m in parts:
        if p.get("swap") or p["name"].startswith(skip):
            continue                                                    # the pack is inside; a hit reaching it fails cage first
        h = np.max(np.asarray(m.vertices) @ D.T, axis=0)
        if p["name"].startswith("dome "):
            g = G.get(p["name"][5:])
            up = h > dome; dome[up] = h[up]
            if g and g.get("axis"):
                oncap[up] = np.degrees(np.arccos(np.clip(D[up] @ np.asarray(g["axis"], float), -1, 1))) <= g["th"]
        else:
            up = h > hard; hard[up] = h[up]; who[up] = p["name"]
    mg = dome - hard
    el = np.degrees(np.arcsin(np.clip(D[:, 2], -1, 1)))
    out = {}
    for name, lo, hi in BANDS:
        s = (el >= lo) & (el <= hi)
        i = np.flatnonzero(s)[np.argmin(mg[s])]
        out[name] = dict(n=int(s.sum()), dome_first_pct=round(100.0 * float((mg[s] > 0).mean()), 1),
                         on_cap_pct=round(100.0 * float((oncap[s] & (mg[s] > 0)).mean()), 1), worst_margin_mm=round(float(mg[i]), 2),
                         worst_part=who[i], worst_dir=D[i].round(3).tolist(), worst_below_deg=round(-float(el[i]), 1))
    out["all"] = dict(n=n, dome_first_pct=round(100.0 * float((mg > 0).mean()), 1), on_cap_pct=round(100.0 * float((oncap & (mg > 0)).mean()), 1))
    return out


if __name__ == "__main__":
    A, parts = load(os.path.abspath(sys.argv[1]))
    R = domefirst(A, parts, int(sys.argv[3]) if len(sys.argv) > 3 else 4000)
    for k, v in R.items():
        print(f"{k:<18} dome first {v['dome_first_pct']:5.1f} %, on its cap {v['on_cap_pct']:5.1f} %" + (f"  worst {v['worst_margin_mm']:+6.2f} mm ({v['worst_part']}, "
                                                                     f"{v['worst_below_deg']:.0f} deg below)" if "worst_part" in v else ""))
    if len(sys.argv) > 2:
        json.dump(R, open(sys.argv[2], "w"), indent=1)
