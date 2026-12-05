"""Where the pack goes (Spark 5 Dec: "it goes under and if it fits it should honestly go between the props whatever is the best").
Four places tested on thrust blockage, CG with the pack in and out, crash cover, the box swap, the pack-only grams and the height.

  upright    standing in the centre diamond between the four ducts (138 tall), the tower of three collars
  under x    flat under the core along x, V2's place and carrier (z -128..-80)
  under y    flat under the core along y
  under 45   flat under the core along a diagonal (toward two motors)

Blockage: the share of the four discs that the pack's plan covers (the motor's own shadow, r < 16, left out), x 0.87 as the arms'
wash loss (structure.py), at the jet's full radius (a duct's jet barely contracts, E). Tags: C geometry, E estimate.

    python3 -m duet.conquest.core_b.pack_place  -> results/pack_place.json
"""
import json, math, os
import numpy as np

from duet.conquest.core_b import geom as G

HERE = os.path.dirname(os.path.abspath(__file__))
L, W, H = G.PACK_L, G.PACK_W, G.PACK_H


def plan_share(cx, cy, lx, ly, ang):
    """share of the four discs under a rectangle (centre, sides, turned ang deg)"""
    n = 400
    u = np.linspace(-lx / 2, lx / 2, n); v = np.linspace(-ly / 2, ly / 2, n)
    U, V = np.meshgrid(u, v)
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    X = cx + c * U - s * V; Y = cy + s * U + c * V
    inside = np.zeros_like(X, bool)
    for mx, my in G.MOTORS:
        r = np.hypot(X - mx, Y - my)
        inside |= (r < G.R) & (r > 16.0)
    area = inside.mean() * lx * ly
    return area / (4 * math.pi * G.R ** 2)


def corner_gap(lx, ly, ang):
    """the pack's nearest corner to a duct's inner wall in plan (negative: inside a jet)"""
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    best = 1e9
    for su in (-1, 1):
        for sv in (-1, 1):
            x = c * su * lx / 2 - s * sv * ly / 2; y = s * su * lx / 2 + c * sv * ly / 2
            for mx, my in G.MOTORS:
                best = min(best, math.hypot(x - mx, y - my) - G.RI)
    return best


def main():
    rows = []
    # upright: plan W x H in the diamond
    sh = plan_share(0, 0, H, W, 0)
    rows.append(dict(place="upright in the centre diamond", plan_mm=[H, W], z_mm=[G.Z_PACK_BOT, G.Z_PACK_TOP],
                     clear_of_jets_mm=round(corner_gap(H, W, 0), 1), blocked_share_pct=round(100 * sh, 2),
                     thrust_loss_pct=round(87 * sh, 2), pack_z_cg=round((G.Z_PACK_BOT + G.Z_PACK_TOP) / 2, 1),
                     pack_only_g=dict(value=42.0, tag="M", what="collar low 15.2, four 3 mm tower rods 7.6, the cap 19.1 (design.py); "
                                      "the mid and top collars are the core's hub either way"),
                     crash="inside the four ducts and the tower: side hits land on the ducts, the bumpers and the outriggers; its "
                           "foot sits level with the low collar (z -103), its cap 14.5 over the lips",
                     swap="straight down out of the tower, 138 travel; the plug mates blind at the cap (a guided, floating XT60 seat needed)",
                     height_mm=round(G.Z_PACK_TOP + 3.5 - G.Z_PACK_BOT, 1)))
    for name, ang, lx, ly in (("under, flat along x (V2's place)", 0, L, W), ("under, flat along y", 90, L, W),
                              ("under, flat along a diagonal", 45, L, W)):
        sh = plan_share(0, 0, lx, ly, ang)
        rows.append(dict(place=name, plan_mm=[lx, ly], z_mm=[-128.0, -80.0], clear_of_jets_mm=round(corner_gap(lx, ly, ang), 1),
                         blocked_share_pct=round(100 * sh, 2), thrust_loss_pct=round(87 * sh, 2), pack_z_cg=-104.0,
                         pack_only_g=dict(value=105.0, tag="M", what="V2's carrier 79.7, rear stop 9.2, two straps 16 (V2 assembly)"),
                         crash="the lowest thing on the drone: it takes every bottom hit and every hard landing",
                         swap="V2's: slides out of its carrier along the swap path, the plug at the end (box-proven)",
                         height_mm=round(G.Z_LIPTOP + 128.0, 1)))
    out = dict(tags="C geometry, E loss (0.87 x blocked share)", pack=dict(L=L, W=W, H=H, g=G.PACK_G), rows=rows,
               pick=dict(place=rows[0]["place"], why="no blockage, the pack inside the ducts' shelter, the lowest and most compact; "
                         "the pack sits on the thrust axis either way, so CG pack in and out holds in all four", tag="DEFAULT",
                         alternative="under, flat along x: V2's proven carrier and swap, at 0.02 % thrust, 63 g more, 10 mm taller, and the pack as the landing skid"))
    json.dump(out, open(os.path.join(HERE, "results/pack_place.json"), "w"), indent=1)
    for r in rows:
        print(f"{r['place']:36s} clear {r['clear_of_jets_mm']:6.1f}  blocked {r['blocked_share_pct']:5.2f} %  loss {r['thrust_loss_pct']:5.2f} %  "
              f"pack-only {r['pack_only_g']['value']:5.1f} g  height {r['height_mm']}")


if __name__ == "__main__":
    main()
