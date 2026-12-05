"""Carbon cut list for both drones on the stock Spark bought (3 Dec: "i bhought 6 1m stivks of the 6 by 4 and 8 pieces of the
420mm smaller tubes"): 3.0 x 1.5 tube in 420 mm sticks (8 on hand), 6 x 4 tube in 1000 mm sticks (6 on hand).

Each drone's cuts come from its assembly's carbon list (cut_mm = exposed length + both sockets), nested first-fit decreasing
with the Scout cut list's kerf 1.5 and end trim 2.0 (E), per drone and both together (fewest sticks). Buy nothing here.

    python3 -m duet.carbon_stock  -> duet/results/carbon_stock.json, .md
"""
import json, os

from duet.scout.cutlist import nest, KERF, TRIM

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ASM = {"Scout": "duet/scout/scout_duet.assembly.json", "Overseer": "duet/overseer/overseer_duet.assembly.json"}
STOCK = {"3mm": dict(name="3.0 x 1.5 carbon tube, 420 mm sticks", stick=420.0, on_hand=8),
         "6x4": dict(name="6 x 4 carbon tube, 1000 mm sticks", stick=1000.0, on_hand=6)}


def cuts_of(drone):
    carbon = json.load(open(os.path.join(ROOT, ASM[drone])))["carbon"]
    small = [(f"{drone[0]} {r['name']}", round(r["cut_mm"], 1)) for r in carbon if not r["section"].startswith("tube64")]
    tube = [(f"{drone[0]} {r['name']}", round(r["cut_mm"], 1)) for r in carbon if r["section"].startswith("tube64")]
    return small, tube


def summary(cuts, kind):
    s = STOCK[kind]
    bins = nest(cuts, s["stick"])
    return dict(count=len(cuts), total_mm=round(sum(L for _, L in cuts), 1), longest_mm=max((L for _, L in cuts), default=0),
                sticks=len(bins), layout=[dict(stick=i + 1, cuts=[dict(rod=n, cut_mm=L) for n, L in b["cuts"]],
                                               offcut_mm=b["offcut_mm"]) for i, b in enumerate(bins)])


def main():
    per = {d: cuts_of(d) for d in ASM}
    out = dict(kerf_mm=KERF, trim_mm=TRIM, tags="cut lengths C (assemblies); kerf and trim E; stock and counts on hand Spark 3 Dec",
               stock=STOCK, drones={}, both={})
    for d, (small, tube) in per.items():
        out["drones"][d] = {"3mm": summary(small, "3mm"), "6x4": summary(tube, "6x4")}
    for kind, i in (("3mm", 0), ("6x4", 1)):
        allc = [c for d in per for c in per[d][i]]
        b = summary(allc, kind)
        b["on_hand"] = STOCK[kind]["on_hand"]
        b["to_buy"] = max(0, b["sticks"] - STOCK[kind]["on_hand"])
        out["both"][kind] = b
    os.makedirs(os.path.join(ROOT, "duet/results"), exist_ok=True)
    json.dump(out, open(os.path.join(ROOT, "duet/results/carbon_stock.json"), "w"), indent=1)
    md = ["# Carbon cut list on Spark's stock (both drones)", "",
          f"Stock: {STOCK['3mm']['name']} ({STOCK['3mm']['on_hand']} on hand), {STOCK['6x4']['name']} ({STOCK['6x4']['on_hand']} on hand). "
          f"Kerf {KERF} per cut and {TRIM} trimmed off each stick (E).", "",
          "| | 3 mm cuts | 3 mm total mm | 420 sticks | 6 x 4 cuts | 6 x 4 total mm | 1000 sticks |", "|---|---|---|---|---|---|---|"]
    for d, v in out["drones"].items():
        a, t = v["3mm"], v["6x4"]
        md.append(f"| {d} | {a['count']} | {a['total_mm']:.0f} | {a['sticks']} | {t['count']} | {t['total_mm']:.0f} | {t['sticks']} |")
    a, t = out["both"]["3mm"], out["both"]["6x4"]
    md.append(f"| Both, nested together | {a['count']} | {a['total_mm']:.0f} | {a['sticks']} | {t['count']} | {t['total_mm']:.0f} | {t['sticks']} |")
    md += ["", f"3 mm: {a['sticks']} sticks of 420 needed, {a['on_hand']} on hand, {a['to_buy']} more to buy (no spare counted).",
           f"6 x 4: {t['sticks']} sticks of 1000 needed, {t['on_hand']} on hand, {t['to_buy']} more to buy (no spare counted).", ""]
    for kind, lab in (("3mm", "3 mm, 420 mm sticks"), ("6x4", "6 x 4, 1000 mm sticks")):
        md += [f"## {lab}, both drones", "", "| stick | cuts (rod: mm) | offcut mm |", "|---|---|---|"]
        md += [f"| {l['stick']} | " + ", ".join(f"{c['rod']}: {c['cut_mm']:.1f}" for c in l["cuts"]) + f" | {l['offcut_mm']:.1f} |"
               for l in out["both"][kind]["layout"]]
        md.append("")
    open(os.path.join(ROOT, "duet/results/carbon_stock.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md[4:9 + len(ASM)]))
    return out


if __name__ == "__main__":
    main()
