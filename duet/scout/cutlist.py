"""Cut list for the Scout's carbon: every rod's cut length nested onto the stock Spark buys.

3 mm rods (cage, arms, head truss): 3.0 x 1.5 x 300 mm pultruded tube, sold 8 to a pack (listing, as read
by the other channel on 3 Dec; buy nothing here). 6 x 4 tube: his Pangda 1000 mm and uxcell 400 mm tubes on hand.
Kerf 1.5 per cut and 2.0 trimmed off one end of each stick to square it (both E: a fine saw or cutoff wheel).
First-fit decreasing, longest rods first. Reads the assembly's carbon list (cut_mm = exposed + both sockets).

    python3 -m duet.scout.cutlist [assembly.json]  -> duet/results/scout_cutlist.json, .md
"""
import json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
KERF, TRIM = 1.5, 2.0                                     # E
STOCK = {"3mm": dict(name="3.0 x 1.5 x 300 carbon tube (listing)", stick=300.0, pack=8),
         "6x4": dict(name="6 x 4 carbon tube (on hand: 1000 and 400)", sticks=[1000.0, 400.0])}


def nest(cuts, stick):
    """first-fit decreasing; each stick holds sum(cut + kerf) <= stick - trim"""
    room = stick - TRIM
    bins = []
    for name, L in sorted(cuts, key=lambda c: -c[1]):
        if L > room:
            raise SystemExit(f"{name}: cut {L:.1f} is longer than a {stick:.0f} stick less trim")
        for b in bins:
            if b["used"] + L + KERF <= room + 1e-9:
                b["cuts"].append((name, L)); b["used"] += L + KERF; break
        else:
            bins.append(dict(cuts=[(name, L)], used=L + KERF))
    for b in bins:
        b["offcut_mm"] = round(room - b["used"], 1)
    return bins


def main(path=None):
    path = path or os.path.join(HERE, "scout_duet.assembly.json")
    carbon = json.load(open(path))["carbon"]
    small = [(r["name"], round(r["cut_mm"], 1)) for r in carbon if not r["section"].startswith("tube64")]
    tube = [(r["name"], round(r["cut_mm"], 1)) for r in carbon if r["section"].startswith("tube64")]
    s = STOCK["3mm"]
    bins = nest(small, s["stick"])
    packs = math.ceil(len(bins) / s["pack"])
    total = sum(L for _, L in small)
    t_bins = nest(tube, STOCK["6x4"]["sticks"][0]) if tube else []
    out = dict(source=os.path.relpath(path, ROOT), kerf_mm=KERF, trim_mm=TRIM, tags="kerf and trim E; stick and pack size listing",
               rods_3mm=dict(stock=s["name"], count=len(small), total_cut_mm=round(total, 1),
                             sticks=len(bins), packs_of_8=packs, spare_packs=1, packs_to_buy=packs + 1,
                             sticks_spare_in_last_pack=packs * s["pack"] - len(bins),
                             layout=[dict(stick=i + 1, cuts=[dict(rod=n, cut_mm=L) for n, L in b["cuts"]], offcut_mm=b["offcut_mm"])
                                     for i, b in enumerate(bins)]),
               tube_6x4=dict(stock=STOCK["6x4"]["name"], count=len(tube), total_cut_mm=round(sum(L for _, L in tube), 1),
                             fits_on_1000=len(t_bins) <= 1,
                             cuts=[dict(rod=n, cut_mm=L) for n, L in tube]))
    os.makedirs(os.path.join(ROOT, "duet/results"), exist_ok=True)
    json.dump(out, open(os.path.join(ROOT, "duet/results/scout_cutlist.json"), "w"), indent=1)
    r = out["rods_3mm"]
    md = [f"# Scout carbon cut list", "",
          f"3 mm rods: {r['count']} rods, {r['total_cut_mm']:.0f} mm of cuts, on {r['sticks']} sticks of 300 mm "
          f"= {r['packs_of_8']} packs of 8, plus 1 spare pack = {r['packs_to_buy']} packs ({r['sticks_spare_in_last_pack']} sticks left over before the spare).",
          f"Kerf {KERF} and {TRIM} end trim per stick (E). Stock size from the listing.", "",
          "| stick | cuts (rod: mm) | offcut mm |", "|---|---|---|"]
    md += [f"| {l['stick']} | " + ", ".join(f"{c['rod']}: {c['cut_mm']:.1f}" for c in l["cuts"]) + f" | {l['offcut_mm']:.1f} |" for l in r["layout"]]
    t = out["tube_6x4"]
    md += ["", f"6 x 4 tube: {t['count']} cuts, {t['total_cut_mm']:.0f} mm, from the tubes on hand: "
           + ", ".join(f"{c['rod']} {c['cut_mm']:.1f}" for c in t["cuts"])]
    open(os.path.join(ROOT, "duet/results/scout_cutlist.md"), "w").write("\n".join(md) + "\n")
    print(md[2])
    return out


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
