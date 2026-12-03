"""fill the page's "Fast battery swap and motor mounts" block of duet/viewer/content.json (2 Dec).

Swap: Spark, "I want also to have a quick way to connect and disconnect to switch new batteries the xt60 plug is fine just a way
for a new battery to swap in fast". Rows come from duet/<drone>/swap.json when the build has one.
Motor mounts (a recommendation, not built): wide steel washers under the bolt heads on the pod's underside and a thin G10 plate
under each motor, so the PCTG under the clamp does not creep and let the bolts loosen. Grams (E): steel 7.85 g/cm3, G10 1.85.
    Scout, EMAX ECO II 2004, 4 x M2 on 12 x 12 (dimensions.md M): M2 x 6 x 0.5 washer 0.10 g, 16 of them 1.6 g; G10 plate 19 x 19
    x 0.8 with a 6 mm bore and 4 holes 0.47 g, 4 of them 1.9 g. Head bearing area: M2 socket head 3.8 OD on a 2.4 hole 6.8 mm2,
    the washer 23.7 mm2: 3.5 x less pressure.
    Overseer, X2216 II, 4 x M3 at 16 and 19: M3 x 9 x 0.8 washer 0.35 g, 16 of them 5.6 g; G10 plate 30 x 30 x 1.0 with an 11 mm
    bore and 4 holes 1.44 g, 4 of them 5.8 g. M3 head 5.5 OD on 3.4: 14.6 mm2 against 54.5: 3.7 x less pressure.
"""
import json, os
P = "/home/user/nox/duet/viewer/content.json"
C = json.load(open(P))


def swap_rows():
    """the strap swap on each drone, from duet/results/<drone>_pack_mount.json (M grams, E time)"""
    rows = []
    for drone, name in (("scout", "Scout"), ("overseer", "Overseer")):
        f = f"/home/user/nox/duet/results/{drone}_pack_mount.json"
        if not os.path.exists(f):
            continue
        M = json.load(open(f))
        gr = M.get("grams") if isinstance(M.get("grams"), dict) else {}
        b = M.get("grams_before") or (gr.get("before") or {}).get("pack_hardware")
        a = M.get("grams_after") or (gr.get("after") or {}).get("pack_hardware")
        g = f"pack hardware {b:.1f} to {a:.1f} g" if b is not None and a is not None else ""
        st = M.get("strap")
        what = (st if isinstance(st, str) else f'one {st.get("width_mm", 20):.0f} mm strap, holds about {st.get("capacity_N", 0):.0f} N (E)'
                if isinstance(st, dict) else "")
        rows.append(dict(drone=name, grams=g, what=what))
    return rows


C["fixes"] = dict(
    lede=("Two things for the bench: a pack that comes off by hand on a velcro strap with the XT60 you already use, and motor mounts that stay tight "
          "on a printed pod."),
    items=[
        dict(title="Battery swap: a velcro strap, by hand", pic="swap",
             what=("The pack slides up from underneath between printed guides and a 20 mm velcro strap holds it; the strap stays "
                   "on the drone. To swap: unplug the XT60, peel the strap's tail and the pack drops into your hand; push the next "
                   "one up, wrap the strap, press it shut and plug in. About 20 s by hand (E). The box's swap arm cannot work a "
                   "strap, so the box no longer changes packs on its own."),
             rows=swap_rows(),
             note=("To buy: 20 mm hook-and-loop straps, one at least 371 mm long for the Scout (a 221 mm loop and 150 mm of overlap) and two 450 mm long for the Overseer. The cartridge and its "
                   "snap latch (about 5 s a swap) are gone.")),
        dict(title="Motor mounts that stay tight (a recommendation)", pic="mount",
             what=("A printed pod clamped between a motor and four bolt heads slowly creeps under the clamp, more so when the motor "
                   "runs warm, and the bolts loosen. A wide steel washer under each bolt head spreads its load about 3.5 times wider, "
                   "and a thin G10 plate under each motor spreads the motor's clamp and keeps its heat off the print. Not in the "
                   "build: both are a few grams of hardware to buy."),
             rows=[dict(drone="Scout", grams="3.5 g (washers 1.6, plates 1.9)", what="16 M2 x 6 x 0.5 washers; four 19 x 19 x 0.8 G10 plates"),
                   dict(drone="Overseer", grams="11.4 g (washers 5.6, plates 5.8)", what="16 M3 x 9 x 0.8 washers; four 30 x 30 x 1.0 G10 plates")],
             note=("Washers alone take most of the benefit for under half the grams. Hover cost: under 0.05 min on either drone (E).")),
    ],
)
json.dump(C, open(P, "w"), indent=1)
print("fixes block written; swap rows:", len(C["fixes"]["items"][0]["rows"]))
