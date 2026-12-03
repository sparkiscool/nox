"""fill the page's "Carbon tubes" block of duet/viewer/content.json (2 Dec).

Spark: "Also rod wise isn't limited to what we have now find the best carbon rods to use."
Picks and products from duet/research/carbon_tubes.json (sellers' pages, read 2 Dec). Metres of carbon per drone from each
drone's assembly (the "N mm" in each carbon part's note); grams at today's section = metres x today's g/m, grams now = the
assembly's own carbon masses. Cost = metres + 10 % waste, rounded up to whole sticks (E).
"""
import json, math, re

ROOT = "/home/user/nox/duet"
P = f"{ROOT}/viewer/content.json"
C = json.load(open(P))
R = json.load(open(f"{ROOT}/research/carbon_tubes.json"))
PK, RU = R["picks"], R["runner_up"]


def carbon(drone, only=None):
    A = json.load(open(f"{ROOT}/{drone}/{drone}_duet.assembly.json"))
    mm = g = 0.0
    for p in A["parts"]:
        if p.get("material") != "carbon" or "head boom" in p["name"]:     # the Scout's 6 x 4 camera boom stays a 6 x 4 tube
            continue
        if only and only not in p["name"]:                                  # the Overseer: only its 6 x 4 tubes take the pick
            continue
        m = re.search(r"([\d.]+)\s*mm", p.get("note") or "")
        if m:
            mm += float(m.group(1))
        g += float(p.get("mass_g") or 0)
    return mm / 1000.0, g


def sticks(metres, t):
    n = math.ceil(metres * 1.1 / (t["length_mm"] / 1000.0))
    return n, n * t["price_usd"]


def item(drone, name, today, L, kind, only=None):
    pk, ru = PK[drone], RU[drone]
    m, g_now = carbon(drone, only)
    g_today = m * today["g_per_m"]
    n, cost = sticks(m, pk)
    nr, costr = sticks(m, ru)
    pick_label = f'{pk["od"]:.2f} x {pk["id"]:.2f} {kind}'
    rows = [
        dict(name="Today", size=today["size"], gpm=f'{today["g_per_m"]:.1f}', buckle=f'{today["buckle"]:.0f} N at {L} mm',
             price="on hand", note=today["note"]),
        dict(name=f'Pick: {pk["seller"]}', size=f'{pk["od"]:.2f} x {pk["id"]:.2f}', gpm=f'{pk["g_per_m"]:.1f}',
             buckle=f'{pk["buckle_%d_N" % L]:.0f} N', price=f'${pk["price_per_m"]:.2f}/m, about ${cost:.0f} for {n} sticks',
             note=pk["construction"]),
        dict(name=f'Runner-up: {ru["seller"]}', size=f'{ru["od"]:.2f} x {ru["id"]:.2f}', gpm=f'{ru["g_per_m"]:.1f}',
             buckle=f'{ru["buckle_%d_N" % L]:.0f} N', price=f'${ru["price_per_m"]:.2f}/m, about ${costr:.0f} for {nr} sticks',
             note=ru["construction"]),
    ]
    saved = g_today - g_now
    what = (f'{m:.1f} m of carbon in the Duet {name}. In today\'s {today["short"]} it weighs {g_today:.0f} g; in the pick it weighs '
            f'{g_now:.0f} g, so the tube saves {saved:.0f} g of carbon and buckles no sooner (E). Sockets are bored to the tube\'s OD + 0.2.')
    pair = dict(drone=name, L=L,
                today=dict(label=today["short"], od=today["od"], id=today["id"], g_per_m=today["g_per_m"], buckle=today["buckle"]),
                pick=dict(label=pick_label, od=pk["od"], id=pk["id"], g_per_m=pk["g_per_m"], buckle=pk["buckle_%d_N" % L]))
    return dict(title=f'{name}: {pick_label}, {pk["vs_today_pct_lighter"]} % lighter per metre', pair=pair, what=what,
                rows=rows, note=pk.get("risk", ""), saved=round(saved, 1), metres=round(m, 2), cost=round(cost))


scout = item("scout", "Scout", dict(size="3.0 solid", short="3.0 solid rod", od=3.0, id=0.0, g_per_m=11.4, buckle=491,
                                    note="pultruded solid rod"), 100, "tube")
scout["note"] = ("Thin pultruded wall with no hoop fibres, so it can split if a socket squeezes it: bond one into a printed node "
                 "and hit it before buying for the whole cage. The runner-up's 4 mm tube is the safe fallback for the longest members.")
over = item("overseer", "Overseer", dict(size="6 x 4", short="6 x 4 tube", od=6.0, id=4.0, g_per_m=24.3, buckle=1008,
                                         note="roll-wrapped tube"), 200, "tube", only="6 x 4")
# both picks were built into the Overseer and measured (duet/overseer/weight_ladder.json, the two carbon rows): neither kept
LD = {x["step"].split(":")[0]: x for x in json.load(open(f"{ROOT}/overseer/weight_ladder.json")) if x["step"].startswith("carbon")}
base = [x for x in json.load(open(f"{ROOT}/overseer/weight_ladder.json")) if x["step"].startswith("socket walls")][-1]
rw, dp = LD["carbon pick"], LD["carbon runner-up"]
over["title"] = "Overseer: keep the 6 x 4 (both picks built in and measured)"
over["what"] = (f'The Overseer\'s cage is now 3 mm rods, so only {over["metres"]:.1f} m of 6 x 4 tube is left (arms, ties, carrier, head '
                f'links). Built into the drone, the pick saves only {-rw["dg"]:.0f} g net (the bigger bores add printed grams) and drops '
                f'the L2 mount from {base["l2_mode"]:.0f} to {rw["l2_mode"]:.0f} Hz; the runner-up saves {-dp["dg"]:.0f} g and drops it '
                f'to {dp["l2_mode"]:.0f} Hz. Neither is worth it.')
over["saved"] = round(-rw["dg"], 1)
over["note"] = ("The Scout's 3.17 x 1.83 pick would also fit the Overseer's 11.7 m of 3 mm cage rods, about 36 g lighter (E, not "
                "built). The same bonded-node coupon test comes first.")
SRC = [
    dict(id="ctube_ec", title="Easy Composites, Carbon fibre tubes explained (pultruded vs roll-wrapped, bend and crush tests)",
         url="https://www.easycomposites.co.uk/learning/carbon-fibre-tubes-explained"),
    dict(id="ctube_nitpro", title="Nitpro Composites, Is pultruded or roll-wrapped carbon fiber better for your application",
         url="https://www.nitprocomposites.com/blog/is-pultruded-or-roll-wrapped-carbon-fiber-better-for-your-application"),
    dict(id="ctube_rw", title="Rock West Composites 45099, 0.250 in ID roll-wrapped tube (plies, modulus, weight)",
         url="https://www.rockwestcomposites.com/45099"),
    dict(id="ctube_dp", title="DragonPlate pultruded carbon tube 0.125 OD x 0.072 ID x 48 in",
         url="https://dragonplate.com/dragonplate-carbon-tube-125od-x-072id-x-48"),
]
have = {x.get("id") for x in C.get("sources") or []}
C.setdefault("sources", []).extend(x for x in SRC if x["id"] not in have)
C["carbon"] = dict(
    lede=("A thin tube beats a solid rod on stiffness per gram, because a rod's middle carries almost nothing in buckling. "
          "These are the lightest tubes sold in the US that buckle no sooner than what each cage uses today (buying is your call)."),
    items=[scout, over],
)
json.dump(C, open(P, "w"), indent=1)
print(json.dumps({k: {x: v[x] for x in ("saved", "metres", "cost")} for k, v in (("scout", scout), ("overseer", over))}))
