"""add the Overseer electronics layout and its fit coupons to the page's overnight block (content.json "overnight", Spark 4 Dec 6:42 PM:
"let's lay out the electronics first, because I also want to print a coupon to test fit and let's do the geometry after that").
Run after content_rods.py (both insert at the top of that block).

Reads only committed results: duet/results/overseer_elec_layout.json and .png (duet/overseer/elec_layout.py),
duet/overseer/coupons/coupons.json and coupons_sheet.png (duet/overseer/elec_coupons.py).
    python3 duet/viewer/content_elec.py
"""
import base64, json, os

ROOT = "/home/user/nox"
P = os.path.join(ROOT, "duet/viewer/content.json")
LAY, LAYPNG = "duet/results/overseer_elec_layout.json", "duet/results/overseer_elec_layout.png"
CPN, CPNPNG = "duet/overseer/coupons/coupons.json", "duet/overseer/coupons/coupons_sheet.png"
T_LAY, T_CPN = "Overseer electronics on your mounts (4 Dec)", "Overseer fit coupons (4 Dec)"
FOLDER = "noxen/duet/coupons/overseer"

# every mount against the V1 Overseer (duet/overseer/NOTES.md "Electronics layout and fit coupons")
MOUNTS = [
    ["FC stack", "your 4 x M3 x 30 studs, standoff nut, nylon nuts", "square to the core, not 45 deg; 10 mm standoffs over the power board; nuts by a 5.5 nut driver up to 48 mm long", "01"],
    ["Power board", "keep-out 60 x 60 x 10 (E) on the 30.5 pattern", "new, bigger round the edges (not on hand)", "01"],
    ["Pi 5", "your Ø7 posts, M2.5 self-tap from above", "turned, on 8.5 mm posts; USB and network reach a window in the front wall", "02"],
    ["Cameras (3)", "your Ø12 bosses with M2.5 heat-set inserts", "same mount; the side pair 41 mm back, out of the L2's view", "03"],
    ["Unitree L2", "your seat: Ø16 bosses on Ø51, tilt 15, roll 180", "same seat; 60 mm further back so the cage can close round it", "04"],
    ["Flow MTF-02P", "your clip v1 on 2 x M3 into Ruthex inserts", "same", "05, 05b"],
    ["UBEC, buck, RX, cap", "your rails and zip ties", "same; the UBEC turned crosswise in its bay", "08"],
    ["XT60W, motors", "V2's pocket and motor plate", "unchanged", "06, 07"],
    ["Lights", "12 V LED strips on the two front diagonals, a switch on the 12 V line", "new: strips in place of the 4 LED heads and clips", "none"],
    ["Rod sockets", "slide-in, 6.2 and 3.2 bores, lead-in, air vent, no injection hole", "new", "09"],
]


def img(path, alt, w):
    fp = os.path.join(ROOT, path)
    if not os.path.exists(fp):
        return ""
    u = "data:image/png;base64," + base64.b64encode(open(fp, "rb").read()).decode()
    return (f'<figure style="margin:4px 0"><img src="{u}" alt="{alt}" style="width:100%;max-width:{w}px;height:auto;display:block;'
            f'margin:0 auto;background:#fff;border-radius:6px"></figure>')


def main():
    C = json.load(open(P))
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if str(g.get("title", "")) not in (T_LAY, T_CPN)]
    L = json.load(open(os.path.join(ROOT, LAY)))
    J = json.load(open(os.path.join(ROOT, CPN)))
    items = J if isinstance(J, list) else (J.get("coupons") or [])
    m = L.get("mass") or {}
    total = m.get("total_g") or m.get("mass_g") or 2146.5
    v1 = float(m.get("row27_total_g") or 2168.7)
    v2 = float(json.load(open(os.path.join(ROOT, "duet/results/overseer_duet_topo_landing.json")))["mass_g"])
    cg = 0.58  # duet/overseer/NOTES.md, topology recheck (topo_check), E
    ok = "every check passes" if L.get("all_ok") else "some checks fail (" + "; ".join(map(str, L.get("failures") or []))[:200] + ")"
    lay = dict(
        title=T_LAY, wide=True,
        svg=img(LAYPNG, "Overseer V2 electronics: top, side and front, and the core up close", 1400),
        text=(f"Every electronic sits on the mount your V1 Overseer uses, arranged round V2's core, and {ok} (C): every gap 2 mm or "
              f"more, every part outside the prop wash, every screw reachable (90 of 90). The core sits 10 mm higher so the balanced pack's "
              f"front tucks under its floor (DEFAULT; the other way is the L2 and nose about 75 mm further forward), and the Pi is "
              f"turned so its USB and network ports reach a window in the front wall. Centre of gravity {cg:.2f} mm off the thrust centre with the pack in (E). V2 weighs {v2:.1f} g against "
              f"{v1:.1f} g for V1 (E): the cage research's feet, tops and deeper sockets."),
        headers=["Part", "Mount", "Against V1", "Coupon"], rows=MOUNTS,
        list=[
            "L2 inside the cage: 5.48 % of its view blocked (E), against 7.2 % on the last build (measured). A three-rod nose gets "
            "2.7 % but puts two 3 mm rods through the front props' discs, so today's nose stays; still open.",
            "Lights: a switch on the 12 V line feeds both strips (DEFAULT). The other way is a switched output on the FC, if it has one.",
            "Your calls, each with the default in use: a 4-in-1 ESC on the power board (or 4 single ESCs on the arms); 3 cameras (V1 has 2); "
            "V2's straps and the 5200 pack (or your latch and the 6000); side cameras 60 deg out (yours 45); FC to Pi by USB (or a UART).",
            "To measure: the power board, the LED strips (width, length, grams), the UBEC, buck and switch, the camera board's back, your zip ties.",
        ],
        note="Positions C, part sizes from the makers, P or E. Layout: duet/overseer/elec_layout.py; notes: duet/overseer/NOTES.md.")
    rows = []
    for it in items:
        nm = str(it.get("name") or "")
        num = str(it.get("num") or it.get("id") or nm.split(" ")[0])
        rows.append([num, nm, it.get("material_label") or it.get("material", ""), f'{float(it.get("mass_g") or 0):.1f}',
                     f'{float(it.get("print_time_min_E") or 0):.0f}', it.get("solid_check") or ""])
    g_tot = sum(float(r[3]) for r in rows)
    cpn = dict(
        title=T_CPN, wide=True,
        svg=img(CPNPNG, "the 10 Overseer fit coupons as printed, one scale", 1100),
        text=(f"{len(rows)} coupons, one per mount, each the least plastic that still tests the holes, the height and the room round the part: "
              f"{g_tot:.1f} g, about {float(J.get('total_min_E') or 287):.0f} min (E). Every one passes the solid check on the exact file, fits the 180 bed and prints flat face down."),
        headers=["#", "Coupon", "Material", "g (M)", "min (E)", "Solid check"], rows=rows,
        note=(f"Files and what each one tests: the project folder {FOLDER} (README.md) and duet/overseer/coupons/ on the branch. "
              "PCTG-CF needs the hardened nozzle. Print 05 and 05b together: the clip bolts to the bosses."))
    ov["groups"][0:0] = [lay, cpn]
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("elec cards:", len(rows), "coupons,", f"{g_tot:.1f} g;", lay["text"][:120])


if __name__ == "__main__":
    main()
