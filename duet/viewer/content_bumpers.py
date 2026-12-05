"""add the V2 bumpers (Scout S2, Overseer OS1, 4 Dec: the cage research pick, Spark 4 Dec 03:47Z "okay lets use those designs for the
new v2 for both drones, keep in mind we need to stay as conpact and lightweight as possible still") to the page: their own band
near the top (build.py BUMP), cards in content.json "overnight" whose titles start with "V2 bumpers".

Reads only committed results: duet/bumpers/print_v2/results.json and its pictures (duet/bumpers/v2build.py). Builds one sheet of
every print file per drone (pics/sheet_<drone>.png, each part's picture cropped, two to a row).
    python3 duet/viewer/content_bumpers.py
"""
import base64, json, os, sys
from PIL import Image, ImageChops

ROOT = sys.argv[1] if len(sys.argv) > 1 else "/home/user/nox"
P = os.path.join(ROOT, "duet/viewer/content.json")
D = "duet/bumpers/print_v2"
PICS = os.path.join(ROOT, D, "pics")
PRE = "V2 bumpers"
FOLDER = "noxen/duet/bumpers_v2"
SC_TODAY = 36.9          # g: today's Scout dome set, fitted (v2 study, E)
SC_SET = SC_PLAIN = 0.0
NAME = {"scout": "Scout", "overseer": "Overseer"}
PRINT = {"scout": ["scout_foot_tpu", "scout_top_tpu", "scout_seat_coupon_pctg", "scout_pull_puck_tpu", "scout_foot_alt_tpu", "scout_foot_foam_alt"],
         "overseer": ["overseer_foot_tpu", "overseer_top_tpu", "overseer_plate_pctg", "overseer_seat_coupon_pctg", "overseer_pull_puck_tpu",
                      "overseer_foot_alt_tpu", "overseer_foot_foam_alt"]}


def crop(path, pad=14):
    im = Image.open(path).convert("RGB")
    bg = Image.new("RGB", im.size, (255, 255, 255))
    bb = ImageChops.difference(im, bg).getbbox()
    if not bb:
        return im
    x0, y0, x1, y1 = bb
    return im.crop((max(0, x0 - pad), max(0, y0 - pad), min(im.width, x1 + pad), min(im.height, y1 + pad)))


def sheet(drone, w=760, cols=2, gap=16):
    ims = [crop(os.path.join(PICS, f + ".png")) for f in PRINT[drone]]
    ims = [im.resize((w, round(im.height * w / im.width)), Image.LANCZOS) for im in ims]
    rows = [ims[i:i + cols] for i in range(0, len(ims), cols)]
    H = sum(max(im.height for im in r) for r in rows) + gap * (len(rows) + 1)
    S = Image.new("RGB", (cols * w + gap * (cols + 1), H), (255, 255, 255))
    y = gap
    for r in rows:
        for j, im in enumerate(r):
            S.paste(im, (gap + j * (w + gap), y))
        y += max(im.height for im in r) + gap
    out = os.path.join(PICS, f"sheet_{drone}.png")
    S.save(out, optimize=True)
    return os.path.relpath(out, ROOT)


def img(path, alt, w):
    fp = os.path.join(ROOT, path)
    if not os.path.exists(fp):
        return ""
    u = "data:image/png;base64," + base64.b64encode(open(fp, "rb").read()).decode()
    return (f'<figure style="margin:4px 0"><img src="{u}" alt="{alt}" style="width:100%;max-width:{w}px;height:auto;display:block;'
            f'margin:0 auto;background:#fff;border-radius:6px"></figure>')


def drop(L):
    d = L.get("drops") or {}
    whole = [h for h in sorted(d, key=float) if not d[h].get("broken")]
    br = [h for h in sorted(d, key=float) if d[h].get("broken")]
    return (f"{float(whole[-1]):.1f} m whole" if whole else "") + (", breaks at " + f"{float(br[0]):.1f} m" if br else "")


def os_v2():
    L = json.load(open(os.path.join(ROOT, "duet/results/overseer_duet_topo_landing.json")))["summary"]
    K = json.load(open(os.path.join(ROOT, "duet/results/overseer_os1_crash.json")))
    return (f"On the Overseer V2 frame as built now (one landing model for both drones, landing.py): lands {L['worst_cm']:.1f} cm "
            f"worst, one foot first at 30 deg (the core socket on the B1 tie), flat {L['flat_cm']:.0f} cm, 20 deg tilt "
            f"{L['tilt20_min_cm']:.0f} cm; crash worst {K['worst_cm']:.1f} cm nose on (F). V1 lands 35.4 cm (the pack strap).")


def main():
    C = json.load(open(P))
    OS_V2 = os_v2()
    R = json.load(open(os.path.join(ROOT, D, "results.json")))["drones"]
    global SC_SET, SC_PLAIN
    gs = R["scout"]["grams"]                                         # 8 feet and 4 tops, fitted (E)
    SC_SET, SC_PLAIN = 8 * gs["B"] + 4 * gs["T"], 8 * gs["plain"] + 4 * gs["T_plain"]
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if not str(g.get("title", "")).startswith(PRE)]
    cards = []
    for dr in ("scout", "overseer"):
        x, n = R[dr], NAME[dr]
        g, pr, L, K = x["grams"], x["proud"], x["land"], x["crash"]
        lab = x.get("labels") or {}                  # the shape and infill study (4 Dec) relabels a foot it changed
        rows = [
            ["Today's dome", "sunk gyroid dome, slotted, M2 screw", "", "", f'{L["S0"]["worst"]:.0f}', f'{L["S0"]["flat"]:.0f}',
             f'{L["S0"]["tilt"]:.0f}', drop(L["S0"])],
            ["Foot (8)", lab.get("B") or ("hex-core dome R32 H12" if dr == "scout" else "dual-rate hex column r14 H21"), f'{g["B"]:.2f}', f'{pr["B"]:.1f}',
             f'{L["B"]["worst"]:.0f}', f'{L["B"]["flat"]:.0f}', f'{L["B"]["tilt"]:.0f}', drop(L["B"])],
            ["Foot, other way", lab.get("B_alt") or ("hex column r14 H11" if dr == "scout" else "one-rate hex column r13 H23"), f'{g["B_alt"]:.2f}',
             f'{pr["B_alt"]:.1f}', f'{L["B_alt"]["worst"]:.0f}', f'{L["B_alt"]["flat"]:.0f}', f'{L["B_alt"]["tilt"]:.0f}', drop(L["B_alt"])],
            ["Plain dome", "gyroid dome, the plainest tried", f'{g["plain"]:.2f}', f'{pr["plain"]:.1f}', f'{L["plain"]["worst"]:.0f}',
             f'{L["plain"]["flat"]:.0f}', f'{L["plain"]["tilt"]:.0f}', drop(L["plain"])],
        ]
        rel = x["release_N_E"]["tau 4 MPa"]
        top = (f'Top ({4 if dr == "scout" else 8}): hex column, {g["T"]:.2f} g, {pr["T"]:.0f} mm proud; crash worst {K["T"]["worst_cm"]:.0f} cm against '
               f'{K["S0"]["worst_cm"]:.0f} today, top {K["T"]["top_cm"]:.0f} against {K["S0"]["top_cm"]:.0f} (F). The plain dome top '
               + ("fails the top case." if dr == "scout" else "fails the nose crash."))
        hold = (f"Held by one M3 into a heat-set insert, a washer and a solid TPU shelf: lets go at about {rel:.0f} N (E), against about "
                "50 to 120 N for today's M2." if dr == "scout" else
                f"Held by a PCTG plate printed into the foot (a pause at 6.6 mm) and two M3: lets go at about {rel:.0f} N (E), against "
                "about 50 to 120 N for today's M2.")
        sh = sheet(dr)
        cards.append(dict(
            title=f"{PRE}: {n} (4 Dec)", wide=True,
            svg=img(sh, f"every {n} bumper print file: as printed, side, from below, cut through", 1560)
                + img(f"{D}/pics/{dr}_foot_section.png", f"{n} foot on its node face, cut through", 1100)
                + img(f"{D}/pics/{dr}_landing.png", f"{n} hard landings, each foot", 1100),
            text=(f"One full foot under every bottom node and a top bumper on every top corner, each on a raised node face off the "
                  f"socket collars, so the landing load goes into the node, not the collars. {hold} {top}"),
            headers=["", "Form", "g fitted (E)", "mm proud (C)", "Worst cm (F)", "Flat cm", "Tilt cm", "Drops"], rows=rows,
            note=(f"Landing cm: the height each case survives, frame model with the 1.5x landing sockets (F); worst is over flat, eight "
                  f"20 deg tilts and one foot first. Files: {D}/{dr}/ on the branch and the project folder {FOLDER}/{dr}."
                  + (" " + x["land_note"] if x.get("land_note") else ""))))
    cards.append(dict(
        title=f"{PRE}: why these shapes and what they cost", wide=True,
        svg=img(f"{D}/pics/shape_study.png", "every bumper shape tried, cut through, with its grams and landing heights", 1500),
        list=[
            "Shape before density: a hex core printed upright crushes at one flat force over its whole stroke, so it takes the most "
            "energy per gram under the force that cracks a joint. That beat every plain gyroid dome on both drones.",
            f"Scout set {SC_SET:.1f} g against {SC_PLAIN:.1f} g for the plainest domes that meet the targets; Overseer {96.2:.1f} g with 8 tops "
            f"against {102.6:.1f} g for plain domes that still miss them (E). Tops on all 8 Overseer top nodes is the DEFAULT; 4 tops "
            f"would be {73.3:.1f} g, about 23 g lighter, and crash the same worst case (45.9 cm, F) but take side hits worse.",
            f"Bumpers against today's domes: Scout +{SC_SET - SC_TODAY:.1f} g, Overseer +52 g with 8 tops (+29 with 4) (E). Most of it "
            "is the stronger hold: M3 screws, washers and the Overseer plates; on the Scout 3.5 g is the 4 Dec foot (a column, "
            "0.44 g more a foot, for a higher worst landing).",
            "Two numbers below today: Overseer tilt 58 against 60 cm, still above the drone's worst case; Overseer top 99 against "
            "107 cm, not the governing case.",
            OS_V2,
            "Foaming TPU: the same file comes out about 3 % lighter but lands worse in the model (E). Print the drop coupon first; "
            "swap only if it beats the TPU 95A foot.",
        ]))
    cards.append(dict(
        title=f"{PRE}: coupons first", wide=True,
        list=[
            "Pull: the seat block with its insert, a puck and the real screw. Scout lets go at about 362 N (a luggage scale); Overseer "
            "about 796 N (a 2 to 1 lever). Pass: the puck lets go and the insert stays in the block.",
            "Drop: the same block on concrete, the foot screwed on, a 1 kg striker dropped from 5 to 30 cm, clay over the screw head "
            "to read the crush. The expected crush for each height is in the README.",
            "TPU 95A: dry 70 C 8 h, 0.2 mm, 1 wall, honeycomb infill at each part's density, the solid modifier at 100 %, crown up as "
            "saved, no supports. Overseer feet and tops: a pause at the 6.6 mm layer to drop the plate in.",
            "The sets fit the new node faces. The Overseer V2 frame carries them now; the table's numbers are the shape study on the "
            "branch frame, and the V2 numbers are in the line above.",
        ],
        note=f"Settings, coupons and the slicing prompt: {D}/README.md. Every print file passes the solid check (20 of 20, modifiers included), and the 4 Dec drop coupons in {D}/coupons_v3 (9 of 9)."))
    ov["groups"][0:0] = cards
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("bumper cards:", len(cards), [c["title"] for c in cards])


if __name__ == "__main__":
    main()
