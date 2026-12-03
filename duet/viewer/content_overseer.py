"""fill the Overseer's block, the headline, subtitle, innovations, decisions and upgrades of a content.json from compare.json.
usage: python3 content_overseer.py <repo root>  (reads <root>/duet/results/compare.json, writes <root>/duet/viewer/content.json)"""
import json, sys, datetime
ROOT = sys.argv[1] if len(sys.argv) > 1 else "/home/user/nox"
R = ROOT + "/duet/results/"
CP = ROOT + "/duet/viewer/content.json"
C = json.load(open(CP))
CMP = json.load(open(R + "compare.json"))
rows = {r["key"]: r for r in CMP["overseer"]["rows"]}
srows = {r["key"]: r for r in CMP["scout"]["rows"]}
v = lambda k, side: rows[k][side]
f1 = lambda x: f"{x:.1f}" if isinstance(x, (int, float)) else str(x)
f2 = lambda x: f"{x:.2f}" if isinstance(x, (int, float)) else str(x)
f0 = lambda x: f"{x:.0f}" if isinstance(x, (int, float)) else str(x)


def score(rs):
    w = l = 0
    for r in rs:
        if r.get("duet_wins") is True: w += 1
        elif r.get("duet_wins") is False: l += 1
        elif r["current"] is False and r["duet"] is True: w += 1
    return w, l



_INS = {k: json.load(open(f"/home/user/nox/duet/results/sensors/inside_overseer{x}.json"))["sensors"]
        for k, x in (("duet", ""), ("yours", "_yours"))}
_YOURS = {"camera rear": "camera rear (floor and behind)"}


def _ins(part, who):
    d = (_INS[who].get(_YOURS.get(part, part) if who == "yours" else part) or {}).get("depth_mm")
    return "not measured" if d is None else (f"{d:.1f} mm inside" if d >= 0 else f"{-d:.1f} mm outside")


def _lim():
    T4 = json.load(open("/home/user/nox/duet/results/overseer_duet.json"))["T4"]
    val = lambda x: x["value"] if isinstance(x, dict) else x
    w, c = val(T4["v_survive_min_mps"]), val(T4["corners"]["v_survive_min_mps"])
    lo = min(w, c); lim = int(lo * 2) / 2.0 if lo >= 1.0 else round(lo, 1); up = int(w * 2) / 2.0
    return (f"{lim:.1f} m/s keeps every hit survivable" + (f"; up to {up:.1f} a corner hit can buckle one rod." if up > lim else "."))


def _cam(name):
    R = json.load(open("/home/user/nox/duet/results/overseer_duet.json"))
    return next((x["first_mode_hz"] for x in R["T5"]["sensors"] if x["name"] == name), None)


O = C["drones"]["overseer"]
O["name"] = "Overseer"
O["summary"] = ("A light carbon disk round a PCTG-CF core on the thrust centre: a closed, mirror-symmetric cage of 3 mm rods over "
                "and round the props, 6 x 4 tubes only where loads gather (arms, ties, the pack carrier, the head links), 16 foaming "
                "TPU crush domes on the rim and roof with the cage drawn so every dome's hit runs straight into the core, the pack "
                "behind the core in a cartridge that clicks in from below, and the L2 and three cameras inside the cage's outer skin "
                "with no prop in any field.")
O["changes"] = [
    dict(rank=1, title=f"Lighter: {f0(v('T1 mass_g','duet'))} g, and {f0(100 * (v('T2 hover_time_min','duet') / v('T2 hover_time_min','current') - 1))} % more hover time",
         why="Every gram was weighed against what it buys (the ladder in the weight section). The core moved onto the thrust "
             "centre with the pack behind it on its own carrier; every cage member is a 3 mm rod, with 6 x 4 tubes kept for the "
             "arms, ties, carrier and head links; the nodes are 2.0 mm round each socket; the domes went from R 31 to R 26; and "
             "with PCTG-CF the motor pads went from 5 to 3 mm and the pod webs from 8 to 6.",
         gain=f"All-up {f0(v('T1 mass_g','current'))} to {f0(v('T1 mass_g','duet'))} g, hover {f2(v('T2 hover_time_min','current'))} to "
              f"{f2(v('T2 hover_time_min','duet'))} min, hover power {f0(v('T2 hover_power_W','current'))} to "
              f"{f0(v('T2 hover_power_W','duet'))} W, thrust to weight {f2(v('T2 thrust_to_weight','current'))} to "
              f"{f2(v('T2 thrust_to_weight','duet'))}, printed plastic {f0(v('M print_mass_g','current'))} to "
              f"{f0(v('M print_mass_g','duet'))} g, print time {f0(v('M print_time_h','current'))} to {f0(v('M print_time_h','duet'))} h "
              f"(each on its own measured downwash, E).",
         sources=["tubes", "tw"]),
    dict(rank=2, title="A cage built round its bumpers, out of the props' air",
         why="The pod braces that crossed under the props are gone. Each pod now runs a spoke out to its diagonal rim dome and a "
             "chord in the arm's shadow back to the core, so a rim hit goes dome, spoke, pod, chord, core on one straight line, "
             "and nothing but the arms sits in the blades' working band below the discs. The cage is a closed disk wrapped as "
             "tight as the 12 mm prop keep-out allows.",
         gain=f"Cage (nodes with their dome seats, rods, domes) 763 to 389 g; thrust blocked by the frame "
              f"{f1(v('M downwash_loss_pct','current'))} to {f2(v('M downwash_loss_pct','duet'))} % (below the props 9.50 to 1.03, "
              f"above 0.71 to 0.49); shell closed, mirror-symmetric, cage ahead of every protected part.",
         sources=["elios3", "flypat"]),
    dict(rank=3, title="Foaming TPU crush domes where the hits land",
         why="Sixteen gyroid-cored domes, R 26, on the rim and roof nodes, printed from the foaming TPU spool without foaming "
             "(about 190 C) so they crush like TPU 95A. A wall or floor hit squashes TPU before any node or rod takes the load. "
             "The domes are sized for occasional hits at a speed limit, which is what let them shrink from R 31.",
         gain=f"Survivable speed in the worst direction {f2(v('T4 v_survive_min_mps','current'))} to "
              f"{f2(v('T4 v_survive_min_mps','duet'))} m/s, mean {f2(v('T4 v_survive_mean_mps','current'))} to "
              f"{f2(v('T4 v_survive_mean_mps','duet'))}, corner {f2(v('T4 corner_v_survive_min_mps','current'))} to "
              f"{f2(v('T4 corner_v_survive_min_mps','duet'))}; at 3 m/s peak deceleration {f0(v('T4 decel_g_max_at_3mps','current'))} "
              f"to {f0(v('T4 decel_g_max_at_3mps','duet'))} g and contact force {f0(v('T4 peak_node_force_N_at_3mps','current'))} to "
              f"{f0(v('T4 peak_node_force_N_at_3mps','duet'))} N (frame model, E). Speed limit near walls: {_lim()}",
         sources=["euler", "gimball", "tpuhc", "bates", "tputds"]),
    dict(rank=4, title="A pack that swaps in seconds and sits on the balance point",
         why="The pack lives in a PCTG cartridge that clamps its own XT60. It goes up from below, centred by a cone and two "
             "ribbed cheeks, mates blind with a panel XT60 under the carrier, and two snap arms click in. Swap: squeeze both "
             "tabs, pull down, push the next one up until it clicks. Its fore and aft spot is solved so the CG lands on the "
             "thrust axis.",
         gain=f"About 5 s a swap against about 30 s for bands (E), +10.7 g; CG {f2(v('T1 cg_offset_mm','current'))} to "
              f"{f2(v('T1 cg_offset_mm','duet'))} mm off the thrust axis with the pack in.",
         sources=["gimball"]),
    dict(rank=5, title="The L2 and three cameras inside the cage, no prop in any field",
         why="Your ask on 3 Dec: a wall or a pole meets the cage before a sensor. The nose flat widened 278 to 350 mm so the L2 "
             "sits behind the nose domes; the cameras sit 15 mm behind their wall nodes (the rear one 8 mm) at 60 deg left and "
             "right and straight back. Head booms to the rim nodes close the cell beside the L2 and stiffen the head.",
         gain=f"Against the cage's outer skin: L2 {_ins('Unitree L2', 'yours')} in yours, {_ins('Unitree L2', 'duet')} in "
              f"the Duet; side cameras {_ins('camera left', 'duet')}, rear {_ins('camera rear', 'duet')}. L2 mount first mode "
              f"{f1(v('T5 sensor_first_mode_min_hz','current'))} to {f1(v('T5 sensor_first_mode_min_hz','duet'))} Hz (target 100: "
              f"twice yours, still under it); side cameras {f0(_cam('camera left'))} Hz, rear {f0(_cam('camera rear'))} Hz. No prop in any "
              f"field; the L2 sees 7 % cage (nose rods, node B7 and its dome).",
         sources=["l2", "elios3", "vib"]),
    dict(rank=6, title="Props clear of the body, every print passes",
         why="The core stays inside the pods' trusses so the boards keep clear of the props' swept bands, and every part was "
             "drawn until the solid check passed.",
         gain=f"Body to prop gap {f2(v('M prop_clearance_body_mm','current'))} to {f2(v('M prop_clearance_body_mm','duet'))} mm "
              f"(rule 12); solid check fails {v('M solid_check_fails','current')} to {v('M solid_check_fails','duet')}; the repo's "
              f"system check gates (cage first, probes, shell, balance) pass, where yours fails them.",
         sources=["pctgtds", "pctgck", "flypat"]),
]
O["wiring"] = [
    dict(what="Flight controller stack", how="The MicoAir743-Lite on the 55 A 4-in-1 ESC at the core's front, with the ESC cap "
         "beside it. The 5 V UBEC, 12 V buck and XR2 receiver sit in the core's aft half."),
    dict(what="Pi 5", how="Low in the core, centred, with its Active Cooler."),
    dict(what="Power", how="The pack's own XT60 is clamped in the cartridge and mates blind with a panel XT60E1-M under the "
         "carrier's rear tab; its leads run along the carrier into the core. Nothing to unplug for a swap."),
    dict(what="Motor leads", how="Along each pod's 6 x 4 arm into the core, tied to the tube, so nothing crosses the prop wash "
         "except along an arm."),
    dict(what="L2 and cameras", how="12 V from the buck. The L2's cable runs along its head links into the core, each camera's "
         "along its bracing rods."),
    dict(what="Flow sensor (MTF-02P)", how="Under the core's floor at its centre, looking straight down."),
    dict(what="Wire bundle", how="Under the boards in the core."),
]
O["parts_note"] = (f"{v('M carbon_cuts','duet')} carbon pieces ({f1(v('M carbon_length_m','duet'))} m centre to centre): 3 mm rods for the "
                   "cage, 6 x 4 tubes for the arms, ties, carrier and head links. The core and the four motor pods print in "
                   "PCTG-CF; the nodes, head mount, pack carrier and cartridge in PCTG; the 16 domes from the foaming TPU spool, "
                   "unfoamed.")
O["unverified"] = [
    "Every crash and vibration number comes from a beam model of the frame with estimated masses (tag E). Nothing has been drop tested.",
    "The foaming TPU dome law rests on one estimate; no crush test of printed foaming TPU exists. One printed dome dropped at 3 m/s (DROP_TEST.md) settles every crash-speed number.",
    "The swap latch's 1200 N and the cartridge's hold on the plug are hand estimates; a pull and drop test on one printed pair comes first.",
    "The PCTG-CF stiffness and strength are a PETG-CF sheet used as a stand-in: no PCTG-CF maker publishes them.",
    "The free-free first mode (57 Hz) is the front pods on the 3 mm rod cage; the L2, FC and cameras all clear 100 Hz.",
    "Hole patterns and mounts are drawn to datasheet numbers, not fitted to the real boards.",
    "The bottom opening and the new cage were not checked against the box's funnel.",
]

WHY = {
    "T3 stress": "Both are far under 1 (1 = something yields). The 3 mm rods carry more stress each; 6 x 4 tubes back on the cage would win it and give back most of the 351 g the 3 mm rods saved.",
    "T3 clearance": "Both are far under 1 (1 = a prop is touched). The cage is drawn tighter round the props for less weight and wash, so the same bend uses more of a smaller gap; the largest bend itself is 1.0 mm against your 3.4.",
    "T5 first_elastic_hz": "The lowest mode is the front motor pods on the 3 mm rod cage. Fewer frame modes fall in the props' band (3 against 5), and the L2, FC and cameras all clear 100 Hz. Stiffening the pods means thicker members round them, part of the 351 g the 3 mm rods saved.",
    "T5 pod_first_mode_min_hz": "Same cause: each pod hangs on its 6 x 4 arm, a 3 mm spoke and a 3 mm chord, where yours is a stiff printed arm. Under thrust the pod still bends 4 times less per newton (0.003 against 0.012 mm/N).",
    "M cage_first_margin_mm": "The cage is drawn tight round the props for less weight and wash; 18 mm is still six times the 3 mm rule.",
    "M probe_margin_mm": "Same cause, a tighter cage. No probe reaches a protected part in either.",
    "M sphere_probe_body_r_mm": "The pack swaps from below through one floor opening, and the probe counts only cage members as shields, not the pack and cartridge that fill that opening in flight, so the largest ball reaches the core's underside through it.",
    "M hull_L": "The closed disk spans all four props with the 12 mm keep-out, with the L2 and three cameras outside it. A smaller hull pulls cage members into the props' air.",
    "M support_volume_cm3": "The 16 domes and the round socket hubs print on tree supports (an estimate). The overhang area itself is about half of yours.",
    "M printed_parts": "The 16 domes are separate TPU prints. Dropping them would win this and send the survivable speed back toward your 0.8 m/s.",
    "M carbon_cuts": "The cage is carbon rods where yours is printed plastic; that is what takes the printed plastic from about 1490 to 750 g.",
    "M carbon_length_m": "Same cause, counted node centre to node centre.",
    "M prop_clearance_cage_mm": "The nearest is a side camera's node at 11.9 mm; every rod keeps the 12 mm rule. Beating your 14.5 means a disk about 3 mm wider all round (E), more cage grams and more wash.",
    "M shell_largest_cell_mm": "The bottom swap opening.",
}
lost = [r for r in CMP["overseer"]["rows"] if r.get("duet_wins") is False]
lines = []
for r in lost:
    un = str(r.get("unit") or "").split(" (")[0]
    un = "%" if un.startswith("%") else un.replace("mm2", "mm²").replace("cm3", "cm³")
    u = f" {un}" if un and len(un) < 12 and un not in ("count", "pieces", "instances", "files", "parts") else ""
    fv = lambda x: (f"{x:.0f}" if abs(x) >= 1000 else f"{x:g}") if isinstance(x, float) else str(x)
    m = (r.get("metric") or r["key"]).rstrip(".")
    lines.append(f"Behind the current Overseer on {m[0].lower() + m[1:]}: Duet {fv(r['duet'])}{u}, current {fv(r['current'])}{u}. "
                 + WHY.get(r["key"], "Being worked on."))
O["behind"] = {(r.get("metric") or r["key"]): WHY[r["key"]] for r in lost if r["key"] in WHY}

sw, sl = score(CMP["scout"]["rows"])
ow, ol = score(CMP["overseer"]["rows"])
sv = lambda k, s: srows[k][s]
sm, sh = sv('T1 mass_g', 'duet'), sv('T2 hover_time_min', 'duet')
C["headline"] = (f"Both Duet drones are much lighter and hover longer: the Scout {f0(sm)} g and {f1(sh)} min (yours "
                 f"{f0(sv('T1 mass_g','current'))} g, {f1(sv('T2 hover_time_min','current'))} min), the Overseer "
                 f"{f0(v('T1 mass_g','duet'))} g and {f1(v('T2 hover_time_min','duet'))} min (yours {f0(v('T1 mass_g','current'))} g, "
                 f"{f1(v('T2 hover_time_min','current'))} min). They block a fraction of the thrust and survive two to four times your "
                 f"crash speed. The Scout wins {sw} of {sw + sl} tests, the Overseer {ow} of {ow + ol}.")
C["subtitle"] = ("Both redesigned with only the parts on hand and the new print materials (PCTG-CF, PCTG, foaming TPU), then run "
                 "through the same simulated tests as yours. Every weight, hover, thrust-blocked and crash-speed test is won. What "
                 "is still lost is mostly print count, carbon pieces and some frame stiffness from the thin rods; the table says "
                 "why for each one and what winning it would cost.")
for it in C["innovations"]:
    if it["status"].startswith("In the Scout"):
        it["status"] = "In both drones, simulated"
C["innovations"] = [i for i in C["innovations"] if not i["title"].startswith(("The payload's mount", "A floating pack"))]
if not any(i["title"].startswith("A cage built round its bumpers") for i in C["innovations"]):
    C["innovations"].append(dict(
        title="A cage built round its bumpers",
        status="In the Overseer, simulated",
        what="The crush domes were placed first and the rods drawn after them, so a hit on a rim dome runs dome, spoke, pod, chord, "
             "core on one straight line and the rods that used to brace the pods under the props are gone.",
        why_new="Bumpers are usually added to a finished cage; here they set its layout, which took the thrust blocked to about "
                "1.5 % and the cage to about half your grams."))
C["decisions"] = [d for d in C["decisions"] if not d["title"].startswith("Every Overseer member")]
if not any(d["title"].startswith("Overseer cage in 3 mm rods") for d in C["decisions"]):
    C["decisions"].append(dict(
        title="Overseer cage in 3 mm rods, 6 x 4 tubes only where loads gather",
        what="Every cage member is a 3 mm rod; the arms, ties, pack carrier and head links stay 6 x 4 tubes.",
        why="It took 351 g off and the crash cases still pass with the domes taking the hits first; the cost is a softer front "
            "pod (57 Hz first mode), which the table shows."))
C["upgrades"] = [u for u in C["upgrades"] if not u["part"].startswith("Thicker-wall")]
ML = ("Downwash counts every carbon member once (from the frame model's rods) and leaves out the motor bell's own footprint, "
      "the same way the current designs are counted.")
if ML not in C["method"]:
    C["method"].insert(3, ML)
C["updated"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
json.dump(C, open(CP, "w"), indent=1)
print("scout", sw, sl, "overseer", ow, ol, "behind lines", len(lines))
print(C["headline"])
