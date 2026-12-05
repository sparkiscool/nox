"""fill the Scout's block of duet/viewer/content.json from the latest results (compare.json, the struct and mesh JSONs)"""
import json, sys
R = "/home/user/nox/duet/results/"
C = json.load(open("/home/user/nox/duet/viewer/content.json"))
cmp_ = json.load(open(R + "compare.json"))["scout"]
rows = {r["key"]: r for r in cmp_["rows"]}
v = lambda k, side: rows[k][side]
f1 = lambda x: f"{x:.1f}" if isinstance(x, (int, float)) else str(x)
f2 = lambda x: f"{x:.2f}" if isinstance(x, (int, float)) else str(x)
f0 = lambda x: f"{x:.0f}" if isinstance(x, (int, float)) else str(x)

S = C["drones"]["scout"]
S["summary"] = ("Weight first: a lighter closed cage of thin carbon tubes shaped round the props (a square top with a dome on each "
                "corner and one roof hub, the motor pods built into the floor in PCTG-CF, almost nothing under the props), crush domes "
                "where the hits land, a pack in a click-in cartridge that swaps in seconds, and a braced camera head.")
S["changes"] = [
    dict(rank=1, title=f"Lighter: {f0(v('T1 mass_g','duet'))} g, and {f0(100 * (v('T2 hover_time_min','duet') / v('T2 hover_time_min','current') - 1))} % more hover time",
         why="Every gram of cage was weighed against the crash it buys (the ladder in the weight section). The cage was redrawn: one "
             "roof hub replaces the split roof, the close top-ring pairs became one corner node each (a square top), the motor pods "
             "are nodes in the floor so their floor tubes double as motor arms, the nodes are only 2.0 mm round each socket, and the "
             "pods are PCTG-CF with a 2.5 mm pad. Cage (nodes, carbon, domes) 295 to 191 g against the Duet version before.",
         gain=f"All-up {f0(v('T1 mass_g','current'))} to {f0(v('T1 mass_g','duet'))} g, hover {f2(v('T2 hover_time_min','current'))} to "
              f"{f2(v('T2 hover_time_min','duet'))} min, hover power {f0(v('T2 hover_power_W','current'))} to {f0(v('T2 hover_power_W','duet'))} W, "
              f"thrust to weight {f2(v('T2 thrust_to_weight','current'))} to {f2(v('T2 thrust_to_weight','duet'))} (each on its own measured downwash, E).",
         sources=["emax", "tw"]),
    dict(rank=2, title="Almost nothing in the prop wash",
         why="The rear keel nodes and their domes moved back behind the rear discs, the floor tubes run between the discs, the top "
             "spokes are steep enough to clear the discs' inflow, and the pods have no ring in the slipstream. What is left under the "
             "props is mostly the pods' own tubes.",
         gain=f"Thrust blocked by the frame {f1(v('M downwash_loss_pct','current'))} to {f1(v('M downwash_loss_pct','duet'))} % (actuator "
              f"disc and slipstream model on the same mesh as everything else, E).",
         sources=["tw"]),
    dict(rank=3, title="Thin carbon tube instead of 3 mm rod",
         why="Every cage member is a 3.175 x 1.83 pultruded tube (the research pick, 8.2 g/m against the rod's 11.4): a tube puts "
             "its fibre where buckling needs it, so it buckles later than the solid rod at 72 % of its weight. Sockets are bored "
             "3.38 (OD + 0.2). Thin pultruded walls can split, so a bonded coupon is the first test before you buy the lot.",
         gain="Carbon per metre 28 % lighter, buckling at 100 mm 491 to 547 N (computed); the frame model finds no member that fails with it.",
         sources=["ctube_dp", "ctube_ec", "euler"]),
    dict(rank=4, title="Crush domes kept, cage sized for occasional hits",
         why="The 17 gyroid-filled domes (foaming TPU, printed unfoamed) sit where the hits land: the top corners, the roof hub, the "
             "bottom ring and the keel. They take the impact energy, so the cage only has to survive what they pass on. That let the "
             "cage lose 104 g and still survive more than v5 in every direction. Taking any group of domes off saves 5 to 15 g but "
             "drops that direction's survivable speed under 2 m/s (ladder).",
         gain=f"Survivable impact speed, worst direction {f2(v('T4 v_survive_min_mps','current'))} to {f2(v('T4 v_survive_min_mps','duet'))} m/s, "
              f"mean {f2(v('T4 v_survive_mean_mps','current'))} to {f2(v('T4 v_survive_mean_mps','duet'))}, worst corner "
              f"{f2(v('T4 corner_v_survive_min_mps','current'))} to {f2(v('T4 corner_v_survive_min_mps','duet'))} (frame model, E). A "
              f"speed limit of 2.5 m/s indoors keeps every direction survivable.",
         sources=["tpuhc", "bates", "tputds", "euler"]),
    dict(rank=5, title="Battery swap in seconds",
         why="Each pack rides in a printed cartridge with its own XT60 in the top plate. It slides up on the cone and four guide fins "
             "into a panel-mount XT60 and two barbs click. Squeeze both tabs and pull down to take it out.",
         gain="About 5 to 10 s a swap against 30 to 60 s for the slings and strap (E); +18.8 g, and 0.14 m/s off the worst crash "
              "speed because the pack no longer floats.",
         sources=["pctgtds"]),
    dict(rank=6, title="Cage first, everywhere, props 12 mm from the body",
         why="The cage is closed on every side and reaches past everything it guards; the props sit above the core so the "
             "electronics stay outside the 12 mm keep-out.",
         gain=f"Cage ahead of the nearest part {f1(v('M cage_first_margin_mm','current'))} to {f1(v('M cage_first_margin_mm','duet'))} mm; "
              f"probes that reach a part {v('M probe_failures','current')} to {v('M probe_failures','duet')}; body to prop band "
              f"{f1(v('M prop_clearance_body_mm','current'))} to {f1(v('M prop_clearance_body_mm','duet'))} mm; cage shell closed (v5's is open).",
         sources=["elios3", "flypat"]),
    dict(rank=7, title="Stiffer, with a braced camera head",
         why="Two side diagonals from the front keel to the rear tie lugs lock the core's pitch, and the camera rides a 6 x 4 boom "
             "braced by two tubes to the core's bottom corners.",
         gain=f"First frame mode {f0(v('T5 first_elastic_hz','current'))} to {f0(v('T5 first_elastic_hz','duet'))} Hz, camera mount "
              f"{f0(v('T5 sensor_first_mode_min_hz','current'))} to {f0(v('T5 sensor_first_mode_min_hz','duet'))} Hz (rule: 100 Hz), "
              f"worst load ratio in the 35 g crashes {f2(v('T3 worst_util','current'))} to {f2(v('T3 worst_util','duet'))}.",
         sources=["vib", "tubes"]),
    dict(rank=8, title="Mirror parts share one print file",
         why="Every left node is the mirror of its right twin and every dome of a size is the same print, so the slicer sees one "
             "file per shape.",
         gain=f"Files to slice {v('M distinct_printed_files','current')} to {v('M distinct_printed_files','duet')}.",
         sources=["pctgtds"]),
]
S["wiring"] = [
    dict(what="Power", how="The pack's XT60 sits face up in its cartridge's top plate and meets a panel-mount XT60E1-M in a holder "
         "off the core's rear plate when the pack clicks in. From the panel plug a short pigtail runs through the rear plate's slot to "
         "the AIO's battery pads; the 5 V UBEC on the core floor taps the same pads."),
    dict(what="Motor leads", how="Each motor's three wires run along the floor tube from its pod to the core, tied every 30 mm, and in "
         "through the end plate's slot to the AIO's ESC pads. Nothing crosses a prop's stream except along a tube."),
    dict(what="Flight controller USB-C", how="The MicoAir743 sits on four M3 posts on the deck with its USB-C at the tail. The deck is "
         "open behind it, so a cable plugs in from above and behind with nothing to remove."),
    dict(what="Companion computer and camera", how="The Radxa Zero 3W hangs under the deck with its ports out of the left side over "
         "the rail. The camera's USB lead runs along the 6 x 4 boom and in through the front plate's slot; the Radxa talks to the FC on a "
         "short UART lead."),
    dict(what="Tilt servo", how="The SG90's lead runs along the boom beside the camera lead to a servo output on the AIO."),
    dict(what="Receiver and antennas", how="The XR2 sits at the rear of the core floor; both antennas leave through the rear plate's "
         "window and stand clear of every carbon rod (carbon blocks RF), pointing back and down."),
    dict(what="Optical flow sensor", how="The MTF-02P sits on a shelf ahead of the core floor, lens down, its field clear; its lead "
         "goes up through the floor to a UART on the AIO."),
    dict(what="Lights", how="Two strips on the front cage rods (left and right), wired along those rods to a switch at the rear of the core."),
    dict(what="3000 KV motors", how="At full throttle each motor draws about 30 A (the AIO's ESC is rated 35 A, about 120 A in total, "
         "which the pack can't feed for long). Cap it in ArduPilot: MOT_BAT_CURR_MAX about 60 A, or MOT_SPIN_MAX about 0.85. Hover is "
         "about 3.3 A a motor at 31 % throttle."),
]
behind = [r for r in cmp_["rows"] if r.get("duet_wins") is False]
S["unverified"] = [
    "Every crash and vibration number comes from a beam model of the frame with estimated masses (tag E). Nothing has been drop tested; the domes' crush law is the domes study's gyroid model.",
    "The tube's E (125 GPa) and strength are typical values for pultruded carbon, not the seller's; its thin wall has no hoop fibres, so a bonded split coupon in a 2.0 mm PCTG socket comes before buying.",
    "The swap's snap and keeper loads are hand calculations (worst piece about 40 MPa against PCTG's 45 at the worst survivable keel hit), and the XT60E1-M's envelope is from its drawing, not measured.",
]
S["parts_note"] = ("Cage members are 3.175 x 1.83 carbon tube, the camera boom 6 x 4 tube; nodes, core, pods, cartridge and head print in "
                   "PCTG; the 21 crush domes print in TPU 95A.")
json.dump(C, open("/home/user/nox/duet/viewer/content.json", "w"), indent=1)
print("behind:", [(r["key"], r["current"], r["duet"]) for r in behind])

WHY = {
    "T5 modes_in_1P_band": "The props sweep 205 Hz at hover to 468 Hz at full throttle, and every one of the 12 modes the model computes (189 to 299 Hz) sits there; v5 is softer (first mode 104 Hz, under the band). Clearing it needs every mode under about 175 Hz (a softer frame) or over about 540 Hz (about 8 times stiffer, far heavier). The FC (3858 Hz) and camera mount (161 Hz) are outside it, and the FC sits on soft grommets.",
    "M shell_largest_cell_mm": "The lighter cage has fewer, longer members: the biggest cell is a top-ring triangle. Smaller cells cost members and grams.",
    "M sphere_probe_props_r_mm": "Through the biggest top-ring cells; the domes and the hub still meet a hit first.",
    "M sphere_probe_motors_r_mm": "Through the floor cells beside the pods, left open so the floor stays out from under the props.",
    "M hull_L": "A closed cage round the props, and the roof hub stands 40 mm over the ring (short, stiff spokes for a top hit), so the hull is bigger.",
    "M print_mass_g": "The 21 TPU domes (56 g) and the swap cartridge; the drone is still 114 g lighter than v5.",
    "M print_time_h": "21 filled TPU domes and 29 PCTG parts; v5 has no domes.",
    "M overhang_45_mm2": "Mostly the cage nodes: each prints standing on one socket end, so the other sockets overhang.",
    "M support_volume_cm3": "The cage nodes (tree supports under their sockets), the core and the cartridge.",
    "M printed_parts": "The 21 TPU domes. Without them it is 29 printed parts against v5's 32.",
    "M carbon_cuts": "A closed cage: 81 pieces against v5's 79, every one a stock tube cut.",
    "M carbon_length_m": "Same: the closed cage. The tube weighs 28 % less per metre, so the carbon still weighs less than v5's.",
}
C = json.load(open("/home/user/nox/duet/viewer/content.json"))
S = C["drones"]["scout"]
lost = [r for r in json.load(open(R + "compare.json"))["scout"]["rows"] if r.get("duet_wins") is False]
lines = []
for r in lost:
    un = str(r.get("unit") or "").split(" (")[0]
    un = "%" if un.startswith("%") else un.replace("mm2", "mm²").replace("cm3", "cm³")
    u = f" {un}" if un and len(un) < 12 and un not in ("count",) else ""
    fv = lambda x: (f"{x:.0f}" if abs(x) >= 1000 else f"{x:g}") if isinstance(x, float) else str(x)
    lines.append(f"Behind v5 on {(r.get('metric') or r['key']).rstrip('.')[0].lower() + (r.get('metric') or r['key']).rstrip('.')[1:]}: Duet {fv(r['duet'])}{u}, v5 {fv(r['current'])}{u}. " + WHY.get(r["key"], "Being worked on."))
S["unverified"] = S["unverified"][:3]
S["behind"] = {(r.get("metric") or r["key"]): WHY[r["key"]] for r in lost if r["key"] in WHY}
json.dump(C, open("/home/user/nox/duet/viewer/content.json", "w"), indent=1)
print(len(lines), "behind lines")
