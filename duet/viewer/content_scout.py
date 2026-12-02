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
S["summary"] = ("A closed carbon cage shaped to the drone (an octagon round the props, a flat roof tied down to the core, a floor "
                "that is also the keel round the pack, every long edge split so no opening is bigger than v5's), motor pods on three "
                "rods each, a floating pack that drops out from below, a braced camera head, and a TPU crush dome centred on every "
                "outer node.")
S["changes"] = [
    dict(rank=1, title="A TPU crush dome on every outer node, centred on the node",
         why="Each of the 20 outer nodes wears a printed TPU 95A dome that squashes 3.5 mm before the carbon sees the hit. The dome is a "
             "sphere sector centred on the node, so a hit from any side pushes straight through the node's centre and bends nothing. "
             "The rods behind it are sized so the dome always gives first, and it springs back for the next hit.",
         gain=f"Survivable impact speed in the worst direction {f2(v('T4 v_survive_min_mps','current'))} to {f2(v('T4 v_survive_min_mps','duet'))} m/s, "
              f"mean {f2(v('T4 v_survive_mean_mps','current'))} to {f2(v('T4 v_survive_mean_mps','duet'))} m/s, peak deceleration at 3 m/s "
              f"{f0(v('T4 decel_g_max_at_3mps','current'))} to {f0(v('T4 decel_g_max_at_3mps','duet'))} g (frame model, E).",
         sources=["euler", "tpuhc", "bates", "tputds"]),
    dict(rank=2, title="Cage first, everywhere, and props kept 12 mm from the body",
         why="The cage is closed on every side and reaches past everything it guards: the nose node sits under the camera head so its "
             "rods pass below the camera, the rear keel ties land on lugs outboard of the core, and the props sit above the core so the "
             "electronics stay outside the 12 mm prop keep-out.",
         gain=f"Cage ahead of the nearest part {f1(v('M cage_first_margin_mm','current'))} to {f1(v('M cage_first_margin_mm','duet'))} mm; "
              f"probe margin {f0(v('M probe_margin_mm','current'))} to {f0(v('M probe_margin_mm','duet'))} mm (probes that reach a part "
              f"{v('M probe_failures','current')} to {v('M probe_failures','duet')}); body to prop band {f1(v('M prop_clearance_body_mm','current'))} "
              f"to {f1(v('M prop_clearance_body_mm','duet'))} mm; cage shell closed (v5's is open).",
         sources=["elios3", "flypat"]),
    dict(rank=3, title="Every long cage edge split, paid for with shorter sockets",
         why="Three roof nodes sit at the middle of the long ring edges, one more on the nose line, and a pair of floor nodes under "
             "the front pods, each tied in with two rods. That closes the big roof and floor cells a ball or a branch could come "
             "through. The new nodes and rods cost about 27 g; 12 mm cage sockets instead of 15 mm take 19 g of it back, and the "
             "glue joints still carry about half v5's load ratio.",
         gain=f"Largest cage opening {f1(v('M shell_largest_cell_mm','current'))} to {f1(v('M shell_largest_cell_mm','duet'))} mm; "
              f"largest ball that reaches a prop {f1(v('M sphere_probe_props_r_mm','current'))} to {f1(v('M sphere_probe_props_r_mm','duet'))} mm "
              f"radius, a motor {f1(v('M sphere_probe_motors_r_mm','current'))} to {f1(v('M sphere_probe_motors_r_mm','duet'))} mm; socket "
              f"pull-out {f2(v('T3 socket_pullout','current'))} to {f2(v('T3 socket_pullout','duet'))}.",
         sources=["euler", "elios3", "bondgap"]),
    dict(rank=4, title="Motor pods held by three rods, not a cantilever arm",
         why="Each pod is a node of a small truss: one rod to the core's end face, one to its side and one to the keel. A motor load "
             "becomes push and pull along rods instead of bending at an arm root.",
         gain=f"First frame mode {f0(v('T5 first_elastic_hz','current'))} to {f0(v('T5 first_elastic_hz','duet'))} Hz, motor mounts "
              f"{f0(v('T5 pod_first_mode_min_hz','duet'))} Hz, rod buckling ratio {f2(v('T3 euler','current'))} to {f2(v('T3 euler','duet'))}.",
         sources=["tubes", "vib", "mintchev"]),
    dict(rank=5, title="Braced camera head, servo behind the camera",
         why="The camera and its tilt servo ride a 6 x 4 carbon boom with two 3 mm rods triangulating it back to the core's bottom "
             "corners, the same layout as v5 (servo centred, cradle tilting) but braced in every direction.",
         gain=f"Camera mount first mode {f0(v('T5 sensor_first_mode_min_hz','current'))} to {f0(v('T5 sensor_first_mode_min_hz','duet'))} Hz (rule: 100 Hz).",
         sources=["vib", "tubes"]),
    dict(rank=6, title="Moment-free nodes and roof ties placed by the frame model",
         why="Every socket axis passes through its node's centre, so a rod's push or pull puts no twist on the glue line. The front "
             "roof tie lands low in the core's front frame and the rear roof node sits further aft, so a corner hit's racking bends the "
             "ties less; four members the model flagged are 6 x 4 tube.",
         gain=f"Socket bending {f2(v('T3 socket_moment','current'))} to {f2(v('T3 socket_moment','duet'))}, socket pull-out "
              f"{f2(v('T3 socket_pullout','current'))} to {f2(v('T3 socket_pullout','duet'))}, worst rod stress {f2(v('T3 stress','current'))} "
              f"to {f2(v('T3 stress','duet'))} (1.0 = failure).",
         sources=["bondgap", "petgglue", "goodwinds"]),
    dict(rank=7, title="Lighter, longer hover, same parts",
         why="The cage hugs the props, no member is longer than it has to be, and the pack's position is solved for balance.",
         gain=f"All-up {f0(v('T1 mass_g','current'))} to {f0(v('T1 mass_g','duet'))} g (same allowances for leads, strap and screws as "
              f"v5), hover {f2(v('T2 hover_time_min','current'))} to {f2(v('T2 hover_time_min','duet'))} min, thrust to weight "
              f"{f2(v('T2 thrust_to_weight','current'))} to {f2(v('T2 thrust_to_weight','duet'))}, CG {f1(v('T1 cg_offset_mm','current'))} "
              f"to {f1(v('T1 cg_offset_mm','duet'))} mm off the thrust axis.",
         sources=["emax", "tw"]),
    dict(rank=9, title="The close front roof nodes print as one piece",
         why="The four front roof nodes, 48 and 59 mm apart, are one PCTG print with 6 x 6 bars between them, so three rods, "
             "six glue joints and three prints are gone. Every other close group was tried and kept apart: the keel's four nodes "
             "and the back roof node sit 54 to 92 mm apart, and a 6 x 6 PCTG bar is 12 times softer in tension than the 3 mm "
             "rod it replaces, so merging them softened the frame (worst rod stress 0.19 to 0.24, first mode 158 to 148 Hz). "
             "The two 99 mm roof ties stay carbon too: as bars they cross the front props' inflow.",
         gain=f"Before the merge: 60 printed parts, 108 carbon pieces, 816 g. Now {v('M printed_parts','duet')} printed parts, "
              f"{v('M carbon_cuts','duet')} carbon pieces, {f0(v('T1 mass_g','duet'))} g; worst crash ratio 0.668 to "
              f"{f2(v('T3 worst_util','duet'))}, survivable speed {f2(v('T4 v_survive_min_mps','duet'))} m/s (was 2.54). "
              f"The cost: the hub's bars need support, so support grows 77 to {f0(v('M support_volume_cm3','duet'))} cm³ "
              f"and print time 30.4 to {v('M print_time_h','duet'):.1f} h.",
         sources=["goodwinds", "pctgtds"]),
    dict(rank=8, title="Mirror parts share one print file",
         why="Every left node is the exact mirror of its right twin and every dome of a size is the same print, so the slicer sees "
             "one file per shape and you print the pairs from it (mirror in the slicer).",
         gain=f"Files to slice {v('M distinct_printed_files','current')} to {v('M distinct_printed_files','duet')}; printed plastic "
              f"{f0(v('M print_mass_g','current'))} to {f0(v('M print_mass_g','duet'))} g.",
         sources=["pctgtds"]),
]
S["wiring"] = [
    dict(what="Power", how="The pack's lead ends in the XT60 just behind the core's rear face, low, where the pack drops out. From the "
         "plug a short lead runs through the rear end plate's slot to the AIO's battery pads; the 5 V UBEC on the core floor taps the "
         "same pads."),
    dict(what="Motor leads", how="Each motor's three wires run down its pod's upper rod (the one to the core's end face), tied to the "
         "rod every 30 mm, and in through the end plate's slot to the AIO's ESC pads. Nothing crosses a prop's stream except along a rod."),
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
    "Every crash and vibration number comes from a beam model of the frame with estimated masses (tag E). Nothing has been drop tested.",
    "Motor KV is assumed 3000 for both designs; the maker's table at that KV sets the propulsion numbers.",
    "The TPU domes' stiffness (120 N/mm over a 3.5 mm stroke) is a design target. One squash test on a printed dome before flight would confirm it.",
]
S["parts_note"] = ("Rods are 3 mm carbon except four 6 x 4 tubes and the 6 x 4 camera boom; nodes, core, pods and head print in PCTG; "
                   "the 20 domes and the two pack slings print in TPU 95A (3 dome files).")
json.dump(C, open("/home/user/nox/duet/viewer/content.json", "w"), indent=1)
print("behind:", [(r["key"], r["current"], r["duet"]) for r in behind])

WHY = {
    "T5 modes_in_1P_band": "Can't be won without losing others: in the frame model, making any one group of members (arms, head, ties or cage) 100 times stiffer still leaves 4 or 5 modes in the band the props sweep; only the whole frame about 12 times stiffer clears it, which means an all-tube frame that gives up the mass, hover and 3 mm rod build. The FC sits on soft grommets either way, and the camera mount's own mode (160 Hz) is below the band.",
    "M shell_largest_cell_mm": "The biggest roof triangles along the flat sides.",
    "M sphere_probe_props_r_mm": "Through the biggest roof triangles.",
    "M sphere_probe_motors_r_mm": "Through the front floor triangle under a front pod.",
    "M hull_L": "The octagon is already as small as the 12 mm prop rule allows and the cage closes underneath, so a smaller hull needs a different cage shape than a closed one.",
    "M downwash_loss_pct": "The closed floor, the keel and the floor nodes under the front pods put more carbon under the props than v5's open frame. Winning it needs a floor that stays out from under the props, which reopens the floor (estimate; the thrust numbers above already carry it).",
    "M print_time_h": "27 node prints and 20 TPU domes; v5's open cage has fewer, simpler nodes.",
    "M overhang_45_mm2": "Mostly the cage nodes: each prints standing on one socket end (the repo's largest face down), so the other sockets overhang.",
    "M support_volume_cm3": "The cage nodes (tree supports under their sockets) and the core's closed box.",
    "M printed_parts": "The 20 TPU domes, 26 cage nodes and the roof hub (the four close front roof nodes in one print). The other nodes sit 54 mm or more apart, where a printed bar is far softer than the carbon rod (merging the keel softened the frame), so fewer, bigger parts would cost the crash and vibration wins.",
    "M carbon_cuts": "A closed cage with every long edge split. About 30 fewer rods would win this and reopen the big cells.",
    "M carbon_length_m": "Same: the closed cage, the split edges and the three-rod pods.",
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
