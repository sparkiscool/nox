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


O = C["drones"]["overseer"]
O["name"] = "Overseer"
O["summary"] = ("One carbon space frame round a printed core: a closed, mirror-symmetric disk cage over and round the props, every "
                "motor pod held by three 6 x 4 tubes, a floating pack placed for balance and swapped from below, the L2 outside the "
                "cage on a braced head truss that closes the cage's front cell, and a TPU crush dome on every outer node.")
O["changes"] = [
    dict(rank=1, title="Truss pods and an all 6 x 4 space frame",
         why="Each motor pod is a small printed node on three tubes: an arm in to the core, a brace out to the rim and a leg down "
             "to its foot. The current printed arms are cantilevers of 86 to 97 g (one snapped a motor off on 9 Nov); here every "
             "pod is held in three directions and loads travel as push and pull along tubes. As 3 mm rods the ties and braces "
             "buckled in the 35 g crash cases, so every member is a 6 x 4 tube.",
         gain=f"First frame mode {f0(v('T5 first_elastic_hz','current'))} to {f0(v('T5 first_elastic_hz','duet'))} Hz, motor mounts "
              f"{f0(v('T5 pod_first_mode_min_hz','current'))} to {f0(v('T5 pod_first_mode_min_hz','duet'))} Hz, worst load ratio in the "
              f"35 g crashes {f1(v('T3 worst_util','current'))} to {f2(v('T3 worst_util','duet'))} (1.0 = something fails), frame "
              f"modes in the prop band {v('T5 modes_in_1P_band','current')} to {v('T5 modes_in_1P_band','duet')}.",
         sources=["tubes", "mintchev", "vib"]),
    dict(rank=2, title="A TPU crush dome centred on every outer node",
         why="Eight roof domes, eight rim domes and four foot crushers, each with 20 mm of stroke, glued on a cone seat printed "
             "with its node. A wall or floor hit squashes TPU before any node or tube takes the load, and because the dome is "
             "centred on its node the push goes through the node centre with no lever. The research found that a rigid cage does "
             "not survive even 1 m/s without something soft between it and what it hits.",
         gain=f"Survivable impact speed in the worst direction {f2(v('T4 v_survive_min_mps','current'))} to "
              f"{f2(v('T4 v_survive_min_mps','duet'))} m/s, mean {f2(v('T4 v_survive_mean_mps','current'))} to "
              f"{f2(v('T4 v_survive_mean_mps','duet'))} m/s, corner hit {f2(v('T4 corner_v_survive_min_mps','current'))} to "
              f"{f2(v('T4 corner_v_survive_min_mps','duet'))} m/s; at 3 m/s peak deceleration {f0(v('T4 decel_g_max_at_3mps','current'))} "
              f"to {f0(v('T4 decel_g_max_at_3mps','duet'))} g and contact force {f0(v('T4 peak_node_force_N_at_3mps','current'))} to "
              f"{f0(v('T4 peak_node_force_N_at_3mps','duet'))} N (frame model, E).",
         sources=["euler", "gimball", "tpuhc", "bates", "tputds"]),
    dict(rank=3, title="A floating pack, placed for balance",
         why="The 475 g Zeee 4S 5200 rides in a printed cartridge whose cone boss is pulled up into a cone seat under the core by "
             "two TPU bands. It is rigid in flight, then gives 12 mm in a crash, so the heaviest part stops on its bands and not on "
             "the frame. Its fore and aft position is solved so the CG lands on the thrust axis. Swap: unplug, push the bands off "
             "their hooks, and it drops out of the floor opening.",
         gain=f"CG {f2(v('T1 cg_offset_mm','current'))} to {f2(v('T1 cg_offset_mm','duet'))} mm off the thrust axis with the pack in; "
              f"socket pull-out ratio {f2(v('T3 socket_pullout','current'))} to {f2(v('T3 socket_pullout','duet'))}.",
         sources=["gimball"]),
    dict(rank=4, title="The L2 outside the cage on a braced head truss, and a cage that can't pitch",
         why="The L2 sits at the nose, ahead of the front flat and tilted 15 deg, with nothing of the drone in its field. Its "
             "printed head mount is held by 12 tubes, none of them a stalk, and its plate and booms are the edges of the cage's "
             "front cell. The L2's low mode was the whole cage pitching on the core about the keel, because every tie pointed at "
             "that pivot: a keel diagonal and two ties from the front feet to the core's rear stop it. The roof ring sits high "
             "enough that the cage reaches past the L2's top.",
         gain=f"L2 mount first mode {f1(v('T5 sensor_first_mode_min_hz','current'))} to {f1(v('T5 sensor_first_mode_min_hz','duet'))} Hz; "
              f"cage ahead of the L2 and electronics {f1(v('M cage_first_margin_mm','current'))} to {f1(v('M cage_first_margin_mm','duet'))} mm; "
              f"the repo's system check gates (cage first, probes, shell, balance) now pass, where the current Overseer fails them.",
         sources=["l2", "elios3", "vib"]),
    dict(rank=5, title="Lighter, longer hover, every print passes",
         why="The space frame does with tubes what printed arms and plates did, the core is a 4 to 5 mm frame round the boards, "
             "and the pack position is solved instead of fixed.",
         gain=f"All-up {f0(v('T1 mass_g','current'))} to {f0(v('T1 mass_g','duet'))} g, hover {f2(v('T2 hover_time_min','current'))} to "
              f"{f2(v('T2 hover_time_min','duet'))} min, hover power {f0(v('T2 hover_power_W','current'))} to "
              f"{f0(v('T2 hover_power_W','duet'))} W, printed plastic {f0(v('M print_mass_g','current'))} to "
              f"{f0(v('M print_mass_g','duet'))} g, print time {f1(v('M print_time_h','current'))} to {f1(v('M print_time_h','duet'))} h, "
              f"solid check fails {v('M solid_check_fails','current')} to {v('M solid_check_fails','duet')}.",
         sources=["pctgtds", "pctgck"]),
    dict(rank=7, title="Flow sensor in a skirt",
         why="The optical flow sensor hangs under the keel node to see the ground. A 14 mm deep PCTG cone round it, flared "
             "outside its 40 deg view, takes the hit before the sensor does. It looks like an empty dome seat, but a dome there "
             "would blind the sensor. A rod or post from below meets the cone's rim 16.5 mm or more before the sensor, against "
             "2.8 mm with the plain 2.5 mm lip it replaced.",
         gain=f"Crash probe margin {f1(v('M probe_margin_mm','current'))} to {f1(v('M probe_margin_mm','duet'))} mm; largest ball "
              f"that reaches the body {f1(v('M sphere_probe_body_r_mm','current'))} to {f1(v('M sphere_probe_body_r_mm','duet'))} mm radius.",
         sources=["elios3"]),
    dict(rank=6, title="Props kept clear of the body",
         why=("The pods sit out on their trusses and the core stays well inside them, so the boards keep clear of the props' "
             "swept bands. The core's hubs are trimmed so its nearest corner meets the repo's 12 mm rule." if v('M prop_clearance_body_mm','duet') >= 12 else
             "The pods sit out on their trusses and the core stays well inside them, so the boards keep clear of the props' "
             "swept bands. The core's nearest corner is still under the repo's 12 mm rule."),
         gain=f"Body to prop gap {f2(v('M prop_clearance_body_mm','current'))} to {f2(v('M prop_clearance_body_mm','duet'))} mm (rule: 12); "
              f"downwash blocked by the frame {f1(v('M downwash_loss_pct','current'))} to {f1(v('M downwash_loss_pct','duet'))} % of hover thrust.",
         sources=["flypat"]),
]
O["wiring"] = [
    dict(what="Flight controller stack", how="The MicoAir743-Lite on the 55 A 4-in-1 ESC, on 30.5 mm M3 posts at the core's front, "
         "with the ESC cap beside it. The 5 V UBEC, 12 V buck and XR2 receiver sit on a shelf over the stack."),
    dict(what="Pi 5", how="On 58 x 49 mm M2.5 posts in the aft core. Its Active Cooler draws air through the windows in the core's "
         "side panels."),
    dict(what="Power", how="The pack lead runs up past the cartridge to the ESC with a service loop, so the pack can float 12 mm on "
         "its bands. Unplug it before pushing the bands off for a swap."),
    dict(what="Motor leads", how="Along each pod's arm tube into the core, cable-tied to the tube, so nothing crosses the prop wash "
         "except along a tube."),
    dict(what="L2 and front cameras", how="12 V from the buck. Their cables run along the two lower head booms into the core."),
    dict(what="Rear camera", how="On its plate 15 mm aft of the core, with a short lead in."),
    dict(what="Flow sensor (MTF-02P)", how="Under the keel node's tray, looking down through the floor opening; its lead runs "
         "along the keel tie into the core's nose."),
    dict(what="Wire bundle", how="The core's bundle runs in the 8 mm space under the boards."),
]
O["parts_note"] = ("Every carbon member is a 6 x 4 tube (94 pieces, 16.9 m cut). The core, head mount, pack cartridge, pods and 23 "
                   "nodes print in PCTG; the 20 crushers and the two pack bands print in TPU 95A.")
O["unverified"] = [
    "Every crash and vibration number comes from a beam model of the frame with estimated masses (tag E). Nothing has been drop tested.",
    "The TPU dome, foot and band behaviour is a design estimate, and every crash-speed number rests on it. One printed dome of each size, dropped at 3 m/s, would confirm it.",
    "The short sockets (12, 15 and 22 mm) have no glue coupon yet; the 24 mm ones use the repo's default joint data.",
    "Hole patterns, the power shelf and the mounts are drawn to datasheet numbers, not fitted to the real boards.",
    "With the pack out, the CG moves 29 mm off the thrust axis (rule: 3). The L2 at the nose has only the pack to balance it; holding 3 mm would take the pack at the thrust centre plus about 220 g of ballast at the rear (E), which gives up the mass win.",
    "The L2 mount's first mode is 78.5 Hz against the current 44.5, still short of the 100 Hz rule. Reaching 100 needs 2 to 4 more long tubes to the core (about 40 g, E), which pushes the long roof edges past buckling and so also needs a re-split roof.",
    "The bottom opening and the new cage were not checked against the box's funnel.",
]

WHY = {
    "M cage_first_margin_mm": "The least margin is at the L2, which sits outside the cage by rule so nothing of the drone is in its field. The nearest cage member is the roof's front edge, beyond the L2's top and just outside its field cone, so it still holds the 3 mm rule.",
    "M probe_margin_mm": "Set by the flow sensor, which has to hang under the keel node to see the ground, so its tray lip sits only a few mm ahead of it. Both designs pass: no probe reaches a protected part.",
    "M sphere_probe_body_r_mm": "The pack drops out through one large opening in the floor. The probe counts only cage members as shields, not the pack hanging in that opening, so the ball comes up through it to the Pi's underside.",
    "M hull_L": "Can't be won without losing another: the roof ring sits high enough to reach past the L2, and lowering it again gives back the cage-ahead-of-the-L2 win (13 mm at the lower roof). The disk also spans the props with the 12 mm keep-out. The drone is still 13 mm lower (219 against 232 mm).",
    "M overhang_45_mm2": "The 20 TPU crush domes, the round socket hubs on every node and the flow sensor's skirt have downward faces. Flat-backed nodes and fewer domes would win it and cost the crash-survival wins.",
    "M support_volume_cm3": "Same cause: the domes and the node hubs print on tree supports (this one is an estimate).",
    "M printed_parts": "The 20 crushers are separate TPU prints and the space frame has 23 printed nodes. Dropping the crushers would win it and send the survivable speed back toward 0.8 m/s.",
    "M distinct_printed_files": "The crusher files plus the nodes; every left node prints from its right twin's file (mirror in the slicer).",
    "M carbon_cuts": "Tubes do the work the current printed arms do: pod braces, legs, ties and the 12 head booms. Going back to printed arms and fewer ties would win it and lose the frame, pod and L2 mount wins. The drone is still lighter.",
    "M carbon_length_m": "Same cause. This counts node centre to node centre; the tubes as cut total 16.9 m.",
    "M prop_clearance_cage_mm": "The roof diamond's two nodes and the ties to the core pass close over the props. Winning it means moving those nodes about 15 mm inboard and re-routing the ties and pod arms, a re-layout of the roof and pods. The body's own gap (12.1 mm, the repo rule) is a win.",
    "M shell_largest_cell_mm": "The bottom swap opening.",
    "M sphere_probe_motors_r_mm": "Through the side band.",
    "T5 sensor_first_mode_min_hz": "The 230 g L2 rocks on its head truss.",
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
C["headline"] = (f"Both Duet drones survive over three times the crash speed of the current ones in their worst direction "
                 f"(Scout {f1(sv('T4 v_survive_min_mps','duet'))} vs {f1(sv('T4 v_survive_min_mps','current'))} m/s, Overseer "
                 f"{f1(v('T4 v_survive_min_mps','duet'))} vs {f1(v('T4 v_survive_min_mps','current'))} m/s), weigh less and hover "
                 f"longer. The Scout wins {sw} of {sw + sl} tests, the Overseer {ow} of {ow + ol}.")
C["subtitle"] = ("Both drones are redesigned with only the parts on hand, then put through the same simulated tests as the current "
                 "designs. Every crash, mass, hover and clearance-to-the-body test is won, and every vibration test but one on the "
                 "Scout. What is still lost is mostly the size, print and carbon cost of a closed cage with crush domes; the table "
                 "says for each one why, and what winning it would cost.")
for it in C["innovations"]:
    if it["status"].startswith("In the Scout"):
        it["status"] = "In both drones, simulated"
if not any(i["title"].startswith("The payload's mount") for i in C["innovations"]):
    C["innovations"].append(dict(
        title="The payload's mount is a face of the cage",
        status="In the Overseer, simulated",
        what="The L2's printed plate and its 12 braced tubes are the edges of the cage's front cell, so the heaviest sensor is carried "
             "by the cage itself, outside it, with its field clear and no stalk.",
        why_new="Caged inspection drones normally carry the payload inside the cage or hang it from the body on a bracket; here the "
                "payload mount does double duty as structure."))
if not any(d["title"].startswith("Every Overseer member") for d in C["decisions"]):
    C["decisions"].append(dict(
        title="Every Overseer member a 6 x 4 tube",
        what="As 3 mm rods the Overseer's ties and braces buckled in the frame model's 35 g crash cases, so every member is a 6 x 4 "
             "tube. That adds carbon pieces and length against the current design.",
        why="It is what turns the worst crash ratio from failing to passing, and the drone still comes out lighter."))
for u in C["upgrades"]:
    if u["part"].startswith("Kevlar"):
        u["replaces"] = "Some diagonal rods (thread X bracing)"
        u["gain"] = "About 30 g off the Scout's cage as X bracing in place of some diagonal rods (estimate)."
if not any(u["part"].startswith("Thicker-wall") for u in C["upgrades"]):
    C["upgrades"].append(dict(
        part="Thicker-wall 6 mm tubes (or 8 x 6, if you allow it) for the Overseer's 12 head booms",
        replaces="6 x 4 tube on the head truss",
        why="The L2 mount's first mode is set by the head booms' bending stiffness.",
        gain="About 1.6 times the L2 mode with 8 x 6 (estimate, about 75 Hz); 100 Hz also needs the L2 closer to the core.",
        price_note="price not checked"))
ML = ("Downwash counts every carbon member once (from the frame model's rods) and leaves out the motor bell's own footprint, "
      "the same way the current designs are counted.")
if ML not in C["method"]:
    C["method"].insert(3, ML)
C["updated"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
json.dump(C, open(CP, "w"), indent=1)
print("scout", sw, sl, "overseer", ow, ol, "behind lines", len(lines))
print(C["headline"])
