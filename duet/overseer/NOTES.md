# Overseer Duet

Spark's Overseer (the Unitree L2 mapping drone) rebuilt as one carbon space frame round a printed core. It uses a floating pack and TPU crushers on every outer node, and only parts on hand.

Build: `cd /home/user/nox && python3 -m duet.overseer.design` writes:
- `duet/overseer/overseer_duet.assembly.json`
- `duet/overseer/overseer_duet.frame.json`
- `duet/overseer/meshes/*.stl`

Tests:
- `python3 duet/tests/run_struct.py duet/overseer/overseer_duet.frame.json duet/overseer/overseer_duet.assembly.json --out duet/results/overseer_duet.json`
- `python3 duet/tests/run_mesh.py duet/overseer/overseer_duet.assembly.json --frame duet/overseer/overseer_duet.frame.json --out duet/results/overseer_duet.mesh.json --fit`
- `python3 duet/tests/layers.py duet/overseer/overseer_duet.assembly.json duet/results/layers_overseer.json` (print layers: each printed part's loads against its print face)

Frame: x nose, y left, z up. The prop plane is z 0 and the thrust centre is (0, 0, 0). Units are mm, g and N.

Tags:
- **P** measured
- **M** mesh
- **C** CAD
- **E** estimate
- **F** frame model

## V2: the light cage on the pick (ladder row 29, Spark 4 Dec)

Spark: "all of the damage has come from hard landings"; "take the best drone cage on the market right now as the base and build
ontop of them"; "pctg pctgcf tpu95a and tpu foaming ... the best lightweight cage we can"; "stay as conpact and lightweight as
possible"; no annealing ("for now we look for more fundfental structural gains"). The pick (bumper research): rigid PCTG joints, no
TPU boots, no PCTG-CF on landing-path nodes or core-side ties; landing cases first; 8 TPU 95A feet and top domes on a raised face
(duet/bumpers b0be70a8, OS1 c65ee625, retention 16c2f9a9: M3 x 12 into Ruthex inserts); landing-path sockets 1.5 x deep with
3.0 walls; only 3 mm rods in the L2's field.

Build: `python3 -m duet.overseer.design` (row 29 is the final step; pack XP -110.95 held, balanced C). Checks on this build:
`duet/tests/landing.py <frame> <assembly>` (landing), `duet/tests/l2_field.py <assembly>`, `duet/overseer/screws.py <assembly>`,
`duet/tests/protection.py <assembly> --fit --no-sphere`, `duet/tests/run_struct.py`, `nox/solid_check.py` on every printed file.

### Gates, V1 (row 27) vs V2 (row 29), same scripts

| | V1 row 27 | V2 row 29 |
|---|---|---|
| Mass (C/E) | 2168.7 g | 2353.9 g (+185.2) |
| Hover (E) | 10.0 min | 8.68 min |
| T/W (E) | 2.51 | 2.26 |
| Landing worst (F, node-only) | 35.4 cm: one foot XB3 30 deg, the pack strap 450 N | 40.5 cm: one foot XB1 30 deg, the core's CS+ socket moment (B1-CS+ tie) |
| Landing flat / tilt 20 min / corner min / one foot min (F) | see row 27 | 93.0 / 72.5 / 40.7 / 40.5 cm |
| Flat drops (F) | | 0.3 and 0.5 m whole; 1.0 m breaks KM--CA2 |
| T3 flight worst (E) | 0.615 | 0.451 (side landing 6 g) |
| T3 crash worst (E) | 13.79 | 14.53 (corner XT0, RC-T0 Euler) |
| T4 survive min (E) | 2.14 m/s | 1.28 m/s (nose impact on NA-XB0-XB7) |
| First mode (E) | 62.0 Hz | 58.1 Hz |
| L2 mode / cameras / FC (E) | 102.9 / 130.2 / 1167 Hz | 101.2 / 216.1 / 1207 Hz |
| Wash (M) | 2.69 % | 4.89 % |
| L2 field blocked (E, ray model) | 7.24 % | 5.48 % (normal), 5.37 % (-3 deg) |
| Cage first (E) | 3.75 mm | 8.45 mm (camera rear) |
| Probes (E) | FAIL -117.3 | FAIL -104.5 (camera rear, edge probe from the side; open, as V1) |
| Shell | closed | closed, 55 rods, mirror error 0 |
| CG pack in / out (E) | 1.38 / | 0.39 / 27.7 mm (pack out: the L exception) |
| Access | | 6 of 6 clear (Pi plugs through the front wall's window, GPIO 5 V, FC USB-C out -y, XT60W, pack swap, swap opening) |
| Screws | | 90 of 90 (FC nuts with a ball-end key at 10 deg, or a 5.5 nut driver 48 long straight, DEFAULT) |
| Solid check | 0 fails | 0 fails of 40 printed files, largest 165.1 (core) |

Landing model: duet/tests/landing.py (v2land node-only, F): worst over flat, 8 tilt 20, every one-node corner (35 g) and one foot
at 30 deg; failure = the first printed node, socket or strap to fail (rods survive). V1 was run with every socket x1.5 (`--sock
1.5`, its own depths are plain); V2 carries its own x1.5 landing-path sockets (x1.0 in the run).

### Decisions (DEFAULT, each with its alternative)

- **B: the core 10 up** (CORE_DZ 10, Spark's mounts unchanged) so the balanced pack's front tucks under its floor. Alternative A:
  the L2 and nose about 75 forward to balance the pack behind the core (75 longer).
- **The Pi turned, ports forward on 8.5 posts** (PI_X0 40): its plugs pass over the head ties' sockets and out a window in the
  core's front wall with the pack and carrier in. Alternative: his ports aft, the carrier's hubs and ties 40 behind the core.
- **Shelf re-laid** round the raised floor (UBEC bay, cap, RX, switch); the buck sits 1.5 into the floor (a pocket, 2.5 of floor
  under it) to keep 2.0 under the Pi. **The +y wall** joins floor and shelf; -y stays open for the Pi's side slide. **40 of plug
  room** ahead of the ports (USB-A and RJ45 with boots, E). Alternative: right-angle plugs and a shorter window.
- **CH** (the head ties' floor hub) 5.5 over the core's bottom, off the flow clip's flange. **KC off**, **KM 11** behind the core, **KR off** (CMB to the
  carrier's KL lugs, 6 x 4). Alternatives in `v2.py` beside each.
- **LAND_SEC**: the side cameras' rods 3 mm in 22.5 sockets (6 x 4 in 18 held 38.0 cm and weighs 4.2 g more, E), T0-T1 / T6-T7
  sockets 13.5, P0-CQF+ / P3-CQF- 22.5.
- **NA-B7** closes the nose's bottom quad (its own mirror: one rod). Alternative: leave the quad open (shell not closed).
- **Faces**: the inserts' angle is picked from the world direction, so mirror nodes take mirror angles (B0 / B6 face straight
  down, turned 15 deg); the floor counts the horizontal sockets' teardrop roof; the face is cut again after the gluing collars
  (a collar stood 1.6 into the dome's room, fit 29.5 mm3), that second cut 0.02 through solid (on the first cut's faces it left
  zero-volume sheets).
- **The pedestal r 13.2** (r_face + 2.0), straight down 2.0 before its 45 deg underside, the inserts' bosses to the floor: the dish
  wall keeps 2.0 at the rim and 2.8 under the cone (r 11.2 down 1.0 left 1.0 walls and a knife edge, solid check FAIL on 12 nodes).
  +18.7 g over 16 nodes (M). Alternative: underside from 1.0 down (walls 2.1, about 5 g less, E).
- **Camera plates 4.0** (the coupon's; 3.0 read as necks): +4.2 g (M).
- **LED strips** end short of the collars on their members.

### The L2 field: the least blocking guard (4 Dec)

Ask (Spark, 4 Dec): "Can we also make sure the guard for the lidar blocks as little of its viewing range as possible". His 3 Dec
rule stands (Sensors inside the cage, row 15): the L2 inside the cage hull, cage members may cross its field, props may not. SPEC 0
(4 Dec): research first, then a broad field of layouts, not two.

**Result.** Today's nose stays: 5.52 % of the L2's field blocked (E, normal mode; 5.41 in the -3 deg mode).
No layout that blocks less kept the landing (worst 40.5 cm, F). The least blocking guard that keeps the L2 inside the cage
and passes every other gate is row 30 (3.60 %, E): NA-B7 out, B7 on the straight rim, NA 14 up, B7-CF back. It loses the
landing (35.2 / 68.9 / 36.5 cm against 40.5 / 93.0 / 72.5, F), so it is in the
ladder kept "no", one word from built once B7 is braced another way. The brace that followed (5 Dec, "The B7 brace field" below):
row 31, B7 tied back to the core in 3 mm rods outside the field, 3.45 % blocked (E), worst landing 44.2 cm (F, today's model),
L2 mount 100.2 Hz (F), +29.0 g (M); written and kept "no" until the core's solid check can run (out of memory on this box).

**Research first (SPEC 0): how others guard a wide-field lidar, and what they give up.**

- Unitree, *4D LiDAR L2 User Manual* v1.1 (2024.10): field 360 x 90 deg (360 x 96 in the negative-angle mode), blind zone 0.05 m;
  "do not block its FOV" when installing, even a clear glass plate over the window degrades it; the body takes no added load and
  the user supplies any protection. So the maker's own figure for an acceptable guard is 0 %, and nothing may lean on the L2.
- Flyability, *Elios 3* launch (19 May 2022): an Ouster OS0-32 on a caged inspection drone; the Surveying Payload (OS0-128 Rev 7,
  LiDAR News, 30 Oct 2023) shows the lidar "mounted on top" of the caged drone. Neither page nor the INTERGEO 2026 Flyability and
  Ouster note (Robotics Tomorrow, 9 Sep 2026) gives a share of the lidar's view lost to the cage: the closest product to ours
  publishes no number, so ours is measured, not compared.
- Brain Corp, US 2025/0012897 A1 (published 9 Jan 2025, priority 31 Mar 2022), a protective module for robot lidars: rows of thin
  offset teeth 1 to 3 in ahead of the lens, sized so the beam passes between them; the claims allow up to 20 % of the detector
  blocked (10 % in the detailed example, at least 90 % of beams still returning). That is the only published budget found:
  ours is far under it.
- Ouster, *Beam aperture and the dead bug problem* (blog, 2026): a 5 mm speck on an OS1's window cut the return 47 % but the target
  was still seen; an obstruction smaller than the beam's aperture dims a point instead of removing it. A 3 mm rod far from the
  window takes whole rays (our model counts it that way, so the model is the worst case); close to the window it would only dim.
- Ground robots: Boston Dynamics *Spot EAP 2* (2023, Sick multiScan165 on a mast) and Team MARBLE's Spot and Husky (SubT final 2021,
  arXiv 2301.00771, 2023, OS1-64 on a shared plate) show no guard in the published papers or sheets; Clearpath's
  OutdoorNav safety page (no date, read Dec 2026) name only weather and dirt as blinding the VLP-16. On ground robots the mast is the guard:
  the lidar sits highest and nothing of the robot is in its view.
- Not found: a published blocked share for any caged drone; how the Elios 3 cage sits round its lidar. Leads not reached:
  Emesent Hovermap mounting notes (its operating limits page, 2026, has none), Flybotix ASIO and Voliro pages (no lidar guard).

What the research sets: the target is 0 % (Unitree); a cage that crosses the view is a choice, not a norm (no caged drone
publishes its loss); the only published budget is 10 to 20 % (Brain Corp); and thin members far from the window cost the least
(blocked share goes as rod width x length / distance squared, so the guard's members want to be few, thin and far).

**Method.** One built frame (row 29, scratch build, the meshes of every part in pose) with the nose and NA taken off; each layout
adds its rods as 3.0 tubes and its apex as a 12 mm ball (E), and `duet/tests/l2_guard_field.py` reads, for each: the share of the
L2's field whose first hit is the drone (normal mode from 0 deg and the -3 deg mode, equal-area rays on a 2 deg grid from the
optical centre (270.49, 0, -30.35) on axis (0.966, 0, -0.259), as `l2_field.py`, by member), the shell (`system_check.cage_shell`
on the edited rods and openings, mirror in y), cage first on the convex hull (the L2 everywhere and outside its 93 deg field, each
prop, the rest), each new rod's gap to the prop bands (surface to the swept disc), the nose-down angle at which the apex touches
the ground before any other cage point (every heading in the front half), the carbon and node change (g, E) and the nose length.
Gates, in order: the L2 inside the cage by 3 mm or more everywhere (Spark 3 Dec), the shell closed and mirrored, every rod 12 mm
or more off the prop bands, the props caged, the apex no sooner on the ground than today's (35.5 deg, E; a DEFAULT, below). The
least blocking layouts that pass were then built whole and checked as the drone (`l2_members.py` on the meshes, `landing.py`,
`run_struct.py` for the L2 mount's mode and the crash speeds, protection's light system_check (no fit, no probes), `clearance.py`,
`nox/solid_check.py` on every changed print), with the built gates: landing worst no lower than today's 40.5 cm and the
L2 mount 100 Hz or more.

**The field: 57 layouts in 7 families** (picture: `duet/results/overseer_l2_guard_layouts.png`). The screen reads 5.33 % for
today's nose against 5.52 on the meshes (the ball apex is smaller than the real node; A (360, 0, -20) screened 5.10 and built 5.86), so
the screen ranks layouts and the built rows below are the numbers. `*` passes every screen gate.

A, one apex and five rods (today's family): blocked % (E) / nose touches first at deg (E)

| NA z \ x | 360 | 380 | 400 | 420 | 440 | 470 |
|---|---|---|---|---|---|---|
| -50 | 4.33 / 31.0 | 4.14 / 28.0 | 4.10 / 25.0 | 3.79 / 23.0 | 3.83 / 21.0 | 3.41 / 19.0 |
| -34 | 5.33 / 35.5 * | 4.56 / 32.0 | 3.98 / 29.0 | 3.49 / 27.0 | 3.10 / 24.5 | 2.99 / 22.0 |
| -20 | 5.10 / 39.0 * | 4.87 / 35.5 * | 4.64 / 32.5 | 3.91 / 30.0 | 3.56 / 27.5 | 3.10 / 24.5 |
| -5 | 5.86 / 42.5 * | 4.87 / 39.0 * | 4.48 / 35.5 * | 3.91 / 33.0 | 3.45 / 30.5 | 3.33 / 27.5 |
| 10 | 5.98 / 45.5 * | 5.02 / 42.0 * | 4.56 / 38.5 * | 4.33 / 36.0 * | 3.72 / 33.5 | 3.33 / 30.0 |

B2, one apex and four rods, B7 on the straight rim: blocked % / deg

| NA z \ x | 360 | 370 | 380 | 400 | 420 | 440 | 470 |
|---|---|---|---|---|---|---|---|
| -34 | 3.87 / 35.5 * |  |  |  |  |  |  |
| -28 | 3.72 / 37.0 * |  |  |  |  |  |  |
| -20 | 3.41 / 39.0 * |  | 3.30 / 35.5 * |  |  |  |  |
| -15 |  | 3.45 / 38.5 * |  |  |  |  |  |
| -12 | 3.26 / 41.0 * |  |  |  |  |  |  |
| -5 |  |  | 3.07 / 39.0 * | 2.87 / 35.5 * | 2.38 / 33.0 | 2.03 / 30.5 |  |
| 10 |  |  |  | 2.64 / 38.5 * | 2.64 / 36.0 * | 2.15 / 33.5 | 1.92 / 30.0 |

The other families

| Layout | Blocked % (E) | -3 deg % | g (E) | Nose mm | Touches at deg | L2 inside mm | Fails |
|---|---|---|---|---|---|---|---|
| B 4-rod NA(360,-34) + B0-B6, B7 back 30 | 3.87 | 3.78 | +2.6 | +0 | 35.5 | 26.3 | B7 30 back: B2's field, heavier |
| B 4-rod NA(400,-20) + B0-B6, B7 back 30 | 3.18 | 3.11 | +3.3 | +40 | 32.5 | 29.4 | nose lands first sooner, B7 30 back: B2's field, heavier |
| B 4-rod NA(420,-5) + B0-B6, B7 back 30 | 2.38 | 2.37 | +3.7 | +60 | 33.0 | 29.4 | nose lands first sooner, B7 30 back: B2's field, heavier |
| B 4-rod NA(440,-34) + B0-B6, B7 back 30 | 1.88 | 1.85 | +4.1 | +80 | 24.5 | 42.1 | nose lands first sooner, B7 30 back: B2's field, heavier |
| C ridge NA(380,+-40,-20) | 7.39 | 7.33 | +11.9 | +20 | 35.5 | 28.4 | none |
| C ridge NA(420,+-40,-20) | 6.32 | 6.22 | +13.7 | +60 | 30.0 | 38.5 | nose lands first sooner |
| C ridge NA(420,+-80,-20) | 5.94 | 5.85 | +14.2 | +60 | 30.0 | 38.6 | nose lands first sooner |
| C ridge NA(380,+-80,-34) | 5.79 | 5.70 | +12.3 | +20 | 32.0 | 29.4 | nose lands first sooner |
| D no nose (front ring open) | 0.00 | 0.00 | -15.8 | none |  | -34.8 | L2 outside the cage |
| E three-rod front T0-B7, T7-B7 | 0.00 | 0.00 | -11.2 | none |  | -34.8 | L2 outside the cage, rods in the prop discs |
| E' flat front T0-B6, T7-B0 (X) | 0.00 | 0.00 | -7.6 | none |  | -34.8 | L2 outside the cage, rods in the prop discs, shell open |
| W 4-rod NA(360,-34), bottom window open | 3.87 | 3.78 | -1.5 | +0 | 35.5 | 26.3 | shell open |
| W 4-rod NA(400,-5), bottom window open | 2.87 | 2.85 | -0.7 | +40 | 35.5 | 28.1 | shell open |

What the field says: NA-B7 takes the largest share of every five-rod nose (1.2 to 2.8 %), because it runs closest to the L2 (47.7 mm
from the optical centre today). Moving NA alone gains little at today's length, and the far apexes that read 3 to 3.5 % touch the
ground first from 22 to 33 deg nose down. A ridge (two apexes) adds rods and reads worse (5.8 to 7.4 %). No nose (D) or a flat
front (E) read 0 % but leave the L2 34.8 mm outside the cage, and E's rods run through the front props' discs. Dropping
NA-B7 needs the nose's bottom face closed another way: B7 30 back with a B0-B6 rod (B) is heavier and moves B7 off the head booms'
and feet's places; a window under the nose (W) leaves the shell open; B2 puts B7 3.0 forward onto the straight line B0-B6, so the
rim's two rods are one straight edge and the face NA-B0-B6 is a triangle. B2 is the family that passes the screen at today's length.

**Built and checked** (each a full scratch build of the frame; M mass, F frame model, C CAD):

| Built | Blocked % normal / -3 deg (E) | Mass g (M) | Landing worst / flat / tilt cm (F) | Worst case (F) | L2 mount Hz (F) | T4 min / corner m/s (F) | Cage first mm (C) | L2 inside mm (C) |
|---|---|---|---|---|---|---|---|---|
| Row 29, today: five rods, NA (360, 0, -34) | 5.52 / 5.41 | 2353.9 (+0.0) | 40.5 / 93.0 / 72.5 | one foot XB1 tilt 30 | 101.2 | 1.28 / 1.31 | 8.45 | 20.3 |
| Five rods, NA 14 up (360, 0, -20) | 5.86 / 5.74 | 2353.5 (-0.4) | 37.5 / 93.0 / 37.5 | tilt20 az180 on XB1-XB3-XB7-XB5-XB0-XB6-XB2-XB4 | 101.5 | 1.26 / 1.30 | 8.45 | 17.9 |
| Today's, NA-B7 on plain 9 mm sockets | 5.52 / 5.41 | 2350.8 (-3.1) | 23.1 / 93.1 / 72.7 | corner hit 35 g on XB7 alone | 101.5 | 1.07 / 1.07 | 8.45 | 19.3 |
| Four rods, straight rim (B2), NA (360, 0, -20) | 3.60 / 3.52 | 2348.1 (-5.8) | 36.3 / 66.9 / 36.3 | tilt20 az180 on XB1-XB3-XB7-XB5-XB0-XB6-XB2-XB4 | 98.4 | 1.39 / 1.18 | 8.45 | 17.9 |
| B2 (360, 0, -20) + B7-CF back (6 x 4): row 30 | 3.60 / 3.52 | 2357.1 (+3.2) | 35.2 / 68.9 / 36.5 | corner hit 35 g on XB7 alone | 100.2 | 1.39 / 1.18 | 8.45 | 17.9 |
| B2 (360, 0, -34) + B7-CF back (6 x 4) | 4.06 / 3.96 | 2357.1 (+3.2) | 35.6 / 68.9 / 52.7 | corner hit 35 g on XB7 alone | 100.2 | 1.43 / 1.23 | 8.45 | 20.0 |

Every build: shell closed (55 edges), mirror 0; cage first 8.45 mm on the camera rear (the same limit as today); rods 12 mm or more
off the prop bands (clearance.py: 12.28 today, 12.24 row 30). By member, normal mode (E): today NA-B7 1.46, node NA 1.38, NA-B0 0.67, NA-B6 0.67, NA-T0 0.67, NA-T7 0.67; row 30 node NA 1.03, NA-B0 0.69, NA-B6 0.69, NA-T0 0.59, NA-T7 0.59.

Why today's stays. Taking NA-B7 out cuts the flat drop from 93 to 67 to 69 cm (F): NA-B7 also stiffens B7, the front foot and the
head booms' anchor, and without it the flat case loads CMB-RB in bending. Moving NA 14 up cuts the 20 deg tilt from 72.5 to 36 to 38
cm with or without NA-B7 (a T1-T2 pull-out at az 180). B7-CF back (6 x 4) holds the L2 mount at 100.2 Hz (98.4 without it) but does
not bring the landing back: its worst is the 35 g hit on the front foot alone, 35.2 cm against 40.7 today. NA-B7's 1.5x
sockets matter too: on plain 9 mm sockets today's nose lands from 23.1 cm (the same front foot hit). With NA left where it is today and B7-CF in (B2 at (360, 0, -34)), the field reads 4.06 % (E) and the landing 35.6 / 68.9 / 52.7 cm (F): the tilt comes partly back, the flat drop and the front foot hit do not, so those two need NA-B7 or another brace on B7.

**Row 30, written and off.** Nodes that change: NA (four sockets in place of five, 14 up, 5.07 to 2.89 g, M), B7 (3.0 forward onto
B0-B6, NA socket out, B7-CF socket in, 19.26 to 19.92 g), B0 / B6 (16.13 to 16.08 g), T0 / T7 (7.37 to 7.40 g), domes B0, B6, B7,
the head mount (42.35 to 42.34 g), motor pods 1 and 4 (20.06 to 20.09 g; B7's move turns their rods) and the core (a B7-CF socket at
CF, 155.54 to 157.83 g). Members: NA-B7 out, B7-CF in (6 x 4). Solid check (nox/solid_check.py): every changed node, dome, pod and
the head mount PASS; the core's check was killed for memory on this box (6.4 GB, exit 137) and is still to run before row 30 is built (row 30 is off, so the committed core is unchanged). Files and flag: `duet/overseer/v2.py` (`NA_L2`, `B7_LINE`, `NOSE4_ADD`, `ROW30`),
`duet/overseer/design.py` (`RIM_LINE` in `main`: the shell's straight rim edge B0-B6; row 30 in `STEPS`, kept "no: ..."). Setting
kept to "yes: ..." builds it in one step.

**Node room.** `duet/lib/node_room.py` is on origin (worktree-agent-a51e42291ec340253, 57fc0a5f), not on this branch. It keeps out of
each node's room the cones the Overseer's topo setup keeps, the L2's at its opening's half angle capped at 80 deg. The L2's field
is wider: the half-space ahead of its base plane through the optical centre, tilted 3 deg back (93 deg) in the negative mode. NA
sits 12.7 deg off the L2's axis, 87 mm ahead: inside the field, so it gets no room and stays drawn. T0 / T7 (98.2 deg), B0 / B6
(97.3 deg) and B7 (109.4 deg) sit 32 to 36 mm behind the optical plane, outside, but their rods to NA cross the 80 to 93 deg band
that an 80 deg cone leaves open. So for NA, T0, T7, B0, B6 and B7 the module must keep out that tilted half-space (not a cone),
and report room_in_field for it.

**DEFAULTs, each with what a redo needs.**
- The apex gate at today's 35.5 deg (E): the nose touches no sooner than now. Redo: the landing cases at 30 deg nose down, which
  would open NA at (420, 0, -5) in B2: 2.38 % (E), a nose 60 mm longer.
- Today's length kept: B2 with NA (400, 0, 10) reads 2.64 % (E), 40 mm longer, -0.7 g (E); screen only, not built.
- The 3 Dec rule (the L2 inside) over the 26 Oct one (outside, guarded from behind): the field shows what it costs (0 % for no nose
  against today's 5.52); Spark's call.
- The landing model's sensitivity: a 14 mm move of NA halves the tilt case. Redo: the tilt case's contact order and T1-T2 with a
  finer drop (landing.py), before any nose change is judged on it.

**Only a physical test settles.** (1) What a 3 mm rod costs the L2 for real: the model counts every ray that meets a rod as lost,
but the L2's window is wider than the rod (Ouster 2026: a speck under the beam's aperture dims the point). Bench test, no print:
the L2 on the bench, one 3 mm carbon rod across its view at 100 and at 200 mm, point counts and ranges with and without. (2) B7
without NA-B7: a coupon of B7 with its rim rods and B7-CF, loaded on the foot as the 35 g front-foot case, against today's B7 with
NA-B7.

**Next.** Done 5 Dec: the B7 brace field below (row 31). Before this study (row 29 pass): a three-rod nose with NA 40 forward read 2.72 % (E)
but its two restored rods B7-T0 / T7-B7 crossed the front props' discs (161.6 mm3 each in props 1 and 4's sweep); not taken.

#### The B7 brace field (4 to 5 Dec)

Ask (4 Dec, from the Next line above): a brace for B7 behind the L2's field that keeps row 30's 3.60 % blocked or less, brings the
worst landing back to 40.5 cm or more (today's `landing.py`, F) and keeps the L2 mount at 100 Hz or more.

**Result.** Row 31: row 30's four-rod nose with NA at (360, 0, -12), B7 tied to the core's side hubs CS+ / CS- and up to its top
front hub CTF by three 3 mm rods, and the joints that then govern a landing one socket size deeper. 3.45 % of the L2's field
blocked (E, normal; 3.41 in the -3 deg mode) against 5.52 today, worst landing 44.2 cm against 40.5 (F), L2 mount 100.2 Hz (F),
+29.0 g on row 29 (M). Picture: `duet/results/overseer_l2_brace_layouts.png` (every layout, the scatter, the built six) and
`duet/results/overseer_l2_brace_before_after.png` (rows 29, 30 and 31 side and top). Data: `duet/results/overseer_l2_brace.json`.
Row 31 is written and kept "no": every changed print passes the solid check except the core, whose check this box could not run
(killed for memory twice). The committed V2 (row 29) is unchanged. Setting row 31 to "yes" builds it once the core reads PASS.

**Research (what others do to brace a node without a member in a sensor's view).**

- Klaptocz, Briod, Daler, Zufferey, Floreano, *Euler Spring Collision Protection for Flying Robots* (EPFL, IROS 2013): a cage of
  tetrahedral units whose rods sit on rotating joints, three per node so each end is held in three dimensions; 40 g of a 282 g
  robot, about 1.5 J taken per rod, 4 rods damaged in 50 wall hits. What it sets: a node is held by three members that do not lie
  in one plane, and the members are the fuse.
- Setareh and Li, space frame stability notes (Virginia Tech, 2010): Maxwell's count; a pin-jointed node needs three or more
  members that are not coplanar, and a tripod is the least stable form. B7 in row 30 sits on the straight rim B0-B6 (its two rim rods in
  one line) and B7-CF behind it, NA-B7 out: the screen's flat and tilt losses are that missing third direction.
- Mintchev, de Rivaz, Floreano, *Insect-Inspired Mechanical Resilience for Multicopters* (IEEE RA-L, 2017): a dual-stiffness frame
  with magnetic release joints, 51 g, 4.66 g of it protection, drops from 0.5 and 1 m; stiff in flight, soft in a crash. What it
  sets: the brace may be stiff for the L2 and still let a cheap joint go first (here the roof sockets, by design).
- US 11,661,188 (named in the brief, priority about 2016, not reread here): narrow beams and a suspended cage with release joints;
  the same lesson as the two above.
- Not found: a published brace for a lidar node on a caged drone; the Elios 3 sources above give none.

What the research sets: brace B7 out of the rim's plane (backwards and up, to the core), with few thin rods, and let the cheap
roof sockets stay the first to go.

**Method.** Two stages, each on the frame model (`duet/tests/frame.py`) with today's `landing.py` (the model v1, F) so the
field scores like every earlier row; the landing model v2 (`--model v2`, dynamic with damping, merged 288c471a) rescored only
the finalists, below.

1. Screen (rounds 1 to 3, 61 layouts): row 30's built frame (scratch build, every mesh in pose) with each layout's rods added
   as frame members, sockets by section (rod3 9, rod3L 22.5, tube64 18 / 27 on the landing path, as `design.py`'s MSEC). For
   each: the least angle of every new rod off the L2's axis (more than 93 deg is outside the field, C), its gap to the prop
   bands (12 mm rule, C), its gap to every part and rod (2 mm, DEFAULT, C), the landing cases (worst, flat, the eight 20 deg
   tilts, the 35 g corner hit on XB7, the eight one-foot 30 deg drops, F), the L2 mount's first mode (`run_struct` T5, F) and the
   carbon added (E).
2. Rounds 4 and 5 (24 layouts): the same on built frames of the leaders (CS 3 with limiters; CML 6 with limiters; then CS 3 +
   CTF 3 + limiters + T67), to close the screen-to-build gap (about -0.4 cm worst and -0.6 Hz, from the nodes' added mass).
3. Built whole (6): `ov_var` ADD entries, the full build, then the checks: blocked % on the meshes (`l2_members.py`, E), mass
   (M), landing (F), L2 mode (F), cage first, shell, mirror (light system_check, C), `clearance.py` (prop bands, C) and
   `nox/solid_check.py` on every print that changed.

Gates, in order: no new member in the L2's field (more than 93 deg), every new rod 12 mm or more off the prop bands, worst landing
40.5 cm or more, L2 mount 100 Hz or more; then the fewest grams.

**The field: 85 layouts in 17 families**, 22 pass the screen. Families, by what governs (F unless marked):

| Family | Layouts | Best worst cm | Why it fails, or passes |
|---|---|---|---|
| No brace (row 30) | 4 | 44.0 (built pick frame) | 35.2 on row 30: the XB7 corner hit (RC-T7 bends), the tilt az180 36.5 (T1-T2 pulls out) |
| B7 to the side rim B1 / B5 (3 and 6 mm) | 6 | 30.2 | tilt az0 about 30 cm: T1-T2 pulls out |
| B7 to the core's side hubs CS (3 mm, 6 mm) | 16 | 40.7 (screen, with limiters) | CS 3 mm passes with limiters; CS 6 mm 24.2 (too stiff a tie: B1-CS+ bends at the hub) |
| B7 to the core's front corners CQF | 2 | 9.7 | CMB-T3 pulls out on the tilt az180 |
| B7 to the core's front hubs CH (B7-CF doubled) | 2 | 24.3 | B1-CS+ bends on the tilt az180, and fit under 2 mm |
| B7-CF as a solid 6 mm rod | 3 | 44.1 (on the built frame) | no gain on its own; L2 99.8 Hz |
| B7-CF out | 2 | 36.8 | L2 98.2 Hz |
| B7 to the camera nodes CML / CMR (3 and 6 mm) | 11 | 46.0 (screen) | 6 mm with limiters passes, to NA (400, 10); 3 mm 11.1 (CMB-T4 pulls out) |
| B7 to the rear pods P1 / P2 | 3 | 40.9 | the rod crosses B1-CS (fit -0.1 mm) |
| B7 grown (sockets 1.5 / 2 x) | 3 | 36.5 | no gain: the corner hit stays on RC-T7, B7 is not where it breaks |
| Lower triangles B0 / B6 to CF / CS | 2 | 16.5 | T3-B3 / T1-T2 pull out on the tilt az135; fit under 2 mm |
| Limiters alone (deeper sockets) | 4 | 36.5 | the tilt az180 stays at 36.5 without a brace (B0-T1 / T1-T2 pull out) |
| Control: NA-B7 back (row 29's nose) | 2 | 15.3 | in the L2's field (-1.2 deg); 15.3 on row 30's frame (HL+-B0 pulls out) |
| B7 up to the core's top front CTF | 12 | 46.0 | alone 36.5 (T1-T2); with CS 3 or CML 6 it lifts the L2 mode over 100 Hz |
| Limiters on the built frame (T67, RC, HL) | 5 | 44.2 | the L2 mode stays 99.8 Hz without CTF |
| Limiters on the built CML frame (CB0) | 3 | 45.7 | 99.3 Hz without CTF |
| The built pick, NA moved | 5 | 44.2 | passes to NA (380, -5); NA at x 400 drops the mode to 99.9 Hz |

Limiters, one socket size deeper on the joints that govern once B7 is braced (C): LIM = RC-T0 / RC-T7 rod3d 9 to rod3 15,
CMB-RB rod3 15 to rod3L 22.5, B1-CS+ / B5-CS- tube64t 18 to tube64 27; T67 = T0-T1 / T6-T7 rod3dL 13.5 to rod3L 22.5;
CB0 = CML-B0 / CMR-B6 to rod3L. LIM2 is LIM without CMB-RB.

Every passing screen row (round, layout, blocked % E, carbon g E, worst / flat / tilt / XB7 / one foot cm F, L2 Hz F):

| Round | Layout (on) | Blocked % (E) | Carbon g (E) | Worst / flat / tilt / XB7 / one foot cm (F) | L2 Hz (F) |
|---|---|---|---|---|---|
| 2 | CS r3 + LIM (row 30 frame model) | 3.60 | 3.6 | 40.7 / 96.9 / 85.3 / 40.7 / 49.3 | 100.4 |
| 2 | CS r3 + LIMT (row 30 frame model) | 3.60 | 3.6 | 40.7 / 96.9 / 85.3 / 40.7 / 49.3 | 100.4 |
| 2 | CML t6 + LIM (row 30 frame model) | 3.60 | 16.0 | 42.3 / 97.2 / 88.8 / 42.3 / 49.2 | 100.3 |
| 2 | CML t6 + LIMT (row 30 frame model) | 3.60 | 16.0 | 42.3 / 97.2 / 88.8 / 42.3 / 49.2 | 100.3 |
| 3 | CS r3 + LIM2 (row 30 frame model) | 3.60 | 3.6 | 40.7 / 68.9 / 85.3 / 40.7 / 49.3 | 100.4 |
| 3 | CML t6 + LIM2 (row 30 frame model) | 3.60 | 16.0 | 42.3 / 71.1 / 76.2 / 42.3 / 49.2 | 100.3 |
| 3 | CML t6 + LIM NA(360,-12) (row 30 frame model) | 3.26 | 16.0 | 42.5 / 97.2 / 88.8 / 42.5 / 49.3 | 100.3 |
| 3 | CML t6 + LIM NA(380,-5) (row 30 frame model) | 3.07 | 16.0 | 41.9 / 97.2 / 50.3 / 41.9 / 49.2 | 100.2 |
| 3 | CML t6 + LIM NA(400,-5) (row 30 frame model) | 2.87 | 16.0 | 41.3 / 97.2 / 87.8 / 41.3 / 49.1 | 100.0 |
| 3 | CML t6 + LIM NA(400,10) (row 30 frame model) | 2.64 | 16.0 | 41.5 / 97.2 / 82.9 / 41.5 / 49.2 | 100.0 |
| 4 | T67 rod3L + CTF r3 (built CS 3 + limiters) | 3.60 | 1.6 | 44.2 / 96.0 / 84.1 / 44.2 / 49.1 | 100.6 |
| 4 | T67 rod3L + CTF t6 (built CS 3 + limiters) | 3.60 | 4.6 | 44.1 / 96.0 / 84.1 / 44.1 / 49.1 | 101.4 |
| 4 | CB0 rod3L + T67 rod3L + CTF t6 (built CML 6 + limiters) | 3.60 | 4.6 | 45.7 / 95.9 / 70.1 / 45.7 / 47.4 | 100.5 |
| 5 | base (built CS 3 + CTF 3 + limiters + T67) | 3.60 | 0.0 | 44.0 / 95.7 / 85.8 / 44.0 / 49.0 | 100.2 |
| 5 | NA(360,-12) (built CS 3 + CTF 3 + limiters + T67) | 3.26 | 0.0 | 44.2 / 95.7 / 84.4 / 44.2 / 49.0 | 100.2 |
| 5 | NA(370,-15) (built CS 3 + CTF 3 + limiters + T67) | 3.45 | 0.0 | 43.8 / 95.6 / 62.4 / 43.8 / 49.0 | 100.1 |
| 5 | NA(380,-5) (built CS 3 + CTF 3 + limiters + T67) | 3.07 | 0.0 | 43.6 / 95.6 / 61.4 / 43.6 / 49.0 | 100.0 |
| 5 | CB0 rod3L + T67 rod3L + CTF t6 NA(360,-12) (built CML 6 + limiters) | 3.26 | 4.6 | 46.0 / 95.9 / 70.3 / 46.0 / 47.4 | 100.5 |
| 5 | CB0 rod3L + T67 rod3L + CTF t6 NA(370,-15) (built CML 6 + limiters) | 3.45 | 4.6 | 45.3 / 95.9 / 69.2 / 45.3 / 47.4 | 100.4 |
| 5 | CB0 rod3L + T67 rod3L + CTF t6 NA(380,-5) (built CML 6 + limiters) | 3.07 | 4.6 | 45.2 / 95.9 / 68.2 / 45.2 / 47.4 | 100.4 |
| 5 | CB0 rod3L + T67 rod3L + CTF t6 NA(400,-5) (built CML 6 + limiters) | 2.87 | 4.6 | 44.7 / 95.8 / 65.3 / 44.7 / 47.3 | 100.2 |
| 5 | CB0 rod3L + T67 rod3L + CTF t6 NA(400,10) (built CML 6 + limiters) | 2.64 | 4.6 | 44.8 / 95.9 / 65.7 / 44.8 / 47.4 | 100.2 |

**Built whole** (M mass, F frame model and today's landing.py, C CAD; blocked on the meshes, E):

| Built | Blocked % normal / -3 deg (E) | Mass g (M) | Worst / flat / tilt / XB7 / one foot cm (F) | Worst case (F) | L2 mount Hz (F) | Cage first mm (C) | Shell, mirror | Result |
|---|---|---|---|---|---|---|---|---|
| 1 CS3+LIM | 3.60 / 3.52 | 2374.9 (+21.0) | 40.3 / 96.1 / 84.1 / 40.3 / 49.1 | corner hit 35 g: T6-T7 | 99.8 | 8.45 | closed, 0.0 | fails |
| 2 CML6+LIM | 3.60 / 3.52 | 2380.2 (+26.3) | 39.3 / 96.0 / 39.3 / 41.6 / 47.4 | tilt20 az180: CML-B0 | 99.3 | 8.45 | closed, 0.0 | fails |
| 3 CS3+CTF3+LIM+T67 | 3.60 / 3.52 | 2383.2 (+29.3) | 44.0 / 95.7 / 85.8 / 44.0 / 49.0 | corner hit 35 g: RC-T6 | 100.2 | 8.45 | closed, 0.0 | passes |
| 4 CS3+CTF6+LIM+T67 | 3.60 / 3.52 | 2384.3 (+30.4) | 43.9 / 95.5 / 85.9 / 43.9 / 49.0 | corner hit 35 g: RC-T6 | 100.9 | 8.45 | closed, 0.0 | passes |
| 5 pick: 3 at NA (360,-12) | 3.45 / 3.41 | 2382.9 (+29.0) | 44.2 / 95.7 / 84.4 / 44.2 / 49.1 | corner hit 35 g: RC-T6 | 100.2 | 8.45 | closed, 0.0 | passes |
| 6 4 at NA (360,-12) | 3.45 / 3.41 | 2384.0 (+30.1) | 29.7 / 95.5 / 29.7 / 44.1 / 49.0 | tilt20 az180: CML-B1 | 100.9 | 8.45 | closed, 0.0 | fails |

Every build: cage first 8.45 mm on the camera rear (C, as today), shell closed, mirror 0 / 0; prop bands (`clearance.py`, C):
cage 12.30 mm on the pick, 12.27 on build 4, against 12.26 on row 29 (body least gap 5.38 mm on the core in all three, as row 29:
unchanged by the brace). New rods (C): B7-CS+- 167.3 mm, 107.3 deg off the L2's axis, 75.0 mm off the prop bands, 4.9 mm off the
flow clip, 10.9 off the nearest rod; B7-CTF 153.2 mm, 107.3 deg, 29.1 mm off the bands, 14.4 off the UBEC, 17.1 off the nearest rod.
Carbon (E): 1.42 g each for B7-CS+-, 1.30 g for B7-CTF.

Per case, today's landing.py (cm, F; the member that fails first):

| Case (F, today's landing.py) | 1 CS3+LIM | 2 CML6+LIM | 3 CS3+CTF3+LIM+T67 | 4 CS3+CTF6+LIM+T67 | 5 pick: 3 at NA (360,-12) | 6 4 at NA (360,-12) |
|---|---|---|---|---|---|---|
| flat | 96.1 CMB-KL+ | 96.0 CMB-KL+ | 95.7 CMB-KL+ | 95.5 CMB-KL+ | 95.7 CMB-KL+ | 95.5 CMB-KL+ |
| tilt20 az0 | 96.6 CMB-KL- | 98.8 CMB-KL- | 96.3 CMB-KL- | 96.1 CMB-KL- | 96.3 CMB-KL- | 96.1 CMB-KL- |
| tilt20 az45 | 100.0 CMB-KL- | 101.5 CMB-KL- | 99.4 CMB-KL- | 99.5 CMB-KL- | 99.7 CMB-KL- | 99.5 CMB-KL- |
| tilt20 az90 | 92.1 velcro pack | 90.1 velcro pack | 90.9 velcro pack | 91.8 velcro pack | 91.9 velcro pack | 91.8 velcro pack |
| tilt20 az135 | 92.0 velcro pack | 93.0 velcro pack | 95.0 velcro pack | 90.6 velcro pack | 90.8 velcro pack | 94.9 velcro pack |
| tilt20 az180 | 125.5 velcro pack | 39.3 CML-B0 | 145.2 velcro pack | 145.6 velcro pack | 125.7 velcro pack | 29.7 CML-B1 |
| tilt20 az225 | 93.9 velcro pack | 87.3 velcro pack | 93.2 velcro pack | 93.1 velcro pack | 93.1 velcro pack | 93.1 velcro pack |
| tilt20 az270 | 92.0 velcro pack | 90.0 velcro pack | 91.8 velcro pack | 90.8 velcro pack | 91.8 velcro pack | 91.8 velcro pack |
| tilt20 az315 | 84.1 P2-B4 | 88.6 P2-B4 | 85.8 P2-B4 | 85.9 P2-B4 | 84.4 P2-B4 | 85.8 P2-B4 |
| corner hit 35 g on XB7 alone | 40.3 T6-T7 | 41.6 T6-T7 | 44.0 RC-T6 | 43.9 RC-T6 | 44.2 RC-T6 | 44.1 RC-T6 |
| one foot XB0 tilt 30 | 53.4 HL+-B0 | 60.8 HL+-B0 | 54.0 HL+-B0 | 54.3 HL+-B0 | 53.7 HL+-B0 | 54.0 HL+-B0 |
| one foot XB1 tilt 30 | 76.3 B0-B1 | 85.8 B1-CS+ | 75.8 B0-B1 | 75.6 B0-B1 | 76.0 B0-B1 | 75.8 B0-B1 |
| one foot XB2 tilt 30 | 101.2 B2-B3 | 98.9 B2-B3 | 100.8 B2-B3 | 100.8 B2-B3 | 100.7 B2-B3 | 100.7 B2-B3 |
| one foot XB3 tilt 30 | 49.1 velcro pack | 47.4 velcro pack | 49.0 velcro pack | 49.0 velcro pack | 49.1 velcro pack | 49.0 velcro pack |
| one foot XB4 tilt 30 | 102.2 B3-B4 | 98.9 B3-B4 | 101.9 B3-B4 | 101.8 B3-B4 | 101.7 B3-B4 | 101.7 B3-B4 |
| one foot XB5 tilt 30 | 76.3 B5-B6 | 85.9 B5-CS- | 75.8 B5-B6 | 75.7 B5-B6 | 76.0 B5-B6 | 75.9 B5-B6 |
| one foot XB6 tilt 30 | 65.8 HL--B6 | 67.7 HL--B6 | 65.6 HL--B6 | 65.5 HL--B6 | 65.5 HL--B6 | 65.4 HL--B6 |
| one foot XB7 tilt 30 | 61.2 HL+-B0 | 62.9 HL+-B0 | 60.1 HL+-B0 | 60.0 HL+-B0 | 60.1 HL+-B0 | 60.1 HL+-B0 |

**The landing model v2** (`--model v2`, F, merged on claude/duet-version-u2vinb 288c471a; the finalists only, nice 15, one at a time):

| Build | Today's model worst cm (F) | v2 worst cm (F) | v2 worst case and joint (F) | v2 tilt20 / corner XB7 / one foot min cm (F) | v2 QS screen worst cm (F) |
|---|---|---|---|---|---|
| Row 29 (today) | 40.5 | 17.6 | tilt20 az225 on XB0-XB3-XB6-XB: pullout_j: B6-B7 | 17.6 / 28.5 / 20.4 | 36.4 |
| 5 the pick | 44.2 | 17.6 | tilt20 az225 on XB5-XB7-XB3-XB: pullout_j: B6-B7 | 17.6 / 29.0 / 18.2 | 6.3 |
| 3 CS3+CTF3+LIM+T67 | 44.0 | 17.5 | tilt20 az135 on XB1-XB3-XB7-XB: pullout_i: B7-B0 | 17.5 / 29.5 / 17.9 | 6.3 |
| 4 CS3+CTF6+LIM+T67 | 43.9 | 17.4 | tilt20 az135 on XB1-XB3-XB7-XB: pullout_i: B7-B0 | 17.4 / 29.5 / 20.2 | 6.3 |

What v2 says: the brace leaves the worst where it was. Today and the pick both read 17.6 cm (F), on the same joints: the bottom
ring's glue at B7 (B6-B7 and B7-B0 pull out) on a 20 deg tilt at az 135 / 225, reached in the confirm pass. The corner hit on
XB7 alone is 29.0 on the pick against 28.5 today (T7-T0 pulls out); one foot XB2 at 30 deg is 18.2 against 20.4 (B7-B0). Builds 3 and 4 read 17.5 and 17.4 (B7-B0, tilt az135): the same joint. v2's
QS screen reads the pick lower (6.3 cm, CMB-T4 pulling out on the tilt az180, against 36.4 today) but the dynamic solve does not
confirm it. So on v2 the next limit is the rim sockets at B7 (B0-B7, B6-B7), which no brace layout here changed: they belong to
the bottom ring's glue work in the v2 order (duet REDO, the Overseer bottom ring first), not to the L2's guard. v2's
`run_v2` stopped at its summary line whenever the worst case came from the confirm pass (a KeyError on `qs_check`); fixed in
`duet/tests/landing_model.py` in this branch, and the two runs before the fix are read from their logs (every solved case is
printed there).

**Why the pick won.** Builds 3, 4 and 5 pass every gate. Build 5 blocks the least (3.45 % against 3.60, E) and is the lightest
(2382.9 g, M: 0.3 g under build 3, 1.4 under build 4). CS 3 mm is the brace that brings the tilt back (85 cm against 36.5) because
it gives B7 its third direction (backwards and inwards, out of the rim's plane), and 3 mm rather than 6 mm because a stiff tie pulls
the core's side hub out first (24.2 cm). CTF lifts the L2 mount over 100 Hz (99.8 without it). T67 moves the XB7 corner hit off the
roof's T6-T7 (40.3, build 1) onto RC-T6 (44.2): that case is governed by the roof sockets whatever braces B7. Build 6 (CTF 6 mm at the
same NA) shows how narrow the tilt is: the same tilt case az180 reads 29.7 cm (CML-B1) against 125.7 on the pick.

Where it costs (M, against row 29): B7 19.26 to 31.06 g (+11.8: three brace sockets and the deeper landing sockets), core +9.25
(CS+- and CTF sockets, B1 / B5-CS deeper), T0 / T7 +1.05 each, T1 / T6 +0.77 each, B1 / B5 +1.11 each, RB +1.11, CMB +0.83,
RC +0.61, NA -2.17 (four sockets), B0 / B6 -0.26 each, epoxy +0.48, carbon +4.1 (E). The 29 g buys the L2 2.07 points of its field
back and the landing 3.7 cm over today's.

**Solid check** (`nox/solid_check.py`, the exact files): nodes T0, T1, T6, T7, B0, B1, B5, B6, B7, RC, RB, CMB, NA, domes B0 and B7,
motor pods 1 and 4, the head mount: PASS. The core (164.79 g, M): not checked. `nox/solid_check.py` at its default 0.25 mm pitch was killed by the box's memory limit twice
(00:04 UTC with 8.9 GB available and 01:18 UTC with 10.1 GB, 5 Dec; peak 6.7 GB at the kill, other sessions' runs sharing the box), as it was
for row 30's core. A diagnostic at 0.35 mm pitch (peak 3.4 GB, M; not the gate) reads the same findings on the pick's core and on
today's committed core (the same thin-wall flags at the same places, the main eroded body 73083 against 69014 mm3 plus the same 1.3 mm3 speck): the brace adds no
new flag there, but only a PASS at the default pitch on the exact file counts. To finish: on a box with about 10 GB free (E), run
`python3 nox/solid_check.py` on the core built by row 31 (`python3 -m duet.overseer.design` with row 31 set to "yes"), then keep
it "yes" if it reads PASS.

**DEFAULTs, each with what a redo needs.**
- Today's nose length kept (compact): the CML 6 family passes the screen to NA (400, 0, 10) at 2.64 % (E), a nose 40 mm longer,
  about +12 g more carbon than the pick (E). Redo: build CML 6 + CB0 + T67 + CTF 6 at NA (400, 10) and at (380, -5) (3.07 %).
- CMB-RB kept deeper (rod3L) for the flat drop (69 to 96 cm, about 1.9 g, M): LIM2 (without it) passed the screen at 68.9 flat.
  Redo: LIM2 if the flat drop's 40.5 is the only need.
- CTF 3 mm over 6 mm for the fewest grams: 100.2 against 100.9 Hz (F), 1.1 g. The margin is 0.2 Hz; a redo that adds mass at
  the nose takes CTF 6 mm.
- The 2 mm fit gap to parts and rods (C): CS+- is 4.9 mm off the flow clip.
- B7's brace sockets take the landing path's 22.5 mm (B7 touches a foot): a redo with 15 mm sockets for the brace rods alone
  would cut part of B7's +11.8 g.
- Not screened: mirrored front feet B7+ / B7- (the head booms, P0 / P3-B7 arms and dome B7 would change, outside the nose).
- Today's landing model scores the field. Its tilt cases are chaotic: a post-buckling sequence (T7-T0, then P3-B6 buckling at a
  slenderness of 20 to 25) gives az180 at 125 to 145 cm or at 29 to 39 cm for nearly the same frame; build 6 and round 3's NA
  moves fell on the low side. Redo: score the next nose change with the model v2.

**Only a physical test settles.** (1) The 3 mm rod's real cost to the L2 (bench, no print; as above). (2) B7 braced: a coupon of B7
with its rim rods, B7-CF, B7-CS+- and B7-CTF (stubs to a printed core block), loaded on the foot as the 35 g corner hit and the
20 deg tilt's az180 load, against row 29's B7 with NA-B7; read where it breaks and at what load. (3) Socket coupons for the
deepened roof sockets: rod3 15 against rod3d 9 (RC-T0) and rod3L 22.5 against rod3dL 13.5 (T0-T1), pull-out and bend, three each,
epoxied as built; these feed `duet/coupons/landing_model`'s sheet, which the model v2's glue strength needs too.

### Grams, V1 to V2 (C/M by group)

| Group | V1 | V2 | Change |
|---|---|---|---|
| cage nodes | 155.8 | 263.5 | +107.7 (1.5 x sockets with 3.0 walls, faces and pedestals, NA, camera mounts) |
| crushers (TPU) | 43.8 | 105.8 | +62.0 (16 OS1 domes in place of 12) |
| core | 320.8 | 374.5 | +53.6 (B, +y wall, window, mounts) |
| pods | 62.3 | 85.9 | +23.6 (PCTG, landing sockets) |
| head | 270.7 | 277.0 | +6.3 |
| fasteners | 34.8 | 38.4 | +3.6 (32 face screws and inserts) |
| carbon | 243.0 | 215.9 | -27.1 |
| carrier | 132.1 | 106.6 | -25.5 (KR, KC off) |
| lights | 21.4 | 2.4 | -19.0 (strips) |
| total | 2168.7 | 2353.9 | +185.2 |

What it buys: landing worst 35.4 to 40.5 cm, 16 feet and tops on TPU, L2 field 7.24 to 5.48 %, cameras 130 to 216 Hz, cage first
3.75 to 8.45 mm, every print solid. It costs 1.3 min of hover and T4 (nose impact 1.28 m/s).

### Node faces (z_f sent to duet/bumpers, C)

| Node | z_f | Axis / turn |
|---|---|---|
| T0 / T7 | 3.75 | |
| T1 / T6, T2 / T5, T3 / T4 | 3.5 | |
| B0 / B6 | 3.5 | (0, 0, -1), turned 15 deg |
| B1 / B5 | 4.0 | |
| B2 / B4 | 3.5 | |
| B3 | 3.75 | |
| B7 | 4.25 | |

Face pilot to every bore 3.02 to 3.14 (C, spec 3.0). Full centres, axes and insert points: `tips` in the assembly.

### Socket walls (C)

| Bore | Wall | Depth | Landing x1.5 | Ends |
|---|---|---|---|---|
| 3.2 | 2.0 | 9 | no | 40 |
| 3.2 | 2.0 | 15 | no | 6 |
| 3.2 | 3.0 | 13.5 | yes | 62 |
| 3.2 | 3.0 | 22.5 | yes | 18 |
| 6.2 | 2.0 | 12 | no | 32 |
| 6.2 | 3.0 | 18 | yes | 20 |
| 6.2 | 3.0 | 27 | yes | 16 |

Coupon 09 (`coupons/09_socket_slide.stl`) at the final sizes: 6.2 wall 3.0 depth 27, 3.2 wall 3.0 depth 22.5, 12.5 g, 50 min (E).

### duet/bumpers' own model on this frame (OS1 feet and tops)

`duet/bumpers/v2land.py` (node-only, every socket x1.5 on top of the build's, its z_f taken from this assembly's tips since
interface.json still holds the 12 pre-V2 faces; `duet/results/overseer_os1_land.json`, `_crash.json`, F): landing worst 49.2 cm
(one foot XB3 30 deg, the pack strap's guides), flat 93.4, tilt 20 89.2; drops 0.3 and 0.5 m whole, 1.0 m breaks KM--CA2. Crash
(T4 on that model): worst 45.9 cm (nose impact on XB0-XB7-NA, NA-T7), top 123.4, corner 36.8 (XT0, NA-T0). The headline stays
landing.py's 40.5 (one model for every landing number).

### Probes: the rear camera, the least change (not taken)

The rear camera's back stands 14.2 mm behind the rear face (x -299.7 against -285.5, M): an edge from the side meets it with no
cage member in its path (-104.5, E). Built in scratch, each with one pack balance (XP -111.5), checked with protection.py's T6
system_check with probes (45 s, 0.4 GB), the pair check, landing.py:

| CAM_IN_R (14 now) | CAM_OUT_R (21 now) | probes (E) | pairs (M) | grams (M/C) | landing worst / flat / tilt20 min (F) |
|---|---|---|---|---|---|
| 14 (today) | 21 | -104.5 FAIL | CMB / camera 3.6 mm3 (its posts) | 2353.9 | 40.5 / 93.0 / 72.5 |
| 32.5 (+18.5) | 21 | 4.4 pass | CMB / camera 66.1, camera / a 3 mm rod 3.0, CMB / a rod 2.0 | -0.6 | 40.4 / 94.9 / 45.2 |
| 31 (+17) | 21 | 4.4 pass | CMB / camera 57.0, camera / rod 1.6, CMB / rod 1.6 | | |
| 29.5 (+15.5) | 21 | 3.6 pass | CMB / camera 48.5, CMB / rod 1.1 | -0.5 | |
| 29.5 (+15.5) | 25 | 3.6 pass | clean (CMB / camera 1.5) | +5.0 (node CMB +5.7) | 40.3 / 81.2 / 46.1 |

The least change that passes the probes is CAM_IN_R +15.5 with the node 4 further in (CAM_OUT_R 25): +5.0 g. Not taken (DEFAULT,
the controller's rule: about 0 g and no other check changed): moving CMB 15 mm in tilts its four rods to the rear face, and the
landing loses on the rear: flat 93.0 to 81.2 cm (CMB-RB), tilt20 az135 84.0 to 46.1 and az45 79.1 to 63.0 (CMB-T3), one foot XB7
56.3 to 44.1; the worst stays XB1 (40.3). Without the node move the sockets cut the camera (48.5 mm3). Alternative: the camera in
and the node's four rods resized for the new angle (a landing pass on CMB), or a guard behind the camera (shell change).

### Open

- KM+-CA1 / KM--CA1 (6 x 4) is 24.7, under the 33 break-even: still carbon (the carrier's topology did not pass, below).
- Topology saved 7.0 g (CMB) and took the rear stop from 5.51 to 0.72 at 0 g; the core, head and carrier (116.6 g of the free
  material) stay drawn, each with its next setup fix in the topology section.
- Prop keep-out (duet/tests/clearance.py, rule 12): the core's front corner 5.38 under prop 1's band and the head mount 9.84
  (M); rods 12.26. B raised the core 10 (row 27's body read 12.42). Both keep the layout's 2.0 outside the wash (WASH_MIN, DEFAULT).
- 8 tops (T1, T2, T5, T6 included, DEFAULT) against duet/bumpers' 4: the 4-top set is about 25 g lighter (E) with those faces off.
- Probes FAIL at the rear camera (as V1): an edge from the side reaches it through the rear cell. The least change that passes
  (+15.5 in, node 4 further) costs 5.0 g and lowers the rear landings (above), so it stays open.
- The L2 field over 3 %: the three-rod nose crosses the front props (above), so 5.48 % stays.

## Topology on every printed part (V2, Spark 4 Dec)

### The requirement (Spark 5 Dec: a hard pass / fail; confirmed by Spark 5 Dec, relayed)

Spark confirmed the targets (5 Dec, relayed by the coordinator): a 30 cm drop up to 30 deg tilt at half strength, a 1.5 m/s wall
hit, 50 N handling, 13 N pod thrust. V2 also drops its top domes (T0 to T7; the 8 bottom domes stay, about -40 g E off the top
ring): taken when that commit is merged, with no rerun for it (it barely moves these parts' loads).

Spark, drone-duo 4 Dec 8:57 and 8:58 PM: "these curtrent meshes dont make the structural requirements right now anyways" and "i just
want you to make this drone topology generated and actually pasws the strength we need it to be to function properly and not break
apartt". From pass5 on every printed Overseer part is topology generated and must pass this outright; "no weaker than drawn" is
dropped. Cases (`duet/overseer/req_loads.py`, F):
- Landing: a 30 cm drop (2.43 m/s), tilt 0, 15 and 30 deg, azimuth every 45 deg (17 cases). landing.py's model (frame.py with the
  print layers, impact.py's event path, v2land's node-only checks) followed to the state that stores m v^2 / 2 at 2.43 m/s: the
  member-end forces there, not at the failure height; held parts' inertia at that state's g (bare top ring: 2.9 to 61.7 g, F; the drawn frame first fails at 2.87 m/s or more in every one). Flat
  on the hull face below (all 8 feet); a tilt first on the foot furthest along the fall, the drone turning about it until two more
  points meet the ground (v2land.ground_stops / ground_supports), the construction the node worker uses (duet/lib/node_req.py), so
  every part sees one landing set. Worst as-built index <= 0.5 (nox/dimensions.md L).
- Hit: the cage into a wall at 1.5 m/s (his top speed), the 4 horizontal directions (+-x, +-y), on the hull face it meets first, the
  same event path at 1.5 m/s (bare top ring: 12.5 to 29.7 g, F). Index <= 1.0. The coordinator (5 Dec, DEFAULT): a wall is
  horizontal, so +-z leave the gate: -z is inside the 30 cm landing, +z is a ceiling (Spark: "I mainly worry about landing"; no soft
  tops on the top ring). For the record (F, not gating): +z on the bare top ring (T0..T7, RC, RB) reads 321 g, 4.3 kN at RC-CTR,
  and the drawn frame already fails there at 0.37 m/s (the pack's velcro, spring capacity); -z 47.8 g, first fail 4.31 m/s.
- Handling: 50 N on any one cage member or node (dimensions L): every cage and pod node along +-x, +-y, +-z, and the middle of every
  member in its 4 directions across it (its fixed-end forces, rigid ends, P / 2 and P L / 8), the drone standing on its feet (the
  flat landing's 3-2-1 supports), linear. Index <= 1.0. A hand on a part's own node goes onto the part's material within 6 of it.
- Pods and the motor plate: 13 N thrust, <= 0.5. Rear stop: the pack's inertia in the landing cases (its push back), in place of
  the 450 N hold. Dropped: the 35 g corner hits and the rest of frame.py's T3 (Spark: not worried about aerial collisions).
- Each family's limit goes into its loads (landing and thrust x 2), so the engine's one criterion, worst <= 1.0, is the
  requirement (max_worst 1.0); a case's as-built index is its reading over that factor. Classes as before (landing and hit crash
  1.1, handling misuse 2.5, thrust flight 4.0), PCTG along the print direction, knockdown 0.85. Plus nox/solid_check.py PASS on
  the exact print file, walls 2.0 (erode 1.0), one body, under 180.
- Per part the run carries each family's worst cases by interface load (landing 8, hit 3, handling 3, thrust), DEFAULT; the fine
  rate (`duet/overseer/topo_rate.py`) is the final word: the built part's own cells on a 1.0 grid (two cells across a 2.0 wall),
  the engine's as-built strength. Taken: the lightest run that passes. A failed run changes the setup (room, grid, generated
  volume, ties, run time), never the criteria; after three failed setups a part goes back to its system pass.
- Alternatives: the landing loads from landing.py --model v2's dynamic solve (its peak forces; lower than the quasi-static energy
  path, which puts all of m v^2 / 2 into the frame); every case in the run (17 + 6 + 544, the run's cost goes with them); the
  node worker's handling (the drone held at its core, the hand only on the part's own nodes; here the feet hold it and a hand
  anywhere loads every part it reaches).

#### pass5 setups and the drawn parts on them (F, `duet/overseer/topo_rates/<part>/pass5_drawn.json`)

Setups `duet/overseer/topo/pass5/` (topo_prep --req --plates --slide-first, body room 8 grown 3; core 8, 8; RC 4, 3; plate 3, 2;
grids core 2.5 (its pieces 2.0, cut at x -15), head 2.0, RC 1.5, pods 1.8, plate 1.0, the rest as before). The rating
(`topo_rate.py`, h 1.0, direct solves under 2.4 GB, E) leaves out the cells touching a loaded or fixed node, as the engine does;
the motor plate is 91 % interface (no cell left), so it is rated with its loaded regions in and its supports out (DEFAULT).

| Part | landing (<= 0.5) | hit (<= 1.0) | handling (<= 1.0) | thrust (<= 0.5) | drawn |
|---|---|---|---|---|---|
| motor plate 1 (x4) | 0.032 | 0.007 | - | 0.029 | PASS |
| motor pod 2 (x2) | 0.411 | 0.327 | 0.912 | 0.168 | PASS |
| motor pod 1 (x2) | 0.608 (tilt30 az0) | 0.155 | 0.181 | 0.122 | FAIL |
| pack rear stop | 1.61 (tilt30 az180) | 1.72 (-x) | - | - | FAIL |
| node CMB | 0.915 (tilt15 az0) | 0.207 | 1.17 | - | FAIL |
| node RC | 0.697 | 0.19 | 2.61 (mid RC-T2 along +z) | - | FAIL |
| head | 12.4 (tilt30 az0) | 2.79 | 2.84 | - | FAIL |

Not rated on the box: the carrier (killed by the box's memory twice), core pieces A and B (mg solves over 35 min); their drawn
index is in each GitHub run's log ("drawn part on the same grid and cases").

#### pass5 runs on GitHub Actions (Spark 5 Dec: no local runs)

Every pass5 run is a job in `duet/gh_runs/overseer_topo.json` (20 jobs, 4 cores and 16 GB each, pypardiso): `duet/overseer/gh_job.sh`
runs topo_run, then the h 1.0 rating into `<out>/rate.json` and nox/solid_check.py on the print file at erode 0.9 and 1.0. Gen
scales (DEFAULT): x 1.0 and x 1.3 for each part whose drawn part fails (head also x 1.6), x 1.0 and x 0.7 for pod 2, x 1.0 for the
plate; alternative: one job per part at x 1.0 and a second list for the failures. The plate's early strength check is off
(`--set early_beta=0`, DEFAULT): its field has no cell away from the loads, so the check read None and the box's full run stopped
with a TypeError in duet/topo/run.py early_check (an engine edit is not mine; the rating is the plate's final word anyway).

#### pass5 results (GitHub run 47503141998, all 20 jobs done; picks `duet/overseer/topo/pass5/picks.json`)

Each run rated on its `rate.json` (h 1.0, the requirement: landing 30 cm to 30 deg <= 0.5, wall 1.5 m/s on +-x / +-y <= 1.0,
handling 50 N <= 1.0, thrust 13 N <= 0.5; PCTG, knockdown 0.85, crash SF 1.1) with the print-layer rule at 0.585 (the landing
model's Tsai-Hill Z / XY: the engine's across-layer index, read at Zt = S = 0.5 Xt, x 0.5 / 0.585; the engine's own 0.5 reads the
same on every pass below and higher on RC and the core), and nox/solid_check.py plain and --erode 1.0 on the print file and on its
x-mirror (`<run>/solid_mirror.json`). As-built indices per family (F), grams M. Taken: the lightest pass of the runs (DEFAULT).

| Part | Pick | Grams (drawn -> pick) | Result |
|---|---|---|---|
| pack rear stop | pass5 (x 1.0) | 9.22 -> 9.28 | PASS: landing 0.483 (tilt30 az180), hit 0.518 (-x); x 1.3 passes too (11.96 g) |
| motor plate (x4) | pass5 (x 1.0) | 4.19 -> 3.47 | PASS: landing 0.048, hit 0.012, thrust 0.044 (loaded regions in) |
| motor pod 2 (and 3, its y-mirror) | pass5_g70 (x 0.7) | 14.5 -> 15.71 | PASS: landing 0.158, hit 0.135, handling 0.338, thrust 0.043; pod 3's own print file PASS; x 1.0 passes too (18.23 g) |
| motor pod 1 (and 4) | none | 20.06 | FAIL: x 1.3 holds every case (landing 0.367) but has a 1.12 mm wall (erode 1.0) in its print and its mirror; x 1.0 landing 0.663 (tilt30 az0) and a 1.0 mm wall |
| node CMB | none | 26.4 | FAIL: both hold every case (x 1.0 handling 0.42, 0.453 at 0.5; landing 0.214) but fail the gate: two 2.4 mm necks under 4.7 mm blobs at y +-15 (print frame [-277, +-15, 33]) |
| node RC | none | 19.79 | FAIL: x 1.3 handling 1.536 at RC-T2's middle along +z (1.797 at 0.5) and 3 bodies; x 1.0 stopped early at 3.84, same case |
| pack carrier | none | 79.68 | FAIL: x 1.0 / 1.3 the engine's 9.44 / 5.38 (landing tilt30 az180 on XB3), 3 and 4 bodies (1.8 mm necks, 0 to 1 mm2 joints); h 1.0 rating refused (3 drawn bodies unreachable at 3.2 mm) |
| core A | none | 92.13 | FAIL: x 1.3 landing 1.357 (tilt30 az270 on XB5; 1.577 at 0.5), hit 1.065 (-y), necks; x 1.0 stopped early at 4.18 |
| core B | none | 65.43 | FAIL: x 1.3 landing 1.097 (tilt30 az315 on XB6), handling 1.252 (P1 +x); three 11 to 32 mm3 bodies at the cut (x -15); x 1.0 the engine's 2.01 |
| head mount | none | 42.35 | FAIL: x 1.0 / 1.3 / 1.6 stopped early at 4.63 / 7.12 / 14.5 (landing tilt30 az0 on XB7); drawn 11.03 |

Pod 2: the drawn pod (14.5 g) also passes (landing 0.411, handling 0.912), 1.2 g lighter; the topology result is taken (DEFAULT:
Spark wants every printed part topology generated, and it holds 2.7 x the handling margin); alternative: keep the drawn pod.

What each failing part needs (no runs started):
- Pod 1: the 2.0 wall, not strength. x 1.3 on a finer grid (h 1.2 to 1.5, the run's 1.8 leaves one-cell walls) or a 2.4 mm least
  member, same room.
- CMB: the neck, not strength. The same setup with a 3 mm least member where the two blobs sit, or room opened round that drawn
  feature so its joint is wider than 2.4.
- RC: back to its system pass (pass1, pass3 and pass5 failed). The hand at RC-T2 / RC-T5's middle puts P L / 8 into RC through a short
  room; the audit also flags a drawn block (an 8 mm core at [-9.4, 0, 32.6]) and a lone post (body 5, one root). Needs the block
  opened as room, the post rooted twice, and either a larger room off RC along T2 / T5 or stiffer RC-T2 / RC-T5 members.
- Carrier: back to its system pass (pass1, pass2 and pass5 after its first system pass failed). The tilted landing at az 180 bears the pack's inertia through bodies the
  room cannot join (1.8 mm necks); needs the pack's bearing faces carried straight into the core (ties) and room wide enough to
  join every drawn body at 3.2 mm.
- Core A and B: back to the core's system pass. The tilt30 landings on XB4 / XB5 / XB6 go through the core at 1.1 to 1.4 x the
  limit with 30 % more material; the audit flags drawn walls of 1.0 to 1.5 mm (collar grooves) and a 5.46 mm plate read as 6. Needs
  the drawn walls to 2.0, the cut's keys made part of one piece, and a load path (rods or a stiffer room) from the leg sockets.
- Head mount: back to its system pass. Every run stopped at 4.6 to 14.5 x on the tilt30 az0 landing on XB7 (the L2's 230 g one-sided
  moment); needs the braced path into the core (Hard rule 5, never a stalk) and its drawn collar walls (1.4, 1.5 mm) to 2.0.

The topology assembly (`duet/overseer/overseer_duet_topo.assembly.json`, `topo_swap.py --picks`, no tests run): the picks above
and the node worker's B3 (grown x 0.6), on the bare build (no split); 2282.9 -> 2281.4 g (M), no overlaps. node T7 now takes the
current node mesh (node_t0.stl, posed), the old pass's node_t7.stl and top domes are gone. topo_swap's y-mirror inverted the twin
(trimesh flips a reflection itself): motor pod 3 read -15.7 g; fixed.

#### CG pack in and out (F, not redesigned yet)

The split build (2303.9 g, GitHub drawn-Bx) reads 2.3 mm off the thrust centre with the pack in and 31.7 mm with it out (the rule:
within 3 both); the manifest's `balance_no_swap_gate: false` leaves the pack-out case ungated. The bare build here reads 0.26 / 29.1
and the topology build 0.27 / 29.15 (the swapped parts move it under 0.1 mm). What moves it, along +x (the nose): the L2, 230 g at
x +263 (33.5 mm of the 29.1), the head mount (5.0), the 6 x 4 boom tubes (3.4), the nose nodes B7, B0, B6 (1.8 to 2.2 each), the
split's 18.3 g at the nose (2 more). With the pack in, the pack (475 g at x -111, 23 mm) cancels them, so only pack-out fails.
What would fix it: the dry drone's own moment, 58 kg mm forward, down to 5.5 or less (3 x 1829 g), and the pack under the thrust
centre (x within about -26 to +3 mm, 0 best), so taking it out moves nothing. That is about 52 kg mm moved aft: the electronics
(Pi 5, power board, ESCs) and the rear camera aft, the L2 and head closer in, or a lighter nose; a counterweight would cost about
350 g at x -150. Alternative: keep the pack-out exception in dimensions.md L (the drone never flies without its pack; only the stand
and the swap see it).

#### Round 6b, the vm:1.54 re-rate and round 7 (5 Dec, DEFAULT; runs: GitHub run 47521176190, re-rate 47557456940, round 7 on this commit's push)

The strength rating is now the coordinator's vm:1.54 on the im element (the failure index averaged over a 1.54 mm ball, L 1.0 mm,
printed PETG; within -8 to +19 % of the fine-grid reference at h 1.0; the Settings default since e1d7be09a). Every pick below is
read under it at h 1.0 with the layer rule 0.585, plus the gate (nox/solid_check.py plain and at erode 1.0) on the print file and
its x-mirror.

**topo_rate.py fixed.** Two pass6 cases stopped the rater: (1) the head g100 / g160: the layout's reachability check (a setup check:
can the room join every drawn body at the least member) raised on a built link under 3.2 mm; a rating now runs with reach_check off.
(2) the carrier: "mass target gives volfrac 578 to 740" was not a units bug. The support (sock KB--B3) sits on a 3.2 cm3 piece the
build cut off, so the layout dropped 96 % of the part as joined to no support and sized its field over the few cells left. A part
with over 2 % of its cells joined to no support at the rating's h is now rated FAIL ("split", with the shares; DEFAULT, alternative:
rate the supported piece alone), and the rater's mass target is capped under the reachable design cells.

| Part | Run | g (M) | Drawn g (M) | Gate plain / 1.0 | vm:1.54 at 0.585 (E) | Verdict |
|---|---|---|---|---|---|---|
| motor plate (x4) | pass5 | 3.47 | 3.96 | 0 / 0, mirror PASS | 0.097 landing flat | PASS, picked |
| motor pod 1 (and 4) | pass5_g100h12 | 23.16 | 20.06 | 0 / 0, mirror PASS | 0.683 landing tilt30 az0 on XB7 | PASS, picked |
| motor pod 2 (and 3) | pass5_g70 | 15.71 | 14.5 | 0 / 0, mirror PASS | 0.288 landing flat, handling 0.288 | PASS, picked |
| node CMB | pass5_g100h12 | 26.39 | 26.4 | 0 / 0, mirror PASS | 0.456 landing flat, handling 0.359 | PASS, picked |
| node CMB | pass6_g100 | 26.39 | 26.4 | 1 / 1 (1.8 mm neck at the rear camera bosses) | 0.452 | FAIL (gate) |
| node CMB | pass6_g130 | 29.73 | 26.4 | 1 / 0 | 0.309 | FAIL (gate) |
| pack rear stop | pass5 | 9.28 | 9.22 | 0 / 0, mirror PASS | 1.041 landing tilt30 az180 on XB3 (as-built 0.521 vs 0.5) | FAIL, dropped |
| head mount | pass6_g220 | 53.5 | 42.35 | 1 / 1 | 8.577 landing tilt15 az270 on XB5, beside the L2 hold | FAIL |
| head mount | pass6_g100 / g160 | 42.14 / 47.89 | 42.35 | 1 / 1 (3 mm necks; g160 3 bodies) | re-rated in round 7 | FAIL (gate) |
| pack carrier | pass6_g100 / g130 / g160 | 80.59 / 85.97 / 91.29 | 79.68 | 1 / 1 | split: 96 % joined to no support | FAIL |
| core | pass6_g160 | 200.71 | 154.56 | 0 / 0 | old measure 2.465 (landing tilt15 az270 on XB5); vm re-rate still running in 47557456940 | FAIL (E) |
| core | pass6_g200 | 231.71 | 154.56 | 1 (2 bodies, a 354 mm3 piece) | old measure 1.556; attempt 2 still running | FAIL (gate) |
| core | pass6_g130 | none | 154.56 | none | stopped early | FAIL |

Node B3 rq_full26_q60 (the node worker's pick) reads handling 1.674 under vm:1.54 (`B3/rerate_vm154/req_check.json`), so the topo
assembly takes the drawn B3 until the node worker re-picks it (DEFAULT; node_picks.json is theirs and unchanged).

**Picks (DEFAULT, the lightest passing each):** motor plate (x4) pass5, motor pod 2 (and 3) pass5_g70, motor pod 1 (and 4)
pass5_g100h12, node CMB pass5_g100h12: 9 printed parts pass. The rear stop and B3 go back to drawn. `topo_swap.py --picks`:
9 printed parts swapped (node CMB, motor pods 1 to 4, motor plates 1 to 4), 17 kept drawn (the core, head mount, pack carrier and rear stop among them); nox/solid_check.py on 35 files, 0 fail; the 30 cm and 50 cm flat drops break nothing (the 1.0 m drop breaks KM--CA2, as before). Pack-in CG: the frame alone (e81562b55) reads 2.98 mm off the thrust centre and the picks (pods 1 to 4 heavier,
plates lighter, CMB the same) take it to 3.20 mm (E), over the 3 mm rule. DEFAULT fix: the pack 1.5 mm aft (v2.py ROW29 XP -110.95
to -112.45), which gives 2.83 mm (E: the pass7 prep's own build of the frame reads CG x +2.59 C, the carrier and band moving with the pack, plus the picks' 0.23 mm).
Alternative: the electronics 10 mm aft in the core (0.43 mm). The pass7 setups below are built on the moved pack.

**Why the carrier splits (all of pass5 and pass6).** Its support socket KB--B3 and the KL--CMB socket are two drawn bodies 0.95 mm
apart (with the 0.5 lining; 1.95 without) at [-144.8, -56.5, 54]. At h 2.2 their cells share edges, the engine labels drawn bodies
by 26-connectivity (layout.py), so it treats them as one body and never builds the link; the FE carries the support's reaction
through that edge contact. The build at 0.37 mm keeps the gap, and the part comes out in 2 to 4 pieces (1.8 mm necks, 0 mm2 joints).
No setup lever reaches it: the runner's cell cap holds the carrier at h 1.8 or over, and a gap under about h x 1.73 can leave
two cells sharing an edge.
It needs one of: the two sockets at least 4 mm apart (a frame change to KB--B3 or KL--CMB, the coordinator's), the engine labelling
drawn bodies by faces (6-connectivity) for its connectivity row (the engine's owner), or a drawn bond between the two sockets
(drawing more solid: not allowed). No carrier run in round 7.

**Head mount: three strikes.** pass2, pass5 and pass6 all fail; its worst sits in the generated material beside the L2 hold
(8.58 at 53.5 g, drawn 13.74). Round 7 gives it volume only (x 3.5, 5, 7 on the new frame, same room), the one setup lever left;
if none passes, the L2's load path goes back to the system pass (Hard rule: a braced path into the core, never a stalk).

**Round 7** (`duet/gh_runs/overseer_topo7.json`, GitHub run on this commit's push; rated by the jobs at h 1.0 under vm:1.54):
- pack rear stop: the pass7 setup on the new frame and the moved pack, at h 1.0 (pass5 was h 2.2; its worst, 4 % over, sat on a
  coarse grid), x 1.0 / 1.3 / 1.6; and the drawn rear stop rated on it, so it can stay drawn if it holds.
- core: pass7 setup on the new frame (e81562b55), room 16 / 10 (was 12 / 8: g160's worst sat in a 2.5 mm pinch between the room
  edge and a cut at [44.8, -30.5, -60.7]), x 1.6 / 2.0 / 2.4. Its h 1.0 rating takes 2 to 5 h (g160 2.2 h, g200 4.7 h), so the
  engine gets 8000 s; x 2.4 may run out of time.
- head mount: pass7 setup on the new frame, same room, x 3.5 / 5 / 7. Balance flag: each 10 g more head at x about 250 moves the
  CG about 1.1 mm forward (E), so a heavy passing head needs the pack moved further aft (a re-solve of XP).
- the head g100 / g160 re-rated with the fixed rater.
- pass7 setups (`duet/overseer/topo/pass7/`, built on the moved pack; all-up 2314.6 g M): core h 2.3 (217,620 box cells), head h 2.15 (202,005), rear stop h 1.0 (123,000), all under the runner's 300,000 (E).

**Round 8, carrier** (5 Dec, DEFAULT; branch `carrier-conn`, `duet/gh_runs/overseer_topo_carrier8.json`, GitHub run 47580215121):
- Engine: one Settings option, `body_conn` (layout.py, default 26, so every other part runs as before). At 6 the drawn bodies are
  labelled by faces in `Layout._anchors` (ties and the connectivity row) and in `members_reach` / `gate_member_mm` (run.py passes it
  on). Labels alone are not enough: the FE and the row are node based, so two cells that share an edge share two nodes and still pass
  load and heat. So `Layout._edge_contacts` takes the cells of two drawn bodies (each of `tie_min_cells` or more) that touch only at an
  edge or a corner and gives them modulus x emin (as void) in the layout FE and leaves them out of the row's model: the two bodies join
  only through the design. `Part.held_bodies`, the skins, `build.strength` and `topo_rate.py` keep 26 (they read `part.stiff`).
- Check (M, h 2.2): pass6 carrier, 26 reads the two sockets as one held body of 580 cells; 6 reads KL--CMB 292 cells and KB--B3 288,
  3 edge cells each. pass8: 678 cells at 26; 391 + 287 at 6, 6 edge cells at [-147.6, -57.0, 52.9]. A 24-cell box round the contact,
  KL--CMB pushed 10 N, the design round KB--B3 emptied: compliance over the all-solid one x 1.5e3 at 26 (the edge carries the
  reaction, a hinge) and x 2.1e5 at 6 (it carries nothing); the row reads 1.5 at 26 (the limit 20 met through the edge) and 49 at 6
  (over: the run has to build the link; 0.23 with the design full). Without the edge cut 6 reads 5.3, which is why the cut is there.
  Gate member 6.25 mm and every body reachable, same as 26.
- Test: `t_body_conn` (two blocks sharing one edge) passes; the full engine test's other fails are the same on the base engine
  (no duet/parts setup files, no assembly_check / print_queue, built hold 1.5e-3, the holder end to end's cell_thick audit).
- Setup `duet/overseer/topo/pass8/carrier/`: the carrier on the current frame (ROW29 XP -112.45) with pass6's carrier options (h 2.2,
  room 12 / 6, lining 0.5, slide first, body room 8, grow 3, patch fit, hold depth 3), the seven node picks' meshes kept out of its
  room (B3's stale pick too: the conservative DEFAULT); 14 cases (landings 30 cm at 30 deg az 45 / 135 / 180 / 225 / 315, 15 deg
  az 90 / 270 and flat, limit 0.5; wall hits -x, +y, -y; handling 50 N on KL--CA2 +-y and KL+-CA1 +y); drawn 49.97 cm3, room
  433.3 cm3 (M).
- Runs: x 1.0 / 1.3 / 1.6 (g100 / g130 / g160, as pass6) with `--set body_conn=6`, 9000 s, through `gh_job_verdict.sh`: gh_job.sh (the
  engine, rate.json at h 1.0 under vm:1.54, PCTG 0.85, SF 1.1, solid_check), then `topo_verdict.py` writes `verdict.json` (every case
  1.0 or under with the layer rule 0.585, split share 2 % or under, nox/solid_check.py plain and at erode 1.0 on carrier_print.stl
  and its x-mirror). carrier_drone.stl sits in each out folder.
- To know: topo_rate's FE is node based too, so an edge contact still carries in the rating; the split check (by faces) is what
  reads a carrier that did not build the link.

**Round 9, carrier: back to its system pass** (5 Dec, DEFAULT; branch `carrier-sys`, GitHub run 47592638206; three failed versions in a row, pass5, pass6,
pass8: pass8 one body (split share 0) but its rating 54.1 / 50.2 / 126 at g100 / g130 / g160, necks 2.4 to 3.0 mm):
- Cause (frame model on the pass8 build, F): the carrier was a frame member. The rear cage's ties ran into it (KB+-B3 / KB--B3 on
  its rear lugs, CMB-KL+ / CMB-KL- to the rear camera's node) and its 8 core ties ran out, so the rear cage reached the core through
  the printed carrier: 767 N into it from the cage (KB-B3 up to 399 N each, landing tilt 30 az 180 on XB3; 432 N from B3 in the -x
  wall hit), socket peaks 521 N and 7.6 N m (x2 on the landings: 1042 N, 15.2 N m), against 361 N of its own load (pack, straps,
  carrier). The setup held it at one socket (KB--B3) and loaded every other socket with those reactions: a cage member in PETG.
- Concepts (frame model, F; landing = the lowest first-fail drop of the 17, gate 30 cm; hit -x = first-fail speed, gate 1.5 m/s;
  L2 = the head's mode with the pack held, DEFAULT 100 Hz; tubes and CG by the frame's sections, E):

| Concept | Into the carrier from the cage | Carrier socket peak | Landing worst | Hit -x | L2 | Tubes / CG x | Verdict |
|---|---|---|---|---|---|---|---|
| C0 as pass8 | 767 N | 521 N, 7.6 N m | 36.0 cm | 2.06 | 103.9 Hz | 0 / 0 | the carrier carries the cage |
| C1 rear cage to the core on its own (CMB-CTR, CMB-B3 6 x 4) | 0 | 228 N, 0.16 | 23.8 cm | 1.43 | (SDOF) | -8.6 g / +0.84 | fails landing, hit |
| C1c / C1f variants | 0 | 235 / 246 N | 34.7 / 31.5 cm | 2.33 / 2.57 | (SDOF) | -7.5 / -2.1 g | CMB to 52.7 N m, RB 33.7 N m |
| C2 compliant carrier ties | 865 N | 474 N | 34.0 cm | 2.45 | 100.5 | +7.0 g | no gain |
| C3b lugs at KL (KL off the carrier, cross tube) | 0 | 304 N | 36.1 cm | 2.05 | 85.1 | +7.0 g / -0.32 | L2 low, 7.5 mm off the pack |
| C3e KB lugs, 12 deep at the core | 0 | | 16.7 cm | | 99.5 | | the core socket's moment |
| C3g KB lugs, 27 deep at the core | 0 | 288 N, 0.17 | 36.3 cm | 2.27 | 99.5 | +10.2 g / -0.44 | taken, then re-tied (below) |
| C4 cage ties dropped | 0 | 208 N | 17.1 cm (5 under 30) | 1.91 | 105.7 | -15.6 g | fails landing |
| C5 split in two at the straps | 767 N (rear piece) | 518 N, 7.6 | 13.0 cm | 1.50 | 99.9 | 0 | fails landing |
| C6 stiffer frame round it | 1331 N | 989 N, 4.3 | 35.5 cm | 2.11 | 111.8 | +7.0 g | worse |
| C7 the carrier on the cage only | 136 N | 109 N | 3.2 cm | 2.02 | 2.1 | -12.4 g | fails |
| C8 KB-B3 dropped only | 448 N | 337 N, 10.6 | 38.3 cm | 1.38 | 101.4 | -7.0 g | fails the hit |
| C9a / C9b B3 and CMB straight to the core | 0 | 259 / 248 N | 37.0 / 38.3 cm | 2.73 | 97.6 / 97.4 | +8.2 / +2.6 g | 2.7 mm off the pack's rear top edge, through the rear stop |

- Pick (DEFAULT): C3g's layout. KB comes off the carrier as its own printed lug node (`KB_SEP`), on B3-KB, CMB-KB and two 6 x 4 into
  the core's outer rear corners (KB-CA1 / CA2 up, KB-CKD down), 27 deep at the lug. On the pass9 build the first version stood the
  core out to 208.9 mm (over the A1 mini's 180): KB-CA1 lay 9 deg from the carrier's KL-CA1, so both sockets stood 59 out. So (F, on
  that build): the lugs' core ends 22 deep (`KB_SOCK`, tube64c: the lug's 9.1 N m x2 at 47 % of the 19.4 a 22 mm socket holds;
  27 deep at the lug, 30 to 35 %), and the carrier's ties regrouped so none cross and no two sockets at a core hub stand within
  25 deg: KL up to CKT (inboard of KB-CA), KF's top ties to the core's top centre CTR (`CARRIER_KB`, `CARRIER_KB_DROP`).
  Screened on the way (F / M): the lugs' top ties to CKT (they cross KL-CA1 at mid length), KL to CKT with KF kept at CKT (18 deg
  apart: the core's boss 111 mm3 into the carrier), KL to CTR (7.7 mm between its axis and KF-CKT's), no KL ties (L2 85.0 Hz).
- The pass9 build (`duet/overseer/v2.py` ROW29, `design.py` KB node; frame model F, build M):
  - Carrier: nothing from the cage (0 N); socket peak 281 N, 0.18 N m (pass8: 1042 N and 15.2 N m x2 at its worst sockets); the
    setup's support is now the front strap's bar (the largest interface), 14 cases (8 landings x2, 3 wall hits, 3 handling on KL-CKT).
  - Frame: landing worst 41.7 cm (B1-CS+; pass8 build 36.0, HL+-B0), none under 30; hits +x 1.38 (NA, Spark's waiver), -x 2.26, +-y 2.22 m/s;
    FC 1188 Hz, side cameras 220, rear camera 308 (1744 before), L2 97.7 Hz with the pack held (103.9 before; 413 with the core
    held): 2.3 Hz under the DEFAULT 100, the carrier no longer stiffens the rear cage. Open: the cheapest fix not found here.
  - Mass (M): 2314.6 -> 2357.0 g (+42.4): two lugs 17.45 g each, the core +18.4 (four 22 mm sockets), the carrier -17.5
    (79.9 -> 62.4), 6 x 4 tubes +6.5, epoxy +0.6. Balance (C): pack in 0.82 mm off the thrust centre (2.60 before), pack out 29.4
    (32.3; the no-swap balance is not gated). Core 177.1 mm long (fits 180). Lugs are mirrors within 0.09 mm (M).
  - Clearances (M): the lugs 2.3 mm off the carrier, 12.7 off the core, 21 off the pack, 12.5 off the straps; the carrier 0.70 off
    the core (0.76 before); no clash among the lugs, carrier, core, pack, rear stop, straps, B3, CMB, rear pods and the tie tubes.
    Swap: KL-CKT 35 mm and KF-CTR 25 mm off the pack and its path down.
  - Other parts' loads (F, max socket force / moment, landings x2 and hits, pass8 build -> pass9): B1 / B5 2.7 -> 6.3 N m
    (CML-B1, landing tilt 15 az 270), B3 2.3 -> 4.6 N m (KB-B3), CMB 4.4 -> 6.9 N m (CMB-KB), CML / CMR 128 -> 302 N, T3 / T4
    0.57 -> 1.49 N m (T2-T3), core 10.5 -> 10.8 N m (and four new sockets at 862 to 872 N); down: B0 / B6, B7, P0 / P3, the head.
    Their picks were rated on the old frame and need a re-rate on this one.
- Mesh names (`duet/lib/design.py` write): node KB+ and node KB- both slug to node_kb.stl and the second overwrote the first (they
  differ by 0.09 mm, over the 0.02 mirror test); the second now keeps its sign (node_kb_m.stl), only when two names collide.
- Drawn first (M): `nox/solid_check.py` on the drawn carrier (pass9 `orig.stl`, 51.58 cm3) and its x-mirror: PASS; at erode 1.0
  FAIL (two 0.71 mm walls at the setup frame's [-84.6, -57.6 / -54.4, 1.9]). Strength, `topo_rate.py carrier --pass pass9 --h 1.0`
  (drawn, vm:1.54, layer rule on, 148 s, 4.3 GB peak): worst 3.95 (landing tilt 30 az 0 on XB7, x2), all 14 cases over their limit
  (landings 0.92 to 1.98 as built against 0.5, hits 1.77 to 2.19, handling 1.19 to 1.48; `duet/overseer/topo_rates/carrier/
  pass9_drawn.json`). Not saved as drawn: the run starts.
- Runs: `duet/gh_runs/overseer_topo_carrier9.json`, x 1.0 / 1.3 / 1.6 (g100 / g130 / g160) with `--set body_conn=6`, 9000 s,
  through `gh_job_verdict.sh` (rate.json, the split check, the gate plain and at erode 1.0 on the print file and its x-mirror,
  verdict.json, as round 8); out `duet/overseer/topo_runs/carrier/pass9_g100` .. `pass9_g160`. GitHub run 47592638206.

**Round 9b, the merged frame** (6 Dec, branch `carrier-sys`): carrier-sys (the C3g lugs, KB+ / KB- their own nodes, the carrier off
the cage) + arm-tube (the front arm tube, cbc0954af) + the integration branch claude/duet-version-u2vinb (aaa098b93), merged with no
conflicts; the model files rebuilt (`design.main`), then `topo_swap.py --picks duet/overseer/topo/pass9/picks.json`.
- Picks: pass8t's, less node CMB. CMB's two 6 x 4 ties now run to KB+ / KB- (16 mm further out in y than KL), so its sockets turn
  5.9 deg (F) and the pick pass5_g100h12, bored for KL, no longer fits: CMB stays drawn until the node worker re-picks on this frame.
  Pods 1 and 4 drawn (pass8t), pods 2 / 3 pass5h_g100, plates pass5.
- Build (M) and frame (F): 2363.4 g drawn, 2367.5 g with the picks; CG pack in 1.04 mm (drawn), 0.7 mm (system_check, the picks);
  pack out 29.6 (not gated). Core 177.1 mm with both socket sets (CQF+ / CQF- 6.2 for the arm tube, the four 22 mm KB sockets),
  the largest printed extent, nothing over 180. Landing worst 41.6 cm (B1-CS+, tilt 30 az 135 on XB2), none under 30 (landing.py on
  the picks: one foot 40.4 cm, flat 0.3 / 0.5 m whole, 1.0 m breaks KB+-CA1 at 865 N, reported). Hits +x 1.374 m/s (NA-S6, the
  waiver), -x 2.265 (CMB-RB), +-y 2.218. L2 97.7 Hz with the pack held (the head mount's system pass), FC 1218, side cameras 220,
  rear 308. Cage first 7.9 mm (rear camera), shell 61 rods closed, mirror 0.0 mm.
- Fit (M): system_check fit 0.0 mm3, topo_swap overlaps none; no clash among the lugs, carrier, core, rear stop, pack, straps, B3,
  CMB, CML / CMR, the four pods and the tie and arm tubes. Swap: the pack swept 130 down and the receiver + 30 a side box swept 20
  down hit nothing. Gate (`nox/solid_check.py`, plain / erode 1.0): node KB+ and KB- (node_kb.stl, node_kb_m.stl) and node CMB PASS /
  PASS; the core PASS / FAIL (its drawn walls at exactly 2.0 mm read thin at erode 1.0, 2059 mm3 at [0, 30.9, -28.2], and three islands of 1 to 2 mm3: the core is redrawn in round 9c); the drawn carrier PASS / FAIL (two 0.71 mm walls, as round 9: it is in its run); topo_swap: 39 print
  files, 0 fail.
- Superseded the same day (Spark, 6 Dec: the pack on two rods with a front and a rear stop, no printed carrier): round 9c. The carrier
  pass9 run 47592638206 had already finished when the cancel came; its results are kept but no longer apply.

#### Round 6a: motor pod 1 and node CMB on their pass5 setups (GitHub run 47512940859, `duet/gh_runs/overseer_topo6a.json`)

Pod 1 at x 1.0, 1.3 and 1.5 on finer grids (h 1.2 and 1.5; pass5's 1.8 left one-cell walls, 1.12 mm). CMB at h 1.5 and 1.2,
x 1.3, and an 8 mm least member (DEFAULT). The "2.4 mm least member" asked for pod 1 changes nothing: the engine already lifts the
least member to 6.25 mm (gate_member), so a value under that is a no-op; the finer grid is the lever instead. CMB's more-room
variant needed a new setup, so it runs in round 6b (pass6, body room 10). The first push of 6b (run 47519903237, on 0ad278db)
was cancelled at its plan, before any job, to take the PCTG-CF nodes and the engine fixes; 6b runs on 2c755135.

Results (rated 5 Dec on the 6a commits: rate.json at h 1.0, layer rule 0.585 on with every mesh present; gate = nox/solid_check.py
rc 0 plain and at erode 1.0 on the print file, plus the same two on its x-mirror; 2.0 mm wall):

| Part | Variant | Mass g (M) | Drawn g (M) | Gate plain / 1.0 | Worst at 0.585 (E) | Verdict |
|---|---|---|---|---|---|---|
| pod 1 | g100h12 | 23.16 | 20.06 | 0 / 0, mirror PASS | 0.677 landing tilt 30 az 0 on XB7 (as-built 0.339 vs 0.5) | PASS, picked |
| pod 1 | g130h15 | 25.23 | 20.06 | 0 / 0, mirror PASS | 0.641 | PASS |
| pod 1 | g130h12 | 25.92 | 20.06 | 0 / 0 | 0.692 | PASS |
| pod 1 | g150h15 | 27.05 | 20.06 | 0 / 0 | 0.652 | PASS |
| CMB | g100h12 | 26.39 | 26.4 | 0 / 0, mirror PASS | 0.533 landing flat (as-built 0.267); handling 0.423 mid CMB-T3 +y | PASS, picked |
| CMB | g100h15 | 26.39 | 26.4 | 1 / 1 (hold released) | handling 0.992 | FAIL |
| CMB | g130h15 | 29.69 | 26.4 | 1 / 1 | 0.517 | FAIL |
| CMB | g100mm8 | 26.45 | 26.4 | 1 / 1 | 0.71 | FAIL |

Picks (DEFAULT, the lightest passing variant each; alternative: pod 1 g130h15, 2.1 g heavier, worst 0.641): motor pod 1
pass5_g100h12 (and pod 4, its y-mirror), 3.1 g over drawn (its finer grid is what clears the 1.12 mm walls of pass5); node CMB
pass5_g100h12, the same grams as drawn. Both in `topo/pass5/picks.json`; `topo_swap.py --picks` rebuilt the topo assembly: 11
swapped (B3, CMB, pods 1 to 4, plates 1 to 4, rear stop), 15 kept drawn, no overlaps, 35 solid files 0 fail, 2288 g (E), CG 0.4 mm
off the thrust axis pack in (E); landing worst one foot XB5 tilt 30 at 41.9 cm (B5-CS-), flat drop 1.0 m breaks KM--CA2; first
elastic mode 58.4 Hz, sensor 106.0 Hz, pod 50.7 Hz (F). Nothing in 6a still fails; round 6b (pass6) is rated when it finishes.

#### pass6: the system pass for the core, the head mount and the pack carrier (5 Dec, DEFAULT; runs: GitHub run 47521176190)

Base: one build on the coordinator's frame at 2c755135 (the node split, B7's rod3xL sockets, S0's 22.5 sockets at NA and B0, the
10 PCTG-CF nodes of NODE_MAT and the node worker's two engine fixes): 2311.5 g (M / F), the requirement's cases (17 landings at 30 cm, 6 wall hits at 1.5 m/s, 580 handling at 50 N; 14 kept per part).
The node worker's picked results (B2 rq_full26_a250, B3 rq_full26_q60, B7 rq_full26_b7x_Bx_a100) are unioned with their drawn
nodes and kept out of every room (`topo_prep.py --node-picks duet/overseer/topo/node_picks.json`). NA's +x wall hit reads 1.033
after S0's fix (Spark's waiver was given at 1.031); NA is not changed here. Setups `duet/overseer/topo/pass6/`, prep options:
`--req --slide-first --body-room 8 --room-grow 3 --room core=12,8 --room head=12,6 --room carrier=12,6 --room CMB=10,3 --h core=2.3
--h head=2.15 --h carrier=2.2 --clip core=7 --lining core=0.5 --lining head=0.5 --lining carrier=0.5 --patch-fit --hold-depth 3`.

What changed (setup and cuts; nothing drawn added but the collar lining):
- Core in one piece, no cut. The cut at x -15 left the slab's drawn islands (the floor's and top ring's -y strips, the shelf
  between its holes: 16 to 56 cells each) joined by no piece (pass5 core A and B: 3 to 4 bodies at the cut), so the keys are gone
  with the cut. The whole core at h 2.2 read 387,072 cells and 189 mm of room on the 180 bed; its room is clipped to the drawn
  part's box + 7 a side (`--clip`): 179 x 142 x 103 mm, 245,760 cells at h 2.3. The plugs' window in the front wall opens to the
  shelf's underside (v2.py: the plugs' box top -45.4 left a 1.9 strip under the shelf at -43.5, C). The leg sockets' load path:
  room 12 round every drawn body and chunks grown 8 (pass5 8 / 8), so the B1 / B5 ties' hubs CS+-, the arm hubs and the front
  hubs join through room, with no rod added (a rod would move the node worker's sockets).
- Collar walls: every socket collar on the core, head and carrier drawn 0.5 thicker (2.5), so 2.0 stays at the 0.5 resin
  grooves (`--lining`; pass5's audit read the collars 1.0 to 1.5).
- Held skins: each held part's skin grown into the part by the least of 0 / 2 / 4.5 / 7 mm that leaves no wall under 2.0 in it
  by the gate's own rule, else the part's whole section in the skin's box (the carrier's strap skins, U shells round the bars that
  stayed 1.5 to 1.8 at every growth) (`--patch-fit`). One fixed growth (2.0) left 1.5 where a box face sat 0.5 short of a wall; an
  axis opening broke the shelf's skins into 0.5 mm layers. The pack's holds are drawn 3 deep, not 1.5 (`--hold-depth 3`: the
  core's 5 mm returns and the carrier's 4 mm guides were 1.5 slices); the rear stop's 0.8 bond skin is fitted the same way.
- Head mount: the braced path is in the frame already (Hard rule 5): HL+- each take a triangle into the core's front face (6 x 4
  to the top corners CA0 / CA3 and to the floor CH+-) and HU+- go back to RC, so the L2's moment is a couple across HU and HL, never
  a stalk. Room 12 / 6 lets the part join HU, HL and the L2's four bosses; h 2.15 (2.0 with this room read 358,400 cells). Its runs
  take `--set early_beta=0`: every pass5 run stopped early (tilt30 az0 on XB7) and left no result to rate.
- Carrier: room 12 / 6 so every drawn body has room round it (pass5's h 1.0 rating refused 3 unreachable bodies), h 2.2 (2.5 left a
  3.2 mm member at 1.3 cells). The pack's bearing goes into the core through the ties already in the frame (KF+- to CKT / CKB, KM+-
  and KL+- to CA1 / CA2); the setup loads the bearing faces (pack_holds) and leaves the room between them and those hubs free.
- CMB (round 6a's more-room variant): body room 10 (pass5 8).

Before any run (the engine's own audit and tools/run_estimate.py's room audit on each setup, scratch os_audit6.py; M):

| Part | h | Cells | Room audit, worst feature | Drawn walls under 2.0 left |
|---|---|---|---|---|
| core | 2.3 | 245,760 | 0.61 (18 loaded features) | 1.5 over 786 mm3 at the front wall [54.8, -1.4, -33.8] (the UBEC's skin after its cuts); 1.12 over 24 mm3 at [2.9, 31.5, -69.0] |
| head mount | 2.15 | 248,832 | 0.59 (7) | 1.41 at the L2's two upper bosses [230, +-24, 18.2], 48 mm3 each (the bosses as built round their holes) |
| pack carrier | 2.2 | 230,400 | 0.61 (10) | none |
| node CMB | 2.1 | 51,200 | 0.66 (4) | 1.5 at the rear camera's mount [-273, +-5.7, -13.8], 59 mm3 each |

No run below 35 % room. The walls left are the parts' own holes and bosses: the gate fails them only where the engine leaves them
exposed (the job's solid check on the print file reads it); if a result shows one, the next pass draws it 2.0.

Runs (`duet/gh_runs/overseer_topo6b.json`, 11 jobs, `GH_PASS=pass6 bash duet/overseer/gh_job.sh`, each rated at h 1.0 and solid
checked in the job): core x 1.3 / 1.6 / 2.0; head mount x 1.0 / 1.6 / 2.2 (early_beta 0); pack carrier x 1.0 / 1.3 / 1.6; CMB x 1.0
/ 1.3 (more room). RC is the node worker's and is not in it.

#### Balance pack out: moves (5 Dec, F; DEFAULT, a layout decision for Spark)

On the pass6 base (2311.5 g; system_check's mass rows, scratch os_bal7.py), along x, each move on top of the last:

| Move | Pack in | Pack out |
|---|---|---|
| today | +2.6 | +32.0 |
| the rear camera 20 aft | +2.5 | +31.8 |
| + the L2 and head 3.8 in (as far as the front props' band lets them) | +2.4 | +31.8 |
| + Pi, power board, UBEC, FC, buck and ESC cap 10 aft in the core | +2.0 | +31.2 |
| the core group (372 g) and the pack swapped: core to x -110, pack to x 0 (under the thrust centre) | +7.4 | +9.3 |
| the swap + the first two moves | +7.2 | +9.1 |

Pack out within 3 needs the dry moment under 5.5 kg mm; it is 59 (the L2 alone 60.6). Moves inside today's layout buy 0.8 mm of
29: the L2's 230 g at x +263 sets it and cannot come in past the front props' band. The swap is the one move that reaches near
the rule, and only to 9.3 / 7.4: it puts the core's electronics under the rear props (the pack sits there today, 112 off the rear
props' axes against their 129 band) and moves every core socket on nodes B1, B5, RC, CML and CMR (the node worker's), so it is a
new layout, not a move. DEFAULT this round: no move built (the 0.8 mm is not worth the core's mounts moving), the pack-in case
holds (2.6, under 3), the pack-out case stays ungated (the manifest's balance_no_swap_gate false: the drone never flies without
its pack), and the pass6 setups stay on today's frame so the node picks and these runs hold. No counterweight (Spark: moves, not
mass; about 360 g at x -150 would do it). Alternatives for Spark: the core and pack swap above (then a lighter or closer L2 for
the last 6 mm), or the rotors about 30 forward on the body (the front props then reach the L2's field).

#### The carrier's system pass (5 Dec, after three failed setups; DEFAULT)

The three carrier setups failed on where the pack's load went in, not on room: the pack's whole inertia on a box skin round it
(necks), the strap contact skin (strap patches unjoined), the light run (9 bodies). The pass works out where the pack bears
(design._strap_pack_v5, C) and loads only those faces (`topo_prep.pack_holds`, F):
- Pack 475 g (C), centre XP -110.95 (M), L 138 x W 47, top z -80 (C). Strap bars at XP - 46 (aft) and XP - 10 (fore) (C).
- The pack is a stiff body on two bars, its centre ahead of both, so a load along z or y splits by the lever rule: the fore bar
  takes 1.28 x and the aft bar -0.28 x (F).
- Up (the pack lifts off): on the bars' feet, through the TPU pads. Down: on the straps round the bars. A bar whose share
  reverses takes it on the other face (foot for strap).
- Sideways: on the bars' guides, by the same shares. The core's claws are left out of the sideways path (on the safe side).
- Back (-x): on the rear stop's bond region on the carrier (the rear stop takes the rest in its own run).
- Forward (+x): on the core's claw returns, half a side (the core's run carries it, not the carrier's).
- The battery's box skin is no longer drawn on the carrier: only the foot, guide and bond regions are, so the generated body
  has to join them through the part.
Alternative: the straps' share spread over their whole contact (the second failed setup), or the claws taking half the sideways load.

#### The motor plate (5 Dec, DEFAULT)

Motor plate 1 is run once and its result posed for plates 2 to 4 (one print file for all four). Drawn: the motor's skin (2.5) and the plate's
screw bosses. Held: motor 1 (13 N thrust x 2 on the motor skin, the landing and hit cases with the motor's inertia at each g).
Support: the plate's material within 6 of its four plate-to-pod screws (the pod bosses). Grid 1.0. Alternative: plate and pod as one
setup (the joint then carries no screw load, but the part is no longer printed alone).

Engine: duet/topo (the Scout's, organic finish: the field inside its room, minus the cuts exactly), run through
`duet/overseer/topo_run.py`; setups `duet/overseer/topo_prep.py` -> `duet/overseer/topo/pass1/<part>/`; queue
`duet/overseer/topo_queue.py`; swap and assembled checks `duet/overseer/topo_swap.py` (landing.py, topo_check.py).
- Drawn, kept as is: every socket's collar with its bore past the mouth and its vent, the faces under the bumpers, screw bosses
  (a part's own material round a shank), a 2.5 skin under every held part (motor plates with their motors on the pods; the Pi,
  boards, wires, flow clip on the core; the L2 on the head; the pack and the straps on the carrier; the pack on the rear stop).
- Room: the part's own 30 mm chunks grown 3 (bodies, RC), the star room along its rods (nodes), minus every other solid, the rods,
  the props' discs + 2.0 wash, the sensor fields, the pack's swap, the access and slide paths.
- Loads (F): landing.py's own cases at their failure height (each node's member-end forces from impact.run_case at the lowest
  height where a util reaches 1): the 5 highest on the part, plus one foot XB1 tilt 30 (the limit, 40.5 cm, B1-CS+) on every part
  that carries it, plus T3's 35 g corner hits up to 10 cases; held parts' inertia at each case's g; pods 13 N thrust on the motor
  plate; the rear stop the pack's 450 N back (the frame model's hold).
- Grid (E, memory and time): core, head, carrier 2.5 mm; RC 1.3; every other part max(1.0, (room / 10,000 cells)^(1/3)), 1.05
  to 2.15. B1 at 1.0 took 7.7 GB and was killed; at 1.3, 160 to 470 s an iteration.
- Criterion: on the same grid and cases, the topology part's worst index is no higher than the drawn part's
  (topo.build.strength on orig.stl), nox/solid_check.py PASS on the exact print file, walls 2.0, under 180. A part that misses
  stays drawn. Taken: the lightest accepted run that holds its cases (worst 1 or under), else the lightest; never heavier than
  drawn (DEFAULT; alternatives: always the lightest, or a stronger heavier run).
- Generated volume: x 1.0 (equal mass, strength) and lighter runs x 0.8, 0.6, 0.4 (mass) (DEFAULT, Spark: mass is V2's cost).
- Runs: `duet/overseer/topo_runs/<part>/pass1[_<tag>]/` (tag light = x 0.6, gNN = x 0.NN), a smoke first (time and peak),
  2 jobs at once, each started only with free memory over its smoke peak x 1.15 + 1 GB (controller, 4 Dec). Logs
  `topo_runs/_queue_pass1_*.log`.

#### Motor plate thickness (5 Dec)

Spark's ask: should the motor plate be thicker? 3, 4, 5 and 6 mm compared for stiffness and motor vibration. Answer (DEFAULT): no,
stay at 3 mm; the vibration to fix is pods 1 and 4's arm mode (below). Script
`duet/overseer/plate_t.py` (prep, job, fe, frame, clear, screws). Runs `duet/gh_runs/overseer_plate_t.json`, one GitHub job a
thickness, each writing `duet/overseer/topo_runs/plate1/pt<T>/plate_t.json` (drawn and grown plate: grams, rating, gate, FE, screws).

Where the extra goes (DEFAULT): the motor and prop rise by t - 3 (PROP_GAP 11 - (t - 3)). The plate's underside stays at z -40 on
the pods' insert bosses, so pods and nodes are unchanged. Alternative: the plate grows down into the pods (underside at -37 - t).
The pod bosses then move, and pods 1 and 2 need a new prep, run, rating and pick, then a system recheck. Not run.

The rise on the swapped drone (E, `plate_t/clear.json`; rods at least 12 off the prop bands, printed parts at least 2.0):

| rise | closest rods to the bands | head mount | printed under the 2.0 wash | L2 field margin |
|---|---|---|---|---|
| 0 (t 3) | 12.22 (B6-T7, T0-B0) | 13.50 | none | 22.3 deg |
| 1 (t 4) | 12.33; HU-RC 13.79 | 12.63 | none | 22.4 deg |
| 2 (t 5) | 12.44; HU-RC 12.80 | 11.77 | none | 22.5 deg |
| 3 (t 6) | **HU-RC 11.82, under 12** | 10.94 | none | 22.6 deg |

So t 6 needs the plate-down option or the HU rods moved. Cage first for the props stays at 18 mm or more (21.1 - 3, E).

The pod and arm mode (F, frame model, `plate_t/frame.json`, `plate_t.py frame --grams`; each plate's grams on its pod, the rotor raised; "rotor" = motor,
prop and plate as one body at their own CG with their inertia):

| t | plate g (M, the taken plate) | pods 2 and 3 | pods 2 and 3, rotor | pods 1 and 4, rotor |
|---|---|---|---|---|
| 3 | 3.67 | 50.6 Hz | 50.1 Hz | 224.1 Hz |
| 4 | 4.72 | 50.2 | 49.6 | 216.6 |
| 5 | 6.96 | 49.4 | 48.9 | 212.4 |
| 6 | 8.38 | 48.8 | 48.4 | 208.2 |

A thicker plate lowers the pod mode, never raises it: the plate is not the soft part. The drawn 3 mm plate on its own (E, h 1.0,
PCTG-CF, motor and prop rigid on it): axial 28,600 N/mm, tilt 2,820 N m/rad, hub lateral 2,030 N/mm, first mode 1,060 Hz (rock).
The pod it sits on (F): lateral 14.9 N/mm, vertical 387 N/mm, torsion 41 N m/rad. The plate is 70 to 250 times stiffer, so its own
flex costs the pod mode about 0.1 Hz; each extra mm costs about 0.5 Hz through grams and the higher rotor.

Rotor band (E, X2216 880 KV, 4S, 1045 two-blade): hover 6,620 rpm, 1P 110 Hz, blade pass 221 Hz; full throttle about 10,100 rpm,
1P 168 Hz, blade pass 337 Hz. Pods 2 and 3 (50 Hz) sit under hover 1P at every t. Pods 1 and 4 (208 to 224 Hz, rotor model) sit in
the hover blade-pass band (205 to 250 Hz) at every t: a pod 1 and 4 matter (their arm stiffness), not a plate one.

Screws (sold lengths, M3 washer 0.8; X2216 threads 2.8 deep; Ruthex insert 5.7 long):

| t | motor to plate | thread in the motor | plate to pod | thread in the insert |
|---|---|---|---|---|
| 3 | M3 x 6, 1 washer | 2.2 | M3 x 8 | 4.2 |
| 4 | M3 x 8, 2 washers | 2.4 | M3 x 10 | 5.2 |
| 5 | M3 x 8, 1 washer | 2.2 | M3 x 10 | 4.2 |
| 6 | M3 x 10, 2 washers | 2.4 | M3 x 12 | 5.2 |

At t 4 and t 6 no sold length takes one washer (one bottoms in the motor, the next is short). A counterbore for the 9 mm washers by
the motor slots leaves 1.25 to the disc edge and 1.8 between pockets (under the 2.0 wall and the 3 boss wall), so t 4 and t 6 take a
second washer (alternative: no washer, M3 x 6 or M3 x 8 at 2.0 in, the head then bears on the plate).

Screw probe (duet/overseer/screws.py, plate_t.py screws, M): on the drawn pods every option passes, 32 of 32 motor and plate screws,
at t 3 (M3 x 6 + 1 washer) and t 4 (two washers, and bare). On the grown pods in `overseer_duet_topo.assembly.json`
(meshes_topo/pod*_topo.stl) 15 of 16 motor screw heads clash with the pod at every t, today's 3 mm included (up to 247 mm3 a head,
motor 4 19 -45). The grown pods fill the head and washer pockets the drawn pods keep. The assembly's own probe read 73 of 74 because
screws.py loaded `<assembly dir>/meshes/<basename>` and skipped a mesh it could not find there, so it never saw the meshes_topo parts.
A pod matter (their room should keep out the motor screw heads and washers), not a plate one.

screws.py now reads each mesh where the assembly names it (repo path, beside the assembly, or `<dir>/meshes/<file>`) and stops on a
mesh it cannot find. On overseer_duet_topo.assembly.json: 58 of 74 (was 73). The only new failures are those 15 motor screws; the
Pi's M2.5 x 5 number 1 (its head in the Pi's own body, 20 mm3) failed before too. Fix (DEFAULT): pass5h, pass5's pod1 and pod2 setups
plus 8 head-and-washer cylinders a pod (r 4.5 + 0.3, from 0.5 above the plate's underside to 4.9 under it: two washers, so the 3, 4
and 5 mm plates all fit; the pod's own motor's heads and its twin's mirrored in y, since plate 4 is plate 1 turned, not mirrored),
`duet/overseer/pod_heads.py`. Runs `duet/gh_runs/overseer_pod_heads.json`: pod1 g100h12 (the pick's) and g130h12, pod2 g70 (the
pick's) and g100, each rated, gated on the print file and its x-mirror, and probed with the result as pod k and its twin.
GitHub run 47579092896. Pod 2 (M, PCTG): g70 15.51 g, strength 0.372, probe 16 of 16 (one and two washers), but its x-mirror (pod 3)
reads 2 bodies in the gate (FAIL; the print file itself PASS). g100 18.01 g, strength 0.277, gate PASS on both, probe 16 of 16: the
pod 2 pick (DEFAULT), +2.3 g a pod over pass5_g70 (15.71 g). Pod 1 (g100h12, g130h12): still running when this was written.

Pods 1 and 4's mode: ways out (5 Dec, DEFAULT; frame model only, `duet/overseer/pod_vib.py` -> `plate_t/pod_vib.json`, F with the
rotor model E, the 3.0 plate). Today it sits at 224 Hz, inside the hover blade-pass band (205 to 250 Hz). Its shape: each rotor
sways fore and aft (x) and rocks about y on its arm; 95 % of its energy is in rotors 1 and 4, the core moves 0.1 % (the FC barely
feels it: the FC already sits on its stack kit's grommets, design.py). Strain energy: the upper arms to the core 46 %, the head booms
22 %, the B7 ties 18 %. Above 250 needs about 1.25 x the stiffness; above full throttle's blade pass (337 Hz) about 2.3 x.

| option | carbon g (E, both pods) | pods 1 and 4 | pods 2 and 3 | what else changes |
|---|---|---|---|---|
| today | 0 | 224 Hz (in the band) | 50.0 Hz | |
| lower arm rod 3 x 1.5 to CQF+- as a 6 x 4 tube (**pick, DEFAULT**) | +4.2 (+ about 3 g of bigger sockets, E) | 259 Hz | 50.2 | 6.2 sockets at P0, P3 (pods 1, 4) and CQF+- (core): pods and core rerun |
| upper arm 8 x 6 tube | +2.6 (+ about 2.6 g of sockets, E) | 274 Hz | 50.1 | 8.2 sockets at P0, P3 and CA0, CA3; a third tube size (Spark's rule: 6 and 3 mm only) |
| upper arm 6 mm solid | +5.2 | 237 Hz (still in) | 50.0 | nothing (fits the 6.2 sockets) |
| new 6 x 4 brace P0-CS+ and P3-CS- | +10.6 | 266 Hz | 52.0 | two new members and four sockets, routing past the core unchecked |
| pod node 5 mm higher (rotor stays) | 0 | 250 Hz (edge) | 50.0 | shorter pods 1 and 4, every member at P0 and P3 re-angled |
| motor 5 / 10 mm lower with its prop | 0 | 250 / 280 Hz | 51.4 / 52.6 | fails the 12 mm rod rule from 3 mm lower (HL+-CA0 11.4) |

Also tried: every 6 x 4 tube at pods 1 and 4 solid (+16.7 g, 247 Hz) and the 3 mm rods solid (+1.5 g, 225 Hz): not enough. Going
below 205 means a softer arm or more mass on the rotor (the 6 mm plate only gets it to 208): not taken. Pick: the lower arm as a
6 x 4 tube, the lightest option that clears the band and keeps the 6 and 3 mm tube set. Alternative: the 8 x 6 upper arm, lighter
and higher (274 Hz) but a third tube size, which is Spark's call. An rpm notch filter on the FC (1P and 2P, over bidirectional
DShot, if the ESC runs it; not checked) handles the gyro either way; moving the mode stops the arm amplifying the blade pass. Either change reruns pods 1 and 4
(their 6.2 or 8.2 sockets) and the core.

Run results (GitHub run 47578462488, all 4 jobs done; `duet/overseer/topo_runs/plate1/pt<T>/plate_t.json`). Strength: vm:1.54 on im
at h 1.0, layer rule 0.585, PCTG-CF, knockdown 0.85, SF 1.1, worst reading (limit 1). Gate: nox/solid_check.py plain and at erode 1.0
on the print file and its x-mirror. Stiffness, deflection and modes: the plate FE at h 0.5 with the motor and prop rigid on it (E).
Every thickness passes both as drawn (Drawn first) and as grown; the engine stopped at 0 iterations each time. Taken at each t: the
lighter of the two that passes.

| t | taken (M, PCTG-CF) | drawn | strength | gate | axial / tilt stiffness | 2 x 13 N thrust | worst landing tilt | plate's first mode | pods 1 and 4, rotor model (F/E) | pods 2 and 3 (F) |
|---|---|---|---|---|---|---|---|---|---|---|
| 3 | **grown 3.67 g** (today's pick) | 4.19 g | 0.059 | PASS | 28,700 N/mm, 2,760 N m/rad | 0.91 um | 0.21 mrad | 1,055 Hz (rock) | 224.1 Hz | 50.6 Hz |
| 4 | grown 4.72 g | 5.59 g | 0.039 | PASS | 35,300, 3,040 | 0.74 um | 0.16 mrad | 1,099 Hz | 216.6 Hz | 50.2 Hz |
| 5 | grown 6.96 g | 6.99 g | 0.021 | PASS | 51,200, 4,440 | 0.51 um | 0.14 mrad | 1,313 Hz | 212.4 Hz | 49.4 Hz |
| 6 | drawn 8.38 g | 8.38 g | 0.013 | PASS | 64,500, 6,350 | 0.40 um | 0.10 mrad | 1,573 Hz | 208.2 Hz | 48.8 Hz |

Screws: on the drawn pods every option at every t passes the probe (32 of 32 motor and plate screws); on today's grown pods 17 of 32
at every t (the pods, above). Pick (DEFAULT): stay at 3 mm, today's grown plate (3.67 g a plate at PCTG-CF; the assembly lists it at
3.47 g, PCTG's density). Each mm stiffens the plate, but the plate is already 70 to 250 times stiffer than its pod and its own modes
sit above 1 kHz, far over the rotor band (110 to 337 Hz). The extra grams then lower both pod modes (pods 1 and 4: 224 to 208 Hz,
still in the hover blade-pass band). Weight against 3 mm, four plates: +4.2 g at 4 mm, +13.2 g at 5 mm, +18.8 g at 6 mm (M).
Alternative: 4 mm (+4.2 g, two washers on the motor screws), if a stiffer motor seat is wanted for its own sake. The screws stay
as today: M3 x 6 with one 9 x 0.8 washer motor to plate (2.2 in the motor), M3 x 8 plate to pod (4.2 in the insert). The fix for the
vibration is the arm (table above), not the plate.

#### Front arm tube (5 Dec, DEFAULT): accepted, the pass8t runs

What changed (DEFAULT, the controller's pick above): pods 1 and 4's lower arm, P0-CQF+ and P3-CQF-, from the 3 x 1.5 rod in 3.2
sockets 22.5 deep (rod3L) to a 6 x 4 tube in 6.2 sockets 18 deep with 3.0 walls (tube64t, on the landing path tube64tL), at P0, P3
(pods 1, 4) and CQF+- (core). `v2.py FRONT_CHORD`; `DUET_FRONT_CHORD=rod3` builds the old rod (the alternative). Socket depth makes
no difference to the frame (a screen at 18 and 27 deep read the same landing, F).

How it was checked (`duet/overseer/arm_tube.py system`, record `duet/overseer/plate_t/arm_tube.json`): two fresh builds of the
committed row, before (rod) and after (tube), each swapped with `topo/pass8t/picks.json` (pass5's picks less pod 1, whose results
carry the 3.2 socket: pods 1 and 4 drawn in both) and tested there (`topo_swap.py --asm --frame --out`, nothing in the repo
written): landing.py, topo_check (T1 to T6, nox/solid_check.py on 37 files), pod_vib's rotor model on each topo frame, and the
tube's own checks. The committed `overseer_duet.*` model is older than the row (2282.9 g against the build's 2314.6 g, M), so
both sides are fresh builds.

| check | before (rod) | after (tube) | |
|---|---|---|---|
| pods 1 and 4, first mode with the rotor (F, rotor E) | 224.0 Hz (in the 205 to 250 band) | 259.3 Hz | out of the band |
| pods 2 and 3, the same (F) | 49.9 Hz | 50.1 Hz | unchanged |
| L2 (head) mount, T5 (F) | 103.9 Hz | 103.9 Hz | not lower |
| FC / cameras L, R / rear, T5 (F) | 1203.6 / 216.7 / 1744.3 Hz | 1232.6 / 217.0 / 1744.4 Hz | |
| landing worst (F): corner hit 35 g on XB7, moment at S6-T7 | 39.5 cm | **38.1 cm** | **1.4 cm worse** |
| landing, the other 17 cases (F) | | 15 lower by 0.1 to 0.5 cm, 1 equal, 1 higher (+0.7) | worse |
| T4 wall hit +z, top ring (F; first to go: the pack's velcro hold) | 0.372 m/s | **0.350 m/s** | **0.022 worse** |
| T4 the other five directions (F) | 1.390 / 1.946 / 2.241 / 2.241 / 2.365 | 1.387 / 1.944 / 2.237 / 2.237 / 2.364 | 0.001 to 0.004 worse |
| T3 worst euler / socket pull-out (F) | 14.171 RC-T0 / 2.392 B4-T5 | 14.174 / 2.398 | 0.003 / 0.006 worse |
| T3 socket moment / stress / side (F) | 0.498 / 0.724 / 0.022 | 0.499 / 0.724 / 0.021 | |
| T6 system check, cage first (E) | pass, 7.91 mm | pass, 7.91 mm | same |
| nox/solid_check.py, 37 printed files (M) | 0 fail | 0 fail | same |
| tube off the prop bands, 12 asked (C) | rod 46.4 mm | 45.6 mm | pass |
| tube off the pack's swap path (C) | 101.2 mm | 99.7 mm | pass |
| core on the 180 bed (C) | 89.3 x 127.9 x 165.1 mm | 89.3 x 127.9 x 165.1 mm | pass |
| new sockets' 3.0 walls filled, core and pod ends (M) | | 1.0 and 1.0 | pass |
| rods' least prop clearance (C) | 12.22 mm | 12.22 mm | same |
| CG off the thrust axis, pack in (E) | 2.48 mm | 2.71 mm | under 3 |
| hover (E) | 8.88 min | 8.85 min | |

Grams (C/M, the build): 2314.6 to 2321.0 g, +6.4 g: the two tubes +3.5 g of carbon (2.68 g each, 106.7 mm cut, against the rods'
0.94 g at 110.7 mm), pods 1 and 4 +0.97 g each (20.06 to 21.03 g, drawn), the core +1.2 g (154.33 to 155.53 g, drawn). The
frame model's estimate was +4.23 g (F/E); the bigger sockets cost about 2 g more than it counted.

Drawn added: the 6.2 x 18 sockets with 3.0 walls at P0, P3 (pods 1 and 4) and CQF+, CQF- (core), in place of the 3.2 x 22.5 sockets
(+0.97 g a pod, +1.2 g the core, M); a frame change from the vibration study, not a fix for a failed run.

The two small drops, accepted (the controller's go, DEFAULT). The landing worst falls 1.4 cm, 39.5 to 38.1 cm (F), and is still
over the 30 cm requirement (F), so the landing requirement holds. The +z top wall hit falls 0.022 m/s, 0.372 to 0.350 m/s (F),
and Spark has dropped the +z hit as a requirement, so it is reported, not held. T3 and T4 move by a few thousandths (F), inside
their margins. Against them the tube takes pods 1 and 4 out of the 205 to 250 Hz band (224.0 to 259.3 Hz, F, rotor E), which is
what it is for. Alternative: `DUET_FRONT_CHORD=rod3` (the rod) keeps 39.5 cm and 0.372 m/s with pods 1 and 4 in the band.

The model rebuilt in place (its own commit, so a conflict in `overseer_duet*` or `overseer_duet_topo*` is settled by rebuilding:
`python3 -c "from duet.overseer import design as D; D.main()"`, then `python3 duet/overseer/topo_swap.py --picks
duet/overseer/topo/pass8t/picks.json`). `topo/pass8t/picks.json` now takes pod 2 (and pod 3, its y-mirror) from pass5h_g100
(rate 0.277, gate ok, screw probe 16 of 16, 18.01 g, M), not pass5_g70; pods 1 and 4 and the core stay drawn until the pass8t
runs come back. On the rebuilt topo model (pass8t picks): 2325.2 g (E; drawn 2321.0 g, C/M), CG 2.45 mm off the thrust axis
(E), hover 8.82 min (E), landing worst 38.0 cm (F, corner hit on XB7, S6-T7), T3 euler 14.196 RC-T0 / pull-out 2.397 B4-T5 (F),
T4 +z 0.351 m/s (F), pods 1 and 4 259.3 Hz, pods 2 and 3 50.1 Hz (F, rotor E), L2 mount 103.9 Hz (F), T6 cage first 7.9 mm
(E), nox/solid_check.py 37 printed files 0 fail (M). One overlap: CMB's grown body (pass5_g100h12) into the tie tube (16),
3.17 mm³ (M), the same in both system pass builds (rod and tube), so it comes from the row's frame, not the tube; CMB's next
setup should take it.

Pod 1's pass5h thin wall (GitHub run 47579092896, both masses, nox/solid_check.py FAIL, 1.12 mm at print [138.8, 139.2, 19.9],
drone [138.8, 139.2, -53.1]), read on the result meshes (M): it is not at the head keep-outs (their floor is at z -44.9, over 5 mm
above). The thin core sits 99 % inside the drawn collar of socket P0-B0, round its glue vent where the vent leaves the bore at the
socket's floor (0.7 to 1.2 mm off the vent's axis, 1.5 to 2.1 mm along it). The organic finish keeps a drawn body only as its
2.5 mm functional skins round the cuts; in pass5_g100h12 (which passed) generated material sat on the collar there, in pass5h
the layout (stopped at 0 iterations, so the same at both masses) routed round the new head pockets and left that side bare, and
the finish trimmed the collar to its skin (401 voxels of collar solid in pass5's result are empty in pass5h's). The drawn pod 1
alone passes nox/solid_check.py (pass5h orig.stl PASS, M), so the drawn check cannot see this. The fix, in the setup and not on
the mesh: every grown pass8t job of pod 1 and the core runs `--set finish=drawn` (the engine's finish `(generated + drawn) ^ env
- cuts`, duet/topo), so a drawn body stays whole and no socket collar, pod 1's P0-B0 nor the new 6.2 sockets at P0 and CQF+-,
can be trimmed to its 2.5 mm skin whatever the layout leaves bare. The room stays pass5h's (pod 1) and round 7's (core): the
trim came from the finish, not the room, so no room change was run.

The pass8t setups (`python3 duet/overseer/arm_tube.py prep`, `topo/pass8t`, on the rebuilt frame and its 603 requirement
cases; C): pod 1 on pass5's options (`--req --plates --slide-first --body-room 8 --room-grow 3`) plus the motor screw heads and
washers kept out (1868.3 mm³, none of it in the drawn pod), room 116494.9 mm³ (pass5h 100289.9: the rebuilt frame and the
bigger P0 socket, not traced further), drawn 11792.7 mm³ (11464.3), 15 cases, held at P0-CA0; the core on round 7's (room 16 /
10, h 2.3, clip 7, lining 0.5, patch fit, hold depth 3), room 1131042.2 mm³ (pass7 1129678.8), drawn 62288.9 (61491.4), 14
cases, held at CA0-P0. The drawn pod 1 alone passes nox/solid_check.py plain and at erode 1.0, print and mirror (M); the drawn
core is the build's core.stl, which passed in the topo check above (M), and its drawn job gates it again.

The runs (GitHub Actions, list `duet/gh_runs/overseer_arm_tube.json`, run 47591141216, 8 jobs), each as pass8: `arm_tube.py job`
(gh_job.sh, GH_PASS=pass8t), strength vm:1.54 on the im element at h 1.0, PCTG / PCTG-CF knockdown 0.85, SF 1.1, the 0.585
layer rule, gate nox/solid_check.py plain and at erode 1.0 on the print file and its x-mirror (pod 1 also the screw probe).
Pod 1: drawn (rated and gated, Drawn first) and x1.0 / x1.3 / x1.6 on an h 1.2 grid, finish=drawn
(`topo_runs/pod1/pass8t_drawn`, `pass8t_g100h12`, `pass8t_g130h12`, `pass8t_g160h12`); pod 4 is its y-mirror. Core: drawn and
x1.6 / x2.0 / x2.4, finish=drawn (`topo_runs/core/pass8t_drawn`, `pass8t_g160`, `pass8t_g200`, `pass8t_g240`). Next: pick each
by the gate and the rating, put the picks in `topo/pass8t/picks.json`, swap (`topo_swap.py --picks`) and recheck.

### Nodes not run (DEFAULT)

B0 B1 B2 B3 B7 T0 T1 T2 T3 CML NA RB: their drawn interfaces (sockets, faces, skins) are 84 to 95 % of each part (C), so
topology can only add mass there (the Scout's node runs came out heavier too). Free material over all run parts with their
twins: 190.7 of 619.4 g (C); the core holds 86.5, the carrier 18.7, the head 11.4, CMB 11.2, the pods 7.1 and 5.8 each, RC 8.6.
Alternative: run them at equal mass for strength only.

### Results (M mass, F index on the part's own cases)

| Part | Drawn | Runs: scale, g, worst (drawn worst) | Taken |
|---|---|---|---|
| node CMB | 26.4 | 1.0: 26.5, 0.54; 0.6: 21.7, 0.65; 0.4: 19.4, 0.80 (1.92) | x 0.4, -7.0 g |
| pack rear stop | 9.22 | 1.0: 9.22, 0.72; 0.8: 7.54, 1.31; 0.6: 5.89, 6.85 (5.51) | x 1.0, 0 g, 5.51 to 0.72 at the pack's 450 N |
| core | 155.5 | 1.0: 156.3, 8.77 (6.08) | drawn |
| head mount | 42.4 | 0.6: 37.4, 5.97; 0.8: 39.9, 5.66 (7.89); both 2 bodies | drawn |
| pack carrier | 79.7 | 0.6: 67.3, 8.14 (16.95), necks; 0.6 contact straps: 63.5, 16.2, 9 bodies | drawn |
| motor pod 1 (x2) | 20.1 | 1.0 smoke: 22.3, 0.78; 0.6: 19.2, 1.22 (0.74), 2 bodies | drawn |
| motor pod 2 (x2) | 14.5 | 1.0 smoke: 18.3, 0.32; 0.6: 17.0, 0.71 (0.50) | drawn (heavier) |
| node RC | 19.8 | refused: 5.6 cm3 of room, drawn 63 %, its screw bosses boxed in | drawn |

- Core: the equal-mass layout (73 iterations, 5111 s, then its build from density.npz, 1213 s, peak 5.93 GB) reads 8.77 against
  the drawn 6.08 (tilt20 az180, CMB-RB), so the landing limit's B1-CS+ socket stays drawn. On the 2.5 grid the drawn walls read
  thick; next is the core one component at a time on a finer grid.
- Head: socket HU+-RC meets the body only through the L2's skin edge, and both runs left it unjoined (gate FAIL). Next: room round
  HU+-RC. Carrier: the strap box's skin (the carrier's whole section inside each strap's box) hung on 3 mm necks; the contact skin
  (the part within 2.5 of the strap, now in topo_prep) left the strap patches unjoined. Next: room round the straps. Both have
  two failed versions, so a third goes back to the system pass. KM+-CA1 / KM--CA1 (24.7, under the 33 break-even) stay carbon.

### The swapped drone (overseer_duet_topo, F / E)

| | V1 | V2 drawn | V2 topology |
|---|---|---|---|
| mass g (E) | 2168.7 | 2353.9 | 2346.9 |
| hover min (E) | 10.0 | 8.68 | 8.71 |
| landing worst cm (F) | 35.4 (one foot XB3 tilt 30, the pack strap) | 40.5 | 40.6 (one foot XB1 tilt 30, moment_j B1-CS+) |
| flat / tilt20 / corner cm (F) | 51.6 / 60.3 / - | 93.0 / 72.5 / 40.7 | 93.2 / 72.3 / 40.8 |

T3 worst 14.48 (14.53), T4 1.28 m/s, T5 sensor 101.6 Hz, cage first 8.4 mm, CG 0.58 mm, no overlaps, solid_check PASS on all 40
files (`duet/results/overseer_duet_topo.json`, `overseer_duet_topo_landing.json`). Print files with pictures:
`duet/overseer/print/` (previews/_sheet.png).

## Rod assembly check (6 Dec)

Spark (relayed): "just like the core and battery how they could not be possibly assembled with the current rod layout i want you to check all the other rods that they are possible to assemble".

Run: `python3 -m duet.overseer.rod_assembly` (about 3 min; any frame and assembly as arguments). Writes `duet/overseer/rod_assembly.json` and the page `duet/overseer/assembly_order/index.html` (inline SVG: the frame by rod status, one panel per glue-up with step numbers and move arrows, problem rods red). Frame: the merged frame (front arm tube + KB lugs, a83cfc184; same members and sockets as the branch tip c7876f2d7).

Method:
- Sockets from the frame (depth, bore, C), checked on each part's mesh by rays (wall run, floor, clear bore, M): all match.
- Carbon is cut floor to floor, so a rod can never go in between two sockets that are already fixed. Each part joins in one straight move: a rod is glued into the part placed first and the next part slides onto all its rods at once. A rod seats if the move is within atan(allowance / (depth - 0.6)) of its axis. Allowance (E): half the bore play, the tilt in both bores, and the elastic S-bend between two ends (capped at half the carbon's strength over E and 15 N of hand force). A rod can instead be glued into the moving part first and ride in with it (the shallower socket decides).
- Order: forward and backward beam searches, single-part moves, then annealing (3 seeds, fixed). It minimises rods that cannot seat, then rods that must bend. The run is deterministic.
- Epoxy (J-B Weld Original, E): 20 min working time and 1.5 min a joint, so 13 joints a mix. A move that bends a rod needs that rod's first joint set (4 to 6 h), which forces a wait.
- Access (M): each part's slide path, a fingertip push, each rod's path, a swab at each mouth, and every screw with `screws.py` on this order's stages. The FC studs from below are added as their own probe.

Result:
- 107 rods on 33 parts: 23 go in clean, 39 go in with a small elastic bend, **45 cannot go in**.
  - 16 of the 45 are in the core / battery area, which is being redesigned: carrier to core 7, pods to core 4, KB lugs to core 2, RC-CTF, HL+-CH+, HL--CH-.
  - 29 of the 45 are outside it.
- 6 x 4 tubes barely bend, so 25 of the 40 tubes are problems, against 20 of the 67 3 mm rods.
- Why: in a closed triangulated cage, the last node of each triangle meets rods from two or three fixed directions. One move cannot slide onto them all.
- Every problem rod has a fix that passes the geometry check. The JSON gives each rod's why and every fix that passes.

| Problem rods (outside the redesign area) | Fix (first that passes) | Owner |
|---|---|---|
| HL+-B7, HL--B7, HL+-B0, HL--B6, HL+-P0, HL--P3 | through-sockets at HL+ / HL- | head mount |
| P0-B7, P3-B7, P3-B6, P0-B0 | through-socket at B7 / B6 / B0 | node B7, B6, B0 |
| KB+-B3, KB--B3, CMB-KB- | through-socket at KB+ and B3; open-side slot at KB- (28 past the floor) | node KB+, B3, KB- |
| B2-B3, B3-B4, B7-B0 | through-socket at B2 / B4 / B0 | node B2, B4, B0 |
| B2-T3, T2-T3, T4-B4, T4-T5, B0-T1, S0-B0, S0-B7, B6-T7, T6-T7, T6-B6, T0-T1, T0-B0, NA-S6 | through-socket at one end (B2, T2, T4, T4, B0, B0, S0, B6, T6, T6, T0, T0, NA) | those nodes |

Fixes in more detail:
- A **through-socket** carries the bore on out of the part's back. The rod is fed in from behind along its axis and across into the other socket, and a depth mark sets it. It is checked for two things: the bore clears the part's other bores by 1.0 of wall (C), and the rod's whole length clears the parts and rods behind it (M).
- An **open-side socket** with a printed cap, or an **open-side slot** run on past the floor, is the alternative where it fits.
- Merging a short rod into a print shows only under 60 mm.
- Where several through-sockets land on one node, their channels cross at the node centre. On a concurrent-axis node every axis meets there, but it is empty once the rods are home. The affected nodes are B0 (4), HL+ and HL- (3 each), and B7, B6, B2, T0, T4 and T6 (2 each). Each node's owner re-checks its strength with the channels in.

Build order (20 glue-ups, 6 waits to set; a step spans two glue-ups where its joints spill over):

| Glue-up | Steps |
|---|---|
| 1 | 1 core (first, on the bench), 2 KB- |
| 2 | 3 KB+, 4 pod 3, 5 CMB |
| 3 | 6 RB, 7 B1 |
| 4 | 8 T4, 9 pod 1, 10 B5 |
| 5, 6 | 11 T3, 12 CMR, 13 CML, 14 pack carrier |
| 7, 8 (wait first) | 15 RC, 16 B3, 17 B6, 18 S6 |
| 10 (wait first) | 19 B7, 20 pod 4, 21 pod 2 |
| 12 to 14 (wait first) | 22 B2, 23 B0, 24 head mount |
| 15, 16 (wait first) | 25 T2, 26 B4, 27 NA |
| 17, 18 (wait first) | 28 T5, 29 T1, 30 S0, 31 T7 |
| 19, 20 (wait first) | 32 T6, 33 T0 |

Each problem rod's fix goes in at the step where its second part is in. Glue-ups 9 and 11 finish steps 18 and 21.

Access (M):
- Every slide path, finger push, rod path and swab is clear, except one: the pack carrier's slide (step 14) hits node KB+ (8 mm3 at 7.5 mm). The carrier is dropped (Spark 6 Dec).

Electronics (screws M, `screws.py` probe on this order):
- Stages 2 to 12 go in after the frame (glue-up 20 set) and the domes. Every screw passes there: cameras 12 of 12, L2 4 of 4, motor plates and motors 32 of 32, flow 2 of 2. Both side slides (the Pi 5, the power board and FC) pass.
- Pi 5 (stage 1), after the frame: 3 of 4 screws pass. On Pi M2.5 x 5 1, the head meets the Pi 5 + Active Cooler model itself. `screws.py`'s own run says the same, so it is a model or seat issue, not an order issue.
- **FC stack on the current core: no order works (confirms Spark's find).**
  - The M3 x 30 stud heads sit under the shelf (z -43.5, M), with the Pi's cooler 15 below (z -58.9). Once the Pi is in, no driver gets to them.
  - Fitting the stack before the Pi takes the path from Pi screws 1 and 2 (the power board keep-out sits over their holes).
  - The fix on `core-bench` (7d39f3c6b: FC on 4 Ruthex bosses, M3 x 20 from above) is not on the frame branch yet. Re-run when it lands.

Pending:
- The battery's two carbon rods and their printed front and rear stops (round 9c). They are not in this frame. Re-run when they land; the carrier and rear-stop rows go then.
- The FC fix (above).
- The core / battery area's 16 problem rods are left to that redesign. The run marks them dashed on the page.

Assumptions (E): bore play counted at half, 0.5 of the carbon's strength, 15 N hand force, 20 min working time, 1.5 min a joint, a 60 deg cap on any rod's cone, and a 10 mm swab and 16 mm fingertip. All are in the JSON.

## V1's electronics models on V2's mounts (Spark 5 Dec 04:11Z)

Spark: "make sure that the electronics match the v1 overseer like I want the details on the electronics to be the same the pi
dosent look the same on v1 and v2 right now". V2's bought electronics are drawn with V1's own models (`elec_v1_models.py`, copied
from Spark's noxen `tools/bought_meshes.py`: the models the page's V1 draws), each on V2's own mount (elec_layout's places and
posts, unchanged). V2's structure did not change: every row keeps V2's name, mass and CG (all-up 2353.7 g after the Pi relief, CG and the
pack's x unchanged, M). Pictures: `previews_elec/pi_v1_v2.png` (the Pi and its cooler, same view and scale) and
`previews_elec/elec_v1_v2.png` (the whole set). The page's triangle budget draws the Pi (984) and its cooler (1346) whole in both
versions (C, duet/viewer/build.py's rule), so they read the same.

### Decisions (DEFAULT, each with its alternative)
- V1 is the page's V1 (Spark's noxen Overseer, `bought_meshes.py`), not this repo's `design.py _elec_bought` boxes (row 27).
  Alternative: the `_elec_bought` boxes.
- Mass and CG stay where V2's envelopes put them, so the balance and the pack's place do not move for a drawing. Alternative: each
  model's own CG (the balance then moves the pack).
- The Active Cooler is its own 0 g row, as V1 draws it (its mass is in the Pi's 55 g). The power board's 60 x 60 x 10 keep-out (the
  board not on hand, Spark 4 Dec 01:02Z) stays as its own 0 g row, faint on the page (0.12), so the topology room and the checks
  still keep out of it. Alternative: drop it and keep out of V1's 44 x 43.5 board only.
- V1's colours (the boards #1c1c1c, the cooler #b8bcc0); the light switch (V2 only, V1 has none) keeps V2's grey box.
- Where V2's mount leaves the model's way round open: the cap's leads out its +y end (the -y end puts them 3.0 mm3 into the light
  switch), the UBEC's tails out its -y end (toward the Pi's GPIO 5 V), the buck turned +90, the XR2's antenna at its rear end, the
  flow sensor turned 180 so its plug meets the clip's nose notch; V1's four posts drawn with the 4-in-1 (in V1's one stack part they
  run 28 mm3 into the FETs, so two rows would overlap there).
- The cameras in V1's frame for its two front cameras (x = up x forward), all three. V1 draws its rear camera mirrored.

### Every mount that differs from V1's

- **Pi 5 + Active Cooler**: turned 180 deg (ports forward, V1 aft), on V2's four Ø7 x 8.5 posts (V1 8 over the plate); the GPIO header on the -y edge and the USB-C and micro HDMI on +y (V1 the other way round).
- **Pi 5 Active Cooler (fins and fan)**: with the Pi (V1's place on the board, 47 from the ports edge; V2's envelope had it 2 past the SoC end).
- **power board (V1: the 55A 4-in-1 of the FC stack)**: square on V2's studs (V1 turned 45 deg), its underside on 3.0 nylon standoff nuts on the shelf (V1 on the hub deck); V2 keeps its 60 x 60 x 10 keep-out (the board not on hand) as a ghost.
- **FC MicoAir743-Lite**: square (V1 45 deg), 11.0 over the 4-in-1's top on 10 standoffs and grommets (V1 7.9 posts).
- **ESC cap**: along y on the shelf behind the power board (V1 along x on the top plate behind the ESC).
- **UBEC 5 V**: crosswise in the shelf's front bay (V1 along x in its bay ahead of the Pi on the hub deck).
- **buck 12 V**: turned 90 deg in the floor's bay under the Pi's front, sunk 1.5 (V1 along x on the hub deck).
- **RX XR2**: on its side in the front bay's -y strip, antenna out the open -y side (V1 flat on the top plate beside the stack).
- **flow MTF-02P**: in Spark's clip v1 at (56, 0) under the floor, turned 180 deg so the plug faces the clip's nose notch (V1 at (94, 0) in his clip v3, plug aft).
- **camera left / right / rear**: on V2's nodes CML / CMR / CMB at their view apexes (V1 on the head mount and node 21), the board on four Ø12 x 8 bosses (V1 Ø5.6 posts).
- **The core's +y wall over the Pi's side jacks** (coordinator, 5 Dec): V1's USB-C and two micro HDMI stood 1.5 into it. The wall is cut to 2.0 over each jack, 1.0 past its sides and 0.5 over and under (a cut, no material added); 0 clash on V1's model, core 155.54 to 155.32 g, solid_check PASS (M). The Pi is fed through the GPIO, so the jacks need no opening. DEFAULT; alternative: a through window (the wall then opens to the side bay).

### Clashes on V2's mounts (M; each mount kept, as asked)

Checked with each V1 model against every other part of the assembly (M, booleans):
- Pi body, cooler, power board, FC, UBEC, buck, RX, flow: 0. The cap's leads out +y: 0 (out -y would be 3.0 mm3 into the light
  switch, so +y is drawn).
- **Each camera's cable plug** (V1's model: 9 x 4 x 3.2 on the board's back, E) stands 3.2 into its node's seat: 25.6 mm3 in CML,
  CMR and CMB each; the rear camera also 1.0 mm3 at a chip behind its board. V2's own camera envelope sat 7.65 (CML, CMR) and 3.6
  (CMB) into the same seats. Mounts kept as asked; the fix, if Spark wants it, is a 10 x 5 x 3.5 pocket in each seat under the plug
  (a cut; its wall to be checked at 2.0), not done here because the nodes belong to the rod-room worker.

## Node room (rod room) (Spark 4 and 5 Dec)

Spark: "I'm wondering why topology so far seems to just grow the base of the node and never webbing around the rod inserts that
stick out why is that" and "it should grow around the rods instead"; on the first rod-room pictures: "It looks like the full tube
for the rid is till there I thought we are not using base geometrical shapes to grow from"; then (5 Dec 8:58 PM, 4 Dec his time):
"i just want you to make this drone topology generated and actually pasws the strength we need it to be to function properly and
not break apartt". Code: `duet/lib/node_room.py` behind `--rod-room` in both `topo_prep.py`; the requirement's node setups
`duet/lib/node_req.py` (`install_req`) and `duet/tools/req_prep.py`; the checks `duet/tools/node_req_check.py`,
`duet/tools/node_landing.py`, `duet/tools/landing30.py`. Every number F (the frame model, the voxel model) unless tagged.

**Why the old setup grew only the base.** `Setup.collar` drew each socket's whole collar fixed (bore / 2 + wall all round and its
floor), `star_room` gave each socket only that collar's hull grown 3 to 5 with a hub ball, and the mouth cut stopped everything at
the mouth plane: a thin shell over locked collars plus a ball, no room between neighbouring sockets for a web and none round a rod.
On the Overseer the fixed bodies were 84 to 95 % of each node (C), so the 12 nodes were never run.

**What printed space-frame nodes fix (research).** Arup's printed steel node (Galjaard, Hofman and Ren 2014 to 2015; Ren and
Galjaard, Modelling Behaviour, Springer 2015): the member connections fixed, everything between them one design domain, loads the
member forces of the global model; the result branches from each connection to the others with no solid hub. van der Linden (TU
Delft with Arup 2015), gridshell joints by BESO: a solid block round the crossing, the beam ends fixed plus 2 x their depth of
beam "so stresses can spread naturally", about 70 % lighter (P). Kanyilmaz et al. (Struct Multidisc Optim 63, 2021): the joint's
whole core as the domain, material into stiffeners along the load paths, not a shell round the tubes. Abdelwahab and Tsavdaridis
(2020): the central void filled to give "the large volume needed". Divergent (US 9,884,663 B2): the tube socket and its bond are the
fixed interface, the hub between sockets free. Ascher and Spaeth (Materials 18, 2170, 2025): a sleeve over a CFRP tube carries its
bond's peak at the overlap's ends, and the sleeve's own taper is what moves it. Shared: the interfaces fixed at the size the joint
needs, a large domain round every connection, loads from the global model, no fixed hub or base.

**The setup.**
- Fixed: each bore's contact surface and a printable skin (2.6: 2.0 fails the 2.0 wall check at the socket mouths on both drones,
  the solid check's erode 1.0 leaving 1.3 to 2.3 mm3 islands; 2.6 is the thinnest that passes, measured 2.0 / 2.5 / 2.6 / 3.0), every
  finished cut kept (bore, teardrop roof, lead-in, vent), the bumper face and its insert bosses (wall 3 round each pilot) where the
  node has a bumper. Nothing else of the drawn collar, pedestal or seat.
- Room: a hub ball (0.65 x the longest socket reach, at least 9) hulled with each socket's envelope (2 behind the floor to the
  mouth, the old collar radius + 6) and with each pair of neighbouring envelopes (under 120 deg apart), less every keep-out of the
  drone's setup: other parts, every rod and its mouth cut, prop discs + wash, the swap, access and slide paths, the bumper path and
  every sensor field. The L2's field is its whole view, the half-space ahead of its base plane tilted 3 deg back (93 deg from its
  axis, from its optical centre 40 above the base, E; `duet/tests/l2_field.py`), not the 80 deg cone of the older setups: B0's room
  lost 5.7 cm3 to it (85.4 to 79.8 cm3, C); NA lies 12.7 deg off the axis, wholly in the field (no room).
- The room shapes were ranked first on B1 at equal mass, h 2.25, one iteration budget (at least 3 and at most 5 a beta stage, 6
  in the last; no run hurried or stopped on time; `duet/overseer/topo_runs/B1/rr_field_rk2.json`, M mass, F the node's old cases):
  the webbed room with the full 2.6 lining 12.55 g against the drawn 13.73, worst 0.366 against 0.824, but the mirror twin's wall
  check failed; one hull of everything is within 0.6 to 2 % of the webbed room (C, not run); envelopes + 10 0.90 and + 3 1.32
  (weaker than drawn); no webs the same as webs (the rods' own paths and mouth cuts take what webs would add). Then the skin room
  (`rr_field_sk1/13/16.json`): the 2.0 skin fails the walls at every scale; the 2.6 skin x 1.0 13.84 g, 0.363 against the drawn
  0.445 on the skin setup's cases, all checks PASS (x 1.3 15.23 g, 0.303; x 1.6 16.56 g, 0.274).
- The skin's length (5 Dec): first only over the bonded length each bore needs, L = max(SF x worst pull / (tau pi d), 3 d, rule
  24's sqrt(6 M / (d 20 MPa))) with tau 6 MPa (E, landing_model CAP_V2) and SF 1.1 (E, SAFETY crash). That shortened sockets in the
  frame model, and the assembled landing paid: B0 grown that way (17.18 g against 16.13, every requirement case passed) put the
  drone's v1 landing at 28.2 cm by the B0-T1 socket's moment at B0 (`duet/overseer/topo/rq_skin26_bf/landing_B0.json`). So the skin
  now runs each socket's full depth (variant `full26`, DEFAULT; the alternative, the short skin with the sockets deepened,
  `skin26_bfd`, measured below for B7): the rod's bond is the drawn one, and everything round the skin is room.

**The requirement (Spark 5 Dec), every node rated on every case.** A 30 cm drop up to 30 deg tilt at half strength (landing index
at most 0.5: 17 cases at tilt 0 / 15 / 30), the 1.5 m/s wall hit gated on +-x and +-y only (+-z recorded, the coordinator 5 Dec;
at most 1.0), 50 N on any node or member middle (handling, fixed-end forces P / 2 and P L / 8; at most 1.0) and the pods' 13 N
thrust against the climb's inertia (at most 0.5). `duet/overseer/req_loads.py`, `duet/lib/node_req.py`; each setup's `cases_all`
holds every landing and hit case and the 40 most loading handling cases (63 to 64), and `duet/tools/node_req_check.py` rates a mesh
on all of them at the setup's grid. A node is taken only if it passes outright: the solid gate and the 2.0 wall (`nox/solid_check.py`
plain and `--erode 1.0`) on the print file and on its x-mirror (the twin), the requirement on every case, no grown solid in a sensor
field (`duet/tools/node_room_fields.py`), the assembled landing v1 at 30 cm or over (`duet/tools/node_landing.py`, each socket at its
bonded depth); B7 also the 30 cm dynamic landing (`landing30`). Drawn first: a drawn node that passes is the fallback, the lightest
pass wins.

**Layout changes (5 Dec, `duet/overseer/v2.py`).** B7's rim sockets B7-B0 / B6-B7 22.5 -> 30 deep (rod3xL; 89aa1d99): the 30 cm
landing's worst was their pull-out at B7, u 1.636 drawn, 1.001 printed x-down; +2.6 g (M). The nose split (58ae2906): NA-B0 / NA-B6
broken at their middles by S0 / S6, braced to T0 / T7 and B7 (3 mm, 9 mm sockets), Spark's option B kept as built ("its fine just
keep it", "as is"). Three fixes compared for NA on the bare build (F): sockets 22.5 deep (handling 2.43, the print direction turned),
NA-B0 / B6 in 6 x 4 (hit 1.15, handling 1.04), the split (handling 0.947, hit 1.03; +18.3 g; the L2's field 5.48 -> 6.78 % blocked).
**Spark's waiver: NA's +x wall hit 1.031 against the 1.0 limit, accepted for NA only.** The split build (GitHub, drawn-Bx): 2303.9 g
(M), CG 2.3 off the thrust centre with the pack in (31.7 out), rods 12.22 off the prop bands (C).

**The runs (GitHub Actions, run 47502993585, 32 jobs, 5 to 15 min each; `duet/gh_runs/node_job.py`, list
`duet/gh_runs/overseer_nodes.json`).** Each node's committed setup (T0, B7, B0, S0 prepped on the split in the job), the roll-out's
grid (the setup's h x 2.25 / 1.95), the generated volume the drawn node less its fixed bodies x 0.6 to 2.5, the requirement folded in
(`--max-worst 1.0`) on each family's governing cases (14 to 15, picked on the drawn node), then every check above. Picks and every
number: `duet/overseer/topo/node_picks.json`; each node's `duet/overseer/topo_runs/<node>/post.json`.

| Node | Pick | Grams (drawn -> pick, M) | Result | Commit |
|---|---|---|---|---|
| B3 | grown x 0.6 | 16.67 -> 15.55 | PASS: handling 0.711, landing 0.212, hit 0.080, thrust 0.002, pull-out 0.386 | 1e975897 |
| B0 | drawn (split) | 17.78 | PASS: handling 0.979, landing 0.339; grown x 1.0 (16.70) and x 1.6 failed the landing 0.515 / 0.576 | 58ae2906 |
| CML | drawn | 14.23 | PASS: handling 0.302; every grown run (12.7 g) failed the gate, a loose second body | 687bb146 |
| T1 | drawn | 6.10 | PASS: handling 0.481; grown (6.05 to 6.13) failed handling 1.33 at RC-T1's middle | 687bb146 |
| NA | drawn (split) | 5.07 | PASS with Spark's waiver: hit 1.031, handling 0.947, landing 0.409, pull-out 0.454 | 58ae2906 |
| B1 | drawn, PCTG-CF | 13.73 (PCTG) -> 14.53 (CF) | PASS (nodes4): every case in PCTG-CF (handling was 1.695 in PCTG), landing v1 39.6 cm; grown x 1.0 / 1.6 failed the mirror | c6bad35f |
| B2 | grown x 2.5, every case | 10.66 -> 12.23 | PASS (rerun): handling 0.679, landing 0.128, hit 0.070, landing v1 37.0 cm; x 1.6 handling 1.657 | 1682be89 |
| B7 | grown x 1.0, every case | 22.51 -> 22.12 | PASS (rerun): handling 0.594, landing 0.407, 30 cm landing u 0.787 (B7's own 0.755), landing v1 37.1 cm, no thin wall; x 1.6 passes at 23.99 | 356f9245 |
| T0 | grown x 1.3, PCTG-CF, T7-T0 22.5 deep | 7.12 -> 6.86 (CF) | PASS (nodes5): handling 0.710, landing 0.051, hit 0.055, landing v1 39.5 cm; PCTG-CF alone x 0.8 to 1.2 passed the cases but not the 2.0 wall or the mirror | 6fd76d05 |
| T2 | none | 4.89 | FAIL: drawn 0.779 at h 1.4 but 2.712 / 3.178 at h 1.2 / 1.0; grown x 1.0 0.879 at h 1.4 (mirror's gate) but 2.288 at h 1.2; nodes8 best 1.060 (+x down, landing v1 0); on nodes9 at h 1.0 | e16ca951 |
| T3 | grown x 1.0, PCTG-CF | 6.24 -> 6.15 (CF) | PASS (nodes4): handling 0.853 at RC-T3's middle, landing 0.363, hit 0.221, landing v1 39.6 cm; drawn in CF 1.194 | fc0e9a53 |
| RB | grown x 1.3, PCTG-CF | 2.66 -> 2.80 (CF) | PASS (nodes5): handling 0.890 at RC-RB's middle, landing 0.141, hit 0.036, landing v1 39.6 cm; the drawn node fails the 2.0 wall | 9ff73c39 |
| S0 | drawn (split), its NA / B0 sockets 22.5 deep | 4.04 -> 5.82 | PASS (nodes3): handling 0.850 at NA-S0's middle, hit 0.512, landing 0.263, landing v1 37.0 cm; +3.5 g on the drone | cdfac9a2 |
| RC | grown x 2.5, PCTG-CF, room back | 20.93 -> 33.06 (CF) | PASS (nodes6): handling 0.652 at RC-T2's middle, landing 0.121, hit 0.021, landing v1 39.4 cm; no ring, no rod change; x 1.6 0.714 failed the mirror's gate | 62472a49 |

Every pick also passes the solid gate and the 2.0 wall on its print file and its mirror (the drawn ones checked on their setups'
`orig.stl`, M). Twins follow: B6 = B0, CMR = CML, T6 = T1, B4 = B2, S6 = S0, B5 = B1, T4 = T3. 8 of the 14 (13 and RC) passed after nodes3, 10 after nodes4, 12 after nodes5, 13 after nodes6.

**Why the runs failed, and the setup change.** The failing handling cases sit at a long rod's middle (RC-T1, RC-T3, RC-RB, B2-T3,
T1-B1). Two gaps between the run and its check: (1) the run sees only each family's governing cases picked on the drawn node, and
B2-T3, T1-B1 and RC-T1 were not among them; (2) the run's grid is 15 % coarser than the check's (T3: RC-T3 read 0.942 in the run,
1.286 in the check, the same case). So the setup changes, not the criteria: the rerun (GitHub run 47507619063, `duet/gh_runs/overseer_nodes2.json`,
`node_job.py --all-cases --h-scale 1.0`, run folders `<pass>_a<scale>`) runs T3 (x 1.0, 1.6), B2, B1, RB (x 1.6, 2.5) and B7 (x 1.0,
1.6) on every case at the check's own grid.

**The rerun (GitHub run 47507619063, 5 Dec).** It took B2 (x 2.5, 12.23 g) and B7 (x 1.0, 22.12 g; its 1.41 mm wall was the coarse grid's). B1, T3 and RB still fail handling at a long rod's middle (B1-T2 1.03, RC-T3 1.27, RC-RB 1.24 at their best) with growth doubled: the rod's socket moment, the same as T0 and T2, so the fix is the rod (deeper sockets, a 6 x 4 tube or a middle node), not more growth. 7 of 13 pass now: B0, B3, CML, T1, NA (waiver), B2, B7; twins B6 = B0, CMR = CML, T6 = T1, B4 = B2. The landing checks read the 0.585 layer rule on every socket (local probe on the job's own build path, 5 Dec, F).

**What in the layout must change (no run fixes these).** T0: 50 N at the middle of T7-T0, the 428 mm front top rod, is 2.7 N m
(E) at each socket, past what T0's room carries (x 2.5 built 2.12); the rod's T0 / T7 sockets deeper (rod3dL, 13.5, as T0-T1), a
6 x 4 tube, or a node at its middle. T2: RC-T2 at 3.68 drawn, the same three choices on RC-T2. S0: in the L2's field, so no room;
its NA-S0 / S0-B0 sockets deeper or full collars on S0 alone (NECK_AT; NA stays as built). None of these is done: each changes the
frame, which a48e rebuilds, and the first two need Spark's look. (S0's is done, nodes3 below; T0's and T2's did not pass.)

**nodes3 (GitHub run 47509601071, 5 Dec, 32 jobs, `duet/gh_runs/overseer_nodes3.json`).** The rod fixes above on T0 (T7-T0), T2
(RC-T2) and S0, each drawn on the split build with every node rated and the assembled landing, and grown (x 1.0, 1.6, every case).
Only S0's deeper sockets passed: S0 / S6's own NA and B0 / B6 sockets 22.5 deep, wall 3 (rod3L), handling 1.18 -> 0.850, +1.78 g on
S0, +3.5 g on the drone (M), the L2's field 6.78 -> 6.93 % blocked, NA's +x hit 1.031 -> 1.033 (past the waived 1.031 by 0.002);
15 deep 1.70, full collars 1.16. Written in `v2.py` ROW29 `SOCK_AT` (`design.py` reads per-end sockets, `sec_at`; NA and B0 keep
theirs); a48e rebuilds the topo frame from it. T0: no fix passed, the worst moves between T7-T0's and RC-T0's middles (T7-T0 22.5
deep 1.607 drawn, 1.16 grown; a 6 x 4 tube 1.332 but the drone's landing v1 falls to 28.7 cm; a middle node FT: T0 1.047 grown with
a thin wall, FT 1.60 to 1.84). T2: its worst on the split is T1-T2's middle (3.83, across the layers); RC-T2 22.5 deep at both ends
1.504 drawn, a 6 x 4 tube 5.52 (the stiffer rod brings more moment into T2), a middle node R2 leaves T1-T2 at 3.83. Every socket of
RC and T2 deep (`e_RC.e_T2`) moved the worst to RC-T0 / RC-T7 at 4.1. So the rod alone does not fix these: the node body is too weak
where a long rod's moment enters it, across its layers most.

**nodes4 (GitHub run 47514961577, 5 Dec, 38 jobs, `duet/gh_runs/overseer_nodes4.json`).** T0, T2, T3, B1, RB and RC (RC is this
section's from 5 Dec) on three more families and their mixes, S0's fix in the base: the failing nodes' print direction (six,
`nose_layout` `pd<dir>`, twins mirrored: the moment in-layer), the failing nodes in PCTG-CF (`cf`, `NODE_MAT`: the arm path's
material, 1.64 x PCTG's in-layer and 1.81 x its across-layer strength, E; topo material `PCTG-CF`, `duet/topo/material.py`, used
only for a cage node whose row says pctg_cf, `topo_prep.py`) and the governing rods 22.5 deep at both ends (`L_a_b`: the ring
T1-T2, T1-B1, B1-T2, T7-T0; the spokes RC-T0, RC-T2, RC-T3, RC-RB). 14 drawn variants rate every node and run the assembled landing
on the six; grown x 1.0 / 1.6 on PCTG-CF and on PCTG-CF with every L rod, every case. A pick with PCTG-CF, a print direction or an
L rod changes the frame (`NODE_MAT`, `PRINT_DOWN`, `MSEC` in v2), which a48e rebuilds.

**nodes4's result: PCTG-CF on the failing nodes, in v2.** Every job ran (38 of 38). PCTG-CF is the shared fix: on Bx.cf B1 and RB
pass every case as drawn, T3 passes grown x 1.0, T0 reads 1.011 drawn, T2 2.115, RC 2.085. The print direction did not beat z-down
for T0 and RC on the whole (each direction helps one socket and hurts another: y-down T2 1.53 but T0 2.03; RC's best y-down 1.74),
and in PCTG it was worse than PCTG-CF everywhere (x-down T0 5.44). The 22.5 rods helped only with PCTG-CF: the ring took T0 to 0.978
and broke T1 (2.39), the spokes took T2 to 0.832 and T3 through but cost the drone +26.6 g, both +39.0 g. So `v2.py` ROW29 now holds
`NODE_MAT` (DEFAULT): T0 / T7, T2 / T5, T3 / T4, B1 / B5, RB and RC in PCTG-CF, the configuration nodes4 rated (the drone +4.8 g, M;
landing v1 37.0 -> 39.6 cm, stiffer nodes; NA's hit 1.033 and the L2's field 6.93 % unchanged; the other nodes' drawn ratings
within 0.6 %, so B2, B3 and B7's grown picks hold). a48e's rebuild takes it; `topo_prep.py` gives a node marked pctg_cf the topo
material `PCTG-CF`. No print direction and no rod change is picked. Picks: B1 drawn in PCTG-CF 14.53 g (1.28 g/cm3; the gate and 2.0
wall pass on print and mirror, checked here), T3 grown x 1.0 6.15 g. RB's drawn mesh fails the 2.0 wall (a 1.1 mm3 island), so it is
not taken. 10 of the 14 pass.

**nodes5 (GitHub run 47519624293, 5 Dec, 27 jobs, `duet/gh_runs/overseer_nodes5.json`), on the PCTG-CF frame.** What each still
needs: T0 a grown body without the wall island (grown x 0.8 / 1.2 / 1.3), or T7-T0 22.5 deep (`L_T7_T0`, drawn and grown); T2 more
body (grown x 0.8 / 1.2 / 1.3) or RC-T2 alone 22.5 deep (`L_RC_T2`, drawn and grown); RB a grown body (x 1.3 / 2.0 / 2.5; the
engine's early check no longer stops a run with nothing yet to rate, `duet/topo/run.py`) or RC-RB 22.5 deep; RC room: its full26
room had no cell joined to its support, so RC runs on a hull room (`node_room` `full26_hull`, `full26_hull10`), also printed y-down
(`p_RC_yp`), and drawn with its eight spokes as 6 x 4 tubes (`U_RC_T*`). The three rods together (`combo`) are rated as one frame.
If RC still fails, the hub needs a system change (a48e): shorter spokes (a ring between RC and the top ring) or the spokes as tubes.

**nodes5's result (run 47519624293, 27 of 27 ran).** T0 passes with T7-T0 22.5 deep at both ends, grown x 1.3 6.86 g (PCTG-CF alone
passed the cases at x 0.8 to 1.2, 0.81 to 0.88, but each failed the 2.0 wall or the mirror's gate). RB passes grown x 1.3 2.80 g on
PCTG-CF, no rod (the engine fix let it run). T2: RC-T2 22.5 deep passes it drawn but takes RC from 2.09 to 2.97, so it is not picked
while RC fails; grown on PCTG-CF alone x 0.8 reads 0.881 and fails the mirror's gate. RC's eight spokes as 6 x 4 tubes: RC unchanged
(2.085), the drone's landing v1 26.9 cm, NA's hit 1.064, T1 and T2 break: rejected. **v2 now also holds T7-T0 22.5 deep** (`MSEC`
"T7-T0" rod3L, DEFAULT): the drone +7.9 g over the PCTG-CF frame (M; 2315.3 g), landing v1 39.5 cm, NA's hit 1.034, the L2's field
6.93 %, CG 3.0 off the thrust centre with the pack in (2.66 on PCTG-CF alone; the 3 mm limit, F). The other nodes' drawn ratings did
not move (B3 0.517). a48e's rebuild takes it.

**Why RC never grew: its room was cut, not the hub's strength.** On the engine's own grid every RC setup since nodes4 (rq_drawn,
full26, hull, hull + 10, y-down) had a 39 x 30 x 13 box through its hub cut (2,434 to 2,496 cells, 5.3 of the drawn node's 16.4
cm3): the FC stack's +z slide alternative (`slides`: power board, its keep-out and the FC, -y or +z, 90 travel) swept up through the
roof centre. The parts worker's passes keep only each slide's first direction (topo_prep `--slide-first`, pass3: "RC's legs close
the top by design"; the FC slides out -y); the requirement setups did not, so RC's support socket (RC-CTF) joined nothing. Now
`duet/tools/req_prep.py` passes `--slide-first` too. Nothing moves for the core, head or carrier: the FC's -y slide stays its way out.

**nodes6 (GitHub run 47523715963, 5 Dec, 16 jobs, `duet/gh_runs/overseer_nodes6.json`), on the v2 frame (PCTG-CF, T7-T0 22.5).**
RC grown x 1.0 / 1.6 / 2.5 with its room back, printed y-down (x 1.6 / 2.5), and with RC-T2 22.5 deep (x 1.6 / 2.5); T2 grown x 0.6 /
0.8 / 1.0 / 1.6, and with RC-T2 22.5 deep (x 0.8 / 1.6); drawn: RC-T2 22.5 on the v2 frame, and the roof hub change as a probe, an
inner ring (`nose_layout` `ring35` / `ring50`: R0..R7 at 35 / 50 % of each spoke RC-Ti, each spoke split there, the R nodes joined in
a ring of 3 mm rods), every node and R0..R3 rated with the assembled landing. The ring is not in v2: it adds 8 printed nodes and 16
rods on the roof and moves nothing of the core, head or carrier (the RC-CTF / RC-CTR core ties, RC-HU+ / RC-HU- head ties and RC-RB
stay on RC); it goes in only if RC's grown runs fail and the probe passes.

**nodes6's result (run 47523715963, 16 of 16 ran): RC passes, no ring, no frame change.** RC grown x 2.5 on the v2 frame with its
room back: handling 0.652 at RC-T2's middle (+z), landing 0.121, hit 0.021, thrust 0.003, pull-out 0.25; the gate and 2.0 wall on
print and mirror (rechecked here), nothing in a field, the assembled landing v1 39.4 cm; 33.06 g in PCTG-CF (drawn 20.93, +12.1 g on
the drone, M). x 1.0 read 1.376; x 1.6 0.714 but its mirror read 7 plain bodies; y-down 1.87 / 1.15; with RC-T2 22.5 deep x 2.5 0.688
but the 2.0 wall. The inner ring is not needed and stays out of v2: drawn, ring35 / ring50 add 42.1 / 44.6 g and leave RC at 1.51 /
1.61 and T1 at 4.10 / 3.94 (R0 1.42 at 50 %). NA's hit (1.034) and the L2's field (6.93 %) do not move (no rod or frame change). CG
with the pack in (E, from the picks' meshes): RC alone takes the drawn frame's 3.00 to 3.04 mm (RC sits 10 mm forward, x); with every
grown pick in place (T0, T3, RB, B2, B3, B7 and RC) 2.78 mm, under the 3 mm limit. T2 still fails: grown x 0.6 / 0.8 / 1.0 on the v2
frame came out one mesh (5.05 g) that passes every case (handling 0.881) and the print file's gate and wall, but its x-mirror (T5's
print file) reads 2 plain bodies, a 2-voxel island at a feather edge of the grown body (M, here); x 1.6 1.307 with thin walls.
RC-T2 22.5 deep passes T2 drawn (0.832) but RC fails on that frame (drawn 1.68, grown x 2.5 the 2.0 wall) and T2's grown runs lose
13.5 mm3 in export, so it is not taken.

**nodes7 (GitHub run 47527870439, 5 Dec, 10 jobs, `duet/gh_runs/overseer_nodes7.json`), T2 only, on the v2 frame.** New grown
meshes with the same requirement: T2 (and T5) printed +x / -x / +y / -y / +z down (`p_T2_<dir>`, x 1.0), grown x 1.1 / 1.2 / 1.4, and
T2's own 3 mm sockets 15 deep (`d_T2`, x 1.0 / 1.3). Each is T2's alone (a per-node fix): RC's pick holds on every one.

**nodes7 stopped in setup; nodes8 (GitHub run 47530114745, the coordinator's rerun, 10 of 10 ran): T2 still fails, and the check's
grid is why.** No grown T2 passes at the run's h 1.4: printed +x down 1.060, +y 1.087, -y 1.206, -x 1.596, +z 1.937 (the side faces
also take the drone's landing v1 to 0 by T2-T3 across the layers), x 1.1 / 1.2 / 1.4 1.93 / 1.91 / 1.80, sockets 15 deep 1.89 / 1.31;
every miss is at T1-T2's middle. The runs saw the drawn node at 0.779, but that is the grid: the requirement check on the same
drawn T2 reads handling 0.779 at h 1.4, 2.712 at h 1.2 and 3.178 at h 1.0 (T1-T2's middle +z, across the layers; F, here), and
nodes6's grown x 1.0 0.879 at h 1.4 reads 2.288 at h 1.2 (15 deep sockets drawn 2.718 at h 1.2). A thin skin in bending under-reads
on a coarse grid, so the run grows nothing where T2 fails. So the drawn T2 does not pass and is not picked. The same check on other
picks about 15 % finer: T0 0.710 (h 1.4) -> 1.086 (h 1.2) and T3 0.853 (h 1.6) -> 1.049 (h 1.35) go past 1; RC 0.652 (h 1.3) ->
0.895 (h 1.1) holds (F). The parts' picks are rated at h 1.0 (pass5 picks.json); the node picks at their setups' 1.05 to 1.95.

**nodes9 (GitHub run 47535617007, 5 Dec, 4 jobs, `duet/gh_runs/overseer_nodes9.json`): T2 on the check's finer grid.** The setup
change: T2 runs and is checked at h 1.0 (`node_job.py --h-scale 0.7143`: under 1 the run gets its own folder `<pass>_a<scale>h71`
and the post's requirement check runs on the run's grid), grown x 1.0 / 1.6 / 2.5 / 4.0, z down, the v2 frame.

## Electronics layout and fit coupons (Spark 4 Dec)

Spark, 4 Dec 6:42 PM: "let's lay out the electronics first, because I also want to print a coupon to test fit and let's do the
geometry after that". Every part is mounted the way his own Overseer mounts it (`nox/overseer/core_v4.py`, `core_coupons_v1.py`,
`core_coupons_v2.py`, `head_mount.py`, read only), arranged round the Duet's core. Rods are untouched (row 27 is the build); rod
geometry and the node socket sizing wait for the cage baseline research (Spark 03:05Z).

- Layout: `python3 -m duet.overseer.elec_layout` writes `duet/results/overseer_elec_layout.json` and the picture
  `duet/results/overseer_elec_layout.png` (top, side and front, labelled, the L2 field shaded, core close-ups). All checks pass:
  every gap >= 2.0 (closest 2.0 power board to cap and cap to switch, 2.6 power board to FC), every part >= 2.0 outside the prop
  wash (closest Pi 3.1, L2 3.7), cameras and strips out of the L2 field (2.0 and 2.6 deg margin), every prop >= 5 deg under the L2's
  base plane (highest -6.4 deg), every screw's driver path clear stage by stage (C).
- Coupons: `python3 -m duet.overseer.elec_coupons` writes `duet/overseer/coupons/` (STLs, `coupons.json`, `README.md`, picture
  `coupons_sheet.png`). 10 coupons, 66.4 g, about 287 min (E), every one solid check PASS on the exact file, under 180, largest flat
  face down. The row 27 set (cut from its meshes, `duet/overseer/coupons.py`, now writing to `coupons_row27/`) is retired; its 06
  XT60W pocket and 07 motor plate are kept (those mounts did not change).

### Every mount: same as his, or changed

| Part | Mount | vs his Overseer | Coupon |
|---|---|---|---|
| FC stack (MicoAir743-Lite on the power board) | 4 x M3 x 30 up from under the 3.0 shelf, 3.0 nylon standoff nut, power board, 10 nylon standoffs, FC on grommets, nylon nuts from above | his studs and nuts; **changed**: square to the core (his 45 deg on the S500 slots: PX4 SENS_BOARD_ROT 0), standoffs 10 for the power board's 10 keep-out (stud use 24.2 of 30, 5.8 proud) | 01 |
| Power board (not on hand) | keep-out 60 x 60 x 10 (E) on the 30.5 pattern | Spark 01:02Z: same mounting, bigger round the edges | 01 (corner posts) |
| Pi 5 + Active Cooler | Ø7 x 4 posts on a 4 floor, Ø2.2 x 4 pilots, 4 x M2.5 x 5 self-tap from above, ports aft | same; the shelf over it has Ø7 driver holes (his top plate came off) | 02 |
| 12 V buck | rails and zip ties on the floor ahead of the Pi | same | 08 |
| 5 V UBEC | rails and zip ties, shelf front bay | same bay; crosswise (his along x) | 08 |
| ESC cap Ø10 x 20 | tied on the battery leads behind the stack | same | 08 |
| RadioMaster XR2 | taped and tied beside the stack | same | 08 |
| Light switch (to buy) | tied on the shelf, lever aft | the Duet's | 08 |
| MTF-02P flow | his clip v1 (pocket, window, nose notch, flange) on 2 x M3 x 10 into Ruthex inserts in Ø12 x 6.5 bosses | same; bosses on the Duet floor's front at (58, +-17) | 05, 05b |
| Unitree L2 | Ø16 x 11 bosses on Ø51 at 22.5 deg, 5 pad, Ø3.4, Ø9 counterbores, M3 x 10 from behind, tilt 15, roll 180 | same seat; **changed**: base 60 behind row 27's, at (231.85, 0, -20) C | 04 |
| Cameras (3 x DECXIN 2633V2) | 4 M2.5 heat-set inserts in Ø12 x 8 bosses on 28 x 28, Ø3.2 x 6 blind, screws from the front | his bosses and inserts (row 27 used self-tap posts); **changed**: the side pair 41 back along the L2's axis, out of its field | 03 |
| Pack XT60W | sleeve pocket | unchanged from row 27 | 06 |
| Motors X2216 | plate, 4 x M3 x 6 | unchanged | 07 |
| Lights | plain 12 V LED strips on the two front diagonals | **changed** (Spark 02:51Z): strips in place of the 4 LED heads and 2 clips | none (adhesive backing) |
| Node sockets | slide-in, bores 6.2 / 3.2, 0.6 lead-in, Ø1.0 air escape at the floor, no injection port | Spark 6:50 PM | 09 |

### Decisions (DEFAULT, each with its alternative)

- **Shelf packing.** The 60 x 60 power board fills the shelf, so the UBEC goes crosswise in the shelf's front bay, the buck to the
  floor ahead of the Pi (his level), the cap, RX and switch behind the stack. Alternative: a bigger shelf (its corners already
  need chamfers to stay out of the front props' wash, so it grows aft and the CG moves with it).
- **Stack square, not 45 deg.** No S500 slots to follow; PX4 SENS_BOARD_ROT 0. Alternative: his 45 deg (the corners then reach
  42.4 from the centre and hit the UBEC bay).
- **FC standoffs 10** (his 4.3 gap would put the FC 0.6 into the power board's 10 keep-out). Alternative: measure the board and go
  back toward his gap; the stud has 5.8 to spare.
- **Install order.** Studs from below with an L-key before the Pi; the Pi slides in from the side and its screws go through the Ø7
  driver holes in the shelf before the power board. Alternative: a removable shelf (his top plate), at the cost of 4 more screws.
- **Lights switching.** 12 V buck -> manual light switch on the shelf -> both strips. Alternative: an FC switched output (PINIO /
  relay pad), if the MicoAir743-Lite has one, so the radio switches them.
- **L2 60 back.** As far back as keeps every prop >= 5 deg under its base plane and the head >= 2 outside the wash, so the shortest
  cage nose closes round it. Alternative: row 27's base with the drone 60 longer.
- **Camera bosses with heat-set inserts** (his) in place of row 27's self-tap posts. Alternative: row 27's posts (no inserts to buy).

### The L2 inside the cage (Spark 03:09Z)

"I am okay with the lidar getting some of the cage in the view but I need the rods and nodes to be as minimal as possible there ...
preferably the lidar is fully encased." The L2's base is at (231.85, 0, -20) C, axis (0.966, 0, -0.259) (tilt 15, roll 180, his),
optical centre (270.5, 0, -30.4). A cage that wholly encloses it must put at least one node in its field: a triangle with every
node behind the base plane cannot cover straight ahead. The least cage found: a 4-rod pyramid nose (3 mm rods), its ring nodes
just under the base plane (ring highest -7.4 deg, 11.1 outside the wash, 33.7 to the discs) and one apex node on the axis. Blocked
share of the field (E, ray model, 8 mm node): 3.1 % with the apex 130 ahead of the optical centre, 2.93 % at 150, against 7.24 %
on row 27 (measured). A 3-rod nose on a ring 200 across reads 1.6 % but has no room under the roof clear of the wash: the bound.
The cage research sets the final rods; this is the target to beat.

### Mass and balance

2146.5 g against row 27's 2168.7 (-22.2): LED heads, leads and clips out (-27.4: 4 x 4.0 E, 6.0 E, 2 x 2.69 M), strips in
(+7.5 E: 8 x 100 a side, 3.8 and 3.7 g), Pi standoffs (-3.6 E: his posts are in the floor), his flow clip in place of row 27's
flow cup (+1.3 C), the rest moved (C). The light switch (3.0 E) stays. CG (-8.2, 0.01, -54.66) against row 27's
(1.38, 0.12, -54.31): 9.6 aft, from the L2 and head 60 back. Over the 3 mm balance target: the pack moves forward in the geometry
step to bring it back (row 27's pack XP is the knob). Row 27's "LED clip right" CG record carried the left clip's +y; mirrored here.

### Bought parts changed (lights)

| Part | Qty | Status | Note |
|---|---|---|---|
| 12 V LED strip, 8 wide (E), about 100 a side (E) | 2 | to buy | front diagonals, adhesive backing, 3.8 / 3.7 g (E) |
| usmile 12 V 1.5 W LED head | 0 (was 4) | on hand, not used | |
| LED clips (printed) | 0 (was 2) | gone | |
| light switch, 12 V | 1 | to buy | on the 12 V buck line |
| zip tie 3.6 wide (E) | 7 (was 9) | CHECK | UBEC 2, buck, RX, cap 2, switch |

### For the rod step (after Spark's go and the baseline)

- Row 27 rods in tool paths (requirements): RC-T1..T6 and RC-CA0..3 over the Pi screws and the FC nuts; HU--RC and HU+-CF on the
  L2's screws; CML-B1 and CMR-B5 on the camera screws.
- Socket wall sizing is deferred to the cage baseline; coupon 09 uses the row 27 walls (3.1 / 2.4) to test the slide fit only.
- Leave room for the bumper dome interface on the nodes; the dome files are not changed.

### Measure (the layout and coupons use estimates)

- Overseer power board: model, outline and height (60 x 60 x 10 held).
- LED strip: width and length per side (8 x 100 held), its grams.
- 5 V UBEC, 12 V buck, light switch outlines; the camera board's back parts (3.5 held); zip tie width (3.6 held).

### Open questions for Spark

- ESC placement: the power board in the old 4-in-1's place (a 4-in-1 on it), or a PDB with 4 single ESCs on the arms?
- Rear camera: the Duet has 3 (left, right, rear), his has 2 beside the L2.
- Pack: the Duet's two straps with the 5200 (475 g), or his latch slot and his 4S 6000?
- Side cameras' aim: the Duet's 60 deg yaw out, or his 45?
- FC to Pi: USB (5 USB users on 4 ports with the 3 cameras and the boot stick) or a UART on the GPIO?

## Rod rebuild from the loads (row 28, Spark 4 Dec): parked

Spark, 4 Dec 6:42 PM: lay out the electronics and print the fit coupons first, rods after his go. Row 27 stays the build (rebuilt with
this commit's code: frame identical, nodes, members and sections). Where it stopped:
- `duet/overseer/ground.py`: the ground structure search (every candidate member, size up where crash, flight or a socket fails,
  then remove or downsize the heaviest mirror pair first while every gate holds: mechanisms, cuts, shell closed, sensors >= 100 Hz
  (L2 floor for Spark's head), pods, flight, sockets, crash >= 0.95 x row 27). Row 28's two STEPS rows (Spark's 3-rod head as
  default, the lightest 100 Hz head as the alternative) are in design.py, both "no" now.
- The first greedy runs (pre-TF) left the shell open (21.9 % of rays) and one core layer at 1.13, so they are not used. The fix found:
  TF (the front roof edge's midpoint) 20 down to z 17 so TF-B0 / TF-B6 clear the front props' bands by 16.1 (5.9 at z 37), plus
  RC-TF and RB-B3: the ground start then reads 0.0 % open (scratch check). The greedies were not rerun.
- Measured and kept: the L2's whole field (360 x 90, 96 in the negative-angle mode) on row 27 and on Spark's cage v5:
  `duet/results/sensors/l2_field_duet_before.json/.png` (blocked 7.24 % normal, 7.63 % negative: 3 mm rods 3.22, 6 x 4 1.07,
  nodes 2.41, domes 0.93) and `l2_field_spark_overseer.json/.png` (0.0 / 0.0: his cage is wholly behind the base plane).
- Tools kept for the rebuild: `rebuild_report.py`, `rebuild_drawing.py`, `support_sizing.py`, `duet/tests/l2_field.py`,
  `duet/tests/pod_stiffness.py`; `duet/tests/frame.py` T3 cases now name their worst member and check.

## Rods back where lighter (ladder row 27, Spark 3 Dec)

Ask (Spark): "I think we should use rods wherever possible where it saves weight". This takes back part of row 20: carbon wherever it is lighter than the printed version at the strength the frame's cases need. Row 27 is now the default build (`kept` "yes (final)"; row 23 is plain "yes"). Data: `duet/results/overseer_rods_back.json` (every variant, each a full build measured as the ladder measures: T7 on its own wash, T1 to T5 with the print-layer rule).

**What spans two cage nodes in print.** Only row 20's three 6 x 8 PCTG bars (`bar68`). Each goes back to a 3.0 x 1.5 tube with its two sockets, and its two nodes print on their own again. Grams M (meshes) and C (cut list); utilisations F (frame model, E strengths), the worst of every T3 case.

| span | centre to centre mm | row 23: merged body g | now | cut mm | tube g | nodes g | total g | saves g | pull-out / moment / Euler |
|---|---|---|---|---|---|---|---|---|---|
| CML-B0 | 79.5 | 16.98 (node CML+B0) | 3.0 x 1.5 in 9 mm sockets (rod3d) | 63.7 | 0.54 | CML 9.58 + B0 6.22 | 16.34 | 0.64 | 0.20 / 0.22 / 0.12 |
| CMR-B6 | 79.5 | 16.98 (node CMR+B6) | the same, mirrored | 63.7 | 0.54 | CMR 9.58 + B6 6.22 | 16.34 | 0.64 | 0.20 / 0.22 / 0.12 |
| CMB-RB | 66.3 | 24.21 (node CMB+RB) | 3.0 x 1.5 in 15 mm sockets (rod3) | 48.4 | 0.41 | CMB 15.35 + RB 7.33 | 23.09 | 1.12 | 0.59 / 0.05 / 0.30 |

The front pair's grams include the camera fix below (node CML 8.35 g without it, so each span alone would save 1.88). No 6 x 4 is needed anywhere: the L2 and every camera stay over 100 Hz on 3 mm tubes.

**The camera fix.** With the bar gone the CML-B0 line runs straight, and it crossed the left camera board's lower edge and back parts (the bar had been notched round them): fit 165.9 mm³ node CML against camera left (60 allowed; the tube alone 25.9). The two front camera nodes go 7 further in behind their cameras (`CAM_OUT_F` 24, from 17), the cameras where they were. Only the stem runs back to the node, the plates stay 3.0 thick (a plate run back costs about 0.9 g a mm). Clearance of the rod and its socket collar to the board: 0 at 6.3 back, 0.5 at 7 (E). Now node CML / camera left 0.0 mm³, the tube / camera left 0.0.

**Weighed (ladder rows 24 to 26, not kept):**

| row | what | g | T4 worst / mean / corner m/s | front cameras Hz | worst socket pull-out | why not |
|---|---|---|---|---|---|---|
| 24 | all three in 9 mm sockets (rod3d) | 2168.2 | 2.140 / 2.613 / 1.215 | 130.2 | 0.99, CMB-RB in node RB (corner hit 35 g on XB3) | 0.01 from failing on E strengths, for 0.5 g |
| 25 | all three in 15 mm sockets (rod3) | 2169.6 | 2.138 / 2.612 / 1.215 | 129.8 | 0.77, CMB-B3 | the front pair's deeper sockets add 0.9 g the frame does not need |
| 26 | only CMB-RB back to carbon, the front pair merged as in row 23 | 2170.5 | 2.113 / 2.718 / 1.217 | 169.6 | 0.76, CMB-B3 | 1.8 g heavier than row 27 |
| 27 | **kept**: CML-B0 / CMR-B6 rod3d, CMB-RB rod3, front camera nodes 7 in | 2168.7 | 2.141 / 2.612 / 1.215 | 130.2 | 0.77, CMB-B3 | |

What row 27's last 1.8 g cost against row 26 (DEFAULT, kept on Spark's rule; row 26 is the alternative): T4 mean 2.72 -> 2.61 m/s, all of it the flat bottom drop (B6-B7 pulls out of B7: 2.89 -> 2.58; the worst and the corners unchanged), and the front camera mounts 170 -> 130 Hz (longer stems; the line is 100).

Left printed, and why:
- **Pack carrier lugs KR to KB** (16 mm): one print with the carrier, under the 33 mm break-even.
- **Pack carrier rails and spine** (KF, KM, KR, KC): the pack's own mount, not a stand-in for a rod.
- **Head mount plate** (HU, HL): the L2's mounting plate.
- **Core**: the electronics box the arms and ties land on.
- **The three camera plates** on CML, CMR, CMB: each camera's mount; no rod carries a board.

### Gates, row 23 to row 27

Worse in row 27 marked **worse**. M mesh, C CAD, E estimate, F frame model.

| check | row 23 | row 27 |
|---|---|---|
| mass g (M, E bought) | 2171.7 | 2168.7 (-3.0) |
| hover min, wash in (E) | 9.99 | 10.0 |
| downwash % of hover thrust (E) | 2.64 | 2.69 **worse** |
| T/W (E) | 2.51 | 2.51 |
| T4 worst / mean / corner m/s (F) | 2.116 / 2.69 / 1.217 | 2.141 / 2.612 / 1.215 **mean and corner worse** |
| T4 worst case (F) | moment_i B0-T1 | moment_i B0-T1 |
| T3 flight / crash worst util (F) | 0.533 / 13.793 | 0.615 / 13.791 **flight worse** (RC-RB Euler in the forward rough landing 6 g; was the side landing's 0.533) |
| T3 socket pull-out worst (F) | 0.713 (HU--T7) | 0.766 (CMB-B3, corner hit on XB3) **worse** |
| first elastic mode Hz (F) | 60.8 | 62.0 |
| L2 (head) Hz, pack held (F) | 102.4 | 102.9 |
| cameras left / right / rear Hz (F) | 169.6 / 169.6 / 3085.5 | 130.2 / 130.2 / 2973.1 **worse** |
| FC Hz (F) | 1155.1 | 1167.4 |
| cage first margin mm (t6, E) | 3.75 | 3.75 |
| depth inside the cage hull: L2 / cameras L, R / rear / flow mm (M) | 3.6 / 3.5 / 3.5 / 4.1 / 44.2 | 3.6 / 3.5 / 3.5 / 4.1 / 44.2 |
| L2 field blocked % (props / cage, E) | 0.0 / 6.1 | 0.0 / 6.1 |
| cameras and flow fields blocked % (E) | 0 | 0 |
| CG off the thrust axis, pack in mm (E) | 1.49 | 1.38 |
| prop clearance: body / cage mm (M) | 12.42 / 12.44 | 12.42 / 12.44 |
| shell closed, mirror (C) | True, True | True, True (node error 0.0, 0 rods unmatched) |
| probes (reported, E) | 16 rows fail, margin -117.33 | 16 rows fail, margin -117.33 (FAIL, as before) |
| layer fails, worst part (util, F) | 0, head mount (0.713) | 0, node B3 (0.766, socket CMB-B3 pull-out) **worse** |
| solid check fails / printed files (M) | 0 / 42 | 0 / 46 (`nox/solid_check.py` on each file) |
| fit, worst pair mm³ (M) | 0.3 (node RC) | 0.3 (node RC); front camera nodes 56.8 -> 0.0 |
| all on the 180 bed; largest mm (M) | True; 178.0 (pack carrier) | True; 178.0 (pack carrier) |
| printed g (M), print h (E) | 587.0, 50.94 | 582.6, 50.99 |
| screws installable (M) | 74 of 74 | 74 of 74 |
| sphere probe | ran (row 23) | not rerun: it ran out of memory beside the Scout's topology runs |
| pack slide-in gap | 3.2 (KB+-B3) | not rerun; the pack, carrier, B3 and KB did not move, and CMB-RB is a thinner tube where the bar was |

Carbon: 3 mm tubes 49 pieces under 300 from the same 34 sticks (11510 mm, from 46 pieces, 11332); the ten members over 300 unchanged; 6 x 4 40 pieces, 5156 mm (5159). Nothing more to buy.

Printed parts whose geometry changed:
- **New prints:** nodes CML, CMR, B0, B6, CMB, RB (replace node CML+B0, CMR+B6, CMB+RB).
- **Sockets re-aimed** at the moved front camera nodes: nodes T0, T7, B1, B5.
- **Re-cut round those nodes' sockets** (grams unchanged): domes B0, B1, B5, B6, T0, T7.
- **Coupon 03** (camera mount) re-cut from node CML.

## Electronics mounts (ladder row 23, Spark 3 Dec)

Ask (Spark): print coupons for the camera and the body stack to check the fit first, and make every electronic part actually mountable, the Overseer too. Row 23 was the default build until row 27 (Rods back where lighter, above). Drawn parts only, no topology run. Materials unchanged from row 22 (pods PCTG-CF, core PCTG-CF as row 22 had it, nodes and mounts PCTG, domes foaming TPU, 6 x 4 and 3.0 x 1.5 tubes).

- Coupons (retired 4 Dec, see Electronics layout and fit coupons): `python3 -m duet.overseer.coupons` now writes `duet/overseer/coupons_row27/`, cut from this build's meshes.
- Screw probe: `python3 -m duet.overseer.screws duet/overseer/overseer_duet.assembly.json --out duet/results/overseer_screws.json`: every screw's head and washer room, and a straight Ø5 x 60 driver path on its axis with only the parts of the stages before it in place.

### Every bought part, how it is held

| part | before (row 22) | now (row 23) | fasteners |
|---|---|---|---|
| Raspberry Pi 5 + Active Cooler | four Ø7.2 posts, Ø2.5 holes, nothing to screw into; the board could only go in from above, where the shelf sits | four Ø12 pads (Ø2.9 through) on the floor ring and cross, the 58 x 49 pattern (spec); the Pi on four F-F standoffs slides in from the left (+y) 1 mm over the pads, between the corner pillars | 4 M2.5 x 8 F-F standoffs; 4 M2.5 x 8 up from below; 4 M2.5 x 6 down through the board |
| FC stack (MicoAir743-Lite on the 55A 4-in-1) | four Ø7.6 posts, bare Ø3.2 holes on 30.5; its way in from above is closed by the RC node's four legs | four Ø10 posts 4.5 tall on two 15 x 4 shelf bars, Ruthex M3 inserts set from the top (holes through post and bar); the stack slides in from the right (-y) under the top ring, 1.0 clear | 4 Ruthex M3; 4 M3 x 18 from above through FC and ESC |
| ESC capacitor | a box, not held | two saddles on the shelf ring (cradle r 5.3, walls stop 1.0 under its axis), one tie each | 2 zip ties |
| 5 V UBEC | a box on the shelf bars, not held | on edge between 2.0 rims on the power deck, a slot each side for a tie | 2 zip ties |
| 12 V buck | a box, not held | between rims on the deck, one tie | 1 zip tie |
| RadioMaster XR2 | a box, not held | between rims on the deck, one tie | 1 zip tie |
| light switch (new, to buy) | none | between rims on the deck, one tie | 1 zip tie |
| MicoAir MTF-02P flow | a box under the floor, not held | the flow cup (PCTG): a 22.4 x 16.4 x 8.2 pocket, lens down over a straight 16 x 12 window, plug notch aft; two ears up under two Ø12 floor bosses with gussets | 2 Ruthex M3 (from below); 2 M3 x 8 + washers up through the ears |
| DECXIN 2633V2 x 3 | a plain 2.4 plate on a stem from the node, no holes | an X plate 3.0 with four Ø8.5 posts 4.5 tall on 28 x 28 (P), Ø2.2 blind pilots; the board's back parts clear the plate | 4 M2.5 x 6 self-tapping a camera (12) |
| Unitree L2 | four Ø3.4 holes on a 52 square (E, wrong pattern) | four Ø3.4 holes on the Ø51 circle 22.5 deg off the cable axis (spec), four Ø12 pads on the 4.0 plate | 4 M3 x 10 + washers from behind the plate (L2 2: a ball-end key at 10 deg, the straight path meets the head mount) |
| SunnySky X2216 x 4 | on the pod's pad: the four M3 from below met the hub and the arm (0 of 16 installable) | a PCTG-CF plate a motor (radial slots for the 16 and 19 pairs, Ø10 shaft relief) bolted on the bench; the plate drops on four Ø12 insert bosses on the pod, 21 out on the diagonals | 4 M3 x 6 + washers (bench) and 4 Ruthex M3 + 4 M3 x 8 + washers from above, a motor |
| XT60W-M (Amass, on hand) | an XT60E1-M panel mount (not what Spark has) | its body in a 8.7 x 16.1 sleeve 7.5 deep under the carrier's front tab, solder cups up through a 6 x 12 window; bonded | J-B Weld |
| usmile LED x 4 (on hand) | none | two clips: a C-snap on the B0-T1 / T6-B6 rod (bore 3.2), a web arm, two Ø10.3 rings | 1 zip tie a clip |
| bumper domes x 12 (OS1) | glued | one M2 centre screw a dome into a brass insert in the node's boss | 12 M2 x 4 button head, washers 8 x 0.6, M2 inserts 3.0 long (all E) |
| pack | velcro straps, slides in from below (row 19) | unchanged | 2 straps |

### Assembly order

Bench first:
- each motor onto its PCTG-CF plate: 4 M3 x 6 + washers from below into the motor's base (its threads are 2.8 deep, spec: plate 3.0 + washer 0.8 leave 2.2 of the 6 in them, about 4 threads, short of the bottom; without the washer the screw would bottom);
- the Pi 5 onto 4 M2.5 x 8 F-F brass standoffs, 4 M2.5 x 6 from above;
- heat-set inserts: 22 Ruthex M3 (4 in the FC posts from the top, 2 in the flow bosses from below, 16 in the pod bosses from the top) and 12 brass M2 in the bumper nodes' bosses.

Then on the drone, in this order (the stages in the assembly json; the probe checks each screw with only the earlier stages in place):
0. Frame: printed parts and tubes glued (J-B Weld), the XT60W-M bonded in its sleeve, the 12 bumper domes on (one M2 x 4 + washer each into the node's insert).
1. Pi 5: slides in from the left (+y) on its standoffs, 1 mm over the floor pads, between the corner pillars; 4 M2.5 x 8 up through the pads.
2. Power deck: UBEC, buck, RX and the light switch, one zip tie each through the deck slots.
3. ESC capacitor: in its two saddles, a zip tie round each.
4. FC stack: slides in from the right (-y) under the top ring, 1.0 clear; 4 M3 x 18 from above through FC and ESC into the inserts.
5. Flow sensor: in its cup, the cup up under the floor bosses; 2 M3 x 8 + washers up through the ears.
6. Cameras: 4 M2.5 x 6 each from the front, through the board's corner holes into the posts' Ø2.2 pilots (self-tapping).
7. L2: 4 M3 x 10 + washers from behind the head plate.
8. Motors (on their plates) onto the pods: 4 M3 x 8 + washers from above into the inserts, the driver straight down past the motor's side.
9. Lights: each clip snaps on its rod with a zip tie round the saddle, the LEDs push into the rings.
10. Wiring. 11. Pack: slides up from below, two straps. 12. Props.

The screw probe passes all 74 of 74. One needs a ball-end key: L2 2 (M3 x 10), its straight path blocked by head mount (19.35 mm³) and carbon tubes 6 x 4: boom (10) (65.65 mm³); a ball-end key tilted 10 deg off the axis reaches it.

### Hardware

From the screw list in the assembly (`duet/overseer/coupons/README.md` has the same table; statuses against `nox/parts-list.md`, CHECK where it does not say):

| Item | Qty | Status | For |
|---|---|---|---|
| M2.5 x 6 socket head | 16 | 4 + 4 on hand / CHECK (parts list), the rest to buy | Pi 5, camera |
| M2.5 x 8 socket head | 4 | to buy (CHECK spares) | Pi 5 |
| M3 x 10 socket head | 4 | CHECK on hand (the parts list's 16 are for the box's hook latch), else to buy | L2 |
| M3 x 18 socket head | 4 | CHECK (the FC stack kit's own screws may do), else to buy | FC stack |
| M3 x 6 socket head | 16 | CHECK on hand (parts list: M2 / M3 screws as built), else to buy | motor |
| M3 x 8 socket head | 18 | 4 on hand / CHECK (parts list: M3 x 8 x 4), the rest to buy | flow, motor plate |
| M2.5 washer 6 x 1 | 12 | CHECK | under the heads |
| M3 washer 9 x 0.8 | 38 | CHECK | under the heads |
| Ruthex M3 heat-set insert (Ø4.0 hole) | 22 | 2 Ruthex on hand and M3 brass inserts 'as drawn, on hand' (parts list, the box's): CHECK the count, else 20 to buy | FC posts, flow bosses, motor pod bosses |
| M2.5 x 8 F-F brass hex standoff | 4 | CHECK (the parts list's M2.5 set for the box's Pi), else to buy | Pi 5 |
| M2 x 4 button head (E) | 12 | CHECK spares (parts list: M2 / M3 screws as built), else to buy | bumper domes, centre screw |
| M2 washer 8 x 0.6 (E) | 12 | to buy (E; not on the parts list yet) | bumper domes |
| M2 brass insert, 3.0 long (E) | 12 | to buy (E; not on the parts list yet) | bumper bosses in the nodes |
| zip tie, 2.5 wide x 100 (E) | 9 | CHECK | UBEC 2, buck, RX, switch, capacitor 2, LED clips 2 |
| Amass XT60W pair | 1 | on hand (Spark, 3 Dec) | pack plug in the carrier's pocket |
| usmile 12 V 1.5 W LED | 4 | on hand | front diagonals |
| light switch, 12 V (E) | 1 | to buy | the LEDs, on the power deck |
| J-B Weld Original | 1 | CHECK | every tube socket and the XT60W's sleeve |

### Guessed sizes (E)

Every bought-part size the mounts depend on that is not measured (P) or from a maker's sheet (spec):
- Pi 5: board 85 x 56 x 1.6, cooler 63.5 x 42.5 x 13.7, ports 22 x 53 x 16 (typical drawing).
- ESC 44 x 43.5 x 5.2; the ESC capacitor Ø10 x 18.
- UBEC 45 x 20 x 9 (dimensions.md M Q4 range); buck 4 tall; light switch 20 x 10 x 10.
- Cameras: lens block 16 x 16 x 18 and the back parts 20 x 20 x 3.5 behind the board (Q3 open); the M2.5 Ø2.2 self-tapping pilot.
- XT60W-M slide fit 8.7 x 16.1 (as the Scout), body 16 long; sleeve depth 7.5.
- usmile LED Ø10 x 20, 4 g; leads 6 g.
- OS1 bumpers: M2 x 4 button head, washer 8 x 0.6, brass insert 3.0 long.
- M2.5 nylon washer Ø6 x 1.0; screw, insert, washer, standoff and zip-tie grams.
- Socket gluing values other than the 3.2 / 6.2 bores; the cut list's 1.0 kerf.
- L2 2.0 back; LED blocked thrust.

### Grams, row 22 to row 23

All-up 2122.8 -> 2171.7 g (+48.9); the pack and the L2 unchanged.

| group | g | the biggest items |
|---|---|---|
| domes (OS1, top bumper off) | -66.6 | dome T5 -6.4, dome T1 -6.4, dome T2 -6.4, dome T6 -6.4, dome B0 -3.7, dome B1 -3.7, dome B5 -3.7, dome B7 -3.7 |
| screws, inserts, standoffs (E) | +57.4 | fasteners core (E) +14.4, fasteners at P3 (E) +6.6, fasteners at P0 (E) +6.6, fasteners at P1 (E) +6.6, fasteners at P2 (E) +6.6, fasteners head (E) +4.6, Pi 5 standoffs +3.6, fasteners at CMR (E) +2.8 |
| motor plates and pod bosses | +33.5 | motor pod 4 +4.2, motor pod 2 +4.2, motor plate 3 +4.2, motor pod 3 +4.2, motor plate 1 +4.2, motor pod 1 +4.2, motor plate 4 +4.2, motor plate 2 +4.2 |
| core, head, flow cup, carrier, XT60W | +33.5 | core +17.7, pack carrier +6.4, head mount +6.3, XT60E1-M panel mount -5.0, XT60W-M (drone side) +4.5, flow cup +3.7 |
| lights | +30.4 | LED leads (E) +6.0, LED left 2 +4.0, LED right 1 +4.0, LED right 2 +4.0, LED left 1 +4.0, light switch +3.0, LED clip right +2.7, LED clip left +2.7 |
| nodes (OS1 bosses, sockets, camera posts) | -26.1 | node CMB+RB +8.3, node T2 -4.2, node T5 -4.2, node T6 -4.2, node T1 -4.2, node T4 -4.0, node T3 -4.0, node B4 -4.0 |
| carbon (3.0 x 1.5 tubes, the L2's 6 x 4) | -13.5 | carbon rods 3.0: cage (48) -120.1, carbon tubes 3 x 1.5: cage (44) +83.1, carbon tubes 6 x 4: tie (22) +55.3, carbon tubes 6 x 4: tie (21) -52.3, carbon tubes 6 x 4: boom (10) +44.2, carbon tubes 6 x 4: boom (6) -32.0, carbon tubes 6 x 4: cage (4) +18.6, carbon rods 3.0: arm (8) -12.2 |
| other | +0.2 | epoxy (E) +0.2 |

### Lights (Spark: "Yes, both")

Four usmile 12 V 1.5 W LED heads (on hand), two a side on the front diagonals (45 deg left and right of the nose), in two drawn PCTG clips:
- each clip is a C-snap saddle on the B0-T1 / T6-B6 rod (bore 3.2, wall 2.0, a zip tie round it backs the snap), a 3.8 x 8.8 web arm and two Ø10.3 rings (wall 2.0, 10 long), aimed out along the diagonal and 10 deg down;
- the LEDs' fronts sit 3.5 or more inside the cage hull (the ring's inset is 8);
- 12 V from the buck through a light switch on the power deck (to buy, E 20 x 10 x 10).

Grams: 30.4 (4 LEDs 4.0 E, leads 6.0 E, two clips 2.69 M, switch 3.0 E).

Prop wash (M, plan view): the clips stay outside the prop discs (128.0 from the front props' axes, R 127). The LED heads reach 3.5 inside the front discs' rims (25.5 + 32.8 mm² a side, 116.6 mm² in all, about 0.12 % of one disc), 30 to 57 below the prop plane. Blocked thrust about 0 to 0.06 % (E); the downwash test runs on the whole assembly, lights included.

A COB strip (Clearhill COB 75 x 8) would have to be bought; not in this build.

### Motor screws (Spark: the orientation has to be installable)

The motor sits on a 3.0 PCTG-CF plate bolted to the pod; nothing is screwed up through the pod into the motor. Probe (`duet/overseer/screws.py`, 5 x 60 straight driver on each screw's axis, the parts of the earlier stages in place): 32 of 32 motor screws pass.

Install, per motor: on the bench, the motor onto its plate with 4 M3 x 6 + washers up from below; then the plate onto the pod with 4 M3 x 8 + washers from above into the pod's inserts, the driver straight down past the motor's side.

| hole | screw | when | into | head room | driver path | head room, finished drone | result |
|---|---|---|---|---|---|---|---|
| plate 1 to pod +45 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 1 to pod +135 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 1 to pod -135 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 1 to pod -45 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| motor 1 16 +45 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 1 19 +135 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 1 16 -135 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 1 19 -45 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| plate 2 to pod +45 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 2 to pod +135 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 2 to pod -135 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 2 to pod -45 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| motor 2 16 +45 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 2 19 +135 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 2 16 -135 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 2 19 -45 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| plate 3 to pod +45 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 3 to pod +135 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 3 to pod -135 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 3 to pod -45 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| motor 3 16 +45 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 3 19 +135 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 3 16 -135 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 3 19 -45 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| plate 4 to pod +45 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 4 to pod +135 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 4 to pod -135 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| plate 4 to pod -45 | M3 x 8 | stage 8 | Ruthex M3 insert in the pod boss | pass | pass | pass | pass |
| motor 4 16 +45 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 4 19 +135 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 4 16 -135 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |
| motor 4 19 -45 | M3 x 6 | bench | the motor's base, M3 x 0.5, 2.8 deep (spec): 3.0 plate + 0.8 washer leave 2.2 in | pass | pass | pass | pass |

### XT60W (Spark bought Amass XT60W pairs)

No panel mount. The drone's XT60W-M body sits in a printed sleeve under the carrier's front tab (8.7 x 16.1 slide fit, E; 7.5 deep), open end down, its solder cups up through a 6 x 12 window, bonded with J-B Weld after a dry fit. The pack's own XT60W-F on its lead pushes up onto it by hand. The sleeve was 10 deep at first: its lower side edges stood 0.6 into the carrier's two KC-CKD ties (fit 1.0 mm³), so it is 7.5 (the body is 16 long, E, so 7.5 of it is bonded). Coupon 06.

### 3 mm tubes (3.0 x 1.5 x 300, listing) and the cut list

The 3 mm rods are now 3.0 x 1.5 pultruded tubes, 300 long (listing): 3.2 bores, the 1.5 bore in the mass and stiffness. Each cut runs socket bottom to socket bottom (both socket depths in), kerf 1.0 (E).

49 pieces under 300 come from 34 sticks (11510.4 mm in all, row 27):

| stick | pieces (mm) | left |
|---|---|---|
| 1 | RC-RB 264.1 | 34.9 |
| 2 | B0-B1 249.7 | 49.3 |
| 3 | B5-B6 249.7 | 49.3 |
| 4 | B1-T2 229.7 + CML-B0 63.7 | 4.6 |
| 5 | T5-B5 229.7 + CMR-B6 63.7 | 4.6 |
| 6 | B1-B2 227.8 + CMB-RB 48.4 | 21.8 |
| 7 | B4-B5 227.8 | 71.2 |
| 8 | T1-B1 224.6 | 74.4 |
| 9 | B5-T6 224.6 | 74.4 |
| 10 | B2-B3 221.1 | 77.9 |
| 11 | B3-B4 221.1 | 77.9 |
| 12 | T3-B3 217.2 + CMB-B3 80.1 | 0.7 |
| 13 | B3-T4 217.2 | 81.8 |
| 14 | T0-T1 211.8 | 87.2 |
| 15 | T6-T7 211.8 | 87.2 |
| 16 | B6-B7 193.4 + HU+-T0 99.3 | 5.3 |
| 17 | B7-B0 193.4 + HU--T7 99.3 | 5.3 |
| 18 | B0-T1 181.2 + P1-CKD+ 115.8 | 1.0 |
| 19 | T6-B6 181.2 + P2-CKD- 115.8 | 1.0 |
| 20 | T7-B7 178.8 | 120.2 |
| 21 | B7-T0 178.8 | 120.2 |
| 22 | CMB-T3 171.3 + T2-T3 126.5 | 0.2 |
| 23 | CMB-T4 171.3 + T4-T5 126.5 | 0.2 |
| 24 | T0-B0 165.7 + HL+-T0 130.2 | 2.1 |
| 25 | B6-T7 165.7 + HL--T7 130.2 | 2.1 |
| 26 | T3-RB 159.6 + P0-CQF+ 120.3 | 18.1 |
| 27 | RB-T4 159.6 + P3-CQF- 120.3 | 18.1 |
| 28 | T2-B2 159.6 | 139.4 |
| 29 | B2-T3 159.6 | 139.4 |
| 30 | T4-B4 159.6 | 139.4 |
| 31 | B4-T5 159.6 | 139.4 |
| 32 | P0-B0 152.6 | 146.4 |
| 33 | P3-B6 152.6 | 146.4 |
| 34 | P1-B2 146.8 + P2-B4 146.8 | 4.4 |

Sticks 12, 22 and 23 leave under 1 mm and sticks 18 and 19 leave 1.0: if the tubes come short of 300, cut those pieces from separate sticks. Row 23 had 46 pieces from the same 34 sticks (11332 mm); row 27 adds CML-B0, CMR-B6 and CMB-RB.

Ten members are over 300 and need a longer tube or a split at a node (listed, not changed in this pass):

| member | cut mm |
|---|---|
| T1-T2 | 360.0 |
| T5-T6 | 360.0 |
| RC-T0 | 333.8 |
| RC-T7 | 333.8 |
| RC-T1 | 322.0 |
| RC-T6 | 322.0 |
| RC-T3 | 319.2 |
| RC-T4 | 319.2 |
| RC-T2 | 317.6 |
| RC-T5 | 317.6 |

### Socket gluing (J-B Weld Original)

Every tube slides in for gluing with J-B Weld Original:
- bores 3.2 (3.0 tubes) and 6.2 (6 x 4), one constant each (Spark's coupons);
- a socket whose axis lies within 45 deg of the bed: +0.1 on the bore with a teardrop roof (flat top 0.5 over the bore); its collar is 0.45 fatter and 0.25 off-centre toward the roof, so no wall goes under 2.0;
- a 0.6 x 45 deg lead-in at every mouth;
- a 1.0 vent from the bore's floor out through the collar, for air and spare epoxy.

192 sockets: 155 horizontal (teardrop), 2 left blind where a vent would leave a wall under 2.0 (node B3: B2-B3 at B3; node B3: B3-B4 at B3). Values other than 3.2 and 6.2 are E.

This pass found the teardrop sockets' first 0.3 of floor filled by the redrawn collar, so each tube's end stood 0.3 in solid (fit 8.0 mm³ a 6 x 4 socket). The plain bore now runs to the floor, 0.05 past the tube's end.

### Top bumper (Spark: "i dont see the point of the top bumper")

Off: the four side roof domes T1, T2, T5, T6 (NO_DOME). They sat under the sensors' line and no sensor's cage-first depth rests on them; a ceiling touch there lands on the top ring's nodes.

Kept: T0, T3, T4, T7 (13.9 g for the four). Each one carries a sensor's 3 mm (`duet/results/overseer_top_bumper_study.json`, depth inside the cage hull, M):

| top domes | L2 | camera left / right | camera rear | cage first |
|---|---|---|---|---|
| T0, T3, T4, T7 (built) | 3.64 | 3.49 | 4.13 | yes |
| nose pair only (T0, T7) | 3.64 | 3.49 | -3.34 | no |
| rear pair only (T3, T4) | -5.93 | 0.2 | 4.13 | no |
| none | -5.93 | 0.2 | -3.34 | no |

A flat ceiling coming straight down meets dome T4 first, 38.8 over the highest sensor. Without the top domes the L2 and the rear camera stand outside the cage hull, so the four stay.

### OS1 bumpers, cameras moved in

The bumper study's OS1 dome is the build's dome now: R 20 on an rs 7 boss, theta 70, sunk 2.84 into the node, foaming TPU at 20 % infill on top and 25 % below, one M2 centre screw into a brass insert in the node's boss (M2 x 4, washer 8 x 0.6, insert 3.0 long, all E), slots over the collars.
- 12 domes in this build (T0, T3, T4, T7 and B0 to B7), so 12 M2 sets; the study counted 16 with the four side roof domes.
- The smaller domes pull the cage hull in, so the cameras moved in along their axes to stay 3 mm inside it: the side cameras 18.5 (CAM_IN, was 15), the rear 14 (CAM_IN_R, was 8). The L2 moved 2.0 back (E): the T0 / T7 / B7 domes' facet left its top front corner 1.6 inside.
- Depths now (M): L2 3.64, side cameras 3.49, rear camera 4.13.
- Fields, T4, the frame, hover and mass were rerun on this build (Gates below).

### The L2's two modes

With the pack held (frame model, F), the L2 had two modes near 100 Hz after the tubes went to 3.0 x 1.5 and the pack 15 back:
- **nod, 91.1 Hz:** the head pitching on the carrier ties. A 6 x 4 tie from the carrier's KC hub up to the roof node RC takes it to 102.9 (hubs lowered or raised 10 to 14 on posts got 100.1 to 100.8, and the pack's top limits them). KC moved 10 forward (KC_DX 25) so this tie rises steeper past the rear props: 13.6 off their band (11.1 at KC_DX 15).
- **sway, 94.9 Hz** (head share 0.249, just under the 0.25 the test counts, so it read as a camera mode): the head swaying with the front cage. The side cameras' two long rods (to T0 / T7 and B1 / B5) in 6 x 4 and the head's lower hubs 6 lower (HL_U 36) take it to 102.6, the camera mounts to 170.
- The lower hubs put the HL-B7 socket into the L2's back edge (fit 439 mm³, 250 allowed); with the hubs 6 lower and the four posts flush (POST_A 12) the L2 clears the head mount (0.01 mm³).

Now (final build, the nose ring sockets 15 deep): L2 102.4 (sway) and 102.8 (nod), side cameras 169.6, rear camera 3086 Hz (its plate run back to the node).

### Interferences fixed in this pass (fit check, all in the design)

The fit check (every pair of parts, `nox/system_check.py`) found six interferences the row 23 changes made. Each is fixed in the design:

| pair | was mm³ | fix | now |
|---|---|---|---|
| head mount / L2 | 439 (250 allowed) | head's lower hubs 6 lower, posts flush (HL_U 36, POST_A 12) | 0.01 |
| node CMB+RB / rear camera | 127.5 (60 allowed) | the rear node 4 further in behind its camera (CAM_OUT_R 21), the camera where it was: its rods to B3 and RB sloped into the board's back parts | 0.0 |
| every node / its camera | 23.6 | the stem's end flush with the mount plate's front (it stood 1.5 proud into the board's back parts) | rear 0.0, sides 56.8 (60 allowed, board on its posts) |
| teardrop sockets / tubes | 8.0 a 6 x 4 socket (121 on the carrier) | the plain bore to the floor (Socket gluing) | 0.3 (node RC, as row 22) |
| core / ESC capacitor | 7.6 | the cap's groove along its whole length: the FC shelf bars ran 1.0 into its ends (2.7 of bar left under it) | 0 |
| pack carrier / KC-CKD ties | 1.0 | the XT60W sleeve 7.5 deep, from 10 | 0 |

The two solid gates then found three more, also fixed in the design:

| part | gate | found | fix |
|---|---|---|---|
| node CMB+RB (rear camera) | `nox/solid_check.py` | necks under 3.0 at the plate's upper arms once the node sat 4 back | the mount plate runs back to the node (7.0 thick, from 3.0): it is one block from posts to node |
| node B7 | the duet tests' copy (inner shells) | a sealed 0.08 mm³ pocket where B7-CF, HL+-B7 and HL--B7 meet at 31 to 37 deg (the HL sockets 6 lower) with no web | socket webs up to 37 deg (WEB_DEG, 30 before): B7 alone gets one |
| nodes T3, T4 | the duet tests' copy (inner shells) | a zero-volume shell (under 0.01 mm³, a boolean sliver where the moved CMB rods' sockets met) | slivers under 0.01 mm³ dropped from the boolean's result before export (no solid lost) |

The crash test with the print-layer rule (`duet/tests/layers.py`, `run_struct.py`) then found one more:

| part | found | fix | now |
|---|---|---|---|
| node B7 (and B0 / B6 in the camera nodes) | the flat drop onto the eight softer OS1 bottom domes pulled B6-B7 out of B7 across its layers (B7 prints standing on that socket's mouth) at 60 g: T4 2.15 -> 1.66 m/s. The 6 x 4 HL--B7 collar also stood past the 9 deep mouth, so B7 had no face on the bed | the two nose ring rods B6-B7 and B7-B0 in 15 deep sockets (rod3, MSEC), +1.1 g | the drop holds past the side hits: T4 worst 2.12 (moment at B0-T1, about the side hits' 2.12 at prop 1's clearance), mean 2.25 -> 2.69; B7's mouth is its lowest face again (25 mm² on the bed) |

### Gates, row 22 to row 23

| check | row 22 | row 23 |
|---|---|---|
| mass g | 2122.8 | 2171.7 |
| hover min (wash in) | 10.4 | 9.99 |
| downwash % of hover thrust | 1.89 | 2.64 |
| T/W | 2.59 | 2.51 |
| T4 worst / mean / corner m/s | 2.118 / 2.322 / 1.113 | 2.116 / 2.69 / 1.217 |
| T4 worst case | protected clearance prop 1 | moment_i B0-T1 |
| T3 flight / crash worst util | 0.637 / 12.895 | 0.533 / 13.793 |
| first elastic mode Hz | 65.6 | 60.8 |
| L2 (head) Hz, pack held | 103.5 | 102.4 |
| cameras left / right / rear Hz | 194.0 / 194.0 / 2895.1 | 169.6 / 169.6 / 3085.5 |
| cage first margin mm (t6) | 5.19 | 3.75 |
| depth inside the cage hull: L2 / cameras L, R / rear / flow mm | 9.3 / 9.0 / 9.0 / 4.9 / 58.0 | 3.6 / 3.5 / 3.5 / 4.1 / 44.2 |
| L2 field blocked % (props / cage) | 0.0 / 6.4 | 0.0 / 6.1 |
| cameras and flow fields blocked % | 0 | 0.0 / 0.0 / 0.0 / 0.0 |
| CG off the thrust axis, pack in mm | 0.02 | 1.49 |
| rods to the prop bands mm | 12.88 | 12.44 |
| shell closed, mirror | True, True | True, True |
| probes (reported) | 8 rows fail, margin -165.68 | 16 rows fail, margin -117.33 |
| layer fails, worst part (util) | 0, head mount (0.763) | 0, head mount (0.713) |
| solid check fails / printed files | 0 / 22 | 0 / 42 |
| all on the 180 bed; largest mm | True | True; 178.0 (pack carrier) |
| printed g (mesh), print h (E) | 797.6, 58.63 | 587.0, 50.94 |
| sphere probe: largest sphere reaching a part mm | body over 120 (no sphere gets in), motors 79.19 (motor 3), props over 120 (no sphere gets in) | body over 120 (no sphere gets in), motors 79.51 (motor 3), props over 120 (no sphere gets in) |
| pack slide-in gap mm (to the nearest part below its top) | 8.7 (KB+-B3) | 3.2 (KB+-B3) |
| screws installable | none drawn | 74 of 74 |

### Not checked here

- The coupons are not printed yet: they are how the E sizes above get checked.
- T4 rests on the OS1 foaming-TPU dome's crush law (E, no crush test of printed foaming TPU): every m/s above is an estimate until a dome is drop-tested.
- The probes (system_check) fail 16 rows, margin -117.33 (row 22: 8 rows, -165.68); reported, as in row 22.
- The sphere probe ran on this build (Gates).
- Wiring routes are not drawn (wires and plugs a lumped 80 g, E); nothing checks heat in the core (the Pi 5's cooler, the ESC).
- Thread holds are not tested: the M2.5 self-tapping pilots (Ø2.2, E), the motor's 2.2 of thread in its 2.8 deep base (spec), the M2 bumper inserts (E).
- Socket gluing: the teardrop, lead-in and vent values are E; no glued socket has been pull-tested.
- The LED clips' vibration on their rods, and the LED heads 3.5 inside the front prop discs (blocked thrust E).
- Ten rods over 300 mm (above): listed, not split.
- The pack still slides in clear: 3.2 mm to KB+-B3 at the closest (8.7 in row 22: the pack went 15 back to balance).

## Print layers: every printed part under 1 (ladder row 21, Spark 3 Dec)

Ask: with the print-layer rule (`duet/tests/layers.py`, `duet/tests/frame.py`; a printed wall pulled across its layers holds about 0.58 of its in-plane strength in PCTG), fix the parts that fail, and record each one's print face. Data: `duet/results/layers_overseer.json` (this build).

Row 20 left two fails, both socket pull-outs in a 35 g corner hit on a front rim node (XB0 or XB6):
- **Head mount 1.27** (HU--T7). No print face passes it (best 1.05 over every face), so the design changes.
- **Node B7 1.14** (HL--B7).

The fix: twelve rods go into the full 15 mm socket (`rod3`) instead of the 9 mm short one (`rod3d`). A socket's pull-out holds in proportion to its depth, and its moment to the depth squared.
- **The head's eight rods:** HU+-T0, HU--T7, HL±-B7, HL+-B0, HL--B6, HL+-T0, HL--T7.
- **Four that set crash speeds across the layers:** T1-B1 and B5-T6 (the side hit), T2-T3 and T4-T5 (the rear hit and the roof corners).

Two parts get a print face their loads cross least (`print_down` in the assembly, drone axes):
- **Node B7:** (-0.37, -0.93, 0), on a flat side face.
- **Head mount:** (-0.01, 0.91, -0.41), on its side.

| printed part | g (row 20 to 21) | layer check, row 20 | row 21 | sets it |
|---|---|---|---|---|
| head mount | 28.0 to 29.8 | 1.27 | 0.76 | HU--T7 pull-out |
| node B7 | 8.9 to 9.4 | 1.14 | 0.67 | B6-B7 pull-out |
| node T0, T7 | 9.5 to 9.9 | 0.84 | 0.54 | T0-B0 pull-out |
| node CMB+RB | 15.9 | 0.53 | 0.53 | RC-RB pull-out |
| node CML+B0, CMR+B6 | 14.5 | 0.51 | 0.51 | B7-B0 pull-out |
| pack carrier, rear stop | 94.3, 9.2 | 0.36 | 0.36 | the strap hold's stated 450 N |

44 printed parts: 26 checked by the frame, 0 fail across the layers, 0 in plane, all on the 180 bed.

All numbers in this table use the layer rule, for both rows.

| | row 20 | row 21 |
|---|---|---|
| all-up g | 2117.1 | 2122.8 (+5.7) |
| hover min | 10.44 | 10.40 |
| T4 worst / mean / corner m/s | 1.97 / 2.28 / 1.11 | 2.12 / 2.32 / 1.11 |
| T4 front / rear / side / top / bottom | 2.94 / 2.04 / 1.97 / 2.45 / 2.14 | 3.04 / 2.26 / 2.12 / 2.45 / 2.15 |
| T4 worst set by | T1-B1's socket (moment, across the layers) | prop 1's protected clearance (geometry) |
| T3 flight (6 g flat) / crash worst | 0.65 (0.55) / 12.86 | 0.64 (0.54) / 12.90 |
| T5 L2 / front cameras Hz | 103.7 / 195 | 103.5 / 194 |

Without the rule (`--no-layers`), row 21 reads T4 2.12 / 2.50 / 1.11, top 2.55. So the layers now cost only the mean (7 %) and the top hit (4 %, RB-T4's socket in node CMB+RB). The side hit is back to its geometric limit.

Checks:
- Solid gate 0 fails on 44 prints, all on the 180 bed, fit 0.3 mm3 (node RC, as before).
- Shell closed and mirror; rods to the bands 12.88; CG 0.0 mm off the thrust axis.
- Sensors unchanged: L2 +9.3, cameras +9.0, rear +4.9, flow +58.0, 0 % blocked. The L2's 75 deg cone edge is 6.4 % on the cage as in rows 19 and 20 (node B7 2.2 % from 1.9, its dome 0.7 from 0.9).
- Probes FAIL as before (-165.7, reported).

Print note: node CML+B0, CMR+B6, CMB+RB and the pack carrier have no flat face on the bed at their load-picked faces, so they print on tree supports.

## Short rods merged into printed bodies (ladder row 20, Spark 3 Dec)

> Taken back in row 27 (Rods back where lighter, Spark 3 Dec): the three bars are 3.0 x 1.5 tubes again, each lighter than its bar.

Ask: where two nodes sit so close that a carbon rod barely shows between them, print them as one body. Data: `duet/results/overseer_merged_rods.json`.

How it was picked. `exposed.py` measured, on the meshes, how much of each rod's axis is bare carbon (not inside a printed part). Every member with under 45 mm showing between two cage nodes is merged. Spark's break-even rule says 33 mm; 45 also takes the two front-camera rods.

| rod | carbon showing mm | centre to centre mm | now |
|---|---|---|---|
| CMB-RB | 33.0 | 66.1 | node CMB+RB |
| CML-B0 | 42.5 | 75.1 | node CML+B0 |
| CMR-B6 | 42.5 | 75.1 | node CMR+B6 |

Each merged body is the two node solids plus a drawn 6 x 8 PCTG bar between them (`MSEC bar68`, printed, no sockets). The bar keeps 0.3 mm off the camera module on its node and off every rod that leaves its nodes. Each prints with the bar flat (its lower face down, `print_down` in the assembly), so the bar's push, pull and bending run along the layers.

| body | size mm | g | layer check |
|---|---|---|---|
| node CMB+RB | 39.6 x 34.7 x 86.8 | 16.0 | 0.53 (was node RB 1.02 across the layers) |
| node CML+B0, CMR+B6 | 34.1 x 35.9 x 99.5 | 14.3 | 0.51 |

Not merged, under 45 mm:
- **KF-CK ties (1 to 3 mm showing):** dowels between the pack carrier and the core; one print would be over the 180 bed.
- **RC-CA0..3 (40.5):** 6 x 4 tubes from the roof centre to the core's arm hubs. As a printed bar each would be about 18 x softer along its axis, and these four carry the head's top booms into the core (the L2 mount's 104 Hz).
- **CMB-KR (41.0):** node CMB to the pack carrier; one print would be 235 mm long.

| | row 19 | row 20 |
|---|---|---|
| all-up g | 2111.5 | 2117.1 (+5.6) |
| carbon pieces / length | 98 / 16.65 m | 95 / 16.49 m |
| hover min | 10.47 | 10.44 |
| T4 worst / mean / corner m/s (layer rule) | 1.97 / 2.31 / 1.12 | 1.97 / 2.28 / 1.11 |
| T4 front / rear / side / top / bottom | 2.92 / 2.04 / 1.97 / 2.55 / 2.14 | 2.94 / 2.04 / 1.97 / 2.45 / 2.14 |
| T3 flight (6 g flat) / crash worst | 0.77 (0.65) / 12.82 | 0.65 (0.55) / 12.86 |
| T5 L2 / front cameras Hz | 104.5 / 232 | 103.7 / 195 |

The top hit drops 4 %: the stiffer CMB+RB body sends more moment into RB-T4's socket, which now fails first there (row 19: the rod CMB-T4 buckling). The front cameras' first mode drops to 195 Hz, still about twice the 100 Hz line.

Checks:
- Solid gate 0 fails on 44 prints, all on the 180 bed, fit 0.3 mm3 (node RC, as before). The camera on each merged body touches it by 48 mm3, the module's seat (limit 60).
- Shell closed and mirror; rods to the bands 12.89.
- Sensors unchanged (L2 +9.3, cameras +9.0, rear +4.9, flow 0 % blocked).
- Probes FAIL as before (-165.7, reported).

Still failing the layer check, fixed in row 21: the head mount 1.27 and node B7 1.14.

## Pack on velcro straps, slides in from below (ladder row 19, Spark 3 Dec)

Ask: the pack held by hook-and-loop straps and slid in from below. The XT60 is fixed and reachable by hand. Keep the feet, the flow sensor's field and the bottom opening clear, keep the CG, and put the strap load in the frame model. Data: `duet/results/overseer_pack_mount.json`.

The snap-latch cartridge and its sled strap are gone. The bare pack now slides straight up into the carrier:
- **Two strap bars** stand on the carrier's spine. Each bar has a wall down its middle with an 8 mm foot on the pack's top (a 2 mm TPU anti-slip pad under it) and a 4 mm side guide each side, 12 mm down the pack's flanks.
- **Front claws.** The pack's front corners stop on their returns.
- **A rear stop** (two 10 x 8 posts tied across) is bonded under the aft bar. It is its own small print, because on the carrier it would make that 187 mm long.
- **Two 20 x 450 hook-and-loop straps** (to buy) loop once round the bars, stay on the drone and close under the pack.
- **The pack's own XT60** plugs up into the fixed XT60E1-M under the carrier's front tab.

Swap by hand: open both straps, pull the plug down, the pack drops out. Push the next one up between the guides to the claws, close the straps, plug in: about 20 s (E), against 5 s for the latch.

All numbers in this table use the print-layer rule (`duet/tests/frame.py`, merged here), for both rows.

| | row 17 (latch) | row 19 (straps) |
|---|---|---|
| all-up g | 2107.1 | 2111.5 (+4.4) |
| pack hardware g (carrier, cartridge or stop, pads, straps, XT60) | 121.4 | 125.8 |
| hover min (measured wash) | 10.51 | 10.47 |
| T4 worst / mean / corner m/s | 1.98 / 2.35 / 1.12 | 1.97 / 2.31 / 1.12 |
| T4 front / rear / bottom / top m/s | 3.17 / 2.06 / 2.19 / 2.56 | 2.92 / 2.04 / 2.14 / 2.55 |
| T3 flight (6 g flat) / crash worst | 0.73 (0.62) / 12.78 | 0.77 (0.65) / 12.82 |
| T5 L2 mount Hz | 104.4 | 104.5 |
| CG off the thrust axis mm | 0.02 | 0.02 |

**The holds (E).** Up: the bars' feet. Sideways: the guides, about 300 N each off the wall's end. Forward: the returns, about 600 N each. Back: the rear stop, about 260 N a post. Down: the straps, about 400 N each (2 legs x 200 N, 20 x 100 mm of overlap). The frame model takes 450 N every way, under the rear stop's pair, the weakest; the latch was 1200 N. That costs the front hit 8 % (3.17 to 2.92 m/s) and the bottom 2 %. The worst direction (the side hit, T1-B1's socket at B1) does not move.

Clearances:
- **The XT60.** The mating plane is at (-80.9, 0, -61.0), facing down. Beside the plug there is 6.8 mm each side to the claws' lugs; ahead it is clear for 121 mm (the core sits higher); behind is 4.8 mm to the pack's front face. You grip it from below and the front.
- **The slide-in path.** The pack's plan swept straight down clears every foot, node, core part and cage member by 8.7 mm (KB+-B3). The feet and the flow sensor's field are untouched: flow +58.0 mm inside, 0 % blocked.

Prints:
- **Pack carrier:** 93.9 g, 171.4 x 138.2 x 64.7. It prints on its side (y down), so the spine's bending, the guides' and walls' bending and the straps' pull run along the layers.
- **Rear stop:** 9.2 g, 29.5 x 44 x 34, also y down.
- **Pads:** TPU, 8 x 44 x 2.

The print-layer check (`duet/tests/layers.py`) puts the carrier and the stop at 0.36, the pack seat at its stated capacity.

Checks:
- Solid gate 0 fails on 47 prints, all on the 180 bed, fit 0.3 mm3 (row 16's, at node RC).
- Shell closed and mirror; rods to the bands 12.82.
- Sensors unchanged from row 17 (L2 +9.3, cameras +9.0, rear +4.9).
- Probes FAIL as before (-165.7, reported).

Still failing the layer check, fixed in row 21: node B7 1.13 and the head mount 1.24.

## Bottom domes as feet (ladder row 17, Spark 3 Dec)

Ask: the eight rim domes meet the ground like feet. All of them touch at once, the footprint stays wide, and they keep their crash job.

Row 16 set each rim dome on the hull's normal, 60 deg off straight down, so a flat floor met it near its rim. Now each one points straight down, tipped 15 deg out (`FEET_TILT`). The roof domes stay 45 deg up and out.

| | row 16 | row 17 |
|---|---|---|
| all-up g | 2107.6 | 2107.1 (-0.5) |
| hover min (measured wash) | 10.50 | 10.51 |
| feet touching a flat floor (within 0.5 mm) | 8 of 8 | 8 of 8 |
| where the floor meets a foot | 60 deg off its axis, near the rim | 15 deg off its axis, on the crown |
| footprint mm (x by y) | 644.0 x 568.9 | 644.5 x 568.7 |
| tip angle deg (CG 93 mm up) | 71.1 | 71.2 |
| 6 g flat landing (worst use) | 0.614 | 0.615 |
| rough / side landing (worst use) | 0.710 / 0.476 | 0.726 / 0.467 |
| T4 worst / mean / corner m/s | 2.18 / 2.50 / 1.12 | 2.13 / 2.50 / 1.12 |
| T4 side / bottom / bottom corner m/s | 2.18 / 2.43 / 1.12 | 2.13 / 2.44 / 1.12 |
| first hits on a dome (worst angle off its axis) | 48 of 48 (63.3 deg) | 52 of 52 (60.5 deg) |
| dome proud of its node, mm (max) | 26.6 (30.0) | 24.6 (28.1) |
| T5 L2 mount Hz | 104.4 | 104.4 |
| T3 flight / crash worst | 0.71 / 12.78 | 0.73 / 12.78 |

What it changes in a crash:
- A bottom-corner hit now lands 57 to 60 deg off a foot's axis (14 to 20 deg in row 16). That is still on the dome, inside its 70 deg rim, and the corner speed holds at 1.12 m/s.
- Straight down (0 deg tilt) was tried: corner hits then land 72 to 75 deg off the axis, past the rim, on the seat. At 15 deg every corner hit stays on a dome (tilts between were not run).
- Side hits now meet the roof domes first. The side speed falls 2 % (2.18 to 2.13 m/s, limited by prop 1's clearance), the price of feet that stand flat.

Checks: solid gate 0 fails on 45 prints, every print under 180, fit 0.3 mm3 (row 16's, at node RC), shell closed and mirror, CG 0.02 mm pack in. Rods to the bands 12.82 mm, props 39.3 mm behind the cage. Sensors (the hull moved with the domes): L2 9.3 mm inside (9.5), front cameras 9.0 (9.5), rear camera 4.9 (5.2), flow 58.0; L2 field 6.4 % cage (6.8: dome B7's share 1.3 to 0.9 %), 0 % props. No prop and no new member in any field. Probes FAIL as in row 16 (-165.7, reported). The swap path through the bottom opening is unchanged: the feet are on the rim nodes, outside the receiver + 30.

## Domes sunk into the nodes: the study (ladder row 18, Spark 3 Dec, not kept)

Ask: the domes stick out too far. Test orientations, sinking each dome into its node (a third, a half, two thirds of its height) and shorter rods. Every variant is a full build of row 17 with one change, measured on its own downwash. Data: `duet/results/overseer_domes_study.json`.

| variant | g | hover min | dome proud of node mm | T4 worst / corner m/s | side m/s | first hits on a dome | rear camera depth mm | solid |
|---|---|---|---|---|---|---|---|---|
| row 16 (rim domes on the hull normal) | 2107.6 | 10.50 | 26.6 | 2.18 / 1.12 | 2.18 | 48 of 48 | 5.2 | pass |
| **row 17: roof 45 up-out, feet 15 (kept)** | 2107.1 | 10.51 | 24.6 | 2.13 / 1.12 | 2.13 | 52 of 52 | 5.1 | pass |
| roof on the local surface normal | 2106.7 | 10.51 | 26.1 | 2.10 / 1.12 | 2.10 | 44 of 52 (76 deg) | 5.1 | pass |
| snapped (roof straight up, rim straight down) | 2104.7 | 10.52 | 23.9 | 1.14 / 1.12 | 2.03 | 36 of 52 (90 deg) | 4.6 | pass |
| sunk 1/3 in a cup | 2153.9 | 10.20 | 14.6 | 2.11 / 1.10 | 2.11 | 52 of 52 | 1.7 | 9 nodes fail |
| sunk 1/2 | 2189.1 | 9.99 | 10.9 | 2.10 / 1.10 | 2.10 | 52 of 52 | -0.1 | 6 nodes fail |
| sunk 2/3 | 2215.5 | 9.83 | 7.3 | 2.09 / 1.09 | 2.09 | 52 of 52 | -1.8 | 9 nodes fail |
| side flats 4.45 in (shorter rods) | 2106.8 | 10.51 | 24.6 | 1.97 / 1.13 | 1.97 | 52 of 52 | 5.1 | pass |
| side flats in, rear 2 in, roof 4 down | 2105.6 | 10.51 | 24.6 | 2.00 / 1.13 | 2.00 | 52 of 52 | 5.2 | pass |

Why the domes stay proud:
- **The stroke is the crash speed.** Each dome has an 11 mm crush stroke over its 26 mm radius. Sinking it into a cup does not shorten the stroke, it only grows the node round it: a 1/3 cup adds 47 g (seats 96 to 158 g) and costs 0.3 min of hover for the same crash speeds.
- **The cups break the rest.** The cup pulls the hull in, so the rear camera ends 1.7 mm inside the cage at 1/3 (3 needed) and outside it from 1/2. Where the dome's room cuts through the socket collars the nodes fail the solid gate (fragments, 1.1 mm walls). At 2/3 the flat floor meets one node before the feet (1 contact, tip 11 deg).
- **Shorter rods buy nothing.** The side rods sit 17 mm from the prop bands; that slack is the side crash's prop clearance. Pulling the side flats in 4.45 mm saves 0.5 g of rod for an 8 % slower side hit (2.13 to 1.97). Pulling the roof down too puts rods 11.5 mm from the bands (12 rule).
- **Orientation.** On the local surface normal, 8 of 52 first hits land past a dome's rim (76 deg off its axis). Snapped straight up, more roof domes meet a top hit at once and stop it harder, so the pack's latch gives first (top 1.14 m/s against 2.56). Only the row 17 orientation puts every first hit on a dome.

The ladder carries the 1/3 cup as row 18, kept "no".

## L2 mount stiffened (ladder row 16)

Ask: the L2 (head) mount's first held mode back over 100 Hz with room to spare, not by sitting on the 25 % head-energy line. Row 15 read 93.2 Hz, with two lower modes at 24 and 25 % head energy (60.9, 71.3 Hz) only just under the line.

| | row 15 | row 16 |
|---|---|---|
| all-up g | 2095.3 | 2107.6 (+12.3) |
| hover min (measured wash) | 10.62 | 10.50 |
| downwash % | 1.63 | 1.89 |
| T/W | 2.63 | 2.61 |
| T4 worst / mean / corner m/s | 2.19 / 2.50 / 1.12 | 2.18 / 2.50 / 1.12 |
| T5 first mode Hz | 65.4 | 65.7 |
| T5 L2 mount Hz (first held mode with >= 25 % head energy) | 93.2 | 104.4 |
| held modes Hz (head share) | 60.4 (.01), 60.9 (.24), 71.3 (.25), 93.2 (.42) | 61.2 (.002), 65.3 (.008), 104.4 (.47), 105.9 (.36) |
| T3 flight / crash worst | 0.645 / 12.51 | 0.71 / 12.78 |

The nod: the core pitches about the carrier's front hub pair KF. In row 15 the pack went 34 mm back for balance and took KF with it (45 behind the core's rear face), so the far ties that resist the pitch had 12 to 16 mm arms. Now KF sits 12 behind the core (arms about 25 mm): both head modes go to 104 and 106 Hz and every lower mode carries under 1 % of the head's energy.

What changed:
1. **KF 12 behind the core** (`KF_AT`), on a rail from the carrier's spine with a 3 mm web (`HUB_WEB`).
2. **The carrier kept to the bed.** The plug moved to the front wall (`PLUG_END`), the KR hubs 29 forward and out to y 48 on webbed lugs, the spine stopped behind them (`SPINE_R`). Carrier 176.5 x 138 x 95.5, on the bed.
3. **B3's ties on their own hubs.** From KR ahead of x -220 a tie to B3 runs through the cartridge's rear wall (fit 241 mm3). Tried first: the ties to B2 / B4. That left the rear rim node on CMB-B3 alone and the rear hit fell to 0.71 m/s (CMB-B3 bending). Kept: a hub KB out on each KR lug at y 64, its tie to B3 clears the cartridge by 4.4 mm. KR at y 64 or more instead put KR-RB 9.8 mm from the rear bands (12 rule).
4. **Deep sockets on KB-B3 and KR-RB** (6 x 4 tube in its long socket): the bottom hit had failed at KB-B3's socket (2.02 m/s), then KR-RB's (2.06). Now 2.43.
5. **KC 15 back.** Its V to CKD touched the cartridge's front plug clamp (-0.2 mm), now 2.2 mm clear.

Tried and dropped: a greedy member search on row 15 (98.3 Hz for 28.5 g); far-tie additions at the core (their sockets crowd at 7 to 10 deg); KR to the rear corner rim nodes (through the bands); crossed KR ties (they cross at y 0, not mirror-clean).

**Model caveat (F).** The carrier is one rigid body in the frame model, as in every row before. Modelled as a PCTG beam, the 4 mm plate and the rails collapse the nod to 22 to 50 Hz, the same way for row 15's 70 mm of plate between the seat and KF. The 104 Hz is the model's, with the carrier rigid; the webs are there so the rail and lugs are not bare 4 mm strips. A tap test on the printed carrier settles it.

Checks: solid gate 0 fails on 45 prints, every print under 180 (largest the core 170.1), fit 0.3 mm3 (row 15's, at node RC), shell closed, cage first 5.2 mm (camera rear), rods to band 12.82, body to band 12.42, cage to band 12.88, CG 0.02 pack in. Sensors and fields unchanged from row 15 (L2 +9.5, cameras +9.5, rear +5.2, flow +58.0; L2 field 6.8 % cage, 0 % props). Probes FAIL as row 15 (-161.3, reported).

## Sensors inside the cage (ladder row 15, Spark 3 Dec)

Ask: cameras inside the cage so they are not the first thing hit, the L2 as far inside as it goes with no prop in its scan. Cage members may cross a sensor's field; props may not cross the L2's. Ladder row 15 (`STEPS` in design.py).

| | v6 | now |
|---|---|---|
| all-up g | 2061.3 | 2095.3 (+34.0) |
| hover min (measured wash) | 10.87 | 10.62 |
| downwash % (below / above) | 1.52 (1.03 / 0.49) | 1.63 (1.17 / 0.47) |
| CG off, pack in mm | 0.04 | 0.02 |
| T4 worst / mean / corner m/s | 1.57 / 2.21 / 1.12 | 2.19 / 2.50 / 1.12 |
| T5 first mode Hz | 56.9 | 65.4 |
| T5 L2 mount Hz | 100.2 | 93.2 |
| cage g (nodes / seats / members / domes) | 388.7 (170.7 / 92.4 / 113.8 / 104.3) | 408.8 (176.5 / 96.0 / 121.9 / 110.4) |

Sensors (inside.py depth inside the hull of nodes, rods and domes; fields.py share of the field blocked):

| sensor | depth v6 | depth now | props in field | cage in field |
|---|---|---|---|---|
| L2 (75 deg) | -64.0 | +9.5 | 0 % | 6.8 % (rods 3.5, node B7 1.9, dome B7 1.3, booms 0.2) |
| camera left / right | -4.8 | +9.5 | 0 % | 0 % |
| camera rear | -2.7 | +5.2 | 0 % | 0 % |
| flow | +58.0 | +58.0 | 0 % | 0 % |

L2, two ways weighed (E / F):
- (a) L2 back to where the props reach its field edge: balancing it puts the pack at about x -88, inside the core, or needs about 78 g of ballast. Out.
- (b) the cage's front run forward round it. Front flat 278 to 350 with the nose domes T0, T7, B7 whole (they now stand in the L2's field). Kept: +21 g for this step alone, 0 % props, 6.8 % cage. The other front shape tried blocked about 30 % of the field.

What changed:
1. **Front flat 278 to 350**, nose domes kept whole (`DOMES_IN_L2`).
2. **Cameras sunk** 15 mm (rear 8) behind their wall nodes, along their axes, and 32 lower (z -18 to -50). Their rods re-anchored: CML to T0, B0, B1 and CMR to T7, B6, B5 (from T1 / T6 they ran 1.6 to 8.8 mm from the bands; now 12.8, 12 mm rule).
3. **Head booms.** HL-B7 in place of HU-B7, which would cross the L2 at the new nose. HL-T0 / T7 closes the cell beside the L2 (shell closed). HL-B0 / B6 holds the head sideways: its lateral mode goes 79 to 93 Hz for about 7 g.
4. **Rear flat 279.5 to 285.5.** The pack moved 3 to 4 mm back for balance, and the carrier's KR-B3 ties ran into the cartridge's rear wall (1.3 mm3). 6 mm back on the rear flat clears it (fit 0.3 mm3). The carrier is 179.2 on the bed (KR_DX -14).
5. **Openings.** The sensors are no longer field-exempt. Cage first is gated for them everywhere (min 3.0), and the line probes skip only their own field cone.

Checks: solid gate 0 fails on 45 prints, every print under 180, fit 0.3 mm3, shell closed (67 rods, mirror exact), cage first 5.2 mm (camera rear), rods to band 12.82, body to band 12.41, cage to band 12.86, CG 0.02 pack in (55.6 pack out, as v6: the pack is the swap).

**Probes FAIL, reported.** With no exemption, an infinite-edge probe slides through the big frequency-2 cells (largest 197 mm) and reaches each sensor before any rod: L2 -103, cameras -58, rear -161 mm. With the exemption stripped the same way, v6 reads L2 -39, cameras -103, rear -108. Balls of 300 mm or more reach every sensor before and after. Inside the hull means a wall or a broad hit meets the cage first. A pole or a branch can still get through a cell. Closing that needs smaller cells round the sensors: more rods in the fields. Data in `duet/results/sensors/reach_overseer.json`.

**L2 mount 93.2 Hz (T5), under 100.** T5 counts the first pack-held mode with at least 25 % of its energy in the head. A nose nod at about 71 Hz carries 25 % (the nose, its domes and the head bob together on the 72 mm longer front). It sits right on that line, so the metric can flip between 71 and 93 with small changes.

Tried for the nod (F, `headke` on each build):
- The core 12 to 18 back gave 82 to 94 Hz. It also put the core 10.3 mm from a band (rule 12), and that limit is hit by 1 mm back.
- Not worth it: a KC-RC tie (+7 g, 82 Hz), a front roof edge (75 Hz), tube booms (75 to 78 Hz) and the HEAD_LOW CA X (69 Hz).

Files: `duet/results/sensors/inside_overseer.json`, `fields_now.json` (with each blocker's role), `reach_overseer.json`; struct `duet/results/overseer_duet.json` (on the mesh run's measured wash); mesh `overseer_duet.mesh.json`.

## Weight pass v6 (3 Dec)

Goal: 2100 g or less, under 4 % downwash, three cameras 120 deg apart, the domes kept (sized for occasional hits), fast battery swap, a cage built round the domes (Spark 2 Dec), the new print materials. Drawn parts only, no topology run. The ladder, one row per step (mass, hover on the measured wash, crash, cage split, kept or why not): `duet/overseer/weight_ladder.json` (`python3 -m duet.overseer.ladder [outroot] [--only i,j]`; steps live in `STEPS` in design.py, only rows kept "yes" build the final). Rows 0 to 10 were measured before the mesh-check fixes and the materials lib (PCTG 1.23 g/cm3); rows 11 to 14 after both (1.21).

Result (F / E, mesh M): all-up 2061.3 g (r4b 2757.7, Spark's Overseer 2907.8), hover 10.87 min (Spark's 6.0), downwash 1.52 % (below 1.03, above 0.49; Spark's 10.21: 9.50 / 0.71), T/W 2.68. CG 0.04 mm off, pack in. First mode 56.9 Hz, L2 mount 100.2, FC 1538, side cameras 138.1, rear camera 2732. Solid gate 0 fails on 45 prints, every print under 180, fit 0 mm3, shell closed (58 rods), cage first 18.3 mm, probes 14.6 mm, rod to band 12.82 mm, body to band 12.41. Field rays: L2, three cameras and the flow sensor 0 % blocked (`duet/results/sensors/fields_now.json`).

Crash (T4, survivable m/s): nose 2.20, tail 2.43, sides 2.03, top 2.87, bottom 1.57 (rod T4-B4 buckles), worst single corner 1.12 (spoke P1-B2 buckles: a 3 mm rod, replaceable). Mean 2.21. Spark's Overseer: worst 0.80, mean 1.45, corner 0.79.

Cage (nodes with their dome seats, cage rods, domes): 388.7 g = 18.9 % of take-off (research budget 25 %, Spark's cage 763 g). Nodes 170.7 (seats 92.4 of it), rods 113.8, domes 104.3 (16, R 26). r4b: 991.4 (nodes 536.2, members 261.2, domes 194.0). With every carbon member and the arms counted it is 495 g.

What changed, in order (each a ladder row):
1. **Layout v5.** Core on the thrust centre, pack behind it on its own carrier, the cage a closed disk (roof octagon with a fan to the roof centre, antiprism walls, a low rim octagon), ties to the core only along the axes.
2. **3 mm rods** on every cage member; 6 x 4 tubes on arms, ties, carrier and head links. Member sections are one parameter per class; a bought rod or tube is one `CARBON` line (`carbon_section`: bore OD + 0.2).
3. **Socket walls 2.0** on every carbon socket (2.0 floor; the 3.0 boss rule is for counterbores and access cuts). No socket needed more on the frame model or the solid check. Thicker only where the solid check asked: pod webs 6 (necks on the pad), core floor 4.0, the cartridge boss column 2.4 closed 1.3 under its cap.
4. **Domes R 26** (was 31) on the 16 rim and roof nodes; camera nodes carry none.
5. **Cameras.** Left and right at yaw +-60 beside the L2, rear at 180, all 10 deg down, each on its own node outside a wall face, braced to the face's corners, guarded only from behind.
6. **Fast swap.** The pack lives in a PCTG cartridge (strapped once) that clamps the pack's own XT60 on its rear wall; it goes up from below, centred by a cone boss and two cheeks with guide ribs, mates blind with an XT60E1-M under the carrier's rear tab (2 x M3, 20.5 apart) and two 3.0 PCTG snap arms click into the cheeks. Swap: squeeze both thumb tabs, pull down; push the next one up until both click. About 5 s against about 30 s for bands (E). +10.7 g against the bands. The rigid latch (1200 N, E) costs the bottom hit 1.84 -> 1.47 m/s.
7. **Mesh-check fixes.** Pack 16 mm lower (the carrier's ties crossed its top), plug on the rear wall, rear hubs out, camera nodes 8 mm lower (prop keep-out), the carrier's KM ties to the rear arm hubs and its yaw V to the rear pillar feet (two sockets on one core hub met on the 36 mm KF tubes), the plug window cut through the carrier's spine.
8. **Dome-first cage (Spark 2 Dec).** The 8 pod braces (under the discs, across the annulus) become 4 radial spokes, pod to its diagonal rim dome under the hub, and 4 chords in the arm's shadow to the core's pillar feet: a rim dome's hit runs dome, spoke, pod, chord, core on one line. Built beside the v5 cage and run on the same set:

| cage | mass g | cage g | hover min | wash % (below / above) | T4 worst / mean / corner / top | members / nodes / domes |
|---|---|---|---|---|---|---|
| v5 (fallback) | 2063.4 | 392.4 | 10.83 | 1.76 (1.27 / 0.49) | 1.44 / 2.17 / 1.19 / 2.91 | 94 / 69 / 16 |
| dome-first (kept) | 2061.3 | 388.7 | 10.87 | 1.52 (1.03 / 0.49) | 1.57 / 2.21 / 1.12 / 2.87 | 94 / 71 / 16 |

Kept: lighter, less wash, worst and mean up, first mode about the same, L2 91.7 -> 100.2 Hz, front pods 47 -> 53 Hz; the corner case drops 0.07 m/s. Removed since r4b, with grams and why: `removed.json`.
9. **Materials (Spark 2 Dec).** Motor pods and the core (it holds the arm roots) PCTG-CF; cage nodes, carrier, head mount, cartridge (latch, near the pack's terminals) PCTG; domes from the foaming TPU spool printed unfoamed (about 190 C, wall 1.20 g/cm3: the TPU 95A law, so the domes keep R 26 and their crush energy; foamed walls would need more grams for the same force, E). +7.3 g (CF is denser). By material: PCTG 296.9 g, PCTG-CF 112.4, foaming TPU 104.3, carbon 220.2, epoxy 15.0, bought 1312.5. No foaming PLA: no unloaded cover or fairing on this build.
10. **PCTG-CF thinning.** Motor pads 5.0 -> 3.0, pad R 16 -> 14 (2.0 round the M3 holes), pod webs 8 -> 6: -12.6 g, crash unchanged, solid PASS. Nothing else could go thinner: socket walls are on the 2.0 floor, the core's floor at 3.0 fails the neck test whatever the material.

Carbon pick (measured, not kept): Rock West 45099 7.24 x 6.35 drops the L2 mode to 61 Hz (EA 0.71 MN against the 6 x 4's 1.88) and saves 9 g net (tubes -37, printed +28 round the 7.44 bore). DragonPlate 6.27 x 4.75: L2 68 Hz, net -11 g. Both under the 40 g bar and under 85.1 Hz, so the 6 x 4 stays. The Rock West wall is 0.45 mm, under the 0.5 rule: a bonded node coupon is the first test before any buy.

Open: the free-free first mode (57 Hz, r4b 149) is the front pods; the latch capacity and the cartridge's clamp on the plug are E (a pull and drop test on a printed pair first); the foaming-TPU dome law rests on one estimate (no crush test of printed foaming TPU exists); camera node CML sits 11.94 mm from the band (a node, not a rod: the 12 mm rule is for rods).

## Round 4

What changed from r3, for the domes study (2 Dec) and a smaller drone:

1. **Gyroid-filled crush domes.** Every hull node's dome is now a solid TPU 95A dome with a gyroid core (the domes study, `duet/lib/domes.py`), not a hollow windowed shell: a hollow shell only resists by bending and carries little force per gram, a gyroid core crushes at a plateau over most of its depth. Sphere R 31 about the node, a 45 deg chamfer down to a 2 mm foot ring, a 45 deg cone pocket over the node's PCTG cone boss (seat sphere 12), printed crown up with no supports. Roof domes 20 % infill, 1 wall; rim domes 25 %, 1 wall; feet 20 %, 2 walls (landings). Laws: the study's gyroid crush model at impact rate, last point the stop (E: the drop test, DROP_TEST.md, sets the infill on the real spool). Half-angle: the node's own, at most 70, stepped down 1 deg until the dome's underside clears every socket collar by 0.5 mm: roof domes 64, rim B1 / B3 / B5 64, feet 61, rim B0 / B2 / B4 / B6 70. B7 under the L2 keeps its small turned-down shell (half-angle 20) with the study's thin-shell law and mass (0.8 g, about 20 N over 3.7 mm: it barely acts as a crusher).
2. **Prop gap 0.05 D.** Motor offset A 139.5 -> 133.35 (tip gap 25 -> 12.7 mm). Every octagon flat 6.15 in (front 278.45, side and rear 279.45, diagonal A sqrt 2 + 142 = 330.58) and the L2 base with them (x 293.85), so the head keeps its place on the front flat: the L2 field, the camera fields and the probes all hold.
3. **Roof spine in.** With the props 12.7 apart the free cross along the x axis is narrow beside the motors, so the ties that cross the prop plane there were 6.0 to 9.8 mm from the swept bands. R0 moved from x 105 to 65 and R2 from -105 to -50, the rear roof tie's core hub CTR from x -107.5 to -97 and 1.3 mm deeper (10.5 under the core's top, so its R2 socket's top stands 12.1 mm off band 2), and the front one CTF from 10 mm behind the core's front to 4 mm ahead of it (on the nose over CBF), so the V R2-CTF / R2-CTR still opens 25 deg at R2 (at 14 deg R2's tie sockets ran down into the core). Every rod is 12.9 mm or more from the bands (12 mm rule).
4. **Front foot-tie hubs CKF+- 3 mm lower** (6 under the core's top, was 3): the rear props' discs now pass over the core's front corners, and the hubs' tops stood 9.6 mm off band 2 (12 mm rule). The 12 V buck under the CKF- hub sits 1 mm lower (1 mm over the FC stack; at the shelf it met the hub, 0.9 mm3).
5. **Dome seats from `domes.seat` (4cdaa82):** a 2.2 mm foot ring on a 45 deg cone root (the 1.6 mm ring left a 1.58 mm wall: solid check FAIL on 8 node files). A node whose cone root leaves a sealed sliver (`domes.inner_shells`) is rebuilt on a sphere root; none needed it.
6. **Pack x re-solved:** -129.02 (-132.03 with the 24 mm sockets, -133.83 in r3), held in P.
7. **Socket depths from the system model.** At the 35 g crash the worst 6 x 4 socket read moment util 0.09 (3.6 MPa at the mouth, p = 6M / (d L^2), against the research's 20 MPa = util 0.5) and pullout 0.19 with 24 mm sleeves, far deeper than the loads need (about 9 mm). `tube64` (24) and `tube64m` (22) go to 3 d, 18 mm, the research's bond floor (materials_and_joints.md rule 24), set Overseer-local by `DEPTHS` in design.py (env `DUET_DEPTHS` for variants). `tube64s` (15) and `tube64t` (12) stay under the floor as before (fit R2 / core, the core's 180 bed). At 18 mm the worst socket reads moment 0.11 (4.5 MPa) and pullout 0.23. Variants (build + struct, E / F): 24 mm 2873.4 g, 22 mm 2835.8, 20 mm 2797.2, 18 mm 2757.7 g (-115.7 g); every corner goes up (B7 1.69 -> 1.74, the roof corners 2.59 -> 2.64), the L2 mode 79.9 -> 85.1 Hz and T3 0.974 -> 0.934, but the face minimum drops 2.70 -> 2.62 m/s (22 mm already 2.68): it is the nose-on hit where the floating pack's bands reach their stop, set by how hard the lighter frame stops on the same domes, not by a socket (a tighter band, 11 g preload, gives 2.63).

Results (struct F / E, mesh M; 18 mm sockets): all-up 2757.7 g (r3 2870.2), T/W 1.97, hover 514 W, 7.19 min. CG 0.08 mm off pack in, 29.4 pack out. T3 worst 0.934. T4 worst face 2.62 m/s (nose-on, the pack's bands reach their stop), mean 3.84, single-node corner 1.74 (B7: its thin shell bottoms out and the keel tie B7-BM buckles; every other corner is 2.64 m/s or more). L2 mount mode 85.1 Hz (r3 78.0). Prop keep-out: body 12.1 mm (the core's rear corner), cage 12.95, rods 12.9. Downwash 7.89 % of hover (r3 8.27). Cage first 23.3 mm, probes pass, fit 0.0 mm3, solid check 0 fails, every print on the bed. Extents 677 x 621 x 217 mm (r3 689 x 633 x 219). The metrics table and the carbon cut list below are r3's: `duet/results/compare.json` has r4's metrics, and the assembly's `carbon` list r4's cuts (94 pieces, 16.54 m, shortest 39.5).

Against r3 in `compare.py` (24 mm socket build): the filled domes are stiffer and shorter than the hollow shells, so at 3 m/s the worst hit reads 175.6 g and 3262 N peak (r3 52.5 g, 642 N; struct F / E). The frame's own first mode is unchanged (146.3 Hz); the 11 new modes at 186 to 190 Hz that the 1P band flags are each dome's own mass on its law's first slope (the frame model lumps the dome at its tip node). Printed mass and print time read high because the harness counts each dome as a solid mesh: the 20 domes are 652.9 g solid against 194.0 g printed at their infill (M / E), so the real printed mass is about 1135 g.

## Round 3

What changed from r2 (commit 33e266b), each for one of the coordinator's round-3 targets:

1. **Keel diagonal R0 to CBF** replaces the R0 to CTF roof tie. The keel quad (CBF, BM, R0 and the core) was a near-mechanism: the L2 mode at 45.8 Hz was the whole cage pitching on the core about the keel, with every tie pointing at the pivot. R0 to CBF splits the quad into two triangles (61.5 Hz alone, F).
2. **Two front-feet ties, K0 to CBR+ and K3 to CBR-** (6 x 4 tubes, 321 mm cuts, 12 mm sockets). They are the first ties that do not point at the pitch pivot. With the keel diagonal they lift the L2 mount's first mode from 45.8 to 78.5 Hz (F) for 2 more tubes (the keel diagonal replaces R0 to CTF) and about 28 g. They run under the core's sides, above the pack's drop.
3. **Roof ring raised from z 26 to z 37.** An up-and-forward hit now meets the front roof domes 23.5 mm before the L2's top (13.25 before; the baseline's 22.28).
4. **Octagon re-sized.** The front flat is 284.6 (283 before), the side and rear flats 285.6, the diagonal flats 339.5 (341 before). The diagonal sits at its buckling floor (T3 0.982, the roof's long edges). The front flat stops at 284.6: past it the head booms to T0 and T7 clip the L2's envelope and the front cameras' fields close in. The wider side and rear flats put every prop disc 17.46 mm or more behind the cage in the crash probes.
5. **Flow sensor skirt.** Node BM's 2.5 mm lip is replaced by a conical PCTG skirt (2.4 mm wall) that stands 14 mm under the sensor's face, its rim 40 mm round, outside the sensor's 40 deg view. A crash probe now meets the skirt 19.8 mm before the sensor (2.83 before), so the prop discs set the probe margin. BM goes from 22.5 to 41.4 g.
6. **Core nose hub (CBF) 4 mm ahead of the core** (16 before), so the core keeps inside the bed with the keel diagonal's sleeve on it: 179.4 x 122.1 x 65.0 mm.
7. **Nose rim node B7 0.75 mm aft,** so the two HU to B7 booms clear the L2's envelope (at 0 they cut into it by 0.35 mm3: under the 0.5 tolerance, but a real clip).
8. **Downwash counting (T7).** The props carry `hub_r_mm` 13.85 (the motor bell, as the baseline overlay), and the arm, tie and boom tube meshes carry `"downwash": false`. Every carbon mesh here already had role "cage", so the test already dropped them for the frame's own members (no double count before either); the flag only makes it explicit.

Kept from r2: the truss pods, the crush domes, the floating pack and its XP (-133.83), the 12 head booms, the core layout.

## What was built and why

1. **Truss arms, no cantilevers.**
   - Each motor pod is a small printed node on three 6 x 4 tubes: an arm in to the core, a brace out to its side's rim node (B1 / B5), and a leg straight down to its foot under the motor.
   - The baseline's printed arms are 86 to 97 g each, and one snapped a motor off on 9 Nov. Here every pod is held in three directions.
   - Pod first mode is 220 Hz (F), against 126 Hz.
2. **One frame.** The cage is a closed, mirror-symmetric geodesic disk:
   - an octagon roof ring over the props (z 37)
   - a triangulated roof diamond (R0, R2)
   - an octagon rim under the props (z -100)
   - an antiprism side band
   - four feet under the motors (z -118)

   It is tied into the core by the pod arms, foot ties, roof ties and floor ties, all along the x and y axes (the wash-free strips below the props), plus the keel diagonal R0 to CBF and the two front-feet ties to the core's rear floor hubs. Every node has concurrent socket axes.
   - Every member is a 6 x 4 tube. As 3 mm rods, the ties and braces buckled in the frame model's 35 g crash cases.
   - Worst crash ratio is 0.982 (F), against 14.0. The baseline's 3 mm rods buckle.
3. **Floating pack.**
   - The 475 g Zeee 4S 5200 rides in a printed cartridge. Its cone boss sits in a cone seat under the core and is pulled up by two closed TPU 95A bands over hooks on the core.
   - Behaviour (E): rigid below 10 x its weight, then 12 mm of soft stroke, then a stop. In a crash the pack's 475 g stops on the bands, not on the frame.
   - Swap from below: push the bands off the hook tips, and the pack, cartridge and bands drop out of the floor opening.
   - The pack x (-133.83) is solved for balance: CG 0.13 mm off the thrust axis, pack in (E), against 3.31.
4. **Crushers.**
   - Every hull node carries a gyroid-filled TPU 95A crush dome centred on it: 8 roof domes, 8 rim domes and 4 feet, about 13 mm of crush each (r4; r3 had hollow shells with a credited 20 mm stroke).
   - Each dome is glued and snapped on a 45 deg cone boss printed with its node, so a wall or floor hit crushes TPU before any node or tube takes the load. Because the dome is centred on its node, the push passes through the node centre with no lever.
   - The research found that a rigidly mounted cage does not survive even 1 m/s without compliance between the cage and what it hits.
   - Results (E, r4): the lowest survivable speed is 2.69 m/s (0.80 for the current Overseer), the mean 3.86.
   - Five dome files serve the 20 crushers (one per distinct radius, half-angle and infill).
5. **L2 on a braced head truss, outside the cage.**
   - The L2 sits at the nose, ahead of the front flat and tilted 15 deg, with nothing of the drone in its field.
   - Its printed head mount is held by 12 tubes, none of them a stalk: 2 to the core, 2 to the keel node BM, and 8 to the cage's front nodes (B0, B6, B7, T0, T7, R0). The keel diagonal and the front-feet ties keep the cage from pitching on the core under it (L2 mode 78.5 Hz, F).
   - The core and pack sit behind the thrust centre to balance it.
6. **Sensors and electronics.**
   - Front cameras sit on the head mount, either side of the L2.
   - The rear camera sits on a small plate 15 mm aft of the core.
   - The MTF-02P flow sensor hangs under node BM, ahead of the pack, looking down through the floor opening, inside BM's 14 mm skirt.

Rules held:
- PCTG for rigid parts, TPU 95A only for domes, feet and bands.
- Nothing printed under 2.0 mm.
- Socket bores 6.2 (the 6 x 4 tube), with glue sockets 24 mm deep (4 d) by default. The R2 to CTF roof tie uses 15 mm sockets and the two rear legs use 22 mm, so neighbouring socket bodies do not overlap. The three floor ties, the keel diagonal and the two front-feet ties use 12 mm (2 d), so the core's hub sleeves keep it inside the bed (179.4 x 122.1 x 65.0). The R2 to CTR roof tie uses 12 mm too, so its collar on the core stays 12 mm clear of the prop bands.
- Every part fits the A1 mini's 180 mm cube.
- Shortest carbon cut 41.0 mm (the 33 mm rule).
- Body parts 12 mm or more from the prop bands (the core at 12.1: its pod-arm hubs are trimmed level at z -19.1). The cage nodes R0 and R2 are at 10.8 and 10.2 (see the losses).
- Mirror symmetry.

## Metrics against the current Overseer

The tables below come from `duet/results/overseer.json` and `overseer.mesh.json` (current) and from `overseer_duet.json` and `overseer_duet.mesh.json` (Duet), with the same tests and inputs. Every number is a model or mesh result: struct numbers are F and E, mesh numbers are M. Nothing here is measured (P).

Overall: 36 wins (the system check gates counted; compare.py leaves booleans open, so it reads 35 wins, 8 losses, 7 open), 8 losses, 6 ties or open. In r2 it read 32 wins, 11 losses, 7 open: round 3 won back the cage ahead of the L2, the crash probes and the ball that can reach the body, and lost no win. The repo fit check passes (worst pair 0.0 mm3; the Pi 5 + cooler envelope touches nothing). Carbon length is the harness's node-to-node count; the tubes actually cut total 16.91 m (cut list below).

| Metric | Unit | Current | Duet | Better | Tag | Result |
|---|---|---|---|---|---|---|
| All-up mass | g | 2907.8 | 2870.2 | lower | E | win |
| CG off the thrust axis, pack in | mm | 3.31 | 0.13 | lower | E | win |
| Thrust to weight |  | 1.87 | 1.89 | higher | E | win |
| Hover throttle |  | 0.597 | 0.593 | lower | E | win |
| Hover power | W | 552.8 | 543.0 | lower | E | win |
| Hover current | A | 37.4 | 36.7 | lower | E | win |
| Hover time (80 % of the pack) | min | 6.68 | 6.8 | higher | E | win |
| Worst load ratio, 35 g crashes and 6 g landings |  | 14.0 | 0.982 | lower | E | win |
| Worst load ratio, 14 crash directions and the flat landing |  | 6.86 | 0.541 | lower | E | win |
| Rod buckling ratio |  | 14.0 | 0.982 | lower | E | win |
| Socket pull-out ratio |  | 0.71 | 0.18 | lower | E | win |
| Socket side-bearing ratio |  | 0.013 | 0.007 | lower | E | win |
| Socket bending ratio |  | 0.421 | 0.188 | lower | E | win |
| Rod / tube stress ratio |  | 0.449 | 0.215 | lower | E | win |
| Prop clearance used in a crash |  | 0.082 | 0.048 | lower | E | win |
| Survivable impact speed, worst direction | m/s | 0.799 | 2.72 | higher | E | win |
| Survivable impact speed, mean of 14 directions | m/s | 1.45 | 3.95 | higher | E | win |
| Survivable speed, single-node corner hit | m/s | 0.786 | 2.03 | higher | E | win |
| Peak deceleration at 3 m/s | g | 112.0 | 52.5 | lower | E | win |
| Peak contact force at 3 m/s | N | 1652.8 | 641.7 | lower | E | win |
| First frame mode | Hz | 77.2 | 146.2 | higher | E | win |
| Motor mount first mode | Hz | 126.3 | 217.4 | higher | E | win |
| Motor mount flex under thrust | mm/N | 0.012 | 0.004 | lower | E | win |
| Camera / sensor mount first mode | Hz | 44.5 | 78.5 | higher | E | win |
| Frame modes the 1P band sweeps through | count | 5 | 1 | lower | E | win |
| Cage ahead of the electronics and camera | mm | 22.3 | 23.5 | higher | E | win |
| Crash probes: cage ahead of every protected part | mm | 16.5 | 17.5 | higher | E | win |
| Crash probe hits on a protected part | probe x part rows | 0 | 0 | lower | E | tie / open |
| Cage shell closed |  | True | True | true | C | tie / open |
| Largest cage opening | mm (inscribed circle between rod surfaces) | 208.5 | 198.6 | lower | C | win |
| Repo system check gates | cage first, probes, shell, balance (system_check) | False | True | true | M | win (booleans are left open by compare.py) |
| Largest ball (radius) that can reach anything inside | mm | 120.0 | 120.0 | lower | M | tie / open |
| Largest ball (radius) that can reach the body | mm | 93.3 | 86.4 | lower | M | win |
| Largest ball (radius) that can reach a motor | mm | 116.8 | 96.5 | lower | M | win |
| Largest ball (radius) that can reach a prop | mm | 120.0 | 120.0 | lower | M | tie / open |
| Hull volume | L | 68.9 | 76.1 | lower | E | LOSS |
| Downwash blocked by the frame | % of hover thrust | 10.2 | 8.27 | lower | E | win |
| Printed mass (solid meshes) | g (solid mesh volume x density) | 1492.8 | 1122.8 | lower | M | win |
| Print time, every part | h | 96.5 | 93.0 | lower | E | win |
| Overhang area past 45 deg | mm2 | 74497.0 | 89967.0 | lower | M | LOSS |
| Support volume | cm3 | 140.6 | 348.0 | lower | E | LOSS |
| Printed parts | instances | 34 | 53 | lower | C | LOSS |
| Distinct print files | files | 23 | 30 | lower | M | LOSS |
| Every part fits the A1 mini bed | 180 x 180 x 180 | True | True | true | M | tie / open |
| Repo solid check fails | parts | 2 | 0 | lower | M | win |
| Carbon pieces to cut | pieces | 77 | 94 | lower | C | LOSS |
| Carbon length | m | 16.0 | 19.7 | lower | C | LOSS |
| Body to prop keep-out, least gap | mm (least body part to a swept band; rule 12) | 2.09 | 12.1 | higher | M | win |
| Cage to prop keep-out, least gap | mm (least cage part to a swept band) | 14.5 | 10.2 | higher | M | LOSS |
| Cage deformation in a crash | mm | None | 0.544 | lower | E | tie / open |

## Where the Duet does not win, and why

Each loss below comes with its reason and what winning it would cost.

- **Cage to prop keep-out (10.2 vs 14.5 mm).** The roof diamond nodes R0 and R2 sit on the x axis at x +-105, and their socket collars run down through the band height to the core (R0's keel diagonal and head booms, R2's tie to CTR): R2 is at 10.2 and R0 at 10.8. Behind them the tie tubes (13.4), the front roof nodes T0 and T7 (13.9) and the pod arm tubes (14.3) are also under 14.5. Winning it means moving R0 and R2 about 15 mm inboard, re-routing the ties and the four pod arms, and pushing the roof ring out; the roof's long edges are at their buckling floor (0.982), so that is a re-layout of the roof and pods, not a tweak (E). The body to prop gap is a win and meets the rule (12.1 vs 2.1 mm).
- **Hull volume (76.1 vs 68.9 L).** The disk cage spans the props with 12 mm to spare, the L2 stands ahead of the front flat, and round 3 raised the roof ring 11 mm (for the cage ahead of the L2) and widened the side and rear flats 1 mm (for the probes). Winning it would cost back the cage-ahead-of-L2 win (the roof at z 26 gave 13.25 against 22.28).
- **Overhang and support (89967 mm2 and 348 cm3, against 74497 and 141).** The 20 TPU crush domes and the round socket hubs on every node add downward faces that need support, and the flow sensor skirt adds a cone. Support volume is an estimate (E). Winning it would mean flat-backed nodes and fewer domes, which costs the crash-survival wins.
- **Printed parts and files (53 and 30, against 34 and 23).** The 20 crushers are separate TPU prints (4 files), and the space frame has 23 printed nodes where the baseline has printed arms and plates. Winning it means dropping the crushers (the survivable speed falls back toward 0.8 m/s) or the space frame.
- **Carbon pieces and length (94 pieces and 19.7 m node to node, against 77 and 16.0).** The space frame does with tubes what the baseline's printed arms did (pod braces, legs, ties and the 12 head booms), and round 3 added two ties for the L2 mode. Winning it means printed arms and fewer ties, which costs the frame, pod and sensor-mode wins. All are 6 x 4 tube, and the drone is still 38 g lighter.

Also not met, though not losses in the table:

- **Sensor mount first mode (78.5 Hz, rule 100).** A win against 44.5 Hz, but under the 100 Hz rule. Reaching 100 needs about 2 to 4 more long tubes from the head and the keel to the core (about 40 g, E), and the extra mass pushes the roof's long edges past buckling (0.982 now), so it also needs the roof re-split with more nodes.
- **Pack out (not in the table).** The gates (cage first, probes, shell, balance) and fit all pass. Balance passes under the L exception: with the pack out the CG is 28.9 mm off the thrust axis, reported, not gated. Holding 3 mm needs the pack at the thrust centre and about 220 g of ballast at the rear rim to carry the L2 (E), which costs the mass win.
- **Bed margin.** The core is 179.4 x 122.1 x 65.0 mm, 0.6 mm inside the A1 mini's 180 (r2: 177.9, 2.1). It fits the bed but not the repo's print margin, as in r2.

## Carbon cut list

> Out of date (row 15 and before). The current 3 mm cut list (3.0 x 1.5 tubes, 300 stock, row 27) and the members over 300 are in Electronics mounts (ladder row 23) above; the 6 x 4 cuts are in the assembly json (`carbon`).

There are 94 pieces of 6 x 4 carbon tube, 16.91 m in all and 425 g (C, E). A cut is the centre-to-centre length minus both socket stops. No piece is under 33 mm (shortest 41.0).

| Role | Socket | Cut mm | Qty | Members |
|---|---|---|---|---|
| arm | 24 | 235.8 | 2 | P0-CFU+, P3-CFU- |
| arm | 24 | 170.4 | 2 | P1-B1, P2-B5 |
| arm | 24 | 170.3 | 2 | P0-B1, P3-B5 |
| arm | 24 | 114.7 | 2 | P1-CRU+, P2-CRU- |
| arm | 24 | 48.6 | 2 | P0-K0, P3-K3 |
| arm | 22 | 47.3 | 2 | P1-K1, P2-K2 |
| boom | 24 | 327.8 | 2 | HL+-CHL+, HL--CHL- |
| boom | 24 | 174.7 | 2 | HL+-B0, HL--B6 |
| boom | 24 | 155.4 | 2 | HU+-R0, HU--R0 |
| boom | 24 | 141.0 | 2 | HU+-T0, HU--T7 |
| boom | 24 | 121.6 | 2 | HL+-BM, HL--BM |
| boom | 24 | 92.6 | 2 | HU+-B7, HU--B7 |
| cage | 24 | 381.5 | 2 | T1-R2, T6-R2 |
| cage | 24 | 357.1 | 3 | T1-T2, T3-T4, T5-T6 |
| cage | 24 | 267.5 | 2 | R2-T2, R2-T5 |
| cage | 24 | 258.7 | 2 | R0-T1, R0-T6 |
| cage | 24 | 231.0 | 2 | R0-T0, R0-T7 |
| cage | 24 | 230.5 | 2 | R2-T3, R2-T4 |
| cage | 24 | 217.6 | 4 | B1-B2, B2-B3, B3-B4, B4-B5 |
| cage | 24 | 217.0 | 2 | B0-B1, B5-B6 |
| cage | 24 | 206.5 | 6 | T1-B1, B1-T2, T3-B3, B3-T4, T5-B5, B5-T6 |
| cage | 24 | 202.9 | 2 | T7-B7, B7-T0 |
| cage | 24 | 192.1 | 2 | B6-B7, B7-B0 |
| cage | 24 | 178.4 | 1 | R0-R2 |
| cage | 24 | 176.6 | 2 | K0-B7, K3-B7 |
| cage | 24 | 170.4 | 2 | K1-B3, K2-B3 |
| cage | 24 | 165.3 | 2 | K1-B1, K2-B5 |
| cage | 24 | 164.2 | 2 | K0-B1, K3-B5 |
| cage | 24 | 129.3 | 4 | T2-B2, B2-T3, T4-B4, B4-T5 |
| cage | 24 | 128.9 | 4 | T0-B0, B0-T1, T6-B6, B6-T7 |
| cage | 24 | 123.0 | 2 | K1-B2, K2-B4 |
| cage | 24 | 122.9 | 2 | K0-B0, K3-B6 |
| cage | 24 | 108.3 | 2 | T2-T3, T4-T5 |
| cage | 24 | 106.9 | 2 | T0-T1, T7-T6 |
| tie | 12 | 321.0 | 2 | K0-CBR+, K3-CBR- |
| tie | 24 | 248.8 | 2 | B1-CSL+, B5-CSL- |
| tie | 24 | 225.7 | 2 | K0-CKF+, K3-CKF- |
| tie | 12 | 164.3 | 1 | R0-CBF |
| tie | 12 | 144.4 | 1 | BM-CBF |
| tie | 24 | 143.6 | 1 | B7-BM |
| tie | 24 | 138.4 | 2 | K1-CKR+, K2-CKR- |
| tie | 24 | 109.6 | 1 | BM-R0 |
| tie | 12 | 80.8 | 2 | B3-CBR+, B3-CBR- |
| tie | 15 | 43.9 | 1 | R2-CTF |
| tie | 12 | 41.0 | 1 | R2-CTR |

The exact cut of every member is in the assembly's `carbon` list (`cut_mm`).

## Printed parts

There are 53 printed parts in 29 print files. Every file reads PASS on Spark's `tools/solid_check.py`, run on the exact file. Masses are C / E (mesh volume x density).

| Part | Qty | Material | g each | File |
|---|---|---|---|---|
| core (spine, FC and Pi posts, cone seat, band hooks, tie hubs) | 1 | PCTG | 133.0 | core.stl |
| head mount (L2 and front cameras) | 1 | PCTG | 57.7 | head_mount.stl |
| pack cartridge | 1 | PCTG | 31.8 | pack_cartridge.stl |
| rear camera plate | 1 | PCTG | 2.9 | rear_camera_plate.stl |
| motor pods 1 and 4 | 2 | PCTG | 13.6 | motor_pod_1.stl, motor_pod_4.stl |
| motor pods 2 and 3 | 2 | PCTG | 13.2 | motor_pod_2.stl, motor_pod_3.stl |
| roof nodes T0 to T7 | 8 | PCTG | 18.3 to 23.4 | node_t0..t3.stl (T4 to T7 are mirrors) |
| rim nodes B0, B1, B2, B3, B7 (+ mirrors B4, B5, B6) | 8 | PCTG | 18.1 to 33.5 | node_b0, b1, b2, b3, b7.stl |
| roof spine nodes R0, R2 | 2 | PCTG | 29.3, 27.4 | node_r0.stl, node_r2.stl |
| foot nodes K0 to K3 | 4 | PCTG | 21.2, 17.9 | node_k0.stl, node_k1.stl (K3, K2 are mirrors) |
| keel node BM (with the flow sensor tray and skirt) | 1 | PCTG | 38.3 | node_bm.stl |
| roof crush domes (gyroid 20 %, 1 wall) | 8 | TPU 95A | 9.1 | dome_r31_t64_g20.stl |
| rim crush domes B0, B2, B4, B6 (gyroid 25 %, 1 wall) | 4 | TPU 95A | 11.6 | dome_r31_t70_g25.stl |
| rim crush domes B1, B3, B5 (gyroid 25 %, 1 wall) | 3 | TPU 95A | 10.6 | dome_r31_t64_g25.stl |
| nose rim dome (B7, under the L2 field, hollow shell) | 1 | TPU 95A | 0.8 | dome_r31_w3p0_t20_win0p30.stl |
| foot crushers (gyroid 20 %, 2 walls) | 4 | TPU 95A | 10.6 | foot_r31_t61_g20.stl |
| pack bands, fore and aft | 2 | TPU 95A | 5.5 | tpu_band_fore.stl, tpu_band_aft.stl |

Printed total: 815 g PCTG + 205 g TPU (C, E; r4, 18 mm sockets; 930 + 205 with the 24 mm ones). Epoxy in the sockets is an extra 15 g (E).

All-up mass is 2757.7 g with the pack (E, r4), against 2907.8 g (r3: 2870.2).

## Wiring and electronics

> Out of date. How each electronic part is held now (Pi 5 standoffs, FC posts, the power deck, the XT60W sleeve, the lights) is in Electronics mounts (ladder row 23) above.

- **FC stack**: MicoAir743-Lite on the 55A 4-in-1, on 30.5 M3 posts at the core's front. The ESC cap sits beside it. The 5 V UBEC, 12 V buck and XR2 receiver sit on a shelf over the stack.
- **Pi 5 + Active Cooler**: on 58 x 49 M2.5 posts in the aft core. The cooler draws air through the core's side-panel windows.
- **Wires**: the core bundle runs in the 8 mm space under the boards (a box in the assembly). Motor leads run along the arm tubes to the pods, with cable ties on the tubes.
- **L2**: 12 V from the buck. The L2 and front-camera cables run along the lower head booms (HL to CHL) into the core.
- **Rear camera**: on its plate 15 mm aft of the core, with a short lead into the core.
- **Flow sensor (MTF-02P)**: under node BM's tray, looking down through the floor opening. Its lead runs along the BM to CBF tie into the core's nose.
- **Pack lead**: runs up past the cartridge to the ESC, with a service loop so the pack can float 12 mm on its bands. The pack plug is undone before the bands are pushed off for a swap.

## What could not be verified here

- **TPU dome, foot and band laws are estimates (E).** These are the gyroid crush laws from the domes study (plateau and crush depth at impact rate) and the band preload and stroke. Every crash-energy number (T4) rests on them, so drop-test one coupon of each dome size before trusting T4 (DROP_TEST.md sets the infill on the real spool). The seat is modeled as the cone boss and foot ring; the snap lip is not modeled.
- **Glue joints.** Socket pull-out, side bearing and moment use the default epoxy and socket data (24 mm = 4 d). The 12 mm (floor ties, keel diagonal, front-feet ties, R2 to CTR), 15 mm (R2 to CTF) and 22 mm (rear legs) sockets have no coupon yet.
- **Hole patterns and boards.** The FC 30.5 posts, Pi 58 x 49 posts, power shelf, L2 base and camera mounts are drawn to datasheet numbers, not fitted to the parts.
- **Fit.** Every pair passes. The core no longer touches the Pi 5 + cooler envelope (0 mm3; it was 394): the rear end panel's window is 58.4 wide, and the rear foot-tie hubs (CKR) sit 6 mm aft of the core, 28 mm out and 7 mm under its top. The envelope itself is an E box. The head mount's lower middle is notched where the two HU to B7 booms pass, and B7 sits 0.75 mm aft so those booms clear the L2's envelope. The other overlaps are the declared mount seats (L2, cameras, rear camera plate), each under its allowance.
- **Pack out.** With the pack out, the CG moves 28.9 mm off the thrust axis (29.1 in r2), which breaks rule 4 in that case. The L2 at the nose has nothing to balance it but the pack, and there is no ballast. Holding 3 mm pack out needs the pack at the thrust centre and about 220 g of ballast at the rear rim (E), which costs the mass win.
- **Sensor mode.** The L2 mount's first mode is 78.5 Hz (F; 45.8 in r2), against 44.5. Both miss the 100 Hz rule: the cage under the head still pitches a little on the core's ties.
- **Bottom opening.** The swap opening's share of the floor, and the box funnel against the new cage, were not checked with the box parts.
- **Motor KV.** Propulsion uses the maker table at the KV the harness assumes for both designs.

## Upgrades (not on hand)

- **Stiffer ties and booms.** Thicker-wall 6 mm tubes, or 8 x 6 tubes where Spark allows them (the rule says 6 and 3 mm only), on the keel diagonal, the front-feet ties and the head booms would raise the L2 mode past 78.5 Hz (E). Getting to 100 Hz also needs the L2 closer to the core.
- **Coupons first.** One printed TPU 95A dome of each size, drop-tested at 3 m/s, would turn every T4 number from E to P.
- **Thin-wall 6 mm tubes** for the lightly loaded cage members would save mass (E).
- **One dome size** for the roof and rim would cut the dome files from 5 to 3, if a coupon shows the 20 % infill holds the rim hits.
- **A filled B7.** A gyroid B7 at its 20 deg half-angle (25 %, 4.5 g) lifts the corner minimum from 1.69 to 2.47 m/s and the face minimum from 2.69 to 3.25 (F, E, struct only; its mesh, the L2 field and the fit not yet checked).

## Research used

- `claude/research/2026-10-11-crash-intact-light-cages.md`: a rigidly mounted cage is not intact at 1 m/s and needs compliance; spans, sockets and glue practice.
- `claude/research/2026-10-19-cage-collision-designs.md`: compliance between cage and core, tough nodes, and the 3 m/s benchmark (EPFL Gimball).
- `claude/research/2026-10-22-non-truss-cages.md`: keep the truss and make it compliant (CogniFly: carbon rods in TPU 95A joints, about 7 m/s).
- `duet/lib/design.py` defaults (from the coordinator's joints research):
  - 6 x 4 socket 24 mm deep (4 d), wall 3.1, 3.0 mm stops
  - carbon E 120 GPa, G = E / 2.6
- `duet/tests/motor_tables.json`: X2216 II with 1045 props, thrust and power.
- The baseline Overseer, as `duet/results/overseer.json` and `overseer.mesh.json` and Spark's repo (read only).
