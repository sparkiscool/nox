# Duet Scout fit-test coupons

Small prints that check each bought part, tube and bumper fits its drawn mount before the full parts are printed (Spark, 3 Dec). Built by `python3 -m duet.scout.coupons` from the current build (the assembly and its meshes): rerun it after the build changes and every coupon follows. Most are cut straight out of the part's own print file, so they are exactly the drawn geometry. Every file reads PASS on `python3 nox/solid_check.py` as written. Masses are mesh volume x the material's density (duet/lib/materials.py); print times are E (duet/tests/printability.py's rate).

**Body stack: coupon 02. Camera and SG90: coupon 09 (the head's frame and cradle, two files on one plate). Print coupon 00 first.**

**Servo:** DORHEA SG90, Amazon B0DFKPVRC2 (2 pack), Spark 3 Dec; his v5 note and the parts list name a Miuzei B0FGQ432JP (CHECK). Its sizes are from Spark's v5 head library, not the maker (E): body 22.8 x 12.5, ears 27.7 apart (pilots slotted +-0.5) (DORHEA SG90 (B0DFKPVRC2)); ear tabs at 6.0 .. 8.5 under the output face (DORHEA SG90); hub O7, arm 6.6 x 1.5 to r 16, 4.2 off the output face (SG90 horn (single arm)). The ear pilots are slotted +-0.5 so a clone 27.2 to 28 apart still fits.

## Coupons

| # | File | Coupon | What it checks | Mates with | Material | Size mm | g | Solid check | Confirmed |
|---|---|---|---|---|---|---|---|---|---|
| 00 | `00_socket_clearance.stl` | Socket clearance bars (print first) | Print it in the cage's own filament (plain PCTG) and settings. Scuff the tube ends as for gluing, then find, in each row, the smallest bore the tube slides into by hand to the bottom: that is BORE (design.py BORE: the standing rows set it; the lying rows show the +0.1 teardrop is enough). The dots count the bar: n dots = 3.05 + 0.05 n (3 mm rows) or 6.05 + 0.05 n (6 mm rows). | 3.0 x 1.5 carbon tube (scuffed), 6 x 4 carbon tube (scuffed) | PCTG | 100.0 x 86.8 x 22.0 | 67.2 | PASS | yes |
| 01 | `01_motor_pad.stl` | Motor pad (pod 1) | An ECO II 2004 sits flat on the pad; each of the four M2 x 6 SHCS goes up from below through its washer (6 x 0.5) and the pad into the motor's base. Check: the washer drops into its recess (6.6 across, 2.8 deep) flat on the pad's underside, the head clears the recess wall, and a 1.5 hex key reaches each head straight from below past the hub and its sockets (the build checks 4 across and 60 long). The shaft end clears the relief, and the 3.0 tube slides into the arm socket. | EMAX ECO II 2004 motor, 4 x M2 x 6 SHCS, 4 x M2 washer 6 x 0.5, 1.5 hex key, 3.0 x 1.5 carbon tube | PCTG-CF | 24.0 x 24.0 x 17.6 | 3.6 | PASS | no |
| 02 | `02_body_stack.stl` | Body stack: Radxa and FC (core) **[body stack]** | The Radxa Zero 3W (component side up, ports out of the -y side) sits on its four 6 x 6 posts and takes four M2.5 x 6 pan heads down through its holes into the 2.2 pilots, driven through the deck's windows; the Heatsink 5519A on it leaves 2.2 of air under the FC's posts; the MicoAir743 sits on the four O10 posts at 25.5 x 25.5, an M3 heat-set insert in each (set with the iron first), four M3 x 8 from above. Check the ports clear the rail and the USB-C and microSD can be reached. The 2.0 base under the floor is the coupon's own (in the core the pack's tray hangs there). | Radxa Zero 3W + Heatsink 5519A, 4 x M2.5 x 6 pan head; MicoAir743 AIO, 4 x M3 x 8 SHCS, 4 x M3 heat-set insert (Ruthex) | PCTG | 77.5 x 38.0 x 25.5 | 24.5 | PASS | no |
| 03 | `03_flow_drawer.stl` | Flow sensor drawer (core) | The MTF-02P slides in from the front, windows down, on the two 1.0 lips, until its SH1.0 plug end meets the rear stop with the plug's lead up through the stop's slot; one 2.5 mm zip tie through the two slots at the front end holds it. Check the windows are fully clear of the lips. | MicoAir MTF-02P, its SH1.0-4P lead, one 2.5 mm zip tie | PCTG | 31.9 x 23.0 x 14.0 | 3.5 | PASS | no |
| 04 | `04_strap_tray_xt60w.stl` | Strap tray front end and XT60W pocket (core) | The pack's front end slides up between the two front corner guides (2.75 clear a side for the 32 wide pack, 1.0 for the listing's 35.5) onto the ceiling bar with the 1 mm anti-slip strip on it; the 20 mm strap threads through the channel between the ribs (24 wide) over the bar; the XT60W (drone side) presses up into its pocket (0.2 a side) to the 2.0 lip, its leads up through the floor's slot, then is bonded (J-B Weld); the pack's XT60 plugs into it from below. | 4S 1500 pack end, 20 mm hook-and-loop strap, 1 mm anti-slip strip, XT60W-M (drone side), the pack's XT60 | PCTG | 49.0 x 27.5 x 42.0 | 13.9 | PASS | no |
| 05 | `05_core_rear.stl` | Core rear: UBEC tray, switch and XR2 (core) | The UBEC lies flat in the open tray off the rear plate (0.15 a side, on a strip of foam tape) and two 2.5 mm zip ties go round its rear end through the floor's four slots; the light switch presses up into its pocket with its lever out the back slot; the XR2 Nano drops upright into its sleeve and snaps under the two 0.6 lips, its tower antenna standing free toward the rear plate's slot. | ZTW UBEC 8A G2 (or the 5 V 5 A UBEC on hand), the light switch, RadioMaster XR2 Nano, 2 x 2.5 mm zip ties | PCTG | 70.1 x 33.0 x 18.7 | 18.1 | PASS | no |
| 06 | `06_buck_pocket.stl` | 12 V step-down pocket (core) | The 12 V step-down drops into its open-top pocket on the front plate (0.15 a side), one zip tie over it. Only needed if the FC has no 12 V pad. | Mini-360 class 12 V step-down (to buy), one 2.5 mm zip tie | PCTG | 23.0 x 14.0 x 10.3 | 1.8 | PASS | no |
| 07 | `07_rear_joint_strut.stl` | Rear joint: strut tongue (rear foot, CQ side) | The strut's tongue lies on the core's tongue (coupon 08) with 0.1 between their faces, the two 3.4 holes over the two inserts; two M3 x 10 SHCS from outside pull them together. Check the screws bottom in the inserts before the heads, and the lap has no rock. | core tongue (coupon 08), 2 x M3 x 10 SHCS | PCTG | 32.0 x 13.0 x 12.0 | 3.4 | PASS | yes |
| 08 | `08_rear_joint_core.stl` | Rear joint: core tongue (CQ side) | Two M3 heat-set inserts (Ruthex, O4.0 through pilots) set flush with the iron; the strut's tongue (coupon 07) bolts on with two M3 x 10. Pull the pair apart by hand: nothing moves. | strut tongue (coupon 07), 2 x M3 heat-set insert, 2 x M3 x 10 SHCS | PCTG | 18.0 x 13.0 x 7.0 | 1.8 | PASS | yes |
| 09 | `09_head_frame.stl + 09_head_cradle.stl` | Head: frame (saddle) + camera cradle, round the DORHEA SG90 and the Arducam **[camera]** | One coupon, two files on one plate, both whole parts (all mounting feature). The frame: the DORHEA SG90 (Amazon B0DFKPVRC2, the one Spark bought) sits against the two ear bosses with its shaft on the tilt axis and two of its bag's ear self-tappers go -y into the 1.6 pilots (slotted +-0.5 for clones 27.2 to 28 apart); the 6 x 4 boom and the two 3.0 truss tubes slide into their sockets. The cradle: with the horn on the spline (its own centre screw, on the bench) and its arm pointing down, the cradle goes down over the servo, the horn's arm into the +y arm's channel, two M1.6 x 6 self-tappers from +y into it; the M3 x 6 from -y through the idler boss into the frame's 3.3 journal. The Arducam case slides in between the rails (0.6 a side) under the bar until its back meets the arms' front ends, its two side screws through the rails' slots. Nod it by hand -20 (down) to +45 (up): nothing touches. | DORHEA SG90 with its horn and bag screws (ears, horn centre, 2 x M1.6 x 6), Arducam B030401 in its metal case, M3 x 6 SHCS (idler), 6 x 4 tube (boom), 3.0 x 1.5 tube (truss) | PCTG | 36.4 x 32.8 x 36.0 and 45.8 x 29.4 x 45.2 | 17.0 | PASS | no |
| 10 | `10_led_clip.stl` | LED clip (whole part) | The C-clip snaps onto a 3.0 tube (bore 3.10) and the usmile LED (O11 x 26) pushes into its ring (O11.3, 2.0 wall), lens forward; a drop of CA holds it if it turns. | usmile 12 V 1.5 W LED (O11 x 26), 3.0 x 1.5 carbon tube | PCTG | 22.8 x 15.3 x 16.2 | 1.7 | PASS | no |
| 11 | `11_bumper_node.stl` | Bumper node T0 (whole part) | Set the M2 brass insert (3.0 long) in the boss's 3.2 x 4.0 pilot with the iron, flush. Slide the tubes in dry (by hand). Push the dome (coupon 12) on along its axis, the collars up its slots; washer and M2 x 4 button head down the counterbore with a 1.3 key until the washer lands on the PCTG face. No glue. | dome (coupon 12), M2 x 4 button (ISO 7380), M2 washer 8 x 0.6, M2 brass insert 3.0, 3.0 x 1.5 tubes | PCTG | 30.7 x 26.5 x 19.2 | 3.7 | PASS | no |
| 12 | `12_bumper_dome.stl` | Bumper dome R 18, 60 deg (as node T0) | Prints crown up on its foot with no supports; slides onto coupon 11 along its axis. | bumper node (coupon 11) | foaming TPU | 29.6 x 29.6 x 13.9 | 5.7 (2.7 printed) | PASS | yes |

Confirmed = every bought-part number the coupon depends on is measured (P) or from the maker's datasheet (spec). Every number with its source is in `coupons.json` (`dims`).

## Print order

00 first (its answer sets the bores of every other print), then the rest fastest first.

| Order | # | Coupon | Material | Time min (E) | Down on the bed |
|---|---|---|---|---|---|
| 1 | 00 | Socket clearance bars (print first) | PCTG | 241 | fresh piece (8670 mm2 face) |
| 2 | 08 | Rear joint: core tongue (CQ side) | PCTG | 12 | differs from the full part's own pick (209 mm2 face) |
| 3 | 10 | LED clip (whole part) | PCTG | 12 | as the full part prints (83 mm2 face) |
| 4 | 06 | 12 V step-down pocket (core) | PCTG | 13 | differs from the full part's own pick (213 mm2 face) |
| 5 | 12 | Bumper dome R 18, 60 deg (as node T0) | foaming TPU | 16 | as the full part prints (68 mm2 face) |
| 6 | 07 | Rear joint: strut tongue (rear foot, CQ side) | PCTG | 18 | differs from the full part's own pick (255 mm2 face) |
| 7 | 01 | Motor pad (pod 1) | PCTG-CF | 19 | as the full part prints (406 mm2 face) |
| 8 | 11 | Bumper node T0 (whole part) | PCTG | 19 | differs from the full part's own pick (33 mm2 face) |
| 9 | 03 | Flow sensor drawer (core) | PCTG | 20 | differs from the full part's own pick (172 mm2 face) |
| 10 | 04 | Strap tray front end and XT60W pocket (core) | PCTG | 73 | differs from the full part's own pick (453 mm2 face) |
| 11 | 05 | Core rear: UBEC tray, switch and XR2 (core) | PCTG | 76 | as the full part prints (634 mm2 face) |
| 12 | 09 | Head: frame (saddle) + camera cradle, round the DORHEA SG90 and the Arducam | PCTG | 88 | frame: as the full part prints (72 mm2 face); cradle: as the full part prints (185 mm2 face) |
| 13 | 02 | Body stack: Radxa and FC (core) | PCTG | 114 | as the full part prints (2790 mm2 face) |

Pairs to print together: 07 + 08 (the rear joint), 11 + 12 (a bumper). PCTG-CF (01) needs the hardened nozzle; the dome (12) is foaming TPU printed unfoamed (about 190 C).

## The bumper study's own coupons (kept)

Made by duet/bumpers/finalize.py (`duet/bumpers/coupons/`, its README has the print and fit notes); the build's own node and dome are coupons 11 and 12.

| File | Solid check |
|---|---|
| `duet/bumpers/coupons/scout_b0_bumper_tpu.stl` | PASS |
| `duet/bumpers/coupons/scout_b0_node_pctg.stl` | PASS |
| `duet/bumpers/coupons/scout_b1_bumper_tpu.stl` | PASS |
| `duet/bumpers/coupons/scout_b1_node_pctg.stl` | PASS |
| `duet/bumpers/coupons/scout_t0_bumper_tpu.stl` | PASS |
| `duet/bumpers/coupons/scout_t0_node_pctg.stl` | PASS |

## Measure these (not published, or not measured)

Each row is a bought-part number a coupon depends on that nobody has measured and no maker publishes (tag E). Measure the part, then the coupon tells you whether the mount is right.

| Part | Dimension | Value we used (mm) | Why it is unconfirmed | Coupons |
|---|---|---|---|---|
| EMAX ECO II 2004 | thread depth in the motor base (M2 x 6 through 2.5 of pad and 0.5 of washer leaves 3.0) | 3 | not published (maker check): measure the base's threads (E) | 01 |
| EMAX ECO II 2004 | boss or clip under the base (the pad's shaft relief O6.0) | 6 | not published: measure (E) | 01 |
| M2 washer 6 x 0.5 | outside diameter (recess O6.6) | 6 | duet/scout/mounts.py HW (head d, head h: ISO 4762 / 7380 / 7089 nominal, E for the bag screws); not bought yet (E) | 01 |
| Heatsink 5519A | plate 55 x 19 x 2 and its pad (top 4.66 over the PCB as drawn) | 4.66 | retailer listing (maker check: 5519A); thickness with the pad not published: measure (E) | 02 |
| MicoAir743 AIO | grommets (none drawn: their height is not published) | none drawn | nox/dimensions.md M (mounting interfaces of bought parts) Q1 (E) | 02 |
| M2.5 x 6 pan head | head O4.5 x 1.6 | 4.5 | duet/scout/mounts.py HW (head d, head h: ISO 4762 / 7380 / 7089 nominal, E for the bag screws) (E) | 02 |
| MicoAir MTF-02P | SH1.0-4P plug on the rear short edge, 1.0 overhang | 1 | repo reading of the maker drawing (an image): measure (E) | 03 |
| hook-and-loop strap | width | 20 | design.py STRAP; to buy, no listing picked yet (E) | 04 |
| hook-and-loop strap | thickness (the channel's depth over the bar) | 1.5 | design.py STRAP; not measured (E) | 04 |
| XT60W-M (drone side) | housing (taken as the -F's 20.2 x 15.5 x 8.1) | 20.2 | not published (maker check): measure (E) | 04 |
| UBEC 5 V | 48 x 22 x 7, 14 g | 48 | ZTW UBEC 8A G2 48 x 22 x 7, 14 g (MotionRC listing, E); leads out of its short ends (to confirm); the parts list's on-hand UBEC is not named: measure (E) | 05 |
| light switch | body 4 x 8 x 4.5 | 4 | not named (E) | 05 |
| 12 V step-down | 17 x 11 x 4 (Mini-360 class) | 17 | not bought: E | 06 |
| DORHEA SG90 (B0DFKPVRC2) | body 22.8 x 12.5, ears 27.7 apart (pilots slotted +-0.5) | 27.7 | Spark's head library (noxen parts/scout_v5_head_lib.py): the DORHEA SG90 listing (Amazon B0DFKPVRC2) and the typical drawing (E) | 09 |
| DORHEA SG90 | ear tabs at 6.0 .. 8.5 under the output face | 8.5 | Spark's head library (noxen parts/scout_v5_head_lib.py): the DORHEA SG90 listing (Amazon B0DFKPVRC2) and the typical drawing (E) | 09 |
| SG90 horn (single arm) | hub O7, arm 6.6 x 1.5 to r 16, 4.2 off the output face | 16 | Spark's head library (noxen parts/scout_v5_head_lib.py): the DORHEA SG90 listing (Amazon B0DFKPVRC2) and the typical drawing (E) | 09 |
| Arducam B030401 (metal case) | case 36 x 36 x 19.5 (the rails 0.6 a side) | 36 | not published (maker check): measure (E) | 09 |
| Arducam B030401 (metal case) | the case's two side screws (rail slots at 5..12 from its back) | none drawn | not published: measure (E) | 09 |
| M1.6 x 6 self-tapping | the horn's screws (bag) | 1.6 | the SG90's bag (E) | 09 |
| usmile LED head light | O11 x 26, 5 g | 11 | maker check, research 54e36d3e (3 Dec) (usmile listing) (E) | 10 |
| M2 brass heat-set insert | 3.0 long, in a 3.2 x 4.0 pilot | 3 | duet/bumpers/STUDY.md (E) | 11 |
| M2 washer 8 x 0.6 | outside diameter | 8 | duet/bumpers/STUDY.md (E) | 11 |

## Hardware

From the build's own screw list (the assembly's `hardware`: 25.89 g counted outside the bumpers) and the bumpers; status from nox/parts-list.md and Spark's messages.

| Item | Qty | Status | Note |
|---|---|---|---|
| M2 x 6 SHCS | 16 | CHECK on hand | nox/parts-list.md 'M2 / M3 screws ... on hand' (length not recorded); the motors' own bag may hold M2 x 6 |
| M2 x 6 washer 6 x 0.5 | 16 | to buy | not in the parts list |
| M2.5 x 6 pan head | 4 | CHECK on hand | nox/parts-list.md row 'M2.5 x 6 ... on hand / CHECK' |
| M3 x 10 SHCS | 4 | on hand | nox/parts-list.md 'M3 screws ... on hand' |
| M3 x 8 SHCS | 4 | on hand | the FC kit's |
| SG90 ear self-tapper (bag) | 2 | on hand | the DORHEA SG90's bag (Spark bought it) |
| SG90 horn screw (bag) | 1 | on hand | the SG90's bag |
| M1.6 x 6 self-tapping | 2 | on hand | the SG90's bag (the horn screws) |
| M3 x 6 SHCS | 1 | on hand | nox/parts-list.md 'M3 screws ... on hand' (length CHECK) |
| M2 x 4 camera side screw | 2 | CHECK | the Arducam case's own screws (not published) |
| M3 heat-set insert | 8 | on hand | nox/parts-list.md (Ruthex M3, on hand) |
| 2.5 mm zip tie | 14 | CHECK on hand | nox/parts-list.md '2.5 mm cable ties ... to buy (CHECK on hand)' |
| M2 x 4 button (ISO 7380) | 12 | to buy | duet/bumpers/STUDY.md: 12 on the Scout |
| M2 washer 8 x 0.6 | 12 | to buy | duet/bumpers/STUDY.md |
| M2 brass insert 3.0 | 12 | to buy | duet/bumpers/STUDY.md (only M3 / M5 inserts on hand) |
| J-B Weld Original (rods in sockets, the XT60W in its pocket) | 1 | CHECK | not in the parts list |
| 20 mm hook-and-loop strap, 450 (E) | 2 | to buy | nox/parts-list.md |
| 1 mm anti-slip strip | 1 | to buy | E |
| double-sided foam tape, a 40 x 20 strip | 1 | CHECK | the UBEC in its tray (E); not in the parts list |
| DORHEA SG90 (Amazon B0DFKPVRC2, 2 pack) | 1 | on hand | Spark 3 Dec: the one he bought (his v5 note and the parts list name a Miuzei B0FGQ432JP: CHECK) |
| Arducam 12MP USB B030401, metal case | 1 | on hand | Spark 3 Dec |
| usmile 12 V 1.5 W LED O11 x 26 | 4 | CHECK | the lights Spark named; not in the parts list |
| 12 V step-down, Mini-360 class | 1 | to buy | only if the FC has no 12 V pad |
| light switch (not named) | 1 | to buy | 4 x 8 x 4.5 body (E) |
| Heatsink 5519A | 1 | CHECK | retailer listing |
| XT60W-M (drone side) | 1 | CHECK | not in the parts list |
| carbon tube 3.0 x 1.5 x 300 pultruded | the cut list (duet/results/scout_cutlist.md) | CHECK | Spark 3 Dec: resized to 3 mm |
| carbon tube 6 x 4 | the cut list | to buy | nox/parts-list.md |

## Found while making these

- Motor screws: all of the 16 M2 holes have the head and washer's room and a straight 4 x 60 key path from below (duet/results/scout_screws.json); coupon 01 shows pod 1's.
- Head: the cradle, camera and horn turned through the nod -20 to +45 (+ up, as Spark's v5) overlap the frame and the SG90 by 0 mm3 at worst (0: they clear).
- Pack: dimensions.md A gives 70 x 32 x 33 (P); the Zeee listing 70 x 35.5 x 36.5. The guides stand 37.5 apart, so both fit; coupon 04 shows the side play.

## Not made

- **Radxa microSD and USB-C:** reached from the -y side over the rail (coupon 02 shows it); no coupon of their own.
- **Leads and ties:** the LEDs', the camera's USB, the SG90's and the UBEC's leads run along rods and the boom on 2.5 mm zip ties (E): nothing printed to test.

## Layout notes (no picture)

- **00 Socket clearance bars (print first):** built fresh: four rows of 7 bores, 3 mm, lying 3.10 .. 3.40, 9.5 deep; 3 mm, standing 3.10 .. 3.40, 9.5 deep; 6 mm, standing 6.10 .. 6.40, 18.5 deep; 6 mm, lying 6.10 .. 6.40, 18.5 deep. front to back: 3 mm lying (mouths at the front edge), 3 mm standing, 6 mm standing, 6 mm lying (mouths at the back edge); left to right 1 to 7 dots.
- **01 Motor pad (pod 1):** the pad with its holes, recesses and shaft relief, everything of the pod inside the pad's rim down to the hub's bottom (down to the hub's bottom, the other sockets trimmed at the pad's rim), and the steepest of the pod's 4 arm sockets (P0-B0).
- **02 Body stack: Radxa and FC (core):** the core over the Radxa's length and a little more, rail to rail, from the floor to the FC's post tops (x -45.5 to 32, on a 2.0 base under the floor).
- **03 Flow sensor drawer (core):** the drawer, its stop and the floor and front plate it hangs from (cut at the front plate's outer 2.0 and 2 over the floor's underside).
- **04 Strap tray front end and XT60W pocket (core):** the core's underside from behind the front ceiling bar to past the XT60W pocket: the guides, the bar, the ribs and the channel, the pocket and its gussets, the floor over them and the side walls' foot (cut 8 mm over the floor's underside).
- **05 Core rear: UBEC tray, switch and XR2 (core):** the rear plate and the tray, pocket and sleeve on it (2.5 round the three pockets).
- **06 12 V step-down pocket (core):** the pocket and the front plate's skin under it (the front plate's outer 2).
- **07 Rear joint: strut tongue (rear foot, CQ side):** the strut's tongue and its taper and the bar behind it (12 of the strut behind the lap).
- **08 Rear joint: core tongue (CQ side):** the core's tongue from the lap's start to short of the lug (the tongue to 11 short of CQ).
- **09 Head: frame (saddle) + camera cradle, round the DORHEA SG90 and the Arducam:** the whole frame and the whole cradle (both are all mounting feature).
- **10 LED clip (whole part):** the whole part.
- **11 Bumper node T0 (whole part):** the whole part.
- **12 Bumper dome R 18, 60 deg (as node T0):** the print file itself (dome_t0.stl, used by 2 nodes: T0, T6). foaming TPU printed unfoamed (about 190 C), gyroid 25 %: 2.74 g with its screw, washer and insert (the bumper model).
