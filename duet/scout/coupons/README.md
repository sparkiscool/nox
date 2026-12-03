# Duet Scout fit-test coupons

Small prints that check each bought part, tube and dome fits its drawn mount before the full parts are printed (Spark, 3 Dec). Built by `python3 -m duet.scout.coupons` from the current build (design.py, the assembly and its meshes): rerun it after the cage changes and every coupon follows. Most are cut straight out of the part's own print file, so they are exactly the drawn geometry. Every file reads PASS on `python3 nox/solid_check.py` as written. Masses are mesh volume x the material's density (duet/lib/materials.py); print times are E (duet/tests/printability.py's rate).

## Not confirmed: measure these

Each row is a bought-part number a coupon depends on that nobody has measured and no maker datasheet gives (tag E). Measure the part, then the coupon tells you whether the mount is right.

| Part | Dimension | Value we used (mm) | Why it is unconfirmed | Coupons |
|---|---|---|---|---|
| EMAX ECO II 2004 | thread depth in the motor base (M2 x 5 through the pad leaves this much) | 2.5 | design.py pod note ('M2 x 5'); no maker number in the repo (E) | 01 |
| EMAX ECO II 2004 | boss or clip under the base (the pad's shaft relief, diameter; 3.0 deep) | 7.2 | design.py pod shaft relief; no maker drawing in the repo (E) | 01 |
| EMAX ECO II 2004 | bell diameter (the pad stays inside it) | 24.6 | design.py MOTOR_R; nox/dimensions.md M (mounting interfaces of bought parts, 22 Oct research) Q6 open (listings give 24.7 x 19.2 without saying which is the diameter) (E) | 01 |
| M2 screw | head room under the pad (probe diameter; 2.2 deep) | 4 | a probe, not a screw: measure your M2 heads (E) | 01 |
| MicoAir743 AIO | grommet height under the board (the build sets the board straight on the posts) | 0 | nox/dimensions.md M (mounting interfaces of bought parts, 22 Oct research) Q1 open: grommet size not published (E) | 02 |
| MicoAir743 AIO | tallest part on the board's underside (room over the grid bars) | 0.2 | not in the repo (design.py: grid top 0.2 under the post tops) (E) | 02 |
| MicoAir MTF-02P | plug position and side (a plug on the board's back would stop it taping flat) | none drawn | not in the repo (E) | 03 |
| Arducam 12MP USB (metal case) | case width (the arms are 37.20 apart) | 36 | duet/baseline/scout_v5.assembly.json camera row ('36 square, 18 deep (E)'); design.py CAM (E) | 04 |
| Arducam 12MP USB (metal case) | case height | 36 | duet/baseline/scout_v5.assembly.json camera row ('36 square, 18 deep (E)'); design.py CAM (E) | 04 |
| Arducam 12MP USB (metal case) | case depth (v5 said 18) | 19.5 | duet/baseline/scout_v5.assembly.json camera row ('36 square, 18 deep (E)'); design.py CAM (E) | 04 |
| Arducam 12MP USB (metal case) | case screw holes (the cradle has none: the case is not fixed) | none drawn | not in the repo (E) | 04 |
| SG90 servo | horn and its screw on the cradle's left arm (not drawn) | none drawn | design.py tilt servo envelope; the SG90 datasheet is linked in duet/research/propulsion_and_parts.md ref 39, its numbers are not in the repo (E) | 04 |
| SG90 servo | body as placed, along x (the build's envelope is 18.0 x 22.8 x 34.5) | 18 | design.py tilt servo envelope; the SG90 datasheet is linked in duet/research/propulsion_and_parts.md ref 39, its numbers are not in the repo (E) | 05 |
| SG90 servo | output shaft on the tilt axis (height over the saddle) | 22 | design.py tilt servo envelope; the SG90 datasheet is linked in duet/research/propulsion_and_parts.md ref 39, its numbers are not in the repo (E) | 05 |
| SG90 servo | ear screws (the saddle is flat, none drawn) | none drawn | design.py tilt servo envelope; the SG90 datasheet is linked in duet/research/propulsion_and_parts.md ref 39, its numbers are not in the repo (E) | 05 |
| 4S 1500 pack | height (top plate to sole) | 32 | nox/dimensions.md A (bought hardware, Scout) gives 70 x 32 x 33 (P) without saying which side is the height; the build takes it 32 tall (E) | 06, 10 |
| 4S 1500 pack | width (between the end wall's sides) | 33 | nox/dimensions.md A (bought hardware, Scout) (as above; the build takes it 33 wide) (E) | 06, 10 |
| XT60 (pack lead) | body height from the plate to the face | 16 | design.py SWAP plug; no maker number in the repo (E) | 10 |
| XT60 (pack lead) | solder cups and lead exit under the plug (the plate's lead cut) | none drawn | design.py; not in the repo (E) | 10 |
| XT60E1-M | flange screw size (holes drawn 2.2) | 2 | nox/dimensions.md M (mounting interfaces of bought parts, 22 Oct research) Q19 open: screw size not in the Amass sheet (E) | 11 |
| XT60E1-M | body behind the flange (cutout drawn 8.7 x 16.1) | 15.5 | nox/dimensions.md M (mounting interfaces of bought parts, 22 Oct research) Q19 open: panel cutout not in the Amass sheet (E) | 11 |
| XT60 pair | engaged depth when the barbs click | 6 | design.py SWAP engaged; not in the repo (E) | 11 |

## Coupons

| # | File | Coupon | What it checks | Mates with | Material | Size mm | g | Solid check | Confirmed |
|---|---|---|---|---|---|---|---|---|---|
| 01 | `01_motor_pad.stl` | Motor pad (pod 1) | An ECO II 2004 bolts flat on the pad with four M2 screws (12 x 12), the shaft end clears the relief, every screw head has room under the pad, and a 3.175 tube slides into the arm socket for the epoxy fit in PCTG-CF. | EMAX ECO II 2004 motor, 4 x M2 screws, 3.175 x 1.83 carbon tube | PCTG-CF | 23.9 x 23.9 x 19.1 | 3.7 | PASS | no |
| 02 | `02_fc_mount.stl` | FC mount (core deck) | The MicoAir743 sits on the four posts at its 25.5 x 25.5 holes with M3 screws through them, at the drawn height, with nothing else of the deck touching its underside. | MicoAir743 AIO flight controller, 4 x M3 screws (and grommets, if used) | PCTG | 40.5 x 36.0 x 4.0 | 4.2 | PASS | no |
| 03 | `03_flow_shelf.stl` | Flow sensor shelf (core) | The MTF-02P board tapes flat under the shelf with its whole back on it, windows facing down, and its plug can still be reached and pulled with the board taped on. | MicoAir MTF-02P flow sensor (tape) | PCTG | 33.5 x 19.0 x 5.5 | 1.7 | PASS | no |
| 04 | `04_camera_cradle.stl` | Camera cradle (whole part) | The Arducam's metal case drops between the arms (0.6 a side) against the back plate, and an M2 pin through the right arm turns it in the head frame's cheek. | Arducam 12MP USB camera (metal case), M2 pivot pin, SG90 horn (not drawn) | PCTG | 24.0 x 24.0 x 41.2 | 3.5 | PASS | no |
| 05 | `05_head_frame.stl` | Head frame (whole part) | The SG90 sits on the saddle with its shaft on the cradle's pivot line, the M2 pin fits the cheek, and the 6 x 4 boom and the two 3.175 truss tubes slide into their sockets for the epoxy fit. | SG90 servo, M2 pivot pin, 6 x 4 carbon tube (boom), 3.175 x 1.83 carbon tube (truss rods), camera cradle (coupon 04) | PCTG | 40.8 x 38.5 x 32.0 | 8.3 | PASS | no |
| 06 | `06_cartridge_front_latch.stl` | Cartridge front end: snap arm | The snap arm's barb rides over the core's front keeper (coupon 07) and clicks, holds when pulled, and lets go when the thumb tab is pushed in; the pack's end slides in between the top plate and the sole. | core front keeper (coupon 07), 4S 1500 pack end | PCTG | 37.0 x 18.9 x 40.5 | 5.2 | PASS | no |
| 07 | `07_core_front_keeper.stl` | Core front keeper | The keeper bar is where the front snap arm (coupon 06) catches: the barb clicks over it and its catch face sits flat on top. | cartridge front end (coupon 06) | PCTG | 36.0 x 7.0 x 16.5 | 2.2 | PASS | yes |
| 08 | `08_cartridge_cone_hub.stl` | Cartridge cone hub plate | The female cone hub drops onto the core's cone (coupon 09) and centres, and the top plate's edges slide between the guide fins (0.2 a side) past their lead-ins. | core cone and fins (coupon 09) | PCTG | 38.5 x 37.0 x 4.5 | 4.2 | PASS | yes |
| 09 | `09_core_cone_fins.stl` | Core cone and guide fins | The male cone under the floor seats in the cartridge's hub (coupon 08) and the front guide fins take the top plate in. | cartridge cone hub plate (coupon 08) | PCTG | 41.4 x 16.0 x 38.5 | 6.5 | PASS | yes |
| 10 | `10_cartridge_rear_latch_xt60.stl` | Cartridge rear end: snap arm and XT60 pocket | The pack's XT60 clamps upright in the pocket, its leads pass down through the plate, and with the rear snap arm clicked onto the holder's keeper (coupon 11) the two XT60s are pushed fully together. | pack XT60 (female), core rear holder (coupon 11), 4S 1500 pack end | PCTG | 37.0 x 24.2 x 46.0 | 7.0 | PASS | no |
| 11 | `11_core_rear_holder_xt60e1.stl` | Core rear holder: XT60E1-M and rear keeper | The panel XT60E1-M screws up under the holder plate on its two bosses with its body through the cutout, and the rear keeper catches the cartridge's rear snap arm (coupon 10) with the plugs mated. | XT60E1-M panel plug and its 2 screws, cartridge rear end (coupon 10) | PCTG | 35.0 x 30.5 x 29.3 | 9.1 | PASS | no |
| 12 | `12_rod_sockets.stl` | Rod socket block | Each carbon tube slides into its socket with room for epoxy, in a bore printed standing up and one printed lying down (the two ways the cage nodes print them), at the depth and wall the build uses. | 3.175 x 1.83 carbon tube, 6 x 4 carbon tube | PCTG | 35.4 x 33.2 x 20.0 | 8.5 | PASS | yes |
| 13 | `13_dome_seat.stl` | Dome seat (node T0) | The crush dome's pocket (coupon 14) sits down on the cone boss with its foot flat on the ring, for a dry fit and then the 770 primer and 401 CA bond (this seat's half-angle 60 deg is used by 8 of the 17 domes). | crush dome (coupon 14) | PCTG | 16.1 x 16.1 x 9.8 | 1.0 | PASS | yes |
| 14 | `14_dome.stl` | Crush dome R 20, 60 deg (as node T0) | The dome prints crown up on its foot ring with no supports, and its pocket seats on the cone boss of coupon 13. | dome seat (coupon 13) | foaming TPU | 32.4 x 32.4 x 16.5 | 8.9 (2.7 printed) | PASS | yes |

Confirmed = every bought-part number the coupon depends on is measured (P) or from the maker's datasheet (spec); printed-to-printed coupons depend on none. Every number with its source is in `coupons.json` (`dims`).

## Print order (fastest first)

| Order | # | Coupon | Material | Time min (E) | Down on the bed |
|---|---|---|---|---|---|
| 1 | 13 | Dome seat (node T0) | PCTG | 10 | differs from the full part's own pick (108 mm2 face) |
| 2 | 03 | Flow sensor shelf (core) | PCTG | 12 | differs from the full part's own pick (503 mm2 face) |
| 3 | 07 | Core front keeper | PCTG | 14 | differs from the full part's own pick (187 mm2 face) |
| 4 | 14 | Crush dome R 20, 60 deg (as node T0) | foaming TPU | 16 | as the full part prints (89 mm2 face) |
| 5 | 01 | Motor pad (pod 1) | PCTG-CF | 19 | as the full part prints (394 mm2 face) |
| 6 | 08 | Cartridge cone hub plate | PCTG | 20 | as the full part prints (1079 mm2 face) |
| 7 | 02 | FC mount (core deck) | PCTG | 20 | differs from the full part's own pick (1076 mm2 face) |
| 8 | 04 | Camera cradle (whole part) | PCTG | 24 | as the full part prints (232 mm2 face) |
| 9 | 09 | Core cone and guide fins | PCTG | 30 | as the full part prints (157 mm2 face) |
| 10 | 06 | Cartridge front end: snap arm | PCTG | 31 | as the full part prints (411 mm2 face) |
| 11 | 12 | Rod socket block | PCTG | 36 | fresh piece (940 mm2 face) |
| 12 | 05 | Head frame (whole part) | PCTG | 38 | as the full part prints (490 mm2 face) |
| 13 | 10 | Cartridge rear end: snap arm and XT60 pocket | PCTG | 40 | as the full part prints (429 mm2 face) |
| 14 | 11 | Core rear holder: XT60E1-M and rear keeper | PCTG | 43 | differs from the full part's own pick (614 mm2 face) |

Pairs to print together: 06 + 07 (front latch), 08 + 09 (cone and fins), 10 + 11 (rear latch and XT60s), 13 + 14 (dome). PCTG-CF (01) needs the hardened nozzle; the dome (14) is foaming TPU printed unfoamed (about 190 C). Each pair checks its own fit; where the real core sets a datum the coupon lacks (the cone sets the latch's fore-aft position), the row says so in `coupons.json` (`cut`).

## Found while making these

- Motor pads: arm socket collars sit under some of the M2 holes, so a screw head has no room there (share of a 4.0 x 2.2 probe under each hole that is solid: motor pod 1 [22.9, 0.0, 0.2, 4.8]; motor pod 2 [4.8, 3.8, 0.0, 22.9]). Coupon 01 shows it.
- FC mount: the four M3 holes go through the posts and the deck, and the Radxa sits 0.3 mm under the deck below 4 of them: no room for a nut or a screw head under the deck. Coupon 02 shows the posts; the fastening needs a decision (self-tapping into a smaller bore, or inserts).
- XR2 receiver: the build's envelope is 14.0 x 4.4 x 3.0 against the maker's 16 x 12 x 6 (dimensions.md M).
- Camera: the cradle holds the case between two arms 0.6 clear a side with no screws or clamp, and the SG90's horn is not drawn on the left arm; the servo sits on a flat saddle with no ear screws (coupons 04 and 05).
- Flow sensor: the build's MTF-02P envelope is 21.0 x 16.0 x 6.5, neither the measured board (22 x 16, 8 tall, dimensions.md A, P) nor the spec (21.6 x 16 x 6.5, M). The shelf runs 29 past the core, so a 22 board still fits under it, but if it is 8 tall it hangs 1.5 lower than the build has it, which the build's view and ground clearance do not see.
- Pack: dimensions.md A gives the 4S 1500 as 70 x 32 x 33 (P) but not which side is the height; the cartridge takes it 33 wide and 32 tall. Coupons 06 and 10 take the pack's end: check it slides in.

## Not made

- **Radxa Zero 3W:** nothing holds it: no standoffs, holes or clip are drawn (it floats in the core's bay, 0.3 under the deck); its own 4 x M2.5 holes on 57.85 x 22.85 (dimensions.md M, spec) are unused.
- **5 V UBEC:** taped to the core's floor (design.py), no drawn seat; its body size is open (dimensions.md M Q4, makers 43-50 x 17-25 x 7-10).
- **XR2 receiver:** no drawn seat (tape or heat-shrink); the build's envelope is smaller than the maker's 16 x 12 x 6 (dimensions.md M, spec) (14.0 x 4.4 x 3.0).
- **SG90 horn and ears:** not drawn: the cradle's left arm has no horn screw or pocket and the saddle has no ear screws (coupons 04 and 05 show the gap).
- **Light strips and switch:** no drawn clip or seat (clipped on the rods, design.py).

## Layout notes (no picture)

- **01 Motor pad (pod 1):** the pad with its holes and shaft relief, what sits under it where the screw heads go (down to the hub's bottom, the other sockets trimmed at the pad's rim), and the steepest of the pod's 4 arm sockets.
- **02 FC mount (core deck):** the core's deck under the FC's 36 x 36 footprint (its rear bar whole), the grid bars and the four posts.
- **03 Flow sensor shelf (core):** the shelf and its root block into the core's floor, cut flat at the shelf's underside (the keel tie node below is left off).
- **04 Camera cradle (whole part):** the whole part (it is all mounting feature).
- **05 Head frame (whole part):** the whole part (it is all mounting feature).
- **06 Cartridge front end: snap arm:** the front end wall, its snap arm, barb and thumb tab, and 7.5 mm of the top plate and the sole.
- **07 Core front keeper:** the front keeper bar, its two posts, and the rails and floor they hang from.
- **08 Cartridge cone hub plate:** the top plate from the hub to past the front guide fins, with the hub.
- **09 Core cone and guide fins:** the core's floor, rails and seat bar round the cone, the cone, and the front pair of guide fins.
- **10 Cartridge rear end: snap arm and XT60 pocket:** the rear end wall, its snap arm, barb and tab, the XT60 pocket, and the top plate and sole under it.
- **11 Core rear holder: XT60E1-M and rear keeper:** the rear holder (plate, bosses, webs), the rear keeper on its posts, and the core's rear plate they hang from.
- **12 Rod socket block:** built fresh from the build's socket sections (no one part has every kind, and a cut socket would not stand). front row standing, back row lying, open ends at the back edge; left to right: c_cage (bore 3.38, depth 9.5, wall 2), c_struct (bore 3.38, depth 10.6, wall 2), tube64 (bore 6.20, depth 18, wall 3.1).
- **13 Dome seat (node T0):** node T0's seat: the ring (r 8.06) and the cone boss whole, and the root under them (cut 1.5 mm under the ring inside r 6.36).
- **14 Crush dome R 20, 60 deg (as node T0):** the print file itself (tpu_dome_R20_0_60deg_20pct.stl, used by 4 nodes: T0, T2, T4, T6). 20 % gyroid, 1 wall, foaming TPU printed unfoamed (about 190 C): 2.73 g as printed (the design's dome model).
