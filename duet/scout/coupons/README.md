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
| 4S 1500 pack | width (between the guides) | 32 | nox/dimensions.md A (bought hardware, Scout) gives 70 x 32 x 33 (P) without saying which side is the height; the Zeee listing (Amazon B07Y68JX7H, 70 x 35.5 x 36.5 L x W x H) puts the taller side as the height, so the build takes it 32 wide, and the guides stand 37.5 apart (the listing's 35.5 + 1 a side) (E) | 06 |
| 4S 1500 pack | height (strip to the strap under it) | 33 | nox/dimensions.md A (bought hardware, Scout) (as above; the build takes it 33 tall; a taller pack takes more strap) (E) | 06 |
| hook-and-loop strap | width | 20 | design.py STRAP; parts list: to buy, no listing picked yet (E) | 06 |
| hook-and-loop strap | thickness (the channel's depth over the bar) | 1.5 | design.py STRAP; not measured (E) | 06 |
| XT60E1-M | flange screw size (holes drawn 2.2) | 2 | nox/dimensions.md M (mounting interfaces of bought parts, 22 Oct research) Q19 open: screw size not in the Amass sheet (E) | 06 |
| XT60E1-M | body behind the flange (cutout drawn 8.7 x 16.1) | 15.5 | nox/dimensions.md M (mounting interfaces of bought parts, 22 Oct research) Q19 open: panel cutout not in the Amass sheet (E) | 06 |

## Coupons

| # | File | Coupon | What it checks | Mates with | Material | Size mm | g | Solid check | Confirmed |
|---|---|---|---|---|---|---|---|---|---|
| 01 | `01_motor_pad.stl` | Motor pad (pod 1) | An ECO II 2004 bolts flat on the pad with four M2 screws (12 x 12), the shaft end clears the relief, every screw head has room under the pad, and a 3.175 tube slides into the arm socket for the epoxy fit in PCTG-CF. | EMAX ECO II 2004 motor, 4 x M2 screws, 3.175 x 1.83 carbon tube | PCTG-CF | 24.1 x 24.0 x 17.6 | 3.8 | PASS | no |
| 02 | `02_fc_mount.stl` | FC mount (core deck) | The MicoAir743 sits on the four posts at its 25.5 x 25.5 holes with M3 screws through them, at the drawn height, with nothing else of the deck touching its underside. | MicoAir743 AIO flight controller, 4 x M3 screws (and grommets, if used) | PCTG | 40.5 x 36.0 x 4.0 | 4.2 | PASS | no |
| 03 | `03_flow_shelf.stl` | Flow sensor shelf (core) | The MTF-02P board tapes flat under the shelf with its whole back on it, windows facing down, and its plug can still be reached and pulled with the board taped on. | MicoAir MTF-02P flow sensor (tape) | PCTG | 33.5 x 19.0 x 5.5 | 1.7 | PASS | no |
| 04 | `04_camera_cradle.stl` | Camera cradle (whole part) | The Arducam's metal case drops between the arms (0.6 a side) against the back plate, and an M2 pin through the right arm turns it in the head frame's cheek. | Arducam 12MP USB camera (metal case), M2 pivot pin, SG90 horn (not drawn) | PCTG | 24.0 x 24.0 x 41.2 | 3.5 | PASS | no |
| 05 | `05_head_frame.stl` | Head frame (whole part) | The SG90 sits on the saddle with its shaft on the cradle's pivot line, the M2 pin fits the cheek, and the 6 x 4 boom and the two 3.175 truss tubes slide into their sockets for the epoxy fit. | SG90 servo, M2 pivot pin, 6 x 4 carbon tube (boom), 3.175 x 1.83 carbon tube (truss rods), camera cradle (coupon 04) | PCTG | 40.8 x 38.5 x 32.0 | 8.3 | PASS | no |
| 06 | `06_strap_tray_xt60.stl` | Strap tray front end and XT60 panel plate | The pack's front end slides up between the two front corner guides (2.75 clear a side for the measured 32 wide pack, 1.0 for the listing's 35.5) onto the ceiling bar with the 1 mm anti-slip strip on it; the 20 mm strap threads through the channel between the ribs (24 wide) over the bar; the XT60E1-M screws up under the panel plate with its body through the cutout, and the pack's XT60 plugs into it from below. | 4S 1500 pack end, 20 mm hook-and-loop strap, 1 mm anti-slip strip, XT60E1-M panel plug and its 2 screws, the pack's XT60 | PCTG | 44.3 x 42.0 x 22.0 | 8.7 | PASS | no |
| 07 | `07_rod_sockets.stl` | Rod socket block | Each carbon tube slides into its socket with room for epoxy, in a bore printed standing up and one printed lying down (the two ways the cage nodes print them), at the depth and wall the build uses. | 3.175 x 1.83 carbon tube, 6 x 4 carbon tube | PCTG | 35.4 x 33.2 x 20.0 | 8.5 | PASS | yes |
| 08 | `08_dome_seat.stl` | Dome seat (node T0) | The crush dome's pocket (coupon 09) sits down on the cone boss with its foot flat on the ring, for a dry fit and then the 770 primer and 401 CA bond (this seat's half-angle 60 deg is used by 8 of the 13 domes). | crush dome (coupon 09) | PCTG | 16.1 x 16.1 x 10.3 | 1.2 | PASS | yes |
| 09 | `09_dome.stl` | Crush dome R 20, 60 deg (as node T0) | The dome prints crown up on its foot ring with no supports, and its pocket seats on the cone boss of coupon 08. | dome seat (coupon 08) | foaming TPU | 32.4 x 32.4 x 16.5 | 8.7 (2.7 printed) | PASS | yes |

Confirmed = every bought-part number the coupon depends on is measured (P) or from the maker's datasheet (spec); printed-to-printed coupons depend on none. Every number with its source is in `coupons.json` (`dims`).

## Print order (fastest first)

| Order | # | Coupon | Material | Time min (E) | Down on the bed |
|---|---|---|---|---|---|
| 1 | 08 | Dome seat (node T0) | PCTG | 10 | differs from the full part's own pick (117 mm2 face) |
| 2 | 03 | Flow sensor shelf (core) | PCTG | 12 | as the full part prints (496 mm2 face) |
| 3 | 09 | Crush dome R 20, 60 deg (as node T0) | foaming TPU | 15 | as the full part prints (54 mm2 face) |
| 4 | 01 | Motor pad (pod 1) | PCTG-CF | 20 | as the full part prints (394 mm2 face) |
| 5 | 02 | FC mount (core deck) | PCTG | 20 | as the full part prints (1076 mm2 face) |
| 6 | 04 | Camera cradle (whole part) | PCTG | 24 | as the full part prints (232 mm2 face) |
| 7 | 07 | Rod socket block | PCTG | 36 | fresh piece (940 mm2 face) |
| 8 | 05 | Head frame (whole part) | PCTG | 38 | as the full part prints (490 mm2 face) |
| 9 | 06 | Strap tray front end and XT60 panel plate | PCTG | 38 | differs from the full part's own pick (568 mm2 face) |

Pairs to print together: 08 + 09 (dome). PCTG-CF (01) needs the hardened nozzle; the dome (09) is foaming TPU printed unfoamed (about 190 C). Each pair checks its own fit; where the real core sets a datum the coupon lacks, the row says so in `coupons.json` (`cut`). The strap tray (06) checks the pack, the strap and both XT60s on its own.

## Found while making these

- Motor pads: arm socket collars sit under some of the M2 holes, so a screw head has no room there (share of a 4.0 x 2.2 probe under each hole that is solid: motor pod 1 [0.0, 28.1, 0.0, 0.0]; motor pod 2 [0.0, 0.0, 7.7, 0.0]). Coupon 01 shows it.
- FC mount: the four M3 holes go through the posts and the deck, and the Radxa sits 0.3 mm under the deck below 4 of them: no room for a nut or a screw head under the deck. Coupon 02 shows the posts; the fastening needs a decision (self-tapping into a smaller bore, or inserts).
- XR2 receiver: the build's envelope is 14.0 x 4.4 x 3.0 against the maker's 16 x 12 x 6 (dimensions.md M).
- Camera: the cradle holds the case between two arms 0.6 clear a side with no screws or clamp, and the SG90's horn is not drawn on the left arm; the servo sits on a flat saddle with no ear screws (coupons 04 and 05).
- Flow sensor: the build's MTF-02P envelope is 21.0 x 16.0 x 6.5, neither the measured board (22 x 16, 8 tall, dimensions.md A, P) nor the spec (21.6 x 16 x 6.5, M). The shelf runs 29 past the core, so a 22 board still fits under it, but if it is 8 tall it hangs 1.5 lower than the build has it, which the build's view and ground clearance do not see.
- Pack: dimensions.md A gives the 4S 1500 as 70 x 32 x 33 (P) but not which side is the height; the Zeee listing (Amazon B07Y68JX7H) gives 70 x 35.5 x 36.5 L x W x H, the taller side as the height, so the strap tray takes it 32 wide and 33 tall, its side guides 37.5 apart (the listing's width + 1 a side: 2.75 a side for the measured pack, held by the strap's preload). Coupon 06 takes the pack's front end: check it slides in, how much it moves side to side once strapped, and that the 20 mm strap threads through the channel.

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
- **06 Strap tray front end and XT60 panel plate:** the core's underside from behind the front ceiling bar to past the XT60 plate: the front corner guides, the bar, the ribs and the channel, the floor and rails over them, the panel plate (cut 3 mm over the floor's underside).
- **07 Rod socket block:** built fresh from the build's socket sections (no one part has every kind, and a cut socket would not stand). front row standing, back row lying, open ends at the back edge; left to right: c_cage (bore 3.38, depth 9.5, wall 2), c_struct (bore 3.38, depth 10.6, wall 2), tube64 (bore 6.20, depth 18, wall 3.1).
- **08 Dome seat (node T0):** node T0's seat: the ring (r 8.06) and the cone boss whole, and the root under them (cut 2 mm under the ring inside r 6.36).
- **09 Crush dome R 20, 60 deg (as node T0):** the print file itself (dome_t0.stl, used by 2 nodes: T0, T6). 20 % gyroid, 1 wall, foaming TPU printed unfoamed (about 190 C): 2.67 g as printed (the design's dome model).
