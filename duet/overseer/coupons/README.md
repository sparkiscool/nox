# Overseer fit-test coupons

Small prints that check each electronic and bought part fits its drawn mount before the full parts are printed (Spark, 3 Dec). Built by `python3 -m duet.overseer.coupons` from the current build (design.py, the assembly and its meshes): rerun it after the layout changes and every coupon follows. Most are cut straight out of the part's own print file, so they are exactly the drawn geometry. Every file reads PASS on `python3 nox/solid_check.py` as written and fits the 180 bed. Masses are mesh volume x the material's density (duet/lib/materials.py); print times are E (duet/tests/printability.py's rate).

## Not confirmed: measure these

Each row is a bought-part number a coupon depends on that nobody has measured and no maker datasheet gives (tag E). Measure the part, then the coupon tells you whether the mount is right.

| Part | Dimension | Value we used (mm) | Why it is unconfirmed | Coupons |
|---|---|---|---|---|
| M2.5 x 8 F-F standoff | hex body under the board (the pads are Ø12) | 5 | design.py (to buy, not chosen) (E) | 01 |
| MicoAir743-Lite | screw size (M3 in the kit's grommets) | 3 | nox/dimensions.md M (mounting interfaces of bought parts) Q2 open (E) | 02 |
| 55A 4-in-1 ESC | board (the posts sit under its holes) | 44 | duet/overseer/design.py ELEC esc (44 x 43.5 x 5.2) (E) | 02 |
| 5 V UBEC | body 45 x 20 x 9, on edge between the rims (length) | 45 | nox/dimensions.md M (mounting interfaces of bought parts) Q4 open (makers 43-50 x 17-25 x 7-10) (E) | 02 |
| 12 V buck (Pololu D24V22F12 class) | board 17.8 x 15.2, 4 tall | 17.8 | nox/parts-list.md (to buy); height E (E) | 02 |
| light switch (12 V, to buy) | body 10 x 20 x 10 | 20 | duet/overseer/design.py ELEC (not chosen) (E) | 02 |
| ESC capacitor | Ø10 x 18 (the saddles' cradle r 5.3) | 5 | duet/overseer/design.py ELEC (E) | 02 |
| DECXIN 2633V2 | board thickness (the screw's length in the post) | 1.6 | nox/dimensions.md M (mounting interfaces of bought parts) Q3 open (E) | 03 |
| DECXIN 2633V2 | back parts behind the board (room to the plate: the posts' 4.5) | 3.5 | duet/overseer/design.py ELEC (Q3 open) (E) | 03 |
| M2.5 x 6 | self-tapping into a Ø2.2 pilot in PCTG | 2.2 | duet/overseer/design.py ELEC PILOT25 (E) | 03 |
| Amass XT60W-M | body 8.7 x 16.1 (slide fit) | 16.1 | duet/overseer/design.py ELEC (as the Scout's XT60, not measured) (E) | 06 |
| Amass XT60W-M | body length (16; the sleeve takes 10) | 16 | duet/overseer/design.py ELEC (E) | 06 |
| Amass XT60W-M | solder cups' footprint (window 6 x 12) | 12 | duet/overseer/design.py ELEC (E) | 06 |
| SunnySky X2216 II | shaft and circlip under the base (relief Ø10) | 10 | nox/dimensions.md M (mounting interfaces of bought parts) (shaft Ø3.175); clip size E (E) | 07 |
| carbon tube 3.0 x 1.5 | bore 3.2 | 3 | 3.0 x 1.5 x 300 pultruded tube (listing, Spark 3 Dec) (listing) | 08 |
| usmile 12 V 1.5 W LED | body Ø10 (rings 10.3) | 10 | duet/overseer/design.py ELEC (on hand, not measured) (E) | 09 |
| carbon tube 3.0 x 1.5 | outside diameter (saddle bore 3.2) | 3 | 3.0 x 1.5 x 300 pultruded tube (listing, Spark 3 Dec) (listing) | 09 |

## Coupons

| # | File | Coupon | What it checks | Mates with | Material | Size mm | g | Solid check | Confirmed |
|---|---|---|---|---|---|---|---|---|---|
| 01 | `01_core_floor.stl` | Core floor: Pi 5 pads and flow bosses | Four M2.5 x 8 F-F standoffs screw up through the Ø12 pads from below (M2.5 x 8) on the Pi 5's 58 x 49 holes, and the flow cup (coupon 05) bolts up under the two Ø12 bosses with 2 x M3 x 8 into Ruthex M3 inserts set from below. | Raspberry Pi 5, 4 x M2.5 x 8 F-F standoffs, 4 x M2.5 x 8, 2 x Ruthex M3 inserts, flow cup (coupon 05), 2 x M3 x 8 | PCTG-CF | 65.0 x 10.2 x 74.0 | 14.5 | PASS | no |
| 02 | `02_shelf.stl` | Core shelf: FC posts and power deck | The FC stack's ESC sits on the four Ø10 posts on the 30.5 pattern with Ruthex M3 inserts set from the top (4 x M3 x 18 down through the FC and the ESC); the UBEC (on edge), the 12 V buck, the XR2 and the light switch each drop between their 2.0 rims and a zip tie goes up through one slot, over the board, down the other; the ESC capacitor lies in its two saddles with a tie round each. | FC stack (MicoAir743-Lite on the 55A 4-in-1), 4 x Ruthex M3, 4 x M3 x 18, UBEC, buck, XR2, switch, ESC capacitor, 7 zip ties | PCTG-CF | 100.0 x 64.0 x 8.0 | 25.7 | PASS | no |
| 03 | `03_camera_mount.stl` | Camera mount (left; right and rear the same) | The DECXIN 2633V2 board sits on the four Ø8.5 posts on its 28 x 28 holes and four M2.5 x 6 self-tap through its corner holes into the posts' Ø2.2 pilots (4.4 of thread in the post), its back parts clear of the X plate. | DECXIN 2633V2 camera board, 4 x M2.5 x 6 | PCTG | 43.3 x 42.0 x 10.1 | 6.6 | PASS | no |
| 04 | `04_l2_plate.stl` | L2 plate (head mount) | The Unitree L2's base sits flat on the plate's front face with its four M3 holes (Ø51 circle, 22.5 deg off the cable axis) over the plate's Ø3.4 holes, and four M3 x 10 with washers go in from behind the 4 mm plate (5.2 of thread). | Unitree L2, 4 x M3 x 10, 4 x M3 washers | PCTG | 76.2 x 76.2 x 6.1 | 14.1 | PASS | yes |
| 05 | `05_flow_cup.stl` | Flow cup (whole part) | The MTF-02P drops into the 22.4 x 16.4 x 8.2 pocket lens down over the 16 x 12 window, its plug leaves through the notch aft, and the cup bolts up under the core floor's bosses (coupon 01) with 2 x M3 x 8. | MicoAir MTF-02P, 2 x M3 x 8, core floor (coupon 01) | PCTG | 48.0 x 26.4 x 10.6 | 3.7 | PASS | yes |
| 06 | `06_xt60w_pocket.stl` | XT60W pocket (pack carrier) | The Amass XT60W-M's body slides into the 8.7 x 16.1 sleeve 7.5 deep from below (a dry fit first, then J-B Weld), its solder cups up through the 6 x 12 window, and the pack's XT60W-F pushes up onto it. | Amass XT60W-M (on hand), the pack's XT60W-F | PCTG | 27.9 x 12.0 x 20.5 | 3.6 | PASS | no |
| 07 | `07_motor_plate.stl` | Motor plate (whole part, all four) | The X2216 bolts to the plate on the bench with 4 x M3 x 6 and washers from below in the radial slots (its 16 and 19 pairs, either way round), its shaft end in the Ø10 relief; then the plate drops on the pod's four bosses (coupon 08) and 4 x M3 x 8 with washers go straight down from above into the Ruthex inserts. | SunnySky X2216 II, 4 x M3 x 6, 4 x M3 x 8, 8 x M3 washers, motor pod (coupon 08) | PCTG-CF | 41.7 x 41.7 x 3.0 | 4.2 | PASS | no |
| 08 | `08_motor_pod.stl` | Motor pod 1 (whole part) | Four Ruthex M3 inserts set into the Ø12 bosses (21 out on the diagonals); the plate (coupon 07) sits on them and every M3 x 8 has a straight 60 mm driver path from above; the arm's 6 x 4 tube and the two 3 mm tubes slide into their sockets for the J-B Weld fit. | motor plate (coupon 07), 4 x Ruthex M3, 6 x 4 tube, 3.0 x 1.5 tubes | PCTG-CF | 41.7 x 29.9 x 53.6 | 11.4 | PASS | no |
| 09 | `09_led_clip.stl` | LED clip (whole part, both sides) | The clip snaps onto a 3.0 tube (bore 3.2) and a zip tie round the saddle backs it; two usmile LEDs push into the Ø10.3 rings. | 2 x usmile 12 V 1.5 W LED (on hand), 3.0 tube, a zip tie | PCTG | 30.1 x 22.7 x 19.9 | 2.7 | PASS | no |

Confirmed = every bought-part number the coupon depends on is measured (P) or from the maker's datasheet (spec). Every number with its source is in `coupons.json` (`dims`).

## Print order (fastest first)

| Order | # | Coupon | Material | Time min (E) | Down on the bed |
|---|---|---|---|---|---|
| 1 | 09 | LED clip (whole part, both sides) | PCTG | 16 | largest flat face (77 mm2 on the bed) |
| 2 | 07 | Motor plate (whole part, all four) | PCTG-CF | 20 | as the full part prints (1092 mm2 on the bed) |
| 3 | 05 | Flow cup (whole part) | PCTG | 20 | as the full part prints (381 mm2 on the bed) |
| 4 | 06 | XT60W pocket (pack carrier) | PCTG | 20 | largest flat face (112 mm2 on the bed) |
| 5 | 03 | Camera mount (left; right and rear the same) | PCTG | 30 | largest flat face (267 mm2 on the bed) |
| 6 | 08 | Motor pod 1 (whole part) | PCTG-CF | 51 | largest flat face (37 mm2 on the bed) |
| 7 | 04 | L2 plate (head mount) | PCTG | 57 | largest flat face (223 mm2 on the bed) |
| 8 | 01 | Core floor: Pi 5 pads and flow bosses | PCTG-CF | 64 | largest flat face (433 mm2 on the bed) |
| 9 | 02 | Core shelf: FC posts and power deck | PCTG-CF | 102 | largest flat face (263 mm2 on the bed) |

Pairs to print together: 01 + 05 (flow cup on the floor's bosses), 07 + 08 (motor plate on the pod). PCTG-CF (01, 02, 07, 08) needs the hardened nozzle. The bumper domes' own coupons (node seat with the M2 insert and the dome) are in `duet/bumpers/coupons/` (overseer_t0_*, overseer_b1_*).

## Hardware (on hand / to buy)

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

## Found while making these

- Screw probe (duet/overseer/screws.py on these meshes): 74 of 74 screws pass; motor screws 32 of 32 with head room and a straight Ø5 x 60 driver path (coupons 07 and 08 show the bosses, the lugs and the open space above them).
- L2 2: pass, ball-end key at 10 deg (straight path blocked by head mount, carbon tubes 6 x 4: boom (10))
- Pi 5 in from the side: pass, way in [0.0, 1.0, 0.0]
- FC stack in from the right: pass, way in [0.0, -1.0, 0.0]
- Cameras: The left and right mounts are one file (node CMR+B6 prints from node CML+B0 mirrored); the rear mount on node CMB+RB is the same drawn mount (cam_mount in design.py): the same posts, pilots and plate face toward the board; its plate runs 7.0 thick back to its node, which sits further in behind its camera, and is trimmed round other rods (its cut is 124 % of this one's volume). One coupon checks all three.
- Flow sensor: the build's MTF-02P envelope is 22.0 x 16.0 x 8.0 (the measured board, dimensions.md A, P); the spec gives 6.5 tall: a 6.5 board sits 1.5 deeper in the 8.2 pocket, lens still over the window.

## Layout notes (no picture)

- **01 Core floor: Pi 5 pads and flow bosses:** the core's floor ring and cross from the floor's underside to over the flow bosses (x -48 to 26, y +-32.5, floor to the bosses' tops).
- **02 Core shelf: FC posts and power deck:** the core's whole shelf level, the corner pillars cut off at the deck's top (deck, bars, posts, saddles and the ring), from the shelf's underside to over the posts and saddles.
- **03 Camera mount (left; right and rear the same):** the plate, posts and pilots, 2 of the stem behind the plate; the node and its sockets are left off. The left and right mounts are one file (node CMR+B6 prints from node CML+B0 mirrored); the rear mount on node CMB+RB is the same drawn mount (cam_mount in design.py): the same posts, pilots and plate face toward the board; its plate runs 7.0 thick back to its node, which sits further in behind its camera, and is trimmed round other rods (its cut is 124 % of this one's volume). One coupon checks all three.
- **04 L2 plate (head mount):** the plate whole and 1.5 of each post behind it (the sockets and the cameras' brackets are left off).
- **05 Flow cup (whole part):** the whole part.
- **06 XT60W pocket (pack carrier):** 3.5 round the sleeve, the tab whole over it.
- **07 Motor plate (whole part, all four):** the whole part (one file for all four).
- **08 Motor pod 1 (whole part):** the whole part.
- **09 LED clip (whole part, both sides):** the whole part (the right clip prints from the same file mirrored).
