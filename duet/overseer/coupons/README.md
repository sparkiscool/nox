# Overseer fit-test coupons (Spark's mounts)

**Superseded for the core (6 Dec): print the core bench and the electronics stack's two decks, `core_bench/` (`python3 duet/overseer/core_bench.py`).** Spark: "it should be just like the final core if it all fits then the final core should fit as well"; then the electronics became a stack of PCTG-CF decks on four core pads (`duet/overseer/elec_stack.py`). The bench is the core's pads; the decks are the real parts. Together they test what 01, 02, 05b, 06 and 08 tested. 01 is out of date: the FC stack sits on deck 1's insert bosses with M3 x 20 from above. 03 (camera bosses), 04 (the L2's head mount), 05 (the flow clip, its own part), 07 (motor plate) and 09 (sockets) test parts the stack does not hold and stay as they are.

Spark 4 Dec 6:42 PM: "let's lay out the electronics first, because I also want to print a coupon to test fit and let's do the geometry after that". Each coupon is one mount from the layout (`duet/results/overseer_elec_layout.json`, picture `overseer_elec_layout.png`), drawn the way his own Overseer mounts that part (nox/overseer/core_v4.py, core_coupons_v1.py, head_mount.py), the least material that still tests the holes, the height and the room round the part. Built by `python3 -m duet.overseer.elec_coupons`. Every file reads PASS on `python3 nox/solid_check.py` as written and fits the 180 bed, largest flat face down. Grams are the mesh volume x the material's density; minutes are E.

| # | File | Coupon | Tests | g | min (E) | Material | Solid check |
|---|---|---|---|---|---|---|---|
| 01 | `01_stack_shelf.stl` | FC stack shelf: 30.5 studs and the power board keep-out | 4 x M3 x 30 go up through the Ø3.4 holes on the 30.5 square from below (the 3.0 shelf), a 3.0 M3 nylon standoff nut on each, then the power board (60 x 60 E) drops on the studs between the four corner posts (1.0 play a side), a 10 M3 nylon standoff on each stud, the FC on its grommets, 4 x M3 nylon nuts. Tells you: the pattern, the stud length (about 6 left over the nuts) and whether the board fits the keep-out. | 6.7 | 29 | PCTG | PASS |
| 02 | `02_pi_posts.stl` | Pi 5 posts (his) | The Pi 5 sits on the four Ø7 posts on its 58 x 49 holes, its underside 12.5 over the floor's bottom (posts 8.5, his 4: the turned Pi's plugs pass over the head ties' sockets), and 4 x M2.5 x 5 self-tapping go in from above into the Ø2.2 x 4 pilots (3.4 of thread). Check the posts stand without wobble and the screws bite without splitting them. | 8.6 | 36 | PCTG | PASS |
| 03 | `03_camera_bosses.stl` | Camera bosses (his; all three cameras) | Press 4 M2.5 heat-set inserts into the Ø3.2 x 6 holes; the DECXIN 2633V2 board sits on the four Ø12 bosses on its 28 x 28 holes and 4 x M2.5 x 6 go in from the front through its corner holes. Check its back parts clear the X plate (8 of room under the board, as on his plate). | 8.2 | 34 | PCTG | PASS |
| 04 | `04_l2_seat.stl` | L2 seat (his head mount's bolt bosses) | The Unitree L2's base sits on the four Ø16 bosses' faces (printed face down) with its four M3 holes (Ø51, 22.5 deg off the cable axis) over the Ø3.4 holes; 4 x M3 x 10 go in from behind down the Ø9 counterbores (5 pad). The tab points along the cable axis: with the L2 rolled 180 its cable leaves the base there, downward. | 12.7 | 50 | PCTG | PASS |
| 05 | `05_flow_clip.stl` | Flow clip v1 (his, whole part) | The MTF-02P drops into the 22 x 16.4 x 6.8 pocket lens down over the 12 x 10 window, its plug out the nose notch; the clip bolts up under the floor bosses (coupon 05b) with 2 x M3 x 10 through the Ø12 flange discs into the inserts. | 4.7 | 23 | PCTG | PASS |
| 05b | `05b_flow_bosses.stl` | Flow bosses (the floor's two Ø12 x 6.5) | Press a Ruthex M3 x 5.7 into each Ø4.0 hole from the boss top (flush); the flow clip (coupon 05) goes under the bar and 2 x M3 x 10 come up through its 3.0 flange and the boss into the inserts (about 6 of thread). | 2.2 | 14 | PCTG | PASS |
| 06 | `06_xt60w_pocket.stl` | XT60W pocket (V2: the core floor's sleeve, same pocket as row 27) | The Amass XT60W-M's body slides into the 8.7 x 16.1 sleeve 7.5 deep from below (a dry fit first, then J-B Weld), its solder cups up through the 6 x 12 window, and the pack's XT60W-F pushes up onto it. | 3.6 | 20 | PCTG | PASS |
| 07 | `07_motor_plate.stl` | Motor plate (kept from row 27) | The X2216 bolts to the plate with 4 x M3 x 6 and washers from below in the radial slots (its 16 and 19 pairs), its shaft end in the Ø10 relief. | 4.2 | 20 | PCTG-CF | PASS |
| 08 | `08_tie_slots.stl` | Zip-tie bays: UBEC, buck, RX, cap, switch | Each body lies on the strip over its slot pair (VHB under it on the real shelf) and a 3.6 zip tie goes up one slot, over the body and down the other; the UBEC (bay 24) and the buck (bay 18) sit between their 2.0 rails. Tells you the slot size for your ties and whether each bay is wide enough for the part you have. | 6.8 | 29 | PCTG | PASS |
| 09 | `09_socket_slide.stl` | Slide-in sockets 6.2 and 3.2 (no injection port) | Sand a 6 x 4 tube end and a 3.0 rod end, slide each into its upright and its lying socket: it should go in by hand to the floor with full contact, the lead-in finding the bore, the air escaping through the Ø1.0 vent at the floor. Then butter J-B Weld and push in as on the drone. No injection port or channel anywhere. | 12.5 | 50 | PCTG | PASS |

Total 70.2 g, about 305 min (E).

## Print order (fastest first)

1. 05b Flow bosses (the floor's two Ø12 x 6.5) (PCTG, 14 min)
2. 06 XT60W pocket (V2: the core floor's sleeve, same pocket as row 27) (PCTG, 20 min)
3. 07 Motor plate (kept from row 27) (PCTG-CF, 20 min)
4. 05 Flow clip v1 (his, whole part) (PCTG, 23 min)
5. 01 FC stack shelf: 30.5 studs and the power board keep-out (PCTG, 29 min)
6. 08 Zip-tie bays: UBEC, buck, RX, cap, switch (PCTG, 29 min)
7. 03 Camera bosses (his; all three cameras) (PCTG, 34 min)
8. 02 Pi 5 posts (his) (PCTG, 36 min)
9. 04 L2 seat (his head mount's bolt bosses) (PCTG, 50 min)
10. 09 Slide-in sockets 6.2 and 3.2 (no injection port) (PCTG, 50 min)

Print together: 05 + 05b (the clip bolts to the bosses). PCTG-CF (07, the motor plate) needs the hardened nozzle; the rest is PCTG (V2: no CF on the core).

## Same as his, or changed

| # | Mount | vs his Overseer |
|---|---|---|
| 01 | FC stack shelf: 30.5 studs and the power board keep-out | his studs, standoff nut and nylon nuts (core_v4); square, not turned 45 (no S500 slots): PX4 SENS_BOARD_ROT 0 |
| 02 | Pi 5 posts (his) | his posts, pilots and screws (core_v4 PI_POST, core_coupons_v1), 8.5 tall in place of his 4; the real floor has Ø7 driver holes in the shelf over them |
| 03 | Camera bosses (his; all three cameras) | his camera plates' bosses and inserts (head_mount.py), not the row 27 self-tapping posts |
| 04 | L2 seat (his head mount's bolt bosses) | his seat (head_mount.py: Ø16 x 11 bosses, 5 pad, Ø3.4, Ø9 counterbores, roll 180) |
| 05 | Flow clip v1 (his, whole part) | his flow clip v1 (core_v4 flow_clip): same pocket, window, flange and screws |
| 05b | Flow bosses (the floor's two Ø12 x 6.5) | his feet Ø12 x 6.5, Ø4.0 through, Ruthex inserts, M3 x 10 up through the clip flange (core_v4 FOOT_H, INSERT); on the Duet the floor and bosses are one print, so the insert goes in from the boss top |
| 06 | XT60W pocket (V2: the core floor's sleeve, same pocket as row 27) | Duet carrier (his pack sits in the latch receiver: open question) |
| 07 | Motor plate (kept from row 27) | unchanged |
| 08 | Zip-tie bays: UBEC, buck, RX, cap, switch | his bays (core_v4 UBEC_BAY, BUCK_BAY: rails and zip ties, no screws) and his taped / tied RX and cap |
| 09 | Slide-in sockets 6.2 and 3.2 (no injection port) | Spark 4 Dec 6:50 PM: plain slide-in sockets, bores 6.2 / 3.2 (Spark 27 Oct, the coupons), lead-in and air escape |

## Measure these (the coupons and the layout use estimates)

| Part | What | Used in |
|---|---|---|
| Overseer power board | outline and height (keep-out 60 x 60 x 10 held) | 01 stack shelf: the corner posts and the stud length |
| Overseer power board | model; ESCs on it (a 4-in-1) or 4 single ESCs on the arms | the layout's ESC placement |
| LED strip | width and length per side (8 x 100 held), its grams | the layout's lights rows |
| 5 V UBEC | outline (bay 24 x 50 held; makers 43 to 50 x 17 to 25 x 7 to 10) | 08 tie bays |
| 12 V buck | outline (bay 24 x 18 x 10 held) | 08 tie bays |
| light switch | body and lever (10 x 20 x 10 held) | 08 tie bays |
| DECXIN 2633V2 | back parts behind the board (3.5 held) | 03 camera bosses |
| zip ties | width (3.6 held: slots 2.0 x 5.0) | 08 tie bays |

Every other bought-part number, with its source and tag, is in `coupons.json` (`dims`). Retired: the row 27 set (01_core_floor.stl, 02_shelf.stl, 03_camera_mount.stl, 04_l2_plate.stl, 05_flow_cup.stl, 08_motor_pod.stl, 09_led_clip.stl), which tested the old mounts.
