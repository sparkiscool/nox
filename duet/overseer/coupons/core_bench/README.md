# Overseer V2 core bench: the electronics stack on the core's pads

The core's side of the electronics interface (`duet/overseer/elec_stack_interface.json`): its four pads at their true places, on light columns and bars, with the stack's two real decks printed beside it. The real stack is built on it, so a fit here is a fit on the core (Spark 6 Dec: "it should be just like the final core if it all fits then the final core should fit as well"; "parts stack ontop of eachother with adapters from one layer to another"). Made by `duet/overseer/core_bench.py` from `duet/overseer/elec_stack.py`; nothing drawn by hand. It replaces the ten separate electronics coupons (`../README.md`).

Frame: claude/duet-version-u2vinb merged frame (front arm tube, KB lugs), design XP -112.45.

![core_bench](core_bench.png)

![stack_deck0](stack_deck0.png)

![stack_deck1](stack_deck1.png)

![the stack on the bench](core_bench_parts.png)

## The stack

258.0 g in all (E/M; with the design's 80 g wire bundle), CG (1, -0.2, -56.1) in the drone frame. Pads: pad rear +y (-48.5, 7), pad rear -y (-48.5, -7), pad front +y (45, 22), pad front -y (45, -22); top faces z -69; M3 x 8 ISO 4762 down into Ruthex M3 x 5.7. Worst pad loads (E): pad rear +y tension 20.72 N, compression 45.53 N, shear 22.13 N; pad rear -y tension 21.01 N, compression 46.03 N, shear 22.16 N; pad front +y tension 52.28 N, compression 63.42 N, shear 23.3 N; pad front -y tension 52.25 N, compression 65 N, shear 23.3 N.

The FC's -y slide-out is gone: in the stack the FC is the top layer and lifts straight up after its four M3 x 20; deck 1 lifts off with everything on it after its four M2.5 x 6.

## What is on it

| Part | Held by |
|---|---|
| Pi 5 + Active Cooler | deck 0's four Ø8 posts (Ruthex M2.5 x 5.7), 4 brass M2.5 x 20 + 6 M-F standoffs turned down through its holes from above; plugs forward, GPIO plug up under deck 1 |
| buck 12 V | deck 0's 0.5 pocket between 2.0 rails under the Pi's front, two zip ties through deck 0 |
| flow MTF-02P in his clip v1 | under deck 0 at x 23 (33 back off the core's floor hubs CH+-): two Ø12 x 6.5 bosses, Ruthex M3 from below, 2 x M3 x 10 up through the clip's flange (deck 0 in hand, before it goes on the pads) |
| power board (55A 4-in-1) | deck 1's four Ø10 x 3 bosses, Ruthex M3 x 5.7 from above; its 60 x 60 x 10 keep-out (E) clear |
| FC MicoAir743-Lite | over the board on 10 nylon spacers and soft rubber grommets, 4 x M3 x 20 from above into deck 1's inserts |
| UBEC 5 V | deck 1's front bay between 2.0 rails, two zip ties through deck 1 |
| RX XR2, ESC cap, light switch | on deck 1, each on a zip tie through its slot pair |
| deck 0 (the stack's base) | the core's four pads: 4 x M3 x 8 from above into Ruthex M3 inserts in the pads |
| deck 1 | the four standoffs' tops, 4 x M2.5 x 6 from above |

Elsewhere (not in the stack):

| Part | Held by | Its fit test |
|---|---|---|
| camera left / right / rear | cage nodes CML / CMR / CMB (their Ø12 x 8 insert bosses) | coupon 03 |
| Unitree L2 | the head mount at the nose (Ø16 bosses, M3 from behind) | coupon 04 |
| LED strips | taped on the B0-T1 / B6-T6 rods; only their switch is in the stack | none (tape) |
| motors | motor plates on the pods | coupon 07 |
| pack and its XT60W-M | two rods with a front and a rear stop (round 9c), not the core and not the stack: the drone-side XT60W-M goes with the pack's front stop | none yet (round 9c) |
| frame tubes and the core's hubs | the core (its own structure; the stack only meets its four pads) | coupon 09 (sockets) |

## Bench style (DEFAULT: A)

| Style | What | g printed (E) | True to the core |
|---|---|---|---|
| A pads only (pick) | the four pads on Ø12 columns, bars on the bed under the stack, out of every room | 9.8 | exact: the stack meets the core only at the pads |
| B pads + the old core's walls | A plus the old core's front and +y walls as bounding walls | 42.0 | false: the core is being rebuilt round the pads (its walls are not known yet); the stack's envelope in the interface is the bound instead |
| C one plate | the four pads on a 3.0 plate under the whole stack (120 x 60) | 24.0 | exact at the pads, but the plate fills the room under deck 0 that the buck's ties and the flow clip need |

## Install check

each part along its way in (1 mm steps, real meshes) and each tool along a straight line from outside, against the bench and the parts and hardware already in; contact in the pose (pose_overlap) is allowed; a cut over 0.05 mm3 blocks. Tools (E): hex key / driver Ø5 x 60 (screws.py TOOL); insert iron: Ø5 x 15 tip on a Ø10 x 45 barrel (E); 5 mm hex socket Ø8 x 40 for the standoffs (E; fingers do it too). Result: every part, screw, standoff and insert has an order and a way in.

Order:

1. Ruthex M3 x 5.7 into pad rear +y from above (iron; the core's step)
2. Ruthex M3 x 5.7 into pad rear -y from above (iron; the core's step)
3. Ruthex M3 x 5.7 into pad front +y from above (iron; the core's step)
4. Ruthex M3 x 5.7 into pad front -y from above (iron; the core's step)
5. Ruthex M2.5 x 5.7 into deck 0's post 1 from above (iron)
6. Ruthex M2.5 x 5.7 into deck 0's post 2 from above (iron)
7. Ruthex M2.5 x 5.7 into deck 0's post 3 from above (iron)
8. Ruthex M2.5 x 5.7 into deck 0's post 4 from above (iron)
9. Ruthex M3 x 5.7 into deck 0's flow boss 1 from below (iron; deck 0 in hand, upside down)
10. Ruthex M3 x 5.7 into deck 0's flow boss 2 from below (iron; deck 0 in hand, upside down)
11. flow MTF-02P in his clip, the clip onto deck 0's bosses (deck 0 in hand) (up under deck 0's bosses)
12. flow M3 x 10 1 up through the clip's flange into the insert (hex key from below; deck 0 in hand)
13. flow M3 x 10 2 up through the clip's flange into the insert (hex key from below; deck 0 in hand)
14. deck 0 with the flow clip on it down onto the four pads (down from above)
15. M3 x 8 ISO 4762 down through deck 0's ear into pad rear +y (2.5 hex key from above)
16. M3 x 8 ISO 4762 down through deck 0's ear into pad rear -y (2.5 hex key from above)
17. M3 x 8 ISO 4762 down through deck 0's ear into pad front +y (2.5 hex key from above)
18. M3 x 8 ISO 4762 down through deck 0's ear into pad front -y (2.5 hex key from above)
19. buck 12 V into deck 0's pocket between the rails (down from above)
20. buck 12 V: zip tie 1 down one slot, under deck 0, up the other
21. buck 12 V: zip tie 2 down one slot, under deck 0, up the other
22. Pi 5 with its Active Cooler onto deck 0's posts (down from above)
23. standoff 1 (M2.5 x 20 + 6 M-F) through the Pi's hole into the post's insert (down through the Pi's hole)
24. standoff 1 turned home (5 mm socket from above, or fingers)
25. standoff 2 (M2.5 x 20 + 6 M-F) through the Pi's hole into the post's insert (down through the Pi's hole)
26. standoff 2 turned home (5 mm socket from above, or fingers)
27. standoff 3 (M2.5 x 20 + 6 M-F) through the Pi's hole into the post's insert (down through the Pi's hole)
28. standoff 3 turned home (5 mm socket from above, or fingers)
29. standoff 4 (M2.5 x 20 + 6 M-F) through the Pi's hole into the post's insert (down through the Pi's hole)
30. standoff 4 turned home (5 mm socket from above, or fingers)
31. Ruthex M3 x 5.7 into deck 1's boss 1 from above (iron)
32. Ruthex M3 x 5.7 into deck 1's boss 2 from above (iron)
33. Ruthex M3 x 5.7 into deck 1's boss 3 from above (iron)
34. Ruthex M3 x 5.7 into deck 1's boss 4 from above (iron)
35. deck 1 down onto the standoffs (down from above)
36. M2.5 x 6 down through deck 1 into standoff 1 (2.0 hex key from above)
37. M2.5 x 6 down through deck 1 into standoff 2 (2.0 hex key from above)
38. M2.5 x 6 down through deck 1 into standoff 3 (2.0 hex key from above)
39. M2.5 x 6 down through deck 1 into standoff 4 (2.0 hex key from above)
40. UBEC 5 V onto deck 1 (VHB) (down from above)
41. UBEC 5 V: zip tie 1 down one slot, under deck 1, up the other
42. UBEC 5 V: zip tie 2 down one slot, under deck 1, up the other
43. RX XR2 onto deck 1 (VHB) (down from above)
44. RX XR2: zip tie 1 down one slot, under deck 1, up the other
45. light switch onto deck 1 (VHB) (down from above)
46. light switch: zip tie 1 down one slot, under deck 1, up the other
47. ESC cap onto deck 1 (VHB) (down from above)
48. ESC cap: zip tie 1 down one slot, under deck 1, up the other
49. power board (V1's 55A 4-in-1 model with its 10 spacers) onto deck 1's insert bosses (down from above)
50. FC MicoAir743-Lite on its soft rubber grommets over the spacers (down from above)
51. FC stack M3 x 20 1 down through FC, grommets, spacer and power board into deck 1's insert (2.5 hex key from above)
52. FC stack M3 x 20 2 down through FC, grommets, spacer and power board into deck 1's insert (2.5 hex key from above)
53. FC stack M3 x 20 3 down through FC, grommets, spacer and power board into deck 1's insert (2.5 hex key from above)
54. FC stack M3 x 20 4 down through FC, grommets, spacer and power board into deck 1's insert (2.5 hex key from above)

Must go in this order (the second blocks the first's way or tool):

- pad insert 1 before deck 0: deck 0 in place blocks pad insert 1 (31.48 mm3)
- pad insert 1 before deck 1: deck 1 in place blocks pad insert 1 (54.75 mm3)
- pad insert 2 before deck 0: deck 0 in place blocks pad insert 2 (31.48 mm3)
- pad insert 2 before deck 1: deck 1 in place blocks pad insert 2 (54.75 mm3)
- pad insert 3 before deck 0: deck 0 in place blocks pad insert 3 (31.48 mm3)
- pad insert 3 before Pi: Pi in place blocks pad insert 3 (112.24 mm3)
- pad insert 3 before deck 1: deck 1 in place blocks pad insert 3 (194.44 mm3)
- pad insert 3 before UBEC 5 V: UBEC 5 V in place blocks pad insert 3 (427.7 mm3)
- pad insert 4 before deck 0: deck 0 in place blocks pad insert 4 (31.48 mm3)
- pad insert 4 before Pi: Pi in place blocks pad insert 4 (151.98 mm3)
- pad insert 4 before deck 1: deck 1 in place blocks pad insert 4 (230.26 mm3)
- pad insert 4 before UBEC 5 V: UBEC 5 V in place blocks pad insert 4 (432.74 mm3)
- pad insert 4 before RX XR2: RX XR2 in place blocks pad insert 4 (47.39 mm3)
- post insert 1 before Pi: Pi in place blocks post insert 1 (47.22 mm3)
- post insert 1 before standoff 1: standoff 1 in place blocks post insert 1 (411.78 mm3)
- post insert 1 before deck 1: deck 1 in place blocks post insert 1 (217.23 mm3)
- post insert 1 before power board: power board in place blocks post insert 1 (20.84 mm3)
- post insert 2 before Pi: Pi in place blocks post insert 2 (23.2 mm3)
- post insert 2 before standoff 2: standoff 2 in place blocks post insert 2 (411.78 mm3)
- post insert 2 before deck 1: deck 1 in place blocks post insert 2 (217.23 mm3)
- post insert 2 before power board: power board in place blocks post insert 2 (20.84 mm3)
- post insert 3 before Pi: Pi in place blocks post insert 3 (22.02 mm3)
- post insert 3 before standoff 3: standoff 3 in place blocks post insert 3 (411.78 mm3)
- post insert 3 before deck 1: deck 1 in place blocks post insert 3 (211.96 mm3)
- post insert 3 before ESC cap: ESC cap in place blocks post insert 3 (31.91 mm3)
- post insert 4 before Pi: Pi in place blocks post insert 4 (22.02 mm3)
- post insert 4 before standoff 4: standoff 4 in place blocks post insert 4 (411.78 mm3)
- post insert 4 before deck 1: deck 1 in place blocks post insert 4 (211.96 mm3)
- post insert 4 before light switch: light switch in place blocks post insert 4 (43.46 mm3)
- flow insert 1 before flow clip: flow clip in place blocks flow insert 1 (31.48 mm3)
- flow insert 1 before deck 0: deck 0 in place blocks flow insert 1 (105.47 mm3)
- flow insert 2 before flow clip: flow clip in place blocks flow insert 2 (31.48 mm3)
- flow insert 2 before deck 0: deck 0 in place blocks flow insert 2 (105.47 mm3)
- deck 0 before buck: buck in place blocks deck 0 (at 1.0 mm, 309.12 mm3)
- deck 0 before Pi: Pi in place blocks deck 0 (at 1.0 mm, 152.33 mm3)
- deck 0 before standoff 1: standoff 1 in place blocks deck 0 (at 2.0 mm, 4.65 mm3)
- deck 0 before standoff 2: standoff 2 in place blocks deck 0 (at 2.0 mm, 4.65 mm3)
- deck 0 before standoff 3: standoff 3 in place blocks deck 0 (at 2.0 mm, 4.65 mm3)
- deck 0 before standoff 4: standoff 4 in place blocks deck 0 (at 2.0 mm, 4.65 mm3)
- deck 0 before deck 1: deck 1 in place blocks deck 0 (at 22.0 mm, 63.99 mm3)
- deck 0 before light switch: light switch in place blocks deck 0 (at 25.0 mm, 0.35 mm3)
- deck 0 before ESC cap: ESC cap in place blocks deck 0 (at 27.0 mm, 2.73 mm3)
- deck 0 before UBEC 5 V: UBEC 5 V in place blocks deck 0 (at 28.0 mm, 183.48 mm3)
- deck 0 before RX XR2: RX XR2 in place blocks deck 0 (at 28.0 mm, 6.97 mm3)
- deck 0 before power board: power board in place blocks deck 0 (at 28.0 mm, 3.97 mm3)
- deck 0 before FC: FC in place blocks deck 0 (at 50.0 mm, 117.03 mm3)
- pad bolt 1 before deck 1: deck 1 in place blocks pad bolt 1 (2.04 mm3)
- pad bolt 2 before deck 1: deck 1 in place blocks pad bolt 2 (2.04 mm3)
- pad bolt 3 before Pi: Pi in place blocks pad bolt 3 (13.33 mm3)
- pad bolt 3 before deck 1: deck 1 in place blocks pad bolt 3 (58.34 mm3)
- pad bolt 3 before UBEC 5 V: UBEC 5 V in place blocks pad bolt 3 (130.37 mm3)
- pad bolt 4 before Pi: Pi in place blocks pad bolt 4 (15.4 mm3)
- pad bolt 4 before deck 1: deck 1 in place blocks pad bolt 4 (58.34 mm3)
- pad bolt 4 before UBEC 5 V: UBEC 5 V in place blocks pad bolt 4 (130.98 mm3)
- buck before Pi: Pi in place blocks buck (at 4.0 mm, 10.29 mm3)
- buck before deck 1: deck 1 in place blocks buck (at 25.0 mm, 5.82 mm3)
- buck before UBEC 5 V: UBEC 5 V in place blocks buck (at 28.0 mm, 6.27 mm3)
- Pi before standoff 1: standoff 1 in place blocks Pi (at 1.0 mm, 42.29 mm3)
- Pi before standoff 2: standoff 2 in place blocks Pi (at 1.0 mm, 15.99 mm3)
- Pi before standoff 3: standoff 3 in place blocks Pi (at 1.0 mm, 15.99 mm3)
- Pi before standoff 4: standoff 4 in place blocks Pi (at 1.0 mm, 15.99 mm3)
- Pi before deck 1: deck 1 in place blocks Pi (at 5.0 mm, 227.66 mm3)
- Pi before UBEC 5 V: UBEC 5 V in place blocks Pi (at 8.0 mm, 122.31 mm3)
- Pi before light switch: light switch in place blocks Pi (at 10.0 mm, 55.76 mm3)
- Pi before ESC cap: ESC cap in place blocks Pi (at 10.0 mm, 27.98 mm3)
- Pi before power board: power board in place blocks Pi (at 13.0 mm, 498.62 mm3)
- Pi before RX XR2: RX XR2 in place blocks Pi (at 24.0 mm, 7.0 mm3)
- Pi before FC: FC in place blocks Pi (at 25.0 mm, 55.47 mm3)
- standoff 1 before deck 1: deck 1 in place blocks standoff 1 (at 1.0 mm, 15.2 mm3)
- standoff 1 turn before deck 1: deck 1 in place blocks standoff 1 turn (130.04 mm3)
- standoff 1 turn before power board: power board in place blocks standoff 1 turn (7.85 mm3)
- standoff 2 before deck 1: deck 1 in place blocks standoff 2 (at 1.0 mm, 15.2 mm3)
- standoff 2 turn before deck 1: deck 1 in place blocks standoff 2 turn (130.04 mm3)
- standoff 2 turn before power board: power board in place blocks standoff 2 turn (7.85 mm3)
- standoff 3 before deck 1: deck 1 in place blocks standoff 3 (at 1.0 mm, 15.2 mm3)
- standoff 3 before ESC cap: ESC cap in place blocks standoff 3 (at 5.0 mm, 0.1 mm3)
- standoff 3 turn before deck 1: deck 1 in place blocks standoff 3 turn (130.04 mm3)
- standoff 3 turn before ESC cap: ESC cap in place blocks standoff 3 turn (6.96 mm3)
- standoff 4 before deck 1: deck 1 in place blocks standoff 4 (at 1.0 mm, 15.2 mm3)
- standoff 4 turn before deck 1: deck 1 in place blocks standoff 4 turn (130.04 mm3)
- standoff 4 turn before light switch: light switch in place blocks standoff 4 turn (8.58 mm3)
- deck 1 insert 1 before power board: power board in place blocks deck 1 insert 1 (81.06 mm3)
- deck 1 insert 1 before FC: FC in place blocks deck 1 insert 1 (11.1 mm3)
- deck 1 insert 2 before power board: power board in place blocks deck 1 insert 2 (81.06 mm3)
- deck 1 insert 2 before FC: FC in place blocks deck 1 insert 2 (105.1 mm3)
- deck 1 insert 3 before power board: power board in place blocks deck 1 insert 3 (81.06 mm3)
- deck 1 insert 3 before FC: FC in place blocks deck 1 insert 3 (11.1 mm3)
- deck 1 insert 4 before power board: power board in place blocks deck 1 insert 4 (81.06 mm3)
- deck 1 insert 4 before FC: FC in place blocks deck 1 insert 4 (11.1 mm3)
- deck 1 before UBEC 5 V: UBEC 5 V in place blocks deck 1 (at 1.0 mm, 771.52 mm3)
- deck 1 before RX XR2: RX XR2 in place blocks deck 1 (at 1.0 mm, 16.0 mm3)
- deck 1 before light switch: light switch in place blocks deck 1 (at 1.0 mm, 200.0 mm3)
- deck 1 before ESC cap: ESC cap in place blocks deck 1 (at 1.0 mm, 80.82 mm3)
- deck 1 before power board: power board in place blocks deck 1 (at 1.0 mm, 262.75 mm3)
- deck 1 before FC: FC in place blocks deck 1 (at 13.0 mm, 64.91 mm3)
- power board before FC: FC in place blocks power board (at 1.0 mm, 28.47 mm3)

Notes:

- standoff 1 turn: the 5 mm socket (Ø8, E) reaches it straight from above while deck 1 is off; once they are in, deck 1, deck 1 screw 1 head, power board block it (so the order turns it before deck 1 goes on)
- standoff 2 turn: the 5 mm socket (Ø8, E) reaches it straight from above while deck 1 is off; once they are in, deck 1, deck 1 screw 2 head, power board block it (so the order turns it before deck 1 goes on)
- standoff 3 turn: the 5 mm socket (Ø8, E) reaches it straight from above while deck 1 is off; once they are in, deck 1, deck 1 screw 3 head, ESC cap block it (so the order turns it before deck 1 goes on)
- standoff 4 turn: the 5 mm socket (Ø8, E) reaches it straight from above while deck 1 is off; once they are in, deck 1, deck 1 screw 4 head, light switch block it (so the order turns it before deck 1 goes on)

Taking one part out of the finished stack (everything else stays in):

- flow clip: take out bench first (after deck 0, buck, Pi, standoff 1, standoff 2, standoff 3, standoff 4, deck 1, UBEC 5 V, RX XR2, light switch, ESC cap, power board, FC)
- deck 0: out down from above (after buck, Pi, standoff 1, standoff 2, standoff 3, standoff 4, deck 1, UBEC 5 V, RX XR2, light switch, ESC cap, power board, FC)
- buck: take out Pi, UBEC 5 V, deck 0, deck 1, pad bolt 4 head first
- Pi: out down from above (after standoff 1, standoff 2, standoff 3, standoff 4, deck 1, UBEC 5 V, RX XR2, light switch, ESC cap, power board, FC)
- standoff 1: out down through the Pi's hole (after deck 1, UBEC 5 V, RX XR2, light switch, ESC cap, power board, FC)
- standoff 2: out down through the Pi's hole (after deck 1, UBEC 5 V, RX XR2, light switch, ESC cap, power board, FC)
- standoff 3: out down through the Pi's hole (after deck 1, UBEC 5 V, RX XR2, light switch, ESC cap, power board, FC)
- standoff 4: out down through the Pi's hole (after deck 1, UBEC 5 V, RX XR2, light switch, ESC cap, power board, FC)
- deck 1: out down from above (after UBEC 5 V, RX XR2, light switch, ESC cap, power board, FC)
- UBEC 5 V: out down from above
- RX XR2: out down from above
- light switch: out down from above
- ESC cap: out down from above
- power board: out down from above (after FC)
- FC: out down from above

Repo screw probe (`duet/overseer/screws.py` on `bench_assembly.json`): 14 of 14 (stack pads 4 of 4, stack deck 1 4 of 4, FC stack 4 of 4, flow 2 of 2). Full results: `bench_screws.json`.

## Print

- `core_bench.stl`: PCTG (3D-Fuel Tough Pro), 18.8 g solid (M), about 9.8 g at 4 walls and 15 % gyroid (E), 111.5 x 62.0 x 19.0 mm, bed contact 1966 mm2, tree supports about 0.3 g (E), about 72 min (E), solid_check PASS.
- `stack_deck0.stl`: PCTG-CF (RANKI CF PCTG), 17.6 g solid (M), about 13.5 g at 4 walls and 40 % gyroid (E), 105.7 x 57.0 x 12.5 mm, bed contact 2311 mm2, tree supports about 0.9 g (E), about 66 min (E), solid_check PASS.
- `stack_deck1.stl`: PCTG-CF (RANKI CF PCTG), 20.5 g solid (M), about 15.2 g at 4 walls and 40 % gyroid (E), 102.5 x 63.0 x 6.0 mm, bed contact 4292 mm2, tree supports about 0.0 g (E), about 73 min (E), solid_check PASS.

Each is saved flat side down (its own -z face, as it sits in the drone). Two plates: the bench in PCTG; the decks in PCTG-CF (hardened nozzle).

Slicing prompt for the laptop:

```
Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git fetch, check out claude/duet-version-u2vinb (the Duet branch).
Parts: Overseer V2 core bench (the core's four pads) and the electronics stack's two decks (the real parts), folder duet/overseer/coupons/core_bench:
  core_bench.stl: PCTG (3D-Fuel Tough Pro), 111.5 x 62.0 x 19.0 mm, 4 walls, 15 % gyroid, about 9.8 g, support about 0.3 g (E)
  stack_deck0.stl: PCTG-CF (RANKI CF PCTG), 105.7 x 57.0 x 12.5 mm, 4 walls, 40 % gyroid, about 13.5 g, support about 0.9 g (E)
  stack_deck1.stl: PCTG-CF, 102.5 x 63.0 x 6.0 mm, 4 walls, 40 % gyroid, about 15.2 g, support about 0.0 g (E)
All three read solid_check PASS on these exact files.
Bambu Studio, A1 mini, hardened 0.4 nozzle, 0.20 mm layers, 5 top and 5 bottom layers. Import each file as saved (flat side down, do not re-orient). Tree(auto) supports 30 deg global, kept out of every hole. Two plates: the bench in PCTG, the two decks together in PCTG-CF.
Ctrl+R slice each plate; report time, filament g and support g per plate (the estimate is about 1.2 g of support in all; if a plate's support is over 25 % of its parts' mass, stop and tell Spark). Check these holes stay free of support: the bench's four Ø4.0 insert holes; deck 0's four Ø3.6 post bores, two Ø4.0 flow-boss holes and four Ø3.4 ear holes; deck 1's four Ø4.0 boss holes, four Ø2.9 standoff holes and every zip-tie slot.
Send to the A1 mini only after Spark says go.
```

## Regenerate

```
python3 duet/overseer/elec_stack.py     # the interface
python3 duet/overseer/core_bench.py     # this folder, the install check and the screw probe
```

Tags: M mesh (this build), C drawn, E estimate, spec maker datasheet.
