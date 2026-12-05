# Choices to redo (Spark's rule, 4 Dec: research plus a broad tested comparison for every choice)

Source: a read-only audit of the branch, 4 Dec, 20:55Z. The rule is in duet/SPEC.md section 0. Ranked by impact on mass, landing
and crash. A "dep" item changes the frame for other parts.

| # | Choice | Was compared | Redo field | Cost | Dep |
|---|---|---|---|---|---|
| 1 | Landing and crash model and its failure values (quasi-static, carbon never fails, glue 10 MPa where research rule 26 says 4, layer factors, case set, x1.5 impact rate) | one model, never calibrated | quasi-static vs dynamic with damping; rods able to fail; glue 4/6/8/10; tilt 10-45; rate 1.0-2.0; calibrate on pull, bend and drop coupons | medium + coupons | yes, all |
| 2 | Overseer cage layout and member sizes | 2 (v5 vs dome-first; all 6x4 vs 3 mm cage); member search parked | member-by-member search (3 mm / 6x4 / none) + 4-6 whole layouts | heavy | yes |
| 3 | Cage-to-core joint (rigid epoxied sockets, both drones) | soft core mount (the research lead) never modelled | rigid; soft core mount at 3-4 stiffnesses; soft arms; soft feet; boots | heavy | yes |
| 4 | Socket depth and wall | 1.0 vs 1.5 x depth; wall 2.0 vs 3.0 once; model ignores the wall | depth 2d-6d, wall 2-4 (3 mm) / 2-6 (6x4) per member, collar model that sees the wall, keyed sockets | medium + coupons | yes |
| 5 | Bumpers: shape, infill, 8 feet, tops (Overseer 8, after Spark's "i dont see the point of the top bumper"), pedestal, M3 hold | mostly 2 each | in progress (shape x infill study) | heavy | yes |
| 6 | Overseer core height and layout (core +10, Pi turned, shelf) | 2 (core up vs nose forward) | core height 0-20 in 5 steps vs pack, L2, nose; one-piece vs split | heavy | yes |
| 7 | Scout cage member pattern | 2-4 per step (the body shape had 14) | member search on the taper box + 3-4 roof patterns | heavy | yes |
| 8 | Node, core and pod material (PCTG vs PCTG-CF) | none in the model | per part with a toughness term + layer coupon | light + coupons | partly |
| 9 | Pack carrier and straps | one each | 1-3 straps, 20/25 mm, across/along, buckle, retainer, tray vs rail | medium | Overseer yes |
| 10 | Wall band at CG height (Scout off, Overseer never tried) | Scout 3, Overseer 0 | 3-4 band forms per drone | medium | yes |
| 11 | Topology setups (grid, volume, room rules, cases, acceptance) | one value each | room field (running on node B1), grids, volumes, case sets | heavy | no |
| 12 | Lidar guard and nose | several shapes, 1-3 per detail | in progress | medium-heavy | partly |
| 13 | Overseer head mount ties | 1-2 | 4-6 head supports on L2 mode, nose crash, landing | medium | partly |
| 14 | Motor mounting | 1 each | plate vs direct, screws, inserts vs nuts, engagement | light-medium | no |
| 15 | Carbon section outside the main searches; tube modulus 120 GPa unmeasured | 1-3 | fold into 2 and 7; 3-point bend test | medium | via 2, 7 |
| 16 | Electronics arrangement | 1 alternative each | 3-4 core packings per drone | medium | partly |
| 17 | Overseer camera placement and plates | 1 | 3-4 placements per camera | light-medium | no |
| 18 | Socket finish (lead-in, vent, teardrop) | 1 each | coupon matrix | light | no |
| 19 | Electronics fasteners (self-tap pilots, zip ties) | 1 each | coupons | light | no |
| 20 | Lights switching | 2 | switch, FC output, relay | light | no |

Done: 1 (4 Dec, duet/LANDING_MODEL.md: dynamic with damping, confirmed, DEFAULT; Scout V2 worst 23 cm, Overseer 17, F); 5 (4 Dec,
shape x infill study, duet/bumpers/STUDY.md; both picks hold on the new model, within its 10 % resolution, so the drop coupons decide).
Order after item 1 (DEFAULT, 4 Dec): 12 (running), then 4 with 18 on the Overseer bottom ring first (its glue B7-B0 governs on a
20 deg tilt), then 2, 3, 6, 7, 15 as one system search per drone (no rod breaks first, so no strength rise for its own sake; the
Scout's searches carry the tail-first slap case, its head boom joint CH-HB governs), then 8 (the layer factor moves the Scout
7.5 to 51 cm), 9 (the pack strap is the Overseer's second limit), 10, then 13, 14, 16, 17, then 11 benchmarked with the slap case
(node room field running). Every pick from here is confirmed with `--model v2`.
Already broad (keep, write up method and sources): Scout body shape (14), feet angle (6), selective depths and print directions,
Overseer LAND_SEC (7), rear camera probe fix (5), the bumper research's 8 landing variants.
