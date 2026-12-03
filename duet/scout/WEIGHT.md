# Duet Scout weight pass (2 Dec; box pass, feet, sunk domes, the strap and merged rods 3 Dec)

Spark's order: weight and hover time first, then little prop-wash blockage, then crash survival, with each cut's crash cost shown. Then: keep the TPU crush domes and size the cage for occasional collisions under a speed limit. Then: the research carbon pick and a fast battery swap. Then: the top pass, the whole cage (count the domes as protection, fewest members below the props), and the materials (PCTG-CF, foaming TPU) thinned as far as the checks allow.

Every row is built by `duet/scout/design.py` with `DUET_LADDER=<n>` (the first n steps on; the final build is all fifteen, `DUET_LADDER=10` the keel build). Every row was rebuilt on the merged materials lib (PCTG 1.21), so the baseline reads 822.1 g here, against 826.5 on the old density. Numbers come from the frame model (`duet/tests/run_struct.py --wash`, using T7 downwash measured on the same build). The rows, the reference tries included, are in `weight_ladder.json`, which the page reads. What left the 826 g build, item by item with grams and why, is in `removed.json` (109 items: 76 to step 10, 137.4 g of nodes, members and parts; 33 in the box pass, 45.6 g).

## Ladder

| Step | Mass g | Change g | Hover min | Wash % (below / above) | T4 worst / mean / corner / top m/s | First mode Hz | T3 worst | Cage g | Kept |
|---|---|---|---|---|---|---|---|---|---|
| Baseline (826 g build, domes on) | 822.1 | | 4.95 | 6.88 (5.79 / 1.09) | 3.02 / 3.32 / 2.55 / 3.09 | 155.9 | 0.68 | 292.1 | start |
| Domes dropped (reference) | 750.3 | -71.8 | 5.67 | 6.56 | 1.67 / 1.94 / 1.51 / 1.83 | 164.6 | 0.91 | 220.1 | no, Spark keeps the domes |
| 1 Slim nodes: 2.0 walls, no hub over the collars | 794.9 | -27.2 | 5.21 | 6.78 | 3.07 / 3.38 / 2.56 / 3.14 | 157.0 | 0.67 | 264.6 | yes |
| 2 Cage v2: one roof hub, pods in the floor | 720.7 | -74.2 | 6.22 | 4.19 | 1.50 / 3.52 / 1.52 / 1.50 | 82.1 | 1.08 | 224.3 | yes |
| 3 Lighter pods and parts | 708.4 | -12.3 | 6.41 | 3.83 | 1.50 / 3.44 / 1.52 / 1.50 | 82.7 | 1.07 | 224.7 | yes |
| 4 Cage tune: taller hub with its own dome, side diagonals | 712.2 | +3.8 | 6.37 | 3.72 | 3.19 / 3.66 / 2.85 / 3.40 | 189.5 | 0.95 | 224.3 | yes |
| 5 Carbon tube 3.175 x 1.83, 2.0 socket walls | 696.2 | -16.0 | 6.56 | 3.94 | 2.96 / 3.68 / 2.74 / 3.38 | 189.3 | 0.80 | 208.8 | yes (2.0 round every bore, DEFAULT) |
| Same tube on 3.0 socket walls (reference) | 744.5 | +48.3 vs 5 | 5.95 | 4.09 | 3.10 / 3.50 / 2.65 / 3.41 | 186.5 | 0.86 | 244.5 | no, 48 g for a boss rule meant for counterbores and access cuts |
| 6 Fast swap: snap-latch cartridge, panel XT60 | 714.8 | +18.6 | 6.31 | 4.07 (3.68 / 0.40) | 2.80 / 3.45 / 2.51 / 3.30 | 189.5 | 0.83 | 208.7 | yes |
| 7 Top square: corner nodes and domes, mid nodes, 7 spokes, hub 60 up | 696.3 | -18.5 | 6.62 | 3.33 (3.23 / 0.10) | 2.78 / 3.04 / 2.57 / 3.05 | 191.2 | 0.71 | 190.7 | yes, Spark's top pass |
| 8 Keel back: rear keel nodes and domes behind the rear discs | 697.0 | +0.7 | 6.69 | 2.48 (2.37 / 0.10) | 2.80 / 3.05 / 2.61 / 3.05 | 156.3 | 0.71 | 191.1 | yes |
| 9 Materials: PCTG-CF pods, foaming TPU domes printed unfoamed | 698.1 | +1.1 | 6.68 | 2.48 | 2.80 / 3.08 / 2.61 / 3.04 | 156.2 | 0.71 | 191.1 | yes, Spark's materials |
| 10 PCTG-CF pods thinned: pad 4.0 to 2.5 (the keel build) | 694.9 | -3.2 | 6.72 | 2.44 (2.33 / 0.10) | 2.80 / 3.12 / 2.62 / 3.05 | 156.7 | 0.70 | 191.2 | yes |
| 11 Box case, no keel (Spark 3 Dec): bottom ring under the pack, sides tapered 12 in, nose node out at x 156 under the camera, flat roof | 678.1 | -16.8 | 6.96 | 2.45 (2.12 / 0.33) | 3.14 / 3.40 / 2.77 / 3.32 | 161.8 | 0.76 | 161.6 | yes, Spark's box pass |
| 12 Bottom domes as feet (Spark 3 Dec): the bottom ring's domes 75 deg down, a 15 deg outward splay | 677.5 | -0.6 | 6.97 | 2.45 (2.12 / 0.33) | 3.16 / 3.40 / 2.77 / 3.32 | 161.9 | 0.84 | 161.1 | yes, Spark's feet |
| 13 Domes sunk into the nodes (Spark 3 Dec): every dome and seat half its height into its node, the nodes pulled in | 668.6 | -8.9 | 7.10 | 2.47 (2.10 / 0.37) | 3.01 / 3.32 / 2.79 / 3.27 | 162.4 | 0.79 | 152.3 | yes, Spark's sunk domes |
| 14 Pack on a velcro strap, slides in from below (Spark 3 Dec): the cartridge gone, a tray in the core's underside, one 20 mm strap | 657.9 | -10.7 | 7.26 | 2.51 (2.14 / 0.37) | 3.05 / 3.34 / 2.83 / 3.29 | 161.7 | 0.77 | 152.3 | yes, Spark's strap |
| 15 Short rods merged into printed bodies (Spark 3 Dec): the roof hub prints with the core on two 8 x 8 bars (final) | **660.6** | +2.7 | **7.21** | **2.51 (2.14 / 0.37)** | **3.06 / 3.37 / 2.86 / 3.43** | 155.2 | 0.76 | **146.5** | yes, Spark's merge |
| Same, 6 x 6 ties (reference) | 658.3 | -2.3 vs 15 | 7.25 | 2.51 | 2.58 / 3.26 / 2.58 / 2.58 | 149.0 | 0.73 | 146.5 | no, the top hit buckles a tie |
| Dome-first concept (reference, beside 10) | 645.6 | -49.3 vs 10 | 7.50 | 2.11 (2.00 / 0.11) | 2.57 / 3.29 / 2.79 / 3.29 | 99.3 | 0.66 | 142.7 | no, shell open, probes reach the props, prop keep-out 6.75 |

Final against the baseline: 161.5 g lighter, hover 4.95 to 7.21 min (+46 %), thrust blocked 6.88 to 2.51 % (below the discs 5.79 to 2.14, above 1.09 to 0.37), T4 worst 3.02 to 3.06 m/s, mean 3.32 to 3.37, worst corner 2.55 to 2.86, top 3.09 to 3.43. The first elastic mode is 155 Hz (156 before), the camera mount 162 Hz.

**Print layers (3 Dec).** Every number in this table is without the frame model's print-layer rule, as the baseline was run. With it on (`duet/tests/layers.py`: each printed part's sockets and bars take the between-layer strength along its own build direction) the final build reads T4 2.41 / 2.98 / 2.86 / 3.02 and T3 0.76 (step 14: 2.51 / 3.04 / 2.83 / 2.91, 0.77; step 13: 2.47 / 2.99 / 2.79 / 2.89, 0.79): the worst becomes the straight-down hit, the rear arm socket on the core (P3-CS3) bending across the core's layers. Every printed part stays under 1 between its layers (worst the core, 0.36, `duet/results/layers_scout.json`). The merge (step 15) costs that worst 0.10 m/s (below).

Cage (nodes, cage rods, domes): 292.1 to 146.5 g (191.2 at step 10; the roof hub counts with the core from step 15), under Spark's 199 g. That is 22.2 % of the take-off mass, against the research's 20 % (about 136 g) target (`duet/research/cage_structure.md`). Only the dome-first concept reaches it, and it fails the gates (below).

## Merged rods (Spark 3 Dec)

**Method.** `duet/scout/rodspan.py` measures every carbon member's exposed length on the posed meshes of the step 14 build (centre to centre, less what either end's printed body holds, M). Under the 33 mm break-even (a 3 mm rod and its two sockets weigh the same as a 6 x 6 PCTG strut there) are only the roof hub's two ties to the core: R0-CR0, 13.4 mm exposed, and R0-CR2, 17.2. Every rod under 50 mm exposed was looked at (`duet/results/scout_merged_rods.json`, "kept"):

| Rod | Exposed mm | Merged? | Why |
|---|---|---|---|
| R0-CR0, R0-CR2 (roof hub to core) | 13.4, 17.2 | yes | the hub prints as part of the core |
| CH-HB, CB0-HL, CB3-HR (core to head frame) | 33.1, 46.5 | no | 226 mm as one print, over the 180 bed |
| P1-CS1, P2-CS2 (rear arms) | 35.6 | no | core in PCTG, pod in PCTG-CF |
| B3-CQ, B3-CQr (rear ties) | 42.7 | no | 200 mm as one print, and B3 is a foot |

**Merged body.** The roof hub R0 (its spoke sockets and its 17.5 mm dome seat) prints with the core, on two 8 x 8 PCTG bars up from the core's tie bosses (35.6 and 47.2 mm node to node, no sockets, no epoxy). The core is now 163.5 x 79.6 x 81.0 mm, 68.6 g, solid gate PASS, printed floor down like before. The tie bosses moved up (CR0 z 2 to 12, CR2 8 to 12) so the front bar clears the FC (2 mm). The hub's dome is still the drone's highest point and takes the top hit first (3.02 m/s with the layer rule, the head boom fails first).

**Section.** A 6 x 6 bar has a third of the tube's bending stiffness (EI 186 against 555 N mm² x 1e3): the top hit buckles R0-CR2 at 2.58 m/s. 8 x 8 (EI 588) gives it back: top hit 3.29 to 3.43.

**Grams: +2.7** (657.9 to 660.6): core +9.5 (the hub and the bars), node R0 -5.8, carbon -0.6, epoxy -0.3 (four socket ends). Two carbon rods fewer (64 to 62).

**Crash cost.** Without the layer rule every T4 number rises: +0.01 / +0.03 / +0.03 / +0.14 m/s, T3 0.77 to 0.76. With it the straight-down hit falls 2.51 to 2.41 m/s (P3-CS3, the rear arm socket on the core). A printed tie is about 6 x softer along its length than the carbon tube (EA 110 against 661 kN), so less of the core's load goes up through the roof and more through the arms. The first mode falls 162 to 155 Hz (the hub on its softer ties). The two carbon ties back (`DUET_LADDER=14`) buy the 0.10 m/s back for 2.7 g less.

## Strap (Spark 3 Dec)

Spark: "also for the battgeries lets just make it use a valcro streap and slide in from under".

**Mount.** The snap cartridge, its cone, keepers, holder and guide fins are gone. The pack slides straight up into a tray printed into the core's underside: four corner guides 12 deep (a side and an end flange each, 1 mm lead-ins) locate it, three cross bars are its ceiling (a 1 mm anti-slip strip under them), and one 20 mm hook-and-loop strap runs lengthwise round it: over the bars in a channel between two ribs (y 12 to 15 a side, clear of the rear arm sockets' hubs), down both end faces, under the pack, closed on itself with 150 mm of overlap. A strap across the pack would meet the rear arm sockets. The panel XT60E1-M stays, facing down under the core's front floor (x 16.5, its pins clear of the front frame's bottom bar); the pack's plug comes off it first. The rear tie nodes CQ now stand on 8 x 8 lugs off the core's rear face, and the light switch moved 2.5 mm out to clear them.

**Pack size.** Spark measured the Zeee 4S 1500 120C at 70 x 32 x 33 mm and 165 g (`nox/dimensions.md` A, P); those stand. Its Amazon listing gives 70 x 35.5 x 36.5 (L x W x H, +-2) and 176.7 g, the taller side as the height, so the cartridge's 33 wide, 32 tall was likely swapped: the tray takes the pack 32 wide and 33 tall. The side guides stand 37.5 apart, the listing's 35.5 + 1 a side, so a pack up to the listing still slides in: its box slides in with 1.0 mm a side, drops out with 16.45 mm clear, and its bottom stands 13.6 mm over a flat floor on the feet (`swapcheck.json` "envelope"). The measured pack has 2.75 a side, held by the strap's preload on the strip; a taller pack only takes more strap. Coupon 06 (`duet/scout/coupons/06_strap_tray_xt60.stl`: the tray's front end, the channel and the XT60 panel plate, 8.7 g, solid gate PASS) checks the slide-in, how much the pack moves once strapped, and the strap through the channel. The cartridge's six coupons (old 06 to 11) are gone; the set is 01 to 09.

**Load.** The frame model holds the pack rigidly (its springs act both ways); up and sideways the tray holds it, down only the strap does. So the strap's load in a case is the seat's force times the share of the case's direction that throws the pack down (`duet/scout/packmount.py`, E): 11 N in the worst 6 g landing (under the 60 N hand-cinched preload: no stretch), 62 N in the worst 35 g case, 296 N in the worst 3 m/s hit, 252 N at the frame's own failure. The closure holds about 420 N (E: two strands, 2 x 15 cm each at 7 N/cm², the low end for worn nylon hook-and-loop), so it runs at 0.60 to 0.70 of that with about 1 mm of stretch: the frame fails before the strap lets go.

**Swap.** By hand, no tools: pull the XT60 down, peel the strap's tail and the pack drops into the hand; push the new one up between the guides, wrap, press and plug in (E: about 20 s, against 5 to 10 s for the cartridge). The box's swap arm cannot work a strap.

**Grams: -10.7** (668.6 to 657.9): pack cartridge -17.0, core +5.3 (the tray in place of the holder, keepers and fins), anti-slip strip +1.0 (E). The pack mount alone 36.8 to 26.7 g.

**Checks.** Every gate passes. Frame model 3.05 / 3.34 / 2.83 / 3.29 m/s (+0.04 / +0.02 / +0.04 / +0.02 against step 13), T3 0.77; with the layer rule 2.51 / 3.04 / 2.83 / 2.91. The pack stands 1 mm taller (33 against 32): cage first 18.1 to 17.1 mm, probe margin 5.66 to 4.24 mm (the pack), thrust blocked +0.04 pp. Results: `duet/results/scout_pack_mount.json`.

## Domes sunk (Spark 3 Dec)

Spark: "i also feel like the bumpers stick out too much, no way thats optimal, lets test different orientations to see whcih is better i think we should make rods shoprter and the numper sink into the nodes more if you know what i mean".

**Method.** `duet/scout/domestudy.py` builds each try with `shapes.py` (frame model, downwash, the T6 gates, the sensors, the stance) and adds how far each crown stands proud: past the tube line (the hull of the cage node centres less a rod's radius) and past its own node's hub, M from the posed meshes. The bottom ring stays the feet (75 down) in every try. Sinking moves the dome and its seat in along the dome's axis by a share of the dome's height (crown to the seat's apex); the node's collars and rods cut slots up into the dome, open at its foot, so it still slides on (`DOME_SINK`). The rows: `duet/results/scout_domes_study.json`, and `weight_ladder.json` ("domes pass").

| Try | Mass g | Hover min | T4 worst / mean / corner / top m/s | T3 | Proud of the tube line / of the node mm | Crush stroke mm | Side-down hits on a cap % | Size mm |
|---|---|---|---|---|---|---|---|---|
| Step 12 (centred on the node) | 677.5 | 6.97 | 3.16 / 3.40 / 2.77 / 3.32 | 0.84 | 18.4 / 16.3 | 7.7 to 10.4 | 81 | 343 x 336 x 141 |
| Top ring on the cage's surface normal | 677.6 | 6.97 | 3.17 / 3.40 / 2.76 / 3.32 | 0.84 | 18.4 / 16.3 | 7.7 to 10.4 | 81 | 343 x 336 x 141 |
| Snapped to the nearest main direction | 674.0 | 7.02 | 3.28 / 3.56 / 2.75 / 3.42 | 0.85 | 18.4 / 16.3 | 7.7 to 10.4 | 29 | 340 x 336 x 139 |
| Top ring straight up | 672.3 | 7.04 | 1.40 / 2.86 / 1.00 / 3.19 | 0.89 | 18.4 / 16.3 | 7.7 to 10.2 | 28 | 336 x 328 x 141 |
| Sunk 1/3 | 671.9 | 7.05 | 2.90 / 3.35 / 2.77 / 3.30 | 0.81 | 16.6 / 12.9 | 7.7 to 10.4 | 81 | 340 x 332 x 136 |
| Sunk 1/2 | 669.5 | 7.09 | 2.99 / 3.36 / 2.78 / 3.28 | 0.79 | 15.9 / 11.2 | 7.7 to 10.4 | 81 | 338 x 330 x 133 |
| Sunk 2/3 | 667.6 | 7.11 | 2.80 / 3.29 / 2.62 / 3.28 | 0.77 | 15.3 / 9.5 | 7.0 to 9.5 | 81 | 337 x 328 x 131 |
| **Sunk 1/2, nodes pulled in (pick)** | 668.6 | 7.10 | 3.01 / 3.32 / 2.79 / 3.27 | 0.79 | 15.9 / 11.2 | 7.7 to 10.4 | 81 | 336 x 326 x 130 |

**Orientation.** The cage's surface normal is within 4 deg of the axes the domes already had: the same numbers within 0.01 m/s. Snapping them to the nearest main direction saves 3.5 g of cap and reads better in the frame model, but its dome law is the same in every direction, and a hit 10 to 50 deg below the horizontal then meets a bottom dome on its cap in 29 % of directions, not 81: the rest land on a rim. Straight up leaves the top corners to the rods (corner hit 2.77 to 1.00 m/s). The current orientation stays.

**Depth.** Sinking costs no stroke while the node's hub stays under the seat's apex: 1/3 and 1/2 keep the full 7.7 to 10.4 mm of crush, 2/3 lifts the hub over the apex and takes 0.7 mm (corner hit 2.77 to 2.62 m/s). Half the height is the deepest that keeps it, and takes 5.1 mm off how far each crown stands past its node (16.3 to 11.2) and 8 g of dome and seat.

**Shorter rods.** With the domes in, the nodes come in until the 12 mm prop keep-out binds (it reads 12.45): top square 148 to 146, top ring z 43 to 40, bottom ring 136 to 134. The cage rods lose 114 mm (1.0 g), the drone ends 336 x 326 x 130 mm (6 x 10 x 11 smaller), the footprint 296 x 274 mm and the tip-over angle 67.1 deg.

**Pick: sunk 1/2, nodes pulled in.** Against step 12: -8.9 g, hover 6.97 to 7.10 min, T4 -0.16 / -0.08 / +0.03 / -0.05 m/s (the worst is still the rear face hit on the tie B3-CQr), T3 0.84 to 0.79, camera 24.9 to 20.8 mm inside the hull (optical flow 52.0 to 47.1), the ball 103 mm, cage first 18.1 mm. Two side nodes (B1, B5) print with full collars from the hub (+0.15 g each): there the sunk seat's ring closed a pocket under two socket necks that the solid gate reads as a sealed void.

## Feet (Spark 3 Dec)

Spark: "right now the bottom bumpers contact the ground in a way that i dont think is optimal so for the bottom ones lets orienate them in a way where they are like the feet on the drone".

**Method.** `BOX down` sets the bottom ring's dome axis below the horizontal (45 at step 11). Each angle is a `shapes.py` row (`weight_ladder.json`, "feet pass"), measured as the box pass rows plus `swapcheck.py`'s stance (the domes within 0.5 mm of a flat floor, the footprint, the tip-over angle pack in), the floor contact on each foot (how far off its crown, and the crush before the contact patch leaves the cap), the 6 g landing (`landing_util`), the frame model's side, flat-drop and bottom-corner hits, and `domefirst.py` (over 4000 hit directions, which part a hit meets first, and whether a dome is met on its cap or on its rim). A flat drop's crush per foot (the 8 sharing it, from the dome's law, E): 1.2 mm at 1 m/s, 2.3 at 2, 3.6 at 3.3.

| Bottom domes' axis below the horizontal | Mass g | Hover min | T4 worst / mean / corner / top m/s | Side / flat drop / bottom corner m/s | T3 | Floor off the crown deg | Crush on the cap mm | Side-down hits on a cap % | Camera inside mm | Ball mm |
|---|---|---|---|---|---|---|---|---|---|---|
| 45 (step 11) | 678.1 | 6.96 | 3.14 / 3.40 / 2.77 / 3.32 | 3.14 / 3.29 / 2.96 | 0.76 | 45 | 0.2 to 0.7 | 100 | 25.6 | 89 |
| 60 | 677.9 | 6.96 | 3.15 / 3.40 / 2.77 / 3.32 | 3.15 / 3.29 / 2.98 | 0.80 | 30 | 1.6 to 2.7 | 100 | 25.5 | 94 |
| **75 (pick)** | 677.5 | 6.97 | 3.16 / 3.40 / 2.77 / 3.32 | 3.16 / 3.29 / 2.98 | 0.84 | 15 | 4.0 to 5.9 | 81 | 24.9 | 103 |
| 80 | 676.8 | 6.98 | 3.17 / 3.40 / 2.77 / 3.31 | 3.17 / 3.29 / 2.97 | 0.85 | 10 | 4.0 to 7.1 | 67 | 24.7 | 106 |
| 85 | 675.4 | 7.00 | 3.27 / 3.52 / 2.77 / 3.31 | 3.33 / 3.29 / 2.98 | 0.85 | 5 | 4.0 to 7.4 | 46 | 24.4 | 108 |
| 90 | 674.2 | 7.02 | 3.27 / 3.53 / 2.77 / 3.30 | 3.34 / 3.29 / 2.99 | 0.86 | 0 | 4.0 to 8.0 | 28 | 24.1 | 108 |

**What does not change.** At every angle all 8 feet touch a flat floor within 0.5 mm, the footprint is 300 x 281 mm and the tip-over angle 65.8 deg pack in: a sphere's lowest point is R under its node whatever its axis, so the contact points stay put. The 6 g landing reads 0.118 of capacity at every angle, the optical flow's field stays 32 deg clear, the swap path 14.8 mm clear, and a crush dome meets every hit direction first.

**What does.** Where the floor meets the cap. At 45 the floor is 45 deg off each crown, 8 to 15 deg inside the cap's edge: 0.2 to 0.7 mm of crush before the contact runs off the cap and onto the dome's chamfer and its node, less than a 1 m/s landing crushes. At 75 the floor is 15 deg off the crown: 4.0 to 5.9 mm on the cap, past the 3.6 mm a 3.3 m/s flat drop crushes. Turning further down buys more crown-on stroke but turns the domes away from side hits: a hit 10 to 50 deg below the horizontal meets a bottom dome on its cap in 81 % of directions at 75, 67 at 80, 46 at 85 and 29 straight down (the rest on its rim, where the chamfer and the node take it).

**Pick: 75, a 15 deg outward splay.** Spark's order puts weight first, and straight down is 3.3 g lighter with 0.11 m/s more T4 worst. The grams are smaller caps: pointing straight down brings each axis nearer the collars of the rods that run down to the ring, so the half-angles shrink (60 to 53 deg at the corners, 52 to 37 at the side mids), which also takes cover away from side hits. But the frame model's dome law is the same in every direction, so its side-hit gain at 85 and 90 is a hit that lands on a rim. 75 is the angle where the flat drop stays on the cap (4.0 mm against 3.6) and side-down hits mostly do too. Against step 11: -0.6 g, hover +0.01 min, T4 +0.02 / +0.00 / +0.00 / -0.00 m/s, T3 0.76 to 0.84 (R0-T6, the corner hit on UB7 alone), camera 25.6 to 24.9 mm deep and the ball 89 to 103 (B7's dome turns down out from under the camera's window).

## Box pass (Spark 3 Dec)

Spark: "is scout version final still looks very heavy if we can get rid of that bottom part and have the shape be more rectangular like the overseer to save weight thats fine too no need for taper unless it saves weight"; "i want the cameras to be within the cage so during a collision its not the first thing that hits"; "i want the shae to be justified so nothing is set in stone just whatever is moist friendly towards our goals"; and of the head, "wtf is that cone shaped head".

**Method.** Every shape is a flag on `design.py`: `DUET_SHAPE` (keel, box, taper, box0), `DUET_ROOF` (cone 60 up, lowhub 25, flat 0) and `DUET_P` for one key. `shapes.py` runs each through the T6 gates, T7 downwash, the frame model (T1 to T5), `duet/tests/inside.py` (camera and flow depth inside the hull, `duet/results/sensors/shape_scout_<key>.json`), `swapcheck.py` (drop path and feet) and the ball probe (the largest ball that reaches the camera; smaller is better). T8 (solid gate, 180 bed) runs on the kept build. Pick order: weight and hover, then thrust blocked, then crash (T4 worst / mean / corner / top), then sensor views. Only a build that passes every gate, T3 ≤ 1 included, can be picked. All 61 rows are in `weight_ladder.json`, each with its `shape`, `roof`, gates, its numbers against the pick and the env that rebuilds it. The main ones:

| Variant | Mass g | Hover min | Wash % (below / above) | T4 worst / mean / corner / top m/s | First mode Hz | T3 | Cage g | Camera inside mm | Ball mm | Gates |
|---|---|---|---|---|---|---|---|---|---|---|
| Keel (step 10, cone) | 694.9 | 6.72 | 2.44 (2.33 / 0.10) | 2.80 / 3.12 / 2.62 / 3.05 | 157 | 0.70 | 191.2 | 22.7 | 68 | pass |
| Box, ring at z -40 under the pods (first cut, cone) | 658.4 | 7.20 | 3.00 (2.90 / 0.10) | 2.25 / 2.82 / 2.78 / 3.56 | 171 | 2.81 | 152.1 | 23.0 | | fail: the pack hangs 15 under the ring, probes reach it; T3 2.81 |
| Box, vertical sides (ring 148), flat roof | 680.2 | 6.93 | 2.48 (2.15 / 0.33) | 2.55 / 3.20 / 2.76 / 3.38 | 161 | 0.84 | 163.1 | 23.0 | 111 | pass |
| Taper, ring 142 (a) | 679.7 | 6.93 | 2.49 (2.16 / 0.33) | 3.11 / 3.40 / 2.78 / 3.34 | 162 | 0.88 | 162.5 | 18.9 | 120+ | core neck (a) |
| Taper, ring 137 (a) | 678.6 | 6.95 | 2.47 (2.14 / 0.33) | 3.18 / 3.43 / 2.79 / 3.31 | 163 | 0.91 | 161.7 | 15.5 | 120+ | core neck (a) |
| Taper, ring 136, nose node on the ring (x 136), flat roof (the first pick) | 677.5 | 6.97 | 2.43 (2.10 / 0.33) | 3.15 / 3.42 / 2.79 / 3.31 | 163 | 0.92 | 161.1 | 14.8 | 120+ | pass |
| Taper 136 (nose on the ring), 60 mm cone | 679.5 | 6.96 | 2.19 (2.09 / 0.10) | 2.22 / 2.91 / 2.59 / 3.01 | 173 | 1.14 | 162.2 | 14.8 | 120+ | fail: T3 1.14 |
| Taper 136 (nose on the ring), low hub (25) | 678.0 | 6.98 | 2.30 (2.09 / 0.21) | 2.99 / 3.31 / 2.80 / 2.99 | 171 | 1.02 | 161.3 | 14.8 | 120+ | fail: T3 1.02 |
| Taper 136, nose bottom node at x 148 | 677.8 | 6.96 | 2.44 (2.11 / 0.33) | 3.16 / 3.39 / 2.77 / 3.32 | 162 | 0.81 | 161.4 | 23.0 | 112 | pass |
| **Taper 136, nose bottom node at x 156, flat roof (pick)** | **678.1** | **6.96** | **2.45 (2.12 / 0.33)** | **3.14 / 3.40 / 2.77 / 3.32** | 162 | 0.76 | **161.6** | **25.6** | **89** | **pass** |
| Box, rear ties on a lug at y 18 (b) | 683.7 | 6.83 | 2.92 (2.59 / 0.33) | 2.54 / 3.20 / 2.75 / 3.38 | 161 | 0.84 | 162.7 | 23.0 | 111 | pass |
| Box, brow at z 26 over the camera (b) | 684.0 | 6.83 | 2.92 (2.59 / 0.33) | 2.63 / 3.22 / 2.76 / 3.41 | 154 | 1.28 | 163.1 | 23.0 | 80 | fail: T3 1.28, a rod 9.6 from a disc band |
| Box, brow at z 18, squares 152 (b) | 686.1 | 6.80 | 2.95 (2.62 / 0.33) | 2.47 / 3.18 / 2.71 / 3.51 | 152 | 1.42 | 164.8 | 27.0 | 50 | fail: T3 1.42, a rod 7.3 from a disc band |
| Box, no rear ties | 667.6 | 7.14 | 2.21 (1.88 / 0.33) | 1.79 / 2.63 / 2.48 / 2.84 | 92 | 0.68 | 158.6 | 23.0 | 111 | fail: first mode 92 Hz, fit 1 mm³ |

(a) Built with the rear core-tie nodes at y 10 and the keel's tie lugs still on the core. The solid gate, run on taper 136 built that way, reads a neck at that node: it hangs on the 3.0 holder plate alone. The pick moves the node to y 13, where it fuses into the rear keeper's 3.5 post, and drops the lugs: 678.3 to 677.5 g at 136, frame numbers unchanged (T4 worst 3.15 both). Every y 10 row has the same core node, so none of them can be picked as built.
(b) An earlier round on the keel's lugs and other tie places, kept for the tie and brow comparisons.

**Body: taper 136, nose node at x 156, by number.**
- **Against the keel:** -16.8 g, hover +0.24 min, thrust blocked 2.44 to 2.45 % (below the discs 2.33 to 2.12, above 0.10 to 0.33), T4 +0.34 / +0.28 / +0.15 / +0.27 m/s, first mode 157 to 162 Hz, cage 191.2 to 161.6 g. It wins on weight, hover and crash and gives 0.01 pp of thrust. The camera goes 22.7 to 25.6 mm deep; the ball goes 68 to 89.
- **Against the box with vertical sides:** -2.1 g, hover +0.03 min, blocked -0.03 pp, T4 worst +0.59 (2.55 to 3.14), mean +0.19, corner 0.00, top -0.06. Spark's "no need for taper unless it saves weight": it saves 2.1 g and lifts the worst hit. The camera is 2.6 mm deeper and the ball 89 against 111.
- **Taper depth:** rings 142, 137 and 136 read 679.7, 678.6 and 678.3 g built as (a), each one lighter. 132 to 135 leave a sealed sliver in the T0 and T2 seats (the seat builder refuses them); 131 puts a cage rod 11.99 mm from a disc band (rule 12). 136 is the deepest that builds and passes.
- **The ring at z -40** (the first cut, 658 g) is the lightest box, but the pack hangs 15 mm under the ring and the probes reach it (-49.7 mm on every z -40 row). At z -58 the ring sits under the pack: its 8 domes are the feet (11.4 mm margin) and it is the swap opening (14.8 mm clear on the drop path).
- **Core ties:** every other place tried runs into a part (the XT60, cartridge or Radxa, 106 to 543 mm³) or passes at +5.6 to +8.0 g and +0.49 pp blocked (rear ties on a lug at y 18). With no rear ties the first mode is 92 Hz. With the arms off it is 31 Hz; side arms only, 81 Hz; 3 mm ties in place of 6 x 4, 64 Hz; the roof hub not tied to the core, 67 Hz. Two floor rods a pod in place of 3: corner 1.31 m/s, T3 3.47.

**Head: flat roof.** On the taper 136 body (nose on the ring):
- **60 mm cone:** +2.0 g, hover -0.01 min, blocked -0.24 pp (its spokes cross less of the discs: above 0.10 against 0.33 %), but T4 -0.93 / -0.52 / -0.20 / -0.30 and T3 1.14, a fail. It does not clearly win.
- **Low hub (25):** +0.5 g, hover +0.01 min, blocked -0.13 pp, T4 -0.16 / -0.11 / 0.00 / -0.32 and T3 1.02, a fail.
- **Flat** (the hub level with the top square, its dome on top) is the only head that passes T3 on a box body, at 0.23 pp more blocked above the discs. The cone and the low hub fail T3 on every box body tried (ring 148, ring 136, ring at z -40).

**Camera (Spark: inside the cage): the nose node at x 156.** On the plain taper the nose bottom node follows the ring in to x 136, behind the camera's front (x 145): the window under the camera opens, the camera sits 14.8 mm inside the hull and the largest ball that reaches the lens has no bound up to 120 (step 10: 22.7 and 68). `BOX x7` holds that one node out while the ring tapers: at 156 the camera is 25.6 mm deep and the ball 89, for +0.6 g, hover -0.01 min and T4 -0.01 / -0.03 / -0.03 / +0.01 against x 136 (within the 0.1 m/s that would have sent it to 148); at 148, 23.0 and 112 for +0.3 g. Spark asked (3 Dec) that the cameras sit inside the cage so a collision never hits them first, so 156 is the pick. The optical flow is 52.0 mm deep (step 10: 46.8). A brow over the camera brings the ball to 50 to 80 but puts a rod 7 to 10 mm from a disc band and fails T3.

**Crash cost against step 10:** +0.34 / +0.28 / +0.15 m/s, top +0.27. The worst hit is now the rear face (B3-CQr, the rear tie, at 3.14 m/s; the flat drop on the 8 bottom domes now 3.29); the worst corner is UT2 (T2-B3, 2.77); T3 worst 0.76 (R0-T6, Euler, a corner hit on UB7 alone).

**What left and what came in (step 10 to the pick, -16.8 g).** 33 whole items left, 45.6 g, in `removed.json`: the 4 keel nodes (20.7 g) and their 4 domes (7.6), 16 keel cage rods (11.4), the 8 keel ties to the core (3.6) and the single front top edge rod, split at the new nose mid M7 (2.2). The rest nets +28.8 g: the core +10.4 (43.4 to 53.8: the side-arm sockets, the tie nodes and the hub tie posts), the 6 core ties now 6 x 4 tube (8.7 g) and 4 side arms (2.2), the bottom ring's new rods, node M7 (1.6) and a bigger B3 (+2.7, the rear ties); less slimmer pods (-1.3), B7 (-1.8), top corners (-1.4) and epoxy (-2.2).

| Group | Step 10 g | Pick g | Change g |
|---|---|---|---|
| Cage nodes | 89.1 | 72.1 | -17.0 |
| Crush domes | 43.8 | 36.9 | -6.9 |
| Motor pods | 17.5 | 16.2 | -1.3 |
| Core and its swap parts | 70.3 | 80.8 | +10.5 |
| Cage rods | 58.3 | 52.6 | -5.7 |
| Ties, arms, epoxy | 17.8 | 21.3 | +3.6 |

The next gram is the core: +10.4 g came with the ties and arms that the box needs to hold the pods and the pack.

## Top (Spark: "the top looks super cluttered")

| | Nodes | Members | Nodes and domes g | Top tube g |
|---|---|---|---|---|
| Before (step 6) | 9 (8 ring + roof hub) | 16 | 63.4 | 20.9 |
| After (step 7) | 8 (4 corners, 3 mids, roof hub) | 14 | 45.0 | 20.9 |

Each close pair of top-ring nodes is one corner node with one dome on a 148 mm square, so the 4 short ring rods and 4 domes are gone. Mid nodes sit over the side and nose flats (none over the tail, the nose mid has the roof's 7th spoke) so the long square edges do not buckle; each mid has a post down to the flat below. The roof hub is 60 over the ring (was 40): the spokes run steeper and cross less of the discs. Thrust blocked above the discs: 0.40 to 0.10 %.

Tried and not kept (rows in the ladder): 4 spokes to one side of each corner pair (corner hit 2.51 to 1.9 m/s, T3 over 1, for 12 g); the hub 20 lower (more wash above); the square with no mid nodes (34 g lighter but T3 3.07, the long edges buckle, and roof cells open).

## Whole cage (Spark: "more rods above and below the props means less thrust"; count the domes)

- **Keel back (step 8).** The rear keel nodes and their domes move behind the rear discs (gap 61 mm), so no rear floor rod runs under a disc. Below-disc blockage 3.23 to 2.37 %. The pack and core moved with them (`CORE_X0` -52) so the cartridge and the panel XT60 still clear. The first mode drops 191 to 156 Hz (the core's pitch mode on the longer rear ties), still over 100.
- **Domes as protection.** Every dome is tried off in turn: off the side and rear flats (side hit 1.3 m/s), off the four top corners (corner hit 1.3), off the roof hub (top hit 1.7). Each is the member that takes its hit, so all 17 stay.
- **Below the discs.** The floor is the pods' own rod fans and the floor rods between the discs. 3 rods a pod (in place of 4 and 5) blocks less (1.57 %) but T4 falls to 1.45 m/s and T3 to 1.71; not kept.
- **Step 10 cage:** 78 members (65 cage rods, 10 ties, 3 head), 24 cage nodes, 17 domes. Below the discs 2.33 %, above 0.10 %.
- **Final cage (step 11, box pass):** 64 members (51 cage rods, 6 ties, 4 arms, 3 head), 21 cage nodes, 13 domes. Below the discs 2.10 %, above 0.33 %.

## Dome-first concept (Spark: "the bumpers fully taken advantage of")

Built beside the incremental cage (`DUET_DOME_FIRST=1`): domes only on the hit extremes (4 top corners, roof hub, the axis flats, the keel), each on a node with a short path into the core; the bottom ring on the axis nodes only, running through the pods; 3 floor rods a pod; a 140 mm top square.

| | Mass g | Cage g | Hover min | Wash below / above % | T4 worst / mean / corner / top | Members | Cage nodes | Domes |
|---|---|---|---|---|---|---|---|---|
| Step 10 (keel) | 694.9 | 191.2 | 6.72 | 2.33 / 0.10 | 2.80 / 3.12 / 2.62 / 3.05 | 78 | 24 | 17 |
| Dome-first | 645.6 | 142.7 | 7.50 | 2.00 / 0.11 | 2.57 / 3.29 / 2.79 / 3.29 | 62 | 21 | 13 |

It is 49 g lighter, blocks less and crashes about as well, but it fails the gates: the shell is open (57.7 %, its long floor cells between the pods), 4 probe rows reach a prop, a cage member is 6.75 mm from a prop band (rule 12), the light strip 9.18, the roof spoke's tie clips the panel XT60 (179 mm³), and its first mode is 99 Hz. Closing the shell takes chords under the discs (tried: wash rises to 3.3 %) or the chamfer nodes and 4-rod pods back, which turns it back into the incremental cage. So the incremental cage is kept; the concept stays in `design.py` for a later pass.

## Materials (Spark, 2 Dec)

| Material | Before (step 8) g | Final g | Parts |
|---|---|---|---|
| PCTG | 180.9 | 161.2 | cage nodes, core, hubs, cartridge |
| PCTG-CF (`pctg_cf`) | | 17.5 | 4 motor pods (pad and arm sockets) |
| TPU foam (`tpu_foam`) | | 43.8 | 17 crush domes |
| TPU 95A | 43.8 | | (the domes, before) |
| Carbon | 66.1 | 66.2 | |
| Epoxy | 12.6 | 12.6 | |
| Bought | 393.5 | 393.5 | |

- **Domes:** the same size (T and B R 20, rho 0.20 and 0.25; K and R0 R 17.5, rho 0.25). Foaming TPU is printed unfoamed (about 190 C, wall 1.20 g/cm³), which gives the same crush law as TPU 95A (E). Foamed, it would need a bigger dome for the same crush, so more grams. Lighter infill on the top corners (0.15) or R 17.5 top domes save 1.6 to 3 g but the corner hit falls to about 2.3 m/s; not kept.
- **Pods:** PCTG-CF is denser (+1.1 g as drawn) but stiffer, so the motor pad thins 4.0 to 2.5 (M2 x 5 screws): -3.2 g. No other part is below its check with CF.

## Crash cost of each kept step (T4 worst / mean / corner, m/s)

- **Slim nodes:** +0.05 / +0.06 / +0.01.
- **Cage v2:** -1.56 / +0.14 / -1.05. A top hit lands on the bare roof hub and buckles its two ties to the core.
- **Lighter parts:** 0.00 / -0.07 / 0.00.
- **Cage tune:** +1.69 / +0.22 / +1.33. A 17.5 mm dome on the roof hub takes the top hit.
- **Carbon tube:** -0.23 / +0.02 / -0.11.
- **Fast swap:** -0.16 / -0.23 / -0.23. About -0.14 of the worst is the floating seat given up.
- **Top square:** -0.01 / -0.40 / +0.06. The mean loses the up diagonals (3.74 to 2.78) that the octagon's close pairs used to split.
- **Keel back:** +0.02 / 0.00 / +0.05.
- **Materials and CF pods:** 0.00 / +0.07 / +0.01.
- **Box case (step 11):** +0.34 / +0.28 / +0.15 (top +0.27).
- **Feet (step 12):** +0.02 / 0.00 / 0.00.
- **Sunk domes (step 13):** -0.16 / -0.08 / +0.03 (top -0.05).
- **Strap (step 14):** +0.04 / +0.02 / +0.04 (top +0.02).
- **Merged rods (step 15):** +0.01 / +0.03 / +0.03 (top +0.14); with the layer rule -0.10 / -0.06 / +0.03 (top +0.11).

The worst is the rear face hit: the rear tie B3-CQr at 3.06 m/s (step 10: the nose-side top corner, T6-B7, at 2.80). With the print-layer rule on, the straight-down hit is the worst at 2.41 (the rear arm socket on the core, P3-CS3).

## What changed, step by step (1 to 6)

1. **Slim nodes.** Socket walls 2.0 and 2.0 between bores, no hub over the collars. Socket depths kept (3 d).
2. **Cage v2.** One roof hub on the thrust axis replaces the roof diamond and its split nodes; the pods are floor nodes whose rod fans are the motor arms (the 12 truss arm rods are gone); the rear keel nodes moved inboard.
3. **Lighter parts.** Pods with a pad inside the bell's footprint; windows in the cartridge end walls and the camera cradle back plate.
4. **Cage tune.** Hub 40 over the ring with its own dome; seat sphere 7.0; one side diagonal each side (core pitch mode 82 to 190 Hz).
5. **Carbon tube.** Every carbon member except the head's 6 x 4 boom is the DragonPlate pultruded 3.175 x 1.83 (8.2 g/m, E 125 GPa, 800 MPa compressive, typical); bore 3.38, socket wall 2.0 (`SOCKET_WALL`, DEFAULT; 3.0 is the commented option, +48 g). A bonded split coupon (tube in a 2.0 and a 3.0 PCTG socket) is the first test before Spark buys tube.
6. **Fast swap.** See below.

## Fast swap (step 6)

Steps 6 to 13; step 14 replaced it with the strap (above).

Spark: "a quick way to connect and disconnect to switch new batteries, the xt60 plug is fine".

**Cartridge.** It stays on the pack through its charges. It carries the female cone hub, the pack's own XT60 clamped face up in a pocket on the rear of the top plate, and a PCTG snap arm on each end wall (3.4 x 10, 37 long, barb at the top, 2.4 thumb tab low). Top plate 2.5.

**Drone side (printed into the core).** A holder off the rear plate (3.0 plate on two 3.5 x 18 webs) carries the panel XT60E1-M flange down on two screw bosses and hangs the rear keeper; a front keeper bar (5.5 x 7); four guide fins with 1 mm lead-ins.

**Swap.** Squeeze the two end tabs (about 19 N each, E) and pull the pack down; push the new pack up on the cone and fins until both barbs click. About 5 to 10 s (E), against 30 to 60 s for slings and a strap.

**Grams: +18.6** (696.2 to 714.8): cartridge +6.6, printed core about +11, XT60E1-M +8 (E), two TPU slings -7.0.

**Holding** (hand calculations, E, PCTG yield about 45 MPa): at the worst survivable keel-first hit (about 480 N) each barb takes 240 N (8 MPa shear, 20 MPa root), the front keeper 40 MPa (the weakest piece), the rear webs 24 MPa.

## Final checks (`duet/results/scout_duet.mesh.json`, `scout_duet.json`; step 15)

**Solid gate:** 0 fails on 36 printed parts (23 files), all on the 180 bed.

**Gates (`system_check` t6) pass:**
- Shell closed: 51 cage rods, mirror symmetric.
- Cage first: 17.1 mm (the pack, straight down).
- Probes: 4.24 mm, 0 failures.
- CG: 0.16 mm off the thrust axis, pack in.
- Camera field cone open; camera 20.8 mm and optical flow 47.1 mm inside the hull (`duet/results/sensors/inside_scout.json`).
- Prop keep-out: body 12.05, cage 12.45 (rule 12).

**Fits:** 0.1 mm³, under tolerance. **Swap path:** clear, 16.4 mm (`swapcheck.json`, the pack's plan outline down through the bottom ring, its plug pulled first). **Landing:** on the bottom domes, 9.8 mm ahead of the next part (node B5) on the worst tilt checked. **Stance:** 8 feet touch a flat floor within 0.5 mm, footprint 296 x 274 mm, tip-over 67.2 deg (pack in), the floor taken 15 deg off the feet's crowns at most, 4.2 to 5.9 mm of crush before the contact leaves a cap.

**Frame model:**
- T1 660.6 g, CG 0.16 mm; T2 T/W 5.76, hover 147.7 W, 7.21 min.
- T3 worst 0.76: R0-T6, Euler, corner hit 35 g on UB7 alone.
- T4 worst 2.41 m/s (P3-CS3, dir (+0.00 +0.00 -1.00)), mean 2.98, corners 2.86, top 3.02. Print-layer rule on (`duet/tests/layers.py`); without it 3.06 / 3.37 / 2.86 / 3.43. Every printed part under 1 between its layers: 0 fails on 22 checked, worst the core 0.36 (socket B3-CQr (j end) end moment).
- T5 first mode 155 Hz; camera 162 Hz; FC 4008 Hz.
- Downwash 2.51 % of hover thrust (below the discs 2.14, above 0.37).

**Ball probe** (`duet/results/sensors/ball_scout.json`): the largest ball that reaches the camera is 103 mm (step 10: 68).

**Thicker than 2.0, and why** (everything else is 2.0):
- The pack's tray: ceiling bars 3.5 thick, corner guides 2.4, ribs 3 wide: set for the pack's 165 g, which bears on them in every hit but straight down, and not thinned this pass (E). The rear tie nodes' lugs 8 x 8: the CQ sockets.
- The roof hub's printed ties 8 x 8 (step 15): the carbon tube's bending stiffness (6 x 6 buckles in the top hit).
- PCTG-CF motor pad 2.5: the motor screws (M2 x 5).
- Pod hub +1.0 over the collars: the solid check (sliver void between bores).
- Domes stay on (Spark).

**Still open:**
- Cage share 22.2 % against the research's 20 %: the next gram is the core and the nodes (72 g), not the rods.
- The straight-down hit with the layer rule: 2.41 m/s at the rear arm socket on the core (P3-CS3), 0.10 under the carbon ties (Merged rods).

**Unverified (E):** the XT60 envelopes and engagement; the strap's hold and stretch and the pack's real size (coupon 06); the tube's properties and its bond; the dome crush law printed unfoamed.
