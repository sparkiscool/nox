# Duet Scout weight pass (2 Dec)

Spark's order: weight and hover time first, then little prop-wash blockage, then crash survival, with each cut's crash cost shown. Then: keep the TPU crush domes and size the cage for occasional collisions under a speed limit. Then: the research carbon pick and a fast battery swap. Then: the top pass, the whole cage (count the domes as protection, fewest members below the props), and the materials (PCTG-CF, foaming TPU) thinned as far as the checks allow.

Every row is built by `duet/scout/design.py` with `DUET_LADDER=<n>` (the first n steps on; the final build is all ten). Every row was rebuilt on the merged materials lib (PCTG 1.21), so the baseline reads 822.1 g here, against 826.5 on the old density. Numbers come from the frame model (`duet/tests/run_struct.py --wash`, using T7 downwash measured on the same build). The rows, the reference tries included, are in `weight_ladder.json`, which the page reads. What left the 826 g build, item by item with grams and why, is in `removed.json` (76 items, 137.4 g of nodes, members and parts).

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
| 10 PCTG-CF pods thinned: pad 4.0 to 2.5 (final) | **694.9** | -3.2 | **6.72** | **2.44 (2.33 / 0.10)** | **2.80 / 3.12 / 2.62 / 3.05** | 156.7 | 0.70 | **191.2** | yes |
| Dome-first concept (reference, beside 10) | 645.6 | -49.3 vs 10 | 7.50 | 2.11 (2.00 / 0.11) | 2.57 / 3.29 / 2.79 / 3.29 | 99.3 | 0.66 | 142.7 | no, shell open, probes reach the props, prop keep-out 6.75 |

Final against the baseline: 127.2 g lighter, hover 4.95 to 6.72 min (+36 %), thrust blocked 6.88 to 2.44 % (below the discs 5.79 to 2.33, above 1.09 to 0.10), T4 worst 3.02 to 2.80 m/s, mean 3.32 to 3.12, worst corner 2.55 to 2.62, top 3.09 to 3.05. The first elastic mode is 157 Hz (156 before), the camera mount 162 Hz.

Cage (nodes, cage rods, domes): 292.1 to 191.2 g, under Spark's 199 g. That is 27.5 % of the take-off mass, against the research's 20 % (about 145 g) target (`duet/research/cage_structure.md`). Only the dome-first concept reaches it, and it fails the gates (below).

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
- **Final cage:** 78 members (65 cage rods, 10 ties, 3 head), 24 cage nodes, 17 domes. Below the discs 2.33 %, above 0.10 %.

## Dome-first concept (Spark: "the bumpers fully taken advantage of")

Built beside the incremental cage (`DUET_DOME_FIRST=1`): domes only on the hit extremes (4 top corners, roof hub, the axis flats, the keel), each on a node with a short path into the core; the bottom ring on the axis nodes only, running through the pods; 3 floor rods a pod; a 140 mm top square.

| | Mass g | Cage g | Hover min | Wash below / above % | T4 worst / mean / corner / top | Members | Cage nodes | Domes |
|---|---|---|---|---|---|---|---|---|
| Final (step 10) | 694.9 | 191.2 | 6.72 | 2.33 / 0.10 | 2.80 / 3.12 / 2.62 / 3.05 | 78 | 24 | 17 |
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

The worst is now the nose-side top corner, T6-B7.

## What changed, step by step (1 to 6)

1. **Slim nodes.** Socket walls 2.0 and 2.0 between bores, no hub over the collars. Socket depths kept (3 d).
2. **Cage v2.** One roof hub on the thrust axis replaces the roof diamond and its split nodes; the pods are floor nodes whose rod fans are the motor arms (the 12 truss arm rods are gone); the rear keel nodes moved inboard.
3. **Lighter parts.** Pods with a pad inside the bell's footprint; windows in the cartridge end walls and the camera cradle back plate.
4. **Cage tune.** Hub 40 over the ring with its own dome; seat sphere 7.0; one side diagonal each side (core pitch mode 82 to 190 Hz).
5. **Carbon tube.** Every carbon member except the head's 6 x 4 boom is the DragonPlate pultruded 3.175 x 1.83 (8.2 g/m, E 125 GPa, 800 MPa compressive, typical); bore 3.38, socket wall 2.0 (`SOCKET_WALL`, DEFAULT; 3.0 is the commented option, +48 g). A bonded split coupon (tube in a 2.0 and a 3.0 PCTG socket) is the first test before Spark buys tube.
6. **Fast swap.** See below.

## Fast swap (step 6)

Spark: "a quick way to connect and disconnect to switch new batteries, the xt60 plug is fine".

**Cartridge.** It stays on the pack through its charges. It carries the female cone hub, the pack's own XT60 clamped face up in a pocket on the rear of the top plate, and a PCTG snap arm on each end wall (3.4 x 10, 37 long, barb at the top, 2.4 thumb tab low). Top plate 2.5.

**Drone side (printed into the core).** A holder off the rear plate (3.0 plate on two 3.5 x 18 webs) carries the panel XT60E1-M flange down on two screw bosses and hangs the rear keeper; a front keeper bar (5.5 x 7); four guide fins with 1 mm lead-ins.

**Swap.** Squeeze the two end tabs (about 19 N each, E) and pull the pack down; push the new pack up on the cone and fins until both barbs click. About 5 to 10 s (E), against 30 to 60 s for slings and a strap.

**Grams: +18.6** (696.2 to 714.8): cartridge +6.6, printed core about +11, XT60E1-M +8 (E), two TPU slings -7.0.

**Holding** (hand calculations, E, PCTG yield about 45 MPa): at the worst survivable keel-first hit (about 480 N) each barb takes 240 N (8 MPa shear, 20 MPa root), the front keeper 40 MPa (the weakest piece), the rear webs 24 MPa.

## Final checks (`duet/results/scout_duet.mesh.json`, `scout_duet.json`)

**Solid gate:** 0 fails on 45 printed parts, all on the 180 bed.

**Gates (`system_check` t6) pass:**
- Shell closed: 65 cage rods, mirror symmetric.
- Cage first: 24.3 mm.
- Probes: 12.0 mm, 0 failures.
- CG: 0.15 mm off the thrust axis, pack in.
- Camera field cone open.
- Prop keep-out: body 12.05, cage 12.11 (rule 12).

**Fits:** 0 over tolerance. **Swap path:** clear (swapcheck on the cartridge outline; K0 dome 0.71 mm in plan from the drop path).

**Frame model:**
- T1 695 g, CG 0.15 mm; T2 T/W 5.48, hover 158.5 W, 6.72 min.
- T3 worst 0.70: T6-T0, Euler, corner hit on UT0 alone.
- T4 worst 2.80 m/s (T6-B7 buckles), mean 3.12, corners 2.62.
- T5 first mode 157 Hz; camera 162 Hz; FC 3745 Hz.
- Downwash 2.44 % of hover thrust.

**Thicker than 2.0, and why** (everything else is 2.0):
- Snap arms 3.4 x 10 with a 3.5 tall root block, cartridge top plate 2.5, holder posts 3.5: the solid check's neck test.
- Rear holder plate 3.0 and webs 3.5, keeper bars 5.5 x 7: the pack's crash load.
- PCTG-CF motor pad 2.5: the motor screws (M2 x 5).
- Pod hub +1.0 over the collars: the solid check (sliver void between bores).
- Domes stay on (Spark).

**Still open:**
- Four ties and K1-K2 are at or under the 33 mm break-even length; they could print into their nodes.
- Cage share 27.5 % against the research's 20 %: the next gram is in the nodes (89 g), not the rods.

**Unverified (E):** the XT60 envelopes and engagement; snap forces and stresses; the tube's properties and its bond; the dome crush law printed unfoamed.
