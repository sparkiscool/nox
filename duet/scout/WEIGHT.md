# Duet Scout weight pass (2 Dec; box pass, feet, sunk domes, the strap, merged rods, electronics mounts, the printed rear, 3 mm tubes, bumpers S2, the structure review and its arm sockets and rear bars, rods back where lighter 3 Dec; landing v2 4 Dec)

Spark's order: weight and hover time first, then little prop-wash blockage, then crash survival, with each cut's crash cost shown. Then: keep the TPU crush domes and size the cage for occasional collisions under a speed limit. Then: the research carbon pick and a fast battery swap. Then: the top pass, the whole cage (count the domes as protection, fewest members below the props), and the materials (PCTG-CF, foaming TPU) thinned as far as the checks allow.

Every row is built by `duet/scout/design.py` with `DUET_LADDER=<n>` (the first n steps on; the final build is all twenty-nine, `DUET_LADDER=10` the keel build). Every row was rebuilt on the merged materials lib (PCTG 1.21), so the baseline reads 822.1 g here, against 826.5 on the old density. Numbers come from the frame model (`duet/tests/run_struct.py --wash`, using T7 downwash measured on the same build). The rows, the reference tries included, are in `weight_ladder.json`, which the page reads. What left the 826 g build, item by item with grams and why, is in `removed.json` (109 items: 76 to step 10, 137.4 g of nodes, members and parts; 33 in the box pass, 45.6 g).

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
| 15 Short rods merged into printed bodies (Spark 3 Dec): the roof hub prints with the core on two 8 x 8 bars | 660.6 | +2.7 | 7.21 | 2.51 (2.14 / 0.37) | 3.06 / 3.37 / 2.86 / 3.43 | 155.2 | 0.76 | 146.5 | yes, Spark's merge |
| Same, 6 x 6 ties (reference) | 658.3 | -2.3 vs 15 | 7.25 | 2.51 | 2.58 / 3.26 / 2.58 / 2.58 | 149.0 | 0.73 | 146.5 | no, the top hit buckles a tie |
| 16 Electronics mounts (Spark 3 Dec): every board and bought part on a drawn mount from its maker's numbers, the heatsink, lights, leads and screws counted | 731.7 | +71.1 | 6.25 | 2.43 (2.06 / 0.37) | 2.90 / 3.27 / 2.72 / 3.50 | 145.9 | 0.73 | 146.1 | yes, Spark's mounts |
| 17 Rear short rods printed (Spark 3 Dec): B3-CQ and B3-CQr 10 x 10 PCTG bars with the rear foot, lapped onto the core (2 M3 x 10 a side) | 744.1 | +12.4 | 6.11 | 2.40 (2.03 / 0.37) | 2.65 / 3.22 / 2.71 / 3.47 | 133.3 | 0.71 | 153.7 | yes, Spark's printed rear |
| 18 Top bumper off (Spark 3 Dec): the roof hub's dome R0 and its seat removed | 742.4 | -1.7 | 6.13 | 2.40 (2.03 / 0.37) | 2.65 / 3.17 / 2.72 / 3.24 | 133.3 | 0.71 | 152.0 | yes, Spark's top |
| 19 3 mm tubes (Spark 3 Dec): every cage rod 3.0 x 1.5, none over 300, slide-in sockets | 739.3 | -3.1 | 6.17 | 2.26 (1.91 / 0.35) | 2.56 / 3.00 / 2.65 / 2.99 | 130.7 | 0.88 | 150.0 | yes, Spark's rods |
| 20 Bumpers S2 (Spark 3 Dec): domes R 18, gyroid 25 %, M2 centre screw into a brass insert | 736.4 | -2.9 | 6.21 | 2.26 (1.91 / 0.35) | 2.64 / 3.17 / 2.26 / 3.21 | 128.3 | 0.88 | 147.0 | yes |
| Same, carbon at 60 GPa (reference) | 736.4 | +0.0 vs 20 | 6.21 | 2.26 (1.91 / 0.35) | 2.44 / 3.36 / 2.35 / 3.24 | 101.2 | 1.82 | 147.0 | no, a reference: T3 over 1 below about 105 GPa |
| Same, rear bars 12 x 12 (reference) | 739.0 | +2.6 vs 20 | 6.18 | 2.26 (1.91 / 0.35) | 2.95 / 3.19 / 2.24 / 3.23 | 136.7 | 0.90 | 149.6 | no, a reference (DEFAULT 10 x 10) |
| 21 Floor domes R 21 (the structure review, 3 Dec): the eight floor domes R 21 at 20 % gyroid on step 20's seat, the node unchanged | 742.1 | +5.7 | 6.14 | 2.26 (1.91 / 0.35) | 2.76 / 3.31 / 2.44 / 3.21 | 122.7 | 0.88 | 152.8 | yes |
| Same, floor domes R 20 at 22 % (reference) | 740.4 | -1.7 vs 21 | 6.16 | 2.26 (1.91 / 0.35) | 2.81 / 3.25 / 2.46 / 3.21 | 125.0 | 0.88 | 151.1 | no, worst with the layer rule 2.12 against 2.20 |
| 22 Arm sockets 13 and rear bars 12 x 12 (the structure review's setup changes, drawn, 3 Dec): the arms' sockets in the core 13 deep, the rear foot's struts 12 x 12 with the core's lap to match, the pack free | 745.2 | +3.1 | 6.11 | 2.26 (1.91 / 0.35) | 3.06 / 3.32 / 2.43 / 3.22 | 129.6 | 0.90 | 155.3 | yes |
| 23 Rods back where lighter (Spark 3 Dec): the roof hub's ties 3.0 x 1.5 tubes (R0 its own node again), the rear struts 6 x 4 tubes (B3 a node again, the lap and its screws gone), the core's CQ sockets 20 deep | **728.3** | -16.9 | **6.30** | **2.29 (1.94 / 0.35)** | **2.88 / 3.37 / 2.46 / 3.35** | 135.4 | 0.92 | **150.8** | yes (V1) |
| 24 to 29 Landing v2 (Spark 4 Dec): deep landing sockets, raised faces, the band tried and off, LED strips, landing gains (own section below) | **770.1** | +41.8 vs 23 | **5.80** | 2.52 (2.17 / 0.35) | 2.86 / 3.37 / 2.09 / 3.29 (layer rule) | 125.5 | 1.01 | **204.1** | yes (final, V2) |
| Same, the roof ties only (reference) | 742.8 | +14.5 vs 23 | 6.13 | 2.26 | 3.05 / 3.36 / 2.44 / 3.30 | 132.8 | 0.91 | 160.7 | no, a reference: the roof's share, -2.5 g against step 22 |
| Same, the CQ sockets 18 (reference) | 727.9 | -0.4 vs 23 | 6.31 | 2.29 | 2.88 / 3.37 / 2.46 / 3.35 | 135.4 | 0.91 | 150.8 | no, worst with the layer rule 2.72 (the rear face) against 2.80 |
| Same, the rear struts 3.0 x 1.5 tubes (reference) | 719.6 | -8.7 vs 23 | 6.42 | 2.27 | 2.21 / 3.29 / 2.35 / 3.31 | 106.6 | 0.88 (1.21 with the layer rule) | 147.8 | no, T3 over 1 (B3-CQ's core socket in moment), the rear face 1.47 with the layer rule |
| Same, the roof ties on step 14's bosses, z 2 and 8 (reference) | 727.8 | -0.5 vs 23 | 6.31 | 2.29 | 2.88 / 3.36 / 2.46 / 3.35 | 135.1 | 0.91 | 150.7 | no, the fit fails (core / 12 V step-down, 6.1 mm³) |
| Dome-first concept (reference, beside 10) | 645.6 | -49.3 vs 10 | 7.50 | 2.11 (2.00 / 0.11) | 2.57 / 3.29 / 2.79 / 3.29 | 99.3 | 0.66 | 142.7 | no, shell open, probes reach the props, prop keep-out 6.75 |

Final against the baseline: -93.8 g (822.1 to 728.3; step 15 was 660.6, and steps 16 to 23 add 67.7, most of it the electronics now counted at their own masses), hover 4.95 to 6.30 min, thrust blocked 6.88 to 2.29 % (below the discs 5.79 to 1.94, above 1.09 to 0.35), T4 worst 3.02 to 2.88 m/s, mean 3.32 to 3.37, worst corner 2.55 to 2.46, top 3.09 to 3.35. The first elastic mode is 135 Hz (step 15: 155, step 22: 130), the camera mount 156 Hz.

**Print layers (3 Dec).** Every number in this table is without the frame model's print-layer rule, as the baseline was run. With it on (`duet/tests/layers.py`: each printed part's sockets and bars take the between-layer strength along its own build direction) the final build reads T4 2.80 / 3.18 / 2.46 / 3.35 and T3 0.92 (step 22: 2.74 / 3.11 / 2.43 / 3.22, 0.90; step 21: 2.20 / 2.62 / 2.44 / 2.44, 0.88; step 20: 2.04 / 2.54 / 2.26 / 2.44, 0.88; step 15: 2.41 / 2.98 / 2.86 / 3.02, 0.76; step 14: 2.51 / 3.04 / 2.83 / 2.91, 0.77): the worst is the straight-down hit, the tie B5-CWr's socket in the core bending across the core's layers (steps 20 and 21: the rear arm socket P3-CS3). Every printed part stays under 1 between its layers (0 fails on 23 checked; worst the core, 0.33, B3-CQ's 20 deep socket in end moment; `duet/results/layers_scout.json`). Steps 16 to 20 cost that worst 0.37 m/s, most of it the electronics' own mass (step 16, below); step 21's floor domes win back 0.15, step 22's arm sockets and rear bars 0.54 more and step 23's lighter build 0.06.

Cage (nodes, cage rods, domes): 292.1 to 150.8 g (146.5 at step 15, 147.0 at step 20, 152.8 at step 21, 155.3 at step 22; nodes 62.2 with R0 and B3 nodes again from step 23, rods 52.0, domes 36.7), under Spark's 199 g. That is 20.7 % of the take-off mass, against the research's 20 % target (`duet/research/cage_structure.md`); the share fell because the electronics, now counted, raised the mass, not because the cage lost grams. Only the dome-first concept reached 20 % on the old mass, and it fails the gates (below).

## Topology pass 8 (V2 frame; Spark 4 Dec: every printed part from topology)

Spark: "I am not printing geometrical shapes topology needs to be better", "This design looks good let's make sure topology goes through every single printed part", "So right now we have a base shape and topology only builds on top of it that can't be optimal right it should grow around the rods intead", "We need to stop comps comparing one or two structures I thought we are doing research and testing for each design choice" (duet/SPEC.md 0). Every run with its field (grid, generated volume and scale, the settings off its pass's usual ones, g and worst) is in `runs/duet_scout_topo/index.md` (`duet/scout/topo_index.py`). Runs accepted and later revoked, and runs stopped before a summary, are listed with the reason in `runs/duet_scout_topo/revoked.json`.

**Method.**
- Engine: duet/topo, Spark's v2 engine, vendored read-only.
  - Layout: SIMP density layout with MMA steps, three-field robust projection (eta 0.75 / 0.5 / 0.25) and beta steps 1 to 32.
  - Finish: organic. A smoothed distance field plus the functional skins (drawn cells within 2.8 mm of a cut or of the room's outside), filleted 2.5, the skins' free rims rounded 1.0.
- Setup: `duet/scout/topo_prep.py --pass pass8 --v7 --landing`.
  - Drawn: the interfaces only (socket collars, raised faces, screw bosses, mounts). The drawn interior counts as design room.
  - Room: a star round each node's collars (nodes); the part's own envelope (core, head, cradle, pods).
  - Cuts: bores, the dome's room, screw paths, the pockets' ways in on the core.
  - Loads: the 26 frame cases' joint reactions (F) and the 21 landing cases of `duet/tests/landing_s.py` at 87.6 cm (0.5 under the drawn build's worst, 88.1, F), share 4.
- Generated volume: the drawn part's volume less its interfaces (equal mass) times a scale.
- Acceptance (`topo_run.py` accept_v4):
  - `nox/solid_check.py` PASS on the exact print file (erode 0.9).
  - No wall under 2.0 (erode 1.0).
  - Strength index no worse than drawn. The index is the engine's strength index on the built mesh over the part's landing and crash cases (F); > 1 fails PCTG.
  - Mass at most 1.10 x max(drawn, ref), where ref is the drawn part at the 2.6 wall rule.
  - Centre-line parts within 0.5 mm of their own mirror.
- Strikes: three per part, then back to its system pass.

**The field tried, pass 8 (drawn g / worst against topology g / worst; g M, worst F).**

| part | runs (what changed) | drawn | topology | verdict |
|---|---|---|---|---|
| head | smoke and full, h 2.0, gen 3.78 cm3 (x 1.0) | 10.77 / 1.647 | 11.41 / 0.379 (smoke), 11.50 / 0.411 (full) | accepted |
| R0 | smoke and full, h 1.0, gen 0.56 / 0.28 cm3 | 6.14 / 0.942 | 7.55 / 0.814, 7.54 / 0.802 | accepted (node: redone on the rod room) |
| T0 | smoke and full, h 1.25, gen 0.34 | 6.04 / 0.621 | 7.01 / 0.327, 6.76 / 0.331 | revoked: no washer ring |
| T2 | smoke and full, h 1.25, gen 0.34 | 5.77 / 0.545 | 6.53 / 0.314, 6.51 / 0.311 | revoked: no washer ring |
| B7 | smoke and full, h 1.3, gen 0.47 | 8.09 / 0.493 | 8.24 / 0.428, 8.16 / 0.437 | revoked: no washer ring |
| B3 | smoke, full (h 2.0, gen 1.11); bridge reach 4 (gen 1.34); reach 8 (gen 0.98, 498 mm3 drawn added) | 13.06 / 2.011 | 12.34 / 0.251, 12.20 / 0.271, 12.42 / 0.247 (all gate FAIL: necks, wall under 2.0); 13.65 / 1.225 | revoked: no washer ring, 39 mm3 of land rounded |
| B1 | smoke (h 1.5, gen 0.87); bound head 1.10 (gen 1.38); grid h 1.1 (stopped at start, node hold) | 10.30 / 0.635 | 10.34 / 0.643, 10.62 / 0.731 (both weaker) | node hold |
| core | smoke and full (h 2.5, gen 8.56, x 1.0); x 2.0 (OOM in the build, rebuilt from its layout: 17.13); x 2.0 on the strike 3 setup (pockets' ways in, exact mirror) | 79.22 / 3.260 (ref 97.44) | 88.43 / 3.284, 79.87 / 3.774 (gate FAIL, 2.1 off mirror); 94.68 / 0.995 (gate FAIL: 3 necks where sealed pockets filled, 2.04 off mirror) | strike 3 resuming (died on a full disk, not a strike) |
| cradle | smoke (hold released), full (h 1.4, gen 1.60); connectivity limit 5 (k5); finish drawn (d3) | 6.21 / 0.189 | 6.39 / 0.214 (weaker); 6.45 / 0.120 (3 bodies); 7.46 / 0.111 (3 bodies, heavier); 6.18 / 0.079 (gate FAIL: a 697 mm3 lump on a 2.4 neck, a 423 mm3 lump on a 3.0 neck, 3 bodies at erode 1.0) | strike 3 failed: back to its system pass (below) |
| pod1, pod2 | queued | 5.72, 4.90 (C) | - | - |
| B0, B2, M1, M3, M7 | not run: node hold for the rod room | | | |

- Cradle, what blocks it after three strikes:
  - Its drawn interfaces are 3532 of its 5129 mm3 (69 %, C). Only 1.6 cm3 is left to generate.
  - The organic finish cuts the interfaces apart (pass8, k5: 3 bodies on 0.0 mm2 joints).
  - The drawn finish keeps them whole, but leaves two lumps on necks by the camera interface (d3).
  - Back to its system pass: fewer or smaller interfaces (the camera rails, the horn paddle and the idler boss), so more of the part is room, and the nod's keep-out set again so the room joins the two arms.
- Not run on purpose (DEFAULT): the twelve TPU domes and feet keep the crush study's shape. Topology for stiffness would undo a crush design.
- Their seats stay as drawn. The first pass 8 builds lost the PCTG washer ring (74.7 mm3 each, M): the dome's room cut held it, and the build subtracts the cuts. `--seat-exact` cuts the room less the ring, and a guard holds the land's top and side flat.
- The node runs wait for the rod-room setup (duet/lib/node_room.py, another worker).
- Passes 1 to 6 ran on the V1 frame. index.md lists them, the varied grids and generated volumes included.

**To redo (broad comparison).** Each of these was picked from one or two values, so each is DEFAULT until a field of serious candidates is run on the part's own cases and gates, with g and worst for each:
1. **Grid h.**
   - Today: one value per part (head 2.0, R0 1.0, T0 / T2 1.25, B7 1.3, B3 2.0, B1 1.5, core 2.5, cradle 1.4). B1 at 1.1 was started only; T0, M7 and pod1 at 0.8 on V1 never finished.
   - Field: 3 to 4 values per part, down to the memory limit.
2. **Generated volume.**
   - Today: equal mass x 1.0 everywhere. The core took x 2.0 after x 1.0 failed. Interface-bound parts use a bound head of 1.04, and 1.10 on strike runs.
   - Field: x 0.6 to 2.0 in 5 or 6 steps.
3. **Functional skin.** 2.8 mm (2.5 before pass 4).
4. **Engine settings never varied here.** Skin rim rounding 1.0, fillet 2.5, field smoothing 0.6 cells, projection eta, SIMP penalty 3, beta steps to 32, move limit 0.1, minimum member.
5. **Connectivity limit.** 20, plus 5 once on the cradle.
6. **Finish.** Organic, plus drawn once on the cradle.
7. **Node room.**
   - Today: a star grown 5.0 round each collar (3.0 before).
   - The rod-room setup now being tested replaces it. It needs its own field of wrap radius and web between sockets.
8. **Bridge reach.** 4.0 mm (B3 8.0).
9. **Loads.** Landing drop 87.6 cm, landing share 4, seat support 2.0 mm, crash 35 g: one value each.
10. **Acceptance.** Mass limit 1.10, mirror tolerance 0.5 mm. These are rules, but each is still one value.
11. **Core.** Access reach 25 mm, wall repair at 2.0: one value each.
12. **Time limits.** 3000 to 9000 s per part, one value each. A longer layout may lower the index.

**What only a physical test settles.**
- The index is a model of PCTG at its layer strength (F), so the drawn and topology nodes' order under a real landing needs a drop.
- Coupon plan: print B3 drawn and B3 from topology, ring and dome on. Drop each from 60, 80 and 100 cm onto its foot at 30 deg tilt (the worst case, one foot UB3 tilt 30), 3 of each. The first crack height ranks them.

## Landing v2 (steps 24 to 29, Spark 4 Dec)

Spark: "right now i think all of the damage has come from hard landings and not from any in the air collisions", "okay lets use those designs for the new v2 for both drones, keep in mind we need to stay as conpact and lightweight as possible still", "we are just going to use lef light strips". The pick (`duet/bumpers/`): landing-path sockets 1.5 x deeper, PCTG on the landing path, 8 feet and 4 top domes on raised PCTG faces with M3 inserts, a wall band at the CG height, LED strips. Then the coordinator: weight first; the band only if it costs 15 g or less and lowers no crash or landing case; landing gains (print directions, selective depths) only where every case holds at the plain 1.5 x heights.

**The landing model.** `duet/tests/landing.py` on each build's own frame (`duet/tests/frame.py` with the print-layer rule): the drop height in cm (F) at which the first printed node, socket or spring cracks (socket pullout, socket end moment, between the layers); the carbon rods survive (node-only check). 21 cases: flat on the feet; eight 20 deg tilts (every 45 deg); a 35 g corner hit on each foot alone (one node); one foot first, the drone tilted 30 deg toward each of the five feet it can land on alone, its spin stops the next nodes to meet the ground as it turns about the foot, each held along the ground's normal as the drone then lies, plus one against yaw (`ground_stops`, `ground_supports`, copied from `duet/bumpers/v2land.py` 523089a0). The worst is the lowest of the 21. Every landing number in this section is from that script and that version; the rows are in `weight_ladder.json` (`ladder_28`).

| Step | Mass g (M) | Change g | Hover min | Landing worst cm: case, first to crack | Flat / tilt / one node / one foot cm | T4 worst / corner m/s (layers) | T3 | Cage g | Kept |
|---|---|---|---|---|---|---|---|---|---|
| 23 V1 (above) | 728.3 | | 6.30 | 40.1: flat, the core's socket of the tie B5-CWr in end moment | 40.1 / 48.0 / 91.2 / 51.5 | 2.80 / 2.46 | 0.92 | 150.8 | start |
| 24 Deep landing sockets: every landing-path socket 1.5 x (3 mm 9 to 13.5, 6 x 4 18 to 27), walls 3.0, slide-in, lead-in and vent; PCTG on the landing path | 785.9 | +57.6 | 5.61 | 81.9: one foot on UB3, the core's socket of the head boom CH-HB in end moment | 117.2 / 92.3 / 123.7 / 81.9 | 2.64 / 2.20 | 0.97 | 189.9 | yes |
| 25 Raised faces: the 8 feet and 4 top domes full TPU domes on raised PCTG faces (45 deg dish with a 2.0 land, M3 insert, M3 x 8) | 816.0 | +30.1 | 5.32 | 77.9: one foot on UB3, CH-HB as 24 | 141.1 / 101.0 / 120.5 / 77.9 | 2.80 / 2.03 | 1.03 | 220.0 | yes, the pick |
| 26 Wall band at the CG height: 7 nodes, 17 rods of 3 mm round the sides | 857.3 | +41.3 | 4.96 | 68.1: one foot on UB0, the band rod W4-W5's socket in node W5 in end moment | 148.9 / 102.0 / 131.8 / 68.1 | 1.63 / 1.43 | 1.04 | 258.2 | no, off at 28 |
| 27 LED strips: two 1.7 g strips on the 12 V step-down and the light switch; the four LEDs and their clips off; the pack 15.5 forward for the balance, the core giving way to it | 832.9 | -24.4 | 5.17 | 69.7: one foot on UB0, W4-W5 as 26 | 126.5 / 99.2 / 134.7 / 69.7 | 1.66 / 1.48 | 1.04 | 258.2 | yes |
| 28 Band off (DEFAULT): the plain 1.5 x build, the baseline of the gains | 792.0 | -40.9 | 5.55 | 87.7: one foot on UB3, CH-HB as 24 | 118.7 / 120.0 / 124.2 / 87.7 | 2.81 / 2.06 | 1.03 | 220.0 | yes |
| **29 Landing gains (DEFAULT): 15 nodes on landing-aware print directions, selective depths** | **770.3** | **-21.7** | **5.80** | **88.1: one foot on UB3, CH-HB as 24** | **119.9 / 120.8 / 131.6 / 88.1** | **2.86 / 2.09** | 1.01 | **204.1** | **yes (final)** |

**V2 against V1 (one script, one model):** the landing worst 40.1 to 88.1 cm (2.2 x), +41.8 g (728.3 to 770.1, the recheck's fixes below), hover 6.30 to 5.80 min. V1's worst is the flat landing (the core's socket of the tie B5-CWr in end moment); V2's is one foot first on UB3 at 30 deg (the core's socket of the head boom CH-HB in end moment: the head's own inertia), and next the roof hub R0's sockets of R0-M1 / R0-M5 in end moment (one foot on UB1 / UB5, 90.7 cm). V2's flat landing is 119.9 cm (V1 40.1). The crash with the layer rule: T4 worst 2.80 to 2.86 m/s, the worst corner 2.46 to 2.09.

**What each step buys.**
- Deep sockets (+57.6 g): the worst +41.8 cm (40.1 to 81.9, 0.73 cm a gram), flat +77.1, tilts +44.3, one node +32.5, one foot +30.4. The crash T4 2.80 to 2.64 (the mass), corner 2.46 to 2.20.
- Raised faces (+30.1 g: domes +16.9, the nodes' faces +13.5 of which the 2.0 land 6.5): the worst -4.0 cm (81.9 to 77.9, the same head boom socket: the extra mass), flat +23.9, tilts +8.7, one node -3.2, one foot -4.0; T4 +0.16 m/s, corner -0.17. Kept: the pick's replaceable feet (one M3 screw a dome); the cost is reported, and step 24's own feet are the lighter alternative (30.1 g less, 4.0 cm more in the worst).
- The band (+41.3 g, 68 cage rods against the Scout's 62): the worst -9.8 cm (its rod W4-W5 first), T4 2.80 to 1.63 m/s. With it the band takes the first touch in 192 of the 360 level wall hits (the domes the rest; without it the domes take all 360) and the spin stops: p95 865 to 68 deg/s, the arrest angle 75 to 0.5 deg.
- LED strips: -24.4 g.

**The band decision (DEFAULT no band; the alternative recorded).** The 41 g band fails both of the coordinator's terms (over 15 g; step 27 against step 28: the worst 69.7 against 87.7 cm, T4 1.66 against 2.81). The lighter try (E, scratch `tpuband.py` on step 28): a ring of 3.0 x 1.5 rods at the CG height, open in front, each joint a TPU 95A clip on an existing post, 14.2 g (clips 6.4, rods 7.8). It also fails: 14 of 21 landing cases lower (worst 87.7 to 87.1, tilts 120.0 to 116.9) and 3 crash cases lower (T4 2.81 to 2.78), the domes still first in every level wall hit. Step 28 takes the band off.

**Landing gains (step 29; the plain 1.5 x build, step 28, is the baseline; no annealing).** Two, used together, on step 28's frame:
1. Print directions (`duet/tests/orient.py`): each node's build direction picked so its sockets' landing loads cross the layers least. Kept on 15 nodes, B0 to B6, T0 to T6, M1 to M7 (`print_down.json`). Kept on their largest flat face: B7 and R0, whose pick left a case under step 28's own height (B7: one foot on UB2 / UB4 137.4 / 137.2 to 135.0 / 135.2 cm; R0: one foot on UB7 263.1 to 235.7), and the four motor pods, so the motor pad prints flat on the bed (DEFAULT; the pick on them: P0 / P3 utilisation 1.00 to 0.83). Alone (0 g): the one-node minimum 124.2 to 135.6 cm, the rest unchanged.
2. Selective depths (`duet/tests/landsel.py`, `land_sel.json`): every landing-path socket back to its base depth, then deepened 0.1 x at a time, a left / right pair together, only where a case (the 21 landings and the 19 crash hits with the layer rule) reads below step 28's own value for it. Of 90 landing-path socket ends, 38 are back at the base depth, 42 at 1.1 to 1.4 x and 10 stay at 1.5 x (B6-B7 and B7-B0, the arms of pods 1 and 4 to B7 and to the core). Alone (default directions): -20.7 g, worst 88.0, flat 119.9, tilts 120.6, one node 126.3.

Both, on the build: -21.7 g (792.0 to 770.3); no landing case below step 28's (0 of 21), every group up (worst 87.7 to 88.1, flat 118.7 to 119.9, tilts 120.0 to 120.8, one node 124.2 to 131.6), T4 2.81 to 2.86, every foot's and top node's corner-hit minimum up (the worst UB2 / UB4 2.06 to 2.09). One crash direction reads 0.007 m/s lower (straight down onto the floor, 3.754 to 3.747, far above the worst): the lighter build and the pack's balance, not a landing-path socket. Hover 5.55 to 5.80 min.

**T3** reads 1.01 on step 29 (1.03 on step 28, 0.92 on V1), each time the rod R0-T6 buckling elastically in the 35 g corner hit on UB7: the mass since step 25, not a break.

**Not taken (alternatives, F on step 28's frame).** The head boom's socket in the core 27 deep (1.5 x, about 1 g, E): the worst 87.7 to 88.4 cm, then the roof hub's R0-M5 / R0-M1 (one foot on UB5 / UB1). The floor ring no longer sets the worst with the one-foot supports, so its 2.0 x try is dropped.

**Corrections on the way.**
- `duet/tests/walls.py` placed every -y twin on its +y twin (a shared mesh, its pose not applied), so the right side read bare: coverage 54 % before, 100 % on every row once posed.
- One foot first, three versions, each rerun on every row and the gains searched again on the last: the two nodes farthest from the line of fall as the spin stops (the band builds read 18.8 and 19.5 cm); `ground_stops` from every node by geometry (b33db1ce: V2 61.8, the floor ring rod B1-B2 first); then the stops held along the ground's normal (523089a0, this section: V2 88.1, the head boom first; V1's one-foot group 80.0 to 51.5).
- The raised face's dish ran out to the pedestal's own edge: a knife rim 0 to 1.0 thick (0.7 normal to the dish), and every faced node failed the solid check (a 1.0 wall, loose specks; found by the whole-Scout recheck). A 2.0 flat land round the dish (`faces.py` LAND) holds 2.1 normal to it; +6.5 g on the 12 nodes; every row from step 25 rebuilt with it.
- A print direction that turned a collar's teardrop left 0.6 mm3 of node B0 in its dome (fit 1.0 mm3 against 0.5): every node now gives way to its own dome (step 25; under 0.01 g a node).
- The whole-Scout recheck on the final build (4 Dec) found three more, fixed in the design (`design.py` PATH_WALL and the slide-in cut, `mounts.py` / `screwcheck.py` clamps), the final build 770.1 g (-0.2 against step 29's row; no landing, crash, T3 or T5 number moved):
  - Motor screws: step 24's 3.0 wall on the pods' sockets stood 0.4 to 3.2 under the heads in all 16 drivers' paths (4 across, 60 down; V1's 2.0 walls cleared them by 0.15 to 0.36 in plan). The wall gives way to each path (O4.1), leaving 2.10 to the bore on pods 1 and 4 and 2.31 on pods 2 and 3 (C); the frame model's socket capacities do not use the wall.
  - Dome screws: the screw check read the TPU shelf's designed 0.2 squeeze under the M3 washer as missing head room (9.2 mm3 a dome). Each dome screw now names the dome it clamps and the squeeze, and its head room starts that far back: 44 of 44 screws pass, the 16 motor holes included.
  - The pack's slide-in: since step 27 (the pack 15.5 forward, under the CW / CWr hubs) the hubs' bottoms stood 0.3 off the pack's front corners and 0.62 into the listing's envelope (70 x 35.5 x 36.5, the pack the guides are drawn for). Under the pack's top the core now gives way out to the end guides and to the envelope's width + 0.25 a side: the pack slides in with 1.0 (V1 1.0), the envelope with 0.25 (V1 1.0); the B1-CW / B5-CWr bores keep 2.37 (C).

Cage (nodes, cage rods, domes): 150.8 to 204.1 g (nodes 62.2 to 102.2 with the deep sockets and faces, rods 52.0 to 51.4, domes 36.7 to 50.8); 51 cage rods, under the Scout's 62.

## Rods back where lighter (step 23, Spark 3 Dec)

Spark: "Also I kinda take it back I think we should use rods wherever possible where it saves weight". It loosens step 15 (the roof hub merged into the core) and step 17 (the rear struts printed): carbon, a 3.0 x 1.5 tube or a 6 x 4 where the frame model needs it, wherever it is lighter than the printed bar at the strength the frame model's cases need (`DUET_RODS_BACK` in design.py picks each span; every other setting is a reference row above).

**The printed spans that stand in for a rod** (step 22's frame, every member on a printed section): four, in two pairs. Every other member was carbon already. The core's two CQ lugs stay printed: 8 x 8 lugs that carry the CQ nodes and the UBEC's tray, part of the core, not a span between two bodies.

| Span | Step 22 | Step 23 | Node to node / cut mm (C) | Grams (M) | Worst T3 (F) |
|---|---|---|---|---|---|
| R0-CR0, R0-CR2 (roof hub to the core) | 8 x 8 PCTG bars, R0 printed with the core (step 15) | 3.0 x 1.5 tubes, R0 its own node, the core's tie bosses where step 15 put them (z 12) | 35.6 / 26.0, 47.2 / 35.4 | -2.5 | 0.22, 0.27 (pull-out at R0) |
| B3-CQ, B3-CQr (rear foot to the core) | 12 x 12 PCTG bars with the rear foot, lapped onto the core, 2 M3 x 10 into inserts a side (steps 17, 22) | 6 x 4 tubes, B3 a node under its dome, the core's CQ sockets 20 deep | 72.7 / 46.4 | -14.4 | 0.37 (stress) |

**Grams (M): -16.9** (745.2 to 728.3).
- Roof, -2.5: the core -8.7 (the hub and its two bars), node R0 +5.4, two tubes +0.5, epoxy +0.3 (E).
- Rear, -14.4: the rear foot -18.8, node B3 +8.7, dome B3 +0.3 (clipped round the node's collars), the core -1.4 (the lap tongues out, the CQ lugs and their sockets back), two 6 x 4 tubes +2.3, epoxy +0.3 (E), the lap's four M3 x 10 and four inserts -5.8, the three cage rods into B3 cut 2.5 to 4.4 shorter -0.1.

**Why 6 x 4 at the rear.** The 3.0 x 1.5 tube is 8.7 g lighter still but does not hold (F): T3 1.21 with the layer rule (B3-CQ's socket in the core in end moment, the corner hit on UB3 alone), the rear face 1.47 m/s with the layer rule and 2.21 without (the tube in stress), first mode 107 Hz. Step 16 put the 6 x 4 there for the same loads.

**Why the CQ sockets 20 deep.** At the 6 x 4's own 18, with the layer rule the rear face fails B3-CQr's socket in the core in end moment at 2.72 m/s, under step 22's worst, 2.74 (F). A socket's moment grows with its depth squared: 20 lifts the rear face to the tube's own stress, 2.88 (F), for 0.4 g (M); the frame what-ifs at 22 and 24 read the same as 20 (F). The collar runs 2 mm further out; the tube is cut the same.

**The roof's bosses.** The ties stay on step 15's bosses (z 12). On step 14's (z 2 front, 8 rear) they are 0.5 g lighter, but the core's front boss then meets the 12 V step-down (fit 6.1 mm³, FAIL).

Drawn added: the core's two CQ collars, 2 mm each (the socket a 6 x 4 tie needs for the rear face, set by the frame what-ifs, no failed version before it), and the socket nodes R0 and B3 again (the tubes' attachments). Drawn removed: the roof's two 8 x 8 bars, the rear foot's two 12 x 12 bars, the lap's tongues, inserts and screws.

| Check | Step 22 | Step 23 |
|---|---|---|
| Mass g (M) | 745.2 | 728.3 |
| Hover min (E) | 6.11 | 6.30 |
| T4 with the layer rule (F) | 2.74 / 3.11 / 2.43 / 3.22 (B5-CWr) | 2.80 / 3.18 / 2.46 / 3.35 (B5-CWr) |
| T4 without (F) | 3.06 / 3.32 / 2.43 / 3.22 (B0-B1) | **2.88** / 3.37 / 2.46 / 3.35 (B3-CQr) |
| Rear face hit, with the layer rule (F) | 3.00 (B3-CQr, the bar) | **2.88** (B3-CQr, the tube in stress) |
| T3 worst (F) | 0.90 (R0-T2) | **0.92** (R0-T6, Euler, the corner hit on UB7) |
| Landings, T3 (F) | 0.14 | **0.19** (R0-CR2, Euler, a rough landing) |
| First mode Hz (F) | 129.6 | 135.4 |
| Camera / FC mount Hz (F) | 156 / 546 | 156 / 612 |
| Downwash % of hover thrust (M) | 2.26 | **2.29** |
| Swap path mm (M) | 9.3 (the rear foot) | 11.6 (B3-CQ) |
| Screws | 48 of 48 | 44 of 44 |
| Solid gate (M) | 0 fails, 39 printed parts | 0 fails, 40 printed parts |
| Gates (t6), CG, prop keep-out | pass, 0.13 mm, 12.05 / 12.54 | pass, 0.13 mm, 12.05 / 12.54 |

T4 is worst / mean / corner / top in m/s. In bold, what got worse: without the layer rule the worst falls 3.06 to 2.88, the rear face now failing the 6 x 4 tube B3-CQr in stress where the 12 x 12 bar held past 3.06 (with the layer rule it is not the worst, and the worst rises 2.74 to 2.80); T3 0.90 to 0.92 (the roof spokes in Euler, members unchanged: the corner hit shares out differently); the landings 0.14 to 0.19, the 3.0 x 1.5 roof tie in Euler, far under 1; the downwash +0.03 points. The rear face's first failure is now a tube (cut out of its two sockets to replace), where step 22's was the rear foot's own bar; the drone's worst with the layer rule is still B5-CWr's socket in the core, as at step 22.

**Printed meshes changed against step 22:** the core (83.02 to 72.99 g), node R0 (new, 5.38 g), node B3 (new, 8.68 g, in place of the rear foot B3, 18.77 g), dome B3 (2.86 to 3.14 g, TPU, outside the topology pass). The core, node R0 and node B3 need their topology pass rerun. The other 36 printed parts are step 22's, byte for byte. Four bought parts move with the free pack (the pack, the UBEC, the XR2 receiver, the light switch). Coupons 05, 07 and 08 (the rear lap) no longer have a joint to test.

**Carbon:** 3 mm tubes 57 to 59 (the roof ties, cut 26.0 and 35.4), still 25 sticks of 300 and 5 packs of 8 with the spare; the 6 x 4 cuts 3 to 5 (B3-CQ and B3-CQr, 46.4 each, 383 mm in all; `duet/results/scout_cutlist.md`).

## Arm sockets and rear bars (step 22, 3 Dec)

The Structure review's two setup changes, drawn into the design: both are attachments on drawn parts, so they go in the design, and the core's and the rear foot's next topology pass (pass 3) runs on them.

- **Core: the four arms' sockets 13 deep** (were 10). The straight-down hit broke the rear one, P3-CS3, in end moment, and a socket's moment grows with its depth squared (bearing x d x depth^2 / 6 at 40 MPa: 2.0 to 3.4 N m). The collar runs 3 mm further toward the pod; the rod is cut the same (socket bottom to socket bottom).
- **Rear foot B3 and the core's lap: the struts 12 x 12** (were 10 x 10), the core's lap tongues grown to match; the lap's screws, inserts and thicknesses are step 17's.
- **The pack free again:** the balance puts it at x -47.65 (step 21 held it at -48.85), the core's box with it; the cage's nodes stay where they were.

Drawn added: the core's four arm collars, 3 mm each, and the rear struts' section, 10 x 10 to 12 x 12. Both are attachments (a socket and the strut a lap joint carries), both sit in the core's and the rear foot's design room for pass 3, and no failed version came before them: the Structure review's frame what-ifs set them.

| Build | Mass g | Hover min | With the layer rule | Without | T3 | First mode Hz | Swap path mm | Gates |
|---|---|---|---|---|---|---|---|---|
| Step 21 | 742.1 | 6.14 | 2.20 / 2.62 / 2.44 / 2.44 (P3-CS3) | 2.76 / 3.31 / 2.44 / 3.21 (B3-CQr) | 0.88 | 122.7 | 8.1 | pass |
| **Step 22** | **745.2** (+3.1) | **6.11** | **2.74 / 3.11 / 2.43 / 3.22** (B5-CWr) | 3.06 / 3.32 / 2.43 / 3.22 (B0-B1) | 0.90 | 129.6 | 9.3 | pass |
| The review's frame what-if (on step 21) | | | 2.74 / 3.12 / 2.44 (B5-CWr) | 3.09 / 3.33 / 2.44 | 0.96 | 129.6 | | |

T4 is worst / mean / corner / top in m/s (the what-if row: worst / mean / corner).

**Printed meshes changed against step 21:** 3, the core (82.43 to 83.02 g: the four arm collars, the lap tongues, and its box 1.20 mm forward with the free pack); the rear foot B3 (15.98 to 18.77 g: the two struts); the dome B3 (3.10 to 2.86 g: the larger strut's collar clips the R 21 floor dome where the struts leave the node, TPU, outside the topology pass). The other 36 printed parts are step 21's, byte for byte, and every carbon cut is step 21's. Four bought parts move with the pack and the core's box (the pack, the UBEC, the XR2 receiver, the light switch).

**What it buys:** with the layer rule the worst goes 2.20 to 2.74 m/s and moves off the arm socket to B5-CWr (the tie from floor node B5 into the core, its core socket in end moment); the mean 2.62 to 3.11. Without it the worst goes 2.76 to 3.06 (B0-B1, the floor ring tube buckling). The stiffer rear bars lift the first mode 122.7 to 129.6 Hz and the swap path 8.1 to 9.3 mm. It costs 3.1 g and 0.03 min of hover.


## Structure review (3 Dec)

Spark: "go over the structure one more time to make sure this is really the best that you can do". Topology was running on the core, the nodes, the pods, the head frame and the cradle, so their geometry stays as step 20 drew it: only the domes changed (TPU, outside that pass), and each fix that would touch those parts is written below as a setup change for the next topology pass, not as drawn solid. Every case is in `structure_review.json` (`python3 -m duet.scout.review`: frame-model what-ifs on the committed build, each dome's law, mass and crown from the bumper column model, E).

**The five weakest points (step 20):**

1. **Straight-down hit, with the layer rule: 2.04 m/s**, the rear arm's socket in the core (P3-CS3) in end moment. The 3 mm arm sits 10 mm deep in plain PCTG (moment capacity bearing x d x depth^2 / 6, about 2.0 N m), its wall pulled across the core's layers; the electronics in the core (step 16) added the mass the arms stop.
2. **Rear face hit, with the layer rule: 2.41 m/s** (2.64 without), the printed rear bar B3-CQr in stress: the 10 x 10 PCTG bar (step 17) does the 6 x 4 tube's job at 36 MPa and 1.7 GPa, and the rear foot is the part nearest its layer limit (0.55).
3. **One floor dome alone (UB6): 2.26 m/s**, the floor ring tube B5-B6 buckles: the S2 floor dome (R 18, 25 %) reaches its screw head after 9.6 mm of crush and the 3 mm ring tube takes the rest (2.65 with step 19's R 20 domes).
4. **T3 0.88**, the roof spoke R0-T2 in Euler on the UT2 corner hit: the 3.0 x 1.5 tube's EI at 120 GPa (E, not measured). Over 1 below about 105 GPa; at 60 GPa 1.82 with 22 tubes over 1, the whole cage, not only the spokes.
5. **First mode 128 Hz and the swap path's 8.1 mm.** The first mode is the head nodding on its boom (48 % of its kinetic energy in the head, then node B7, the pack and the rear foot), lowered by the heavier head (step 16: 155 to 146 Hz) and the 10 x 10 rear bars (step 17: 146 to 133, EA 172 against 1885 kN); the swap path's nearest part is the rear foot's printed bar (11.7 to 8.4 mm at step 17). Both pass: the camera mount 156 Hz (rule 100), the path clear at 0.

**Rows tried on top of step 20** (built, every gate of the full test set run on each; T4 worst / mean / corner in m/s):

| Row | Mass g | With the layer rule | Without | T3 | First mode Hz | Swap path mm | Gates | Kept |
|---|---|---|---|---|---|---|---|---|
| Step 20 (S2) | 736.4 | 2.04 / 2.54 / 2.26 | 2.64 / 3.17 / 2.26 | 0.88 | 128.3 | 8.1 | pass | |
| **21 Floor domes R 21, 20 % gyroid on S2's seat** | **742.1** (+5.7) | **2.20 / 2.62 / 2.44** | 2.76 / 3.31 / 2.44 | 0.88 | 122.7 | 8.1 | pass | yes (final) |
| Floor domes R 20, 22 % | 740.4 (+4.0) | 2.12 / 2.59 / 2.46 | 2.81 / 3.25 / 2.46 | 0.88 | 125.0 | 8.1 | pass | no: 1.7 g lighter, a lower worst |
| Rear bars 12 x 12 (step 20's reference R12) | 739.0 (+2.6) | 2.04 / 2.56 / 2.24 | 2.95 / 3.19 / 2.24 | 0.90 | 136.7 | 9.41 | pass | no: it redraws the rear foot B3 (+2.8 g) and the core's lap (+0.1 g), both in the topology pass; a setup change (below) |

The rear face with the 12 x 12 bars reads 2.95 with the layer rule and 3.28 without (step 20: 2.41 and 2.64), but the worst with the layer rule stays the straight-down hit on P3-CS3 until the arm sockets change.

**The floor domes, screened** (the frame model on the step 20 build, every floor dome's law, mass and crown from the bumper column model, the top domes S2; no meshes; the four built rows above agree with their screens within 0.01 m/s with the layer rule and 0.04 without):

| Floor domes | Domes g vs S2 | With the layer rule | Without | Floor dome stroke mm | First mode Hz |
|---|---|---|---|---|---|
| R 18, 25 % (S2, step 20) | +0.0 | 2.04 / 2.54 / 2.26 (P3-CS3; corner B5-B6) | 2.64 / 3.17 / 2.26 | 9.6 | 128.3 |
| R 20, 25 % | +5.4 | 2.02 / 2.58 / 2.55 (P3-CS3; corner T6-B5) | 2.82 / 3.20 / 2.55 | 11.5 | 124.0 |
| R 21, 25 % | +8.5 | 2.03 / 2.62 / 2.54 (P3-CS3; corner T6-B5) | 2.91 / 3.22 / 2.54 | 12.5 | 120.2 |
| R 22, 25 % | +11.8 | 2.03 / 2.65 / 2.54 (P3-CS3; corner T6-B5) | 2.89 / 3.24 / 2.54 | 13.8 | 114.9 |
| R 19, 22 % | +1.4 | 2.13 / 2.57 / 2.30 (P3-CS3; corner P2-B4) | 2.68 / 3.24 / 2.30 | 10.8 | 127.2 |
| R 20, 22 % | +4.0 | 2.11 / 2.59 / 2.46 (P3-CS3; corner B5-B6) | 2.77 / 3.24 / 2.46 | 11.5 | 125.0 |
| R 20, 21 % | +3.6 | 2.16 / 2.59 / 2.38 (P3-CS3; corner P1-B2) | 2.70 / 3.26 / 2.38 | 11.5 | 125.3 |
| R 20, 20 % | +3.1 | 2.20 / 2.59 / 2.27 (P3-CS3; corner P1-B2) | 2.65 / 3.29 / 2.27 | 11.5 | 125.6 |
| R 21, 22 % | +6.8 | 2.10 / 2.62 / 2.54 (P3-CS3; corner T6-B5) | 2.92 / 3.27 / 2.54 | 12.5 | 121.7 |
| **R 21, 20 % (step 21)** | +5.8 | 2.19 / 2.62 / 2.44 (P3-CS3; corner P1-B2) | 2.78 / 3.31 / 2.44 | 12.5 | 122.7 |
| R 22, 22 % | +9.9 | 2.10 / 2.65 / 2.54 (P3-CS3; corner T6-B5) | 3.00 / 3.29 / 2.54 | 13.8 | 117.0 |
| R 22, 20 % | +8.6 | 2.18 / 2.64 / 2.54 (P3-CS3; corner T6-B5) | 2.90 / 3.32 / 2.54 | 13.8 | 118.4 |
| R 20, 28 % | +6.8 | 1.98 / 2.58 / 2.54 (P3-CS3; corner T6-B5) | 2.80 / 3.17 / 2.54 | 11.5 | 123.0 |
| R 18, 30 % | +1.6 | 1.96 / 2.53 / 2.41 (P3-CS3; corner B5-B6) | 2.70 / 3.12 / 2.41 | 9.6 | 127.6 |
| R 18, 20 % | -1.6 | 2.25 / 2.57 / 1.96 (P3-CS3; corner P1-B2) | 2.49 / 3.29 / 1.96 | 9.6 | 128.9 |
| R 20, 25 %, sunk half its own stroke (the node's seat moves) | +5.1 | 2.02 / 2.56 / 2.45 (P3-CS3; corner B0-B1) | 2.81 / 3.18 / 2.45 | 10.5 | 124.5 |
| R 18, 25 %, sunk 0.3 of its stroke (the node's seat moves) | +0.5 | 2.05 / 2.56 / 2.44 (P3-CS3; corner B5-B6) | 2.78 / 3.20 / 2.44 | 9.8 | 128.1 |
| R 18, 25 %, sunk 0.7 of its stroke (the node's seat moves) | -0.6 | 2.04 / 2.70 / 2.02 (P3-CS3; corner P2-B4) | 2.97 / 3.34 / 2.02 | 7.9 | 128.6 |
| top and R 20, 25 % | +8.3 | 2.02 / 2.53 / 2.56 (P3-CS3; corner P2-B4) | 2.82 / 3.14 / 2.56 | 11.5 | 122.9 |

The study's larger dome at 25 % (R 20 to 22) lifts the one-dome hit to 2.54 but lowers the straight-down worst (2.02 to 2.03): eight stiffer domes stop the floor faster and the arm socket reaches its limit sooner. A softer gyroid alone (R 18, 20 %) does the opposite (2.25 / 1.96). A deeper sink (0.7 of the stroke) bottoms sooner (corner 2.02) and moves the node's seat. A larger dome at 20 % gives both: a softer floor for the eight-dome hit and a longer stroke for the one-dome hit. R 21 at 20 % is the best pair: its worst within 0.01 of the best larger dome (R 20 at 20 %, whose one-dome hit stays 2.27) and the one-dome hit 2.44; R 22 at 20 % adds 2.8 g for a lower worst. The lighter rows (R 19 at 22 %, 1.4 g; R 20 at 20 %, 3.1 g) lift the worst for fewer grams but leave the one-dome hit near 2.3.

**Step 21, kept:** the eight floor domes R 21 at 20 % gyroid, sunk S2's 4.2 mm on S2's seat (the node, its cone boss, insert, pilot and clipped hub are step 20's, byte for byte; the M2 x 4 screw and washer the same), the top domes S2. Grams: +5.7 (each floor dome 2.3 to 2.7 g to 3.0 to 3.4 with its screw). It buys, with the layer rule, worst 2.04 to 2.20, mean 2.54 to 2.62, the one-dome hit 2.26 to 2.44; without it 2.64 to 2.76 and 3.17 to 3.31. It costs hover 6.21 to 6.14 min, the first mode 128.3 to 122.7 Hz (heavier floor nodes; the camera mount 155.6 and the FC 520 unchanged), and 3.0 mm of height: the floor domes stand 10.6 mm proud of their hubs (were 7.6), the floor 3.0 lower, so the box funnel meets them 3 mm lower (E). The pack stays at step 20's x (-48.85; the balance would move it 0.08 aft, which moves the core's rear plate): the CG is 0.02 mm further off, and the next build drops the hold.

**Setup changes for the next topology pass** (frame what-ifs on the step 21 build, E; T4 worst / mean / corner):

| Change (part: setup) | With the layer rule | Without | T3 | First mode Hz | Grams (E) |
|---|---|---|---|---|---|
| Step 21 as built | 2.19 / 2.62 / 2.44 (P3-CS3) | 2.78 / 3.31 / 2.44 | 0.94 | 122.7 |  |
| Core: the four arm sockets 13 deep (were 10), the straight-down hit (eight floor domes) as a load case on them at the between-layer strength | 2.59 / 3.09 / 2.44 (B3-CQr) | 2.78 / 3.31 / 2.44 | 0.94 | 122.7 | +0.5 |
| Rear foot B3 and the core's lap: the rear bars 12 x 12 (were 10 x 10) | 2.20 / 2.64 / 2.44 (P3-CS3) | 3.09 / 3.33 / 2.44 | 0.96 | 129.6 | +2.7 |
| Both | 2.74 / 3.12 / 2.44 (B5-CWr) | 3.09 / 3.33 / 2.44 | 0.96 | 129.6 | +3.2 |
| Roof spokes R0-T0 to T6 as 6 x 4 tubes, bores 6.2 in the roof hub and T0 / T2 / T4 / T6 (on step 20) | 2.04 / 2.61 / 2.26 (R0-T0) | 2.67 / 3.34 / 2.26 | 0.74 | 129.8 | about +20 |
| The same, carbon at 60 GPa (on step 20) | 2.21 / 2.48 / 2.32 (R0-T0) | 2.46 / 3.38 / 2.36 | 1.56 | 103.1 | about +20 |
| Head truss rods CB0-HL, CB3-HR as 6 x 4 tubes, bores 6.2 in the core and the head frame (on step 20) | 2.03 / 2.53 / 2.25 (P3-CS3) | 2.64 / 3.15 / 2.25 | 0.88 | 138.9 | about +5 |

The screen's T3 for step 21 reads 0.94 (R0-T0) where the full build reads 0.88: the screen is high on T3 with the larger floor domes (cause not traced, E); the full build is the number, and the screen's T3 column is for comparing rows with each other.

- **Core, the arm sockets (drawn at step 22).** 12 mm already moves the worst off P3-CS3 (on step 20: 2.41); 13 leaves a margin; 15 and 18 read the same as 13 (the rear face takes over). With step 21's domes the worst with the layer rule goes 2.19 to 2.59 (the rear face B3-CQr next). The socket is a drawn attachment the topology keeps; the setup gives it the depth and the straight-down case, the core's own room carries it.
- **Rear foot B3 and the core's lap, 12 x 12 bars (drawn at step 22).** With both, 2.74 / 3.12 / 2.44 with the layer rule (next: the tie B5-CWr at its core socket), 3.09 / 3.33 / 2.44 without; first mode 130 Hz; the swap path 9.4 mm (R12's build). The B3 run takes the 12 x 12 bar as its drawn strut and the rear face hit as a case.
- **Node B0 to B7: the floor domes' keep-out.** The R 21 dome reaches 16.8 mm from the node's centre along its axis (S2 13.8) and wider round the collars: the next node pass keeps that envelope clear (`bumper.keep_out`, R + 0.5). The seat, boss and insert it keeps are step 20's.
- **Roof spokes at low modulus (not worth it alone).** 6 x 4 spokes take T3 0.88 to 0.74 at 120 GPa, but at 60 GPa only 1.82 to 1.56 with 18 tubes still over 1, for about 20 g. The margin at low modulus is the whole 3 mm cage: bend one bought tube first (a three-point bend on a printed jig); if it reads under 105 GPa, the next pass runs with that E and the Euler cases, and the cage tubes that go over 1 are the change, not the spokes alone.
- **Head truss rods 6 x 4 (optional).** First mode 128 to 139 Hz for about 5 g; the camera's own mount already reads 156 Hz against the 100 rule.

## Bumpers S2 (Spark 3 Dec, the bumper study)

The study's Scout pick (`duet/bumpers/STUDY.md`, "Swap-in, Scout"): every dome R 18, gyroid 25 % (rho 0.25), on the cone boss `duet/lib/bumper.py` draws in the node's own frame, sunk half its stroke, held by one M2 x 4 button head (ISO 7380) and an 8 x 0.6 washer into an M2 brass heat-set insert (3.0 long) in the boss (Spark: "design it so we can fit a screw in the middle", "sink it in a lot so the bumper is still able to flex"); no dome on the roof hub. The study's own coupons stay in `duet/bumpers/coupons/` (listed in the coupons README), and the build's own node and dome are coupons 11 and 12.

**Grams: -2.9 g** (739.3 to 736.4): every dome now carries its M2 x 4 button head, 8 x 0.6 washer and brass insert in its own mass (0.49 g), and the R 18 domes still come out lighter on the floor (the eight floor domes -1.6, the four top ones +0.2); the floor nodes' bosses, with the dome sunk half its stroke, are 0.2 to 0.3 g lighter each (-1.5).

**Checks** (step 19 to 20): T4 worst / mean / corner / top 2.56 / 3.00 / 2.65 / 2.99 to 2.64 / 3.17 / 2.26 / 3.21 m/s (with the layer rule 1.96 / 2.42 / 2.57 / 2.28 to 2.04 / 2.54 / 2.26 / 2.44); first mode 130.7 to 128.3 Hz; T3 0.88 to 0.88; hover 6.17 to 6.21.

## 3 mm tubes and sockets that slide (Spark 3 Dec)

Spark: "let's just resize it for the three millimeter then"; "make sure the nodes are made so it's possible to slide in". Every small rod is now a 3.0 x 1.5 x 300 pultruded tube (the listing he is looking at; 57 rods cut from 25 sticks, 5 packs of 8 to buy, the longest 195.7 mm, none over 300; the 6 x 4 tubes, 3 of them, stay: `duet/results/scout_cutlist.json`). Its modulus is not published: E 120 GPa is kept (E) and the frame checks are also run at 60 GPa (`duet/research/scout_parts_maker.md` 13: the sellers publish none, the distributors give 28 to 138 GPa for a 3 mm pultruded rod).

**Sockets** (`socket_finish`, every carbon socket of every printed part, 120 sockets: `D.extra["sockets"]`):
- Bore 3.2 for the 3 mm tube and 6.2 for the 6 mm (P: his PETG fit coupons, axis vertical: OD + 0.3 was loose, the largest v2 coupon fits). Coupon 00 checks it first, in the print's own directions.
- +0.1 and a flat-topped teardrop where the bore lies 45 deg or more off the print's vertical (120 of the 120: on this build every socket lies about 50 to 90 deg off its part's vertical, the cage being a flat disk; E): a horizontal hole prints oval and droops at its top.
- A 0.6 x 45 lead-in at the mouth (E).
- A 1.0 vent from the blind end out through the collar, square to the axis, on the side away from the other sockets and the dome; a 0.8 x 0.8 groove along the bore to the mouth where no hole exits clean (none on this build: every vent exits; E): the epoxy and the air get out, so the tube goes to the bottom.
- Glue: J-B Weld Original on scuffed tube (3 Dec).

**Grams: -3.1 g** (742.4 to 739.3): the 3.0 x 1.5 tube is 8.22 g/m against the DragonPlate 3.175 x 1.83's 8.2, the bores and collars change with it.

**Checks** (step 18 to 19): hover 6.13 to 6.17; T4 2.65 / 3.17 / 2.72 / 3.24 to 2.56 / 3.00 / 2.65 / 2.99; first mode 133.3 to 130.7 Hz; T3 0.71 to 0.88.

**60 GPa margin** (`DUET_CARBON_E=60000`, on the final): T4 2.44 / 3.36 / 2.35 / 3.24 m/s against 2.64 / 3.17 / 2.26 / 3.21 (with the layer rule 2.25 / 2.48 / 2.35 / 2.29 against 2.04 / 2.54 / 2.26 / 2.44); first mode 101.2 Hz against 128.3; camera 110.0 Hz; T3 1.82 against 0.88. At 60 GPa the 3 mm members buckle in the 35 g corner hits: T3 1.82 (the roof spokes R0-T2 and R0-T4, Euler), 22 members over 1 (the four roof spokes, the side diagonals T2-B1 / T4-B5 / T2-B3 / T4-B3 / T0-B1 / T6-B5, the floor ring, the pods' floor rods); at 120 GPa the worst is 0.88. Euler load goes with E, so T3 holds down to about 105 GPa (R0-T2 and R0-T4 first; R0-T0 / R0-T6 at 94, the side diagonals at 88 to 90; E). The first mode (101 Hz) and the camera (110) still pass at 60. The tube's modulus is the number to measure before the cage is glued: one tube on a 250 mm span with 200 g hung at the middle sags 1.4 mm at 120 GPa, 1.6 at 105, 2.9 at 60 (C, d = F L^3 / 48 E I). If it reads over 1.6, the four roof spokes and those side diagonals go to the 6 x 4 tube (a plan, not built).

## Top bumper (Spark 3 Dec)

Spark: "what is the point of the top bumper on the scout it will never hit anything". The roof hub's dome R0 and its seat are off (step 18). **Grams: -1.7 g** (744.1 to 742.4). T4 top (straight up into a ceiling): with the dome 3.47 m/s, without it 3.24 (with the layer rule 2.89 and 2.62); T4 worst / mean / corner 2.65 / 3.22 / 2.71 to 2.65 / 3.17 / 2.72. The dome weighed 1.65 g. Without it the ceiling hit lands on the four top corner domes and fails the rear arm socket on the core (P3-CS3), where with it the hub dome took the hit and the roof hub's bar R0-CR2 failed first. Both readings stay above the worst (2.65 the rear face; 2.07 the floor hit with the layer rule). On the final build the top reads 3.21 m/s, 2.44 with the layer rule.

## Rear short rods printed (Spark 3 Dec)

Spark: "i also dont see the point of the carbon rod on the back of the scout where it really short and we should just use material there instead". Superseded at step 23 (Spark 3 Dec, "rods wherever possible where it saves weight"): the 6 x 4 tubes are back, 16 g lighter (Rods back where lighter).

**What.** The two 6 x 4 tubes from the rear foot B3 up to the core's rear tie nodes (B3-CQ, B3-CQr, 72.7 node to node, 42.7 exposed) are 10 x 10 PCTG bars printed with B3 as one piece. The core and B3 together are 200 long, over the 180 bed, so each bar ends in a lap joint 9 short of its tie node: the strut's outer tongue (6.0) on the core's inner tongue (7.0, grown from the CQ lug down the bar's axis), both 13 wide, 20 long, a 0.1 gap between the prints; two M3 x 10 SHCS a side from outside through 3.4 holes into M3 heat-set inserts in the core's tongue (on hand). Assembly: the inserts first (soldering iron), the tongues together, the four screws from outside with a 2.5 key (about 22 straight, every one passes the screw check). The rear foot prints as one piece (64 x 41 x 38 mm, 16.0 g, solid gate PASS).

**Grams: +12.4 g** (731.7 to 744.1): the two tubes, their four sockets and epoxy out, the bars, tongues, inserts and screws in.

**Checks** (step 16 to 17): hover 6.25 to 6.11 min; T4 worst / mean / corner / top 2.90 / 3.27 / 2.72 / 3.50 to 2.65 / 3.22 / 2.71 / 3.47 m/s; first mode 145.9 to 133.3 Hz; T3 0.73 to 0.71. With the layer rule: 2.09 / 2.84 / 2.72 / 2.92 to 2.06 / 2.74 / 2.58 / 2.89.

**12 x 12 bars (reference, `DUET_REAR_BAR=bar1212`):** 739.0 g (+2.6 g against the final), T4 2.95 / 3.19 / 2.24 / 3.23, first mode 136.7 Hz, with the layer rule 2.04 / 2.56 / 2.24 / 2.44. With the layer rule the worst is the same (the floor hit on P3-CS3, 2.04 against 2.05), so the 10 x 10 stays (DEFAULT): the 12 x 12 buys the rear face hit (2.64 to 3.25 m/s, 2.41 to 2.93 with the layer rule, above the carbon's 2.92 / 2.75) and 8 Hz on the first mode for 2.6 g. The rear face's first failure is in the rear foot's own bar, the cheap replaceable part, which is the right order (rule 7). Spark can take the 12 x 12 with `DUET_REAR_BAR=bar1212`.

## Electronics mounts (Spark 3 Dec)

Spark: "i would like to print cfoupons for the scout camera and body stack so i can check fitting first"; "make sure all the electronics are actually mountable"; then: every electronic at the size its maker gives, every screw able to go in, the servo and the Arducam the ones he got, every hole lined up.

**Method.** Every board and bought part sits on a drawn mount printed with its part (`duet/scout/mounts.py`, design.py `core_mounts`, `em_parts`, step 16), sized from the maker's own numbers where there are any (`nox/dimensions.md` H and M, research `scout_parts_maker`), else E and on the coupons' measure list. Every screw is listed with its head, washer and driver (`D.extra["screws"]`); `duet/scout/screwcheck.py` probes each on the posed meshes: room for the head (and washer) at its seat, and a straight key path along its axis, 4 across, 17 long over an M2 (22 over an M3, research 12), 60 long under the motors. Nothing is screwed into a part that is not drawn to take it. Posts, not standoffs: every board stands on posts printed with the core (6 x 6 and O10), so there is nothing to buy, lose or strip.

| Part (maker size, source) | How it is held | Fasteners | Still guessed (E) | g |
|---|---|---|---|---|
| FC MicoAir743v2 AIO 35A, 36 x 36 x 8, holes 25.5 x 25.5 O3 (maker) | four O10 posts printed with the core, from z -0.5 up to the deck + 2, an M3 heat-set insert (O4 x 6) in each | 4 M3 x 8 SHCS (the FC's kit) from above, 4 inserts | the grommets' height (not published: none drawn) | 10.0 |
| Radxa Zero 3W, 65 x 30, holes 57.85 x 22.85 O2.82 (its STEP, C) | four 6 x 6 posts with the core (pilots 2.2 x 5.5), parts up, the USB-C and HDMI out of the -y side over the rail | 4 M2.5 x 6 pan heads from above, driven through the deck's windows | the underside's clear 6.5 square round each hole; the card's reach | 10.0 |
| Heatsink 5519A, 55 x 19 x 2 copper (retailer listing) | on its own pad on the Radxa's SoC, 2.2 mm of air under the FC's posts | its pad | its mass (18.7 g from its size in copper) | 19.2 |
| UBEC ZTW 8A G2, 48 x 22 x 7 (listing, E) | flat in an open tray off the core's rear plate, on the CQ lugs, 0.15 a side | foam tape, 2 zip ties through the floor's slots | its size (the parts list's UBEC is not named) | 14.0, leads 2.5 |
| RadioMaster XR2 Nano, 16 x 12 x 6 (maker) | an upright sleeve, 0.3 clear, two 0.6 lips over its top corners (snapped in), the tower antenna toward the rear plate's slot | none | the lips' snap | 0.8 |
| MicoAir MTF-02P, 21.6 x 16 x 6.5 (maker) | face down in a drawer under the core's front shelf: two walls, a 1.0 lip under each long edge, a rear stop with the plug's lead slot | 1 zip tie at the front | the SH1.0-4P plug's place | 1.5, plug 0.2 |
| XT60W-M drone side (the XT60W-F housing 20.2 x 15.5 x 8.1, Amass manual) | a pocket under the front floor, 0.2 a side, a 2.0 lip over the housing as its stop, two gussets into the floor | J-B Weld | the male's outline (not published) | 5.0 |
| 4S 1500 pack, 70 x 33 x 32 (P) | the step 14 tray under the core and the velcro strap (unchanged) | 20 x 450 strap | the Zeee listing's 70 x 35.5 x 36.5 also fits | 175.0 |
| 12 V step-down, Mini-360 class (E) | an open-top pocket on the core's front plate, 0.15 a side | 1 zip tie | its size; whether it is needed | 2.0 |
| Light switch (not named, E) | a press-fit pocket under the UBEC tray's rear end, its lever out the back through a 3 x 2.5 slot | press fit | everything | 2.0 |
| 4 usmile 12 V lights, O11 x 26 (listing, E) | a PCTG clip each on the front diagonals (below) | press fit (a drop of CA if loose) | their size | 20.0, clips 6.8 |
| DORHEA SG90, 22.8 x 12.5, ears 27.7 apart (Spark's v5 head library, E) | the head frame's floor and two ear bosses, pilots 1.6 slotted +-0.5 | 2 ear self-tappers (its bag) | every size; the ears' spacing | 9.0 |
| SG90 single-arm horn (E) | on the spline with its centre screw, its arm down in the cradle arm's channel | the horn screw (bag), 2 M1.6 x 6 self-tappers | the arm's width and length | 0.4 |
| Arducam B030401, metal case 36 x 36 x 19.5 (E: not published) | between the cradle's rails (0.6 a side), the bar over it, its back on the arms' front ends | its own 2 side screws (M2 x 4, E) through the rails' slots | the case's size and its screw holes | 45.0; frame 10.8, cradle 5.1 |
| 4 ECO II 2004, base holes 12 x 12 M2 (maker) | the PCTG-CF pods' 2.5 pads | 4 M2 x 6 SHCS and 6 x 0.5 washers each, up from below | the thread depth in the base | 4 x 18.0 |
| Leads: camera USB, SG90, UBEC, lights | camera and SG90 along the boom into the core; UBEC over the rear plate into the deck's rear window; lights below | 2.5 mm zip ties | their lengths | 8.5, 1.5, 2.5, 1.8 |

**Lights ("two strips on the front diagonals").** Read as the cage's two front-face diagonals, the rods from the top front corners down to the nose node (T0-B7 left, T6-B7 right): two usmile LEDs on each, at 0.32 and 0.62 of the rod from the corner, each in a printed C-clip on the rod (bore 3.1, 2.0 walls) with a ring round the light (O11.3, 2.0 wall), the light along +x, the ring outboard of the rod and away from the camera's window. They sit outside the prop discs (keep-out 13.7 mm against 12), out of the downwash (in front of the front discs) and outside the camera's and the flow sensor's view cones (the field checks pass). The other reading (the top deck's diagonals) puts the lights over the props, in the wash and in the keep-out. The LEDs are 12 V parts: the 4S pack is 14.8 to 16.8 V, so they run off a 12 V step-down (Mini-360 class, E, in a pocket on the core's front plate; DEFAULT, not needed if the FC has a 12 V pad: CHECK), through the light switch in its pocket under the UBEC tray's rear end; the leads run up each diagonal to the corner node, along the top of the roof rod to R0 and down into the core, a 2.5 mm zip tie every 60 or so. Cost: 32.6 g and the two pockets in the core (4 LEDs 20.0, 4 clips 6.8, leads 1.8, the buck 2.0, the switch 2.0).

**Motor screws (all 16 holes pass).** Each ECO II 2004 is held by four M2 x 6 SHCS up from below through a 6 x 0.5 washer and the PCTG-CF pad (2.5) into the motor's base (the 12 x 12 square, 16.97 diagonal, dimensions.md M). The washer bears on the pad's underside, in an O6.6 recess cut 2.8 deep through whatever is under the pad (the head and washer, 0.3 round). To give every head a straight 1.5 key path from below, the side arm sockets moved onto the pods' diagonals and the rear pods' hubs 0.5 out; the pads' hole patterns turn to keep every hole inside the pad's plan (pod 1 2 deg, pod 4 88 deg, pods 2 and 3 0 deg; plan margin 0.15 / 0.36 / 0.36 / 0.15 mm). Per hole (`duet/results/scout_screws.json`, every one: key path 60 of 60 mm clear at 4 across, head and washer room clear, seat z 0.3 (the pad's underside; the pad's top, where the motor sits, at 2.8)):

| Hole | Seat x, y, z (mm) | Up into | Head and washer room | Key path (4 across) | Pass |
|---|---|---|---|---|---|
| motor 1 screw 1 | 80.48, 72.30, 0.30 | motor pod 1 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 1 screw 2 | 71.70, 80.48, 0.30 | motor pod 1 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 1 screw 3 | 63.52, 71.70, 0.30 | motor pod 1 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 1 screw 4 | 72.30, 63.52, 0.30 | motor pod 1 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 2 screw 1 | -63.51, 72.00, 0.30 | motor pod 2 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 2 screw 2 | -72.00, 80.49, 0.30 | motor pod 2 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 2 screw 3 | -80.49, 72.00, 0.30 | motor pod 2 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 2 screw 4 | -72.00, 63.51, 0.30 | motor pod 2 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 3 screw 1 | -63.51, -72.00, 0.30 | motor pod 3 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 3 screw 2 | -72.00, -63.51, 0.30 | motor pod 3 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 3 screw 3 | -80.49, -72.00, 0.30 | motor pod 3 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 3 screw 4 | -72.00, -80.49, 0.30 | motor pod 3 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 4 screw 1 | 72.30, -63.52, 0.30 | motor pod 4 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 4 screw 2 | 63.52, -71.70, 0.30 | motor pod 4 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 4 screw 3 | 71.70, -80.48, 0.30 | motor pod 4 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |
| motor 4 screw 4 | 80.48, -72.30, 0.30 | motor pod 4 pad, motor base | clear (M2 x 6 washer 6 x 0.5) | 60 of 60 | yes |

How to install a motor: (1) set the pod on the bench pad down; (2) stand the motor on the pad, its leads toward the core, and turn it until its four threaded holes show through the pad's four holes; (3) from below, put a 6 x 0.5 washer on each M2 x 6 and push it up through its hole (the washer sits flat in its recess); (4) turn each in with a 1.5 hex key straight up from under the pod, two opposite first, snug, not tight (the thread depth in the motor's base is not published: M2 x 6 through 2.5 of pad and 0.5 of washer leaves 3.0 of thread, E: check the screw does not reach the windings before the first flight). Coupon 01 is pod 1's pad with its recesses and key paths.

**Head.** Redrawn round the DORHEA SG90 Spark bought (Amazon B0DFKPVRC2, 2 pack; sizes from his v5 head library, E). Note: his v5 note and the parts list name a Miuzei B0FGQ432JP (CHECK which one goes in; the ear holes are slotted +-0.5 for clones 27.2 to 28 apart). The frame carries the boom and the two truss rods, the SG90 on two ear bosses (its bag's self-tappers into 1.6 pilots) and the idler's 3.3 journal; the cradle tilts on the horn (+y: the horn's arm in the arm's channel, two M1.6 x 6) and on an M3 x 6 idler (-y, threaded into the arm's boss). The camera (Arducam B030401 in its metal case, 36 x 36 x 19.5, E: not published) slides between the cradle's rails (0.6 a side) and takes its own two side screws through the rails' slots (E). The nod range is v5's: -20 (down) to +45 (up), + up; the nod sweep's sign was wrong in the first draw (it turned the head the other way) and is fixed (`mounts.nod_sweep`, a = -d). Swept through the range in 5 deg steps the cradle, camera and horn overlap the frame and the SG90 by 0 mm3 (0: clear); the least gap to any other part is 6.3 mm (the case's lower front corner to the floor rod P0-B7, at -20, nose down; 10.4 at +45). The cradle's two arms are one print: a bar over the case on two gusseted posts ties them, the tilt axis true. Two moves for the 12 mm prop keep-out: the horn's arm points down (up, its paddle stood 7.5 off the front prop discs), and the bar sits 7.5 ahead of the case's back (behind it, its top corners stood 8.8 off). Beside the case there is only the rail's 2.0, and the solid gate's neck rule failed a 3.9 arm hanging on it, so each arm reaches the bar through 4.0: a band along the rail's top, 2.0 outboard of it, from 8 behind the case's back over the arm to the post, and the post and the bar's ends 4.0 out (1.0 over the case's side screws and their drivers; that far forward they stay 14.4 off the discs). The case's back stops on the arms' front ends. +1.1 g.

**Radxa fit.** The board from its STEP model (dimensions.md H: holes at 3.55 / 3.60, 3.60 / 26.45, 61.40 / 3.60, 61.40 / 26.50, O2.82), component side up, ports out of the -y side over the rail. With the UBEC out of the core the Radxa drops 4.8 onto four 6 x 6 posts (pilots 2.2 x 5.5) and the FC's four O10 posts reach under the deck for their inserts. The board's tail stays at x -39.5: at -44.5 the FC's front posts stood over the Radxa's front holes (their key paths 5.1 of 20 clear); at -39.5 the front holes are 4.2 ahead of the posts and every M2.5 is driven through the deck's windows. The boom node CH's hub was trimmed 0.5 off its front (it stood in those windows), the rails dropped 1 and the core's web CW moved to z -18. The Heatsink 5519A leaves 2.2 mm of air under the FC's posts.

**UBEC.** The ZTW UBEC 8A G2 (48 x 22 x 7, 14 g, listing, E: the parts list's on-hand UBEC is not named, measure it) has no room in the core. It lies flat in an open tray off the rear plate, on top of the CQ lugs: 0.15 a side, 2.0 walls and floor, a web under the floor to the rear plate, foam tape under it and two zip ties round its rear end through slots in the floor; its leads out of its front end over the rear plate into the deck's rear window. On its edge (22 tall, as first drawn) its top stood 7.1 mm off the rear prop discs; lowering it on edge ran it into the strap's path over the tray's rear bar and into the rear struts, so it lies flat, its top at z 5.85 (12.15 under the discs' band). The ties sit at its rear end, where a tie's head stays 12 off the discs. The CQ lug cubes (and from step 17 the core's lap tongues) stop at the tray's floor: they stood up to 0.6 into the UBEC's bottom (the fit check read 65.2 mm3 at step 16, 16.6 at step 17).

**Grams: +71.1 g** (660.6 to 731.7). Most of it is what was never counted: the Heatsink 5519A 19.2 (E, from its size in copper), four usmile LEDs 20.0 (E) where the two light strips were 4.8, the screws, inserts and ties 20.1 one by one (a 9.0 lump before), the UBEC's leads 2.5 and the 12 V step-down 2.0 (both E), the LEDs' leads and the flow sensor's plug 1.9; less the XT60W-M 5.0 against the XT60E1-M and its pins' 8.0, and the SG90 and the UBEC 1.0 each under the old lumps: +47.3 bought. Printed: the core +12.7 (the posts, the UBEC tray, the XR2 sleeve, the flow drawer, the XT60W and step-down pockets), the head frame +2.5 and the cradle +2.8 (redrawn round the SG90 and the Arducam case), four LED clips 6.8, the pods, nodes and domes -1.0: +23.8.

**Checks** (step 15 to 16): hover 7.21 to 6.25 min; T4 worst / mean / corner / top 3.06 / 3.37 / 2.86 / 3.43 to 2.90 / 3.27 / 2.72 / 3.50 m/s (P3-CS3); first mode 155.2 to 145.9 Hz, camera 161.5 to 157.8; T3 0.76 to 0.73. With the layer rule 2.41 / 2.98 / 2.86 / 3.02 to 2.09 / 2.84 / 2.72 / 2.92. The mass is the cost: the same frame carries 71 g more, so every hit carries more energy into the same members.

**Also fixed on the way.** A socket cut left zero-volume slivers inside pod 3 (the repo copy's solid check counted 11 inner shells): design.py drops components under 0.01 mm3 from the manifold after the socket cuts (dropped from the trimesh instead, as `duet/lib/design.py` does for the other parts, three nodes came out open and the fit check could not read them); the coupons do the same. The pods' socket pads have a facet, not an edge, on the mirror plane (the solid gate's voxel rays ran exactly along a polygon crease there and read a loose column). The swap check reads the XT60W pair's mating face as the unplug's start (it read the drone side's face as in the plug's path). The XR2's two 0.6 lips over its top corners are a designed overlap (snapped in): the fit check lists the pair with its volume. The rear foot's lap seam starts 1 into the taper (a face-to-face union kept it as an inner wall). The two ties B1-CW and B5-CWr are 6 x 4 tubes in the frame model and the cut list, but the assembly drew and labelled them as the small tube (at step 15 too): each rod group now takes its radius and label from its own rows (the final build only; the masses were always right).

## Merged rods (Spark 3 Dec)

Superseded at step 23 (Spark 3 Dec, "rods wherever possible where it saves weight"): the roof hub's two ties are 3.0 x 1.5 tubes again and R0 a node of its own (Rods back where lighter). `duet/results/scout_merged_rods.json` stays the step 15 record.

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
- **Electronics mounts (step 16):** -0.15 / -0.10 / -0.15 (top +0.06); with the layer rule -0.32 / -0.14 / -0.14 (top -0.10). Mass alone: the speed a joint survives goes as 1 / sqrt(m), and 3.06 x sqrt(660.6 / 731.7) = 2.90, the reading. With the layer rule the floor hit on the rear arm socket P3-CS3 falls 2.41 to 2.09, 0.20 more than the mass gives (2.29): most of the added grams ride in the core, the mass that socket stops.
- **Rear printed (step 17):** -0.26 / -0.05 / 0.00 (top -0.02); with the layer rule -0.03 / -0.10 / -0.13 (top -0.03). The rear face hit becomes the worst without the layer rule: the printed bar B3-CQr at 2.65 (the carbon tie read 2.92 at step 16), 2.31 with the layer rule (2.75); with the layer rule the floor hit on P3-CS3 stays the worst. The first mode falls 146 to 133 Hz: a 10 x 10 PCTG bar is about 11 x softer along its length than the 6 x 4 tube (EA 172 against 1885 kN).
- **Top bumper off (step 18):** 0.00 / -0.05 / 0.00 (top -0.23); with the layer rule 0.00 / -0.15 / 0.00 (top -0.27). Only the ceiling hit moves: it now lands on the four top corner domes and fails P3-CS3 (3.47 to 3.24; 2.89 to 2.62 with the layer rule), where the hub dome took it and the roof hub's bar R0-CR2 failed.
- **3 mm tubes (step 19):** -0.09 / -0.17 / -0.07 (top -0.25); with the layer rule -0.11 / -0.17 / -0.02 (top -0.34). The 3.0 x 1.5 tube at 120 GPa (E) is 19 % less stiff in bending than the 3.175 x 1.83 at 125 (EI 0.447 against 0.555 N m2): T3 0.71 to 0.88 (the roof spoke R0-T2 in Euler, which goes as 1 / EI), the first mode 133 to 131 Hz.
- **Bumpers S2 (step 20):** +0.08 / +0.16 / -0.39 (top +0.23); with the layer rule +0.08 / +0.11 / -0.31 (top +0.16). The S2 dome (R 18, 25 %) is softer and stores less before it bottoms than the R 20 domes it replaces (the study's law, E): a floor dome 1.9 J against 4.2, a top dome 1.4 against 2.2. Hits shared by several domes gain (mean +0.16, top +0.23), but a hit on one floor dome alone now bottoms it and buckles the floor ring rod B5-B6 at 2.26 (the worst corner was the top diagonal T6-B5 at 2.65).
- **Floor domes R 21 (step 21):** +0.12 / +0.14 / +0.19 (top +0.00); with the layer rule +0.15 / +0.09 / +0.19 (top +0.00). A larger dome at a lighter gyroid: the eight floor domes stop the drone more softly in the straight-down hit (the arm socket P3-CS3 last longer) and one dome alone has 12.5 mm of crush before its screw head, not 9.6 (Structure review).
- **Arm sockets 13 and rear bars 12 x 12 (step 22):** +0.30 / +0.01 / -0.01 (top +0.01); with the layer rule +0.54 / +0.49 / -0.01 (top +0.78). The arm sockets hold the straight-down hit, the 12 x 12 bars the rear face (Arm sockets and rear bars).
- **Rods back (step 23):** -0.18 / +0.05 / +0.02 (top +0.13); with the layer rule +0.06 / +0.06 / +0.02 (top +0.13). 17 g lighter, and the 6 x 4 tube is about 8 x stiffer along its length than the 12 x 12 bar (EA 1885 against 248 kN), so the rear face loads it harder: without the layer rule it now fails the tube B3-CQr in stress at 2.88, where the bar held past 3.06 (Rods back where lighter).

The worst is the rear tie tube B3-CQr in stress, at 2.88 m/s (step 22: the floor ring tube B0-B1 buckling at 3.06; step 21: the printed rear bar B3-CQr at 2.76; step 15, the carbon tie in B3-CQr's place: 3.06; step 10: the nose-side top corner, T6-B7, at 2.80). With the print-layer rule on, the worst is the straight-down hit on B5-CWr's socket in the core at 2.80 (step 22: 2.74; step 21: the rear arm socket on the core, P3-CS3, at 2.20).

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

## Hardware (step 23: step 20's less the rear lap's four M3 x 10 and four M3 inserts)

Every screw, insert, tie and small part the build lists (`duet/scout/coupons/coupons.json`, `hardware`; the coupons README has the same list), status from `nox/parts-list.md` and Spark's messages:

| Item | Qty | Status | Note |
|---|---|---|---|
| M2 x 6 SHCS | 16 | CHECK on hand | nox/parts-list.md 'M2 / M3 screws ... on hand' (length not recorded); the motors' own bag may hold M2 x 6 |
| M2 x 6 washer 6 x 0.5 | 16 | to buy | not in the parts list |
| M2.5 x 6 pan head | 4 | CHECK on hand | nox/parts-list.md row 'M2.5 x 6 ... on hand / CHECK' |
| M3 x 8 SHCS | 4 | on hand | the FC kit's |
| SG90 ear self-tapper (bag) | 2 | on hand | the DORHEA SG90's bag (Spark bought it) |
| SG90 horn screw (bag) | 1 | on hand | the SG90's bag |
| M1.6 x 6 self-tapping | 2 | on hand | the SG90's bag (the horn screws) |
| M3 x 6 SHCS | 1 | on hand | nox/parts-list.md 'M3 screws ... on hand' (length CHECK) |
| M2 x 4 camera side screw | 2 | CHECK | the Arducam case's own screws (not published) |
| M3 heat-set insert | 4 | on hand | nox/parts-list.md (Ruthex M3, on hand); the FC's posts (the rear lap's four went with it, step 23) |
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
| carbon tube 6 x 4 | the cut list (5 cuts, step 23) | to buy | nox/parts-list.md |

## Final checks (`duet/results/scout_duet.mesh.json`, `scout_duet.json`; step 23)

**Solid gate:** 0 fails on 40 printed parts (29 files), all on the 180 bed. The coupons: 13 files, every one PASS (`duet/scout/coupons/`).

**Gates (`system_check` t6) pass:**
- Shell closed: 51 cage rods, mirror symmetric.
- Cage first: 18.9 mm (the pack, straight down).
- Probes: 5.66 mm, 0 failures.
- CG: 0.13 mm off the thrust axis, pack in.
- Camera field cone open; camera 20.0 mm and optical flow 48.9 mm inside the hull (`duet/results/sensors/inside_scout.json`); the flow sensor's cone clears everything by 29.5 deg (its half-angle 21; the nearest part, the XT60 plug, 50.5 off its axis).
- Prop keep-out: body 12.05 (FC MicoAir743 AIO), cage 12.54 (rule 12).

**Fits:** 0.1 mm³ (hook-and-loop strap (E)/battery 4S 1500), under tolerance. **Screws:** 44 of 44 pass (`duet/results/scout_screws.json`), the 16 motor holes among them (step 22's 48 less the rear lap's four). **Swap path:** clear, 11.6 mm (the rear tie tube B3-CQ; 9.3 at step 22 with the printed rear bars, 16.4 at step 15), the pack's plan outline down through the bottom ring, its plug pulled first (60.9 clear) (`swapcheck.json`). **Landing:** on the bottom domes, 12.8 mm ahead of the next part (node B7) on the worst tilt checked, 13.3 straight down (node B0). **Stance:** 8 feet touch a flat floor within 0.5 mm, footprint 294 x 273 mm, tip-over 66.3 deg (pack in), the floor taken 15 deg off the feet's crowns at most, 3.8 to 6.2 mm of crush before the contact leaves a cap.

**Frame model:**
- T1 728.3 g, CG 0.13 mm; T2 T/W 5.23, hover 169.0 W, 6.30 min.
- T3 worst 0.92: R0-T6, Euler, corner hit 35 g on UB7 alone.
- T4 worst 2.80 m/s (B5-CWr, dir (+0.00 +0.00 -1.00)), mean 3.18, corners 2.46, top 3.35. Print-layer rule on (`duet/tests/layers.py`); without it 2.88 / 3.37 / 2.46 / 3.35 (B3-CQr, the rear face). Every printed part under 1 between its layers: 0 fails on 23 checked, worst the core 0.33 (B3-CQ's socket, end moment).
- T5 first mode 135 Hz; camera 156 Hz; FC 612 Hz (the core's own mode: the FC is rigid with it).
- Downwash 2.29 % of hover thrust (below the discs 1.94, above 0.35).

**Ball probe** (`duet/results/sensors/ball_scout.json`): the largest ball that reaches the camera is 107 mm.

**Thicker than 2.0, and why** (everything else is 2.0):
- The pack's tray: ceiling bars 3.5 thick, corner guides 2.4, ribs 3 wide: set for the pack's 165 g, which bears on them in every hit but straight down (E). The rear tie nodes' lugs 8 x 8 (the CQ nodes' 6 x 4 sockets and the UBEC tray sit on them).
- The core's two CQ sockets 20 deep for the rear 6 x 4 ties (step 23; the section's own 18): the rear face hit in socket moment with the layer rule (Rods back where lighter). The arms' sockets in the core 13 deep (step 22; the other 3 mm sockets 9 and 10).
- The FC's posts O10 (an M3 insert, 3 round it), the Radxa's 6 x 6 (the attachment rule's post), the head's ear bosses and the cradle's 4.0 bands (the solid gate's neck rule: a 3.9 part on a 2.0 neck reads as a sliver).
- PCTG-CF motor pad 2.5: the motor screws (M2 x 6 and a washer).
- Pod hub +1.0 over the collars: the solid check (sliver void between bores).
- Domes stay on (Spark), but not on the roof hub (step 18).

**Still open:**
- The worst with the layer rule: 2.80 m/s at B5-CWr, the tie from floor node B5 into the core, its core socket in end moment (step 22: 2.74; step 21: 2.20 at the rear arm socket P3-CS3, which step 22's 13 deep sockets moved off). The core's, node R0's and node B3's topology pass reruns on step 23's sockets with the straight-down and rear face hits as cases (the rear foot B3 is gone).
- The carbon's modulus: T3 goes over 1 below about 105 GPa (the roof spokes R0-T2 / R0-T4 first; at 60 GPa about 1.8 and 22 members over). Bend one tube before the cage is glued (3 mm tubes, 60 GPa margin; Structure review: 6 x 4 spokes alone leave 18 over 1).
- A hit on one floor dome alone: 2.43 m/s (step 20 2.26, the S2 dome bottomed; step 19 2.65).
- Without the layer rule the worst is 2.88 m/s at B3-CQr, the rear 6 x 4 tube in stress in the rear face hit (step 22: 3.06, the floor ring tube B0-B1; step 21: 2.76, the printed rear bar B3-CQr).

**Unverified (E):** every bought-part size the coupons README lists under Measure these (the SG90 and Arducam case, the heatsink's pad, the UBEC, the XT60W-M, the strap, the step-down, the LEDs, the motor's thread depth); the 3.0 x 1.5 tube's modulus and its bond (J-B Weld Original); the bores and the teardrop's +0.1 until coupon 00 is printed; the dome crush law printed unfoamed; the 6 x 4 tube's bond in the core's 20 deep CQ sockets (step 23).
