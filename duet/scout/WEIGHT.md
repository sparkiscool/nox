# Duet Scout weight pass (2 Dec)

Spark's order: weight and hover time first, then little prop-wash blockage, then crash survival, with each cut's crash cost shown. Then: keep the TPU crush domes and size the cage for occasional collisions under a speed limit. Then: the research carbon pick, and a fast battery swap.

Every row is built by `duet/scout/design.py` with `DUET_LADDER=<n>` (the first n steps on). The final build is all six steps. Numbers come from the frame model (`duet/tests/run_struct.py --wash`, using T7 downwash measured on the same build). The rows are in `weight_ladder.json`, which the page reads.

## Ladder

| Step | Mass g | Change g | Hover min | Wash % | T4 worst / mean / corner m/s | First mode Hz | T3 worst | Cage g | Kept |
|---|---|---|---|---|---|---|---|---|---|
| Baseline (826 g build, domes on) | 826.5 | | 4.92 | 6.88 | 3.01 / 3.32 / 2.55 | 155.6 | 0.69 | 294.7 | start |
| Domes dropped (reference) | 754.3 | -72.2 | 5.63 | 6.56 | 1.66 / 1.93 / 1.51 | 164.2 | 0.91 | 222.4 | no, Spark keeps the domes |
| 1 Slim nodes: 2.0 walls, no hub over the collars | 798.8 | -27.7 | 5.17 | 6.78 | 3.06 / 3.37 / 2.59 | 156.7 | 0.67 | 266.7 | yes |
| 2 Cage v2: one roof hub, pods in the floor, 68 rods | 723.7 | -75.1 | 6.19 | 4.19 | 1.50 / 3.49 / 1.52 | 82.0 | 1.08 | 225.8 | yes |
| 3 Lighter pods and parts | 711.1 | -12.6 | 6.38 | 3.83 | 1.50 / 3.50 / 1.52 | 82.6 | 1.07 | 226.3 | yes |
| 4 Cage tune: taller hub with its own dome, side diagonals | 715.0 | +3.9 | 6.34 | 3.72 | 3.19 / 3.65 / 2.84 | 189.3 | 0.96 | 225.8 | yes |
| 5 Carbon tube 3.175 x 1.83 everywhere, 2.0 socket walls | 699.1 | -15.9 | 6.52 | 3.94 | 2.95 / 3.67 / 2.73 | 189.0 | 0.80 | 210.4 | yes (the pick; 2.0 round every bore, DEFAULT) |
| Same tube on 3.0 socket walls (reference) | 748.3 | +49.2 vs 5 | 5.91 | 4.09 | 3.10 / 3.55 / 2.65 | 186.2 | 0.86 | 246.8 | no, 49 g for a boss rule meant for counterbores and access cuts |
| 6 Fast swap: snap-latch cartridge, panel XT60 (final) | **717.9** | +18.8 | **6.27** | **4.07** | **2.79 / 3.38 / 2.50** | 189.3 | 0.83 | **210.3** | yes |

Final against the baseline: 108.6 g lighter, hover 4.92 to 6.27 min (+27 %), downwash 6.88 to 4.07 %, T4 worst 3.01 to 2.79 m/s, mean 3.32 to 3.38, worst corner 2.55 to 2.50. The first elastic mode goes from 156 to 189 Hz. The camera mount is at 161 Hz.

**Socket walls are 2.0 (DEFAULT).** The print rule is nothing under 2.0; the 3.0 boss wall rule is for counterbores and access cuts, not tube sockets. A 3.0 wall round every bore would cost 49 g (699.1 to 748.3 on the tube cage) and 0.6 min of hover; it stays in `design.py` as a comment. Nothing is thicker than 2.0 unless the solid check or the frame model asked for it (list below). The tube's thin wall carries no hoop fibres, so a bonded split coupon (tube in a 2.0 and a 3.0 PCTG socket, pulled and bent) is the first test before Spark buys tube.

## Cage mass (nodes + cage rods + domes; the seats are printed into the nodes)

| | Nodes and seats | Cage rods | Domes | Cage total |
|---|---|---|---|---|
| Baseline | 159.0 | 82.5 (80 rods 3.0) | 53.1 (20) | **294.7** |
| Final | 98.5 | 55.9 (68 tubes 3.175 x 1.83) | 55.9 (21, one on the roof hub) | **210.3** |
| Final on 3.0 socket walls (reference) | 140.1 | 55.9 | 50.8 | 246.8 |

## Crash cost of each kept step (T4 worst / mean / corner, m/s)

- **Slim nodes:** +0.05 / +0.06 / +0.05. The lighter nodes put less mass behind each hit.
- **Cage v2:** -1.56 / +0.12 / -1.07. A top hit lands on the bare roof hub and buckles its two 3 mm ties to the core.
- **Lighter parts:** 0.00 / +0.01 / 0.00.
- **Cage tune:** +1.69 / +0.15 / +1.32. A 17.5 mm dome on the roof hub (+3 g) takes the top hit.
- **Carbon tube (2.0 walls):** -0.24 / +0.02 / -0.11. The lighter tube buckles a little sooner on the floor rods. On 3.0 walls it read -0.09 / -0.10 / -0.19.
- **Fast swap:** -0.16 / -0.29 / -0.23.
  - About -0.14 of the worst is the floating seat given up: the same build with the float made rigid read 3.05 against 3.19.
  - The rest is the 19 g, at the rear.

T4 survivable speed by direction (final; baseline in brackets):

| Direction | m/s |
|---|---|
| +x nose | 2.79 (3.07) |
| -x tail | 3.23 (3.14) |
| +y | 3.03 (3.01) |
| -y | 3.03 (3.01) |
| +z top | 3.30 (3.09) |
| -z keel | 3.18 (3.20) |
| Down diagonal +x+y | 3.39 (3.83) |
| Down diagonal +x-y | 3.39 (3.79) |
| Down diagonal -x+y | 3.32 (3.98) |
| Down diagonal -x-y | 3.38 (3.98) |
| Up diagonals | 3.73 to 3.92 (the baseline does not list them) |

The worst is the nose, on B7-K3 (a buckled floor rod). The worst corner is 2.50 (2.55), on B0 alone, with B7-B0 buckling. The -x down diagonals differ by 0.05 because the contact solver picks different node sets (UK1-UK0-UB1 against UK3-UK2-UB5). The frame is mirror symmetric.

## What changed, step by step

1. **Slim nodes.** Socket walls 2.0 and 2.0 between bores, with no hub over the collars. Socket depths are kept (3 d).
2. **Cage v2.**
   - The R diamond, Q and M split nodes and the F floor nodes are gone. One roof hub R0 now carries 8 spokes to the top ring, plus a V of two ties down to the core's front and rear deck bosses.
   - The pods are cage nodes in the floor. Each pod's fan of floor rods doubles as its motor arms. The other floor members run between the discs.
   - The 12 truss arm rods are gone.
   - The rear keel nodes moved inboard and behind the pack, out of the rear streams.
   - Carbon: 105 pieces, 8.53 m before; 81 pieces, 7.56 m after.
3. **Lighter parts.**
   - Pods have a 4 mm pad inside the bell's own footprint (r 12), so no ring sits in the slipstream.
   - The pods use the slim node sockets.
   - The cartridge end walls and the camera cradle back plate have windows.
4. **Cage tune.**
   - The hub is 40 over the top ring: shorter, steeper spokes, and corner-hit T3 is under 1.
   - The roof hub has its own dome.
   - The seat sphere is 7.0 (was 7.7). The dome half-angles stay 47 to 60 deg; 5.0 was tried and is too narrow.
   - Rear keel nodes at y 22, with rear tie lugs at y 22, z 0.5, which is 12 under the rear discs.
   - One side diagonal each side, K0-CB1 and K3-CB2, takes the core's pitch mode from 82 to 190 Hz. Two 6 x 4 rear tubes reached only 145 Hz and weighed 8 g more.
   - The nose's bottom node is 2 lower, so its rods clear the camera.
5. **Carbon tube.** Every carbon member except the head's 6 x 4 boom is the DragonPlate pultruded 3.175 x 1.83:
   - 8.2 g/m (against the rod's 11.4).
   - A 5.29, I 4.44, E 125 GPa, 800 MPa compressive (typical).
   - Bore 3.38 (OD + 0.2), socket wall 2.0 (`SOCKET_WALL`, DEFAULT; 3.0 is the commented option, +49 g).
   - Socket depth 3 d (9.5) for the cage and 3.33 d (10.6) for the ties and head rods.

   No member fails with the tube (T3 worst 0.80, T4 plateaus only), so the runner-up (3.96 x 2.64) is not used. One line swaps either: `P["CARBON"]` per class, cage and struct, in `design.py`; `carbon_sections` builds the section.

   Two side fixes:
   - The rear tie boss is 1 mm up (`TIE_Z_REAR` 8) so its wall clears the Radxa.
   - The pods carry 1 mm of hub over the collars, so no sliver void forms between the 3.38 bores (solid check).
6. **Fast swap.** See below.

Still open:
- Rod count is 68 cage members. That is over the 62 asked for: going lower means a square-celled cage with cells over 110 mm. Today's largest cell is 108 mm (71 before).
- The sphere probe reaches 61 mm (41 before), against the props. Both are reported, not gated.

## Every carbon member, final (cut length mm; all 3.175 x 1.83 tube except the boom)

| Group | Members and cut lengths (mm) | Total |
|---|---|---|
| Roof spokes | R0-T0..T7: 165 each | 8, 1320 |
| Top ring | T0-T1, T2-T3, T4-T5, T6-T7: 54 each; T1-T2, T3-T4, T5-T6: 187 each; T7-T0: 190 | 8 |
| Sides | T-B diagonals: 57 x 8, 100 x 4, 111 x 2 | 14 |
| Bottom ring | B-B: 113 x 6, 114 x 2 | 8 |
| Floor fans (pods) | P0-B7 / P3-B7 97, P0-B0 / P3-B6 67, P0-B1 / P3-B5 93, P0-K0 / P3-K3 80, P1-B1 / P2-B5 93, P1-B2 / P2-B4 67, P1-B3 / P2-B3 91, P1-K1 / P2-K2 64, P1-K0 / P2-K3 98 | 18 |
| Floor between the discs | B1-K0 / B5-K3 118, B7-K0 / B7-K3 119, B3-K1 / B3-K2 64 | 6 |
| Keel ring | K0-K1 / K2-K3 91, K1-K2 33, K3-K0 42 | 4 |
| Ties | R0-CR0 75, R0-CR2 70, K0-CB1 / K3-CB2 77, K1-CB1 / K2-CB2 59, K0-CB0 / K3-CB3 27, K0-CM / K3-CM 31 | 10 |
| Head | CB0-HL / CB3-HR 66; boom CH-HB 69 (6 x 4 tube, unchanged) | 3 |

The baseline had 105 pieces:
- 80 cage rods (7301 mm)
- 12 arm rods (662)
- 6 short ties and 2 roof ties (259)
- 2 rear keel ties in 6 x 4 tube (107)
- 2 head rods (133) and the boom (69)

The final has 81 pieces, 7557 mm. Four ties (K0-CB0, K3-CB3 27, K0-CM, K3-CM 31) and K1-K2 (33) are at or under the 33 mm break-even length. They were short in the baseline too. They are open for printing into their nodes.

## Fast swap (step 6)

Spark: "a quick way to connect and disconnect to switch new batteries, the xt60 plug is fine".

**Cartridge.** It stays on the pack through its charges, strapped once and never threaded at the drone. It carries:
- The female cone hub, as before.
- The pack's own XT60, clamped upright in a pocket on the rear end of the top plate, face up.
- A PCTG snap arm on each end wall: 3.4 x 10, 37 long, 2.5 off the wall, rooted at the sole. Each arm has a barb at the top (2.5 out, flat catch face down, a ramp on top) and a 2.4 thumb tab 3.5 proud, low on the arm.
- A 2.5 top plate (2.0 before), so the solid check's neck test holds.

**Drone side (printed into the core).**
- A holder off the rear plate: a 3.0 plate on two 3.5 x 18 webs. It carries the panel XT60E1-M flange down on two screw bosses (20.5 apart) and hangs the rear keeper.
- A front keeper bar (5.5 x 7) on posts from the rails.
- Four short guide fins with 1 mm lead-ins, outside the top plate.
- The cone tip is 0.5 shorter so it clears the thicker plate.

The XT60E1-M sits rigid. The pack plug's face is 1.5 under the flange at seat, with 6.0 engaged. Its pigtail goes through the rear plate's slot.

**Swap.**
1. Squeeze the two end tabs toward the pack, about 19 N each (E, hand calc), and pull the pack down. The XT60 lets go at 18 to 44 N.
2. Push the new pack up on the cone and fins until both barbs click.

Time: about 5 to 10 s (E), against roughly 30 to 60 s (E) for two slings and a strap.

**Grams against the band design: +18.8 g** (699.1 to 717.9):
- Cartridge +6.6
- Printed core about +11.2: holder, keepers, fins
- XT60E1-M with cups +8 (E)
- Two TPU slings -7.0

The band design counted no drone-side mating plug, about 4 g (E). Like for like, the swap is about +15 g.

**Holding.** Hand calculations, E, PCTG yield about 45 MPa:

| Load | Total | Per barb | Barb shear | Barb root | Arm | Front keeper | Rear webs |
|---|---|---|---|---|---|---|---|
| 35 g design crash | about 69 N | 34 N | | | | about 6 MPa | |
| Worst survivable keel-first hit (245 g) | about 480 N | 240 N | 8 MPa | 20 MPa | 10 MPa | 40 MPa (the weakest piece) | 24 MPa |

The arm strain to release is 0.9 %. The mate push of 18 to 44 N goes into the holder and the two barbs.

**Crash.** The latch holds the pack rigidly. A float would work the mated XT60 and unseat it. The floating seat's stroke is given up: -0.14 m/s T4 worst (measured with the float made rigid on step 4). A TPU 95A ring on the cone under a small preload could get some of it back. It is not drawn.

**Checks.** On the final:
- Swap drop path clear on the cartridge's own outline.
- Keel nodes 7 (front) and 3 (rear) further out, so the arms' paths clear the keel.
- Fits 0 over tolerance.
- Solid check 0 fails.
- Prop keep-out: body 12.05, cage 12.23.

## Final checks (`duet/results/scout_duet.mesh.json`, `scout_duet.json`)

**Solid gate:** 0 fails on 50 printed parts, all on the 180 bed.

**Gates (`system_check` t6) pass:**
- Shell closed: 68 rods, mirror symmetric.
- Cage first: 23.9 mm.
- Probes: 11.3 mm.
- CG: 0.15 mm off the thrust axis, pack in.
- Camera field cone open.

**Fits:** 0 over tolerance (0.1 mm³ strap and pack).

**Swap path:** clear (swapcheck on the cartridge outline).

**Frame model:**
- T3 worst 0.835: R0-T7, Euler, in the Duet-only corner case.
- T5 first mode 189 Hz; camera 161 Hz; FC 3600 Hz.

**Thicker than 2.0, and why** (everything else is 2.0):
- Snap arms 3.4 x 10 with a 3.5 tall root block: the solid check's neck test.
- Cartridge top plate 2.5: the neck test.
- Rear holder plate 3.0, webs and keeper posts 3.5: the neck test (posts) and the pack's crash load (plate, webs).
- Keeper bars 5.5 x 7: the keel-first crash load (40 MPa at the worst survivable hit).
- Pod hub +1.0 over the collars: the solid check (sliver void between bores).
- Domes stay on (Spark).

**Unverified (E):**
- The XT60 and XT60E1-M envelopes and the 6.0 engagement.
- Snap forces and stresses (hand calculations).
- The tube's typical properties and its bond (the coupon test above).
- The dome crush law (domes study).
