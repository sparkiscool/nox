# Overseer Duet

Spark's Overseer (the Unitree L2 mapping drone) rebuilt as one carbon space frame round a printed core. It uses a floating pack and TPU crushers on every outer node, and only parts on hand.

Build: `cd /home/user/nox && python3 -m duet.overseer.design` writes:
- `duet/overseer/overseer_duet.assembly.json`
- `duet/overseer/overseer_duet.frame.json`
- `duet/overseer/meshes/*.stl`

Tests:
- `python3 duet/tests/run_struct.py duet/overseer/overseer_duet.frame.json duet/overseer/overseer_duet.assembly.json --out duet/results/overseer_duet.json`
- `python3 duet/tests/run_mesh.py duet/overseer/overseer_duet.assembly.json --frame duet/overseer/overseer_duet.frame.json --out duet/results/overseer_duet.mesh.json --fit`

Frame: x nose, y left, z up. The prop plane is z 0 and the thrust centre is (0, 0, 0). Units are mm, g and N.

Tags:
- **P** measured
- **M** mesh
- **C** CAD
- **E** estimate
- **F** frame model

## What was built and why

1. **Truss arms, no cantilevers.**
   - Each motor pod is a small printed node on three 6 x 4 tubes: an arm in to the core, a brace out to its side's rim node (B1 / B5), and a leg straight down to its foot under the motor.
   - The baseline's printed arms are 86 to 97 g each, and one snapped a motor off on 9 Nov. Here every pod is held in three directions.
   - Pod first mode is 220 Hz (F), against 126 Hz.
2. **One frame.** The cage is a closed, mirror-symmetric geodesic disk:
   - an octagon roof ring over the props (z 26)
   - a triangulated roof diamond (R0, R2)
   - an octagon rim under the props (z -100)
   - an antiprism side band
   - four feet under the motors (z -118)

   It is tied into the core by the pod arms, foot ties, roof ties and floor ties, all along the x and y axes (the wash-free strips below the props). Every node has concurrent socket axes.
   - Every member is a 6 x 4 tube. As 3 mm rods, the ties and braces buckled in the frame model's 35 g crash cases.
   - Worst crash ratio is 0.994 (F), against 14.0. The baseline's 3 mm rods buckle.
3. **Floating pack.**
   - The 475 g Zeee 4S 5200 rides in a printed cartridge. Its cone boss sits in a cone seat under the core and is pulled up by two closed TPU 95A bands over hooks on the core.
   - Behaviour (E): rigid below 10 x its weight, then 12 mm of soft stroke, then a stop. In a crash the pack's 475 g stops on the bands, not on the frame.
   - Swap from below: push the bands off the hook tips, and the pack, cartridge and bands drop out of the floor opening.
   - The pack x (-133.83) is solved for balance: CG 0.34 mm off the thrust axis, pack in (E), against 3.31.
4. **Crushers.**
   - Every hull node carries a TPU 95A crush dome centred on it: 8 roof domes, 8 rim domes and 4 feet, all with 20 mm of stroke.
   - Each dome is glued on a conical seat printed with its node, so a wall or floor hit strokes TPU before any node or tube takes the load. Because the dome is centred on its node, the push passes through the node centre with no lever.
   - The research found that a rigidly mounted cage does not survive even 1 m/s without compliance between the cage and what it hits.
   - Results (E): the lowest survivable speed rises from 0.80 to 2.88 m/s, and the peak deceleration at 3 m/s falls from 112 to 48.5 g.
   - Four dome files serve the 20 crushers.
5. **L2 on a braced head truss, outside the cage.**
   - The L2 sits at the nose, 17 mm ahead of the front flat and tilted 15 deg, with nothing of the drone in its field.
   - Its printed head mount is held by 12 tubes, none of them a stalk: 2 to the core, 2 to the keel node BM, and 8 to the cage's front nodes (B0, B6, B7, T0, T7, R0).
   - The core and pack sit behind the thrust centre to balance it.
6. **Sensors and electronics.**
   - Front cameras sit on the head mount, either side of the L2.
   - The rear camera sits on a small plate 15 mm aft of the core.
   - The MTF-02P flow sensor hangs under node BM, ahead of the pack, looking down through the floor opening.

Rules held:
- PCTG for rigid parts, TPU 95A only for domes, feet and bands.
- Nothing printed under 2.0 mm.
- Socket bores 6.2 (the 6 x 4 tube), with glue sockets 24 mm deep (4 d) by default. The R2 to CTF roof tie uses 15 mm sockets and the two rear legs use 22 mm, so neighbouring socket bodies do not overlap. The three floor ties use 12 mm (2 d), so the core's hub sleeves, which point fore and aft, keep it inside the bed (177.9 x 122 x 67.7). The R2 to CTR roof tie uses 12 mm too, so its collar on the core stays 12 mm clear of the prop bands.
- Every part fits the A1 mini's 180 mm cube.
- Shortest carbon cut 33.2 mm (the 33 mm rule).
- Body parts 12 mm or more from the prop bands (the core at 12.1: its pod-arm hubs are trimmed level at z -19.1). The cage nodes R0 and R2 are at 10.1 and 10.2 (see the losses).
- Mirror symmetry.

## Metrics against the current Overseer

The tables below come from `duet/results/overseer.json` and `overseer.mesh.json` (current) and from `overseer_duet.json` and `overseer_duet.mesh.json` (Duet), with the same tests and inputs. Every number is a model or mesh result: struct numbers are F and E, mesh numbers are M. Nothing here is measured (P).

Overall: 33 wins (the system check gates counted; compare.py leaves booleans open, so it reads 32 wins, 11 losses, 7 open), 11 losses, 6 ties or open. The repo fit check passes (worst pair 0.0 mm3). Carbon length is the harness's node-to-node count; the tubes actually cut total 16.07 m (cut list below).

| Metric | Unit | Current | Duet | Better | Tag | Result |
|---|---|---|---|---|---|---|
| All-up mass | g | 2907.8 | 2826.2 | lower | E | win |
| CG off the thrust axis, pack in | mm | 3.31 | 0.34 | lower | E | win |
| Thrust to weight |  | 1.87 | 1.92 | higher | E | win |
| Hover throttle |  | 0.597 | 0.589 | lower | E | win |
| Hover power | W | 552.8 | 531.6 | lower | E | win |
| Hover current | A | 37.4 | 35.9 | lower | E | win |
| Hover time (80 % of the pack) | min | 6.68 | 6.95 | higher | E | win |
| Worst load ratio, 35 g crashes and 6 g landings |  | 14.0 | 0.994 | lower | E | win |
| Worst load ratio, 14 crash directions and the flat landing |  | 6.86 | 0.522 | lower | E | win |
| Rod buckling ratio |  | 14.0 | 0.994 | lower | E | win |
| Socket pull-out ratio |  | 0.71 | 0.359 | lower | E | win |
| Socket side-bearing ratio |  | 0.013 | 0.009 | lower | E | win |
| Socket bending ratio |  | 0.421 | 0.2 | lower | E | win |
| Rod / tube stress ratio |  | 0.449 | 0.252 | lower | E | win |
| Prop clearance used in a crash |  | 0.082 | 0.068 | lower | E | win |
| Survivable impact speed, worst direction | m/s | 0.799 | 2.88 | higher | E | win |
| Survivable impact speed, mean of 14 directions | m/s | 1.45 | 4.25 | higher | E | win |
| Survivable speed, single-node corner hit | m/s | 0.786 | 2.05 | higher | E | win |
| Peak deceleration at 3 m/s | g | 112.0 | 48.5 | lower | E | win |
| Peak contact force at 3 m/s | N | 1652.8 | 579.8 | lower | E | win |
| First frame mode | Hz | 77.2 | 142.5 | higher | E | win |
| Motor mount first mode | Hz | 126.3 | 220.6 | higher | E | win |
| Motor mount flex under thrust | mm/N | 0.012 | 0.007 | lower | E | win |
| Camera / sensor mount first mode | Hz | 44.5 | 45.8 | higher | E | win |
| Frame modes the 1P band sweeps through | count | 5 | 1 | lower | E | win |
| Cage ahead of the electronics and camera | mm | 22.3 | 13.2 | higher | E | LOSS |
| Crash probes: cage ahead of every protected part | mm | 16.5 | 2.83 | higher | E | LOSS |
| Crash probe hits on a protected part | probe x part rows | 0 | 0 | lower | E | tie / open |
| Cage shell closed |  | True | True | true | C | tie / open |
| Largest cage opening | mm (inscribed circle between rod surfaces) | 208.5 | 199.8 | lower | C | win |
| Repo system check gates | cage first, probes, shell, balance (system_check) | False | True | true | M | win (booleans are left open by compare.py) |
| Largest ball (radius) that can reach anything inside | mm | 120.0 | 120.0 | lower | M | tie / open |
| Largest ball (radius) that can reach the body | mm | 93.3 | 105.5 | lower | M | LOSS |
| Largest ball (radius) that can reach a motor | mm | 116.8 | 102.2 | lower | M | win |
| Largest ball (radius) that can reach a prop | mm | 120.0 | 120.0 | lower | M | tie / open |
| Hull volume | L | 68.9 | 71.7 | lower | E | LOSS |
| Downwash blocked by the frame | % of hover thrust | 10.2 | 8.32 | lower | E | win |
| Printed mass (solid meshes) | g (solid mesh volume x density) | 1492.8 | 1100.1 | lower | M | win |
| Print time, every part | h | 96.5 | 92.9 | lower | E | win |
| Overhang area past 45 deg | mm2 | 74497.0 | 85882.0 | lower | M | LOSS |
| Support volume | cm3 | 140.6 | 364.1 | lower | E | LOSS |
| Printed parts | instances | 34 | 53 | lower | C | LOSS |
| Distinct print files | files | 23 | 30 | lower | M | LOSS |
| Every part fits the A1 mini bed | 180 x 180 x 180 | True | True | true | M | tie / open |
| Repo solid check fails | parts | 2 | 0 | lower | M | win |
| Carbon pieces to cut | pieces | 77 | 92 | lower | C | LOSS |
| Carbon length | m | 16.0 | 18.8 | lower | C | LOSS |
| Body to prop keep-out, least gap | mm (least body part to a swept band; rule 12) | 2.09 | 12.1 | higher | M | win |
| Cage to prop keep-out, least gap | mm (least cage part to a swept band) | 14.5 | 10.1 | higher | M | LOSS |
| Cage deformation in a crash | mm | None | 0.608 | lower | E | tie / open |

## Where the Duet does not win, and why

Each loss below comes with its reason.

- **Cage ahead of the electronics and camera (13.2 vs 22.3 mm).** The least margin is at the L2, which sits outside the cage by rule so its 75 deg field stays clear. The roof's front edge is the nearest cage member, 13 mm beyond the L2's top and just outside its field cone, which still holds the 3 mm rule.
- **Cage to prop keep-out (10.1 vs 14.5 mm).** The roof diamond nodes R0 and R2 sit at x +-105, just inside the props' reach, and the roof is only 19 mm over the prop plane (to keep the drone 208 mm tall against 232). Their socket collars run down or out through the band height there: R0's two head-boom sockets (18 deg apart, so their collars start 29.5 mm out), R0's keel socket down to BM, and R2's socket down to CTR. A 6.2 bore needs at least 5.1 mm of collar radius, and at those spots anything wider than 4.5 mm is under 12 mm, so no socket depth or angle fixes it: R0 stays 10.09 and R2 10.17 (modelled: even 8 mm sockets leave R0 at 11.6 and R2 at 10.2). Only moving R0 and R2 inboard, which changes the frame, would. The bare tubes clear 12. The body to prop gap is a win and now meets the rule (12.1 vs 2.1 mm).
- **Largest ball that can reach the body (105.5 vs 93.3 mm).** The pack drops out through one large bottom opening, and the probe counts only cage members as shields (not the pack or the core floor), so a 105 mm ball comes up through that opening to the Pi's underside.
- **Hull volume (71.7 vs 68.9 L).** The disk cage spans the props with 12 mm to spare and the L2 stands 17 mm ahead of the front flat, so the hull is a little larger even though the drone is lower.
- **Overhang and support (85882 mm2 and 364 cm3, against 74497 and 141).** The 20 TPU crush domes and the round socket hubs on every node add downward faces that need support. Support volume is an estimate (E).
- **Printed parts and files (53 and 30, against 34 and 23).** The 20 crushers are separate TPU prints (4 files), and the space frame has 23 printed nodes where the baseline has printed arms and plates.
- **Carbon pieces and length (92 pieces and 18.8 m node to node, against 77 and 16.0).** The space frame does with tubes what the baseline's printed arms did (pod braces, legs, ties and the 12 head booms), so there are more pieces. All are 6 x 4 tube, and the drone is still 82 g lighter.
- **Crash probes (2.83 vs 16.5 mm; both pass, no part hit first).** The tightest probe is at the flow sensor. It has to hang under the keel node BM to see the ground, so the BM tray's lip is only 2.8 mm ahead of it. Raising it would not win the metric: the next-tightest protected parts are the swept discs of props 4 and 1 (15.5 and 16.0 mm, roof edge over the nose), also under 16.5.
- **Pack out (not in the table).** The gates (cage first, probes, shell, balance) and fit all pass. Balance passes under the L exception: with the pack out the CG is 29.1 mm off the thrust axis, reported, not gated.
- **Sensor mount first mode (45.8 Hz).** This is a win against 44.5 Hz, but both miss the 100 Hz rule: the 230 g L2 rocks on its 6 x 4 head truss.

## Carbon cut list

There are 92 pieces of 6 x 4 carbon tube, 16.07 m in all and 404 g (C, E). A cut is the centre-to-centre length minus both socket stops. No piece is under 33 mm.

| Role | Socket | Cut mm | Qty | Members |
|---|---|---|---|---|
| arm | 24 | 236.0 | 2 | P0-CFU+, P3-CFU- |
| arm | 24 | 169.0 | 2 | P1-B1, P2-B5 |
| arm | 24 | 168.5 | 2 | P0-B1, P3-B5 |
| arm | 24 | 114.5 | 2 | P1-CRU+, P2-CRU- |
| arm | 24 | 48.5 | 2 | P0-K0, P3-K3 |
| arm | 22 | 47.5 | 2 | P1-K1, P2-K2 |
| boom | 24 | 328.0 | 2 | HL+-CHL+, HL--CHL- |
| boom | 24 | 175.0 | 2 | HL+-B0, HL--B6 |
| boom | 24 | 151.5 | 2 | HU+-R0, HU--R0 |
| boom | 24 | 144.5 | 2 | HU+-T0, HU--T7 |
| boom | 24 | 121.5 | 2 | HL+-BM, HL--BM |
| boom | 24 | 89.5 | 2 | HU+-B7, HU--B7 |
| cage | 24 | 383.0 | 2 | T1-R2, T6-R2 |
| cage | 24 | 364.0 | 3 | T1-T2, T3-T4, T5-T6 |
| cage | 24 | 265.0 | 2 | R2-T2, R2-T5 |
| cage | 24 | 256.0 | 2 | R0-T1, R0-T6 |
| cage | 24 | 231.0 | 2 | R0-T0, R0-T7 |
| cage | 24 | 230.0 | 2 | R2-T3, R2-T4 |
| cage | 24 | 217.0 | 6 | B0-B1, B1-B2, B2-B3, B3-B4, B4-B5, B5-B6 |
| cage | 24 | 202.0 | 6 | T1-B1, B1-T2, T3-B3, B3-T4, T5-B5, B5-T6 |
| cage | 24 | 199.5 | 2 | T7-B7, B7-T0 |
| cage | 24 | 191.0 | 2 | B6-B7, B7-B0 |
| cage | 24 | 176.0 | 2 | K0-B7, K3-B7 |
| cage | 24 | 168.5 | 2 | K1-B3, K2-B3 |
| cage | 24 | 163.5 | 5 | K1-B1, K2-B5, K0-B1, K3-B5, R0-R2 |
| cage | 24 | 124.5 | 4 | K0-B0, K1-B2, K2-B4, K3-B6 |
| cage | 24 | 117.0 | 8 | T0-B0, B0-T1, T2-B2, B2-T3, T4-B4, B4-T5, T6-B6, B6-T7 |
| cage | 24 | 98.0 | 4 | T2-T3, T4-T5, T0-T1, T7-T6 |
| tie | 24 | 248.0 | 2 | K0-CKF+, K3-CKF- |
| tie | 24 | 247.0 | 2 | B1-CSL+, B5-CSL- |
| tie | 24 | 152.0 | 1 | R0-CTF |
| tie | 12 | 143.5 | 1 | BM-CBF |
| tie | 24 | 142.5 | 1 | B7-BM |
| tie | 24 | 138.5 | 2 | K1-CKR+, K2-CKR- |
| tie | 24 | 100.0 | 1 | BM-R0 |
| tie | 12 | 82.0 | 2 | B3-CBR+, B3-CBR- |
| tie | 15 | 34.0 | 1 | R2-CTF |
| tie | 12 | 33.0 | 1 | R2-CTR |

The exact cut of every member is in the assembly's `carbon` list (`cut_mm`).

## Printed parts

There are 53 printed parts in 30 print files. Every file reads PASS on Spark's `tools/solid_check.py`, run on the exact file. Masses are C / E (mesh volume x density).

| Part | Qty | Material | g each | File |
|---|---|---|---|---|
| core (spine, FC and Pi posts, cone seat, band hooks, tie hubs) | 1 | PCTG | 140.4 | core.stl |
| head mount (L2 and front cameras) | 1 | PCTG | 65.9 | head_mount.stl |
| pack cartridge | 1 | PCTG | 31.8 | pack_cartridge.stl |
| rear camera plate | 1 | PCTG | 2.9 | rear_camera_plate.stl |
| motor pods 1 and 4 | 2 | PCTG | 15.6 | motor_pod_1.stl, motor_pod_4.stl |
| motor pods 2 and 3 | 2 | PCTG | 15.0 | motor_pod_2.stl, motor_pod_3.stl |
| roof nodes T0 to T7 | 8 | PCTG | 22.9 to 27.1 | node_t0..t3.stl (T4 to T7 are mirrors) |
| rim nodes B0, B1, B2, B3, B7 (+ mirrors B4, B5, B6) | 8 | PCTG | 22.4 to 41.5 | node_b0, b1, b2, b3, b7.stl |
| roof diamond nodes R0, R2 | 2 | PCTG | 37.9, 32.3 | node_r0.stl, node_r2.stl |
| foot nodes K0 to K3 | 4 | PCTG | 22.0 to 22.9 | node_k0..k3.stl |
| keel node BM (with the flow sensor tray) | 1 | PCTG | 22.5 | node_bm.stl |
| roof crush domes | 8 | TPU 95A | 7.5 | dome_r31_w2p4_t70_win0p50.stl |
| rim crush domes | 7 | TPU 95A | 9.2 | dome_r31_w3p0_t70_win0p30.stl |
| nose rim dome (B7, under the L2 field) | 1 | TPU 95A | 1.9 | dome_r31_w3p0_t25_win0p30.stl |
| foot crushers | 4 | TPU 95A | 8.5 | foot_r33_w2p4_t70_win0p40.stl |
| pack bands, fore and aft | 2 | TPU 95A | 5.5 | tpu_band_fore.stl, tpu_band_aft.stl |

Printed total: 929 g PCTG + 171 g TPU (C, E). Epoxy in the sockets is an extra 15 g (E).

All-up mass is 2826.2 g with the pack (E), against 2907.8 g.

## Wiring and electronics

- **FC stack**: MicoAir743-Lite on the 55A 4-in-1, on 30.5 M3 posts at the core's front. The ESC cap sits beside it. The 5 V UBEC, 12 V buck and XR2 receiver sit on a shelf over the stack.
- **Pi 5 + Active Cooler**: on 58 x 49 M2.5 posts in the aft core. The cooler draws air through the core's side-panel windows.
- **Wires**: the core bundle runs in the 8 mm space under the boards (a box in the assembly). Motor leads run along the arm tubes to the pods, with cable ties on the tubes.
- **L2**: 12 V from the buck. The L2 and front-camera cables run along the lower head booms (HL to CHL) into the core.
- **Rear camera**: on its plate 15 mm aft of the core, with a short lead into the core.
- **Flow sensor (MTF-02P)**: under node BM's tray, looking down through the floor opening. Its lead runs along the BM to CBF tie into the core's nose.
- **Pack lead**: runs up past the cartridge to the ESC, with a service loop so the pack can float 12 mm on its bands. The pack plug is undone before the bands are pushed off for a swap.

## What could not be verified here

- **TPU dome, foot and band laws are estimates (E).** These are the snap-through loads, plateaus, 20 mm stroke, and the band preload and stroke. Every crash-energy number (T4) rests on them, so drop-test one coupon of each dome size before trusting T4.
- **Glue joints.** Socket pull-out, side bearing and moment use the default epoxy and socket data (24 mm = 4 d). The 12 mm (floor ties, R2 to CTR), 15 mm (R2 to CTF) and 22 mm (rear legs) sockets have no coupon yet.
- **Hole patterns and boards.** The FC 30.5 posts, Pi 58 x 49 posts, power shelf, L2 base and camera mounts are drawn to datasheet numbers, not fitted to the parts.
- **Fit.** Every pair passes. The core no longer touches the Pi 5 + cooler envelope (0 mm3; it was 394): the rear end panel's window is 58.4 wide, and the rear foot-tie hubs (CKR) sit 6 mm aft of the core, 28 mm out and 7 mm under its top. The envelope itself is an E box. The head mount's lower middle is notched where the two HU to B7 booms pass. The other overlaps are the declared mount seats (L2, cameras, rear camera plate), each under its allowance.
- **Pack out.** With the pack out, the CG moves 29.1 mm off the thrust axis, which breaks rule 4 in that case. The L2 at the nose has nothing to balance it but the pack, and there is no ballast.
- **Sensor mode.** The L2 mount's first mode is 45.8 Hz (F), against 44.5. Both miss the 100 Hz rule: the 230 g L2 rocks on the head truss.
- **Bottom opening.** The swap opening's share of the floor, and the box funnel against the new cage, were not checked with the box parts.
- **Motor KV.** Propulsion uses the maker table at the KV the harness assumes for both designs.

## Upgrades (not on hand)

- **Stiffer head booms.** Thicker-wall 6 mm tubes, or 8 x 6 tubes where Spark allows them (the rule says 6 and 3 mm only), would raise the L2 mode. Bending stiffness goes up about 2.7 x for 8 x 6, which is about 1.6 x the frequency (E): roughly 75 Hz, still short of 100. Getting to 100 Hz also needs the L2 closer to the core.
- **Coupons first.** One printed TPU 95A dome of each size, drop-tested at 3 m/s, would turn every T4 number from E to P.
- **Thin-wall 6 mm tubes** for the lightly loaded cage members would save mass (E).
- **One dome size** for the roof and rim would cut the dome files from 3 to 2, if a coupon shows the softer law holds the rim hits.

## Research used

- `claude/research/2026-10-11-crash-intact-light-cages.md`: a rigidly mounted cage is not intact at 1 m/s and needs compliance; spans, sockets and glue practice.
- `claude/research/2026-10-19-cage-collision-designs.md`: compliance between cage and core, tough nodes, and the 3 m/s benchmark (EPFL Gimball).
- `claude/research/2026-10-22-non-truss-cages.md`: keep the truss and make it compliant (CogniFly: carbon rods in TPU 95A joints, about 7 m/s).
- `duet/lib/design.py` defaults (from the coordinator's joints research):
  - 6 x 4 socket 24 mm deep (4 d), wall 3.1, 3.0 mm stops
  - carbon E 120 GPa, G = E / 2.6
- `duet/tests/motor_tables.json`: X2216 II with 1045 props, thrust and power.
- The baseline Overseer, as `duet/results/overseer.json` and `overseer.mesh.json` and Spark's repo (read only).
