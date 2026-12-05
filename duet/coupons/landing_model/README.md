# Landing model coupons (REDO item 1, 4 Dec)

Five tests (pull-out, side bend, node drop; on one built frame, a tilted drop and a ring-down) that settle the values the landing model cannot get from sources (`duet/LANDING_MODEL.md`, "What only a coupon
settles"), and two for the joint study's picks (tests 6 and 7, 4 Dec). Every file here reads PASS on `python3 nox/solid_check.py` (12 of 12, `coupons.json`; 4 of 4, `coupons_joints.json`). Made by `build.py`
(`python3 duet/coupons/landing_model/build.py`: STLs, the gate, pictures in `pics/`). Sockets are drawn as the frame models
draw them: bore 3.2 for the 3 mm rod, 6.2 for the 6 x 4 tube, depth and wall from the frame jsons (C). Tags: C drawn, E
estimate, F frame model, M mesh, P published.

These are test pieces, not drone parts. They wait for a print and slicing session.

## Files

| File | Count | What it settles | Size mm (M) | g solid (E) |
|---|---|---|---|---|
| `pull_rod3_d9_w2.stl` | 3 | glue shear tau, 3 mm rod, the common 9 mm socket, wall 2.0 | 20 x 20 x 21 | 6.0 |
| `pull_rod3_d13_w3.stl` | 3 | tau at 13.5 mm, wall 3.0: with d9, does pull-out grow with depth | 20 x 20 x 25.5 | 6.6 |
| `pull_rod3_anchor.stl` | 6 | the far end of each 3 mm pull specimen (22.5 deep, holds) | 20 x 20 x 34.5 | 7.3 |
| `pull_tube64_d12_w2.stl` | 3 | tau for the 6 x 4 tube in the common 12 mm socket; or the sleeve breaking across layers first | 26 x 26 x 26 | 11.9 |
| `pull_tube64_anchor.stl` | 3 | the far end of each tube pull specimen (30 deep) | 26 x 26 x 44 | 14.4 |
| `bend_rod3_z.stl` | 3 | socket moment capacity, socket printed upright (layers across the rod) | 24 x 24 x 19 | 7.8 |
| `bend_rod3_xy.stl` | 3 | the same socket printed lying down (layers along the rod) | 33 x 24 x 16 | 12.2 |
| `bend_tube64_z.stl` | 3 | socket moment capacity for the 6 x 4 tube, 18 deep, wall 3.0 | 28 x 28 x 28 | 12.0 |
| `node_drop_scout.stl` | 3 | the Scout foot face and two 3 mm sockets (13.5 deep, wall 3.0) under the 1 kg striker | 58 x 31 x 12.2 | 16.5 |
| `node_drop_cradle_scout.stl` | 1 | fixture: holds the Scout node by its rod stubs, 8 mm from each socket mouth | 104 x 22 x 22.2 | 25.9 |
| `node_drop_overseer.stl` | 3 | the Overseer foot face and two 6 x 4 tube sockets (18 deep, wall 3.0) under the striker | 72.4 x 36.4 x 14.2 | 23.5 |
| `node_drop_cradle_overseer.stl` | 1 | fixture: holds the Overseer node by its tube stubs, 25 mm from each mouth | 152.4 x 22 x 25.2 | 35.0 |

Pictures: `pics/<file>.png` (as printed, side, from below, section; red would be an overhang past 45 deg).

Carbon to cut (E): 3 mm rod, 6 pieces of 60 mm (pull) + 6 of 100 mm (bend) + 6 of 40 mm (node drop); 6 x 4 tube, 3 of 80 mm
(pull) + 3 of 140 mm (bend) + 6 of 55 mm (node drop). Glue: J-B Weld Original, mixed 1:1 by length, rods sanded 120 to 180
grit and wiped with IPA, bores cleaned with a 3.2 or 6.2 drill bit turned by hand (research rules 21, 22). Cure 24 h at room
temperature before any test (J-B Weld's sheet: 15 to 24 h, P).

## Print settings (every file)

Bambu A1 mini, PCTG dried 65 C for 6 h, 0.4 nozzle. Nozzle 270 C, bed 80 C on textured PEI, fan 10 to 30 %, outer wall at or
under 60 mm/s, max 10 mm3/s (research rules 9, 10). Layer 0.16 mm, line width 0.45, 6 wall loops, 100 % infill (as the
nodes), 5 top and 5 bottom layers. As saved: the flat face down, no supports, no brim (the 44 mm tube anchor may take a 5 mm
brim if it lifts). Cradles: any PCTG left over, 4 walls 40 % gyroid. Weigh each part: within 10 % of the solid mass above.
Write the spool and the date on each part's bag: every coupon in one test from one spool and one session.

## The tests

### 1. Pull-out (glue shear tau)
Glue a 60 mm rod into one test block and one anchor (both sockets full depth), or an 80 mm tube into a test block and a tube
anchor. Hang the anchor by a steel pin through its cross hole from something solid; pull the test block down through its pin,
slowly (about 10 s to failure), until it lets go. The forces are large (below), so pull through a lever: a stiff board on a
bolt at one end, the specimen's lower pin 250 mm from the bolt, a luggage scale with peak hold 1000 mm from the bolt (4:1).
Force on the specimen = 4 x the scale's peak.

Record: peak force, which end let go, and how: the rod sliding out clean (glue to the plastic or to the carbon: look at the
rod), or the sleeve breaking across its layers (a flat break at a layer line).

| Specimen | Model's capacity at tau 4 / 6 / 8 / 10 MPa (F: pi d L tau x the layer factor 0.585 for an upright socket) |
|---|---|
| rod, 9 deep | 198 / 298 / 397 / 496 N |
| rod, 13.5 deep | 298 / 446 / 595 / 744 N |
| tube, 12 deep | 529 / 794 / 1058 / 1323 N (the sleeve itself crosses its layers at about 1.1 kN, E: 52 mm2 x 21 MPa) |

Maps to: `socket_shear_MPa` (the model's tau, today 10) = F / (pi d L x 0.585). The d9 and d13.5 pair tests the bond length
cap: if the 13.5 mm socket holds well under 1.5 x the 9 mm one, the model's `bond_cap_d` (3 d) is the right form.

### 2. Side bending (socket bearing and the layer factor)
Glue a 100 mm rod (or a 140 mm tube) into the socket. Clamp the block in a vise by its flats, the rod level. Hang a bag on the
rod at a marked arm a from the socket mouth (rod: 50 mm; tube: 100 mm) and add water or sand in small steps (100 g for the rod,
500 g for the tube) until the socket cracks or the rod tilts more than about 3 deg. bend_rod3_xy goes in the vise with its bed
face down, so the load is across its layers the way the drone's level members load them.

| Specimen | Model's capacity (F: sigma_b d L^2 / 6 x 0.585 at sigma_b 40 MPa) | Load at the arm |
|---|---|---|
| rod, 9 deep, either print | 0.95 N m | 19 N (1.9 kg) at 50 mm |
| tube, 18 deep | 7.6 N m | 76 N (7.7 kg) at 100 mm |

Maps to: `socket_bearing_MPa` x the layer factor = 6 W a / (d L^2), W the load. The model takes the full layer factor in both
prints (its moment check uses the worst of the socket axis and the two bending directions, so both read 0.585): if
bend_rod3_xy holds clearly more than bend_rod3_z, the layer rule is too harsh for level sockets; if they match, it stands.

### 3. Node drop (impact: the bumper rate factor and the sockets' impact strength)
Run the print_v2 seat-block drop first (`duet/bumpers/print_v2/README.md`, Coupons, Drop): its crush per height is the foot's
own force and crush at impact. Then glue two rod stubs (Scout: 3 mm x 40; Overseer: 6 x 4 x 55) into a node drop coupon, screw
the drone's own foot onto it as on the drone (Scout: one M3 into the insert with its washer; Overseer: the plate and two M3),
and lay the stubs in the cradle's grooves, foot up. Drop the same 1 kg striker down the guide tube onto the foot's crown. Clay
in the counterbore over the screw head as the seat drop, read after each drop.

Heights: 2, 4, 6, 8, 10, 15, 20, 25, 30 cm, then up by 10, until a socket cracks or a stub moves in its socket. Coupon 1 finds
the break; coupons 2 and 3 start two steps below it. Then one fresh coupon: 10 drops at 70 % of the break height (does it
crack: the repeat-landing knock-down).

Expected (E, from the model's values at rate 1): Scout socket breaks with about 530 N through the foot (2 x 2.1 N m / 8 mm),
which the Scout foot reaches between 15 and 20 cm; Overseer about 610 N (2 x 7.6 N m / 25 mm), at about 25 cm.

Maps to: (1) the bumper rate factor r = 1.5 x m g (h + x) / E_law(x), x the crush the seat drop measured, E_law the foot law's
energy to x at the built 1.5 (the field's `bumper rate` paths, `duet/LANDING_MODEL.md`); (2) the socket's impact moment
M = F L_s / 2 at the break (F the foot force at that crush from the calibrated law, L_s 8 or 25 mm), so sigma_b x layer x
strength rate = 6 M / (d L^2); over the static bend coupon's value it is the strength rate factor; (3) the 10-drop coupon gives
the knock-down (`knock`).

### 4. Whole-frame tilted drop (the slap; no new print file)
The one thing no coupon shows: a tilted landing touches one side, pivots and slaps the far side, and a boom with a mass on its
end (the Scout's head, the Overseer's head) whips. The picked model is dynamic because of it (`duet/LANDING_MODEL.md`). Check it
once on a built V2 frame before the electronics go in: tape ballast at each electronic's place (its mass from the frame json,
within 10 %), hold the frame tilted 20 deg nose up (the Scout's worst case in the model is tail first, nose slapping), and drop
it onto the floor the drones land on (the model's answer moves from 15.9 to 104 cm between a slippery and a gripping floor, F)
from 5 cm (lowest foot to floor), then 7.5, 10, 12.5 and up in 2.5 cm steps. Film each drop from the side at 240 fps. After each drop look at the head boom's sockets and the joint the model names, and press each rod end for play.

Stop at the first crack, glue line or rod that moves. Record the height and the joint. Maps to: the dynamic model's tilt20 case
on that frame (`python3 duet/tests/landing.py <frame> <assembly> --model v2`); within 30 % of the model's height keeps the
dynamic model; a frame that survives twice the model's height means the slap is over-predicted (damping or the bumpers'
give-back too low), and the quasi-static screen ranks instead until the dynamic model is refit to the film.

### 5. Ring-down (the frame's damping; no print file)
The dynamic model's damping (5 % of critical at the first mode, E) barely moves the Scout but moves the Overseer's worst case,
a side hit on a corner node, from 13.9 to 109 cm across 10 to 2 % (F). Measure it on the same built frame, before the drop
test: hang it from one string, tap one bottom node sideways with a pen, and film that node at 240 fps against a ruler (or
record the ring with a phone's microphone next to it). Read the peak amplitudes a_n over 5 to 10 cycles.

Maps to: zeta = ln(a_n / a_(n+k)) / (2 pi k), and the ring's frequency against the frame model's first mode (a check on the
model's stiffness too). The value goes into `Dyn(zeta=...)` in `landing_model.py`; then rerun `dyn` and `dynvar`.

### 6. Deep and through-bore pull-out (the joint study's Overseer pick, 4 Dec)
The joint study's Overseer pick (`duet/joints/STUDY.md`) runs the bottom ring's 3 mm rod through a 40 mm bore in B7; its
runner-up and its fallback deepen the ring's sockets at B0 / B6 to 30 mm. Both gain only if glue pull-out keeps growing
with the bonded length past about 3 d = 9 mm. The picked model says it grows with the whole depth; shear lag says most of
the load passes through the first 3 to 8 mm of each end (research 3.4, rule 25); tubular bonded joints in carbon level off
past an overlap that depends on the adherends (P, Lavalette et al. 2020, Compos. Struct. 240:112077). With the bond capped
at 3 d the pick reads 8.7 cm (F), today 5.4. Made by `build_joints.py` (same builders and gate; `coupons_joints.json`).

| File | Count | What it settles | Size mm (C) | g solid (E) |
|---|---|---|---|---|
| `pull_rod3_d40_w3.stl` | 3 | pull-out over 40 mm (the pick's through-bore in B7, as a blind socket) | 20 x 20 x 52 | 8.6 |
| `pull_rod3_d30_w3.stl` | 3 | pull-out over 30 mm, wall 3.0 (the runner-up's ring sockets at B0 / B6) | 20 x 20 x 42 | 7.9 |
| `pull_rod3_anchor60.stl` | 6 | the far end of each d30 / d40 specimen, 60 deep (holds while the test end lets go) | 20 x 20 x 72 | 10.1 |

Print and glue as tests 1 to 3 (the same 3 mm carbon the ring uses: 3 pieces of 110 mm for d30, 3 of 120 mm for d40, 20 mm
free between the blocks). Test as test 1, through a 6:1 lever (the specimen 250 mm from the bolt, the scale 1500 mm): the
d40 can take over 2 kN.

| Specimen | Model's capacity at tau 4 / 6 / 8 / 10 MPa (F: pi d L tau x 0.585, upright) | Capped at 3 d (F) |
|---|---|---|
| rod, 30 deep | 662 / 992 / 1323 / 1654 N | 198 / 298 / 397 / 496 N |
| rod, 40 deep | 882 / 1323 / 1764 / 2205 N | the same |

Maps to: F against depth over the four depths (d9 and d13.5 from test 1, d30, d40). A line through the origin keeps the
picked model (no cap) and the pick. A curve that levels off near d9 to d13.5 means `bond_cap_d` near 3: the through-bore and
the deeper sockets then buy almost nothing, and the ring's next candidate is the 6 x 4 tube with a 2 mm cross pin at 0.7 L
(rule 28: a second path after the bond lets go; `o_ring64` in the study, +9.3 g E).

### 7. Boom socket bend at 22 deep (the joint study's Scout boom socket, 4 Dec)
The joint study's cheapest Scout fix (third after the brace and the boom raised 12, `duet/joints/STUDY.md`) deepens the head boom's 6 x 4 socket in the core from 18 to 22 mm. Its model capacity there (bearing x
d L^2 / 6 x 0.585: 11.7 N m static, F) passes the 6 x 4 roll-wrapped tube's own strength (about 10.2 N m, E from P, rules 13
and 14), so its gain rests on which lets go first; the same question caps every deeper boom socket in the field. `bend_tube64_d22_w3.stl` (3 off, 12.6 g solid E, 28 x 28
x 32 mm C), made by `build_joints.py`: glue a 140 mm piece of the 6 x 4 tube and load it as test 2 at 100 mm.

| Specimen | Socket (F, sigma_b 40 MPa x 0.585) | Tube (E) | Load at 100 mm |
|---|---|---|---|
| tube, 22 deep, wall 3.1 | 11.7 N m | 10.2 N m | 117 N (11.9 kg) socket, 102 N (10.4 kg) tube |

Maps to: the tube breaking (or kinking at the mouth) first means a deeper boom socket's gain ends at the tube (the carbon
check, 21.1 cm F, for every depth past about 21 mm); the socket cracking first at about 117 N or more puts the 22 mm socket
at its v2 height (38.7 cm F) for +0.46 g, cheaper than the brace (+1.36 g).

## What each result changes

Each number goes into `duet/tests/landing_model.py` CAP_V2 (the pick) in one PR with its coupon's photo and the table filled
in; `python3 duet/tests/landing_field.py <drone> qscap` reruns the capacity field on it (two to three minutes a drone on a
busy box, M). A value outside the field's range (tau under 4, bearing under 20, rate over 1.4) means the ranking in
`duet/LANDING_MODEL.md` moves: rerun the `dyn` stage too.
