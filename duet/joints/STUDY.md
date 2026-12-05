# Stronger joints for landings (joint study, 4 Dec)

Raise each V2 drone's worst landing on the picked landing model (`--model v2`, `duet/LANDING_MODEL.md`) for the least mass,
with rigid changes only (sockets, through-bores, print directions, members, layout; a second study takes the soft cage
mounts). Spark, 4 Dec: "We will not keep ve faster than 1.5 not really worried about flight collisions since we have
avoidance software more just landing". Target (DEFAULT, the coordinator's reading): no damage from a 30 cm drop (2.43 m/s)
at any tilt up to 30 deg; in-flight hits only as a pass or fail at 1.5 m/s (T4's worst direction).

Tags: P published or measured, M mesh, C CAD, E estimate, F frame model. Every height and speed here is F, every mass change E.

## In short

Target (DEFAULT): no damage from a 30 cm drop (2.43 m/s) at any tilt up to 30 deg, on `--model v2` with the eight
30 deg faces added; in flight a pass or fail at 1.5 m/s. Fields: 25 rigid candidates on the Scout, 25 on the Overseer.

| Drone | Today (F) | Pick (DEFAULT) | Runner-up |
|---|---|---|---|
| Scout | 19.7 cm (1.97 m/s), tilt 20 az 180 (the head's slap): the boom's socket in the core, CH-HB, bending | **3 mm brace HT-CR0, +1.36 g (E): 37.0 cm (2.69 m/s), clears 30**; then one foot UB4 at 30 deg, the arm's socket at cage node B4 (P2-B4) | the boom's socket in the core 12 mm higher, 0 g: 39.8 cm (2.79 m/s), the same next joint; the core's front and the head frame's boom socket are redrawn round it (the boom passes 1.0 mm into today's core) |
| Overseer | 17.2 cm (1.84 m/s), tilt 20 az 135: the bottom ring's rod pulls out of B7 (B7-B0) | **the ring one rod through B7 + T7-T0 sockets 13.5 / 3.0, +1.26 g: 30.9 cm (2.46 m/s), clears 30 by 0.9**; then one foot XB1 at 30 deg, the side tie's socket at cage node B1 (B1-CS+) | the pick + the ring's B0 / B6 sockets 30 + B1-CS / B5-CS sockets 24, +5.01 g: 38.4 cm (2.74 m/s); the pack's hook-and-loop strap governs there, the first joint RB-T4 at 39.8 |

- **Right order.** Both picks and the Scout runner-up move the first failure out of the core onto a cage node's socket
  (B4 on the Scout, B1 on the Overseer), a node that is replaced without taking the drone apart; past the Overseer
  runner-up the pack's strap lets go first, then a cage socket (RB-T4). The picks' carbon checks hold
  (Scout 60.5, Overseer 31.5 cm on the screen: no carbon member reaches its strength first). The cheapest added-gram Scout
  fix, the boom's socket in the core 22 deep (+0.46 g, 38.7 cm), is third: past about 21 mm its socket outlasts the 6 x 4
  boom tube, and the carbon check puts it back at 21.1 cm with the tube breaking inside the core.
- **The spread.** At the sources' high end (glue 8 MPa, rate 1.4) both picks clear with room (Scout 98, Overseer 43 cm, the
  screen). At the low end (glue 4 MPa, rate 1.0, bearing 30) neither does (Scout 9.8, Overseer 13.4), and no rigid
  candidate in either field does (the best lows: Scout 23.8 with the HB-B7 tie, which the full run's corner hit puts at
  19.4; Overseer 13.8): the low end is set by the glue in joints that do not govern today (the Overseer's 9 mm cage socket
  CMB-T4 in the flat drop, the Scout's roof tie R0-CR0 and the arm sockets at the cage), so grams in the governing joint
  cannot buy it. The pull-out coupons settle which end is real. Grams stop at the picks (DEFAULT): each clears 30 on the
  picked model, and the next grams buy nothing at the low end.
- **The Overseer's margin** (0.9 cm) is inside a full run's 10 to 15 % (a case's utilisation is not monotone in height,
  section 1).
  The runner-up is that margin, 3.75 g more for 38.4 cm; it rests on the 6 x 4 side tie surviving past its estimated
  strength (its carbon check, 36.9 on the screen, about 30 on the full run's scale, E) and its 24 mm sockets sit at the
  cage-to-core ties, where a soft mount would go.
- **In flight (T4, 1.5 m/s).** Scout: pass, 2.86 m/s for today and every finalist (a bottom rod buckles, B0-B1; corners 2.09).
  Overseer: fail today (1.28 m/s, nose-on: the nose's 3 mm rods NA-T0 / NA-T7 buckle; corners 1.31) and with every
  finalist (pick 1.49, corners 1.30). Not a joint, so outside this study: 6 x 4 nose rods pass the faces (1.62) but drop
  the corner hit to 0.87 m/s (NA-B7 buckles next), so the nose needs its own system pass (not done here, a pointer).
- **CG.** Every finalist within 0.5 mm of today (rule 3 mm).
- **Fit.** The Scout brace clears every part by 5.0 mm or more (the 12 V step-down 5.0, the core 6.4, the head frame 11.4,
  prop 1's swept disc 12.2) and blocks none of the camera's field. The HB-B7 tie clashes the head frame (-3.8 mm) and the
  tilt servo (-2.1). The raised boom (the Scout runner-up) passes 1.0 mm into today's core and 0.3 mm from the head frame
  (0.4 and 2.2 today), so it needs the core's front redrawn. The Overseer pick is drawn as a bore 3 mm forward of B7's centre, so nothing else moves (moving B7
  itself would re-aim seven sockets in other parts, section 6); the L2's and the side cameras' fields are unchanged
  (6.4, 3.4, 3.3 % blocked today, 0 % by the change).
- **With the soft mounts.** The Scout pick runs from the head frame to the core's roof and the runner-up moves the boom's
  socket in the core, both on the core side, so they work beside an isolated cage; the tie (head to cage node B7) would
  bridge across one. The Overseer pick is in the cage only
  (the bottom ring and the top ring's front rod); the runner-up's B1-CS / B5-CS sockets are cage-to-core ties.

## 1. How the field was run

- **Model.** `--model v2` as `duet/tests/landing_model.py` CAP_V2: glue 6 MPa, bearing 40 MPa, the layer factor (Tsai-Hill,
  PCTG 21 / 35.9), every printed and glue capacity x 1.2 at impact, rods surviving; the dynamic solve (Newmark, damping 5 %,
  Coulomb floor, the bumper laws with give-back). The frames are today's V2 (`duet/overseer/overseer_duet_topo.frame.json`,
  `duet/scout/scout_duet.frame.json`), print directions from their assemblies (`duet/tests/layers.py`).
- **Two kinds of candidate.** A geometry (a member added or resized, a node moved, a mass moved, a socket depth baked into
  the frame) gets its own dynamic solves. A capacity change (socket depth or wall, a sleeve, a node's print direction, a rod
  through a node, the bond cap) does not change the loads, so it is read off the same solves as a probe, the way
  `landing_field.py` reads its capacity sets: one ladder of drops serves the whole capacity field (`duet/joints/study.py`).
- **Stage A (the screen).** Each geometry dropped on five cases at three heights (Overseer: tilt20 az135, one foot XB2, the
  corner on XB7, one foot XB1, flat at 14 / 26 / 48 cm; Scout: tilt20 az180 (the slap), one foot UB3, flat, one foot UB4,
  tilt20 az315 at 16 / 30 / 55 cm), one mirror side, every probe read off the stored histories, the height by the landing
  model's ladder (`ladder_height`). Today reads 18.5 (Overseer) and 20.5 cm (Scout) there against the full runs' 17.2 and
  19.7 to 23.1: a screen to about 10 %, for ranking.
- **Full runs (the finalists).** `study.full`: run_v2 itself (the QS pass over every case, the dynamic screen at 0.3 x the QS
  worst, the top three solved by secant in sqrt(h), every case dropped again at the worst height and any at 0.95 or more
  solved too), with every case of `--model v2` plus the eight faces at 30 deg (`t30`, the target's tilt), the probe's checks
  included (the through-bore). The slap's utilisation is not monotone in height (Scout today: 1.07 at 21.4 cm, 0.97 at 18.8,
  1.04 at 23.3), so a full run's height is good to about 10 to 15 % (today's Scout reads 19.7 here, 23.1 in LANDING_MODEL.md).
- **The spread.** The sources' bracket (`landing_field.py` v2 low: glue 4 MPa, rate 1.0, bearing 30; v2 high: glue 8 MPa,
  rate 1.4), the bond capped at 3 d (shear lag) and the carbon check (rods "bend": |N| / A + M c / I over the section's
  strength) read off the stage A ladder of the matching candidate.
- **Crash.** T4 (`duet/tests/impact.py`, pinned, corners) on each finalist's frame: the 14 directions' worst survivable
  speed against 1.5 m/s.
- **Fit.** Each new or moved member drawn as its carbon cylinder against every part in pose, and the sensor fields cast as
  rays with and without it (`duet/joints/fit.py`).
- **Rules held by every candidate.** Mirror symmetry (every edit on the centre line or on both mirror members); PETG / PCTG
  rigid; carbon only 3 mm (the frames' own 3 mm sections) and 6 x 4 tube in 3.2 / 6.2 bores; walls 2.0 or more; no old
  designs; drawn attachments only (sockets); cage first and the box fit untouched (no member outside the cage, no node moved
  past the hull); rigid only.

## 2. What the sources say about each kind of fix

| Fix | Sources | What it means here |
|---|---|---|
| Deeper socket, pull | Shear lag puts most of a bonded rod's pull through the first 3 to 8 mm of each end; past about 3 d little gain (E, research 3.4 and rule 25, Volkersen). Carbon tubular bonded joints gain with overlap up to a plateau set by the adherends' thickness (P, Lavalette, Bergsma, Zarouchas, Benedictus 2020, Compos. Struct. 240:112077). Design shear 4 to 8 MPa in a printed socket (E, rule 26) | the picked model has no cap (pull-out grows with the whole depth); the 3 d cap is run as a sensitivity on every finalist; a pick that rests on depth needs the depth coupon |
| Deeper socket, bending | Mouth pressure p = 6 M / (d L^2): depth helps bending with the square of L, the cheapest strength a socket can get (E, research 3.4). The frame model's moment capacity is bearing x d L^2 / 6 | a moment-governed joint's height grows about as L^4 (capacity squared) in the model |
| Thicker socket wall | Past 1 x bore the hoop stress barely falls (1.25 p at 1 x bore, 1.08 p at 2 x bore) (E, rule 30) | the model's capacities do not see the wall; the wall-aware probe (Lame hoop factor on bearing) moves nothing that pull-out governs |
| Rod through a node | "pass the rod right through a node and bond both sides" (E, research 3.5 a); never drill the 3 mm rod (E, rule 19) | the ring's two B7 sockets become one bore; only the difference of the two sides' pull loads the bond |
| Cross pin | A 2 mm cross pin at 0.7 L on a 6 x 4 tube gives a second load path after the bond lets go (E, rule 28). Pins carry load after the debond; a few pins barely change the first-failure strength (P, Bianchi, Liu, Joesbury, Ayre, Zhang 2023, Materials 16:3297). In bonded-bolted joints the two share the load until the adhesive fails, then the fastener carries it (P, Luo, Xue, Wang, Zou 2024, Materials 17(9):2117) | a pin raises what survives after first damage, not the first-damage height this model scores: not a candidate here, only the fallback if the depth coupon shows a cap |
| Print direction | Orient each node so no layer plane passes through two socket bores, crash-loaded sockets within 45 deg of Z (E, rule 29); the model's layer factor 0.585 for PCTG across layers (Tsai-Hill, 21 / 35.9, `duet/lib/materials.py`) | B7's ring sockets today lie across its layers; printing it dish up puts both in the layers (gain) but in one layer band (rule 29) |
| Carbon | 3 mm pultruded rod breaks at about 4.8 N m, the 6 x 4 roll-wrapped tube at about 10 N m (E from P, rules 13 and 14); the frame's tube64 section, 600 MPa, gives 10.2 N m. Spark's crashes: the rods survive, the nodes crack (P) | `--model v2` keeps rods surviving; a socket made stronger than its rod or tube moves the first failure into the carbon, so the carbon check is read on every finalist |
| Truss instead of cantilever | A brace or tie makes the head's boom a triangle: the head's inertia goes into the members' axial force instead of the boom's root moment (E, statics); a stiffer mount sees more of the base's acceleration, a softer one less (P, MathWorks, shock response spectrum, practical introduction) | for the Scout's slap (the head whipping on its boom) a 1.4 g member does what no socket can |
| Breaks in the right order | CLAUDE.md: a cheap cage node or foot fails first and is replaced without taking the drone apart | a pick should move the first failure out of the core and onto a cage node, never into a carbon member |

## 3. The field (stage A)

Every candidate on the stage A cases (section 1), ranked by its worst height; g is the change against today (E, the
frames' own section masses and socket collars); cm per g against today's stage A height. Stage A is a screen: it misses the
Scout's corner hits (the HB-B7 tie reads 70.9 here and 19.4 in its full run, on the corner of UB7), and "above the ladder"
means past the top drop (55 cm), extrapolated.

### Overseer (25 candidates)

| Candidate | Kind | g (E) | Worst cm, stage A (F) | Case: check, joint | cm per g |
|---|---|---|---|---|---|
| through + B0 30 + T7-T0 13.5 + B1-CS 24 | combo | +5.01 | 45.4 | one foot XB1 tilt 30: pullout_i P1-CKD+ | 5.4 |
| through + B0 36 + T7-T0 18 + B1-CS 24 | combo | +6.57 | 45.4 | one foot XB1 tilt 30: pullout_i P1-CKD+ | 4.1 |
| print z + ring 30 + T7-T0 18 + B1-CS 24 | combo | +6.79 | 44.9 | one foot XB1 tilt 30: pullout_i P1-CKD+ | 3.9 |
| through + B0 30 + T7-T0 13.5 | combo | +2.37 | 37.6 | one foot XB1 tilt 30: moment_i B1-CS+ | 8.1 |
| through + T7-T0 13.5 | combo | +1.26 | 31.5 | tilt20 az135: pullout_j B7-B0 | 10.3 |
| through + tie | combo | +11.19 | 29.9 | corner hit 35 g: pullout_i T7-T0 | 1.0 |
| ring 36 + T7-T0 18 + B1-CS 24 | combo | +8.57 | 29.5 | tilt20 az135: pullout_i B7-B0 | 1.3 |
| B7 print z | print | +0.00 | 28.5 | corner hit 35 g: pullout_i T7-T0 |  |
| B7 print x | print | +0.00 | 28.5 | corner hit 35 g: pullout_i T7-T0 |  |
| ring 36 | socket | +4.01 | 28.5 | corner hit 35 g: pullout_i T7-T0 | 2.5 |
| ring 45 | socket | +6.68 | 28.5 | corner hit 35 g: pullout_i T7-T0 | 1.5 |
| ring 36 at B7 | socket | +2.00 | 28.5 | corner hit 35 g: pullout_i T7-T0 | 5.0 |
| ring sleeve at B7 | socket | +2.64 | 28.5 | corner hit 35 g: pullout_i T7-T0 | 3.8 |
| ring sleeves | socket | +5.27 | 28.5 | corner hit 35 g: pullout_i T7-T0 | 1.9 |
| through B7 | member | +0.00 | 28.5 | corner hit 35 g: pullout_i T7-T0 |  |
| through + B0 30 | combo | +1.11 | 28.5 | corner hit 35 g: pullout_i T7-T0 | 9.0 |
| through + B0 36 | combo | +2.00 | 28.5 | corner hit 35 g: pullout_i T7-T0 | 5.0 |
| ring twin | member | +10.76 | 27.5 | corner hit 35 g: pullout_i T7-T0 | 0.8 |
| B0 tie | member | +11.19 | 24.1 | tilt20 az135: pullout_i B7-B0 | 0.5 |
| ring 6x4 | member | +9.26 | 23.6 | tilt20 az135: pullout_i B7-B0 | 0.6 |
| ring 30 | socket | +2.23 | 23.4 | tilt20 az135: pullout_i B7-B0 | 2.2 |
| today | base | +0.00 | 18.5 | tilt20 az135: pullout_i B7-B0 |  |
| ring walls 5 | socket | +8.04 | 18.5 | tilt20 az135: pullout_i B7-B0 | 0.0 |
| T7-T0 18/3 | socket | +1.92 | 18.5 | tilt20 az135: pullout_i B7-B0 | 0.0 |
| B1-CS 24 | socket | +2.64 | 18.5 | tilt20 az135: pullout_i B7-B0 | 0.0 |

### Scout (25 candidates)

| Candidate | Kind | g (E) | Worst cm, stage A (F) | Case: check, joint | cm per g |
|---|---|---|---|---|---|
| boom 30 + roof 15 | combo | +2.86 | 71.5 (above the ladder) | one foot UB4 tilt 30: moment_j P2-B4 | 17.8 |
| boom 36 + roof 20 | combo | +5.04 | 71.5 (above the ladder) | one foot UB4 tilt 30: moment_j P2-B4 | 10.1 |
| tie 15/3 | member | +2.80 | 70.9 (above the ladder) | one foot UB4 tilt 30: moment_j P2-B4 | 18.0 |
| tie HB-B7 | member | +1.41 | 70.9 (above the ladder) | one foot UB4 tilt 30: moment_j P2-B4 | 35.7 |
| brace 15/3 + roof 15 | combo | +4.24 | 70.3 (above the ladder) | one foot UB4 tilt 30: moment_j P2-B4 | 11.7 |
| brace + roof 15 | combo | +2.85 | 64.5 (above the ladder) | tilt20 az180: pullout_i HT-CR0 | 15.4 |
| brace + roof 20 | combo | +4.33 | 64.5 (above the ladder) | tilt20 az180: pullout_i HT-CR0 | 10.2 |
| brace + boom 24 + roof 15 | combo | +3.54 | 64.5 (above the ladder) | tilt20 az180: pullout_i HT-CR0 | 12.4 |
| boom core 24 | socket | +0.69 | 62.6 (above the ladder) | flat: pullout_j R0-CR0 | 61.0 |
| boom core 30 | socket | +1.38 | 62.6 (above the ladder) | flat: pullout_j R0-CR0 | 30.5 |
| boom core 36 | socket | +2.07 | 62.6 (above the ladder) | flat: pullout_j R0-CR0 | 20.3 |
| boom core 22 | socket | +0.46 | 61.9 (above the ladder) | tilt20 az180: moment_i CH-HB | 90.0 |
| brace 3mm | member | +1.36 | 60.5 (above the ladder) | flat: pullout_j R0-CR0 | 29.4 |
| brace 3mm 15/3 | member | +2.76 | 60.2 (above the ladder) | flat: pullout_j R0-CR0 | 14.4 |
| CH up 12 | layout | +0.00 | 55.1 (above the ladder) | tilt20 az180: pullout_j R0-CR0 |  |
| brace 6x4 | member | +5.77 | 55.0 | tilt20 az180: pullout_j R0-CR0 | 6.0 |
| struts 6x4 | member | +9.02 | 50.9 | tilt20 az180: pullout_j R0-CR0 | 3.4 |
| diagonal HB-CR0 | member | +1.46 | 40.0 | tilt20 az180: pullout_i HB-CR0 | 13.4 |
| boom walls 5 | socket | +3.90 | 35.2 | tilt20 az180: moment_i CH-HB | 3.8 |
| boom core 20 | socket | +0.23 | 34.6 | tilt20 az180: moment_i CH-HB | 61.3 |
| boom hub 45 | print | +5.00 | 30.6 | tilt20 az180: moment_i CH-HB | 2.0 |
| head back 10 | layout | +0.00 | 26.1 | tilt20 az180: moment_i CH-HB |  |
| servo to core | layout | +0.00 | 21.6 | tilt20 az180: moment_i CH-HB |  |
| today | base | +0.00 | 20.5 | tilt20 az180: moment_i CH-HB |  |
| roof ties 15 | socket | +1.48 | 20.5 | tilt20 az180: moment_i CH-HB | 0.0 |

What the field says:

- **Overseer.** Today's worst is the ring rod pulling out of B7 (glued across B7's layers, 22.5 deep). Every fix that only
  lifts B7 (deeper, sleeved, thicker, printed dish up, a through-bore) stops at 28.5 cm, where the next joint, the top
  ring's front rod T7-T0 (9 / 2.0), pulls out in the corner hit; that joint alone moves nothing (18.5), so the field's
  gains come in pairs: B7 and T7-T0 together. The member changes (a 6 x 4 ring, a twin rod, ties to the core) cost 9 to 11 g
  and do less. Walls do nothing (pull-out governs).
- **Scout.** Today's worst is the head whipping on its boom in the slap: the boom's 6 x 4 socket in the core bends. A
  deeper socket grows as about L^4 (20 mm: 34.6, 22: 61.9 on the screen) but passes the tube's own strength at about 21 mm
  (the carbon check, 21.1 for every depth past it); a member that makes the boom a truss (the brace to the core's roof, the
  tie to the cage) takes the head's inertia as axial force instead. Of the layout moves, raising the boom's socket in the
  core 12 mm does the same for 0 g (the boom and the two head struts then meet the core 18 mm apart, a deeper truss); the
  head 10 back and the servo onto the core barely help.

## 4. The finalists (full `--model v2` with the 30 deg faces)

`study.full` (section 1) on each finalist's frame with its sockets drawn in; low / high and the carbon check read off the
stage A ladder of the matching candidate (a screen), T4 on the same frame, CG shift against today. The eight 30 deg faces
never set a finalist's worst below the v2 cases' own (the pick's tilt 30 az 90 ties its one-foot case at 30.9).

### Overseer

| Finalist | g (E) | Worst cm (m/s) (F) | Case: check, joint | Low / high cm | Carbon check cm | Crash T4 (m/s) | CG shift mm |
|---|---|---|---|---|---|---|---|
| today | +0.00 | 17.2 (1.84) | tilt20 az135: pullout_i B7-B0 | 8.0 / 27.9 | 18.5 (pullout_i B7-B0) | FAIL 1.28 (buckled rod stress NA-T0) | 0.00 |
| through B7 + T7-T0 13.5 | +1.26 | 30.9 (2.46) | one foot XB1 tilt 30: moment_i B1-CS+ | 13.4 / 43.2 | 31.5 (pullout_j B7-B0) | FAIL 1.49 (buckled rod stress NA-T0) | 0.19 |
| through B7 + T7-T0 13.5 + ring 30 + B1-CS 24 | +5.01 | 38.4 (2.74) | one foot XB3 tilt 30: spring capacity the pack's hook-and-loop mount (450 N, E) | 13.4 / 53.1 | 36.9 (rod stress B1-CS+) | FAIL 1.49 (buckled rod stress NA-T0) | 0.28 |
| B7 print z + T7-T0 13.5 + ring 30 | +3.48 | 31.0 (2.47) | one foot XB1 tilt 30: moment_i B1-CS+ | 13.4 / 43.2 | 36.9 (rod stress B1-CS+) | FAIL 1.28 (buckled rod stress NA-T0) | 0.34 |

B7 printed dish up with the ring 30 and T7-T0 13.5 (`o_f3`, no move, no through-bore, +3.48 g) reads 31.0 cm (2.47 m/s, one foot XB1 tilt 30: moment_i B1-CS+): the fallback if the through-bore cannot be drawn or the d40 coupon shows a cap.

### Scout

| Finalist | g (E) | Worst cm (m/s) (F) | Case: check, joint | Low / high cm | Carbon check cm | Crash T4 (m/s) | CG shift mm |
|---|---|---|---|---|---|---|---|
| today | +0.00 | 19.7 (1.97) | tilt20 az180: moment_i CH-HB | 7.7 / 29.2 | 20.5 (moment_i CH-HB) | pass 2.86 (buckled rod stress B0-B1) | 0.00 |
| 3 mm brace HT-CR0 | +1.36 | 37.0 (2.69) | one foot UB4 tilt 30: moment_j P2-B4 | 9.8 / 98.0 | 60.5 (pullout_j R0-CR0) | pass 2.86 (buckled rod stress B0-B1) | 0.12 |
| boom's core socket 12 up | +0.00 | 39.8 (2.79) | one foot UB4 tilt 30: moment_j P2-B4 | 9.9 / 98.3 | 55.1 (pullout_j R0-CR0) | pass 2.86 (buckled rod stress B0-B1) | 0.00 |
| boom core socket 22 | +0.46 | 38.7 (2.76) | one foot UB4 tilt 30: moment_j P2-B4 | 10.7 / 93.3 | 21.1 (rod stress CH-HB) | pass 2.86 (buckled rod stress B0-B1) | 0.02 |
| 3 mm tie HB-B7, sockets 15 | +2.80 | 38.5 (2.75) | corner hit 35 g: moment_j HB-B7 | 23.8 / 98.6 | 70.9 (moment_j P2-B4) | pass 2.93 (stress HB-B7) | 0.48 |
| 3 mm tie HB-B7 | +1.41 | 19.4 (1.95) | corner hit 35 g: moment_j HB-B7 | 23.8 / 98.6 | 70.9 (moment_j P2-B4) | pass 2.60 (moment_i HB-B7) | 0.24 |

The tie at 10 / 2.0 (`s_hbb7`) fails its own B7 socket in the corner hit on UB7 (19.4, below today): stage A had no corner
case, so the ties' low / high and carbon check (read off stage A) miss their governing joint. At 15 / 3.0 (`s_tie15`) it
reads 38.5, but its line clashes the head frame and the tilt servo (section 5). The raised boom (`s_chup`) changes no mass
(0 g, the CG as today).

## 5. Picks and runners-up (DEFAULT)

The rule (the brief): the most cm per gram until the drone clears 30 cm on the picked model, the spread in view, then stop;
the first failure on a cheap cage node, never in the core or in carbon (CLAUDE.md, breaks in the right order).

**Scout: the 3 mm brace HT-CR0 (`scout_brace`), +1.36 g, 37.0 cm (2.69 m/s).** A 3 mm carbon tube (the Scout's own
3 x 1.5 c_struct) from a new socket on the head frame's top (92, 0, 2), behind the camera cradle, to the core's roof node
CR0, 65 mm between centres, sockets 10 / 2.0. The boom and the brace make a triangle, so the slap's moment at the boom's
core socket becomes axial force in the brace (the slap case goes from 19.7 to 53.4 cm). The next joint is the arm-to-cage
socket at B4 in a one-foot landing at 30 deg: a cage node, the right order. Its carbon check holds (60.5, screen), the
bond capped at 3 d still reads 43.6 (screen), T4 is unchanged (2.86 m/s), CG 0.12 mm, the fit clears every part by 5 mm
and the camera's field. Runner-up: **the boom's socket in the core 12 mm higher (`scout_chup`), 0 g, 39.8 cm
(2.79 m/s)**: with CH at z 0 instead of -12 the boom and the two head struts meet the core 18 mm apart instead of 6, so
the head sits on a deeper truss (the slap goes to 55.8 cm); the same next joint (P2-B4), its carbon check holds (55.1,
screen), the 3 d cap reads 43.0, T4 unchanged. It costs no grams but two parts' geometry: the core's boom socket moves
12 mm up, the head frame's HB socket turns about 9.4 deg down (the boom from 3.2 to 12.5 deg below level), and the boom at
its new angle passes 1.0 mm into today's core and 0.3 mm from the head frame (fit; 0.4 and 2.2 today), so the core's
front is redrawn round it. The brace is the pick because it fits as drawn on today's parts (DEFAULT; the raised boom is the
alternative: 1.4 g lighter, for a core and head-frame redraw). Third, the cheapest added-gram fix: **the boom's socket in
the core 18 -> 22 (`scout_boom22`), +0.46 g, 38.7 cm**, but its gain rests on the 6 x 4 boom tube surviving a moment past
its strength: at 22 the socket's model capacity (11.7 N m static, 14.0 at impact, F) passes the tube's (10.2 N m, E), and
the carbon check puts it back at 21.1 cm, the tube breaking inside the core. Spark's crashes say the rods survive (P), but
there the sockets let go first; the bend coupon `bend_tube64_d22_w3` settles which goes first. Not picked: the tie at
15 / 3.0 (38.5, +2.80 g) clashes the head frame and the tilt servo and ties the head to the cage across a soft mount; the
brace 15 / 3.0 and the 6 x 4 brace cost more for the same; the roof ties at 15 lift only the low end (9.8 -> 11.3 with
the brace, +1.48 g).

**Overseer: the ring one rod through B7, T7-T0 sockets 13.5 / 3.0 (`overseer_through`), +1.26 g, 30.9 cm (2.46 m/s).**
The bottom ring's two front rods become one 3 mm rod from B6 to B0, glued through a 40 mm bore in B7 that runs 3 mm
forward of B7's centre on the B0-B6 line (only the difference of the two sides' pulls loads the bond; the frame model moves
B7 3 mm as its stand-in, section 6), and the top ring's front rod T7-T0 gets 13.5 / 3.0 sockets (from 9 / 2.0). The next joint is the side tie's socket at B1 in a one-foot
landing at 30 deg (and its mirror at B5, 31.0): a cage node. Low / high 13.4 / 43.2 (screen), carbon check 31.5 (no carbon
first), CG 0.19 mm. It rests on the bond growing with the bore's whole 40 mm: capped at 3 d it reads 8.7 cm (today 5.4),
so the d40 coupon comes first; if it shows a cap, the ring's next candidate is the 6 x 4 ring with a 2 mm cross pin at
0.7 L (rule 28, +9.3 g E). Runner-up: **the margin (`overseer_margin`), +5.01 g, 38.4 cm (2.74 m/s)**: the pick plus the
ring's sockets at B0 / B6 30 deep and the side ties' sockets (both ends, B1-CS+ / B5-CS-) 24 deep; past it the pack's
hook-and-loop strap (450 N E, conservative) governs, the first joint at 39.8 (RB-T4, a 9 mm cage socket at T4). Its
carbon check (36.9 on the screen, the 6 x 4 side tie in bending at B1) puts it back near 30 on the full run's scale (E),
and its 24 mm sockets are cage-to-core ties: test it with the soft mounts before taking it. Not picked: B7 printed dish up
(`overseer_printz`: no through-bore, the ring's four sockets 30, +3.48 g) reads 31.0, the same as the pick for 2.2 g more,
since the side tie's socket at B1 caps both: the fallback if the through-bore cannot be drawn; the 6 x 4 ring, the twin rods and the ties to the core cost 9 to 11 g and stop under 30.

**What the soft-mount study can combine.** Scout: the brace or the raised boom (both core side) with any cage isolator. Overseer: the pick (cage only) with any isolator; the runner-up only where the isolators leave the B1-CS / B5-CS
ties rigid.

## 6. Socket specs for the node rollout

The frame model runs the pick as B7 and its foot moved 3 mm forward (`overseer_through`, the stand-in for the offset
bore: 3 mm on members of 77 to 240 mm, E). Drawn, B7 stays and only the bore sits 3 mm forward: moving B7 itself would
re-aim seven sockets in other parts by 0.7 to 2.2 deg (the head mount's HL+-B7 / HL--B7, motor pods 1 and 4's P0-B7 /
P3-B7, NA, B0, B6; the fit check reads 0.2 to 1.1 mm into their mouths, `duet/joints/full/overseer__o_through__fit.json`),
past a 3.2 bore's 0.1 mm of play.

Every socket: PCTG, bore 3.2 for the 3 mm carbon, 6.2 for the 6 x 4 tube, a 2.0 fillet at the sleeve's root (rule 31), glued
J-B Weld Original with the carbon sanded and wiped (rules 21, 22). Axes are unit vectors in drone axes (x forward, y left,
z up), pointing from the node into the member (C from the frames).

**Overseer pick (`overseer_through`)**

| Node | Member | Bore x depth, wall | Axis | Note |
|---|---|---|---|---|
| B7 (208.5, 0, -121), stays | the ring B6-B7-B0, one rod | 3.2 through, 40 long (20 each side of B7's mid-plane y 0), wall 3.0 | (0, 1, 0), its axis at x 211.5, z -121: 3 mm forward of B7's centre, on the B0-B6 line | replaces B7's two 22.5 mm ring sockets; one 3 mm rod B6 to B0, 481 mm, glued through B7 and into B0 and B6; B7's print stays as today (build direction (0.37, 0.93, 0), 22 deg off the bore: rule 29 holds); check in B7's CAD that the bore misses NA-B7's socket floor |
| T0 (255.5, 214, 37) | T7-T0 | 3.2 x 13.5, wall 3.0 | (0, -1, 0) | from 9 / 2.0 |
| T7 (255.5, -214, 37) | T7-T0 | 3.2 x 13.5, wall 3.0 | (0, 1, 0) | from 9 / 2.0, the mirror of T0 |
| B0 (211.5, 240.5, -121) | the ring's end | 3.2 x 22.5, wall 3.0 | (0, -1, 0) | as today |
| B6 (211.5, -240.5, -121) | the ring's end | 3.2 x 22.5, wall 3.0 | (0, 1, 0) | as today, the mirror of B0 |

**Scout pick (`scout_brace`)**

| Node | Member | Bore x depth, wall | Axis | Note |
|---|---|---|---|---|
| head frame, new socket HT at (92, 0, 2) | HT-CR0 | 3.2 x 10, wall 2.0 | (-0.988, 0, 0.154) | on the head frame's top behind the camera cradle (the cradle starts at x 105) |
| core, CR0 (28, 0, 12) | HT-CR0 | 3.2 x 10, wall 2.0 | (0.988, 0, -0.154) | beside CR0's roof-tie socket R0-CR0 |

The brace: one 3 mm carbon tube (the Scout's c_struct, 3 x 1.5), 65 mm between node centres (C), 1.36 g with its two collars
(E).

**Overseer runner-up (`overseer_margin`)**: the pick's sockets, and

| Node | Member | Bore x depth, wall | Axis | Note |
|---|---|---|---|---|
| B0 (211.5, 240.5, -121) | the ring's end | 3.2 x 30, wall 3.0 | (0, -1, 0) | from 22.5 |
| B6 (211.5, -240.5, -121) | the ring's end | 3.2 x 30, wall 3.0 | (0, 1, 0) | from 22.5, the mirror of B0 |
| B1 (0, 279.45, -121) | B1-CS+ (6 x 4 side tie) | 6.2 x 24, wall 3.0 | (0.010, -0.983, 0.184) | from 18 |
| core, CS+ (2.5, 29, -74) | B1-CS+ | 6.2 x 24, wall 3.0 | (-0.010, 0.983, -0.184) | from 18; in the core |
| B5 (0, -279.45, -121) | B5-CS- | 6.2 x 24, wall 3.0 | (0.010, 0.983, 0.184) | from 18, the mirror of B1 |
| core, CS- (2.5, -29, -74) | B5-CS- | 6.2 x 24, wall 3.0 | (-0.010, -0.983, -0.184) | from 18, the mirror of CS+ |

**Scout runner-up (`scout_chup`)**

| Node | Member | Bore x depth, wall | Axis | Note |
|---|---|---|---|---|
| core, CH moved to (28, 0, 0) | CH-HB (the head's 6 x 4 boom) | 6.2 x 18, wall 3.1 | (0.976, 0, -0.217) | from (28, 0, -12) and (0.998, 0, -0.055); the core's front redrawn round the boom (it passes 1.0 mm into today's core) |
| head frame, HB (100, 0, -16) | CH-HB | 6.2 x 18, wall 3.1 | (-0.976, 0, 0.217) | re-aimed 9.4 deg (from (-0.998, 0, 0.055)); 0.3 mm from the head frame's body |

The struts CB0-HL / CB3-HR stay; the boom is 73.8 mm between centres (from 72.1). The third, `scout_boom22`: CH (28, 0, -12),
6.2 x 22 (from 18), wall 3.1, axis (0.998, 0, -0.055): 4 mm more inside the core or as a boss on its front face.

The Overseer fallback (`overseer_printz`): B7 printed with its build direction (0, 0, 1) (dish up, both ring sockets in the
layers; rule 29: both in one layer band, so the sleeve's 2.0 fillet matters), the ring's sockets 3.2 x 30 at all four ends,
T7-T0 as the pick.

## 7. Coupons

New in `duet/coupons/landing_model/` (`build_joints.py`, README tests 6 and 7; `coupons_joints.json`), every file through
`nox/solid_check.py`:

| File | Count | Settles | Size mm (M) | g solid (E) | Gate |
|---|---|---|---|---|---|
| `pull_rod3_d40_w3.stl` | 3 | the Overseer pick: pull-out over the through-bore's 40 mm (as a blind socket) | 20 x 20 x 52 | 8.6 | PASS |
| `pull_rod3_d30_w3.stl` | 3 | the Overseer runner-up and fallback: the ring's 30 mm sockets | 20 x 20 x 42 | 7.9 | PASS |
| `pull_rod3_anchor60.stl` | 6 | the far end of each d30 / d40 specimen | 20 x 20 x 72 | 10.1 | PASS |
| `bend_tube64_d22_w3.stl` | 3 | the Scout's third (the boom socket 22): the 6 x 4 tube in a 22 mm socket, socket or tube first | 28 x 28 x 32 | 12.6 | PASS |

Already in `build.py` and used here: `pull_rod3_d9_w2` (the Scout brace's 10 mm sockets), `pull_rod3_d13_w3` (the
Overseer's T7-T0 at 13.5 / 3.0; with d9, d30 and d40 the depth law), `bend_tube64_z` (today's 18 mm boom socket).

## 8. The picks in the frames (behind a flag, off)

Each pick and runner-up is a list of frame edits in `duet/joints/frames.py` PICKS, applied to the frame json the design
writes; no node or part mesh is regenerated, and every flag is off until switched:

- Overseer: `duet/overseer/v2.py` `JOINTS = None` -> `"overseer_through"` (the pick), `"overseer_margin"` (the
  runner-up) or `"overseer_printz"` (the fallback); `duet/overseer/design.py` `frame_json` applies it (`apply_pick`).
- Scout: `P["JOINTS"] = "scout_brace"` (the pick), `"scout_chup"` (the runner-up) or `"scout_boom22"` (the third) in
  `duet/scout/design.py`; `main()`
  applies it after the step 22 / 23 socket depths and rewrites `scout_duet.frame.json`.
- Without a design run: `python3 -m duet.joints.frames <drone> <pick> [out.json]` writes today's frame with the pick's edits
  (the moved node's foot moves with it; a new member gets its section's mass and its sockets).

`duet/tests/landing.py` does not see a through-bore (its socket checks read one socket per member end); `study.full` does
(the probe `through` reads the net pull over the bore). Score the Overseer pick with `python3 -m duet.joints.study full
overseer o_f2 c0 t30`, not with landing.py alone. The node rollout draws the sockets in section 6; the parts' meshes and
the soft-mount study's pick are not touched here.
