# v2 bumpers: Scout S2 and Overseer OS1 (4 Dec)

The bumper research pick, made: one full uncut dome or foot per node on the raised PCTG face (no slots), retention that lets
go before the insert (Scout 362 N, one M3; Overseer 796 N, a captured PCTG plate and two M3), hard landings as case one.
Shape and load path first, density second (Spark 4 Dec: "as conpact and lightweight as possible"; no annealing).

Made by `duet/bumpers/v2pick.py` (the picks, from the runs in `duet/bumpers/runs/v2/*.jsonl`, into `choice.json`) and
`duet/bumpers/v2build.py` (print files, the gate, pictures, `results.json`). Every STL here, modifiers included, reads PASS on
`nox/solid_check.py` (20 of 20). Tags: C drawn, E estimate (crush and mass model, `v2.py`), F frame model (`v2land.py`,
node-only, sockets x 1.5), M mesh, P published.

## The picks, numbers first

Landing heights are the height each case survives, cm (F). Today = the domes on the drones now (S0).

### Scout (8 feet, 4 tops)

| | Form | g fitted (E) | proud (C) | worst | flat | tilt 20 | drops |
|---|---|---|---|---|---|---|---|
| today S0 | sunk gyroid dome, slotted | TPU 2.18 + M2 | | 93.5 | 174.2 | 143.4 | 1.5 m whole |
| plainest that meets | gyroid dome R21 H15, 30 % | 3.67 | 12.0 | 100.2 | 135.3 | 159.7 | breaks at 1.5 m |
| **foot DEFAULT** | flat hex-core dome R32 H12, hex 30 % | **3.24** | **9.3** | **102.7** | **203.7** | **130.5** | **1.5 m whole** |
| foot alternative | flat-plateau hex column r14 H11, hex 30 % | 3.31 | 9.0 | 102.5 | 195.7 | 138.3 | 1.5 m whole |

| | Form | g fitted (E) | proud (C) | crash worst | top | corner |
|---|---|---|---|---|---|---|
| today S0 | | | | 174.2 | 195.3 | 155.3 |
| plainest | gyroid dome R21 H16, 28 % | 3.87 | 13.0 | 168.5 | 168.5 (fails) | 157.1 |
| **top DEFAULT** | hex column r13 H13, hex 28 % | **3.45** | **11.0** | **199.3** | **206.4** | **157.1** |

Against the plainest that meets: feet 0.43 g and 2.7 mm lower each, tops 0.42 g and 2 mm lower each: the set is
39.7 g against 44.8 g, 5.1 g lighter (E). The DEFAULT foot keeps 1.5 m whole where the plain dome breaks.

### Overseer (8 feet, 8 tops, 16 plates)

| | Form | g fitted (E) | proud (C) | worst | flat | tilt 20 | drops |
|---|---|---|---|---|---|---|---|
| today S0 | sunk gyroid dome, slotted | TPU 3.28 + M2 | | 35.3 | 51.6 | 60.3 | breaks at 0.5 m |
| plainest tried | gyroid dome R20 H21, 25 % | 7.22 | 19.0 | 36.6 | 45.0 | 47.5 | breaks at 0.5 m |
| **foot DEFAULT** | dual-rate hex column r14 H21: core hex 20 %, top 5 mm hex 15 % | **6.30** | **19.0** | **36.1** | **64.3** | **58.0** | **0.5 m whole, breaks at 1.0** |
| foot alternative | one-rate hex column r13 H23, hex 22 % | 6.49 | 21.0 | 42.3 | 55.4 | 60.8 | 0.5 m whole, breaks at 1.0 |

| | Form | g fitted (E) | proud (C) | crash worst | top | corner |
|---|---|---|---|---|---|---|
| today S0 | | | | 36.5 | 106.5 | 15.7 |
| plainest | gyroid dome R20 H17, 20 % | 5.60 | 15.0 | 28.9 (fails) | 95.9 | 16.4 |
| **top DEFAULT** | hex column r13 H19, hex 20 % | **5.72** | **17.0** | **39.1** | **99.2** | **16.4** |

No gyroid dome meets today's flat and tilt inside the footprint (256 tried on the crush proxy, none meets; E): the column is
what makes the target, and at 6.30 g it is 0.92 g a foot under the nearest plain dome, which still fails flat, tilt and the
0.5 m drop. The column top costs 0.12 g over the plain dome top, which fails the nose crash (28.9 against 36.5). Set: 96.2 g
against 102.6 g for plain domes, 6.4 g lighter (E), with the 16 plates and 32 screws in both. Tops on all 8 hull top nodes
(T0 to T7) is the Overseer node worker's DEFAULT (row 29 faces); its alternative, 4 tops (T0, T3, T4, T7) with the faces off
T1, T2, T5, T6, is 73.3 against 80.2 g. The landing and crash numbers here ran on the 12 bumper nodes of the branch frame;
the 4 added tops are not on the landing path (bottom feet land) and their own crash hits run once row 29 is on main.

### Against today, whole drone
Scout 726.8 to 729.6 g (+2.8), Overseer 2168.7 to 2198.1 g (+29.4) (the frame models' mass with 4 tops, F; 8 tops add
4 x 5.72, about 2221 g, E). The research's retention
is most of it: M3 hardware and the Overseer plates come to 16.7 g (Scout, 12 x 1.39) and 28.0 g (Overseer, 12 x 2.33;
37.3 g with 16)
against about 0.25 g an M2 screw today (E). The new shapes carry a little less TPU than today's domes on the Scout and
about 7 g more on the Overseer (E), with no slots and every number at or over today but the three below.

### Why these shapes (load path)
- **A flat crown on a straight hex core.** Honeycomb printed axis-up crushes at a flat plateau (Beloshenko 2021, P: 42 %
  more energy than gyroid at the same density), so the foot holds one force over its whole stroke instead of ramping up.
  The landing limit on both drones is a joint near the foot (Scout B4-B5 socket pullout at about 1 kN, Overseer CMB-B3 at
  about 2 kN, F); the most energy under that force per gram is a flat plateau, and the wide flat crown spreads it.
- **Scout: the dome, not the column, by 0.07 g.** Both strokes are a flat plateau; the wide shallow dome (R32) puts the same
  core under a larger footprint with less TPU above the face edge.
- **Overseer: dual rate.** Its feet see 0.3 to 0.5 m flat drops on a 2.1 kg drone (M) and the one-foot case: the soft 5 mm cap
  (15 %) takes the flat drop at a low force, the core (20 %) the one-foot case. One height-range modifier in the slicer, no
  extra part.
- **Tops are columns too.** The top case is the rod joint T3-RB (Overseer) or P3-CS3 (Scout): a softer, taller top raises it;
  a stiffer one lowers it (Overseer r13 H19 at 25 %: top 82.7, F).

### What did not move
- **Scout tilt 130.5 against 143.4 today (F).** The 20 deg tilt minimum is a joint moment (B1-CW) that follows the top
  domes' mass and stiffness, not the foot (the same foot under the old R18 tops: 141.4). It stays above the worst case
  (102.7), which governs.
- **Overseer tilt 58.0 against 60.3 today (F)**, still well over its worst case (36.1). The alternative column keeps it
  (60.8) for 0.19 g and 2 mm more a foot.
- **Overseer top case 99.2 against 106.5 today (F).** Taller tops raise it a little (r13 H21: 101.9 at +2 mm, F); the worst
  crash (39.1, nose) and the corner (16.4) both beat today, so the 2 mm went unspent.
- **Overseer 1.0 m flat drop breaks** the rim members B7-B0 / B6-B7 (1185 N, F) on both column feet; the nose crash ends at
  the velcro pack strap (F). Those are frame and pack limits, not the feet.
- **Overseer frame V2.** These runs use the Overseer frame in this branch. The Overseer worker's V2 frame moved nodes (new
  z_f per node, a nose apex without a dome): rerun `v2land.py` and `v2crash.py` once it lands.

## Files

| File | Part | Count | Material, settings | Mass (E) | Size mm (M) |
|---|---|---|---|---|---|
| `scout/scout_foot_tpu.stl` + `_solid_modifier` | Scout foot DEFAULT | 8 | TPU 95A, hex 30 % | 1.85 TPU, 3.24 fitted | 29.7 x 29.7 x 11.3 |
| `scout/scout_foot_alt_tpu.stl` + modifier | Scout foot alternative | (8) | TPU 95A, hex 30 % | 1.92, 3.31 | 28.0 x 28.0 x 11.0 |
| `scout/scout_foot_foam_alt.stl` | Scout foot, foaming TPU | (8) | foaming TPU, see below | 1.74, 3.13 | as the foot |
| `scout/scout_top_tpu.stl` + modifier | Scout top | 4 | TPU 95A, hex 28 % | 2.06, 3.45 | 26.0 x 26.0 x 13.0 |
| `scout/scout_seat_coupon_pctg.stl` | pull and drop coupon block | 1 | PCTG 100 % | | |
| `scout/scout_pull_puck_tpu.stl` | pull coupon puck | 2 | TPU 95A 100 % | | |
| `overseer/overseer_foot_tpu.stl` + `_solid_modifier` + `_cap_modifier` | Overseer foot DEFAULT | 8 | TPU 95A, hex 20 %, cap 15 % | 3.96 TPU, 6.30 fitted | 28.0 x 28.0 x 21.0 |
| `overseer/overseer_foot_alt_tpu.stl` + modifier | Overseer foot alternative | (8) | TPU 95A, hex 22 % | 4.16, 6.49 | 26.0 x 26.0 x 23.0 |
| `overseer/overseer_foot_foam_alt.stl` | Overseer foot, foaming TPU | (8) | foaming TPU, see below | 3.81, 6.14 | as the foot |
| `overseer/overseer_top_tpu.stl` + modifier | Overseer top | 8 | TPU 95A, hex 20 % | 3.39, 5.72 | 26.0 x 26.0 x 19.0 |
| `overseer/overseer_plate_pctg.stl` | captured plate | 16 (+2 coupon) | PCTG 100 % | 0.85 | 21.0 x 11.0 x 6.2 |
| `overseer/overseer_seat_coupon_pctg.stl` | pull and drop coupon block | 1 | PCTG 100 % | | |
| `overseer/overseer_pull_puck_tpu.stl` | pull coupon puck | 2 | TPU 95A 100 % | | |

Pictures (`pics/`): one per print file (`<file>.png`), the foot on its node face installed (`scout_foot_section.png`,
`overseer_foot_section.png`), the landings (`scout_landing.png`, `overseer_landing.png`) and the shape study
(`shape_study.png`: S0, S1, L, F, E, RG, BW, CW, gyroid column, dual-rate dome, the alternative and the DEFAULT, per drone).
The print files are per ring, one STL for every bottom node and one for every top node (the dish is the same on each);
z_f per node is in `../interface.json`.

Hardware (on hand, Spark 4 Dec; sizes to confirm): Ruthex M3 x 5.7 heat-set inserts (one a Scout node, two an Overseer node); Scout M3 x 8 button
head (ISO 7380) and M3 x 12 x 1 steel washer; Overseer two M3 x 12 button heads.

## Print settings

Bambu A1 mini. Every TPU part: crown up, the flat bottom on the bed as saved (do not re-orient), no supports, no brim
needed (the Scout dome stands on its 13 mm ring: add a 3 mm brim if it lifts).

- **TPU 95A parts.** Dry 70 C for 8 h. 0.2 mm layers, **1 wall**, 3 top and 2 bottom layers, sparse infill
  **honeycomb** at the part's density (table above), 20 to 30 mm/s, fan low, retraction short.
  - Load each `_solid_modifier.stl` as a modifier on its part (same origin): 100 % infill (the shelf under the washer or
    plate, the ring on the face). It is what the retention numbers stand on.
  - Overseer foot only: load `overseer_foot_tpu_cap_modifier.stl` as a modifier: honeycomb 15 % from 16.0 mm to the crown
    (core 20 % below). Or a height-range modifier from 16.0 mm.
  - Overseer parts (foot, alternative, top): **add a pause at the layer whose top is 6.6 mm** (Bambu Studio pauses before
    the marked layer, so the pocket is done to 6.4). At the pause, drop one plate in, bosses down into the two holes, top
    face flush with the pocket, and resume: the cover prints onto the plate and captures it. The red rings in the
    pictures from below are that cover underside, printed onto the plate, not a free overhang.
  - Weigh each part: within 10 % of the TPU mass above, or the flow is off.
- **PCTG plate.** 100 %, top face on the bed, bosses up, no supports, 0.16 mm layers. Check it is 2.4 thick or under at
  the stadium (calipers): a thicker plate stands proud of the pocket and the nozzle hits it after the pause.
- **PCTG seat blocks.** Block bottom on the bed, the dish up, no supports, 4 walls, 40 % gyroid (the dish and pilots are
  solid walls), heat-set the insert(s) flush with the floor.
- **Foaming TPU alternative** (`*_foot_foam_alt.stl`, the same solid as the DEFAULT foot): its own profile, printed hot so
  it foams to about 0.8 g/cm3 wall (E), infill raised x 1.97 for the same plateau (E): Scout honeycomb 59 %; Overseer
  core 39 %, cap 30 %. Flow per the maker's foaming table. Expected 3.13 g / 6.14 g fitted (E); the model gives it a lower
  landing number than TPU 95A (Scout one foot 88.8 against 100.0; Overseer 33.2 against 38.1, same proxy, E) because it
  densifies sooner. **Do not swap it in before the drop coupon below says it beats the TPU 95A foot.**

## Coupons

### Pull (retention): the dome must let go before the insert
Seat block + insert(s) + pull puck + the real screw (and washer or plate; the Overseer puck takes a plate at its own pause,
6.6 mm layer). Cord through the puck's hole.
- **Scout:** block in a vise, pull straight up slowly with a luggage scale (CHECK on hand). Model: the shelf punches out at
  362 N (E; 271 to 543 at 3 to 6 MPa); target 350 N; the insert holds about 910 N (E). Pass: the puck lets go, the insert
  stays in the block.
- **Overseer:** 796 N (E; 597 to 1194) is past a 50 kg luggage scale: use a 2 to 1 lever (a stiff board, the cord 200 mm
  from the fulcrum, the scale 400 mm) so the scale reads half, or hang weights in steps. Pass: the puck lets go (shelf under
  the plate punches out, or the plate bends) with both inserts still in the block (2 x about 910 N, E).
- Two pucks each; write the peak and how it let go in `duet/bumpers/STATUS.md`.

### Drop (crush): the foot's real plateau, and the foam decision
Seat block flat on concrete, the foot screwed on crown up, a 1.0 kg flat steel striker on a vertical guide (a tube over the
foot or a rod) dropped from each height. **Witness:** fill the counterbore over the screw head(s) with modelling clay level
with the crown; after each drop measure the clay left over the head (caliper depth rod): crush = (crown to head) - clay
left. Refill between drops. Expected (E, from each foot's own crush law):

| Height cm | Scout DEFAULT | Scout alt | Scout foam | Overseer DEFAULT | Overseer alt | Overseer foam |
|---|---|---|---|---|---|---|
| crown to head | 6.5 | 6.2 | 6.5 | 12.9 | 14.9 | 12.9 |
| 5 | 2.5 mm, 363 N | 1.7, 354 | 2.5, 364 | 3.4, 169 | 2.3, 270 | 3.4, 168 |
| 10 | 3.7, 421 | 3.0, 372 | 3.7, 422 | 5.6, 251 | 4.1, 273 | 5.6, 251 |
| 15 | 4.8, 421 | 4.3, 372 | 4.8, 562 | 7.6, 252 | 5.9, 273 | 7.5, 252 |
| 20 | 5.9, 621 | 5.5, 528 | 5.4, 1042 | 9.5, 253 | 7.7, 273 | 9.5, 282 |
| 25 | 6.4, 1314 | bottoms | 5.8, 1653 | 11.0, 648 | 9.5, 273 | 10.5, 821 |
| 30 | bottoms | bottoms | 6.0, 2324 | 11.5, 1515 | 11.2, 339 | 10.9, 1540 |

At the same energy a deeper crush means a lower force. **Foam rule:** swap to the foaming foot only if, at 20 and 25 cm
(Scout) or 25 and 30 cm (Overseer), its crush is at least the TPU 95A foot's without bottoming (clay not flattened to the
head), and it weighs no more. A crush more than about 1 mm off the table at 10 to 15 cm means the plateau is off: the
density in `v2pick.py` moves before any swap.

## Slicing prompt

```
Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main.
Parts: duet v2 bumpers, files duet/bumpers/print_v2/ (all solid_check PASS):
  coupons first: scout/scout_seat_coupon_pctg.stl, scout/scout_pull_puck_tpu.stl x2, scout/scout_foot_tpu.stl x1,
  overseer/overseer_seat_coupon_pctg.stl, overseer/overseer_plate_pctg.stl x3, overseer/overseer_pull_puck_tpu.stl x2,
  overseer/overseer_foot_tpu.stl x1. Then the sets: Scout 8 scout_foot_tpu + 4 scout_top_tpu; Overseer 8 overseer_foot_tpu
  + 8 overseer_top_tpu + 16 overseer_plate_pctg.
Bambu Studio, A1 mini. Import as saved (flat bottom down, do not re-orient), no supports.
TPU 95A parts: 0.2 mm layers, 1 wall, 3 top / 2 bottom, honeycomb sparse infill at the README density (Scout foot 30 %,
  Scout top 28 %, Overseer foot 20 %, Overseer top 20 %, pucks 100 %), 20-30 mm/s, fan low. Add each *_solid_modifier.stl
  as a modifier at 100 %; Overseer foot: overseer_foot_tpu_cap_modifier.stl as a modifier at honeycomb 15 %.
  Overseer TPU parts and pucks: add a pause at the 6.6 mm layer (plate drop-in, bosses down).
PCTG: plate 100 % top face down, 0.16 mm; seat blocks 4 walls 40 % gyroid, dish up.
Ctrl+R slice; report time, filament g per part against the README masses (TPU within 10 %), and that the pause sits at
6.6 mm with the pocket open to 6.4. Check no support anywhere and the cap modifier starts at 16.0 mm.
Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.
```
