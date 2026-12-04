# v2 bumpers: Scout S2 and Overseer OS1 (4 Dec)

The bumper research pick, made: one full uncut dome or foot per node on the raised PCTG face (no slots), retention that lets
go before the insert (Scout 362 N, one M3; Overseer 796 N, a captured PCTG plate and two M3), hard landings as case one.
Shape and load path first, density second (Spark 4 Dec: "as conpact and lightweight as possible"; no annealing).

Made by `duet/bumpers/v2pick.py` (the picks, from the runs in `duet/bumpers/runs/v2/*.jsonl`, into `choice.json`) and
`duet/bumpers/v2build.py` (print files, the gate, pictures, `results.json`). Every STL here, modifiers included, reads PASS on
`nox/solid_check.py` (20 of 20; the 4 Dec drop coupons in `coupons_v3/` 9 of 9). Tags: C drawn, E estimate (crush and mass
model, `v2.py`), F frame model (`v2land.py`, node-only, sockets x 1.5), M mesh, P published.

**Shape and infill study (4 Dec).** Spark asked whether honeycomb is the best infill and to test every shape too. About 20
shapes x 11 Bambu patterns x densities 10 to 60 % went through each drone's frame model at each case's load angle (method,
field and sources: `../STUDY.md`, "Shape and infill study (4 Dec)"; code `../v3study.py`; results `../runs/v3/`). It
changed one part: **the Scout foot is now a flat-topped column, honeycomb 35 % (DEFAULT)**, worst landing 206.2 against
193.4 cm for the dome (F, current frame, one foot first at 30 deg), 0.44 g more a foot. The dome stays as
`scout_foot_alt_tpu` and is the drop coupon's control. The Scout top, Overseer foot and Overseer top stay. Honeycomb stays
the pattern on every part. The coupons in `coupons_v3/` test the runners-up (Drop, below).

## The picks, numbers first

Landing heights are the height each case survives, cm (F). Today = the domes on the drones now (S0).

### Scout (8 feet, 4 tops)

| | Form | g fitted (E) | proud (C) | worst | flat | tilt 20 | drops |
|---|---|---|---|---|---|---|---|
| today S0 | sunk gyroid dome, slotted | TPU 2.18 + M2 | | 93.5 | 174.2 | 143.4 | 1.5 m whole |
| plainest that meets | gyroid dome R21 H15, 30 % | 3.67 | 12.0 | 100.2 | 135.3 | 159.7 | breaks at 1.5 m |
| v2 foot (now the alternative) | flat hex-core dome R32 H12, hex 30 % | 3.24 | 9.3 | 102.7 | 203.7 | 130.5 | 1.5 m whole |
| v2 column | flat-plateau hex column r14 H11, hex 30 % | 3.31 | 9.0 | 102.5 | 195.7 | 138.3 | 1.5 m whole |

The rows above are the v2 study on its branch frame. The 4 Dec study ran on the current frame (`v3land.py`, where today's
foot lands 193 cm worst: compare only within a table):

| 4 Dec, current frame | Form | g fitted (E) | proud (C) | worst | flat | tilt 20 | J below the cap at 15 deg (E) |
|---|---|---|---|---|---|---|---|
| dome (v2 pick, alternative) | flat hex-core dome R32 H12, honeycomb 30 % | 3.24 | 9.3 | 193.4 | 366.6 | 324.7 | 2.02 |
| **foot DEFAULT** | **flat-topped column r14.85 H11.3, honeycomb 35 %** | **3.68** | **9.3** | **206.2** | **355.2** | **328.1** | **2.68** |

| | Form | g fitted (E) | proud (C) | crash worst | top | corner |
|---|---|---|---|---|---|---|
| today S0 | | | | 174.2 | 195.3 | 155.3 |
| plainest | gyroid dome R21 H16, 28 % | 3.87 | 13.0 | 168.5 | 168.5 (fails) | 157.1 |
| **top DEFAULT** | hex column r13 H13, hex 28 % | **3.45** | **11.0** | **199.3** | **206.4** | **157.1** |

Against the plainest that meets: the v2 feet were 0.43 g and 2.7 mm lower each, tops 0.42 g and 2 mm lower each: that set
was 39.7 g against 44.8 g (E). With the 4 Dec column feet the set is 43.2 g, still 1.6 g under the plainest (E). The v2
foot kept 1.5 m whole where the plain dome breaks (the 4 Dec study did not rerun the flat drops).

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
Scout 726.8 to 729.6 g (+2.8; +6.3 with the 4 Dec column feet, E), Overseer 2168.7 to 2198.1 g (+29.4) (the frame models' mass with 4 tops, F; 8 tops add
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
- **Scout: now the column (4 Dec).** v2 picked the dome by 0.07 g on axis. The Scout feet sit 15 deg out, so every landing
  loads them off axis; there the full-footprint column keeps more crush below the frame's failure force (2.68 against
  2.02 J, E) and lands the one-foot case 6.6 % higher (F). It costs 0.44 g a foot.
- **Overseer: dual rate.** Its feet see 0.3 to 0.5 m flat drops on a 2.1 kg drone (M) and the one-foot case: the soft 5 mm cap
  (15 %) takes the flat drop at a low force, the core (20 %) the one-foot case. One height-range modifier in the slicer, no
  extra part.
- **Tops are columns too.** The top case is the rod joint T3-RB (Overseer) or P3-CS3 (Scout): a softer, taller top raises it;
  a stiffer one lowers it (Overseer r13 H19 at 25 %: top 82.7, F).

### What did not move
- **Scout tilt 130.5 against 143.4 today (F).** The 20 deg tilt minimum is a joint moment (B1-CW) that follows the top
  domes' mass and stiffness, not the foot (the same foot under the old R18 tops: 141.4). It stays above the worst case
  (102.7), which governs. (v2 study, branch frame. On the current frame the 4 Dec column tilts 328.1 against the dome's
  324.7, F.)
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
| `scout/scout_foot_tpu.stl` + `_solid_modifier` | Scout foot DEFAULT (4 Dec column) | 8 | TPU 95A, honeycomb 35 % | 2.29 TPU, 3.68 fitted | 29.7 x 29.7 x 11.3 |
| `scout/scout_foot_alt_tpu.stl` + modifier | Scout foot alternative (the v2 dome, the drop control) | (8) | TPU 95A, honeycomb 30 % | 1.85, 3.24 | 29.7 x 29.7 x 11.3 |
| `scout/scout_foot_foam_alt.stl` | Scout foot, foaming TPU (the column body) | (8) | foaming TPU, see below | 2.28, 3.67 | as the foot |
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
  it foams to about 0.8 g/cm3 wall (E), infill raised x 1.97 for the same plateau (E): Scout honeycomb 69 % (the 4 Dec
  column at 35 %); Overseer core 39 %, cap 30 %. Flow per the maker's foaming table. Expected 3.67 g / 6.14 g fitted (E);
  the model gives it a lower landing number than TPU 95A (Scout one foot 106.2 against 132.1; Overseer 33.2 against 38.1,
  same v2 proxy, E) because it densifies sooner. **Do not swap it in before the drop coupon below says it beats the TPU 95A foot.**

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

| Height cm | Overseer DEFAULT | Overseer alt | Overseer foam |
|---|---|---|---|
| crown to head | 12.9 | 14.9 | 12.9 |
| 5 | 3.4, 169 | 2.3, 270 | 3.4, 168 |
| 10 | 5.6, 251 | 4.1, 273 | 5.6, 251 |
| 15 | 7.6, 252 | 5.9, 273 | 7.5, 252 |
| 20 | 9.5, 253 | 7.7, 273 | 9.5, 282 |
| 25 | 11.0, 648 | 9.5, 273 | 10.5, 821 |
| 30 | 11.5, 1515 | 11.2, 339 | 10.9, 1540 |

At the same energy a deeper crush means a lower force. **Foam rule:** swap to the foaming foot only if, at 20 and 25 cm
(Scout) or 25 and 30 cm (Overseer), its crush is at least the TPU 95A foot's without bottoming (clay not flattened to the
head), and it weighs no more. A crush more than about 1 mm off the table at 10 to 15 cm means the plateau is off: the
density in `v2pick.py` (`v3.py` for the 4 Dec feet) moves before any swap. The Scout foam foot is now the 4 Dec column
body: v3 has no foam law, so it has no row here; compare it on the rig with `scout_foot_tpu`.

### Drop coupons for the shape and infill study (4 Dec)

The runners-up of `../runs/v3/report.json`, one per shape, each through `nox/solid_check.py` (PASS, modifiers included),
in `coupons_v3/<drone>/`. The control is the v2 pick (`scout_foot_alt_tpu`, `overseer_foot_tpu`), the Scout DEFAULT is
`scout_foot_tpu`. Each foot flat, then on a 15 deg and a 30 deg wedge under the seat block (any rigid wedge: wood or PCTG), the
same striker and clay. Two shapes the model put near the top fail the solid check as drawn and have no coupon: the Scout's
6 posts (a 1.0 mm base over the shelf, posts on necks under 2 mm) and the Overseer's tube with a 4.5 mm bore (a 1.0 mm
floor over the plate, knife edges where the bore meets the counterbores).

| File | Foot | Slicer (TPU 95A, 0.2 mm, the solid modifier at 100 %) |
|---|---|---|
| `coupons_v3/scout/scout_foot_lattice_no_wall_honeycomb_35.stl` | Scout, the column with no wall or top skin | 0 walls, 0 top, 2 bottom layers, honeycomb 35 % |
| `coupons_v3/scout/scout_foot_bellows_wall_2_0_honeycomb_31.stl` | Scout, a thin-walled column (wall 2.0) | walls to 2.0 mm (5 at 0.42), 3 top / 2 bottom, sparse infill 0 % (5 % honeycomb only if the top sags) |
| `coupons_v3/overseer/overseer_foot_bellows_wall_1_2_honeycomb_20.stl` | Overseer, a thin-walled column (wall 1.2) | walls to 1.2 mm (3 at 0.42), 3 top / 2 bottom, sparse infill 0 % (5 % honeycomb only if the top sags); pause at 6.6 mm for the plate |
| `coupons_v3/overseer/overseer_foot_column_concentric_34_cap26.stl` + `_cap_modifier` | Overseer, today's column in concentric | 1 wall, concentric 34 %, the cap modifier at concentric 26 %; pause at 6.6 mm for the plate |

Expected (E, `v3.py` laws; on the wedges the crush is along the load, the clay reads it at the screw, so compare feet with
each other there):

Scout feet, flat (crush mm along the load, N; E):

| Height cm | dome, honeycomb 30 % (control) | column, honeycomb 35 % (DEFAULT) | lattice, no wall, honeycomb 35 % | bellows (wall 2.0), honeycomb 31 % |
|---|---|---|---|---|
| crown to head | 6.4 | 6.4 | 6.4 | 6.4 |
| 5 | 2.4, 356 | 1.1, 522 | 1.1, 522 | 1.3, 419 |
| 10 | 3.6, 423 | 2.0, 561 | 2.0, 561 | 2.5, 447 |
| 15 | 4.8, 423 | 2.8, 577 | 2.8, 577 | 3.5, 453 |
| 20 | 5.8, 686 | 3.7, 578 | 3.7, 578 | 4.6, 453 |
| 25 | 6.3, 1355 | 4.5, 625 | 4.5, 625 | 5.6, 710 |
| 30 | bottoms | 5.2, 981 | 5.2, 981 | 6.1, 1322 |

Scout feet, 15 deg wedge (crush mm along the load, N; E):

| Height cm | dome, honeycomb 30 % (control) | column, honeycomb 35 % (DEFAULT) | lattice, no wall, honeycomb 35 % | bellows (wall 2.0), honeycomb 31 % |
|---|---|---|---|---|
| crown to head | 7.2 | 8.7 | 8.7 | 8.7 |
| 5 | 3.5, 237 | 3.4, 284 | 3.4, 284 | 3.8, 246 |
| 10 | 5.3, 335 | 4.9, 378 | 4.9, 378 | 5.5, 338 |
| 15 | 6.3, 762 | 6.0, 535 | 6.0, 535 | 6.8, 509 |
| 20 | 6.7, 1495 | 6.7, 853 | 6.7, 853 | 7.5, 958 |
| 25 | 7.0, 2341 | 7.2, 1331 | 7.2, 1331 | 7.9, 1604 |
| 30 | 7.2, 3234 | 7.5, 1911 | 7.5, 1911 | 8.1, 2337 |

Scout feet, 30 deg wedge (crush mm along the load, N; E):

| Height cm | dome, honeycomb 30 % (control) | column, honeycomb 35 % (DEFAULT) | lattice, no wall, honeycomb 35 % | bellows (wall 2.0), honeycomb 31 % |
|---|---|---|---|---|
| crown to head | 8.6 | 10.1 | 10.1 | 10.1 |
| 5 | 5.8, 163 | 5.2, 172 | 5.3, 172 | 5.9, 149 |
| 10 | 7.1, 813 | 7.0, 472 | 7.2, 474 | 7.8, 548 |
| 15 | 7.6, 1694 | 7.7, 1016 | 7.9, 1021 | 8.4, 1216 |
| 20 | 7.8, 2619 | 8.1, 1634 | 8.3, 1640 | 8.7, 1944 |
| 25 | 7.9, 3562 | 8.3, 2280 | 8.5, 2291 | 8.9, 2696 |
| 30 | 8.1, 4515 | 8.5, 2942 | 8.7, 2955 | 9.1, 3458 |

Overseer feet, flat (crush mm along the load, N; E):

| Height cm | column, honeycomb graded 15 over 20 % (control) | bellows (wall 1.2), honeycomb 20 % | column, concentric graded 26 over 34 % |
|---|---|---|---|
| crown to head | 12.9 | 12.9 | 12.9 |
| 5 | 3.4, 169 | 2.2, 240 | 1.9, 302 |
| 10 | 5.6, 252 | 4.2, 243 | 3.3, 492 |
| 15 | 7.6, 253 | 6.3, 243 | 4.3, 496 |
| 20 | 9.5, 254 | 8.3, 243 | 5.3, 500 |
| 25 | 10.9, 695 | 10.2, 368 | 6.2, 502 |
| 30 | 11.3, 1535 | 10.9, 1077 | 7.2, 505 |

Overseer feet, 15 deg wedge (crush mm along the load, N; E):

| Height cm | column, honeycomb graded 15 over 20 % (control) | bellows (wall 1.2), honeycomb 20 % | column, concentric graded 26 over 34 % |
|---|---|---|---|
| crown to head | 13.4 | 13.4 | 13.4 |
| 5 | 6.0, 186 | 5.2, 191 | 4.3, 270 |
| 10 | 8.3, 234 | 7.5, 225 | 5.9, 364 |
| 15 | 10.4, 253 | 9.6, 235 | 7.1, 407 |
| 20 | 11.7, 611 | 11.3, 445 | 8.3, 475 |
| 25 | 12.3, 1384 | 12.0, 1124 | 9.1, 681 |
| 30 | 12.5, 2275 | 12.3, 1959 | 9.7, 1021 |

Overseer feet, 30 deg wedge (crush mm along the load, N; E):

| Height cm | column, honeycomb graded 15 over 20 % (control) | bellows (wall 1.2), honeycomb 20 % | column, concentric graded 26 over 34 % |
|---|---|---|---|
| crown to head | 13.1 | 13.1 | 13.1 |
| 5 | 8.8, 130 | 8.2, 123 | 6.9, 169 |
| 10 | 11.6, 396 | 11.4, 280 | 9.2, 291 |
| 15 | 12.2, 1656 | 12.2, 1469 | 10.3, 714 |
| 20 | 12.4, 3128 | 12.4, 2943 | 10.8, 1318 |
| 25 | 12.5, 5212 | 12.5, 4335 | 11.1, 1998 |
| 30 | 12.6, 6718 | 12.6, 5561 | 11.3, 2718 |

**Decision:** on the 30 deg wedge (the one-foot landing that breaks both frames) the foot that takes the highest drop
without flattening the clay to the head wins; at the same height the deeper crush (the lower force) wins, then the
lighter. A modelled pick that loses to the control on the coupons goes back to the control. A flat crush more than about
1 mm off at 10 to 15 cm means that pattern's plateau is off: refit its C in `../v3.py` and rerun `../v3study.py`.

## Slicing prompt

```
Print and slicing session (opus, medium, computer control on the laptop). In the nox clone: git pull on main, then git fetch origin claude/duet-version-u2vinb && git checkout FETCH_HEAD -- duet/bumpers/print_v2 (the files only; stay on main).
Parts: duet v2 bumpers, files duet/bumpers/print_v2/ (all solid_check PASS):
  coupons first: scout/scout_seat_coupon_pctg.stl, scout/scout_pull_puck_tpu.stl x2, scout/scout_foot_tpu.stl x1,
  scout/scout_foot_alt_tpu.stl x1 (the drop control), coupons_v3/scout/*.stl (2 feet),
  overseer/overseer_seat_coupon_pctg.stl, overseer/overseer_plate_pctg.stl x5, overseer/overseer_pull_puck_tpu.stl x2,
  overseer/overseer_foot_tpu.stl x1, coupons_v3/overseer/*.stl (2 feet). Then the sets: Scout 8 scout_foot_tpu (the 4 Dec
  column) + 4 scout_top_tpu; Overseer 8 overseer_foot_tpu + 8 overseer_top_tpu + 16 overseer_plate_pctg.
Bambu Studio, A1 mini. Import as saved (flat bottom down, do not re-orient), no supports.
TPU 95A parts: 0.2 mm layers, 1 wall, 3 top / 2 bottom, honeycomb sparse infill at the README density (Scout foot 35 %,
  Scout foot alt 30 %, Scout top 28 %, Overseer foot 20 %, Overseer top 20 %, pucks 100 %), 20-30 mm/s, fan low. Add each
  *_solid_modifier.stl as a modifier at 100 %; Overseer foot: overseer_foot_tpu_cap_modifier.stl as a modifier at
  honeycomb 15 %. Overseer TPU parts and pucks: add a pause at the 6.6 mm layer (plate drop-in, bosses down).
Drop coupons in coupons_v3/: the settings in the README table "Drop coupons for the shape and infill study (4 Dec)"
  (Scout lattice 0 walls, 0 top, honeycomb 35 %; Scout bellows walls to 2.0 mm, infill 0 %; Overseer bellows walls to
  1.2 mm, infill 0 %; Overseer concentric column concentric 34 %, its cap modifier at concentric 26 %; both Overseer
  coupons take the 6.6 mm pause and a plate).
PCTG: plate 100 % top face down, 0.16 mm; seat blocks 4 walls 40 % gyroid, dish up.
Ctrl+R slice; report time, filament g per part against the README masses (TPU within 10 %: Scout foot 2.29 g, lattice 1.91,
bellows 2.16; Overseer bellows 4.06, concentric 5.33), and that the pause sits at 6.6 mm with the pocket open to 6.4. Check no support
anywhere, the Overseer foot's cap modifier starts at 16.0 mm and the concentric coupon's at 17.1 mm.
Send to the A1 mini only after Spark says go. Then one row at the top of nox/print-log.md (State PRINTING), commit, push.
```
