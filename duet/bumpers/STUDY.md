# Bumper study (Duet, 3 Dec)

Spark 3 Dec: a real bumper for both drones, more seamless with the nodes and less proud ("make rods shoprter and the
numper sink into the nodes more"), no top bumper on the Scout ("it will never hit anything"), screwed on with a centre
screw sunk deep so the bumper still flexes. Every row is in `duet/results/bumper_study.json` (all concepts, per-node
crush laws for T0, B0 and B1, side-section outlines on T0, geometry and print checks); the runs in `runs/<drone>.json`.

## How each row was checked

- **Crush:** a column model of each bumper on its own node (`duet/lib/bumper.py`): every column from the outer sphere to
  the first hard surface under it (hub, collar, boss, screw head), the gyroid plateau law of `duet/lib/dome_model.py`
  (foaming TPU printed unfoamed, impact rate x1.5). A column with nothing hard under it carries half the plateau (E). It
  gives today's dome mass within 1 % (2.70 vs 2.67 g).
- **Crash:** `duet/tests/impact.py` T4 on each drone's frame model (print-layer rule on) with every bumper's law, mass and
  crown replaced. The Scout's roof dome R0 is left out of every row, today's included (Spark: no top bumper).
- **Hover:** `duet/tests/propulsion.py` T2 at the drone's mass with the cage's wash loss.
- **Geometry:** size, cage first (every prop and camera point inside the hull of cage and bumpers; a camera is held to it
  outside its field, the Hard rules' field-sensor line, and the all-round number is in brackets), and where a flat wall
  first lands (2000 directions).
- **Print:** each concept's best row printed crown up on T0, B0, B1: `nox/solid_check.py`, overhang past 45 deg, bed fit.

## Concepts

- **A0** today's research dome, proud, on its PCTG cone boss.
- **A1** the same dome sunk half its height into the node with collar slots (today's Scout).
- **A2** the sunk dome tuned (radius, infill).
- **B** node cap: a TPU ball round the hub that snaps past its equator, no boss.
- **C** boot: the cap plus 2 mm TPU sleeves over the collars.
- **D** graded cap: a dense core over the hub in a sparse ball.
- **E** PCTG lattice cap (single use).
- **S** the sunk dome held by a centre M2 screw into a brass insert, sunk deep (Spark's screw).

## Results (best row of each concept and every screwed row; T4 in m/s, today = the merged build without R0)

#### Scout

| Row | What | g vs today | Hover min | T4 worst / mean / corner / top | Proud mm | Size mm | Cage first mm | Prints | Why |
|---|---|---|---|---|---|---|---|---|---|
| A1 | today's sunk dome R 20 | +0.9 | 7.23 | 2.44 / 3.14 / 2.45 / 3.50 | 11.0 | 336 x 326 x 130 | 23.9 (20.8) | PASS | no screw, 4.2 g heavier than the pick, lower worst and corner |
| A0 | today's dome, proud | +6.3 | 7.14 | 2.44 / 3.21 / 2.49 / 3.52 | 16.4 | 341 x 332 x 138 | 26.4 (23.4) | PASS | 16.4 mm proud, 6.3 g heavier for the same crash |
| A2d | sunk dome R 18, 25 % / 25 %, glued | -6.0 | 7.33 | 2.48 / 2.82 / 2.41 / 2.86 | 10.0 | 333 x 323 x 127 | 22.4 (19.3) | PASS | the pick without screws: corner 2.41, no screw |
| Bf | node cap 12 proud | +12.3 | 7.05 | 2.88 / 3.33 / 2.44 / 3.22 | 12.0 | 333 x 323 x 132 | 22.7 (19.6) | PASS | 12.3 g heavier; lighter caps lose the corners (1.7 to 2.3); a cap has no hard column for the screw |
| Ca | boot | +15.8 | 7.00 | 2.33 / 2.87 / 1.90 / 2.77 | 10.0 | 329 x 319 x 128 | 20.7 (17.6) | FAIL (sleeves need supports) | 15.8 g heavier for no crash gain |
| Db | graded cap | -9.1 | 7.38 | 2.23 / 2.74 / 2.00 / 2.23 | 10.0 | 329 x 319 x 128 | 20.7 (17.6) | PASS | the dense core reaches the frame's failure load early |
| Ec | PCTG lattice | -8.2 | 7.37 | 2.83 / 3.25 / 1.84 / 3.49 | 11.0 | 331 x 321 x 130 | 21.7 (18.6) | PASS | corners 1.84, crushed for good after one hit |
| S1 | today's dome, screwed | +2.9 | 7.19 | 2.51 / 3.35 / 2.66 / 3.85 | 11.0 | 336 x 326 x 130 | 23.9 (20.8) | | best crash but 6.2 g over the pick |
| **S2** | **sunk dome R 18, 25 % / 25 %, M2 screw** | **-3.3** | **7.29** | **2.54 / 3.02 / 2.49 / 3.09** | **10.0** | **333 x 323 x 127** | **22.4 (19.3)** | **PASS** | **pick** |
| S3 | R 18, 25 % / 20 %, M2 | -4.9 | 7.32 | 2.61 / 3.08 / 2.13 / 3.09 | 10.0 | 333 x 323 x 127 | 22.4 (19.3) | | corners 2.14 |
| S4 | R 19, 22 % / 25 %, M2 | -0.4 | 7.25 | 2.53 / 3.17 / 2.56 / 3.45 | 10.5 | 335 x 324 x 129 | 23.2 (20.0) | | 2.9 g heavier than the pick |

Every Scout row: a flat wall meets a bumper with 3 mm or more of crush first from all 2000 directions.

#### Overseer

| Row | What | g vs today | Hover min | T4 worst / mean / corner / top | Proud mm | Size mm | Cage first mm | Prints | Why |
|---|---|---|---|---|---|---|---|---|---|
| A0 | today's dome R 26, rs 12 boss | -0.2 | 10.40 | 2.15 / 2.38 / 1.13 / 2.47 | 21.9 | 688 x 611 x 210 | 35.2 (5.1) | PASS | 96 g of bosses, 21.9 mm proud |
| A1 | today's dome sunk half | -12.2 | 10.48 | 2.16 / 2.37 / 1.13 / 2.48 | 16.4 | 683 x 608 x 201 | 30.5 (2.5) | PASS | 12 g lighter only |
| OA2a | R 20 on rs 7, sunk half, glued | -139.4 | 11.39 | 2.35 / 2.55 / 1.28 / 2.67 | 10.2 | 671 x 596 x 189 | 24.4 (-3.5) | PASS | corners 1.29; at half sink the insert cuts the sockets |
| OBa | node cap 11 proud | -144.3 | 11.43 | 2.14 / 2.65 / 1.40 / 2.88 | 11.0 | 668 x 592 x 190 | 24.3 (-5.2) | PASS | worst 2.14, corners 1.40, no room for the screw |
| OCa | boot | -107.4 | 11.15 | 2.31 / 2.62 / 1.26 / 2.59 | 12.0 | 670 x 594 x 192 | 25.3 (-4.2) | FAIL (sleeves need supports) | 28 g heavier than the pick |
| ODa | graded cap | -143.0 | 11.42 | 2.14 / 2.40 / 1.14 / 2.40 | 11.0 | 668 x 592 x 190 | 24.3 (-5.2) | PASS | corners 1.14 |
| OEa | PCTG lattice | -153.3 | 11.50 | 1.95 / 2.73 / 1.41 / 3.17 | 12.0 | 670 x 594 x 192 | 25.3 (-4.2) | PASS | worst 1.95, single use |
| **OS1** | **R 20 on rs 7, sunk a quarter, 20 % / 25 %, M2 screw** | **-135.3** | **11.36** | **2.23 / 2.76 / 1.60 / 2.77** | **13.1** | **673 x 597 x 193** | **26.8 (-2.2)** | **PASS** | **pick** |
| OS2 | R 22, M2 | -122.4 | 11.26 | 2.11 / 2.42 / 1.37 / 2.60 | 14.6 | 677 x 601 x 196 | 28.4 (-0.5) | | 13 g heavier, worst 2.11 |
| OS3 | R 20, 25 % / 30 %, M2 | -129.2 | 11.31 | 1.52 / 2.45 / 1.32 / 2.56 | 13.1 | 673 x 597 x 193 | 26.8 (-2.2) | | worst 1.52 |

OS1: a flat wall meets a bumper with 3 mm or more first from 97 % of directions, a thinner part of a bumper from 3 %,
nothing hard first.

## Picks

- **Scout: S2**, the sunk dome at R 18 (was 20), gyroid 25 % top and bottom, sunk half its height as today, one centre
  M2 screw. 3.3 g lighter than today with its screws (hover 7.29 vs 7.23 min), worst and corner up (2.54 / 2.49 vs
  2.44 / 2.45), 1.0 mm less proud, 3 mm smaller each way. It gives up 0.12 m/s of mean (the top hits: no R0, smaller top
  domes).
- **Overseer: OS1**, the same dome at R 20 on a 7 mm boss (was R 26 on 12), sunk a quarter, 20 % top and 25 % bottom, one
  centre M2 screw. 135 g lighter (hover +0.96 min), worst, mean and corner all up, 8.8 mm less proud. Sunk a quarter
  because at half the insert's 2.0 wall cuts into the sockets.

## The centre screw (Spark 3 Dec)

- **M3 does not fit the Scout.** Its insert's 2.0 wall cuts into the socket bores of the four bottom corner feet (B0, B2,
  B4, B6); its 12 mm washer needs a 13 mm counterbore that empties the dome's middle, and on T0 the head is reached just as
  the TPU bottoms (0.07 mm short), with 22 % less energy to the frame's failure load. M2.5 also cuts the Scout feet and the
  Overseer's T2 to T5 (insert pilot 4.0 deep, the maker's insert + 1).
- **M2 fits every node of both drones:** an M2 x 4 button head (ISO 7380, 1.3 key), an 8 x 0.6 washer, a 3.0 long brass
  insert in a 3.2 x 4.0 pilot with 2.0 of wall (boss 7.2). One kit for both: Scout 12, Overseer 16 (E).
- **Sunk deep:** the boss's cone is cut flat at the insert's radius, so the washer sits on PCTG at the hub (head top 3.5 mm
  from the Scout node's centre, 4.4 on the Overseer); the dome is counterbored 9 mm from there through the crown and
  crushes round the screw. The washer on the PCTG face is the stop; its rim squeezes a TPU shelf 0.2 mm.
- **Crush with the screw:** the head stays behind the crush on every node: the TPU round the counterbore is crushed 1.4 to
  2.4 mm before the crown reaches the head. Energy to the frame's failure load is up, not down (Scout T0 at 700 N 1.83 J
  with the screw vs 1.53 J without; B0 1.59 vs 1.56): the counterbore takes out the stiff middle column that reached the
  failure load first. The T4 rows above are run with the screw in.

## Bumper seat on each node (for the topology engine)

`bumper.interface(nd, spec)` gives it per node (in `bumper_study.json` for each coupon). In the bumper frame (z along the
bumper axis, node centre at the origin):

- **Drawn, keep:** the 45 deg cone boss and its 2.2 mm foot ring, cut flat at the insert's face (r 3.6); the insert boss
  (r 3.6, 2.0 round the pilot) and the pilot (3.2 x 4.0); a root sphere about the node centre (every collar leaves it square
  on); every socket collar (bore 3.2 for the 3.0 x 1.5 tube, 6.2 for 6 x 4, wall 2.0, +0.1 and a teardrop where the socket
  lies within 30 deg of the bed, 0.6 x 45 lead-in, a 1.0 vent from the blind end that keeps 1.0 of wall to every other bore
  and vent and exits clear of the dome). The hub is kept only under the boss (a tube hub stood 3 mm into the dome).
- **Contact faces:** the dome on the cone and foot ring (crush stop, side bearing); the washer on the flat face
  (compression stop); the TPU shelf under the washer rim. **Lock:** the M2 screw; the collars in the dome's slots stop spin.
- **Keep out:** the dome's ball (R + 0.5) above the foot ring less 2.5, and the counterbore (r 4.5) from the face up.
- **Free design room:** the rest of the node outside the drawn seat, collars and keep-out: webs, gussets and fillets
  between the collars. The engine may add inside the drawn seat, never cut.

## Swap-in (not done here: `duet/scout/design.py` and `duet/overseer/design.py` are untouched)

**Scout (`duet/scout/design.py`):**
1. `DOME_SKIP=("R0",)` (no roof dome).
2. `DOMES`: T and B to `R=18.0, rho=0.25` (T was 20 / 0.20, B 20 / 0.25); `R_S` 7.0 and `DOME_SINK` 0.5 stay.
3. In the dome block, per capped node build the bumper node record in its own frame (`hub`, `collars` as `(axis, r, length)`,
   `sockets` as `(axis, bore, wall, depth, stop)`, as `duet/bumpers/drones.py` load does) and
   `spec = bumper.dome(18.0, th, 7.0, rho, sink=sink, screw="M2")`. Then: the seat `bumper.seat(nd, spec)` in place of
   `DG2.seat` (placed at the node centre, not the sunk centre: it is drawn in the node frame); the dome `bumper.solid(nd, spec)`
   in place of `DG2.solid` (it cuts the collar slots; keep the build's rod sweep past each collar's mouth); the node's hub clipped by `bumper.under_boss(spec)`, and the pilot and the
   counterbore (r 4.5 from the face up) cut, as `bumper.node_solid` does; the law `bumper.law(nd, spec)`, the mass
   `bumper.mass(nd, spec) + 0.49` (screw, washer, insert), the stroke `bumper.stroke(nd, spec)`; contact reach as now
   (R - sink - 0.2). The hub-over-apex law patch goes (the clipped hub never stands over the boss).
4. Sockets: bore 3.2 (the 3.0 x 1.5 tube; was 3.38) and 6.2, with the lead-in, vent and teardrop of `bumper.sockets`.
5. Parts list (E): 12 x M2 x 4 ISO 7380, 12 x M2 8 x 0.6 washers, 12 x M2 brass inserts 3.0 long.

**Overseer (`duet/overseer/design.py`):**
1. `DOME_T`, `DOME_B`: `R=20.0, rs=7.0`, theta 70, infill 0.20 roof and 0.25 rim, walls 1.
2. Sink 2.84 mm on every node (a quarter of crown to boss apex; in the file's own share of R - rs cos theta that is
   `DOME_SINK` 0.161), without the cup: the seat is `bumper.seat`, the dome `bumper.solid` with its slots.
3. Laws, masses, hub clip, pilot, counterbore and sockets as for the Scout (`screw="M2"`).
4. Parts list (E): 16 of each M2 part.

## Not checked, and what is E

- Every crush number is the column model (E), with the free-column share 0.5 (E) and the foam and TPU properties of
  `dome_model.py` (E, no foamed-TPU compression data exists). A coupon crush test sets them.
- Hardware sizes and masses, the insert pilot and boss (the insert maker's chart, PETG and PLA data, no PCTG insert test),
  print times and coupon masses are E.
- The frame model is the merged build's: its rods and sockets are the built ones (3.175 x 1.83 tube, bore 3.38), not the
  3.0 x 1.5 tube; every row carries the same frame, so the ranking holds; the absolute T4 numbers move when the build is
  resized. The coupons are drawn with the 3.2 bores.
- The Overseer cameras: outside their fields they sit 27 mm or more inside the cage. Square on to the lens, with OS1 the
  rear camera stands 2.2 mm past the cage and bumpers (today 5.1 behind) and the side ones 2.1 behind (today 9.4). The
  Hard rules allow a field sensor first inside its field, but Spark's CAM_IN (3 Dec) set the cameras inside the hull.
  Bigger domes near it do not fix the rear one (R 23 on T3, T4, B3, B4: +0.4; R 26 on B0, B2, B3, B4, B6: -0.15); about
  5 to 6 mm more `CAM_IN_R` on the rear camera should (E, not run).
- Not run: a drop test, the system check on the swapped build, the topology on the nodes.

## Shape and infill study (4 Dec)

Spark 4 Dec: "Can we confirm the I fill is optimal it Dosent look like the best compression"; "We need to stop comps
comparing one or two structures I thought we are doing research and testing for each design choice"; "This includes the
shape of the bumpers as well". The question: inside the v2 envelope, which shape, infill pattern and density takes the most
energy before the frame breaks, in the hard landings and crashes that did the damage. Code: `duet/bumpers/v3.py` (laws,
shapes, column model, solids), `v3land.py` (frame cases), `v3study.py` (caps, screen, frame stage, report), `v3pics.py`.
Results: `duet/bumpers/runs/v3/` (`caps_*.json`, `screen_*.json`, `frame_*.json`, `report.json`, `pick.json`, pictures).
Tags: P published, E estimate or model, F frame model, C drawn, M mesh.

### Method

1. **Envelope (C).** Every candidate keeps v2's seat: the same PCTG dish, screws, washer or captured plate, footprint no
   wider than today's part (Scout foot a 14.85, top 13.0; Overseer foot 14.0, top 13.0 mm) and crown no higher than today's
   (Scout foot 11.33, top 13.0; Overseer foot 21.0, top 19.0 mm). Printed axis up on the bed, no supports, overhangs to 45
   deg; anything not in one piece is left out (`v3.one_piece`, `overhang_ok`).
2. **Failure forces (F).** Each drone's frame model (`v3land.py`: v2land's cases, node-only failure, sockets x 1.5) runs
   today's parts. For every landing case (flat, the 20 deg tilts, one foot first at 30 deg) and crash case (top, side,
   corner hits) the force on the most loaded touched bumper of the role at the frame's first failure is that case's cap,
   with its load angle to the bumper axis (Scout feet sit 15 deg out, so every landing loads them about 15 deg off axis;
   Overseer feet 0 deg in flat and tilt, 30 deg one foot; tops 18 to 60 deg). Caps over 5000 N (a part past its stop) are
   clamped. `caps_<drone>.json`.
3. **Crush law of a candidate (E).** v2's column model generalised to an off-axis platen: columns run along the load
   normal from where they first meet TPU to the first thing under them, hard (dish face, PCTG ring, solid shelf, plate)
   or air (an overhang, a counterbore, under a waist or a post: a free column). Each column's strain is the platen's
   penetration over its length, its stress the pattern's law at its density and at the load's angle to the print axis.
   The law stops where the platen meets a screw head or the dish rim, then a steep rise. At 0 deg with v2's own hex law
   it gives v2's law_full within 2 % in energy (Scout foot 2.458 against 2.514 J, Overseer 17.12 against 17.48 J) and 1 % in
   force at 2, 4, 6 mm, same mass.
4. **Figure of merit (E).** Energy absorbed before the force reaches each case's cap, at that case's angle. Screen score:
   the worst ratio over all cases against today's part (1.00 = today), under two rules for free columns (below), the worse
   of the two; also J per g and the mean ratio. Density 10 to 60 % in 5 % steps for every (shape, pattern).
5. **Frame stage (F).** The best five (at most two of one shape), the best of today's own shape and graded versions of the
   two best (a soft top layer over a stiffer core, one height-range modifier, as the Overseer foot has today) go back into
   the frame model with their laws at every case's angle and their mass; today and the two best also under the second
   free-column rule. The landing and crash heights there decide.
6. **Pick rule.** Today stays unless a finalist survives its worst case at least 5 % higher in the frame model, is no worse
   under the second free-column rule, keeps a screen ratio of 1.00 or more (also with its free-column share set to v2's
   0.5: concentric's 0.2 is E), and carries no more than 10 points more of its force on free columns than today's part (the
   free-column rule is the model's weakest assumption, so a shape that leans on it more cannot win on it). Within 3 % of the
   best the lightest; an untested pattern, or a part with no wall or top skin (open cell ends on gravel, not modelled),
   gives way to a tested, walled one within 5 %.
7. **Solid check (C, M).** The pick, the coupon candidate and every coupon file go through `nox/solid_check.py`
   (`v3study.gate_ok`, cached in `runs/v3/gate.json`); a shape that fails gives way to the next. The field itself is a
   model screen and is not gated.

**Free columns, two rules (E).** v2's rule: a column over air carries half its plateau (K_FREE 0.5) and never densifies.
Second rule: it also densifies past eps_d at that half share. No published test isolates this; the truth is between. The
screen scores both and keeps the worse; the frame stage reruns today and the two best under the second.

### The field

**Patterns (Bambu Studio's list, tier 1 and 2 modelled):** honeycomb (today), grid, triangles, tri-hexagon, concentric,
rectilinear (same law as zig zag and cross zag), cubic, adaptive cubic, gyroid, 3D honeycomb, cross hatch; locked zag
listed only (a shoe pattern, like rectilinear in z). Not in Bambu Studio: TPMS-D, lateral honeycomb, lateral lattice
(OrcaSlicer 2.3 only); lightning, Hilbert, Archimedean, octagram (no load path in z); aligned rectilinear (no lateral
bracing). **Shapes:** column (flat top, 3 mm fillet), pad (crown 3 and 5 mm lower), flat dome at the full footprint, round
dome (0.85 footprint), spheroid, ring dome (open centre), frustum (top 0.30, 0.55, 0.80 of the base), hourglass (waist 0.65
and 0.80, where 45 deg holds), tube (bore 4.5 and 7.0, Overseer only: on the Scout a bore past the 6.5 counterbore cuts the
crown off its shelf), 3, 4 and 6 posts on a common base, a lattice with no wall or top skin, bellows (wall 1.2 and 2.0), and
curved-beam stacks (a spring metamaterial, QIU04, beams 2 to 3.5 mm). 11 densities each: about 2,400 rows a part.

### Pattern laws and sources

Plateau sigma_pl = C x k(th) x 1.5 (impact rate) x 0.27 MPa x (rho / 0.20)^n; linear to 4 % strain at peak x sigma_pl, back
to the plateau over 4 % more for a straight-stacked 2D pattern (buckling), rising by `rise` to eps_d = 1 - ad x rho, then
densification. Off the print axis the plateau takes k(th) and the peak fades as 1 + (peak - 1) exp(-(th / 10.2)^2).

| Pattern | C | n | peak | rise | off axis k(th) | basis |
|---|---|---|---|---|---|---|
| honeycomb | 1.42 | 2.0 | 1.5 | 0 | prism | BEL21, LC21, INS25, WANG25 (P), BUS25 peak / mean 1.5 (P) |
| grid | 1.25 | 2.0 | 1.5 | 0 | prism | LC21, INS25 order (P) |
| triangles | 1.30 | 2.0 | 1.6 | 0 | tri | INS25 order (P), peak E |
| tri-hexagon | 1.30 | 2.0 | 1.5 | 0 | tri | none (E) |
| concentric | 1.10 | 2.0 | 1.6 | 0 | rings | NACE21 (P) |
| rectilinear | 0.55 | 2.2 | 1.0 | 0.6 | iso | ORCA, JL22, WANG25 order (P), size E |
| cubic | 1.05 | 2.0 | 1.05 | 0.2 | iso | INS25 order (P) |
| adaptive cubic | 0.90 | 2.0 | 1.05 | 0.25 | iso | cubic x 0.85 (E) |
| gyroid | 1.00 | 2.0 | 1.0 | 0.25 | iso | `dome_model.py`, NACE21 no drop (P) |
| 3D honeycomb | 1.10 | 2.0 | 1.0 | 0.3 | near iso | NACE21 cross3D analogue, ORCA (P), size E |
| cross hatch | 1.15 | 2.0 | 1.3 | 0.1 | tri | ORCA (P), size E |

k(th) (E unless P): prism 1.0, 0.95, 0.75 at 0, 15, 25 deg (ARQ23, P), 0.40 at 45, 0.10 at 90 (GA97 in-plane, E); tri
1.0, 0.97, 0.86, 0.62, 0.35; rings 1.0, 0.92, 0.68, 0.30, 0.06; iso 1.0; near iso 0.92 at 45.

- **BEL21** Beloshenko et al. 2021, Polymers 13(17) 2986: TPU honeycomb absorbs 42 % more than gyroid (P).
- **LC21** Leon-Calero et al. 2021, Polymers 13: ten TPUs, grid, gyroid, honeycomb 10 to 80 %; honeycomb strongest, gyroid
  clearly under grid at 10 to 20 % (P).
- **NACE21** Nace et al. 2021, Rapid Prototyping J 27(11): TPU 93A concentric, cross, cross3D, gyroid; 2D straight-stacked
  patterns buckle and drop, 3D ones stay elastomeric; cross3D stiffest plateau (P).
- **BUS25** Bustihan, Hirian, Botiz 2025, Polymers 17(22) 3035: TPU 95A honeycomb out of plane, peak 1.5 MPa, CLE 0.665 (P).
- **INS25** Applied Sciences 2025, 15(7) 3916: TPU 95 insoles, honeycomb, grid, triangles, cubic, gyroid at 14 to 20 %;
  honeycomb first (P).
- **WANG25** Wang et al. 2025, BioResources 20(3) 5398: Bambu TPU corner guards, honeycomb over gyroid over linear (P).
- **JL22** Jung and Lee 2022, J Korean Soc Clothing Textiles 46(3) 481: 12 Cura patterns at 20, 50, 80 %; patterns that repeat
  the same shape every layer carry most (P).
- **ARQ23** Arquilla et al. 2023, Materials 16 5462: Al honeycomb under combined load at 0, 15, 25 deg: peak over plateau
  1.88 at 0 falls to 1.10 at 15 deg, plateau down about a quarter by 25 deg (P, metal, used for the shape of k only).
- **BATES16** Bates, Farrow, Trask 2016 and 2019: NinjaFlex honeycombs, uniform and graded; grading spreads the force (P).
- **GA97** Gibson and Ashby 1997, Cellular Solids: n = 2 for bending-dominated cells, n = 3 for out-of-plane prism buckling,
  densification 1 - 1.4 rho; the gap filler for every exponent and eps_d (P, theory).
- **QIU04** Qiu, Lang, Slocum 2004, J MEMS 13(2): curved-beam force about 740 E I h / l^3 (P, theory).
- **ORCA**, **BAMBU**: OrcaSlicer and Bambu wiki pattern ratings and descriptions (P, rigid-material ratings).

**Where the sources disagree.** BEL21 puts honeycomb 42 % over gyroid, but compares honeycomb at 29.7 % against gyroid at
37.0 % solid; LC21 and INS25 agree on the order at matched density with a smaller gap. GA97 gives prisms n = 3 out of plane
(elastic buckling), the TPU tests fit nearer n = 2 (walls bend and fold rather than buckle cleanly); the model uses 2 for
all. NACE21 finds the 3D cross3D stiffest in plateau where ORCA rates 3D patterns lower in z than honeycomb; the 3D
honeycomb law here sits between. Nobody tested TPU off axis: k(th) for prisms comes from aluminium (ARQ23) and is the
study's main transfer.

**The gyroid law in `duet/lib/domes.py` and `dome_model.py`.** SIG20 0.27 MPa (x 1.5 at impact) came from LC21's grid data
at 10 to 20 %, not gyroid; LC21 has gyroid clearly under grid there. So the repo's gyroid law is probably about 20 % high
(E). Every pattern here scales off the same law, so the ranking holds; absolute densities may need about 10 % more (the
square root of 1.2) for the same plateau. The coupons set it.

**Gibson-Ashby fills (GA97, theory, E).** Where no TPU test gives a number the model takes Gibson and Ashby's: the exponent
n = 2 for every pattern (fitted in TPU only for honeycomb, grid and gyroid), densification at eps_d = 1 - 1.4 rho for every
pattern, and the prism patterns' plateau at 45 and 90 deg (in plane over out of plane).

### Results

**The field (E).** 8,828 rows: Scout foot 1,877, Scout top 2,141, Overseer foot 2,405, Overseer top 2,405 (on the Scout a
tube is out: its bore would cut the crown off the shelf). `runs/v3/field.png` shows every shape x pattern at its best
density. Each number is the worst case's energy below the failure force against today's part (1.00 = today):

| Part | Best shapes (pattern, density, ratio) | Patterns, each on its best shape |
|---|---|---|
| Scout foot | 6 posts honeycomb 60 % 1.33; column honeycomb 35 % 1.22; lattice, no wall 1.22; bellows (wall 2.0) 1.20; frustum (top 0.80) 1.16 | honeycomb 1.33, triangles and tri-hex 1.26, grid 1.20, 3D honeycomb and cross hatch 1.15, gyroid and cubic 1.11, adaptive cubic 1.03, locked zag 0.94, rectilinear 0.90, concentric 0.80 |
| Scout top | column honeycomb 40 % 1.12; lattice, no wall 1.07; bellows (wall 2.0) 1.06; frustum (top 0.80) 0.85 | honeycomb 1.12, triangles and tri-hex 1.11, cross hatch and 3D honeycomb 1.09, cubic 1.08, grid 1.07, gyroid 1.07, adaptive cubic 0.99, locked zag 0.94, rectilinear 0.91, concentric 0.81 |
| Overseer foot | column concentric 30 % 1.15; tube (bore 4.5) concentric 1.09; bellows (wall 1.2) honeycomb 1.05; frustum (top 0.80) 1.01 | concentric 1.15, honeycomb 1.08, triangles and tri-hex 1.04, adaptive cubic 1.02, grid 1.01, cross hatch and gyroid 1.00, cubic 0.99, 3D honeycomb 0.98, rectilinear and locked zag 0.96 |
| Overseer top | bellows (wall 2.0) concentric 1.05; column concentric 1.05; bellows (wall 1.2) cubic 1.05; tube (bore 4.5) 1.03 | concentric and cubic 1.05, triangles, tri-hex and gyroid 1.02, honeycomb 1.00, cross hatch and adaptive cubic 0.99, grid and 3D honeycomb 0.98, locked zag 0.82, rectilinear 0.78 |

- Shape matters more than pattern: across shapes on one part the best ratio runs from about 0.1 to 1.3, across patterns on
  the best shape about 0.8 to 1.3. Domes, round domes, ring domes, hourglasses, pads and frustums with small tops all lose
  to a straight column under the full footprint: off axis a column keeps its full section under the load, a dome's crown
  meets the platen on a small patch first.
- Honeycomb leads both Scout parts and is within 7 % of the best on the Overseer's. Gyroid never leads (1.00 to 1.11).
  Rectilinear and locked zag sit 4 to 22 % under today; curved TPU beams (a spring metamaterial, QIU04) store 0.06 to 0.35
  of today's energy before the frame's force: TPU beams are too soft per gram.
- Off axis the honeycomb's buckling peak fades: peak over plateau 1.06 at the Scout feet's 15 deg against 1.5 flat (ARQ23's
  shape, E), so it is not harsh in the cases that break things.
- Concentric leads the Overseer only on its own share for a column over air (0.2, E, no test); at v2's 0.5 the best
  concentric foot falls to 0.83 to 0.95 of today and the best top to 0.53.

**Frame stage and picks (F, current frames).**

| Part | Today | Best finalist | Pick |
|---|---|---|---|
| Scout S2 foot | dome R32 H12, honeycomb 30 %: worst 193.4 cm, 3.24 g fitted | 6 posts honeycomb 60 %: 211.8 (out: 0.96 of its force over air, fails the solid check) | **column r14.85 H11.3, honeycomb 35 %: 206.2 (+6.6 %), 3.68 g (DEFAULT)** |
| Scout S2 top | column, honeycomb 28 %: 153.3 | column, triangles graded 30 over 40 %: 155.5 (+1.4 %) | today's |
| Overseer OS1 foot | column, honeycomb graded 15 over 20 %: 36.6 | column, concentric graded 26 over 34 %: 42.9 (0.83 of today at a 0.5 share) | today's |
| Overseer OS1 top | column, honeycomb 20 %: 32.4 | bellows (wall 1.2), cubic 21 %: 33.2 (+2.5 %) | today's |

- **Scout foot, the column against the dome (E unless F):** worst landing 206.2 against 193.4 cm (one foot first at 30
  deg, R0-M5, F); under the densifying free-column rule 160.6 against 106.1 (F); flat 355.2 against 366.6, tilt 328.1
  against 324.7 (F). Energy below the failure force at 15 deg 2.68 against 2.02 J, 1.17 against 1.09 J per g of TPU; TPU
  2.29 against 1.85 g, fitted 3.68 against 3.24 g (+0.44 g a foot, +3.5 g a set); share of force over air 0.67 against
  0.66; crown 9.3 mm proud, stroke to the heads 6.4 mm (C). The lattice with no wall lands 207.2 for 0.38 g less TPU but
  has open cell ends; the column is within 5 % and walled. The extra grams buy 6.6 % more landing height in the case that
  breaks the frame.
- **Overseer foot:** the tube with a 4.5 mm bore in concentric graded 26 over 34 % (41.9 cm, 1.01 of today at a 0.5 share)
  was the only concentric foot to pass every rule, and it fails the solid check as drawn (a 1.0 mm floor over the plate and
  knife edges where the bore meets the counterbores). Today's foot stays; a concentric column is a drop coupon. The best
  honeycomb alternative, a one-rate column at 20 %, lands 37.6 (+2.7 %, under the margin).
- **Tops:** no top moves its crash case by 5 %: the crash limits sit in the frame, not in the top's crush.

**Notes on the model.** v3land runs the current frames; today's Scout foot lands 193 cm worst there (R0-M5), where the v2
README's 102.7 was the earlier branch frame (B4-B5): compare only within one frame. Under the densifying free-column rule
the laws' end forces run past 100 kN on short free columns (exponential densification over a few mm); that is an artefact
at the stop, past every cap, so the energies below the caps stand and the densify-rule heights are a lower bound (E). The
6 posts lead the Scout screen but carry 0.96 of their force on columns over air, and as drawn their base is 1.0 mm over the
shelf with the posts on necks under 2 mm: out until redrawn, and a redrawn posts foot needs its own coupon.

**What is published and what is model.** P: the pattern order at 0 deg in TPU (BEL21, LC21, INS25, WANG25, JL22), the
honeycomb's peak over mean (BUS25), 2D patterns buckle and 3D ones do not (NACE21). E: every off-axis law (k(th) borrows
aluminium's shape), the share a column over air carries, the absolute plateau level (scaled off the repo's gyroid law,
probably 20 % high), every mass. F: every landing and crash height. Only the coupons can confirm the off-axis plateau in TPU
95A, the free-column share and the absolute level.

**Drop coupons.** `print_v2/README.md`, "Drop coupons for the shape and infill study (4 Dec)": Scout dome 30 % (control),
column 35 % (DEFAULT), lattice with no wall 35 %, bellows (wall 2.0); Overseer graded column 15 over 20 % (control),
bellows (wall 1.2), column concentric graded 26 over 34 %. Each flat, on a 15 deg and a 30 deg wedge, 5 to 30 cm, 1.0 kg
striker, clay over the screw head; predicted crush and force for each in the README (E). On the 30 deg wedge the foot that
takes the highest drop without flattening the clay to the head wins; a modelled pick that loses to its control goes back.
