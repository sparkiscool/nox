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
