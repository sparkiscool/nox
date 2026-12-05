# Conquest side bumper (left; the right is its mirror), 5 Dec

Worker draft for the Conquest (Spark's new Overseer: mechanical armour on springs). Script: `bumper.py` (writes
`bumper.json`, `press_model.json`, `hardpoints_needed.json`, `meshes/`, `pics/`). Numbers are tagged P published,
M measured, C calculated, E estimate, F model (the impact and press models in `bumper.py`). Every number below comes from
`bumper.json` of the committed run unless it is tagged P with a source.

## What the part is

Two large side shells cover almost the whole drone, one a side. Each shell is a curved cage of carbon rods on printed
PETG nodes (6 mm stringers along x, 3 mm ribs round the section, 3 mm diagonals in every bay), and the shell itself is
the suspension platform: no flat plate. It floats on eight RC oil shocks with a ball at each end, anchored on posts on
the four duct rims of the core. A hit anywhere on the outer face (straight in, corners, glancing, top and bottom edges,
steep presses) moves and tilts the shell on its shocks; the shocks take the energy and the oil takes it out. Front and
back hits are not this part's job; landing is on hold.

## Why RC oil shocks

- An RC coilover is a spring plus an oil damper in one 15 to 19 g part with ball ends: two-force by construction, so
  it never takes a side load (P: S10 ball ends, 3 mm holes; D1, D2).
- The piston pushes oil through small holes, so the damping force rises with the square of speed (orifice law, D4;
  piston hole count and oil weight set it, D2; curve shapes, D3). A square-law damper plus a spring gives a nearly
  flat force over the stroke at impact speed: the most energy for the least peak force (C).
- Preload sets the rest point; the spring rate and the oil are tuned apart (D1, D2).
- Pick family: INJORA DRX dual-rate 80 to 120 mm, BZ-05BS (P, S10): stroke 18 to 38 mm, 15 to 19 g with spring,
  3 mm rod ends, alu caps. Bore 11 mm is E. The catalogue of the twenty shocks looked at, with how each is rated, is
  `../rc_shocks.py` (S1 to S12).

## How to hang a shell on shocks: what the search found

1. A car corner (double A-arm plus pushrod, layout A) gives the shell one free direction. Any hit off that
   direction is taken by the rigid links: they bind (side load ratio in the table) and the shocks do nothing.
2. Shock fans along the face normal (B) take straight-in hits, but a glancing or edge hit tops the opposite shocks
   out, and topped-out shocks are rigid in tension.
3. Six legs (a hexapod, C) can hold the shell in all six directions, but a six-leg platform can only be preloaded
   where it is singular: the self-stress that holds every shock at mid stroke exists only when the six leg lines are
   dependent, and then one motion has no stiffness at all (computed lam_min = 0 for every mirrored six-leg layout).
   Mirror symmetry (left to right inside the bumper: front and rear, upper and lower) makes this worse.
4. Eight legs in two mirrored pair types fix it (D, the pick): one pair type pushes the shell in (anchors outboard of
   their nodes), the other pushes it out (anchors inboard). Each type has an upper and a lower leg (mirrored about mid
   height) at the front and at the rear (mirrored in x). The two types hold each other at mid stroke, so every shock
   can stroke both ways and the shell is stiff in all six directions with no free motion.
5. Preload is not free: a compressed leg adds a negative geometric stiffness (-F/L). Above about 8 mm of preload the
   platform buckles sideways (negative tangent stiffness, C); 4 mm (DEFAULT, the outward pair's preload) keeps every
   direction stiff and the shell rattle free.
6. Grommets only (E): soft and simple, but 4 mm of travel: they bottom on every hit.

## The pick

**Suspension: D, the wrap-around octopod (eight RC oil shocks, ball both ends, no links).**

| | |
|---|---|
| inward pair (4) | INJORA DRX 90 mm (P, S10), 78.5 mm eye to eye at rest (mid stroke, +-10.5 mm usable, C). Anchors on posts on the top and bottom rims of the left front and rear duct rings, 120 deg round the ring (x +-69, y 255, z 64 / -34, C); all four run to the two middle-frame nodes at 70 deg (top and bottom stringers) |
| outward pair (4) | INJORA DRX 120 mm (P, S10), 101 mm at rest (+-18 mm usable, C). Anchors on the duct rims at 15 deg (x +-270, y 175, C), to the end frames' 35 deg nodes |
| springs | 11 N/mm a shock (DEFAULT, best of 6 / 8 / 11 flown); preload 93 N inward pair, 44 N outward pair (4 mm, DEFAULT) so every shock sits near mid stroke and the shell cannot rattle |
| dampers | orifice 30 N s2/m2 a shock at the shaft (DEFAULT, best of 20 / 30 / 45 flown): about 5.3 mm2 of piston hole, five 1.2 mm holes in the 11 mm bore (C, silicone oil, E) |
| stiffness at rest | 47 N/mm straight in, 17 N/mm fore and aft, 11 N/mm up and down; roll about the long axis 1.5e5 N mm/rad (the softest direction); every direction positive (C) |
| shell | 20 stringers 6 mm, 20 ribs 3 mm, 16 diagonals 3 mm, 25 nodes; rods 74 to 175 mm, all longer than the 33 mm carbon break-even |
| mass, one side | rods 96.8 g (C), nodes 124.6 g (M, the drawn meshes in PETG), shocks 140 g (P), stiffer springs over the kit ones 24 g (E), ball studs 16 g (E): **401.4 g** (E). Both sides about 800 g |
| airflow | rods, nodes and shocks shade 3.6 % of the left duct discs from above and 3.7 % from below (C) |
| print files | 15 node files in `meshes/nodes/` (the front half; the rear half is the same nodes mirrored in x), PETG, 7 mm hub, sockets with 2.0 walls (6.2 bore 12 deep for the 6 mm tube, 3.2 bore 10 deep for the 3 mm rod), M3 heat-set boss Ø12 with wall 3.9 for each ball stud. Solid check: PASS on all 15 (`bumper.json` solid_check) |

The layout came out of a search, then flight: every mirrored inward pair x outward pair (47 single pair types, rim posts
12 and 28 mm tall, 14 pushing in, 31 eight-shock layouts that clear and balance) was checked for duct clearance, a preload that balances, a positive stiffness in every
direction with the preload's geometric terms, and the travel before a stop or the core along each case's contact
force; the six best were flown through all 14 hits over the 3 x 3 spring and damper grid, then pressed with 150 N held
on every case (C, F; table below). Only the pick takes all 14 hits. Taller (28 mm) rim posts did not help: they
shorten the outward legs to the 90 and 110 mm shocks and lose stroke.

| inward pair (anchor round the ring, node, post) | outward pair | shocks (mm) | stiffness index | travel to a stop or the core, worst / centre (mm) | flown: hits clear of 14, peak g, spring, damper |
|---|---|---|---|---|---|
| 60 deg, end frame 70 deg node, 12 mm post | 135 deg, frame 3 35 deg node, 12 mm | 100 / 110 | 0.10 | 18 / 30 | 8, 20.5, 11, 30 |
| same | same, 28 mm post | 100 / 110 | 0.08 | 19 / 30 | 8, 23.2, 8, 45 |
| 105 deg, mid frame 70 deg, 12 mm | 45 deg, frame 3 35 deg, 12 mm | 120 / 100 | 0.15 | 17 / 23 | 10, 16.3, 11, 20 |
| 120 deg, mid frame 70 deg, 12 mm | 45 deg, frame 3 35 deg, 12 mm | 90 / 100 | 0.13 | 12 / 23 | 12, 23.6, 11, 45 |
| same | same, 28 mm post | 90 / 90 | 0.11 | 12 / 19 | 8, 19.9, 11, 30 |
| **120 deg, mid frame 70 deg, 12 mm** | **15 deg, end frame 35 deg, 12 mm** | **90 / 120** | **0.55** | **8 / 18** | **14, 19.1, 11, 30** |

Spring and damper grid on the pick with its drawn nodes (C, F): 11 N/mm takes all 14 hits at 30 and 45 N s2/m2 (peak g
19.5 and 23.6) and 12 at 20; 8 N/mm takes 10 to 12; 6 N/mm takes 8. Softer springs run the shocks onto their stops.

## Every hit, 1.5 m/s into a 120 mm post (F, `bumper.py` impact model; drone 2.347 kg, E)

Stroke is the hit point's move toward the core at the deepest moment; the pictures `pics/hit_*.png` show that pose
(dark) over the rest pose (grey), from behind and from above, with the stroke drawn.

| hit | stroke at the hit (mm) | shell tilt (deg) | shock stroke used | g at the electronics | gap to core (mm) | post force (N) | largest shock force (N) | into the core (N) |
|---|---|---|---|---|---|---|---|---|
| straight in, centre | 7.3 | 0.1 | 40 % | 18.9 | 35 | 603 | 134 | 393 |
| front top corner | 22.0 | 4.4 | 75 % | 2.4 | 22 | 285 | 151 | 63 |
| front bottom corner | 27.4 | 5.2 | 95 % | 2.1 | 18 | 255 | 157 | 54 |
| rear top corner | 22.0 | 4.4 | 75 % | 5.8 | 22 | 285 | 151 | 63 |
| rear bottom corner | 27.4 | 5.2 | 95 % | 5.4 | 18 | 255 | 157 | 54 |
| glancing 60 deg to the face, sliding aft | 6.5 | 0.3 | 56 % | 19.5 | 34 | 552 | 122 | 326 |
| glancing 30 deg, sliding aft | 4.0 | 0.5 | 63 % | 15.9 | 39 | 284 | 127 | 202 |
| glancing 60 deg, sliding down | 6.5 | 0.7 | 51 % | 15.3 | 36 | 544 | 124 | 320 |
| glancing 30 deg, sliding down | 4.0 | 1.4 | 55 % | 9.6 | 38 | 255 | 117 | 199 |
| steep, 15 deg to the face (75 off the normal), sliding aft | 2.5 | 1.3 | 34 % | 4.9 | 30 | 130 | 119 | 71 |
| steep 15 deg at the front top | 4.8 | 1.4 | 28 % | 1.4 | 29 | 92 | 112 | 25 |
| top edge | 17.6 | 7.4 | 71 % | 4.4 | 30 | 441 | 131 | 81 |
| bottom edge | 17.3 | 7.3 | 70 % | 4.4 | 29 | 441 | 131 | 82 |
| top edge, 30 deg, sliding down | 5.6 | 1.6 | 25 % | 1.2 | 29 | 182 | 118 | 25 |
| 30 cm fall onto the side (2.43 m/s) | 10.4 | 0.2 | 56 % | 39.3 | 32 | 1051 | 231 | 818 |

No shock reaches its stop, no rod comes within 18 mm of the core, and no shock sees a side load (balls at both
ends). The shocks' rated end load is 450 N for a 3 mm rod end (E, `../rc_shocks.py`); the largest seen is 231 N.

Static press, 150 N held (C): straight in 3.1 mm. Held on a corner, the shell rolls 12.7 deg about its long axis, one
shock sits on its stop and the rod comes 5.9 mm from the core; on the top or bottom edge, 11.4 deg and 18.5 mm. The
impacts are fine; a steady lean on a corner is the weak case (open item 3).

## The five mounts at the same straight-in stiffness (C, F)

| mount | shocks + rigid links | hits clear of 14 | peak g | link force / post force (binding) | weakest stroke / centre stroke | max tilt at 150 N (deg) | mount mass (g, E) |
|---|---|---|---|---|---|---|---|
| A car double A-arm and pushrod | 2 + 5 | 2 | 53.3 | 12.0 | 0.1 | 19.7 | 78 |
| B planar shock fans and x rods | 6 + 2 | 6 | 58.5 | 7.6 | 0.0 | 36.8 | 156 |
| C hexapod, six shocks | 6 + 0 | 3 | 33.4 | 0 | -8.1 (moves the wrong way) | 28.2 | 144 |
| **D wrap-around octopod (pick)** | **8 + 0** | **14** | **19.5** | **0** | **1.0** | **12.7** | **192** |
| E rubber grommets only | 0 + 0 | 14 (bottoms at 4 mm) | 47.7 | 0 | 1.0 | 1.1 | 12 |

`pics/mounts.png` shows the five from behind.

## Hard points for core_b

`hardpoints_needed.json`: eight M3 ball studs on posts on the left duct rings (the right side mirrors in y), each with
its position, standoff, line of action, static preload (44 or 93 N, always on) and peak load (151 to 231 N, F). Peak
load into the core over every case: 393 N in a 1.5 m/s straight-in hit, 818 N in the 30 cm side fall (F). Keep clear:
32 mm rod to core at rest, 18 mm at the worst hit.

## press_model.json

Shell 2714 tris (outer surface, rods, nodes), core 1328 tris, ref = shell CG, K 6 x 6 tangent at rest (N/mm, N/rad,
N mm/rad), the eight shocks (a, b, J, stroke, rate 11, preload), no links (all two-force legs), three check presses at
150 N (centre, glancing 30 aft, top edge) with their q, and K samples at 50 % and 100 % shock stroke straight in
(464 N and 933 N, C).

## Open questions and next steps

1. **Springs (DEFAULT 11 N/mm).** The DRX kit springs are crawler springs (P, S10: 0.9 and 1.0 mm wire), far softer
   than 11 N/mm (E). The pick needs aftermarket or wound springs that fit the DRX body; 8 N/mm loses 2 to 4 hits to the
   stops.
2. **Mass, 401 g a side (E).** The nodes (125 g, M, after the hub went from 8.5 to 7 mm) still weigh more than the
   rods (97 g). Shorter sockets and hollow hubs are next; weight is reported, not a gate.
3. **Roll about the long axis is the soft direction.** A held 150 N corner lean puts a shock on its stop. Taller rim
   posts were searched and lost (shorter legs, less stroke); a third pair or anchors further out along x are next. It
   also sets the springs: 11 N/mm is needed for roll, which makes straight in stiff (47 N/mm) and the centre hit 19 g.
4. **Centre and fall g.** The centre hit's 18.9 g and the fall's 39.3 g use only 40 % and 56 % of the stroke: the
   straight-in stiffness and the oil at first contact. A digressive piston (bleed plus blow-off, D3) and a softer
   straight-in rate (item 3) should cut both.
5. **The shell is modelled rigid.** The 3 mm ribs and diagonals take the post force (up to 1051 N in the fall) as
   bending between nodes; a frame check of the shell is still owed.
6. **Placeholder core (E).** Ducts at (+-139, +-139), pack, spine, electronics, lidar as boxes; M_DRONE 2.347 kg is
   the Overseer V1 stand-in. Rerun when core_b exists.
7. Front and back hits are not this part's job; bottom landing is on hold. No TPU part is needed.

## Sources

Shocks (the catalogue in `../rc_shocks.py`; page text read as data, no quote over 15 words):

- S1 INJORA micro threaded shocks (listing): https://limitlessrc.com/products/injora-led-light-controller-for-1-18-1-24-rc-crawlers-dg-l34-copy
- S2 INJORA 39 mm threaded oil shocks for SCX24 / FCX24M: https://ironcityrchobbies.com/products/injora-39mm-aluminum-threaded-oil-shocks-for-axial-scx24-fms-fcx24m-1
- S3 INJORA 53 mm threaded oil shocks for TRX-4M: https://helidirect.com/products/injora-53mm-aluminum-threaded-oil-filled-shocks-for-1-18-trx4m-4m-24-1
- S4 INJORA 59 mm long threaded oil shocks for TRX-4M: https://www.helidirect.com/products/injora-59mm-long-threaded-oil-filled-shocks-for-1-18-trx4m-4pcs-black
- S5 Pro-Line shock guide (PDF): https://www.prolineracing.com/on/demandware.static/-/Sites-horizon-master/default/dwad9f8da5/Manuals/Pro-Line_ShockGuide.pdf
- S6 Pro-Line Big Bore scaler shocks for TRX-4M: https://www.prolineracing.com/product/PRO639200.html
- S7 51 mm long travel shocks for TRX-4M: https://classicrcshop.com/products/aluminum-51mm-long-travel-shocks-grey-for-traxxas-trx-4m
- S8 Traxxas 9764 GTM shocks, assembled without springs: https://superstitionhobbies.com/products/9764-shocks-gtm-assembled-w-o-springs-2
- S9 Losi 60 mm adjustable shocks (Mini-T 2.0): https://hobbiesdirect.com.au/Losi-60mm-Complete-Rear-Adjustable-Shocks-2Pcs-LOS213001
- S10 INJORA 80 to 120 mm DRX dual-rate shocks for 1/10 crawlers (the pick's family), BigSquidRC: https://www.bigsquidrc.com/injora-80-120mm-dual-rate-shocks-for-1-10-scale-crawlers/
- S11 Team Associated shock kit V2, 12 x 23 mm: https://60years.associatedelectrics.com/shock-kit-v2-12x23mm/
- S12 Traxxas 7461G long GTR shocks: https://traxxas.com/7461g-110-green-aluminum-long-gtr-shocks-2

How oil shocks work and are tuned:

- D1 "RC Shocks Explained", CompetitionX: https://www.competitionx.com/?p=424
- D2 RC shock tuning guide (piston holes, hole count, oil), Adrenaline RC: https://www.adrenalinercracing.com/blogs/news/rc-shock-tuning-guide-understanding-shock-pistons-hole-count-shape-track-conditions
- D3 Damping curves, progressive, linear and digressive, Pinkbike: https://www.pinkbike.com/u/R-M-R/blog/damping-curves-progressive-linear-digressive.html
- D4 Damper orifice flow (arXiv 2312.17175): https://arxiv.org/html/2312.17175v1

Car and landing gear layouts compared broadly: the repo's own survey `duet/research/offroad_suspension.md` (its sources
are listed there with URLs).
