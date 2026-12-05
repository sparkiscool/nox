# Stronger joints for landings (joint study, 4 Dec)

Raise each V2 drone's worst landing on the picked landing model (`--model v2`, `duet/LANDING_MODEL.md`) for the least mass,
with rigid changes only (sockets, through-bores, print directions, members, layout; a second study takes the soft cage
mounts). Spark, 4 Dec: "We will not keep ve faster than 1.5 not really worried about flight collisions since we have
avoidance software more just landing". Target (DEFAULT, the coordinator's reading): no damage from a 30 cm drop (2.43 m/s)
at any tilt up to 30 deg; in-flight hits only as a pass or fail at 1.5 m/s (T4's worst direction).

Tags: P published or measured, M mesh, C CAD, E estimate, F frame model. Every height and speed here is F, every mass change E.

## In short

RESULTS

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

FIELDS

FINALISTS

PICKS

SOCKETS

COUPONS

FLAGS
