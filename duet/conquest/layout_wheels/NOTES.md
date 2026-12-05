# Conquest wheel layout, basic shapes (5 Dec, reworked in the afternoon)

The Conquest as a layout only: every part a plain box, cylinder or ball, placed and checked, nothing
designed yet. Script `layout.py` (meshes in `meshes/`, pictures in `pics/`, numbers in `results/layout.json`);
`../view.py` turns it into the viewer's Conquest tab.
Run: `nice -n 10 python3 duet/conquest/layout_wheels/layout.py` (about 8 min on the box, nearly all of it the solid checks),
then `python3 duet/conquest/view.py`. Cheap enough for the box, so no GitHub run. Tags: P published, M mesh, C calculated
on the drawn shapes, E estimate.

## What Spark asked (5 Dec, relayed)

- 1:07 PM: "wheels too far forward no way we could mount them on a axle like this without getting in the propwash". The
  first pass had the axle at x 200, 20 ahead of the front motors: any axle or mount to the body crossed the front wash.
- 1:08: wheels back toward the centre, "as close to the front props as possible without getting in the way so right
  behind it". This set the spot, so positions were not compared; the ways to carry the wheel there were.
- 1:09: the axle at the body's vertical centre, not low; bigger wheels, so they guard top and bottom.
- 1:10: no carbon cage over or round the wheels; show the motor, the axle and the drive. Mounted on the body.
- 1:11: a Stark-drone style cue; dropped at 1:33 ("just make the layout ... as fast iterations as possible"): basic shapes.
- 1:23: the stand on its own axle and bearings with a spring and a hard stop taking the landing; the servo only sets the
  angle; a real omni wheel (rollers round the rim).

## Result

**Pick (DEFAULT): one carbon through-axle (16 x 14) across the core at x 34, z -31.5, with a 220 x 36 wheel on each end
(inner face y 337).** The axle's front edge is 10.5 behind the front discs' plan keep-out (disc + 10), the furthest
forward it can go; z -31.5 is the middle of the frame (cage nodes from z 19 to -82, C). Every wheel part clears every
prop's wash + 10 (C/E): wheel 10.6, axle 10.5, drive 31.0. The CG is on the thrust axis (0.03 mm, C/E), the stand gives
a level takeoff on its flat stop and 0 to 12.5 deg nose up for driving (C), the cage-first check passes in all 600
directions with the wheel as the guard on its side (worst 7.0 mm, C). Span 676 x 746 x 220 in flight, 756 long nose up
(C). Mass 2846 g (C/E, was 2570). Every shown mesh is one closed body and reads solid check PASS.

Pictures (visuals only): `pics/plan.png` (from above, with the disc, the keep-out at the prop plane and its widest reach at
the wheel's top), `pics/drive.png` (takeoff level, drive nose up), `pics/section.png` (a section beside the wheel: the
props' keep-out in red against wheel, gear, axle and motor), `pics/candidates.png` (the four mounts, one tile each),
`pics/flight.png`.

## The ways to carry the wheel (at the spot Spark picked)

All four were drawn at the same axle spot and checked against the same wash model (C) with beam estimates (E: 15 N on a
wheel, roll-wrapped carbon at 70 GPa).

| Mount | Wash, mount itself | Mass | Wheel sag | Parts | Load path | Verdict |
|---|---|---|---|---|---|---|
| Through-axle 16 x 14 | 10.5 clear | 74 g | 1.8 mm | 1 tube, 1 clamp | wheel, axle, core | **pick**: simplest, clears |
| Stub axles 16 x 14 | 10.5 clear | 107 g | 1.8 mm | 2 tubes, 2 moment clamps | wheel, stub, clamp in housing | same tube, two root clamps carry the whole wheel moment into the printed housing |
| Fork off the cage band | 4.4 **inside** | 192 g | n/a | 6 | wheel, fork, band, cage, core | the bridge over a 220 tyre sits in the front prop's inflow; loads the cage's nodes; needs cage beside the wheel (Spark: none there) |
| A-frame, two 6 mm struts | 15.5 clear | 65 g | 0.1 mm | 6 | wheel, struts, core | lightest and stiffest up and down, but drive and braking loads bend the struts sideways: needs a third strut each side, more joints |

Wheels behind the rear props and an axle further back were dropped once Spark set the spot (1:08). The A-frame is the
better next step if the axle's sag shows up in the real drive (keep in mind).

## Wheel size

Scanned 200 to 280 at the axle's spot (C/E): for each, the nearest inner face the wash allows, the nose-up range, the
protrusion over the frame, span and mass (`results/layout.json`, `wheel_size`).

| D | Inner face y | Nose up | Proud top and bottom | Span y | Mass |
|---|---|---|---|---|---|
| 200 | 325 | 10.8 deg | 49.5 | 722 | 2808 |
| 210 | 331 | 11.5 | 54.5 | 734 | 2826 |
| **220** | **337** | **12.5** | **59.5** | **746** | **2846** |
| 230 | 343 | 13.2 | 64.5 | 758 | 2867 |
| 240 | 349 | 14.0 | 69.5 | 770 | 2889 |
| 260 | 360 | 15.8 | 79.5 | 792 | 2935 |
| 280 | 373 | 17.4 | 89.5 | 818 | 2985 |

Pick (DEFAULT): the smallest over 200 (Spark: bigger) that stands 20 proud of the frame top and bottom and keeps the first
pass's 12.4 deg nose-up range: 220. Bigger wheels fit at the same axle spot only by moving out: the top of the tyre rises
into the front prop's inflow (the wash tube widens above the disc), so each 10 mm of diameter pushes the wheel about 6
out, 12 more span. Kept at the 220's inner face, a 240 forces the axle 19 back, and 260 or more does not fit there at all
(`bigger_wheel_cost` in the json).

## The drive (C, P, E)

- Motor: Pololu 25D HP 12 V 34:1 with encoder, item 4844 (P: 25 x 67 mm, 4 mm D shaft 12.5 out, 300 rpm no load, 95 to
  110 g, 0.39 N m continuous limit), parallel to the axle under it (axis x 29, z -62.6), clamped to the axle, inside the
  wheel's inner face. Its front edge sits 11 behind the front discs' keep-out.
- Stage: spur 2.5:1 (DEFAULT), module 1.5, 12 T pinion on the motor, 30 T gear on the wheel's inner face; the wheel turns
  on two bearings on the axle, so the gearbox carries no wheel load.
- Check (C from P, E mass): 120 rpm at the wheel, 1.38 m/s no load; on a 20 deg slope 0.52 N m a wheel, 0.21 N m at the
  gearbox, under its 0.39 continuous limit.
- Weighed against (E): a direct in-hub 75:1 (the gearbox carries the full 0.52 N m, over its continuous limit, and the
  wheel's weight on its shaft); a belt stage (pulleys, tensioner and a belt beside the tyre: wider for the same ratio).

## What is where (frame: x nose, y left, z up, origin the thrust centre on the prop plane)

- **Props:** four open 1045 (D 254) at a 105 mm tip gap (DEFAULT, the spacing pick), motors at x, y = +-179.5.
- **Core housing:** a plain printed box (2.0 walls) from x -70 to 234, 70 wide, round the hub and the electronics,
  inside the centre strip the wash leaves free.
- **Electronics:** moved into the nose, x 48 to 230 (core_b's 0.82 L reshaped 182 x 60 x 76, E), ahead of the axle. The
  FS3 and its mount (190 g, E) sit about 310 ahead of the centre, so with the wheels now near the middle the battery has
  to sit aft and the electronics forward (behind the axle they pushed the battery into them).
- **Axle:** through the core's hub (the arms' root) and clamped there; the hub is the load path for both wheels.
- **Rear:** the battery (Zeee 4S 5200) on the centre line, centre x -189.0 (balance, C), 18 ahead of the stand servo.
- **Cage:** 6 mm carbon tubes on 27 nodes (was 41). The band (upper ring z 12, lower ring z -75 rising to -15 at the tail) runs
  round the nose and the tail only: the upper band ends at the front chamfer corner (a node on the side near x 179.5
  would sit in the front prop's inflow) and at x -91, the lower band at x 159 and -91. Each end ties to a printed clamp
  node on the axle at y 317, so the cage is triangulated into the core through the axle. No cage over or round the wheels.
- **FS3:** optical centre x 338; the whole drone is 3 mm behind its 180 deg view plane (C).
- **Tilt stand:** pivot x -312, z -28. A 6 mm shaft in two bearings in a printed bracket (two cheeks on the stand spar, a
  cross plate, a hard stop in front of the legs); torsion springs on the shaft hold the legs on the stop. Two carbon legs
  93.5 long, an omni wheel 40 x 16 (hub and eight rollers) at the foot. The servo sits on the stand spar behind the
  battery and moves the left leg's 20 mm lever through a slotted link (the one left-right difference: one servo).

## Tilt stand and the landing load

- **Flat stop (takeoff and landing):** legs straight down, the drone level on the two wheels and the omni wheel (pitch
  0.00 deg, C). Only 9.8 % of the weight is on the stand (the CG is 34 behind the axle and at its height, C).
- **Landing load path:** omni wheel, the vertical legs (no turning moment), the pivot shaft, the two bearings, the bracket,
  the stand spar into the core. A forward rock goes into the hard stop, a rearward one into the springs. The slotted link
  only pushes the legs back, so no landing load reaches the servo.
- **Drive:** the servo swings the legs back against the springs and the tail drops: 0 to 12.5 deg nose up over 0 to 91 deg
  of leg swing (C). The limit is the tail's ground clearance (10 kept, DEFAULT; 10.2 at 91 deg). The CG stays between the
  wheels and the omni wheel over the whole range (C).

## Checks (cheap, on the drawn shapes)

| Check | Value | Tag |
|---|---|---|
| CG off the thrust axis, flight | 0.03 mm (CG z -29.2) | C/E |
| Wash list: bodies inside a prop's wash + 10 | none but the arms and motors | C shapes, E wash model |
| Nearest to a wash keep-out | axle 10.5, wheel 10.6, cage 11.6, housing 11.1, electronics 17.2, drive 31.0 | C/E |
| Cage first (600 directions, guard 3 mm ahead, wheel the guard on its side, FS3 free on its view side) | 0 failing, worst 7.0 | C |
| Wheel proud of the frame | 59.5 top, 59.5 bottom | C |
| Span, flight | 676 x 746 x 220 mm | C |
| Span, drive (nose up 12.5 deg) | 756 x 746 x 224 mm | C |
| Stand: flat stop / nose-up range | 0.00 deg / 0 to 12.5 deg | C |
| Battery to stand servo / to the housing | 18.0 / 50.0 mm | C |
| Axle to electronics | 6.0 mm | C |
| FS3: drone ahead of its view plane | none (3 mm behind) | C |

The wash list projects every body down each prop's keep-out: the disc in plan near the prop plane, the inflow tube above
it and the slipstream below it, whichever is wider, plus the 10 mm margin (core_b's DEFAULT). The wash radius is
`swing.py`'s model (E): r = R / sqrt(w) with w = 1 - z / sqrt(z^2 + R^2), the slipstream widening 0.1 mm per mm below.

## Mass (C/E)

2846 g in all (was 2570): motors, props and mounts 484 (C/E), arms 26 (C), electronics 266.5 (C/E), core housing 264
(C/E, area x 2.0 PETG; was 120 E), FS3 160 (P) and mount 30 (E), battery 475 (C), frame tubes 27, cage tubes
184 (C), cage nodes 216 (E, 8 g a node), axle 54 (C) and clamp 20 (E), wheels 2 x 109 (E, area-scaled), wheel motors
2 x 110 (P), gears, hubs and clamps 2 x 35 (E), stand 133 (E). The extra grams buy the drive (motors, gears, axle and clamp 364,
was 100 E), the bigger wheels and the longer housing; the cage lost the wheel fenders and the side band (400 g, was 563).

## Open items

- The tyre: Spark asked for foaming TPU wheels; the repo rule keeps TPU to feet, skids and strips. Open question.
- Electronics in a long narrow nose envelope: the real stack has to fit 182 x 60 x 76 (E).
- The servo link and spring rates are not designed (layout only); the linkage geometry is drawn straight.
- The cage is a band round the nose and tail: the top and bottom over the props stay open (the wash). Open question
  against the full-cage rule, as before.
- The core housing's mass is a full box at 2.0; panels with cut-outs would be lighter (not drawn).
- Axle sag 1.8 mm a wheel (E); if it matters, the A-frame alternative.

## Solid check

Every mesh in `meshes/` reads PASS on `nox/solid_check.py` (`results/layout.json`, `solid_check`). Pitch 0.25, 0.3 or 0.33
where the grid stays under 60 M cells; the cage and the frame go coarse (1.0 to 1.5). Between
about 0.35 and 0.9 the check's 0.9 mm erosion reads the faceted edges of a plain box or cylinder as a thin wall (an
artifact), and at 0.9 and above the erosion test is vacuous, so for the coarse ones only closed, one body and volume are
checked.

## Sources

- Pololu 25D 12 V HP gearmotors (ratios, speed, lengths, shaft): https://www.pololu.com/category/186/12v-high-power-hp-25d-mm-gearmotors
- Pololu 25D data sheet (weights, 4 and 8 kg cm load limits): https://www.pololu.com/file/0J1829/pololu-25d-metal-gearmotors-rev-2-0.pdf
- Prop gap 105 and its published hover tests (their URLs listed there):
  https://github.com/sparkiscool/nox/blob/claude/duet-version-u2vinb/duet/conquest/spacing/NOTES.md
- Motors, props, electronics list, FS3 box, battery, wash margin:
  https://github.com/sparkiscool/nox/blob/claude/duet-version-u2vinb/duet/conquest/core_b/NOTES.md
- Wash model: https://github.com/sparkiscool/nox/blob/claude/duet-version-u2vinb/duet/conquest/side_bumper/swing.py
- Solid check: https://github.com/sparkiscool/nox/blob/claude/duet-version-u2vinb/nox/solid_check.py
